// ============================================================================
// Module      : lcd_spi_engine
// Description : 8-state SPI FSM for GC9306X. Runs entirely on sck_pll (40 MHz).
//               Drains FWFT async FIFO. 4-wire (WIRE_SEL=0) and 3-wire (WIRE_SEL=1).
//               SCK: behavioral ICG latch+AND — replace with library ICG cell at PD.
//               MOSI: negedge output FF — tds=tdh=12.5 ns >> GC9306X 5 ns requirement.
// Author      : -
// Revision    : 1.1  2026-04-29  Add negedge MOSI output FF for tds/tdh compliance
// Clock       : sck_pll  — 40 MHz PLL clock, active rising edge
// Reset       : spi_rst_n — Active-low synchronous reset (sys_rst_n synced to sck_pll)
// Note        : Do NOT use sys_clk inside this module. All FFs on sck_pll only.
// ============================================================================

`timescale 1ns/1ps

module lcd_spi_engine (
  input  logic        sck_pll,
  input  logic        spi_rst_n,

  // FWFT async FIFO interface (sck_pll domain)
  input  logic [8:0]  fifo_rd_data,    // [8]=dc_flag, [7:0]=data byte; valid when fifo_empty=0
  input  logic        fifo_empty,
  output logic        fifo_rd_en,      // 1-cycle pulse — consume current FIFO entry

  // Config: LCD_SPI_CFG[24:0] synchronized to sck_pll
  input  logic [24:0] spi_cfg,

  // SPI pad outputs (sck_pll domain; PD handles pad timing)
  output logic        sck_o,           // SCK to panel — ICG behavioral placeholder
  output logic        mosi_o,          // MOSI — negedge FF output; tds=tdh=12.5 ns
  output logic        cs_n_o,          // CS# active LOW — registered
  output logic        dcx_o,           // D/CX (4-wire only) — registered

  // Status
  output logic        spi_busy         // HIGH when not IDLE — registered, sck_pll domain
);

  // ==========================================================================
  // Config field extraction
  // ==========================================================================
  logic       cpol;
  logic       wire_sel;
  logic [3:0] cs_setup,  cs_hold,  cs_idle;
  logic [3:0] dcx_setup, dcx_hold;
  logic       timing_bypass;
  logic       dcx_idle_val;
  logic       fifo_flush;

  assign cpol          = spi_cfg[0];
  assign wire_sel      = spi_cfg[1];
  assign cs_setup      = spi_cfg[5:2];
  assign cs_hold       = spi_cfg[9:6];
  assign cs_idle       = spi_cfg[13:10];
  assign dcx_setup     = spi_cfg[17:14];
  assign dcx_hold      = spi_cfg[21:18];
  assign timing_bypass = spi_cfg[22];
  assign dcx_idle_val  = spi_cfg[23];
  assign fifo_flush    = spi_cfg[24];

  // Effective timing values: TIMING_BYPASS=1 forces 1-cycle minimum everywhere
  // Clamp 0→1 so no state runs for 0 cycles
  logic [3:0] cs_setup_eff, cs_hold_eff, cs_idle_eff, dcx_setup_eff, dcx_hold_eff;

  assign cs_setup_eff  = timing_bypass ? 4'd1 : (cs_setup  == 4'd0 ? 4'd1 : cs_setup);
  assign cs_hold_eff   = timing_bypass ? 4'd1 : (cs_hold   == 4'd0 ? 4'd1 : cs_hold);
  assign cs_idle_eff   = timing_bypass ? 4'd1 : (cs_idle   == 4'd0 ? 4'd1 : cs_idle);
  assign dcx_setup_eff = timing_bypass ? 4'd1 : (dcx_setup == 4'd0 ? 4'd1 : dcx_setup);
  assign dcx_hold_eff  = timing_bypass ? 4'd1 : (dcx_hold  == 4'd0 ? 4'd1 : dcx_hold);

  // ==========================================================================
  // FSM state encoding
  // ==========================================================================
  typedef enum logic [2:0] {
    IDLE        = 3'd0,
    CS_ASSERT   = 3'd1,
    DCX_SETUP   = 3'd2,
    SHIFT       = 3'd3,
    DCX_HOLD    = 3'd4,
    DCX_CHANGE  = 3'd5,
    CS_HOLD     = 3'd6,
    CS_DEASSERT = 3'd7
  } spi_state_t;

  spi_state_t state_r, state_n;

  // ==========================================================================
  // Internal signals
  // ==========================================================================
  logic [3:0] cnt_r;           // Timing counter: CS/DCX timing states
  logic [8:0] shreg_r;         // 9-bit shift register: [8] unused in 4-wire
  logic [3:0] bit_cnt_r;       // Bit counter: counts down from bit_total
  logic       dc_flag_cur_r;   // dc_flag of byte being shifted (loaded with shreg)

  logic [3:0] bit_total;
  assign bit_total = wire_sel ? 4'd8 : 4'd7;  // 3-wire=9 bits (0–8), 4-wire=8 bits (0–7)

  logic last_bit;
  assign last_bit = (bit_cnt_r == 4'd0) && (state_r == SHIFT);

  logic dc_flag_next;
  assign dc_flag_next = fifo_rd_data[8];  // Peek next byte dc_flag — FIFO not consumed

  // ==========================================================================
  // Shift register load condition (combinational)
  // Fires when entering SHIFT (initial or back-to-back) — same cycle fifo_rd_en fires
  // ==========================================================================
  logic load_shreg;
  assign load_shreg =
    // Initial load: entering SHIFT from CS_ASSERT (3-wire) / DCX_SETUP / DCX_CHANGE
    ((state_n == SHIFT) && (state_r == CS_ASSERT ||
                            state_r == DCX_SETUP  ||
                            state_r == DCX_CHANGE))
    // Back-to-back: last bit done, FIFO not empty, same dc_flag (or 3-wire)
  | (last_bit && (state_n == SHIFT));

  assign fifo_rd_en = load_shreg;

  // ==========================================================================
  // Next-state logic (combinational)
  // ==========================================================================
  always_comb begin
    state_n = state_r;

    case (state_r)
      IDLE: begin
        if (!fifo_empty && !fifo_flush)
          state_n = CS_ASSERT;
      end

      CS_ASSERT: begin
        if (cnt_r == cs_setup_eff - 4'd1)
          state_n = wire_sel ? SHIFT : DCX_SETUP;
      end

      DCX_SETUP: begin
        if (cnt_r == dcx_setup_eff - 4'd1)
          state_n = SHIFT;
      end

      SHIFT: begin
        if (last_bit) begin
          if (fifo_empty) begin
            state_n = CS_HOLD;
          end else if (!wire_sel && (dc_flag_next != dc_flag_cur_r)) begin
            // 4-wire: D/C changed — need DCX transition before next byte
            state_n = DCX_HOLD;
          end else begin
            // Same D/C or 3-wire: back-to-back zero-gap reload
            state_n = SHIFT;
          end
        end
      end

      DCX_HOLD: begin
        if (cnt_r == dcx_hold_eff - 4'd1)
          state_n = DCX_CHANGE;
      end

      DCX_CHANGE: begin
        // Single cycle: DCX changes to new level; immediately enter setup
        state_n = DCX_SETUP;
      end

      CS_HOLD: begin
        if (cnt_r == cs_hold_eff - 4'd1)
          state_n = CS_DEASSERT;
      end

      CS_DEASSERT: begin
        if (cnt_r == cs_idle_eff - 4'd1)
          state_n = IDLE;
      end

      default: state_n = IDLE;
    endcase
  end

  // ==========================================================================
  // State register
  // ==========================================================================
  always_ff @(posedge sck_pll) begin
    if (!spi_rst_n || fifo_flush)
      state_r <= IDLE;
    else
      state_r <= state_n;
  end

  // ==========================================================================
  // Timing counter
  // Resets on every state transition; counts in timing states.
  // ==========================================================================
  always_ff @(posedge sck_pll) begin
    if (!spi_rst_n || fifo_flush) begin
      cnt_r <= 4'd0;
    end else if (state_n != state_r) begin
      cnt_r <= 4'd0;
    end else begin
      case (state_r)
        CS_ASSERT, DCX_SETUP, DCX_HOLD, CS_HOLD, CS_DEASSERT:
          cnt_r <= cnt_r + 4'd1;
        default:
          cnt_r <= 4'd0;
      endcase
    end
  end

  // ==========================================================================
  // Shift register & bit counter
  // load_shreg: load new byte from FIFO (simultaneously consuming via fifo_rd_en)
  // shift: MSB first every cycle while in SHIFT (after load)
  // ==========================================================================
  always_ff @(posedge sck_pll) begin
    if (!spi_rst_n || fifo_flush) begin
      shreg_r       <= 9'd0;
      bit_cnt_r     <= 4'd0;
      dc_flag_cur_r <= 1'b0;
    end else if (load_shreg) begin
      shreg_r       <= fifo_rd_data;
      bit_cnt_r     <= bit_total;
      dc_flag_cur_r <= fifo_rd_data[8];
    end else if (state_r == SHIFT) begin
      // Shift MSB first (bit[8] MSB for 3-wire, bit[7] MSB for 4-wire)
      shreg_r   <= {shreg_r[7:0], 1'b0};
      bit_cnt_r <= bit_cnt_r - 4'd1;
    end
  end

  // ==========================================================================
  // MOSI — negedge output FF
  // 4-wire: MSB = shreg_r[7]. 3-wire: MSB = shreg_r[8] (dc_flag prepended).
  // Clocked on falling sck_pll edge: MOSI settles 12.5 ns before next rising edge,
  // and holds 12.5 ns after — both >> tds/tdh requirement of 5 ns (GC9306X Table 48).
  // ==========================================================================
  always_ff @(negedge sck_pll or negedge spi_rst_n) begin
    if (!spi_rst_n) mosi_o <= 1'b0;
    else            mosi_o <= (state_r == SHIFT) ? (wire_sel ? shreg_r[8] : shreg_r[7]) : 1'b0;
  end

  // ==========================================================================
  // SCK generation — behavioral ICG placeholder
  // When in SHIFT: SCK = sck_pll (40 MHz). Otherwise: SCK = CPOL (gated).
  // ICG model: transparent latch captures enable on negedge; AND with clock.
  // PD team: replace sck_en_lat + assign with library ICG cell instantiation.
  // ==========================================================================
  logic sck_en_lat;

  // Latch enable on falling sck_pll edge to avoid glitch at enable transition
  always_latch begin
    if (!sck_pll) sck_en_lat = (state_r == SHIFT);
  end

  assign sck_o = sck_en_lat ? sck_pll : cpol;

  // ==========================================================================
  // Registered outputs: CS#, DCX, spi_busy
  // CS#: driven from state_n so pad updates on same clock edge as state transition.
  // DCX: tracks dc_flag for current byte; idles at dcx_idle_val.
  // ==========================================================================
  always_ff @(posedge sck_pll) begin
    if (!spi_rst_n || fifo_flush) begin
      cs_n_o   <= 1'b1;
      dcx_o    <= 1'b0;
      spi_busy <= 1'b0;
    end else begin
      // CS# LOW during CS_ASSERT through CS_HOLD; HIGH in CS_DEASSERT and IDLE
      cs_n_o <= (state_n == IDLE) || (state_n == CS_DEASSERT);

      // DCX: 4-wire mode only; 3-wire keeps 0
      if (!wire_sel) begin
        case (state_r)
          // Preview first byte dc_flag before consuming; FIFO head = byte 0 here
          IDLE, CS_ASSERT, DCX_SETUP:
            dcx_o <= fifo_rd_data[8];
          // After last SCK edge of byte N: hold current dc_flag (tah)
          DCX_HOLD:
            dcx_o <= dc_flag_cur_r;
          // Single-cycle flip to new dc_flag (next byte's dc_flag peeked, not consumed)
          DCX_CHANGE:
            dcx_o <= dc_flag_next;
          // Return DCX to idle level once CS# deasserted
          CS_DEASSERT:
            dcx_o <= dcx_idle_val;
          // SHIFT, CS_HOLD: hold current byte dc_flag
          default:
            dcx_o <= dc_flag_cur_r;
        endcase
      end else begin
        dcx_o <= 1'b0;
      end

      spi_busy <= (state_n != IDLE);
    end
  end

endmodule
