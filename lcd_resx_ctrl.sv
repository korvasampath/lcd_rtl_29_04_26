// ============================================================================
// Module      : lcd_resx_ctrl
// Description : Hardware reset pulse generator for GC9306X display.
//               Drives resx_n_o LOW for RESX_WIDTH sys_clk cycles (PULSE),
//               then holds for RESX_DELAY cycles (DELAY), then signals done.
//               Config latched at trigger time — mid-sequence changes ignored.
//               SOFT_RST silently ignored while sequence is active.
// Author      : -
// Revision    : 1.0  2026-04-21
// Clock       : clk     — sys_clk 400 MHz, active rising edge
// Reset       : rst_n   — Active-low synchronous reset. Aborts sequence,
//                         deasserts resx_n_o, no done IRQ fired.
// ============================================================================

`timescale 1ns/1ps

module lcd_resx_ctrl (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        soft_rst_i,        // Soft reset — ignored when active

  // Config from register block (latched at trigger, held for sequence duration)
  input  logic        resx_assert_i,     // Self-clearing trigger (1-cycle pulse)
  input  logic [15:0] resx_width_i,      // RESX LOW pulse width in sys_clk cycles
  input  logic [15:0] resx_delay_i,      // Post-reset delay in sys_clk cycles (0=skip)

  // Outputs
  output logic        resx_n_o,          // RESX to GC9306X pad — registered, active LOW
  output logic        resx_active_o,     // 1 while sequence in progress → LCD_STATUS[20]
  output logic        resx_done_irq_o,   // 1-cycle pulse on normal completion → IRQ ctrl
  output logic        resx_cfg_warn_irq_o // 1-cycle pulse when RESX_WIDTH=0 → IRQ ctrl
);

  // --------------------------------------------------------------------------
  // FSM state encoding
  // --------------------------------------------------------------------------
  typedef enum logic [1:0] {
    IDLE  = 2'd0,
    PULSE = 2'd1,
    DELAY = 2'd2
  } resx_state_t;

  resx_state_t state_r, state_n;

  // --------------------------------------------------------------------------
  // Internal signals
  // --------------------------------------------------------------------------
  logic [15:0] cnt_r;            // 16-bit cycle counter
  logic [15:0] resx_width_lat_r; // RESX_WIDTH latched at trigger
  logic [15:0] resx_delay_lat_r; // RESX_DELAY latched at trigger
  logic [15:0] resx_width_eff;   // Effective width: clamp 0 → 1
  logic        soft_rst_eff;     // SOFT_RST gated — ignored when sequence active

  // SOFT_RST only takes effect in IDLE (when sequence is not running)
  assign soft_rst_eff  = soft_rst_i & (state_r == IDLE);

  // Clamp RESX_WIDTH=0 to 1 — prevents zero-cycle PULSE state hang
  assign resx_width_eff = (resx_width_lat_r == 16'd0) ? 16'd1 : resx_width_lat_r;

  // --------------------------------------------------------------------------
  // Config latch — sampled once when trigger is accepted in IDLE
  // Mid-sequence register changes are invisible to the running sequence
  // --------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      resx_width_lat_r <= 16'd1;
      resx_delay_lat_r <= 16'd0;
    end else if (state_r == IDLE && resx_assert_i) begin
      resx_width_lat_r <= resx_width_i;
      resx_delay_lat_r <= resx_delay_i;
    end
  end

  // --------------------------------------------------------------------------
  // Next-state logic (combinational)
  // --------------------------------------------------------------------------
  always_comb begin
    state_n = state_r;
    case (state_r)
      IDLE: begin
        if (resx_assert_i)
          state_n = PULSE;
      end
      PULSE: begin
        if (cnt_r == resx_width_eff - 16'd1)
          state_n = (resx_delay_lat_r == 16'd0) ? IDLE : DELAY;
      end
      DELAY: begin
        if (cnt_r == resx_delay_lat_r - 16'd1)
          state_n = IDLE;
      end
      default: state_n = IDLE;
    endcase
  end

  // --------------------------------------------------------------------------
  // State register
  // --------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!rst_n)           state_r <= IDLE;
    else if (soft_rst_eff) state_r <= IDLE;
    else                  state_r <= state_n;
  end

  // --------------------------------------------------------------------------
  // Cycle counter
  // Resets to 0 on every state transition and on reset/soft_rst.
  // Increments every cycle while in PULSE or DELAY.
  // --------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!rst_n || soft_rst_eff) begin
      cnt_r <= 16'd0;
    end else if (state_n != state_r) begin
      cnt_r <= 16'd0;
    end else begin
      case (state_r)
        PULSE:   cnt_r <= cnt_r + 16'd1;
        DELAY:   cnt_r <= cnt_r + 16'd1;
        default: cnt_r <= 16'd0;
      endcase
    end
  end

  // --------------------------------------------------------------------------
  // Registered outputs — driven from state_n so they update on the same
  // clock edge as the state transition (no 1-cycle lag on pad signal)
  // --------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      resx_n_o      <= 1'b1;  // Deasserted (inactive HIGH) on reset
      resx_active_o <= 1'b0;
    end else begin
      resx_n_o      <= (state_n != PULSE); // LOW only during PULSE state
      resx_active_o <= (state_n != IDLE);  // HIGH during PULSE and DELAY
    end
  end

  // --------------------------------------------------------------------------
  // IRQ pulses — registered, 1 cycle wide
  // resx_done_irq_o    : PULSE→IDLE or DELAY→IDLE (normal completion only,
  //                      not fired on rst_n abort)
  // resx_cfg_warn_irq_o: trigger accepted with RESX_WIDTH=0
  // --------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      resx_done_irq_o     <= 1'b0;
      resx_cfg_warn_irq_o <= 1'b0;
    end else begin
      resx_done_irq_o     <= (state_r inside {PULSE, DELAY}) && (state_n == IDLE);
      resx_cfg_warn_irq_o <= (state_r == IDLE) && resx_assert_i && (resx_width_i == 16'd0);
    end
  end

endmodule
