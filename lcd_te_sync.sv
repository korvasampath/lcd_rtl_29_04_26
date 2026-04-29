// ============================================================================
// Module      : lcd_te_sync
// Description : TE synchronizer and Bresenham FPS divider for GC9306X.
//               Pipeline: 2-FF sync → 4-cycle glitch filter → edge detect →
//               timeout counter (synthetic TE on miss) → Bresenham FPS divider.
//               Config validator fires IRQs once on TE_EN rising edge.
// Author      : -
// Revision    : 1.0  2026-04-21
// Clock       : clk    — sys_clk 400 MHz, active rising edge
// Reset       : rst_n  — Active-low synchronous reset
// Note        : te_cfg_warn_irq_o is generated but STATUS[14] is WR_TIMEOUT —
//               leave unconnected at top level or tie to spare IRQ input.
// ============================================================================

`timescale 1ns/1ps

module lcd_te_sync (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        soft_rst_i,           // Soft reset — clears all state

  // Async input
  input  logic        te_pin_i,             // TE from GC9306X pad (async, no sync inside)

  // Config from register block (sys_clk domain)
  input  logic        te_en_i,              // TE mode enable — gates all activity
  input  logic        te_pol_i,             // 0=rising edge, 1=falling edge
  input  logic [7:0]  te_fps_num_i,         // Bresenham numerator  = target FPS
  input  logic [7:0]  te_fps_den_i,         // Bresenham denominator = display TE rate
  input  logic [31:0] te_timeout_thresh_i,  // Timeout threshold (cycles). 0=disabled

  // Outputs
  output logic        frame_trigger_o,      // 1-cycle pulse → DMA engine / frame ctrl
  output logic        te_timeout_irq_o,     // 1-cycle pulse → IRQ controller (TE missing)
  output logic        te_cfg_err_irq_o,     // 1-cycle pulse → IRQ controller (NUM=0/DEN=0)
  output logic        te_cfg_warn_irq_o     // 1-cycle pulse → IRQ controller (NUM outside [15-30])
);

  // ==========================================================================
  // 1. 2-FF Metastability Synchronizer
  //    te_pin_i is the only async input; all downstream logic is sys_clk domain.
  // ==========================================================================
  logic te_ff1_r, te_ff2_r;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      te_ff1_r <= 1'b0;
      te_ff2_r <= 1'b0;
    end else begin
      te_ff1_r <= te_pin_i;
      te_ff2_r <= te_ff1_r;
    end
  end

  logic te_sync;
  assign te_sync = te_ff2_r;

  // ==========================================================================
  // 2. Glitch Filter
  //    Counts consecutive stable cycles of te_sync.
  //    Counter resets on any change. Saturates at 4.
  //    te_filt_r adopts te_sync when counter reaches 3 (meaning 4th stable cycle
  //    is in progress — valid edge declared at end of that cycle).
  // ==========================================================================
  logic       te_sync_d1_r;
  logic [2:0] glitch_cnt_r;   // counts 0–4 (3 bits, saturation at 4)
  logic       te_filt_r;

  always_ff @(posedge clk) begin
    if (!rst_n || !te_en_i || soft_rst_i) begin
      te_sync_d1_r <= 1'b0;
      glitch_cnt_r <= 3'd0;
      te_filt_r    <= 1'b0;
    end else begin
      te_sync_d1_r <= te_sync;

      if (te_sync == te_sync_d1_r) begin
        // Signal stable — count up, saturate at 4
        if (glitch_cnt_r < 3'd4)
          glitch_cnt_r <= glitch_cnt_r + 3'd1;
      end else begin
        // Signal changed mid-count — restart
        glitch_cnt_r <= 3'd0;
      end

      // Adopt new level on the 4th consecutive stable cycle
      if (glitch_cnt_r == 3'd3)
        te_filt_r <= te_sync;
    end
  end

  // ==========================================================================
  // 3. Edge Detector
  //    1-cycle combinational pulse gated by te_en_i.
  //    TE_POL=0 → rising, TE_POL=1 → falling.
  // ==========================================================================
  logic te_filt_d1_r;

  always_ff @(posedge clk) begin
    if (!rst_n || !te_en_i || soft_rst_i)
      te_filt_d1_r <= 1'b0;
    else
      te_filt_d1_r <= te_filt_r;
  end

  logic te_edge;
  always_comb begin
    if (!te_en_i)
      te_edge = 1'b0;
    else if (!te_pol_i)
      te_edge =  te_filt_r & ~te_filt_d1_r;  // rising
    else
      te_edge = ~te_filt_r &  te_filt_d1_r;  // falling
  end

  // ==========================================================================
  // 4. TE_EN Rising Edge Detector
  //    Resets Bresenham accumulator on TE_EN OFF→ON.
  //    soft_rst_i clears te_en_d1_r so TE_EN=1 after soft_rst triggers a reset.
  // ==========================================================================
  logic te_en_d1_r;
  logic te_en_rise;

  always_ff @(posedge clk) begin
    if (!rst_n || soft_rst_i) te_en_d1_r <= 1'b0;
    else                       te_en_d1_r <= te_en_i;
  end

  assign te_en_rise = te_en_i & ~te_en_d1_r;

  // ==========================================================================
  // 5. Timeout Counter
  //    32-bit, resets on real TE edge, timeout fire, TE_EN=0, or soft_rst.
  //    Fires when count == threshold (threshold=0 → disabled, counter free-runs).
  // ==========================================================================
  logic [31:0] timeout_cnt_r;
  logic        te_timeout_fire;

  assign te_timeout_fire = te_en_i &
                           (te_timeout_thresh_i != 32'd0) &
                           (timeout_cnt_r == te_timeout_thresh_i);

  always_ff @(posedge clk) begin
    if (!rst_n || !te_en_i || soft_rst_i) begin
      timeout_cnt_r <= 32'd0;
    end else if (te_edge || te_timeout_fire) begin
      // Real TE resets counter; timeout resets and injects synthetic TE
      timeout_cnt_r <= 32'd0;
    end else begin
      timeout_cnt_r <= timeout_cnt_r + 32'd1;
    end
  end

  // te_source: real or synthetic TE edge — single input to Bresenham
  logic te_source;
  assign te_source = te_edge | te_timeout_fire;

  // ==========================================================================
  // 6. Bresenham FPS Divider
  //    Passes te_fps_num of every te_fps_den TE edges as frame_trigger_o pulses.
  //    error_r += NUM; if error_r >= DEN_eff → fire + error_r -= DEN_eff
  //
  //    Safety clamps:
  //      DEN=0 → use DEN_eff=1 (prevents divide-by-zero style comparison)
  //      NUM=0 → use NUM_eff=DEN_eff (passes every TE edge — graceful degradation)
  //
  //    Reset conditions: rst_n, soft_rst_i, TE_EN rising edge
  // ==========================================================================
  logic [7:0]  te_fps_den_eff;
  logic [7:0]  te_fps_num_eff;
  logic [15:0] bres_error_r;
  logic [15:0] bres_next_error;

  assign te_fps_den_eff  = (te_fps_den_i == 8'd0) ? 8'd1 : te_fps_den_i;
  assign te_fps_num_eff  = (te_fps_num_i == 8'd0) ? te_fps_den_eff : te_fps_num_i;
  assign bres_next_error = bres_error_r + {8'd0, te_fps_num_eff};

  always_ff @(posedge clk) begin
    if (!rst_n || soft_rst_i || te_en_rise) begin
      bres_error_r    <= 16'd0;
      frame_trigger_o <= 1'b0;
    end else if (!te_en_i) begin
      frame_trigger_o <= 1'b0;
    end else if (te_source) begin
      if (bres_next_error >= {8'd0, te_fps_den_eff}) begin
        bres_error_r    <= bres_next_error - {8'd0, te_fps_den_eff};
        frame_trigger_o <= 1'b1;
      end else begin
        bres_error_r    <= bres_next_error;
        frame_trigger_o <= 1'b0;
      end
    end else begin
      frame_trigger_o <= 1'b0;
    end
  end

  // ==========================================================================
  // 7. IRQ Outputs — registered, 1 cycle wide
  //    te_timeout_irq_o : registered version of te_timeout_fire
  //    te_cfg_err_irq_o  : NUM=0 or DEN=0 on TE_EN rising edge
  //    te_cfg_warn_irq_o : NUM outside [15–30] on TE_EN rising edge (independent of err)
  //    Both config IRQs fire at most once per TE_EN OFF→ON — not continuous.
  // ==========================================================================
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      te_timeout_irq_o  <= 1'b0;
      te_cfg_err_irq_o  <= 1'b0;
      te_cfg_warn_irq_o <= 1'b0;
    end else begin
      te_timeout_irq_o  <= te_timeout_fire;

      te_cfg_err_irq_o  <= te_en_rise &
                           ((te_fps_num_i == 8'd0) | (te_fps_den_i == 8'd0));

      te_cfg_warn_irq_o <= te_en_rise &
                           (te_fps_num_i != 8'd0) & (te_fps_den_i != 8'd0) &
                           ((te_fps_num_i < 8'd15) | (te_fps_num_i > 8'd30));
    end
  end

endmodule
