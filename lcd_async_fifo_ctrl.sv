`timescale 1ns/1ps
// Module      : lcd_async_fifo_ctrl
// Description : Async FIFO wrapper with Priority MUX (CMD > pixel).
//               CMD wins over pixel only when not in active pixel burst OR FORCE_CMD asserted.
//               FORCE_CMD during active burst generates a 1-cycle pixel_abort_irq_o pulse.
//               All data inputs (cmd_valid_i, pp_valid_i, active_pixel_burst_i) must be
//               registered FF outputs from upstream — combinational inputs not allowed.
// Author      : Sampath Korva
// Revision    : 1.0 — 2026-04-21
// Clocks      : sys_clk (400 MHz, write side), sck_pll (40 MHz, read side)
// Resets      : sys_rst_n (write domain, active-low async), spi_rst_n (read domain, active-low async)

module lcd_async_fifo_ctrl (
    // Write side — sys_clk domain
    input  logic        sys_clk,
    input  logic        sys_rst_n,

    // CMD FIFO interface
    input  logic        cmd_valid_i,
    input  logic [8:0]  cmd_data_i,          // {dc_flag, data[7:0]}
    output logic        cmd_ready_o,

    // Ping-pong pixel interface
    input  logic        pp_valid_i,
    input  logic [8:0]  pp_data_i,           // {dc_flag=1, data[7:0]}
    output logic        pp_ready_o,

    // DMA / frame controller
    input  logic        active_pixel_burst_i, // Must be registered FF output from DMA engine
    input  logic        force_cmd_i,          // 1-cycle self-clearing pulse from LCD_CTRL reg

    // IRQ to IRQ controller
    output logic        pixel_abort_irq_o,

    // Read side — sck_pll domain (pass-through to SPI engine)
    input  logic        sck_pll,
    input  logic        spi_rst_n,
    output logic [8:0]  fifo_rd_data_o,
    output logic        fifo_empty_o,
    input  logic        fifo_rd_en_i
);

    // -------------------------------------------------------------------------
    // Internal signals
    // -------------------------------------------------------------------------
    logic       fifo_full;
    logic       fifo_wr_en;
    logic [8:0] fifo_wr_data;
    logic       cmd_wins;
    logic       pp_wins;

    // -------------------------------------------------------------------------
    // Priority MUX — combinational, sys_clk domain
    // -------------------------------------------------------------------------
    always_comb begin
        // CMD wins when FIFO has space AND (not in pixel burst OR FORCE_CMD)
        cmd_wins = cmd_valid_i & ~fifo_full & (~active_pixel_burst_i | force_cmd_i);

        // Pixel wins when FIFO has space AND CMD did not win
        pp_wins  = pp_valid_i & ~fifo_full & ~cmd_wins;

        fifo_wr_en   = cmd_wins | pp_wins;
        fifo_wr_data = cmd_wins ? cmd_data_i : pp_data_i;

        // Backpressure
        cmd_ready_o = cmd_wins;
        pp_ready_o  = pp_wins;

        // 1-cycle abort IRQ — gated by cmd_valid so spurious pulses are suppressed
        pixel_abort_irq_o = active_pixel_burst_i & force_cmd_i & cmd_valid_i;
    end

    // -------------------------------------------------------------------------
    // Async FIFO instantiation — DSIZE=9, ASIZE=3 (depth=8)
    // -------------------------------------------------------------------------
    lcd_async_fifo #(
        .DSIZE (9),
        .ASIZE (3)
    ) u_fifo (
        .wclk     (sys_clk),
        .wrst_n   (sys_rst_n),
        .wdata_i  (fifo_wr_data),
        .winc_i   (fifo_wr_en),
        .wfull_o  (fifo_full),

        .rclk     (sck_pll),
        .rrst_n   (spi_rst_n),
        .rdata_o  (fifo_rd_data_o),
        .rinc_i   (fifo_rd_en_i),
        .rempty_o (fifo_empty_o)
    );

endmodule
