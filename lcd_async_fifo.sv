`timescale 1ns/1ps
// Module      : lcd_async_fifo
// Description : Async FIFO top-level. Crosses sys_clk (write) → sck_pll (read).
//               FWFT mode — rdata_o valid whenever rempty_o=0, no pre-read needed.
//               Gray-code pointers + 2-FF CDC synchronizers.
//               Default: DSIZE=9 ({dc_flag,data[7:0]}), ASIZE=3 (depth=8).
// Author      : Sampath Korva
// Revision    : 1.0 — 2026-04-21
// Clocks      : wclk (sys_clk, 400 MHz write side), rclk (sck_pll, 40 MHz read side)
// Resets      : wrst_n (write domain, active-low async), rrst_n (read domain, active-low async)

module lcd_async_fifo #(
    parameter int DSIZE = 9,
    parameter int ASIZE = 3
)(
    // Write side — sys_clk domain
    input  logic             wclk,
    input  logic             wrst_n,
    input  logic [DSIZE-1:0] wdata_i,
    input  logic             winc_i,
    output logic             wfull_o,

    // Read side — sck_pll domain
    input  logic             rclk,
    input  logic             rrst_n,
    output logic [DSIZE-1:0] rdata_o,
    input  logic             rinc_i,
    output logic             rempty_o
);

    logic [ASIZE-1:0] waddr, raddr;
    logic [ASIZE:0]   wptr, rptr, wq2_rptr, rq2_wptr;

    // Sync read pointer (gray) into write domain
    lcd_2ff_sync #(.SIZE(ASIZE+1)) u_sync_r2w (
        .clk   (wclk),
        .rst_n (wrst_n),
        .din_i (rptr),
        .q2_o  (wq2_rptr)
    );

    // Sync write pointer (gray) into read domain
    lcd_2ff_sync #(.SIZE(ASIZE+1)) u_sync_w2r (
        .clk   (rclk),
        .rst_n (rrst_n),
        .din_i (wptr),
        .q2_o  (rq2_wptr)
    );

    lcd_async_fifo_mem #(.DSIZE(DSIZE), .ASIZE(ASIZE)) u_mem (
        .wclk    (wclk),
        .wdata_i (wdata_i),
        .waddr_i (waddr),
        .raddr_i (raddr),
        .wen_i   (winc_i),
        .wfull_i (wfull_o),
        .rdata_o (rdata_o)
    );

    lcd_async_fifo_rptr #(.ASIZE(ASIZE)) u_rptr (
        .rclk       (rclk),
        .rrst_n     (rrst_n),
        .rinc_i     (rinc_i),
        .rq2_wptr_i (rq2_wptr),
        .raddr_o    (raddr),
        .rptr_o     (rptr),
        .rempty_o   (rempty_o)
    );

    lcd_async_fifo_wptr #(.ASIZE(ASIZE)) u_wptr (
        .wclk       (wclk),
        .wrst_n     (wrst_n),
        .winc_i     (winc_i),
        .wq2_rptr_i (wq2_rptr),
        .waddr_o    (waddr),
        .wptr_o     (wptr),
        .wfull_o    (wfull_o)
    );

endmodule
