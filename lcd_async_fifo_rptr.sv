`timescale 1ns/1ps
// Module      : lcd_async_fifo_rptr
// Description : Read pointer and empty flag for async FIFO.
//               Pointer maintained in gray code for safe CDC crossing to write domain.
// Author      : Sampath Korva
// Revision    : 1.0 — 2026-04-21
// Clock       : rclk (read domain — sck_pll)
// Reset       : rrst_n — active-low asynchronous

module lcd_async_fifo_rptr #(
    parameter int ASIZE = 3
)(
    input  logic             rclk,
    input  logic             rrst_n,
    input  logic             rinc_i,
    input  logic [ASIZE:0]   rq2_wptr_i,
    output logic [ASIZE-1:0] raddr_o,
    output logic [ASIZE:0]   rptr_o,
    output logic             rempty_o
);

    logic [ASIZE:0] rbin_r;
    logic [ASIZE:0] rbin_next;
    logic [ASIZE:0] rgray_next;
    logic           rempty_val;

    always_ff @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            rbin_r <= '0;
            rptr_o <= '0;
        end else begin
            rbin_r <= rbin_next;
            rptr_o <= rgray_next;
        end
    end

    assign raddr_o    = rbin_r[ASIZE-1:0];
    assign rbin_next  = rbin_r + {{ASIZE{1'b0}}, (rinc_i & ~rempty_o)};
    assign rgray_next = (rbin_next >> 1) ^ rbin_next;

    assign rempty_val = (rgray_next == rq2_wptr_i);

    always_ff @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) rempty_o <= 1'b1;
        else         rempty_o <= rempty_val;
    end

endmodule
