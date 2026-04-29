`timescale 1ns/1ps
// Module      : lcd_async_fifo_wptr
// Description : Write pointer and full flag for async FIFO.
//               Pointer maintained in gray code for safe CDC crossing to read domain.
//               Full detection uses MSB inversion trick (Cummings style).
// Author      : Sampath Korva
// Revision    : 1.0 — 2026-04-21
// Clock       : wclk (write domain — sys_clk)
// Reset       : wrst_n — active-low asynchronous

module lcd_async_fifo_wptr #(
    parameter int ASIZE = 3
)(
    input  logic             wclk,
    input  logic             wrst_n,
    input  logic             winc_i,
    input  logic [ASIZE:0]   wq2_rptr_i,
    output logic [ASIZE-1:0] waddr_o,
    output logic [ASIZE:0]   wptr_o,
    output logic             wfull_o
);

    logic [ASIZE:0] wbin_r;
    logic [ASIZE:0] wbin_next;
    logic [ASIZE:0] wgray_next;
    logic           wfull_val;

    always_ff @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            wbin_r <= '0;
            wptr_o <= '0;
        end else begin
            wbin_r <= wbin_next;
            wptr_o <= wgray_next;
        end
    end

    assign waddr_o    = wbin_r[ASIZE-1:0];
    assign wbin_next  = wbin_r + {{ASIZE{1'b0}}, (winc_i & ~wfull_o)};
    assign wgray_next = (wbin_next >> 1) ^ wbin_next;

    // Full when next gray write ptr == {~rptr[MSB:MSB-1], rptr[MSB-2:0]}
    assign wfull_val  = (wgray_next == {~wq2_rptr_i[ASIZE:ASIZE-1], wq2_rptr_i[ASIZE-2:0]});

    always_ff @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) wfull_o <= 1'b0;
        else         wfull_o <= wfull_val;
    end

endmodule
