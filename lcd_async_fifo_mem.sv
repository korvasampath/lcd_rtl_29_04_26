`timescale 1ns/1ps
// Module      : lcd_async_fifo_mem
// Description : Dual-port FIFO memory. Read is combinational (FWFT).
//               Write is synchronous — guarded by wen_i and !wfull_i.
// Author      : Sampath Korva
// Revision    : 1.0 — 2026-04-21
// Clock       : wclk (write domain only — read is combinational)
// Reset       : none (memory contents not reset)

module lcd_async_fifo_mem #(
    parameter int DSIZE = 9,
    parameter int ASIZE = 3
)(
    input  logic             wclk,
    input  logic [DSIZE-1:0] wdata_i,
    input  logic [ASIZE-1:0] waddr_i,
    input  logic [ASIZE-1:0] raddr_i,
    input  logic             wen_i,
    input  logic             wfull_i,
    output logic [DSIZE-1:0] rdata_o
);

    localparam int DEPTH = 1 << ASIZE;

    logic [DSIZE-1:0] mem [0:DEPTH-1];

    assign rdata_o = mem[raddr_i];

    always_ff @(posedge wclk) begin
        if (wen_i && !wfull_i)
            mem[waddr_i] <= wdata_i;
    end

endmodule
