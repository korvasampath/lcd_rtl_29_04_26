`timescale 1ns/1ps
// Module      : lcd_pp_sram
// Description : Behavioral single-port SRAM for ping-pong line buffers.
//               Write is synchronous. Read is synchronous with 1-cycle registered output.
//               Write and read are mutually exclusive per bank — guaranteed by lcd_pp_ctrl
//               (wr_buf != rd_buf at all times).
//               PLACEHOLDER: Replace with foundry SRAM macro at physical design.
//               Macro interface is identical — only this file changes at PD stage.
// Author      : Sampath Korva
// Revision    : 1.0 — 2026-04-21
// Clock       : clk (sys_clk 400 MHz)
// Reset       : none (memory contents undefined after power-up)

module lcd_pp_sram #(
    parameter int DEPTH  = 120,
    parameter int ADDR_W = 7
)(
    input  logic             clk,
    input  logic [ADDR_W-1:0] addr_i,
    input  logic [31:0]      wdata_i,
    input  logic             wen_i,
    input  logic             ren_i,
    output logic [31:0]      rdata_o
);

    logic [31:0] mem [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (wen_i) mem[addr_i] <= wdata_i;
    end

    always_ff @(posedge clk) begin
        if (ren_i) rdata_o <= mem[addr_i];
    end

endmodule
