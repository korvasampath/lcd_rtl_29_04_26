`timescale 1ns/1ps
// Module      : lcd_2ff_sync
// Description : 2-stage flip-flop synchronizer for CDC gray-code pointer crossing.
//               Parameterized bus width — safe only for gray-coded multi-bit signals.
// Author      : Sampath Korva
// Revision    : 1.0 — 2026-04-21
// Clock       : clk (destination domain)
// Reset       : rst_n — active-low asynchronous

module lcd_2ff_sync #(
    parameter int SIZE = 4
)(
    input  logic             clk,
    input  logic             rst_n,
    input  logic [SIZE-1:0]  din_i,
    output logic [SIZE-1:0]  q2_o
);

    logic [SIZE-1:0] q1_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q1_r <= '0;
            q2_o <= '0;
        end else begin
            q1_r <= din_i;
            q2_o <= q1_r;
        end
    end

endmodule
