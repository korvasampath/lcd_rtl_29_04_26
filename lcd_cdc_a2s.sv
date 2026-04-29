// Module      : lcd_cdc_a2s
// Description : Level signal synchronizer — PCLK → sys_clk.
//               BYPASS=0 (default): full 2-FF sync (CDC_EN=1 mode).
//               BYPASS=1: single register stage (CDC_EN=0, PCLK=sys_clk same net).
// Author      : Sampath Korva
`timescale 1ns/1ps
//`default_nettype none

module lcd_cdc_a2s #(
    parameter int  SIZE   = 1,
    parameter bit  BYPASS = 0
) (
    input  logic             PCLK,
    input  logic             PRESETn,
    input  logic             sys_clk,
    input  logic             sys_rst_n,
    input  logic [SIZE-1:0]  din_i,
    output logic [SIZE-1:0]  q2_o
);

generate
    if (BYPASS) begin : gen_bypass
        always_ff @(posedge sys_clk or negedge sys_rst_n) begin
            if (!sys_rst_n) q2_o <= '0;
            else            q2_o <= din_i;
        end
    end else begin : gen_sync
        lcd_2ff_sync #(.SIZE(SIZE)) u_sync (
            .clk   (sys_clk),
            .rst_n (sys_rst_n),
            .din_i (din_i),
            .q2_o  (q2_o)
        );
    end
endgenerate

endmodule

