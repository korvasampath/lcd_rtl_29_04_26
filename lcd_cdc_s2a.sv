// Module      : lcd_cdc_s2a
// Description : Level signal synchronizer — sys_clk → PCLK.
//               BYPASS=0 (default): full 2-FF sync (CDC_EN=1 mode).
//               BYPASS=1: single register stage (CDC_EN=0, sys_clk=PCLK same net).
// Author      : Sampath Korva
`timescale 1ns/1ps

module lcd_cdc_s2a #(
    parameter int  SIZE   = 1,
    parameter bit  BYPASS = 0
) (
    input  logic             sys_clk,
    input  logic             sys_rst_n,
    input  logic             PCLK,
    input  logic             PRESETn,
    input  logic [SIZE-1:0]  din_i,
    output logic [SIZE-1:0]  q2_o
);

generate
    if (BYPASS) begin : gen_bypass
        always_ff @(posedge PCLK or negedge PRESETn) begin
            if (!PRESETn) q2_o <= '0;
            else          q2_o <= din_i;
        end
    end else begin : gen_sync
        lcd_2ff_sync #(.SIZE(SIZE)) u_sync (
            .clk   (PCLK),
            .rst_n (PRESETn),
            .din_i (din_i),
            .q2_o  (q2_o)
        );
    end
endgenerate

endmodule

