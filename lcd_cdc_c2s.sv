// Module      : lcd_cdc_c2s
// Description : Level signal synchronizer — sck_pll → sys_clk.
//               No BYPASS — sck_pll is always a separate clock from sys_clk.
// Author      : Sampath Korva
`timescale 1ns/1ps

module lcd_cdc_c2s #(
    parameter int SIZE = 1
) (
    input  logic             sck_pll,
    input  logic             spi_rst_n,
    input  logic             sys_clk,
    input  logic             sys_rst_n,
    input  logic [SIZE-1:0]  din_i,
    output logic [SIZE-1:0]  q2_o
);

lcd_2ff_sync #(.SIZE(SIZE)) u_sync (
    .clk   (sys_clk),
    .rst_n (sys_rst_n),
    .din_i (din_i),
    .q2_o  (q2_o)
);

endmodule

