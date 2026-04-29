// Module      : lcd_cdc_c2a
// Description : Level signal synchronizer — sck_pll → PCLK.
//               No BYPASS — sck_pll is always a separate clock from PCLK.
// Author      : Sampath Korva
`timescale 1ns/1ps

module lcd_cdc_c2a #(
    parameter int SIZE = 1
) (
    input  logic             sck_pll,
    input  logic             spi_rst_n,
    input  logic             PCLK,
    input  logic             PRESETn,
    input  logic [SIZE-1:0]  din_i,
    output logic [SIZE-1:0]  q2_o
);

lcd_2ff_sync #(.SIZE(SIZE)) u_sync (
    .clk   (PCLK),
    .rst_n (PRESETn),
    .din_i (din_i),
    .q2_o  (q2_o)
);

endmodule

