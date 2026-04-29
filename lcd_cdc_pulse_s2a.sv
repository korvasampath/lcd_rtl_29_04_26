// Module      : lcd_cdc_pulse_s2a
// Description : Toggle synchronizer — sys_clk 1-cycle pulse → PCLK 1-cycle pulse.
//               Converts a sys_clk pulse to a toggle edge, syncs to PCLK, then
//               edge-detects back to a 1-cycle pulse. No pulse is lost as long as
//               pulses are spaced at least 2 PCLK cycles apart after sync latency.
//
//               BYPASS=0: full 2-FF sync (CDC_EN=1 mode).
//               BYPASS=1: single register stage (CDC_EN=0, sys_clk=PCLK same net).
// Author      : Sampath Korva
`timescale 1ns/1ps

module lcd_cdc_pulse_s2a #(
    parameter bit BYPASS = 0
) (
    input  logic  sys_clk,
    input  logic  sys_rst_n,
    input  logic  PCLK,
    input  logic  PRESETn,
    input  logic  pulse_i,   // 1-cycle pulse in sys_clk domain
    output logic  pulse_o    // 1-cycle pulse in PCLK domain
);

// -------------------------------------------------------------------------
// Toggle register in sys_clk domain
// -------------------------------------------------------------------------
logic toggle_r;
always_ff @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) toggle_r <= 1'b0;
    else            toggle_r <= toggle_r ^ pulse_i;
end

// -------------------------------------------------------------------------
// Sync toggle to PCLK domain
// -------------------------------------------------------------------------
logic toggle_sync;

generate
    if (BYPASS) begin : gen_bypass
        always_ff @(posedge PCLK or negedge PRESETn) begin
            if (!PRESETn) toggle_sync <= 1'b0;
            else          toggle_sync <= toggle_r;
        end
    end else begin : gen_sync
        lcd_2ff_sync #(.SIZE(1)) u_sync (
            .clk   (PCLK),
            .rst_n (PRESETn),
            .din_i (toggle_r),
            .q2_o  (toggle_sync)
        );
    end
endgenerate

// -------------------------------------------------------------------------
// Edge detect in PCLK domain → 1-cycle pulse out
// -------------------------------------------------------------------------
logic toggle_prev_r;
always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) toggle_prev_r <= 1'b0;
    else          toggle_prev_r <= toggle_sync;
end
assign pulse_o = toggle_sync ^ toggle_prev_r;

endmodule

