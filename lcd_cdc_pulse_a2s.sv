// Module      : lcd_cdc_pulse_a2s
// Description : HWC level → sys_clk 1-cycle pulse + PCLK clear feedback.
//               din_i: HWC register bit (PCLK domain, SW writes 1, HW clears).
//               pulse_o: 1-cycle rising-edge pulse in sys_clk domain.
//               clr_o: feedback to register _clr_i input in PCLK domain.
//
//               BYPASS=0: full 2-FF sync on both forward and feedback paths.
//               BYPASS=1: single register stage (CDC_EN=0, PCLK=sys_clk same net).
// Author      : Sampath Korva
`timescale 1ns/1ps

module lcd_cdc_pulse_a2s #(
    parameter bit BYPASS = 0
) (
    input  logic  PCLK,
    input  logic  PRESETn,
    input  logic  sys_clk,
    input  logic  sys_rst_n,
    input  logic  din_i,     // HWC level from PCLK domain
    output logic  pulse_o,   // 1-cycle pulse in sys_clk domain
    output logic  clr_o      // clr feedback in PCLK domain
);

// -------------------------------------------------------------------------
// Forward path: PCLK → sys_clk
// -------------------------------------------------------------------------
logic fwd_sync;

generate
    if (BYPASS) begin : gen_fwd_bypass
        always_ff @(posedge sys_clk or negedge sys_rst_n) begin
            if (!sys_rst_n) fwd_sync <= 1'b0;
            else            fwd_sync <= din_i;
        end
    end else begin : gen_fwd_sync
        lcd_2ff_sync #(.SIZE(1)) u_fwd (
            .clk   (sys_clk),
            .rst_n (sys_rst_n),
            .din_i (din_i),
            .q2_o  (fwd_sync)
        );
    end
endgenerate

// Rising-edge detect in sys_clk domain
logic fwd_prev_r;
always_ff @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) fwd_prev_r <= 1'b0;
    else            fwd_prev_r <= fwd_sync;
end
assign pulse_o = fwd_sync & ~fwd_prev_r;

// -------------------------------------------------------------------------
// Feedback path: fwd_sync → PCLK (drives clr_o to clear the HWC register bit)
// -------------------------------------------------------------------------
generate
    if (BYPASS) begin : gen_clr_bypass
        always_ff @(posedge PCLK or negedge PRESETn) begin
            if (!PRESETn) clr_o <= 1'b0;
            else          clr_o <= fwd_sync;
        end
    end else begin : gen_clr_sync
        lcd_2ff_sync #(.SIZE(1)) u_clr (
            .clk   (PCLK),
            .rst_n (PRESETn),
            .din_i (fwd_sync),
            .q2_o  (clr_o)
        );
    end
endgenerate

endmodule

