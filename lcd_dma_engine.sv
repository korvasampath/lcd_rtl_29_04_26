// Module      : lcd_dma_engine
// Description : AXI4 read-only master. Fetches one full frame from system
//               memory and streams pixel words to the ping-pong buffer.
//               FSM: IDLE → ADDR → AR_PHASE → R_PHASE → NEXT_ROW.
//               One AXI burst per row (arlen = stride/4 - 1).
//               AXI R channel is stalled when pp_ctrl is busy.
//               On RRESP error: completes current burst, fires axi_err_irq,
//               aborts frame (→ IDLE).
// Author      : Sampath Korva
// Clock       : sys_clk (400 MHz)
// Reset       : sys_rst_n — active-low asynchronous
`timescale 1ns/1ps

module lcd_dma_engine #(
    parameter int LINE_WORDS = 120,
    parameter int ADDR_W     = $clog2(LINE_WORDS),
    parameter int TOTAL_ROWS = 320
) (
    input  logic              sys_clk,
    input  logic              sys_rst_n,
    input  logic              soft_rst_i,

    // Frame trigger — 1-cycle pulse, sys_clk domain
    input  logic              frame_trigger_i,

    // Config — programmed from PCLK domain while DMA is IDLE (no CDC needed)
    input  logic [31:0]       fb0_addr_i,
    input  logic [31:0]       fb1_addr_i,
    input  logic              fb_sel_i,      // 0 = FB0, 1 = FB1
    input  logic [15:0]       stride_i,      // bytes per row (must be multiple of 4)

    // AXI4 read address channel
    output logic [3:0]        m_arid_o,
    output logic [31:0]       m_araddr_o,
    output logic [7:0]        m_arlen_o,
    output logic [2:0]        m_arsize_o,
    output logic [1:0]        m_arburst_o,
    output logic              m_arvalid_o,
    input  logic              m_arready_i,

    // AXI4 read data channel
    input  logic [3:0]        m_rid_i,
    input  logic [31:0]       m_rdata_i,
    input  logic [1:0]        m_rresp_i,
    input  logic              m_rlast_i,
    input  logic              m_rvalid_i,
    output logic              m_rready_o,

    // Ping-pong buffer write interface (sys_clk domain)
    output logic              pp_wr_en_o,
    input  logic              pp_wr_busy_i,
    output logic [ADDR_W-1:0] pp_wr_addr_o,
    output logic [31:0]       pp_wr_data_o,

    // Status / IRQ — 1-cycle pulses, sys_clk domain
    output logic              active_pixel_burst_o,
    output logic              frame_done_irq_o,
    output logic              axi_err_irq_o,
    output logic [31:0]       err_addr_o       // row address when AXI error fired; valid same cycle as axi_err_irq_o
);

localparam logic [1:0] AXI_OKAY = 2'b00;

// -------------------------------------------------------------------------
// FSM
// -------------------------------------------------------------------------
typedef enum logic [2:0] {
    DMA_IDLE     = 3'd0,
    DMA_ADDR     = 3'd1,
    DMA_AR_PHASE = 3'd2,
    DMA_R_PHASE  = 3'd3,
    DMA_NEXT_ROW = 3'd4
} dma_state_t;

dma_state_t        dma_state_r;

logic [31:0]       ar_addr_r;     // AXI read byte address for current row
logic [15:0]       stride_r;      // latched stride (bytes per row)
logic [7:0]        arlen_r;       // latched burst length (beats - 1)
logic [11:0]       row_cnt_r;     // rows remaining in frame
logic [ADDR_W-1:0] wr_addr_r;    // word offset into pp_ctrl for current row
logic              axi_err_r;    // RRESP error seen in current row

// -------------------------------------------------------------------------
// Combinational helper
// -------------------------------------------------------------------------
// R beat is accepted when R is valid AND pp_ctrl has room
logic r_beat;
assign r_beat = m_rvalid_i & ~pp_wr_busy_i & (dma_state_r == DMA_R_PHASE);

// -------------------------------------------------------------------------
// AXI static outputs (fixed for all transactions)
// -------------------------------------------------------------------------
assign m_arid_o    = 4'h0;
assign m_arsize_o  = 3'd2;    // 4 bytes per beat
assign m_arburst_o = 2'b01;   // INCR

// -------------------------------------------------------------------------
// AXI dynamic outputs
// -------------------------------------------------------------------------
assign m_araddr_o  = ar_addr_r;
assign m_arlen_o   = arlen_r;
assign m_arvalid_o = (dma_state_r == DMA_AR_PHASE);
assign m_rready_o  = (dma_state_r == DMA_R_PHASE) & ~pp_wr_busy_i;

// -------------------------------------------------------------------------
// Ping-pong write outputs (combinational — data flows directly from AXI R)
// -------------------------------------------------------------------------
assign pp_wr_en_o   = r_beat;
assign pp_wr_addr_o = wr_addr_r;
assign pp_wr_data_o = m_rdata_i;

// -------------------------------------------------------------------------
// IRQ / status (1-cycle combinational pulses from FSM state)
// -------------------------------------------------------------------------
assign active_pixel_burst_o = (dma_state_r != DMA_IDLE);

// frame_done: last row completing in NEXT_ROW (row_cnt_r == 1 before decrement)
assign frame_done_irq_o = (dma_state_r == DMA_NEXT_ROW) & (row_cnt_r == 12'd1);

// axi_err: last beat of burst received with error — abort frame this cycle
assign axi_err_irq_o = r_beat & m_rlast_i & (axi_err_r | (m_rresp_i != AXI_OKAY));

// err_addr: stable row address; top-level latches into LCD_ERR_ADDR on axi_err_irq_o pulse
assign err_addr_o = ar_addr_r;

// -------------------------------------------------------------------------
// Sequential FSM
// -------------------------------------------------------------------------
always_ff @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n || soft_rst_i) begin
        dma_state_r <= DMA_IDLE;
        ar_addr_r   <= '0;
        stride_r    <= '0;
        arlen_r     <= '0;
        row_cnt_r   <= '0;
        wr_addr_r   <= '0;
        axi_err_r   <= 1'b0;
    end else begin
        case (dma_state_r)

            DMA_IDLE: begin
                if (frame_trigger_i) begin
                    ar_addr_r   <= fb_sel_i ? fb1_addr_i : fb0_addr_i;
                    stride_r    <= stride_i;
                    row_cnt_r   <= 12'(TOTAL_ROWS);
                    wr_addr_r   <= '0;
                    axi_err_r   <= 1'b0;
                    dma_state_r <= DMA_ADDR;
                end
            end

            // 1-cycle setup: compute arlen from stride
            DMA_ADDR: begin
                arlen_r     <= stride_r[9:2] - 8'd1;  // stride/4 - 1 beats
                dma_state_r <= DMA_AR_PHASE;
            end

            DMA_AR_PHASE: begin
                if (m_arready_i)
                    dma_state_r <= DMA_R_PHASE;
            end

            DMA_R_PHASE: begin
                if (r_beat) begin
                    wr_addr_r <= wr_addr_r + {{(ADDR_W-1){1'b0}}, 1'b1};

                    if (m_rresp_i != AXI_OKAY)
                        axi_err_r <= 1'b1;

                    if (m_rlast_i) begin
                        // Error: abort frame; axi_err_irq_o pulses this cycle
                        if (axi_err_r | (m_rresp_i != AXI_OKAY)) begin
                            dma_state_r <= DMA_IDLE;
                        end else begin
                            dma_state_r <= DMA_NEXT_ROW;
                        end
                    end
                end
            end

            // 1-cycle state: advance address, decrement row counter
            DMA_NEXT_ROW: begin
                ar_addr_r <= ar_addr_r + {16'b0, stride_r};
                wr_addr_r <= '0;
                axi_err_r <= 1'b0;

                if (row_cnt_r == 12'd1) begin
                    // frame_done_irq_o pulses this cycle
                    row_cnt_r   <= '0;
                    dma_state_r <= DMA_IDLE;
                end else begin
                    row_cnt_r   <= row_cnt_r - 12'd1;
                    dma_state_r <= DMA_AR_PHASE;
                end
            end

            default: dma_state_r <= DMA_IDLE;
        endcase
    end
end

endmodule

