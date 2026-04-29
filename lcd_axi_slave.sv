// Module      : lcd_axi_slave
// Description : AXI4 write-only slave. Converts AXI4 INCR/FIXED/WRAP burst
//               writes into ping-pong buffer word writes. Supports AW+W+B
//               channels only. No read channels.
// Author      : Sampath Korva
`timescale 1ns / 1ps

module lcd_axi_slave #(
    parameter int ADDR_W = 7,   // ping-pong word address width ($clog2(LINE_WORDS))
    parameter int ID_W   = 4    // AXI ID width
) (
    input  wire               sys_clk,
    input  wire               sys_rst_n,

    // AXI4 write address channel
    input  wire  [ID_W-1:0]   s_awid,
    input  wire  [31:0]       s_awaddr,
    input  wire  [7:0]        s_awlen,
    input  wire  [2:0]        s_awsize,
    input  wire  [1:0]        s_awburst,
    input  wire               s_awvalid,
    output logic              s_awready,

    // AXI4 write data channel
    input  wire  [31:0]       s_wdata,
    input  wire  [3:0]        s_wstrb,    // accepted but not forwarded (pp_ctrl always full-word)
    input  wire               s_wlast,    // accepted but not used (beats tracked internally)
    input  wire               s_wvalid,
    output logic              s_wready,

    // AXI4 write response channel
    output logic [ID_W-1:0]   s_bid,
    output logic [1:0]        s_bresp,
    output logic              s_bvalid,
    input  wire               s_bready,

    // Ping-pong buffer write interface (sys_clk domain)
    output logic              pp_wr_en_o,
    input  wire               pp_wr_busy_i,    // 1 = pp_ctrl full, cannot accept write
    output logic [ADDR_W-1:0] pp_wr_addr_o,
    output logic [31:0]       pp_wr_data_o
);

localparam logic [1:0] AXI_OKAY   = 2'b00;
localparam logic [1:0] AXI_SLVERR = 2'b10;

// -------------------------------------------------------------------------
// FSM
// -------------------------------------------------------------------------
typedef enum logic [1:0] {
    WR_IDLE  = 2'd0,
    WR_BURST = 2'd1,
    WR_RESP  = 2'd2
} wr_state_t;

// -------------------------------------------------------------------------
// Burst address helper functions
// -------------------------------------------------------------------------
function automatic logic [31:0] burst_next_addr (
    input logic [31:0] addr,
    input logic [2:0]  size,
    input logic [1:0]  burst,
    input logic [7:0]  len
);
    logic [31:0] incr, wrap_sz, wrap_mask, wrap_base;
    incr      = 32'd1 << size;
    wrap_sz   = (32'(len) + 32'd1) << size;
    wrap_mask = wrap_sz - 32'd1;
    wrap_base = addr & ~wrap_mask;
    case (burst)
        2'b00:   return addr;
        2'b01:   return addr + incr;
        2'b10:   return wrap_base | ((addr + incr) & wrap_mask);
        default: return addr;
    endcase
endfunction

function automatic logic burst_ok (
    input logic [31:0] addr,
    input logic [2:0]  size,
    input logic [7:0]  len,
    input logic [1:0]  burst
);
    logic [31:0] incr;
    incr = 32'd1 << size;
    case (burst)
        2'b00, 2'b01: return 1'b1;
        2'b10:        return ((len == 8'd1) | (len == 8'd3) |
                              (len == 8'd7) | (len == 8'd15)) &
                             ((addr & (incr - 32'd1)) == 32'd0);
        default:      return 1'b0;
    endcase
endfunction

// -------------------------------------------------------------------------
// Registers
// -------------------------------------------------------------------------
wr_state_t       wr_state_r,  wr_state_n;
logic [ID_W-1:0] wr_id_r,     wr_id_n;
logic [31:0]     wr_addr_r,   wr_addr_n;
logic [7:0]      wr_len_r,    wr_len_n;
logic [8:0]      wr_beats_r,  wr_beats_n;
logic [2:0]      wr_size_r,   wr_size_n;
logic [1:0]      wr_burst_r,  wr_burst_n;
logic            wr_err_r,    wr_err_n;

logic [ID_W-1:0] bid_r,    bid_n;
logic [1:0]      bresp_r,  bresp_n;
logic            bvalid_r, bvalid_n;

// one-beat write buffer: holds one word while waiting for pp_ctrl to be ready
logic              pp_en_r,   pp_en_n;
logic [ADDR_W-1:0] pp_addr_r, pp_addr_n;
logic [31:0]       pp_data_r, pp_data_n;
logic              pp_last_r, pp_last_n;   // set on last beat of burst

// -------------------------------------------------------------------------
// Combinational signals
// -------------------------------------------------------------------------
logic [ADDR_W-1:0] wr_addr_word;
logic              pp_buf_rdy;
logic              beat_accepted;
logic              buf_accepted;
logic [2:0]        wr_size_clamped;

// word address: AXI byte address → pp_ctrl word address (drop 2 byte-offset LSBs)
assign wr_addr_word  = wr_addr_r[ADDR_W+1:2];

assign pp_buf_rdy    = ~pp_en_r | ~pp_wr_busy_i;       // buffer slot free or just drained
assign beat_accepted = s_wvalid & s_wready;
assign buf_accepted  = pp_en_r & ~pp_wr_busy_i;        // buffered beat draining to pp_ctrl

// AXI4 max word size is 4 bytes → clamp awsize to 2
assign wr_size_clamped = (s_awsize < 3'd2) ? s_awsize : 3'd2;

// AXI channel outputs
assign s_awready = (wr_state_r == WR_IDLE);
assign s_wready  = (wr_state_r == WR_BURST) & (wr_beats_r != 9'd0) & pp_buf_rdy;
assign s_bid     = bid_r;
assign s_bresp   = bresp_r;
assign s_bvalid  = bvalid_r;

// pp_ctrl write outputs
assign pp_wr_en_o   = pp_en_r;
assign pp_wr_addr_o = pp_addr_r;
assign pp_wr_data_o = pp_data_r;

// -------------------------------------------------------------------------
// Next-state logic
// -------------------------------------------------------------------------
always_comb begin
    wr_state_n = wr_state_r;
    wr_id_n    = wr_id_r;
    wr_addr_n  = wr_addr_r;
    wr_len_n   = wr_len_r;
    wr_beats_n = wr_beats_r;
    wr_size_n  = wr_size_r;
    wr_burst_n = wr_burst_r;
    wr_err_n   = wr_err_r;

    bid_n    = bid_r;
    bresp_n  = bresp_r;
    bvalid_n = bvalid_r;

    pp_en_n   = pp_en_r;
    pp_addr_n = pp_addr_r;
    pp_data_n = pp_data_r;
    pp_last_n = pp_last_r;

    // drain one-beat write buffer into pp_ctrl (runs regardless of FSM state)
    if (buf_accepted) begin
        pp_en_n   = 1'b0;
        pp_last_n = 1'b0;
        if (pp_last_r) begin
            bid_n      = wr_id_r;
            bresp_n    = wr_err_r ? AXI_SLVERR : AXI_OKAY;
            bvalid_n   = 1'b1;
            wr_state_n = WR_RESP;
        end
    end

    case (wr_state_r)
        WR_IDLE: begin
            if (s_awvalid) begin
                wr_id_n    = s_awid;
                wr_addr_n  = s_awaddr;
                wr_len_n   = s_awlen;
                wr_beats_n = {1'b0, s_awlen} + 9'd1;
                wr_size_n  = wr_size_clamped;
                wr_burst_n = s_awburst;
                wr_err_n   = ~burst_ok(s_awaddr, wr_size_clamped, s_awlen, s_awburst);
                wr_state_n = WR_BURST;
            end
        end

        WR_BURST: begin
            if (beat_accepted) begin
                if (~wr_err_r) begin
                    pp_en_n   = 1'b1;
                    pp_addr_n = wr_addr_word;
                    pp_data_n = s_wdata;
                    pp_last_n = (wr_beats_r == 9'd1);
                end

                wr_beats_n = wr_beats_r - 9'd1;

                if (wr_burst_r != 2'b00)
                    wr_addr_n = burst_next_addr(wr_addr_r, wr_size_r, wr_burst_r, wr_len_r);

                // error burst: generate SLVERR response on last beat without buffering
                if (wr_err_r && (wr_beats_r == 9'd1)) begin
                    bid_n      = wr_id_r;
                    bresp_n    = AXI_SLVERR;
                    bvalid_n   = 1'b1;
                    wr_state_n = WR_RESP;
                end
            end
        end

        WR_RESP: begin
            if (bvalid_r && s_bready) begin
                bvalid_n   = 1'b0;
                bresp_n    = AXI_OKAY;
                wr_err_n   = 1'b0;
                wr_state_n = WR_IDLE;
            end
        end

        default: wr_state_n = WR_IDLE;
    endcase
end

// -------------------------------------------------------------------------
// Sequential registers — async active-low reset
// -------------------------------------------------------------------------
always_ff @(posedge sys_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        wr_state_r <= WR_IDLE;
        wr_id_r    <= '0;
        wr_addr_r  <= '0;
        wr_len_r   <= '0;
        wr_beats_r <= '0;
        wr_size_r  <= '0;
        wr_burst_r <= '0;
        wr_err_r   <= 1'b0;
        bid_r      <= '0;
        bresp_r    <= AXI_OKAY;
        bvalid_r   <= 1'b0;
        pp_en_r    <= 1'b0;
        pp_addr_r  <= '0;
        pp_data_r  <= '0;
        pp_last_r  <= 1'b0;
    end else begin
        wr_state_r <= wr_state_n;
        wr_id_r    <= wr_id_n;
        wr_addr_r  <= wr_addr_n;
        wr_len_r   <= wr_len_n;
        wr_beats_r <= wr_beats_n;
        wr_size_r  <= wr_size_n;
        wr_burst_r <= wr_burst_n;
        wr_err_r   <= wr_err_n;
        bid_r      <= bid_n;
        bresp_r    <= bresp_n;
        bvalid_r   <= bvalid_n;
        pp_en_r    <= pp_en_n;
        pp_addr_r  <= pp_addr_n;
        pp_data_r  <= pp_data_n;
        pp_last_r  <= pp_last_n;
    end
end

endmodule

