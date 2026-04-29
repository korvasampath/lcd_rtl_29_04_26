`timescale 1ns/1ps
// Module      : lcd_cmd_fifo
// Description : CMD FIFO — apb_clk write side, sys_clk read side.
//               FIFO: 32-bit × 64 entries, async (gray-coded pointers).
//               Each APB write pushes one 32-bit DWORD directly — no shadow register.
//               Header DWORD: [7:0]=CMD_BYTE, [15:8]=PAYLOAD_LEN, [31:16]=reserved.
//               Payload DWORDs: ceil(PAYLOAD_LEN/4), 4 bytes packed LSB-first.
//               Trailing bytes in last payload DWORD are ignored.
//
//               Unpacker FSM (sys_clk):
//                 ST_IDLE     : wait for FIFO non-empty; pop header DWORD (rinc).
//                 ST_HDR_OUT  : output {dc=0, CMD_BYTE}; on cmd_ready_i go to
//                               ST_IDLE (PAYLOAD_LEN=0) or ST_LOAD_PLD.
//                 ST_LOAD_PLD : wait for FIFO non-empty; pop payload DWORD (rinc).
//                 ST_PLD_OUT  : stream payload bytes {dc=1, byte}; on last byte
//                               go to ST_IDLE; on byte_sel=3 go to ST_LOAD_PLD.
//
//               soft_rst_i (1-cycle pulse, sys_clk):
//                 Resets FSM to ST_IDLE. FIFO read pointer is NOT reset.
//                 Remaining FIFO entries are preserved; stale payload DWORDs
//                 will be treated as a new header by the next ST_IDLE pass.
//                 SW must not assert soft_rst mid-command, or must flush and
//                 re-load the CMD FIFO after reset.
//
// Author      : Sampath Korva
// Revision    : 2.0 — 2026-04-29
// Clocks      : apb_clk (write side), sys_clk 400 MHz (read side)
// Resets      : apb_rst_n (write, async active-low), sys_rst_n (read, async active-low)

module lcd_cmd_fifo (
    // Write side — apb_clk domain
    input  logic        apb_clk,
    input  logic        apb_rst_n,
    input  logic        wr_en_i,
    input  logic [31:0] wr_data_i,
    output logic        full_o,
    output logic        half_empty_o,
    output logic [5:0]  level_o,        // DWORD occupancy 0–63

    // Read side — sys_clk domain
    input  logic        sys_clk,
    input  logic        sys_rst_n,
    input  logic        soft_rst_i,
    output logic        cmd_valid_o,
    output logic [8:0]  cmd_data_o,     // {dc_flag, data[7:0]}
    input  logic        cmd_ready_i,
    output logic        empty_o
);

    // -------------------------------------------------------------------------
    // Parameters
    // -------------------------------------------------------------------------
    localparam int ASIZE = 6;   // 2^6 = 64 FIFO entries

    // -------------------------------------------------------------------------
    // Async FIFO signals
    // -------------------------------------------------------------------------
    logic [31:0] fifo_rdata;
    logic        fifo_empty;
    logic        rinc;
    logic        push_en;

    // -------------------------------------------------------------------------
    // Level tracking signals (apb_clk)
    // -------------------------------------------------------------------------
    logic        rinc_tog_r;
    logic        rinc_tog_sync;
    logic        rinc_tog_prev_r;
    logic        pop_pulse;
    logic [5:0]  level_r;

    // -------------------------------------------------------------------------
    // Unpacker FSM signals (sys_clk)
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        ST_IDLE,
        ST_HDR_OUT,
        ST_LOAD_PLD,
        ST_PLD_OUT
    } unpack_t;

    unpack_t    state_r, state_n;
    logic [7:0] cmd_byte_r;
    logic [7:0] payload_len_r;
    logic [7:0] payload_rem_r;
    logic [31:0] dword_r;
    logic [1:0]  byte_sel_r;

    // -------------------------------------------------------------------------
    // Async FIFO — 32-bit × 64 entries
    // Each APB write is one DWORD pushed directly (no shadow register).
    // -------------------------------------------------------------------------
    assign push_en = wr_en_i & ~full_o;

    lcd_async_fifo #(
        .DSIZE (32),
        .ASIZE (ASIZE)
    ) u_fifo (
        .wclk     (apb_clk),
        .wrst_n   (apb_rst_n),
        .wdata_i  (wr_data_i),
        .winc_i   (push_en),
        .wfull_o  (full_o),

        .rclk     (sys_clk),
        .rrst_n   (sys_rst_n),
        .rdata_o  (fifo_rdata),
        .rinc_i   (rinc),
        .rempty_o (fifo_empty)
    );

    // Mask empty_o during soft_rst to suppress stale cmd_valid to Priority MUX
    assign empty_o = fifo_empty | soft_rst_i;

    // -------------------------------------------------------------------------
    // Level tracking — apb_clk domain
    // Toggle-synchronize rinc (sys_clk) → pop_pulse (apb_clk).
    // -------------------------------------------------------------------------
    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) rinc_tog_r <= 1'b0;
        else            rinc_tog_r <= rinc_tog_r ^ rinc;
    end

    lcd_2ff_sync #(.SIZE(1)) u_sync_rinc (
        .clk   (apb_clk),
        .rst_n (apb_rst_n),
        .din_i (rinc_tog_r),
        .q2_o  (rinc_tog_sync)
    );

    always_ff @(posedge apb_clk or negedge apb_rst_n) begin
        if (!apb_rst_n) rinc_tog_prev_r <= 1'b0;
        else            rinc_tog_prev_r <= rinc_tog_sync;
    end

    assign pop_pulse = rinc_tog_sync ^ rinc_tog_prev_r;

    always_ff @(posedge apb_clk or negedge apb_rst_n) begin
        if (!apb_rst_n) level_r <= '0;
        else case ({push_en, pop_pulse})
            2'b10:   level_r <= level_r + 6'd1;
            2'b01:   level_r <= level_r - 6'd1;
            default: level_r <= level_r;
        endcase
    end

    assign level_o      = level_r;
    assign half_empty_o = (level_r <= 6'd32);

    // -------------------------------------------------------------------------
    // Unpacker FSM — state register (sys_clk)
    // -------------------------------------------------------------------------
    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n || soft_rst_i)
            state_r <= ST_IDLE;
        else
            state_r <= state_n;
    end

    // -------------------------------------------------------------------------
    // Unpacker data registers (sys_clk)
    // -------------------------------------------------------------------------
    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n || soft_rst_i) begin
            cmd_byte_r    <= '0;
            payload_len_r <= '0;
            payload_rem_r <= '0;
            dword_r       <= '0;
            byte_sel_r    <= '0;
        end else begin
            case (state_r)
                ST_IDLE: begin
                    if (!fifo_empty) begin
                        cmd_byte_r    <= fifo_rdata[7:0];
                        payload_len_r <= fifo_rdata[15:8];
                        payload_rem_r <= fifo_rdata[15:8];
                    end
                end

                ST_LOAD_PLD: begin
                    if (!fifo_empty) begin
                        dword_r    <= fifo_rdata;
                        byte_sel_r <= 2'd0;
                    end
                end

                ST_PLD_OUT: begin
                    if (cmd_ready_i) begin
                        payload_rem_r <= payload_rem_r - 8'd1;
                        if (byte_sel_r != 2'd3)
                            byte_sel_r <= byte_sel_r + 2'd1;
                    end
                end

                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Next-state logic
    // -------------------------------------------------------------------------
    always_comb begin
        state_n = state_r;
        case (state_r)
            ST_IDLE: begin
                if (!fifo_empty)
                    state_n = ST_HDR_OUT;
            end

            ST_HDR_OUT: begin
                if (cmd_ready_i) begin
                    if (payload_len_r == 8'd0)
                        state_n = ST_IDLE;
                    else
                        state_n = ST_LOAD_PLD;
                end
            end

            ST_LOAD_PLD: begin
                if (!fifo_empty)
                    state_n = ST_PLD_OUT;
            end

            ST_PLD_OUT: begin
                if (cmd_ready_i) begin
                    if (payload_rem_r == 8'd1)
                        state_n = ST_IDLE;
                    else if (byte_sel_r == 2'd3)
                        state_n = ST_LOAD_PLD;
                end
            end

            default: state_n = ST_IDLE;
        endcase
    end

    // -------------------------------------------------------------------------
    // rinc — pop header in ST_IDLE, pop payload DWORD in ST_LOAD_PLD
    // -------------------------------------------------------------------------
    assign rinc = ((state_r == ST_IDLE)     & ~fifo_empty)
                | ((state_r == ST_LOAD_PLD) & ~fifo_empty);

    // -------------------------------------------------------------------------
    // Output assignments
    // -------------------------------------------------------------------------
    assign cmd_valid_o = ((state_r == ST_HDR_OUT) | (state_r == ST_PLD_OUT))
                       & ~soft_rst_i;

    always_comb begin
        if (state_r == ST_HDR_OUT) begin
            cmd_data_o = {1'b0, cmd_byte_r};
        end else begin
            case (byte_sel_r)
                2'd0:    cmd_data_o = {1'b1, dword_r[7:0]};
                2'd1:    cmd_data_o = {1'b1, dword_r[15:8]};
                2'd2:    cmd_data_o = {1'b1, dword_r[23:16]};
                default: cmd_data_o = {1'b1, dword_r[31:24]};
            endcase
        end
    end

endmodule
