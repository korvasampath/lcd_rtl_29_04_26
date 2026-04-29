`timescale 1ns/1ps
// Module      : lcd_pp_ctrl
// Description : Ping-Pong Buffer Controller. Entirely sys_clk domain - no CDC.
//               Two single-port SRAM banks (A and B). Per-buffer 4-state FSM:
//               EMPTY → FILLING → FULL → DRAINING.
//               EMPTY→FULL shortcut when LINE_WORDS=1 (single write fills the line).
//               Unpack block: 32-bit SRAM word → 4 bytes ({dc_flag=1, data[7:0]}).
//               1-cycle SRAM read latency → 1-cycle bubble per word (invisible at SPI rate).
//               HW auto-swap or SW-controlled swap via buf_swap_mode_i.
//               Synchronous reset (rst_n active-low sync) + any_flush (soft_rst_i | buf_flush_i).
// Author      : Sampath Korva
// Revision    : 2.0 - 2026-04-22
// Clock       : clk (sys_clk 400 MHz)
// Reset       : rst_n - active-low synchronous

module lcd_pp_ctrl #(
    parameter  int LINE_WORDS = 120,
    parameter  int ADDR_W     = $clog2(LINE_WORDS)
)(
    // Clock / Reset
    input  logic             clk,
    input  logic             rst_n,
    input  logic             soft_rst_i,
    input  logic             buf_flush_i,

    // Write side (from DMA engine or AXI slave, muxed at top level)
    input  logic             wr_en_i,
    input  logic [ADDR_W-1:0] wr_addr_i,
    input  logic [31:0]      wr_data_i,
    output logic             wr_buf_sel_o,
    output logic             wr_busy_o,

    // Read side → Priority MUX
    output logic             pp_valid_o,
    output logic [8:0]       pp_data_o,      // {1'b1, data[7:0]} - dc_flag always 1
    input  logic             pp_ready_i,

    // Config (from register block)
    input  logic             buf_swap_mode_i,  // 0=HW auto-swap, 1=SW swap
    input  logic             sw_buf_wr_sel_i,  // SW mode: selects write buffer (0=A, 1=B)
    input  logic [ADDR_W:0]  line_words_i,     // active line width in 32-bit words
    input  logic             byte_swap_i,      // 0=LSByte first (GC9306x native), 1=MSByte first

    // Status → LCD_LINEBUF_STATUS register
    output logic             buf_a_full_o,
    output logic             buf_b_full_o,
    output logic             buf_a_empty_o,
    output logic             buf_b_empty_o,
    output logic             active_wr_buf_o,
    output logic             active_rd_buf_o,

    // IRQ → IRQ controller
    output logic             buf_empty_irq_o   // 1-cycle pulse on DRAINING → EMPTY
);

    // -------------------------------------------------------------------------
    // Parameters / localparams
    // -------------------------------------------------------------------------
    localparam int DEPTH = LINE_WORDS;

    // -------------------------------------------------------------------------
    // Buffer state enum
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        EMPTY    = 2'b00,
        FILLING  = 2'b01,
        FULL     = 2'b10,
        DRAINING = 2'b11
    } buf_state_t;

    // -------------------------------------------------------------------------
    // Internal signals
    // -------------------------------------------------------------------------

    // Flush / reset
    logic any_flush;
    assign any_flush = soft_rst_i | buf_flush_i;

    // Buffer state registers and next-state signals
    buf_state_t buf_a_state_r, buf_b_state_r;
    buf_state_t buf_a_next,    buf_b_next;

    // Buf select registers
    logic wr_buf_sel_r;   // 0=A is write buffer, 1=B is write buffer
    logic rd_buf_sel_r;   // 0=A is read buffer,  1=B is read buffer

    // Current wr/rd buffer states (combinational)
    buf_state_t wr_buf_state, rd_buf_state;
    assign wr_buf_state = wr_buf_sel_r ? buf_b_state_r : buf_a_state_r;
    assign rd_buf_state = rd_buf_sel_r ? buf_b_state_r : buf_a_state_r;

    // Next buf select values (combinational - used for swap detection + FULL→DRAINING)
    logic wr_buf_sel_next, rd_buf_sel_next;

    // Swap detection
    logic swap_event;
    assign swap_event = (wr_buf_sel_r != wr_buf_sel_next) & ~any_flush;

    // FULL→DRAINING triggers
    logic a_starts_draining, b_starts_draining;
    assign a_starts_draining = (rd_buf_sel_next == 1'b0) & (rd_buf_sel_r != 1'b0);
    assign b_starts_draining = (rd_buf_sel_next == 1'b1) & (rd_buf_sel_r != 1'b1);

    // Write counter and line_words latch
    logic [ADDR_W:0] wr_cnt_r;
    logic [ADDR_W:0] line_words_latched_r;

    // Write enable gated by not-full
    logic wr_en_safe;
    assign wr_en_safe = wr_en_i & (wr_buf_state != FULL);

    // Write full detection (combinational on next count)
    logic [ADDR_W:0] wr_cnt_next;
    logic            wr_full_det;
    assign wr_cnt_next = swap_event ? {{ADDR_W{1'b0}}, wr_en_safe}
                                    : (wr_cnt_r + {{ADDR_W{1'b0}}, wr_en_safe});
    assign wr_full_det = wr_en_safe & (wr_cnt_next == line_words_latched_r);

    // Unpack counters
    logic [ADDR_W-1:0] rd_word_cnt_r;
    logic [1:0]        byte_cnt_r;
    logic              data_valid_r;    // 1 = sram_rdata pipeline is valid

    // Last word index for drain_done detection
    logic [ADDR_W-1:0] last_word_idx;
    assign last_word_idx = line_words_latched_r[ADDR_W-1:0] - 1'b1;

    // Unpack consume events
    logic consume_en;
    logic consume_last_byte;
    assign consume_en        = pp_valid_o & pp_ready_i;
    assign consume_last_byte = consume_en & (byte_cnt_r == 2'd3);

    // Drain done: last byte of last word consumed
    logic drain_done;
    assign drain_done = consume_last_byte & (rd_word_cnt_r == last_word_idx);

    // SRAM signals
    logic [ADDR_W-1:0] addr_a,    addr_b;
    logic              wen_a,     wen_b;
    logic              ren_a,     ren_b;
    logic [31:0]       sram_rdata_a, sram_rdata_b;
    logic [31:0]       sram_rdata;
    logic              rd_en;

    // -------------------------------------------------------------------------
    // Next buf select logic
    // -------------------------------------------------------------------------
    always_comb begin
        if (buf_swap_mode_i) begin
            // SW mode: wr_buf driven by SW register, rd_buf = complement
            wr_buf_sel_next = sw_buf_wr_sel_i;
            rd_buf_sel_next = ~sw_buf_wr_sel_i;
        end else begin
            // HW auto-swap mode
            if (any_flush) begin
                wr_buf_sel_next = 1'b0;
                rd_buf_sel_next = 1'b1;
            end else if ((wr_buf_state == FULL) & (rd_buf_state == EMPTY)) begin
                // Swap condition met
                wr_buf_sel_next = ~wr_buf_sel_r;
                rd_buf_sel_next = ~rd_buf_sel_r;
            end else begin
                wr_buf_sel_next = wr_buf_sel_r;
                rd_buf_sel_next = rd_buf_sel_r;
            end
        end
    end
    
    

    // -------------------------------------------------------------------------
    // Buf select registers
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n || any_flush) begin
            wr_buf_sel_r <= 1'b0;
            rd_buf_sel_r <= 1'b1;
        end else begin
            wr_buf_sel_r <= wr_buf_sel_next;
            rd_buf_sel_r <= rd_buf_sel_next;
        end
    end

    // -------------------------------------------------------------------------
    // Buffer state FSM - combinational next-state logic
    // -------------------------------------------------------------------------
    always_comb begin
        buf_a_next = buf_a_state_r;
        case (buf_a_state_r)
            EMPTY:   if (~wr_buf_sel_r & wr_en_safe) begin
                         // LINE_WORDS=1: first write is also last - skip FILLING
                         if (wr_full_det) buf_a_next = FULL;
                         else             buf_a_next = FILLING;
                     end
            FILLING:  if (~wr_buf_sel_r & wr_full_det)  buf_a_next = FULL;
            FULL:     if (a_starts_draining)             buf_a_next = DRAINING;
            DRAINING: if (drain_done & ~rd_buf_sel_r)    buf_a_next = EMPTY;
            default:                                     buf_a_next = EMPTY;
        endcase
    end

    always_comb begin
        buf_b_next = buf_b_state_r;
        case (buf_b_state_r)
            EMPTY:   if (wr_buf_sel_r & wr_en_safe) begin
                         if (wr_full_det) buf_b_next = FULL;
                         else             buf_b_next = FILLING;
                     end
            FILLING:  if ( wr_buf_sel_r & wr_full_det)  buf_b_next = FULL;
            FULL:     if (b_starts_draining)             buf_b_next = DRAINING;
            DRAINING: if (drain_done &  rd_buf_sel_r)    buf_b_next = EMPTY;
            default:                                     buf_b_next = EMPTY;
        endcase
    end

    // -------------------------------------------------------------------------
    // Buffer state FSM - sequential state registers
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n || any_flush) begin
            buf_a_state_r <= EMPTY;
            buf_b_state_r <= EMPTY;
        end else begin
            buf_a_state_r <= buf_a_next;
            buf_b_state_r <= buf_b_next;
        end
    end

    // -------------------------------------------------------------------------
    // Write counter + line_words latch
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n || any_flush) begin
            wr_cnt_r         <= '0;
            line_words_latched_r <= line_words_i;
        end else if (swap_event) begin
            wr_cnt_r         <= {{ADDR_W{1'b0}}, wr_en_safe};
            line_words_latched_r <= line_words_i;
        end else begin
            wr_cnt_r         <= wr_cnt_next;
        end
    end

    // -------------------------------------------------------------------------
    // Unpack counters (rd_word_cnt_r, byte_cnt_r, data_valid_r)
    // -------------------------------------------------------------------------
    // rd_en: fetch next SRAM word when DRAINING and no valid data in pipeline
    assign rd_en = (rd_buf_state == DRAINING) & ~data_valid_r
                 & ({1'b0, rd_word_cnt_r} < line_words_latched_r);  // guard: stop after last word

    always_ff @(posedge clk) begin
        if (!rst_n || any_flush || swap_event) begin
            rd_word_cnt_r <= '0;
            byte_cnt_r    <= '0;
        end else if (consume_en) begin
            if (byte_cnt_r == 2'd3) begin
                byte_cnt_r    <= 2'd0;
                rd_word_cnt_r <= rd_word_cnt_r + 1'b1;
            end else begin
                byte_cnt_r <= byte_cnt_r + 2'd1;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n || any_flush || swap_event)  data_valid_r <= 1'b0;
        else if (rd_en)                         data_valid_r <= 1'b1;
        else if (consume_last_byte)             data_valid_r <= 1'b0;
    end

    // -------------------------------------------------------------------------
    // SRAM address mux - per bank, wr_buf uses wr_addr_i, rd_buf uses rd_word_cnt_r
    // wr_buf_sel_r=0 → A=write, B=read. wr_buf_sel_r=1 → A=read, B=write.
    // -------------------------------------------------------------------------
    assign addr_a = ~wr_buf_sel_r ? wr_addr_i : rd_word_cnt_r;
    assign addr_b =  wr_buf_sel_r ? wr_addr_i : rd_word_cnt_r;

    assign wen_a  = wr_en_safe & ~wr_buf_sel_r;
    assign wen_b  = wr_en_safe &  wr_buf_sel_r;

    assign ren_a  = rd_en & ~rd_buf_sel_r;
    assign ren_b  = rd_en &  rd_buf_sel_r;

    // -------------------------------------------------------------------------
    // SRAM instances
    // -------------------------------------------------------------------------
    lcd_pp_sram #(.DEPTH(DEPTH), .ADDR_W(ADDR_W)) u_sram_a (
        .clk     (clk),
        .addr_i  (addr_a),
        .wdata_i (wr_data_i),
        .wen_i   (wen_a),
        .ren_i   (ren_a),
        .rdata_o (sram_rdata_a)
    );

    lcd_pp_sram #(.DEPTH(DEPTH), .ADDR_W(ADDR_W)) u_sram_b (
        .clk     (clk),
        .addr_i  (addr_b),
        .wdata_i (wr_data_i),
        .wen_i   (wen_b),
        .ren_i   (ren_b),
        .rdata_o (sram_rdata_b)
    );

    // Mux SRAM output to current rd_buf
    assign sram_rdata = rd_buf_sel_r ? sram_rdata_b : sram_rdata_a;

    // -------------------------------------------------------------------------
    // Byte output mux (combinational)
    // -------------------------------------------------------------------------
    logic [7:0] byte_out;

    always_comb begin
        if (!byte_swap_i) begin
            // BYTE_SWAP=0: GC9306X native - LSByte first
            case (byte_cnt_r)
                2'd0:    byte_out = sram_rdata[7:0];
                2'd1:    byte_out = sram_rdata[15:8];
                2'd2:    byte_out = sram_rdata[23:16];
                default: byte_out = sram_rdata[31:24];
            endcase
        end else begin
            // BYTE_SWAP=1: MSByte first (within-pixel byte swap)
            case (byte_cnt_r)
                2'd0:    byte_out = sram_rdata[15:8];
                2'd1:    byte_out = sram_rdata[7:0];
                2'd2:    byte_out = sram_rdata[31:24];
                default: byte_out = sram_rdata[23:16];
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Outputs
    // -------------------------------------------------------------------------
    assign pp_valid_o  = (rd_buf_state == DRAINING) & data_valid_r;
    assign pp_data_o   = {1'b1, byte_out};

    assign wr_busy_o   = (wr_buf_state == FULL);
    assign wr_buf_sel_o = wr_buf_sel_r;

    assign buf_a_full_o  = (buf_a_state_r == FULL);
    assign buf_b_full_o  = (buf_b_state_r == FULL);
    assign buf_a_empty_o = (buf_a_state_r == EMPTY);
    assign buf_b_empty_o = (buf_b_state_r == EMPTY);
    assign active_wr_buf_o = wr_buf_sel_r;
    assign active_rd_buf_o = rd_buf_sel_r;

    // 1-cycle pulse on DRAINING → EMPTY (drain_done already implies rd_buf == DRAINING)
    assign buf_empty_irq_o = drain_done;

endmodule