// Module      : lcd_ctrl_top
// Description : LCD Controller top-level integration.
//               Sub-blocks: APB slave, CMD FIFO, Ping-Pong buffer, Priority MUX,
//               Async FIFO, SPI engine, RESX controller, TE sync,
//               AXI slave (pixel push), DMA engine (frame fetch).
//
//               CDC wrappers used for all clock domain crossings:
//                 PCLK → sys_clk  : HWC pulses via lcd_cdc_pulse_a2s
//                 sys_clk → PCLK  : IRQ pulses via lcd_cdc_pulse_s2a
//                 sck_pll → sys_clk: spi_busy via lcd_cdc_c2s
//                 sck_pll → PCLK  : spi_busy via lcd_cdc_c2a
//                 PCLK → sys_clk  : config levels via lcd_cdc_a2s
//                 sys_clk → PCLK  : status levels via lcd_cdc_s2a
//
//               Multi-bit config fields (spi_cfg, resx_width, stride, etc.) cross
//               domains without synchronization — SW must program these only when
//               the target block is idle.
//
// Author      : Sampath Korva
// Revision    : 2.0 — 2026-04-21
// Clocks      : PCLK (APB), sys_clk (400 MHz), sck_pll (40 MHz)
// Resets      : PRESETn (APB, async active-low), sys_rst_n (async active-low),
//               spi_rst_n (async active-low, sck_pll domain)

`timescale 1ns/1ps
`define lcd_defines.vh 

module lcd_ctrl_top #(
    parameter int  LINE_WORDS = 120,
    parameter int  ADDR_W     = $clog2(LINE_WORDS),
    parameter bit  CDC_EN     = 1    // 1 = PCLK ≠ sys_clk (full 2-FF sync)
                                     // 0 = PCLK = sys_clk  (single-stage bypass)
)(
    // -------------------------------------------------------------------------
    // APB3 slave interface
    // -------------------------------------------------------------------------
    input  logic        PCLK,
    input  logic        PRESETn,
    input  logic        PSEL,
    input  logic        PENABLE,
    input  logic        PWRITE,
    input  logic [31:0] PADDR,
    input  logic [31:0] PWDATA,
    output logic [31:0] PRDATA,
    output logic        PREADY,
    output logic        PSLVERR,

    // -------------------------------------------------------------------------
    // System clock / reset
    // -------------------------------------------------------------------------
    input  logic        sys_clk,
    input  logic        sys_rst_n,

    // -------------------------------------------------------------------------
    // SPI PLL clock / reset
    // -------------------------------------------------------------------------
    input  logic        sck_pll,
    input  logic        spi_rst_n,

    // -------------------------------------------------------------------------
    // AXI4 slave — pixel push (DMA_SRC=1), write-only
    // -------------------------------------------------------------------------
    input  logic [3:0]  s_awid,
    input  logic [31:0] s_awaddr,
    input  logic [7:0]  s_awlen,
    input  logic [2:0]  s_awsize,
    input  logic [1:0]  s_awburst,
    input  logic        s_awvalid,
    output logic        s_awready,
    input  logic [31:0] s_wdata,
    input  logic [3:0]  s_wstrb,
    input  logic        s_wlast,
    input  logic        s_wvalid,
    output logic        s_wready,
    output logic [3:0]  s_bid,
    output logic [1:0]  s_bresp,
    output logic        s_bvalid,
    input  logic        s_bready,

    // -------------------------------------------------------------------------
    // AXI4 master — DMA frame fetch (DMA_SRC=0), read-only
    // -------------------------------------------------------------------------
    output logic [3:0]  m_arid,
    output logic [31:0] m_araddr,
    output logic [7:0]  m_arlen,
    output logic [2:0]  m_arsize,
    output logic [1:0]  m_arburst,
    output logic        m_arvalid,
    input  logic        m_arready,
    input  logic [3:0]  m_rid,
    input  logic [31:0] m_rdata,
    input  logic [1:0]  m_rresp,
    input  logic        m_rlast,
    input  logic        m_rvalid,
    output logic        m_rready,

    // -------------------------------------------------------------------------
    // TE input from GC9306X (async — metastability sync inside lcd_te_sync)
    // -------------------------------------------------------------------------
    input  logic        te_pin_i,

    // -------------------------------------------------------------------------
    // SPI pad outputs (sck_pll domain)
    // -------------------------------------------------------------------------
    output logic        sck_o,
    output logic        mosi_o,
    output logic        cs_n_o,
    output logic        dcx_o,

    // -------------------------------------------------------------------------
    // RESX pad (sys_clk domain, registered)
    // -------------------------------------------------------------------------
    output logic        resx_n_o,

    // -------------------------------------------------------------------------
    // Level-sensitive IRQ to SoC interrupt controller (PCLK domain)
    // -------------------------------------------------------------------------
    output logic        lcd_irq_o
);

    // =========================================================================
    // Register block outputs — all in PCLK domain
    // =========================================================================
    logic        reg_dma_en;
    logic        reg_te_en;
    logic        reg_partial_en;
    logic        reg_byte_swap;
    logic        reg_fb_sel;
    logic        reg_soft_rst;
    logic        reg_force_cmd;
    logic        reg_dma_src;
    logic        reg_auto_buf_sel;
    logic        reg_sw_buf_wr_sel;
    logic        reg_buf_flush;

    logic [31:0] reg_fb0_addr;
    logic [31:0] reg_fb1_addr;
    logic [15:0] reg_stride;
    logic [11:0] reg_pu_y_start;
    logic [11:0] reg_pu_y_end;

    logic        reg_spi_cpol;
    logic        reg_spi_wire_sel;
    logic [3:0]  reg_spi_cs_setup;
    logic [3:0]  reg_spi_cs_hold;
    logic [3:0]  reg_spi_cs_idle;
    logic [3:0]  reg_spi_dcx_setup;
    logic [3:0]  reg_spi_dcx_hold;
    logic        reg_spi_timing_bypass;
    logic        reg_spi_fifo_flush;

    logic [7:0]  reg_te_fps_num;
    logic [7:0]  reg_te_fps_den;
    logic        reg_te_pol;

    logic [15:0] reg_resx_width;
    logic [15:0] reg_resx_delay;
    logic        reg_resx_assert;

    logic [31:0] reg_cmd_entry;
    logic        reg_cmd_entry_wr;
    logic        reg_frame_ready;

    logic [31:0] reg_te_timeout_thresh;

    // =========================================================================
    // CDC: PCLK HWC bits → sys_clk 1-cycle pulses (lcd_cdc_pulse_a2s)
    // =========================================================================
    logic soft_rst_pulse,   soft_rst_clr;
    logic force_cmd_pulse,  force_cmd_clr;
    logic buf_flush_pulse,  buf_flush_clr;
    logic resx_assert_pulse, resx_assert_clr;

    lcd_cdc_pulse_a2s #(.BYPASS(~CDC_EN)) u_cdc_soft_rst (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_soft_rst), .pulse_o(soft_rst_pulse), .clr_o(soft_rst_clr)
    );

    lcd_cdc_pulse_a2s #(.BYPASS(~CDC_EN)) u_cdc_force_cmd (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_force_cmd), .pulse_o(force_cmd_pulse), .clr_o(force_cmd_clr)
    );

    lcd_cdc_pulse_a2s #(.BYPASS(~CDC_EN)) u_cdc_buf_flush (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_buf_flush), .pulse_o(buf_flush_pulse), .clr_o(buf_flush_clr)
    );

    lcd_cdc_pulse_a2s #(.BYPASS(~CDC_EN)) u_cdc_resx_assert (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_resx_assert), .pulse_o(resx_assert_pulse), .clr_o(resx_assert_clr)
    );

    // =========================================================================
    // CDC: sys_clk IRQ pulses → PCLK _set inputs (lcd_cdc_pulse_s2a)
    // =========================================================================
    logic resx_done_irq,    resx_done_set;
    logic resx_cfg_warn_irq, resx_cfg_warn_set;
    logic buf_empty_irq,    buf_empty_set;
    logic pixel_abort_irq,  pixel_abort_set;
    logic te_timeout_irq,   te_timeout_set;
    logic te_cfg_err_irq,   te_cfg_err_set;
    logic frame_done_irq,   frame_done_set;
    logic axi_err_irq,      axi_err_set;

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_resx_done (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(resx_done_irq), .pulse_o(resx_done_set)
    );

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_resx_cfg_warn (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(resx_cfg_warn_irq), .pulse_o(resx_cfg_warn_set)
    );

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_buf_empty (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(buf_empty_irq), .pulse_o(buf_empty_set)
    );

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_pixel_abort (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(pixel_abort_irq), .pulse_o(pixel_abort_set)
    );

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_te_timeout (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(te_timeout_irq), .pulse_o(te_timeout_set)
    );

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_te_cfg_err (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(te_cfg_err_irq), .pulse_o(te_cfg_err_set)
    );

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_frame_done (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(frame_done_irq), .pulse_o(frame_done_set)
    );

    lcd_cdc_pulse_s2a #(.BYPASS(~CDC_EN)) u_cdc_axi_err (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .pulse_i(axi_err_irq), .pulse_o(axi_err_set)
    );

    // =========================================================================
    // CDC: sck_pll → sys_clk and sck_pll → PCLK (spi_busy level)
    // =========================================================================
    logic spi_busy_raw;      // sck_pll domain (from SPI engine)
    logic spi_busy_sysclk;   // synced to sys_clk
    logic spi_busy_pclk;     // synced to PCLK

    lcd_cdc_c2s #(.SIZE(1)) u_cdc_spi_busy_sys (
        .sck_pll(sck_pll), .spi_rst_n(spi_rst_n),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(spi_busy_raw), .q2_o(spi_busy_sysclk)
    );

    lcd_cdc_c2a #(.SIZE(1)) u_cdc_spi_busy_pclk (
        .sck_pll(sck_pll), .spi_rst_n(spi_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(spi_busy_raw), .q2_o(spi_busy_pclk)
    );

    // =========================================================================
    // CDC: PCLK config → sys_clk single-bit levels (lcd_cdc_a2s)
    // =========================================================================
    logic te_en_sync, byte_swap_sync, auto_buf_sel_sync, sw_buf_wr_sel_sync;

    lcd_cdc_a2s #(.BYPASS(~CDC_EN)) u_cdc_te_en (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_te_en), .q2_o(te_en_sync)
    );

    lcd_cdc_a2s #(.BYPASS(~CDC_EN)) u_cdc_byte_swap (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_byte_swap), .q2_o(byte_swap_sync)
    );

    lcd_cdc_a2s #(.BYPASS(~CDC_EN)) u_cdc_auto_buf_sel (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_auto_buf_sel), .q2_o(auto_buf_sel_sync)
    );

    lcd_cdc_a2s #(.BYPASS(~CDC_EN)) u_cdc_sw_buf_wr_sel (
        .PCLK(PCLK), .PRESETn(PRESETn),
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .din_i(reg_sw_buf_wr_sel), .q2_o(sw_buf_wr_sel_sync)
    );

    // =========================================================================
    // CDC: sys_clk status levels → PCLK (lcd_cdc_s2a)
    // =========================================================================
    logic pp_buf_a_full,  pp_buf_b_full;
    logic pp_buf_a_empty, pp_buf_b_empty;
    logic pp_active_wr_buf, pp_active_rd_buf;
    logic resx_active;
    logic dma_active;

    logic pp_buf_a_full_pclk,  pp_buf_b_full_pclk;
    logic pp_buf_a_empty_pclk, pp_buf_b_empty_pclk;
    logic pp_active_wr_buf_pclk, pp_active_rd_buf_pclk;
    logic resx_active_pclk;
    logic dma_active_pclk;

    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_buf_a_full (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(pp_buf_a_full), .q2_o(pp_buf_a_full_pclk)
    );
    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_buf_b_full (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(pp_buf_b_full), .q2_o(pp_buf_b_full_pclk)
    );
    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_buf_a_empty (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(pp_buf_a_empty), .q2_o(pp_buf_a_empty_pclk)
    );
    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_buf_b_empty (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(pp_buf_b_empty), .q2_o(pp_buf_b_empty_pclk)
    );
    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_wr_buf (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(pp_active_wr_buf), .q2_o(pp_active_wr_buf_pclk)
    );
    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_rd_buf (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(pp_active_rd_buf), .q2_o(pp_active_rd_buf_pclk)
    );
    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_resx_active (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(resx_active), .q2_o(resx_active_pclk)
    );
    lcd_cdc_s2a #(.BYPASS(~CDC_EN)) u_cdc_dma_active (
        .sys_clk(sys_clk), .sys_rst_n(sys_rst_n),
        .PCLK(PCLK), .PRESETn(PRESETn),
        .din_i(dma_active), .q2_o(dma_active_pclk)
    );

    // =========================================================================
    // SPI config assembly: PCLK → sck_pll (static during SPI activity)
    // =========================================================================
    logic [24:0] spi_cfg;
    assign spi_cfg = {
        reg_spi_fifo_flush,       // [24]
        1'b0,                     // [23] dcx_idle_val — unused, tie 0
        reg_spi_timing_bypass,    // [22]
        reg_spi_dcx_hold,         // [21:18]
        reg_spi_dcx_setup,        // [17:14]
        reg_spi_cs_idle,          // [13:10]
        reg_spi_cs_hold,          // [9:6]
        reg_spi_cs_setup,         // [5:2]
        reg_spi_wire_sel,         // [1]
        reg_spi_cpol              // [0]
    };

    // =========================================================================
    // CMD FIFO level signals (PCLK domain)
    // =========================================================================
    logic [4:0] cmd_fifo_level;
    logic       cmd_fifo_full, cmd_fifo_empty, cmd_fifo_half_empty;

    logic cmd_half_empty_prev_r;
    logic cmd_half_empty_set;
    always_ff @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) cmd_half_empty_prev_r <= 1'b0;
        else          cmd_half_empty_prev_r <= cmd_fifo_half_empty;
    end
    assign cmd_half_empty_set = cmd_fifo_half_empty & ~cmd_half_empty_prev_r;

    // =========================================================================
    // Ping-pong line_words: derived from stride (programmed when pp_ctrl idle)
    // =========================================================================
    logic [ADDR_W:0] pp_line_words;
    assign pp_line_words = {1'b0, reg_stride[8:2]};

    // =========================================================================
    // Priority MUX / async FIFO internal wires
    // =========================================================================
    logic [8:0] cmd_data_mux;
    logic       cmd_valid_mux;
    logic       cmd_ready_mux;

    logic [8:0] pp_data_mux;
    logic       pp_valid_mux;
    logic       pp_ready_mux;

    logic [8:0] fifo_rd_data;
    logic       fifo_empty_w;
    logic       fifo_rd_en;

    // =========================================================================
    // Pixel write interface — muxed between DMA engine and AXI slave
    // DMA_SRC=0: DMA engine (AXI master fetch)
    // DMA_SRC=1: AXI slave (external pixel push)
    // =========================================================================
    logic              dma_pp_wr_en;
    logic [ADDR_W-1:0] dma_pp_wr_addr;
    logic [31:0]       dma_pp_wr_data;

    logic              axi_pp_wr_en;
    logic [ADDR_W-1:0] axi_pp_wr_addr;
    logic [31:0]       axi_pp_wr_data;

    logic              pp_wr_en;
    logic [ADDR_W-1:0] pp_wr_addr;
    logic [31:0]       pp_wr_data;
    logic              pp_wr_busy;
    logic              pp_wr_buf_sel;  // internal only

    assign pp_wr_en   = reg_dma_src ? axi_pp_wr_en   : dma_pp_wr_en;
    assign pp_wr_addr = reg_dma_src ? axi_pp_wr_addr : dma_pp_wr_addr;
    assign pp_wr_data = reg_dma_src ? axi_pp_wr_data : dma_pp_wr_data;

    // =========================================================================
    // AXI error address latch (sys_clk domain → LCD_ERR_ADDR register)
    // Latched on axi_err_irq pulse; crosses to PCLK domain via APB slave RO port
    // =========================================================================
    logic [31:0] dma_err_addr;
    logic [31:0] err_addr_r;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n)      err_addr_r <= '0;
        else if (axi_err_irq) err_addr_r <= dma_err_addr;
    end

    // =========================================================================
    // Frame trigger: te_sync output → DMA engine
    // =========================================================================
    logic te_frame_trigger;

    // =========================================================================
    // Instance: lcd_apb_slave_top
    // =========================================================================
    lcd_apb_slave_top u_apb_slave (
        .PCLK                                (PCLK),
        .PRESETn                             (PRESETn),
        .PSEL                                (PSEL),
        .PENABLE                             (PENABLE),
        .PWRITE                              (PWRITE),
        .PADDR                               (PADDR),
        .PWDATA                              (PWDATA),
        .PRDATA                              (PRDATA),
        .PREADY                              (PREADY),
        .PSLVERR                             (PSLVERR),

        // LCD_CTRL
        .lcd_ctrl_dma_en_o                   (reg_dma_en),
        .lcd_ctrl_te_en_o                    (reg_te_en),
        .lcd_ctrl_partial_en_o               (reg_partial_en),
        .lcd_ctrl_byte_swap_o                (reg_byte_swap),
        .lcd_ctrl_fb_sel_o                   (reg_fb_sel),
        .lcd_ctrl_soft_rst_o                 (reg_soft_rst),
        .lcd_ctrl_soft_rst_clr_i             (soft_rst_clr),
        .lcd_ctrl_force_cmd_o                (reg_force_cmd),
        .lcd_ctrl_force_cmd_clr_i            (force_cmd_clr),
        .lcd_ctrl_dma_src_o                  (reg_dma_src),
        .lcd_ctrl_auto_buf_sel_o             (reg_auto_buf_sel),
        .lcd_ctrl_sw_buf_wr_sel_o            (reg_sw_buf_wr_sel),
        .lcd_ctrl_buf_flush_o                (reg_buf_flush),
        .lcd_ctrl_buf_flush_clr_i            (buf_flush_clr),

        // LCD_STATUS W1C readback (used internally by apb_slave for irq_o)
        .lcd_status_frame_done_o             (),
        .lcd_status_resx_done_o              (),
        .lcd_status_buf_empty_o              (),
        .lcd_status_cmd_half_empty_o         (),
        .lcd_status_frame_late_o             (),
        .lcd_status_te_timeout_o             (),
        .lcd_status_pixel_abort_o            (),
        .lcd_status_axi_err_o                (),
        .lcd_status_addr_oob_o               (),
        .lcd_status_stride_err_o             (),
        .lcd_status_fifo_underrun_o          (),
        .lcd_status_mode_switch_err_o        (),
        .lcd_status_te_cfg_err_o             (),
        .lcd_status_wr_timeout_o             (),
        .lcd_status_resx_cfg_warn_o          (),

        // LCD_STATUS W1C set inputs
        .lcd_status_frame_done_set_i         (frame_done_set),
        .lcd_status_resx_done_set_i          (resx_done_set),
        .lcd_status_buf_empty_set_i          (buf_empty_set),
        .lcd_status_cmd_half_empty_set_i     (cmd_half_empty_set),
        .lcd_status_frame_late_set_i         (1'b0),
        .lcd_status_te_timeout_set_i         (te_timeout_set),
        .lcd_status_pixel_abort_set_i        (pixel_abort_set),
        .lcd_status_axi_err_set_i            (axi_err_set),
        .lcd_status_addr_oob_set_i           (1'b0),
        .lcd_status_stride_err_set_i         (1'b0),
        .lcd_status_fifo_underrun_set_i      (1'b0),
        .lcd_status_mode_switch_err_set_i    (1'b0),
        .lcd_status_te_cfg_err_set_i         (te_cfg_err_set),
        .lcd_status_wr_timeout_set_i         (1'b0),
        .lcd_status_resx_cfg_warn_set_i      (resx_cfg_warn_set),

        // LCD_STATUS live RO bits
        .lcd_status_spi_busy_i               (spi_busy_pclk),
        .lcd_status_dma_busy_i               (dma_active_pclk),
        .lcd_status_frame_active_i           (1'b0),
        .lcd_status_resx_active_i            (resx_active_pclk),

        // LCD_IRQ_EN (handled inside apb_slave — outputs not needed here)
        .lcd_irq_en_frame_done_en_o          (),
        .lcd_irq_en_resx_done_en_o           (),
        .lcd_irq_en_buf_empty_en_o           (),
        .lcd_irq_en_cmd_half_empty_en_o      (),
        .lcd_irq_en_frame_late_en_o          (),
        .lcd_irq_en_te_timeout_en_o          (),
        .lcd_irq_en_pixel_abort_en_o         (),
        .lcd_irq_en_axi_err_en_o             (),
        .lcd_irq_en_addr_oob_en_o            (),
        .lcd_irq_en_stride_err_en_o          (),
        .lcd_irq_en_fifo_underrun_en_o       (),
        .lcd_irq_en_mode_switch_err_en_o     (),
        .lcd_irq_en_te_cfg_err_en_o          (),
        .lcd_irq_en_wr_timeout_en_o          (),
        .lcd_irq_en_resx_cfg_warn_en_o       (),

        // Frame buffers / stride
        .lcd_fb0_addr_fb0_addr_o             (reg_fb0_addr),
        .lcd_fb1_addr_fb1_addr_o             (reg_fb1_addr),
        .lcd_stride_stride_o                 (reg_stride),

        // Partial update Y window
        .lcd_pu_y_pu_y_start_o               (reg_pu_y_start),
        .lcd_pu_y_pu_y_end_o                 (reg_pu_y_end),

        // SPI config
        .lcd_spi_cfg_cpol_o                  (reg_spi_cpol),
        .lcd_spi_cfg_wire_sel_o              (reg_spi_wire_sel),
        .lcd_spi_cfg_cs_setup_o              (reg_spi_cs_setup),
        .lcd_spi_cfg_cs_hold_o               (reg_spi_cs_hold),
        .lcd_spi_cfg_cs_idle_o               (reg_spi_cs_idle),
        .lcd_spi_cfg_dcx_setup_o             (reg_spi_dcx_setup),
        .lcd_spi_cfg_dcx_hold_o              (reg_spi_dcx_hold),
        .lcd_spi_cfg_timing_bypass_o         (reg_spi_timing_bypass),
        .lcd_spi_cfg_fifo_flush_o            (reg_spi_fifo_flush),
        .lcd_spi_cfg_fifo_flush_clr_i        (1'b0),

        // TE config
        .lcd_te_cfg_te_fps_num_o             (reg_te_fps_num),
        .lcd_te_cfg_te_fps_den_o             (reg_te_fps_den),
        .lcd_te_cfg_te_pol_o                 (reg_te_pol),

        // RESX config
        .lcd_resx_cfg0_resx_width_o          (reg_resx_width),
        .lcd_resx_cfg1_resx_delay_o          (reg_resx_delay),
        .lcd_resx_cfg1_resx_assert_o         (reg_resx_assert),
        .lcd_resx_cfg1_resx_assert_clr_i     (resx_assert_clr),

        // CMD FIFO
        .lcd_cmd_fifo_cmd_entry_o            (reg_cmd_entry),
        .lcd_cmd_fifo_cmd_entry_wr_o         (reg_cmd_entry_wr),
        .lcd_cmd_status_cmd_fifo_level_i     ({1'b0, cmd_fifo_level}),
        .lcd_cmd_status_cmd_fifo_full_i      (cmd_fifo_full),
        .lcd_cmd_status_cmd_fifo_empty_i     (cmd_fifo_empty),
        .lcd_cmd_status_cmd_fifo_half_empty_i(cmd_fifo_half_empty),

        // Error address — latched from DMA engine on axi_err_irq
        .lcd_err_addr_err_addr_i             (err_addr_r),

        // Version / info
        .lcd_version_ip_ver_minor_i          (8'd0),
        .lcd_version_ip_ver_major_i          (8'd1),
        .lcd_version_ip_id_i                 (16'h4C43),
        .lcd_info_max_col_i                  (12'd240),
        .lcd_info_max_row_i                  (12'd320),

        // Frame control
        .lcd_frame_ctrl_frame_ready_o        (reg_frame_ready),
        .lcd_frame_ctrl_frame_ready_clr_i    (1'b0),
        .lcd_frame_ctrl_frame_count_i        (8'h0),

        // Line buffer status (PCLK-synced)
        .lcd_linebuf_status_buf_a_full_i     (pp_buf_a_full_pclk),
        .lcd_linebuf_status_buf_b_full_i     (pp_buf_b_full_pclk),
        .lcd_linebuf_status_buf_a_empty_i    (pp_buf_a_empty_pclk),
        .lcd_linebuf_status_buf_b_empty_i    (pp_buf_b_empty_pclk),
        .lcd_linebuf_status_active_wr_buf_i  (pp_active_wr_buf_pclk),
        .lcd_linebuf_status_active_rd_buf_i  (pp_active_rd_buf_pclk),

        // AXI slave buffer info — not implemented, tie 0
        .lcd_slave_bufa_addr_bufa_addr_i     (32'h0),
        .lcd_slave_bufb_addr_bufb_addr_i     (32'h0),
        .lcd_slave_info_aperture_size_i      (32'h0),

        // TE timeout
        .lcd_te_timeout_te_timeout_thresh_o  (reg_te_timeout_thresh),

        // Raw status (debug only)
        .lcd_raw_status_raw_i                (16'h0),
        .lcd_raw_status_live_i               ({1'b0, resx_active_pclk, 1'b0, 1'b0, spi_busy_pclk}),

        // IRQ output to SoC
        .lcd_irq_o                           (lcd_irq_o)
    );

    // =========================================================================
    // Instance: lcd_cmd_fifo
    // =========================================================================
    lcd_cmd_fifo u_cmd_fifo (
        .apb_clk      (PCLK),
        .apb_rst_n    (PRESETn),
        .wr_en_i      (reg_cmd_entry_wr),
        .wr_data_i    (reg_cmd_entry),
        .full_o       (cmd_fifo_full),
        .half_empty_o (cmd_fifo_half_empty),
        .level_o      (cmd_fifo_level),

        .sys_clk      (sys_clk),
        .sys_rst_n    (sys_rst_n),
        .soft_rst_i   (soft_rst_pulse),
        .cmd_valid_o  (cmd_valid_mux),
        .cmd_data_o   (cmd_data_mux),
        .cmd_ready_i  (cmd_ready_mux),
        .empty_o      (cmd_fifo_empty)
    );

    // =========================================================================
    // Instance: lcd_pp_ctrl
    // =========================================================================
    lcd_pp_ctrl #(
        .LINE_WORDS (LINE_WORDS),
        .ADDR_W     (ADDR_W)
    ) u_pp_ctrl (
        .clk             (sys_clk),
        .rst_n           (sys_rst_n),
        .soft_rst_i      (soft_rst_pulse),
        .buf_flush_i     (buf_flush_pulse),

        .wr_en_i         (pp_wr_en),
        .wr_addr_i       (pp_wr_addr),
        .wr_data_i       (pp_wr_data),
        .wr_buf_sel_o    (pp_wr_buf_sel),
        .wr_busy_o       (pp_wr_busy),

        .pp_valid_o      (pp_valid_mux),
        .pp_data_o       (pp_data_mux),
        .pp_ready_i      (pp_ready_mux),

        .buf_swap_mode_i (~auto_buf_sel_sync),
        .sw_buf_wr_sel_i (sw_buf_wr_sel_sync),
        .line_words_i    (pp_line_words),
        .byte_swap_i     (byte_swap_sync),

        .buf_a_full_o    (pp_buf_a_full),
        .buf_b_full_o    (pp_buf_b_full),
        .buf_a_empty_o   (pp_buf_a_empty),
        .buf_b_empty_o   (pp_buf_b_empty),
        .active_wr_buf_o (pp_active_wr_buf),
        .active_rd_buf_o (pp_active_rd_buf),

        .buf_empty_irq_o (buf_empty_irq)
    );

    // =========================================================================
    // Instance: lcd_async_fifo_ctrl (Priority MUX + 9-bit async FIFO)
    // =========================================================================
    lcd_async_fifo_ctrl u_fifo_ctrl (
        .sys_clk              (sys_clk),
        .sys_rst_n            (sys_rst_n),

        .cmd_valid_i          (cmd_valid_mux),
        .cmd_data_i           (cmd_data_mux),
        .cmd_ready_o          (cmd_ready_mux),

        .pp_valid_i           (pp_valid_mux),
        .pp_data_i            (pp_data_mux),
        .pp_ready_o           (pp_ready_mux),

        .active_pixel_burst_i (dma_active),
        .force_cmd_i          (force_cmd_pulse),
        .pixel_abort_irq_o    (pixel_abort_irq),

        .sck_pll              (sck_pll),
        .spi_rst_n            (spi_rst_n),
        .fifo_rd_data_o       (fifo_rd_data),
        .fifo_empty_o         (fifo_empty_w),
        .fifo_rd_en_i         (fifo_rd_en)
    );

    // =========================================================================
    // Instance: lcd_spi_engine
    // =========================================================================
    lcd_spi_engine u_spi_engine (
        .sck_pll      (sck_pll),
        .spi_rst_n    (spi_rst_n),
        .fifo_rd_data (fifo_rd_data),
        .fifo_empty   (fifo_empty_w),
        .fifo_rd_en   (fifo_rd_en),
        .spi_cfg      (spi_cfg),
        .sck_o        (sck_o),
        .mosi_o       (mosi_o),
        .cs_n_o       (cs_n_o),
        .dcx_o        (dcx_o),
        .spi_busy     (spi_busy_raw)
    );

    // =========================================================================
    // Instance: lcd_resx_ctrl
    // =========================================================================
    lcd_resx_ctrl u_resx_ctrl (
        .clk                (sys_clk),
        .rst_n              (sys_rst_n),
        .soft_rst_i         (soft_rst_pulse),
        .resx_assert_i      (resx_assert_pulse),
        .resx_width_i       (reg_resx_width),
        .resx_delay_i       (reg_resx_delay),
        .resx_n_o           (resx_n_o),
        .resx_active_o      (resx_active),
        .resx_done_irq_o    (resx_done_irq),
        .resx_cfg_warn_irq_o(resx_cfg_warn_irq)
    );

    // =========================================================================
    // Instance: lcd_te_sync
    // =========================================================================
    lcd_te_sync u_te_sync (
        .clk                 (sys_clk),
        .rst_n               (sys_rst_n),
        .soft_rst_i          (soft_rst_pulse),
        .te_pin_i            (te_pin_i),
        .te_en_i             (te_en_sync),
        .te_pol_i            (reg_te_pol),
        .te_fps_num_i        (reg_te_fps_num),
        .te_fps_den_i        (reg_te_fps_den),
        .te_timeout_thresh_i (reg_te_timeout_thresh),
        .frame_trigger_o     (te_frame_trigger),
        .te_timeout_irq_o    (te_timeout_irq),
        .te_cfg_err_irq_o    (te_cfg_err_irq),
        .te_cfg_warn_irq_o   ()
    );

    // =========================================================================
    // Instance: lcd_axi_slave  (pixel push — active when DMA_SRC=1)
    // =========================================================================
    lcd_axi_slave #(
        .ADDR_W (ADDR_W),
        .ID_W   (4)
    ) u_axi_slave (
        .sys_clk      (sys_clk),
        .sys_rst_n    (sys_rst_n),

        .s_awid       (s_awid),
        .s_awaddr     (s_awaddr),
        .s_awlen      (s_awlen),
        .s_awsize     (s_awsize),
        .s_awburst    (s_awburst),
        .s_awvalid    (s_awvalid),
        .s_awready    (s_awready),

        .s_wdata      (s_wdata),
        .s_wstrb      (s_wstrb),
        .s_wlast      (s_wlast),
        .s_wvalid     (s_wvalid),
        .s_wready     (s_wready),

        .s_bid        (s_bid),
        .s_bresp      (s_bresp),
        .s_bvalid     (s_bvalid),
        .s_bready     (s_bready),

        .pp_wr_en_o   (axi_pp_wr_en),
        .pp_wr_busy_i (pp_wr_busy),
        .pp_wr_addr_o (axi_pp_wr_addr),
        .pp_wr_data_o (axi_pp_wr_data)
    );

    // =========================================================================
    // Instance: lcd_dma_engine  (frame fetch — active when DMA_SRC=0)
    // =========================================================================
    lcd_dma_engine #(
        .LINE_WORDS (LINE_WORDS),
        .ADDR_W     (ADDR_W),
        .TOTAL_ROWS (320)
    ) u_dma_engine (
        .sys_clk              (sys_clk),
        .sys_rst_n            (sys_rst_n),
        .soft_rst_i           (soft_rst_pulse),

        .frame_trigger_i      (te_frame_trigger),

        .fb0_addr_i           (reg_fb0_addr),
        .fb1_addr_i           (reg_fb1_addr),
        .fb_sel_i             (reg_fb_sel),
        .stride_i             (reg_stride),

        .m_arid_o             (m_arid),
        .m_araddr_o           (m_araddr),
        .m_arlen_o            (m_arlen),
        .m_arsize_o           (m_arsize),
        .m_arburst_o          (m_arburst),
        .m_arvalid_o          (m_arvalid),
        .m_arready_i          (m_arready),

        .m_rid_i              (m_rid),
        .m_rdata_i            (m_rdata),
        .m_rresp_i            (m_rresp),
        .m_rlast_i            (m_rlast),
        .m_rvalid_i           (m_rvalid),
        .m_rready_o           (m_rready),

        .pp_wr_en_o           (dma_pp_wr_en),
        .pp_wr_busy_i         (pp_wr_busy),
        .pp_wr_addr_o         (dma_pp_wr_addr),
        .pp_wr_data_o         (dma_pp_wr_data),

        .active_pixel_burst_o (dma_active),
        .frame_done_irq_o     (frame_done_irq),
        .axi_err_irq_o        (axi_err_irq),
        .err_addr_o           (dma_err_addr)
    );

endmodule
