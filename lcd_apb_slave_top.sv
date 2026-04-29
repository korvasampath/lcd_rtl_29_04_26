// ============================================================================
// Module      : lcd_apb_slave_top
// Description : Top-level wrapper for the LCD APB register block (lcd_regs_apb).
//               Provides the integration boundary between the APB bus and the
//               LCD controller hardware register fields.
// Author      : -
// Revision    : 1.0  2026-04-12  Initial release
//               2.0  2026-04-20  Updated for new register map v1.0:
//                                - Dropped LCD_EN, CMD_SEQ_EN, STREAM_MODE, CMD_DONE, CMD_BUSY
//                                - Added SW_BUF_WR_SEL, BUF_FLUSH, new IRQ sources
//                                - LCD_PU_X removed; LCD_SPI_CFG restructured
//                                - Added LCD_TE_TIMEOUT (0x58), LCD_RAW_STATUS (0x5C)
// Clock       : PCLK    - APB bus clock, active rising edge
// Reset       : PRESETn - Active-low reset (AMBA APB standard)
// ============================================================================
// NOTE: APB bus port names (PCLK, PRESETn, PSEL, etc.) follow the AMBA APB
//       protocol specification and are exempt from the internal _i/_o naming
//       convention. All hardware-side register field ports use _i / _o suffixes
//       per the RTL design standard §3.
// ============================================================================

`timescale 1ns/1ps

module lcd_apb_slave_top #(
  parameter int DATA_W = 32,
  parameter int ADDR_W = 32
) (
  // --------------------------------------------------------------------------
  // APB Bus Interface (AMBA APB protocol-defined names)
  // --------------------------------------------------------------------------
  input  logic                PCLK,
  input  logic                PRESETn,
  input  logic                PSEL,
  input  logic                PENABLE,
  input  logic                PWRITE,
  input  logic [ADDR_W-1:0]   PADDR,
  input  logic [DATA_W-1:0]   PWDATA,
  output logic [DATA_W-1:0]   PRDATA,
  output logic                PREADY,
  output logic                PSLVERR,

  // --------------------------------------------------------------------------
  // LCD_CTRL Register Fields
  // --------------------------------------------------------------------------
  output logic                lcd_ctrl_dma_en_o,
  output logic                lcd_ctrl_te_en_o,
  output logic                lcd_ctrl_partial_en_o,
  output logic                lcd_ctrl_byte_swap_o,
  output logic                lcd_ctrl_fb_sel_o,
  output logic                lcd_ctrl_soft_rst_o,
  input  logic                lcd_ctrl_soft_rst_clr_i,
  output logic                lcd_ctrl_force_cmd_o,
  input  logic                lcd_ctrl_force_cmd_clr_i,
  output logic                lcd_ctrl_dma_src_o,
  output logic                lcd_ctrl_auto_buf_sel_o,
  output logic                lcd_ctrl_sw_buf_wr_sel_o,
  output logic                lcd_ctrl_buf_flush_o,
  input  logic                lcd_ctrl_buf_flush_clr_i,

  // --------------------------------------------------------------------------
  // LCD_STATUS Register Fields — W1C IRQ sources
  // --------------------------------------------------------------------------
  output logic                lcd_status_frame_done_o,
  input  logic                lcd_status_frame_done_set_i,
  output logic                lcd_status_resx_done_o,
  input  logic                lcd_status_resx_done_set_i,
  output logic                lcd_status_buf_empty_o,
  input  logic                lcd_status_buf_empty_set_i,
  output logic                lcd_status_cmd_half_empty_o,
  input  logic                lcd_status_cmd_half_empty_set_i,
  output logic                lcd_status_frame_late_o,
  input  logic                lcd_status_frame_late_set_i,
  output logic                lcd_status_te_timeout_o,
  input  logic                lcd_status_te_timeout_set_i,
  output logic                lcd_status_pixel_abort_o,
  input  logic                lcd_status_pixel_abort_set_i,
  output logic                lcd_status_axi_err_o,
  input  logic                lcd_status_axi_err_set_i,
  output logic                lcd_status_addr_oob_o,
  input  logic                lcd_status_addr_oob_set_i,
  output logic                lcd_status_stride_err_o,
  input  logic                lcd_status_stride_err_set_i,
  output logic                lcd_status_fifo_underrun_o,
  input  logic                lcd_status_fifo_underrun_set_i,
  output logic                lcd_status_mode_switch_err_o,
  input  logic                lcd_status_mode_switch_err_set_i,
  output logic                lcd_status_te_cfg_err_o,
  input  logic                lcd_status_te_cfg_err_set_i,
  output logic                lcd_status_wr_timeout_o,
  input  logic                lcd_status_wr_timeout_set_i,
  output logic                lcd_status_resx_cfg_warn_o,
  input  logic                lcd_status_resx_cfg_warn_set_i,

  // LCD_STATUS Live RO bits [20:16]
  input  logic                lcd_status_spi_busy_i,
  input  logic                lcd_status_dma_busy_i,
  input  logic                lcd_status_frame_active_i,
  input  logic                lcd_status_resx_active_i,

  // --------------------------------------------------------------------------
  // LCD_IRQ_EN Register Fields
  // --------------------------------------------------------------------------
  output logic                lcd_irq_en_frame_done_en_o,
  output logic                lcd_irq_en_resx_done_en_o,
  output logic                lcd_irq_en_buf_empty_en_o,
  output logic                lcd_irq_en_cmd_half_empty_en_o,
  output logic                lcd_irq_en_frame_late_en_o,
  output logic                lcd_irq_en_te_timeout_en_o,
  output logic                lcd_irq_en_pixel_abort_en_o,
  output logic                lcd_irq_en_axi_err_en_o,
  output logic                lcd_irq_en_addr_oob_en_o,
  output logic                lcd_irq_en_stride_err_en_o,
  output logic                lcd_irq_en_fifo_underrun_en_o,
  output logic                lcd_irq_en_mode_switch_err_en_o,
  output logic                lcd_irq_en_te_cfg_err_en_o,
  output logic                lcd_irq_en_wr_timeout_en_o,
  output logic                lcd_irq_en_resx_cfg_warn_en_o,

  // --------------------------------------------------------------------------
  // Frame Buffer & Stride
  // --------------------------------------------------------------------------
  output logic [31:0]         lcd_fb0_addr_fb0_addr_o,
  output logic [31:0]         lcd_fb1_addr_fb1_addr_o,
  output logic [15:0]         lcd_stride_stride_o,

  // --------------------------------------------------------------------------
  // Partial Update Window (Y only — X dropped)
  // --------------------------------------------------------------------------
  output logic [11:0]         lcd_pu_y_pu_y_start_o,
  output logic [11:0]         lcd_pu_y_pu_y_end_o,

  // --------------------------------------------------------------------------
  // SPI Config
  // --------------------------------------------------------------------------
  output logic                lcd_spi_cfg_cpol_o,
  output logic                lcd_spi_cfg_wire_sel_o,
  output logic [3:0]          lcd_spi_cfg_cs_setup_o,
  output logic [3:0]          lcd_spi_cfg_cs_hold_o,
  output logic [3:0]          lcd_spi_cfg_cs_idle_o,
  output logic [3:0]          lcd_spi_cfg_dcx_setup_o,
  output logic [3:0]          lcd_spi_cfg_dcx_hold_o,
  output logic                lcd_spi_cfg_timing_bypass_o,
  output logic                lcd_spi_cfg_fifo_flush_o,
  input  logic                lcd_spi_cfg_fifo_flush_clr_i,

  // --------------------------------------------------------------------------
  // TE Config
  // --------------------------------------------------------------------------
  output logic [7:0]          lcd_te_cfg_te_fps_num_o,
  output logic [7:0]          lcd_te_cfg_te_fps_den_o,
  output logic                lcd_te_cfg_te_pol_o,

  // --------------------------------------------------------------------------
  // RESX Config
  // --------------------------------------------------------------------------
  output logic [15:0]         lcd_resx_cfg0_resx_width_o,
  output logic [15:0]         lcd_resx_cfg1_resx_delay_o,
  output logic                lcd_resx_cfg1_resx_assert_o,
  input  logic                lcd_resx_cfg1_resx_assert_clr_i,

  // --------------------------------------------------------------------------
  // Command FIFO
  // --------------------------------------------------------------------------
  output logic [31:0]         lcd_cmd_fifo_cmd_entry_o,
  output logic                lcd_cmd_fifo_cmd_entry_wr_o,
  input  logic [5:0]          lcd_cmd_status_cmd_fifo_level_i,
  input  logic                lcd_cmd_status_cmd_fifo_full_i,
  input  logic                lcd_cmd_status_cmd_fifo_empty_i,
  input  logic                lcd_cmd_status_cmd_fifo_half_empty_i,

  // --------------------------------------------------------------------------
  // Error / Version / Info (Read-Only)
  // --------------------------------------------------------------------------
  input  logic [31:0]         lcd_err_addr_err_addr_i,
  input  logic [7:0]          lcd_version_ip_ver_minor_i,
  input  logic [7:0]          lcd_version_ip_ver_major_i,
  input  logic [15:0]         lcd_version_ip_id_i,
  input  logic [11:0]         lcd_info_max_col_i,
  input  logic [11:0]         lcd_info_max_row_i,

  // --------------------------------------------------------------------------
  // Frame Control
  // --------------------------------------------------------------------------
  output logic                lcd_frame_ctrl_frame_ready_o,
  input  logic                lcd_frame_ctrl_frame_ready_clr_i,
  input  logic [7:0]          lcd_frame_ctrl_frame_count_i,

  // --------------------------------------------------------------------------
  // Line Buffer Status (Read-Only)
  // --------------------------------------------------------------------------
  input  logic                lcd_linebuf_status_buf_a_full_i,
  input  logic                lcd_linebuf_status_buf_b_full_i,
  input  logic                lcd_linebuf_status_buf_a_empty_i,
  input  logic                lcd_linebuf_status_buf_b_empty_i,
  input  logic                lcd_linebuf_status_active_wr_buf_i,
  input  logic                lcd_linebuf_status_active_rd_buf_i,

  // --------------------------------------------------------------------------
  // Slave Buffer / Info (Read-Only)
  // --------------------------------------------------------------------------
  input  logic [31:0]         lcd_slave_bufa_addr_bufa_addr_i,
  input  logic [31:0]         lcd_slave_bufb_addr_bufb_addr_i,
  input  logic [31:0]         lcd_slave_info_aperture_size_i,

  // --------------------------------------------------------------------------
  // TE Timeout Config
  // --------------------------------------------------------------------------
  output logic [31:0]         lcd_te_timeout_te_timeout_thresh_o,

  // --------------------------------------------------------------------------
  // Raw Status (Read-Only — live unlatched debug view)
  // --------------------------------------------------------------------------
  input  logic [15:0]         lcd_raw_status_raw_i,
  input  logic [4:0]          lcd_raw_status_live_i,

  // --------------------------------------------------------------------------
  // IRQ Output — PCLK domain, level-sensitive to SoC IRQ controller
  // SoC must synchronize lcd_irq_o from PCLK to sys_clk via 2-FF synchronizer.
  // HW _set inputs (sys_clk) must be synchronized to PCLK at top level.
  // --------------------------------------------------------------------------
  output logic                lcd_irq_o
);

  // --------------------------------------------------------------------------
  // Register Block Instance
  // --------------------------------------------------------------------------
  lcd_regs_apb u_lcd_regs_apb (
    .PCLK                                   (PCLK),
    .PRESETn                                (PRESETn),
    .PSEL                                   (PSEL),
    .PENABLE                                (PENABLE),
    .PWRITE                                 (PWRITE),
    .PADDR                                  (PADDR),
    .PWDATA                                 (PWDATA),
    .PRDATA                                 (PRDATA),
    .PREADY                                 (PREADY),
    .PSLVERR                                (PSLVERR),

    .lcd_ctrl_dma_en                        (lcd_ctrl_dma_en_o),
    .lcd_ctrl_te_en                         (lcd_ctrl_te_en_o),
    .lcd_ctrl_partial_en                    (lcd_ctrl_partial_en_o),
    .lcd_ctrl_byte_swap                     (lcd_ctrl_byte_swap_o),
    .lcd_ctrl_fb_sel                        (lcd_ctrl_fb_sel_o),
    .lcd_ctrl_soft_rst                      (lcd_ctrl_soft_rst_o),
    .lcd_ctrl_soft_rst_clr                  (lcd_ctrl_soft_rst_clr_i),
    .lcd_ctrl_force_cmd                     (lcd_ctrl_force_cmd_o),
    .lcd_ctrl_force_cmd_clr                 (lcd_ctrl_force_cmd_clr_i),
    .lcd_ctrl_dma_src                       (lcd_ctrl_dma_src_o),
    .lcd_ctrl_auto_buf_sel                  (lcd_ctrl_auto_buf_sel_o),
    .lcd_ctrl_sw_buf_wr_sel                 (lcd_ctrl_sw_buf_wr_sel_o),
    .lcd_ctrl_buf_flush                     (lcd_ctrl_buf_flush_o),
    .lcd_ctrl_buf_flush_clr                 (lcd_ctrl_buf_flush_clr_i),

    .lcd_status_frame_done                  (lcd_status_frame_done_o),
    .lcd_status_frame_done_set              (lcd_status_frame_done_set_i),
    .lcd_status_resx_done                   (lcd_status_resx_done_o),
    .lcd_status_resx_done_set               (lcd_status_resx_done_set_i),
    .lcd_status_buf_empty                   (lcd_status_buf_empty_o),
    .lcd_status_buf_empty_set               (lcd_status_buf_empty_set_i),
    .lcd_status_cmd_half_empty              (lcd_status_cmd_half_empty_o),
    .lcd_status_cmd_half_empty_set          (lcd_status_cmd_half_empty_set_i),
    .lcd_status_frame_late                  (lcd_status_frame_late_o),
    .lcd_status_frame_late_set              (lcd_status_frame_late_set_i),
    .lcd_status_te_timeout                  (lcd_status_te_timeout_o),
    .lcd_status_te_timeout_set              (lcd_status_te_timeout_set_i),
    .lcd_status_pixel_abort                 (lcd_status_pixel_abort_o),
    .lcd_status_pixel_abort_set             (lcd_status_pixel_abort_set_i),
    .lcd_status_axi_err                     (lcd_status_axi_err_o),
    .lcd_status_axi_err_set                 (lcd_status_axi_err_set_i),
    .lcd_status_addr_oob                    (lcd_status_addr_oob_o),
    .lcd_status_addr_oob_set                (lcd_status_addr_oob_set_i),
    .lcd_status_stride_err                  (lcd_status_stride_err_o),
    .lcd_status_stride_err_set              (lcd_status_stride_err_set_i),
    .lcd_status_fifo_underrun               (lcd_status_fifo_underrun_o),
    .lcd_status_fifo_underrun_set           (lcd_status_fifo_underrun_set_i),
    .lcd_status_mode_switch_err             (lcd_status_mode_switch_err_o),
    .lcd_status_mode_switch_err_set         (lcd_status_mode_switch_err_set_i),
    .lcd_status_te_cfg_err                  (lcd_status_te_cfg_err_o),
    .lcd_status_te_cfg_err_set              (lcd_status_te_cfg_err_set_i),
    .lcd_status_wr_timeout                  (lcd_status_wr_timeout_o),
    .lcd_status_wr_timeout_set              (lcd_status_wr_timeout_set_i),
    .lcd_status_resx_cfg_warn               (lcd_status_resx_cfg_warn_o),
    .lcd_status_resx_cfg_warn_set           (lcd_status_resx_cfg_warn_set_i),
    .lcd_status_spi_busy                    (lcd_status_spi_busy_i),
    .lcd_status_dma_busy                    (lcd_status_dma_busy_i),
    .lcd_status_frame_active                (lcd_status_frame_active_i),
    .lcd_status_resx_active                 (lcd_status_resx_active_i),

    .lcd_irq_en_frame_done_en               (lcd_irq_en_frame_done_en_o),
    .lcd_irq_en_resx_done_en                (lcd_irq_en_resx_done_en_o),
    .lcd_irq_en_buf_empty_en                (lcd_irq_en_buf_empty_en_o),
    .lcd_irq_en_cmd_half_empty_en           (lcd_irq_en_cmd_half_empty_en_o),
    .lcd_irq_en_frame_late_en               (lcd_irq_en_frame_late_en_o),
    .lcd_irq_en_te_timeout_en               (lcd_irq_en_te_timeout_en_o),
    .lcd_irq_en_pixel_abort_en              (lcd_irq_en_pixel_abort_en_o),
    .lcd_irq_en_axi_err_en                  (lcd_irq_en_axi_err_en_o),
    .lcd_irq_en_addr_oob_en                 (lcd_irq_en_addr_oob_en_o),
    .lcd_irq_en_stride_err_en               (lcd_irq_en_stride_err_en_o),
    .lcd_irq_en_fifo_underrun_en            (lcd_irq_en_fifo_underrun_en_o),
    .lcd_irq_en_mode_switch_err_en          (lcd_irq_en_mode_switch_err_en_o),
    .lcd_irq_en_te_cfg_err_en               (lcd_irq_en_te_cfg_err_en_o),
    .lcd_irq_en_wr_timeout_en               (lcd_irq_en_wr_timeout_en_o),
    .lcd_irq_en_resx_cfg_warn_en            (lcd_irq_en_resx_cfg_warn_en_o),

    .lcd_fb0_addr_fb0_addr                  (lcd_fb0_addr_fb0_addr_o),
    .lcd_fb1_addr_fb1_addr                  (lcd_fb1_addr_fb1_addr_o),
    .lcd_stride_stride                      (lcd_stride_stride_o),

    .lcd_pu_y_pu_y_start                    (lcd_pu_y_pu_y_start_o),
    .lcd_pu_y_pu_y_end                      (lcd_pu_y_pu_y_end_o),

    .lcd_spi_cfg_cpol                       (lcd_spi_cfg_cpol_o),
    .lcd_spi_cfg_wire_sel                   (lcd_spi_cfg_wire_sel_o),
    .lcd_spi_cfg_cs_setup                   (lcd_spi_cfg_cs_setup_o),
    .lcd_spi_cfg_cs_hold                    (lcd_spi_cfg_cs_hold_o),
    .lcd_spi_cfg_cs_idle                    (lcd_spi_cfg_cs_idle_o),
    .lcd_spi_cfg_dcx_setup                  (lcd_spi_cfg_dcx_setup_o),
    .lcd_spi_cfg_dcx_hold                   (lcd_spi_cfg_dcx_hold_o),
    .lcd_spi_cfg_timing_bypass              (lcd_spi_cfg_timing_bypass_o),
    .lcd_spi_cfg_fifo_flush                 (lcd_spi_cfg_fifo_flush_o),
    .lcd_spi_cfg_fifo_flush_clr             (lcd_spi_cfg_fifo_flush_clr_i),

    .lcd_te_cfg_te_fps_num                  (lcd_te_cfg_te_fps_num_o),
    .lcd_te_cfg_te_fps_den                  (lcd_te_cfg_te_fps_den_o),
    .lcd_te_cfg_te_pol                      (lcd_te_cfg_te_pol_o),

    .lcd_resx_cfg0_resx_width               (lcd_resx_cfg0_resx_width_o),
    .lcd_resx_cfg1_resx_delay               (lcd_resx_cfg1_resx_delay_o),
    .lcd_resx_cfg1_resx_assert              (lcd_resx_cfg1_resx_assert_o),
    .lcd_resx_cfg1_resx_assert_clr          (lcd_resx_cfg1_resx_assert_clr_i),

    .lcd_cmd_fifo_cmd_entry                 (lcd_cmd_fifo_cmd_entry_o),
    .lcd_cmd_fifo_cmd_entry_wr              (lcd_cmd_fifo_cmd_entry_wr_o),
    .lcd_cmd_status_cmd_fifo_level          (lcd_cmd_status_cmd_fifo_level_i),
    .lcd_cmd_status_cmd_fifo_full           (lcd_cmd_status_cmd_fifo_full_i),
    .lcd_cmd_status_cmd_fifo_empty          (lcd_cmd_status_cmd_fifo_empty_i),
    .lcd_cmd_status_cmd_fifo_half_empty     (lcd_cmd_status_cmd_fifo_half_empty_i),

    .lcd_err_addr_err_addr                  (lcd_err_addr_err_addr_i),
    .lcd_version_ip_ver_minor               (lcd_version_ip_ver_minor_i),
    .lcd_version_ip_ver_major               (lcd_version_ip_ver_major_i),
    .lcd_version_ip_id                      (lcd_version_ip_id_i),
    .lcd_info_max_col                       (lcd_info_max_col_i),
    .lcd_info_max_row                       (lcd_info_max_row_i),

    .lcd_frame_ctrl_frame_ready             (lcd_frame_ctrl_frame_ready_o),
    .lcd_frame_ctrl_frame_ready_clr         (lcd_frame_ctrl_frame_ready_clr_i),
    .lcd_frame_ctrl_frame_count             (lcd_frame_ctrl_frame_count_i),

    .lcd_linebuf_status_buf_a_full          (lcd_linebuf_status_buf_a_full_i),
    .lcd_linebuf_status_buf_b_full          (lcd_linebuf_status_buf_b_full_i),
    .lcd_linebuf_status_buf_a_empty         (lcd_linebuf_status_buf_a_empty_i),
    .lcd_linebuf_status_buf_b_empty         (lcd_linebuf_status_buf_b_empty_i),
    .lcd_linebuf_status_active_wr_buf       (lcd_linebuf_status_active_wr_buf_i),
    .lcd_linebuf_status_active_rd_buf       (lcd_linebuf_status_active_rd_buf_i),

    .lcd_slave_bufa_addr_bufa_addr          (lcd_slave_bufa_addr_bufa_addr_i),
    .lcd_slave_bufb_addr_bufb_addr          (lcd_slave_bufb_addr_bufb_addr_i),
    .lcd_slave_info_aperture_size           (lcd_slave_info_aperture_size_i),

    .lcd_te_timeout_te_timeout_thresh       (lcd_te_timeout_te_timeout_thresh_o),

    .lcd_raw_status_raw                     (lcd_raw_status_raw_i),
    .lcd_raw_status_live                    (lcd_raw_status_live_i)
  );

  // --------------------------------------------------------------------------
  // IRQ Generation — PCLK domain
  // irq_pending: combinational OR of all enabled W1C sticky bits.
  // lcd_irq_o:   registered — glitch-free level output to SoC IRQ controller.
  // Stays HIGH until SW clears all pending+enabled bits via W1C writes.
  // --------------------------------------------------------------------------
  logic irq_pending;

  always_comb begin
    irq_pending =
      (lcd_status_frame_done_o      & lcd_irq_en_frame_done_en_o)      |
      (lcd_status_resx_done_o       & lcd_irq_en_resx_done_en_o)       |
      (lcd_status_buf_empty_o       & lcd_irq_en_buf_empty_en_o)       |
      (lcd_status_cmd_half_empty_o  & lcd_irq_en_cmd_half_empty_en_o)  |
      (lcd_status_frame_late_o      & lcd_irq_en_frame_late_en_o)      |
      (lcd_status_te_timeout_o      & lcd_irq_en_te_timeout_en_o)      |
      (lcd_status_pixel_abort_o     & lcd_irq_en_pixel_abort_en_o)     |
      (lcd_status_axi_err_o         & lcd_irq_en_axi_err_en_o)         |
      (lcd_status_addr_oob_o        & lcd_irq_en_addr_oob_en_o)        |
      (lcd_status_stride_err_o      & lcd_irq_en_stride_err_en_o)      |
      (lcd_status_fifo_underrun_o   & lcd_irq_en_fifo_underrun_en_o)   |
      (lcd_status_mode_switch_err_o & lcd_irq_en_mode_switch_err_en_o) |
      (lcd_status_te_cfg_err_o      & lcd_irq_en_te_cfg_err_en_o)      |
      (lcd_status_wr_timeout_o      & lcd_irq_en_wr_timeout_en_o)      |
      (lcd_status_resx_cfg_warn_o   & lcd_irq_en_resx_cfg_warn_en_o);
  end

  always_ff @(posedge PCLK or negedge PRESETn) begin
    if (!PRESETn) lcd_irq_o <= 1'b0;
    else          lcd_irq_o <= irq_pending;
  end

endmodule
