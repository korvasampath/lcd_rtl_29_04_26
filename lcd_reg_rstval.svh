// ============================================================================
// Auto-generated SystemVerilog Reset Value Header for LCD_CTRL
// Version: 1.0
// ============================================================================
// IMPORTANT: This file is auto-generated. Manual edits may be lost.
// For changes: Modify the XLS specification and regenerate.
//
// Usage: `include "lcd_reg_rstval.svh"
//        always_ff @(posedge clk or negedge rst_n)
//          if (!rst_n)
//            my_field_r <= `LCD_MY_REG_MY_FIELD_RST;
//
// What-if Analysis:
//   To test different defaults, modify values here without running reggen.
//   Then regenerate with reggen to make changes permanent.
// ============================================================================

`ifndef __LCD_REG_RSTVAL_SVH__
`define __LCD_REG_RSTVAL_SVH__

// ----------------------------------------------------------------------------
// Register-Level Reset Values (full 32-bit)
// ----------------------------------------------------------------------------
`define LCD_CTRL_RST 32'h00000000
`define LCD_STATUS_RST 32'h00000000
`define LCD_IRQ_EN_RST 32'h00000000
`define LCD_FB0_ADDR_RST 32'h00000000
`define LCD_FB1_ADDR_RST 32'h00000000
`define LCD_STRIDE_RST 32'h00000000
`define LCD_PU_Y_RST 32'h00000000
`define LCD_SPI_CFG_RST 32'h00044908
`define LCD_TE_CFG_RST 32'h00003C0F
`define LCD_RESX_CFG0_RST 32'h00001388
`define LCD_RESX_CFG1_RST 32'h00000064
`define LCD_CMD_FIFO_RST 32'h00000000
`define LCD_CMD_STATUS_RST 32'h00000180
`define LCD_ERR_ADDR_RST 32'h00000000
`define LCD_VERSION_RST 32'hAC1D0100
`define LCD_INFO_RST 32'h001400F0
`define LCD_FRAME_CTRL_RST 32'h00000000
`define LCD_LINEBUF_STATUS_RST 32'h0000000C
`define LCD_SLAVE_BUFA_ADDR_RST 32'h00000000
`define LCD_SLAVE_BUFB_ADDR_RST 32'h00000000
`define LCD_SLAVE_INFO_RST 32'h00000400
`define LCD_TE_TIMEOUT_RST 32'h00000000
`define LCD_RAW_STATUS_RST 32'h00000000

// ----------------------------------------------------------------------------
// Field-Level Reset Values (extracted from register reset values)
// Format: WIDTH'd VALUE
// ----------------------------------------------------------------------------
`define LCD_CTRL_DMA_EN_RST 1'd0
`define LCD_CTRL_TE_EN_RST 1'd0
`define LCD_CTRL_PARTIAL_EN_RST 1'd0
`define LCD_CTRL_BYTE_SWAP_RST 1'd0
`define LCD_CTRL_FB_SEL_RST 1'd0
`define LCD_CTRL_SOFT_RST_RST 1'd0
`define LCD_CTRL_FORCE_CMD_RST 1'd0
`define LCD_CTRL_DMA_SRC_RST 1'd0
`define LCD_CTRL_AUTO_BUF_SEL_RST 1'd0
`define LCD_CTRL_SW_BUF_WR_SEL_RST 1'd0
`define LCD_CTRL_BUF_FLUSH_RST 1'd0

`define LCD_STATUS_FRAME_DONE_RST 1'd0
`define LCD_STATUS_RESX_DONE_RST 1'd0
`define LCD_STATUS_BUF_EMPTY_RST 1'd0
`define LCD_STATUS_CMD_HALF_EMPTY_RST 1'd0
`define LCD_STATUS_FRAME_LATE_RST 1'd0
`define LCD_STATUS_TE_TIMEOUT_RST 1'd0
`define LCD_STATUS_PIXEL_ABORT_RST 1'd0
`define LCD_STATUS_AXI_ERR_RST 1'd0
`define LCD_STATUS_ADDR_OOB_RST 1'd0
`define LCD_STATUS_STRIDE_ERR_RST 1'd0
`define LCD_STATUS_FIFO_UNDERRUN_RST 1'd0
`define LCD_STATUS_MODE_SWITCH_ERR_RST 1'd0
`define LCD_STATUS_TE_CFG_ERR_RST 1'd0
`define LCD_STATUS_WR_TIMEOUT_RST 1'd0
`define LCD_STATUS_RESX_CFG_WARN_RST 1'd0
`define LCD_STATUS_SPI_BUSY_RST 1'd0
`define LCD_STATUS_DMA_BUSY_RST 1'd0
`define LCD_STATUS_FRAME_ACTIVE_RST 1'd0
`define LCD_STATUS_RESX_ACTIVE_RST 1'd0

`define LCD_IRQ_EN_FRAME_DONE_EN_RST 1'd0
`define LCD_IRQ_EN_RESX_DONE_EN_RST 1'd0
`define LCD_IRQ_EN_BUF_EMPTY_EN_RST 1'd0
`define LCD_IRQ_EN_CMD_HALF_EMPTY_EN_RST 1'd0
`define LCD_IRQ_EN_FRAME_LATE_EN_RST 1'd0
`define LCD_IRQ_EN_TE_TIMEOUT_EN_RST 1'd0
`define LCD_IRQ_EN_PIXEL_ABORT_EN_RST 1'd0
`define LCD_IRQ_EN_AXI_ERR_EN_RST 1'd0
`define LCD_IRQ_EN_ADDR_OOB_EN_RST 1'd0
`define LCD_IRQ_EN_STRIDE_ERR_EN_RST 1'd0
`define LCD_IRQ_EN_FIFO_UNDERRUN_EN_RST 1'd0
`define LCD_IRQ_EN_MODE_SWITCH_ERR_EN_RST 1'd0
`define LCD_IRQ_EN_TE_CFG_ERR_EN_RST 1'd0
`define LCD_IRQ_EN_WR_TIMEOUT_EN_RST 1'd0
`define LCD_IRQ_EN_RESX_CFG_WARN_EN_RST 1'd0

`define LCD_FB0_ADDR_FB0_ADDR_RST 32'd0

`define LCD_FB1_ADDR_FB1_ADDR_RST 32'd0

`define LCD_STRIDE_STRIDE_RST 16'd0

`define LCD_PU_Y_PU_Y_START_RST 12'd0
`define LCD_PU_Y_PU_Y_END_RST 12'd0

`define LCD_SPI_CFG_CPOL_RST 1'd0
`define LCD_SPI_CFG_WIRE_SEL_RST 1'd0
`define LCD_SPI_CFG_CS_SETUP_RST 4'd2
`define LCD_SPI_CFG_CS_HOLD_RST 4'd4
`define LCD_SPI_CFG_CS_IDLE_RST 4'd2
`define LCD_SPI_CFG_DCX_SETUP_RST 4'd1
`define LCD_SPI_CFG_DCX_HOLD_RST 4'd1
`define LCD_SPI_CFG_TIMING_BYPASS_RST 1'd0
`define LCD_SPI_CFG_FIFO_FLUSH_RST 1'd0

`define LCD_TE_CFG_TE_FPS_NUM_RST 8'd15
`define LCD_TE_CFG_TE_FPS_DEN_RST 8'd60
`define LCD_TE_CFG_TE_POL_RST 1'd0

`define LCD_RESX_CFG0_RESX_WIDTH_RST 16'd5000

`define LCD_RESX_CFG1_RESX_DELAY_RST 16'd100
`define LCD_RESX_CFG1_RESX_ASSERT_RST 1'd0

`define LCD_CMD_FIFO_CMD_ENTRY_RST 32'd0

`define LCD_CMD_STATUS_CMD_FIFO_LEVEL_RST 6'd0
`define LCD_CMD_STATUS_CMD_FIFO_FULL_RST 1'd0
`define LCD_CMD_STATUS_CMD_FIFO_EMPTY_RST 1'd1
`define LCD_CMD_STATUS_CMD_FIFO_HALF_EMPTY_RST 1'd1

`define LCD_ERR_ADDR_ERR_ADDR_RST 32'd0

`define LCD_VERSION_IP_VER_MINOR_RST 8'd0
`define LCD_VERSION_IP_VER_MAJOR_RST 8'd1
`define LCD_VERSION_IP_ID_RST 16'd44061

`define LCD_INFO_MAX_COL_RST 12'd240
`define LCD_INFO_MAX_ROW_RST 12'd320

`define LCD_FRAME_CTRL_FRAME_READY_RST 1'd0
`define LCD_FRAME_CTRL_FRAME_COUNT_RST 8'd0

`define LCD_LINEBUF_STATUS_BUF_A_FULL_RST 1'd0
`define LCD_LINEBUF_STATUS_BUF_B_FULL_RST 1'd0
`define LCD_LINEBUF_STATUS_BUF_A_EMPTY_RST 1'd1
`define LCD_LINEBUF_STATUS_BUF_B_EMPTY_RST 1'd1
`define LCD_LINEBUF_STATUS_ACTIVE_WR_BUF_RST 1'd0
`define LCD_LINEBUF_STATUS_ACTIVE_RD_BUF_RST 1'd0

`define LCD_SLAVE_BUFA_ADDR_BUFA_ADDR_RST 32'd0

`define LCD_SLAVE_BUFB_ADDR_BUFB_ADDR_RST 32'd0

`define LCD_SLAVE_INFO_APERTURE_SIZE_RST 32'd1024

`define LCD_TE_TIMEOUT_TE_TIMEOUT_THRESH_RST 32'd0

`define LCD_RAW_STATUS_RAW_RST 16'd0
`define LCD_RAW_STATUS_LIVE_RST 5'd0

`endif // __LCD_REG_RSTVAL_SVH__
