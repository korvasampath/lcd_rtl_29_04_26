// LCD Controller RTL filelist
// Usage:
//   Verilator : verilator --lint-only -sv -f rtl/rtl.f --top-module lcd_ctrl_top
//   VCS       : vcs -sverilog -f rtl/rtl.f -top lcd_ctrl_top
//   Xcelium   : xrun -sv -f rtl/rtl.f -top lcd_ctrl_top
//
// Include path for header files (.svh) is set via +incdir below.

+incdir+rtl/

// --------------------------------------------------------------------------
// Primitives / shared cells  (no dependencies)
// --------------------------------------------------------------------------
rtl/lcd_2ff_sync.sv

// --------------------------------------------------------------------------
// Async FIFO building blocks  (depend on lcd_2ff_sync)
// --------------------------------------------------------------------------
rtl/lcd_async_fifo_mem.sv
rtl/lcd_async_fifo_rptr.sv
rtl/lcd_async_fifo_wptr.sv
rtl/lcd_async_fifo.sv

// --------------------------------------------------------------------------
// SRAM placeholder  (no dependencies)
// --------------------------------------------------------------------------
rtl/lcd_pp_sram.sv

// --------------------------------------------------------------------------
// CDC wrappers  (depend on lcd_2ff_sync)
// --------------------------------------------------------------------------
rtl/lcd_cdc_a2s.sv
rtl/lcd_cdc_s2a.sv
rtl/lcd_cdc_c2s.sv
rtl/lcd_cdc_c2a.sv
rtl/lcd_cdc_pulse_a2s.sv
rtl/lcd_cdc_pulse_s2a.sv

// --------------------------------------------------------------------------
// AXI slave + DMA engine  (depend on primitives; no FIFO dependency)
// --------------------------------------------------------------------------
rtl/lcd_axi_slave.sv
rtl/lcd_dma_engine.sv

// --------------------------------------------------------------------------
// Functional blocks  (depend on async FIFO, SRAM, 2ff_sync)
// --------------------------------------------------------------------------
rtl/lcd_pp_ctrl.sv
rtl/lcd_cmd_fifo.sv
rtl/lcd_async_fifo_ctrl.sv
rtl/lcd_spi_engine.sv
rtl/lcd_resx_ctrl.sv
rtl/lcd_te_sync.sv

// --------------------------------------------------------------------------
// Register block  (auto-generated, depends on lcd_reg_addr.svh + lcd_reg_rstval.svh)
// --------------------------------------------------------------------------
rtl/lcd_regs_apb.sv
rtl/lcd_apb_slave_top.sv

// --------------------------------------------------------------------------
// Top-level integration  (depends on all blocks above)
// --------------------------------------------------------------------------
rtl/lcd_ctrl_top.sv
