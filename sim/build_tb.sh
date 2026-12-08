#!/bin/bash
# 编译整套演示 SoC 的 Verilator 仿真(CPU 137.5 MHz 域 + 外设 93.75 MHz 域 + 邮箱跨域 + 相机 + 预处理 + TPU + HDMI + UART/GPIO)
# 依赖:verilator 5.x。RTL 全部取自 ../source_demo(与位流同一份源码;网口模块不在仿真里,soc_demo 的 NET_ENABLE=0 时走串口)。
set -e
cd "$(dirname "$0")"
R=../source_demo
verilator --binary -DOOO_SIM -j 2 --timing -Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN -O3 --top-module tb_demo \
  -I$R --Mdir obj_demo \
  tb_demo.sv ddr_model_demo.sv ov5640_config_sim.v afifo_16i_64o_512_sim.v $R/camera_mmio.v $R/ov5640_capture.v \
  $R/soc_demo.v $R/demo_mmio_cdc.v $R/demo_iobus.v $R/demo_ddr_arb.v $R/preprocess_mmio.v $R/hdmi_display.v $R/font_rom.v \
  $R/tpu_mmio.v $R/tpu_dma.v $R/tpu_conv_engine.v \
  $R/ooo_core.v $R/ooo_frontend.v $R/ooo_tage.v $R/ooo_decode.v $R/ooo_iq.v $R/ooo_prf.v \
  $R/ooo_lsu.v $R/ooo_ram.v $R/ooo_tcm.v $R/ooo_xbar.v $R/ooo_mmio.v $R/ooo_icache.v \
  $R/ooo_dcache.v $R/ooo_ddr_port.v mul_model.v \
  $R/csr_file.v $R/uart_mmio.v $R/uart_tx.v $R/uart_rx.v $R/uart_rx_fifo.v \
  $R/gpio_mmio.v 2>&1 | grep -E "%Error" | head -30 || true
ls -la obj_demo/Vtb_demo
