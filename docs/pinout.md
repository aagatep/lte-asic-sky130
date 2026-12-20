# Lumina-IoT-130 SoC Pinout & Integration Guide

## Top-Level SoC Signal Groups (`lte_iot_soc_top`)

| Group | Signals | Dir | Width | Domain | Description |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Clocks & Reset** | `clk_bb`, `clk_aon`, `rst_n` | IN | 3 | `PD_AON`/`PD_BB` | 15.36 MHz system/baseband clock, 32.768 kHz RTC, async reset |
| **Wake & Ext IRQ** | `wake_in`, `ext_irq_i` | IN | 2 | `PD_AON`/`PD_BB` | PSM wake-up pin & external interrupt line (INTC bit 7) |
| **Host SPI Slave** | `host_spi_sclk`, `host_spi_cs_n`, `host_spi_mosi`, `host_spi_miso` | IN/OUT | 4 | `PD_AON` | Optional external MCU bypass access to LTE modem CSRs |
| **PMU Power/RF** | `pmu_bb_pwr_en`, `pmu_bb_iso_en`, `pmu_bb_ret_en`, `pmu_rf_en`, `pmu_rx_en`, `pmu_tx_en` | OUT | 6 | `PD_AON` | Switchable `PD_BB` power/isolation/retention & RFIC control |
| **Zero-IF RX/TX I/Q** | `iq_rx_valid`, `iq_rx_i/q[9:0]`, `iq_tx_valid`, `iq_tx_i/q[9:0]`, `rf_gain_ctrl[3:0]` | IN/OUT | 46 | `PD_BB` | 10-bit 1.92 MSPS baseband I/Q stream + 4-bit RF AGC |
| **16-bit GPIO** | `gpio_in[15:0]`, `gpio_out[15:0]`, `gpio_oe[15:0]` | IN/OUT | 48 | `PD_BB` | Bidirectional GPIO pad signals with edge/level IRQ |
| **I2C Master** | `i2c_scl_i`, `i2c_scl_oe`, `i2c_sda_i`, `i2c_sda_oe` | IN/OUT | 4 | `PD_BB` | Open-drain I2C master pad controls (100/400 kHz) |
| **SPI Master** | `spi_m_sclk`, `spi_m_mosi`, `spi_m_miso`, `spi_m_cs_n[3:0]` | IN/OUT | 7 | `PD_BB` | Mode-0 SPI master with 4 chip-select outputs |
| **Timer PWM** | `pwm_o` | OUT | 1 | `PD_BB` | Timer 1 hardware PWM output |
| **Ext Wishbone Bus** | `ext_wb_cyc_o`, `ext_wb_stb_o`, `ext_wb_we_o`, `ext_wb_sel_o[3:0]`, `ext_wb_adr_o[31:0]`, `ext_wb_dat_o[31:0]`, `ext_wb_dat_i[31:0]`, `ext_wb_ack_i` | IN/OUT | 104 | `PD_BB` | Full Wishbone B4 master expansion port (`0x4000_0000`–`0x7FFF_FFFF`) |
| **Debug / Status** | `cpu_halted_o`, `test_done_o`, `test_result_o[31:0]` | OUT | 34 | `PD_BB` | CPU halt indicator and firmware sanity-check tube |

> **Package / Shuttle Guidance:** For full external Wishbone exposure, target a 144/176-pin LQFP/BGA or Caravel-style wide padframe. For compact QFN-48/64 IoT packages, `ext_wb_*` can be multiplexed onto `gpio` or bridged via an 8-bit/16-bit serialized Wishbone bridge.
