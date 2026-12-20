# Lumina-IoT-130 — Silicon Bring-Up & Debug Playbook

This guide provides the exact bench procedure to bring up first-silicon packaged chips (or FPGA prototypes) and systematically debug any RTL, firmware, or physical hardware failure.

---

## 1. Evaluation Board & Power-Up Prerequisites

### Required Bench Supplies & Current Limits
| Rail | IHP SG13G2 | SKY130A | Initial Current Limit | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **`VDDIO`** | 3.30 V | 3.30 V | 50 mA | Power on **first** (ESD clamp ring) |
| **`VDD_AON`** | 1.20 V | 1.80 V | 20 mA | Always-On RTC/PMU rail |
| **`VDD_BB`** | 1.20 V | 1.80 V | 50 mA | Switchable SoC/LTE core rail |
| **`SIM_VCC`** | 1.80 V / 3.00 V | 1.80 V / 3.00 V | 30 mA | Switched LDO controlled by `sim_vcc_en_o` / `sim_vcc_3v0_o` |

### Required Clocks & Strapping Pins
- `clk_aon`: 32.768 kHz crystal oscillator (1.8V/3.3V square wave)
- `clk_bb`: 15.36 MHz TCXO ($\pm 2.5\text{ ppm}$ for LTE/NB-IoT carrier tolerance)
- `rst_n`: Hold **LOW** during power-rail ramp; release HIGH $\ge 1\text{ ms}$ after clocks stabilize
- `boot_sel_i`: `1` for normal SPI Flash cold-boot; `0` if using external SRAM/JTAG preload
- `dft_scan_en_i`: Tie **LOW** (`0`) for normal operation; drive **HIGH** (`1`) ONLY for ATPG scan / clock-gate bypass debug!

---

## 2. Step-by-Step Silicon Bring-Up Sequence

### Stage 0 — Smoke Test & Static Leakage Check
1. Hold `rst_n = 0`, `dft_scan_en_i = 0`, `wake_in = 0`.
2. Ramp `VDDIO` → `VDD_AON` → `VDD_BB`. Confirm quiescent current $< 5\text{ mA}$ (no shorts/latch-up).
3. Probe `clk_aon` (32.768 kHz) and `clk_bb` (15.36 MHz) at chip pins.

### Stage 1 — Zero-CPU Host SPI Bypass Sanity Check (Independent of CPU/SRAM)
Even if SPI Flash or SRAM has an issue, the external **Host SPI Slave** (`host_spi_*`) talks directly to `lte_spi_regfile`:
1. Release `rst_n = 1`, drive `wake_in = 1`.
2. Issue a 24-bit SPI Mode-0 Read to address `0x00` (`MOSI = 0x000000`).
3. **Expected:** `MISO` returns **`0x1305`** (`CHIP_ID`).
4. Write `0x002A` to `CELL_ID` (`0x09`) and read back `0x09` → confirms SPI shift logic, CDC synchronizer, and CSR flops are alive.

### Stage 2 — PMU PSM / eDRX Power-Gating & Sleep Current Check
1. Via Host SPI, read `STATUS` (`0x02`) bits `[2:0]` (`pmu_state`). Verify transitions `ST_PWR_UP_SEQ (2)` → `ST_RF_SETTLE (3)` → `ST_RX_SYNC (4)` and verify `pmu_bb_pwr_en = 1`, `pmu_bb_iso_en = 0`, `pmu_rf_en = 1`.
2. Write `PMU_T3324 = 0x0002`, `PMU_CTRL = 0x0001` (`enter_psm = 1`), pull `wake_in = 0`.
3. After ~62 ms, verify `pmu_bb_iso_en` rises **before** `pmu_bb_pwr_en` drops, and measure `VDD_AON` PSM current (target **~1.2 µA** on SG13G2 / **~3.5 µA** on SKY130A).
4. Pulse `wake_in = 1` and verify clean wake-up!

### Stage 3 — Mask BootROM Cold-Boot from External SPI NOR Flash
1. Program a standard JEDEC SPI NOR Flash (e.g., W25Q16JV on `spi_m_cs_n[0]`) at offset `0x000000` with `[len_lo, len_hi, build/sanity_soc_test.bin]`.
2. Set `boot_sel_i = 1`, toggle `rst_n` low→high.
3. Capture `spi_m_cs_n[0]`, `spi_m_sclk`, `spi_m_mosi`, `spi_m_miso` on a logic analyzer:
   - Verify JEDEC command `0x03 0x00 0x00 0x00` immediately after reset.
   - Verify `spi_m_cs_n[0]` deasserts after `len + 2` bytes and PicoRISC-V begins executing from SRAM!

### Stage 4 — Autonomous 12-Test Bare-Metal C Firmware Suite (`fw/sanity_soc_test.c`)
Monitor `test_done_o`, `test_result_o`, `gpio_out`, `pwm_o`, `sim_*`, `ble_*`, and `aud_*`:
- **Pass Criterion:** `test_done_o == 1` and `test_result_o == 0x600D_0001`.
- **Fail Code Decoding:** If `test_result_o` starts with `0xBAD0_xxxx`, the low 16 bits identify the exact failing subsystem:
  - `0x001x`: LTE Modem CSR / `CHIP_ID`
  - `0x002x`: GPIO loopback / edge IRQ
  - `0x003x`: Dual Timers / PWM / Timer0 IRQ
  - `0x004x`: DMA Ch0/Ch1 or Wishbone arbitration
  - `0x005x`: I2C open-drain ACK / readback
  - `0x006x`: SPI Master Mode-0 loopback
  - `0x007x`: External Wishbone Bus (`0x4000_0000`)
  - `0x008x`: LTE NB-IoT TX burst / `IRQ_LTE`
  - `0x009x`: Global LTE-M 6-PRB / `RF_BAND_CTRL`
  - `0x00Ax`: Nano-SIM 7816-3 card detect / ATR / parity / APDU
  - `0x00Bx`: FIPS-197 AES-128 NIST vector
  - `0x00Cx`: BLE Beacon TX/RX CRC-24 or BLE Audio BIS / ADPCM

### Stage 5 — Nano-SIM (4FF) Live Card Check
1. Insert a live commercial or test USIM Nano-SIM card (e.g., sysmoISIM-SJA2) into the 4FF socket with a 10 kΩ pull-up on `SIM_IO` to `SIM_VCC`.
2. Set `USIM_CLK_DIV = 1` (`15.36 MHz / 4 = 3.84 MHz` — compliant with ISO 7816-3 1–5 MHz spec) and `USIM_ETU_DIV = 372`.
3. Enable 1.8 V Class C (`USIM_CTRL = 0x39`), wait 1 ms, release `SIM_RST_N` (`0x3D`), and verify ATR starts with `0x3B` (direct convention) or `0x3F` (inverse) with zero parity errors (`USIM_STATUS[2] == 0`).

### Stage 6 — BLE Beacon & BLE Audio Bench Verification
1. Connect `ble_tx_bit_o` / `ble_ch_o` to a 2.4 GHz GFSK companion RF frontend (or SDR TX on 2402 MHz Ch 37).
2. Scan using any smartphone BLE scanner app (e.g., nRF Connect) → confirm non-connectable `"LTE5G!"` beacon appears with **Connectable = No**.
3. Probe `aud_bclk_o`, `aud_lrclk_o`, `aud_sdata_o` with an I2S DAC (e.g., MAX98357A) to hear decoded 4:1 IMA-ADPCM audio streamed over BLE BIS!

### Stage 7 — 4G/5G LTE-M / NB-IoT Over-the-Air Lab Bring-Up
1. Connect `iq_rx/tx_i/q` to an SDR Zero-IF frontend (e.g., LimeSDR / AD9361 @ 1.92 MSPS).
2. Run a local private LTE/NB-IoT eNodeB (e.g., **srsRAN** or **Amarisoft Callbox**) in a shielded RF box on Band 20 (806 MHz) or Band 12 (729 MHz).
3. Verify `LTE_SYNC_METRIC` peak, `STATUS[3] (sync_locked == 1)`, and `LTE_SYNC_CFO` convergence within ±200 Hz!

### Stage 8 — Off-Grid SIM-less Bring-Up & Store-and-Forward Relay (No Base Station / No SIM / No BLE Host)
To bring up field nodes or verify disaster/off-grid machine-to-machine and human-to-human relay without a Nano-SIM or carrier network:
1. Leave the Nano-SIM socket empty (`sim_det_i == 0`) and flash `build/mesh_sf_bringup.bin` to SPI NOR Flash.
2. On power-up, the unprovisioned node (`SF_NODE_CFG[16] == 0`) listens passively on BLE Ch 37 (`AA = 0x8E89BED6`).
3. Broadcast a **SIM-less Bring-Up Beacon** (`magic = 0x4255` `"BU"`, `flags = 0x7`, `ttl = 3`, payload `[assigned_node_id, mesh_group, lte_d2d_band, 1]`) from a handheld provisioner or neighboring Lumina-IoT-130 node.
4. Verify `SF_NODE_CFG[16]` transitions to `1` (auto-provisioned), `LTE_CTRL[9]` (`LTE_CTRL_D2D_SL`) activates SIM-less LTE D2D Sidelink on the provisioned band, and subsequent off-grid messages (`magic = 0x4D53` `"MS"`) are deduplicated, stored in `wb_sf_router`, decremented (`ttl - 1`), and bridged across both **BLE Beacons** and **LTE D2D Sidelink**!

### Stage 9 — 8× Autonomous Sequencers, External Accelerometer Wakeup & Whole-SoC 32.768 kHz ULP Mode
To validate ultra-low-power autonomous operation and zero-TCXO 32.768 kHz execution:
1. Flash `build/ulp_autoseq_test.bin` (or run `make sim-ulp`) and connect an external accelerometer interrupt output (e.g., LIS2DH12 `INT1`) to `gpio_in[8]` (or configure any subset of `gpio_in[15:0]` via `AON_GPIO_WAKE_MASK` / `AON_GPIO_WAKE_POL`).
2. Configure the 32.768 kHz internal RTC (`AON_RTC_CMP`, `AON_RTC_CTRL = 0x7`), program `SSM0..SSM7` via `SEQ_PROG_IDX`/`SEQ_PROG_OP`/`SEQ_PROG_IMM`, and arm CPU sleep (`AON_ULP_CTRL |= AON_ULP_CPU_SLEEP`).
3. **Probe `cpu_sleeping_o`:** Confirm `cpu_sleeping_o` goes HIGH while `SSM0` toggles `gpio_out[4]` and chains `SSM1` → DMA transfers on every 32.768 kHz RTC tick with the PicoRISC-V core completely clock-gated.
4. **External Accelerometer Filtering:** Trigger a sub-threshold tap (`< threshold`); confirm `SSM2` reads the sensor over Wishbone/I2C/SPI and discards it with `cpu_sleeping_o` staying HIGH (0 CPU wakeups). Trigger a high-G shock (`>= threshold`); confirm `SSM2` wakes the CPU (`cpu_sleeping_o -> 0`) and chains `SSM3` to transmit an emergency BLE alert beacon.
5. **Whole-SoC 32.768 kHz XTAL Mode:** Set `AON_ULP_32K_SEL` in `AON_ULP_CTRL` and poll `AON_ULP_32K_ACT == 1`. Probe **`tcxo_en_o`**: confirm `tcxo_en_o` drops LOW (shutting off the external 15.36 MHz TCXO) while the CPU, SRAM, DMA, and all 8 SSMs continue running glitch-free at 32.768 kHz; then clear `AON_ULP_32K_SEL` and confirm clean switch back to 15.36 MHz (`tcxo_en_o == 1`).

### Stage 10 — Switchable GPS/1PPS & Dual UART (Debug Console + HAM Radio CAT/KISS/Auto-PTT)
1. **UART0 Debug Console Bring-Up:** Connect a 3.3V USB-UART adapter to `uart0_tx_o` / `uart0_rx_i` at **115200 8N1** (default reset divider `133` @ 15.36 MHz). Verify boot banner and interactive newline-terminated CLI commands (`MATCH_CHAR = 0x0A`).
2. **GPS/1PPS Power-Switch Verification:** Confirm `gps_pwr_en_o == 0` at power-up (external GPS LNA/module powered OFF, internal `u_icg_gps` gated). Write `GPS_CTRL_PWR_EN | GPS_CTRL_PPS_EN | GPS_CTRL_PPS_OUT_EN` to turn GPS ON, verify `gps_pwr_en_o == 1`, measure `GPS_PPS_PERIOD_MEAS` (~15,360,000 cycles @ 15.36 MHz) for TCXO calibration, and verify GPS-RF-OFF 1PPS Holdover (`GPS_CTRL_PWR_EN = 0`, `GPS_CTRL_HOLDOVER = 1`) and full OFF (`GPS_CTRL = 0`).
3. **UART1 HAM Radio Remote Control:** Wire `uart1_tx_o`/`uart1_rx_i` to a transceiver CAT/TNC port (e.g., 9600/38400 bps), `uart1_rts_o` to the PTT optocoupler, and `uart1_cts_i` to radio Squelch/DCD. Enable `UART_CTRL_AUTO_PTT | UART_CTRL_DCD_HOLD` and set `UART1_HAM_CFG` (`0xC0` KISS FEND or `';'` CAT terminator + PTT lead/tail bit-times) to confirm collision-free remote rig control and APRS/AX.25 packet operation!

### Stage 11 — Scalable Clock Sweep (`32.768 kHz..128 MHz`), Multi-Mbps UART & LTE/BLE Pseudo-Hosting
1. **Scalable Clocks & Multi-Mbps UART (`make sim-clk-uart`):** Write `CLK_MODE_32KHZ (1)` through `CLK_MODE_128MHZ (9)` to `AON_CLK_CFG (0x2000_0C20)` and poll `AON_CLK_STAT_BUSY == 0`. Verify `tcxo_en_o` and `pll_en_o` track oscillator demand, and run high-speed UART transfers at `1, 2, 4, 8, and 16 Mbps` (`BAUD_DIV = 16` at 16/32/64/128 MHz, `BAUD_DIV = 8` at 128 MHz).
2. **LTE Pseudo-Basestation & BLE Sensor Pseudo-Host (`make sim-pseudo-host`):** Run `fw/pseudo_host_lte_ble_test.c` to broadcast AES-128-encrypted Band-12/Band-28 LTE-M downlink bursts, detect UE uplink RSSI, collect external BLE sensor beacons on Ch 37, and bridge telemetry across BLE ↔ LTE.
3. **Full Peripherals & ULP Wakeups (`make sim-periph-ulp`):** Run `fw/periph_ulp_wakeup_test.c` to verify Timers/PWM, INTC priority claim, GPIO IRQs, I2C, SPI, ExtWB+DMA, internal 32.768 kHz RTC wakeup, and both active-high (`gpio_in[10]`) & active-low (`gpio_in[11]`) external GPIO wakeups from 32.768 kHz sleep.

---

## 3. Debug Playbook & Failure Mode Matrix

| Symptom | Likely Root Cause | Diagnostic Step / Register Probe | Fix |
| :--- | :--- | :--- | :--- |
| **Host SPI reads `0x0000` or `0xFFFF`** | `spi_sclk` > `clk_bb / 4` (violates oversampling CDC) or wrong SPI mode | Lower `spi_sclk` to $\le 1\text{ MHz}$, verify Mode 0 (CPOL=0, CPHA=0), check `rst_n == 1` | Keep `spi_sclk <= 3.8 MHz` at 15.36 MHz `clk_bb` |
| **LTE FFT/FEC stays silent after TX trigger** | ICG clock gates off (`PMU` still in sleep or `bb_rst_n == 0`) | Assert `dft_scan_en_i = 1` temporarily OR write `LTE_PMU_CTRL = 0x00FC` to override ICGs | Wait for `pmu_state >= 4` before starting bursts |
| **CPU hangs during periodic timer/peripheral tests** | Interrupt storm (ISR latency ~190 cycles exceeds timer compare period) | Probe `u_cpu.pc` in VCD or read `INTC_ACTIVE`; check if CPU loops inside `_trap_entry` | Ensure timer period $\ge 400$ cycles (`TIMER0_CMP >= 400`) |
| **Nano-SIM ATR parity error (`USIM_STATUS[2]=1`)** | Wrong `ETU_DIV`, weak `SIM_IO` pull-up, or card requires 3.0 V Class B | Scope `SIM_IO` rise time (< 1 µs); verify `ETU_DIV = 372` for cold ATR | Use 4.7–10 kΩ pull-up; retry with `USIM_CTRL_3V0 = 1` if 1.8 V fails |
| **BLE scanner never sets `rx_pkt_valid`** | Channel mismatch (whitening seed depends on `ble_ch`), wrong Access Address, or `whiten_en` mismatch | Test with `BLE_CTRL_LOOPBACK = 1` first; verify `BLE_CH_CFG[5:0]` & `BLE_ACCESS_ADR` match TX | Ensure TX & RX use identical `ble_ch`, `ACCESS_ADR`, `CRC_INIT` |
| **LTE TX EVM > 12.5% or distorted spectrum** | ADC/DAC saturation or DC offset in zero-IF RFIC | Read `LTE_DFE_RSSI`; verify `DFE_CTRL[0]` (`dcoc_en=1`) & `agc_en=1`; inspect `iq_tx_i/q` headroom | Keep 10 dB PAPR backoff; verify saturating slice `fft_out_re[10:1]` |
| **BootROM fails to jump to SRAM** | SPI Flash missing 2-byte little-endian length header at offset 0 | Inspect first 6 bytes on `spi_m_miso` after `0x03 00 00 00` | Prepend 2-byte payload length (`len_lo, len_hi`) before `.bin` image |
| **Whole-SoC 32.768 kHz switch hangs** | `clk_aon` crystal not oscillating (glitch-free mux waits for active clock edges on both inputs) | Probe `clk_aon` pin with 10x oscilloscope probe; check `AON_ULP_STATUS[3]` (`ulp_32k_act`) | Verify 32.768 kHz XTAL load caps before asserting `AON_ULP_32K_SEL` |
| **CPU fails to wake from `cpu_sleeping_o`** | Wake source not enabled in `AON_ULP_CTRL` (`wake_en` bits) or `SSM` channel not armed | Read `AON_WAKE_STAT` (`0x2000_0C1C`) via Host SPI/debug or check `gpio_wake_mask` / `gpio_wake_pol` | Set `AON_ULP_WAKE_SSM_EN` / `AON_ULP_WAKE_RTC_EN` / `AON_ULP_WAKE_GPIO_EN` before setting `AON_ULP_CPU_SLEEP` |

### Waveform Debugging in Simulation (GTKWave)
Every RTL testbench automatically dumps a VCD file:
```bash
make sim-soc && gtkwave build/tb_lte_iot_soc_top.vcd
make sim-boot && gtkwave build/tb_bootrom_spi_flash.vcd
make sim-ulp && gtkwave build/tb_ulp_autoseq8.vcd
make sim-gps-uart && gtkwave build/tb_gps_uart_ham.vcd
```
Key debug signals to add first in GTKWave:
- CPU & Bus: `dut.u_cpu.pc`, `dut.u_cpu.instr`, `dut.u_cpu.state`, `dut.u_intc.active`, `dut.u_wb_ic.grant_m1`, `dut.u_wb_ic.grant_m2`
- 8× AutoSeq & ULP: `dut.clk_sys`, `dut.tcxo_en_o`, `dut.cpu_sleeping_o`, `dut.u_autoseq8.sch_state`, `dut.u_autoseq8.cur_ch`, `dut.u_aon_ulp.rtc_cnt`
- GPS/1PPS & Dual UART: `dut.gps_pwr_en_o`, `dut.u_gps_1pps.clk_gps_g`, `dut.gps_1pps_i`, `dut.gps_1pps_o`, `dut.uart0_tx_o`, `dut.uart1_tx_o`, `dut.uart1_rts_o`, `dut.uart1_cts_i`
- LTE Modem: `dut.u_lte_modem.seq_state`, `dut.u_lte_modem.u_fft128.state`, `dut.iq_tx_valid`, `dut.rf_band_sel`
- Nano-SIM & BLE: `dut.sim_clk_o`, `dut.sim_io_i`, `dut.ble_tx_valid_o`, `dut.u_ble_radio.rx_state`, `dut.aud_bclk_o`, `dut.aud_sdata_o`
