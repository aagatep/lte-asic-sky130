# Lumina-IoT-130 — Pre-Tapeout Signoff Checklist

Use this gate checklist before submitting GDSII to an **IHP SG13G2 MPW** or **SkyWater SKY130A / ChipFoundry** shuttle.

## 1. RTL Freeze & Functional Verification
- [x] **Static Verilog & Port Connectivity (`make lint`):** 36 RTL modules, 17 testbenches (16 RTL + 1 post-synthesis GLS), 0 errors.
- [x] **Zero-Warning Synthesis Compilation (`make tapeout-audit`):** `iverilog -g2001 -Wall -DSYNTHESIS` produces **0 errors and 0 warnings**.
- [x] **No Non-Synthesizable Constructs:** All `initial`, `$readmemh`, and `$write` blocks strictly guarded under `` `ifndef SYNTHESIS ``.
- [x] **Golden DSP / PHY Bit-Accuracy (`make sim-py`, `make c-sanity`):** 52.90 dB FFT SQNR, 0.18% round-trip EVM, NPSS sync & CFO verified, QPSK AWGN waterfall verified, BLE Ch-37 whitening & CRC-24 verified.
- [x] **Standalone PHY Block RTL Sims (`sim-fft`, `sim-fec`, `sim-npss`, `sim-top`):** All PASS under Icarus Verilog 13.0.
- [x] **Full SoC Bare-Metal RV32I C Firmware Co-Sim (`make sim-soc`):** All 12 subsystems (LTE CSR/PMU, GPIO+IRQ, Timers/PWM+IRQ, DMA Mem2Mem & LTE FIFO, I2C, SPI, Ext Wishbone, LTE NB-IoT TX, Global LTE-M 6-PRB & 11-Band RF, ISO 7816-3 Nano-SIM ATR/APDU, NIST FIPS-197 AES-128, BLE Non-Connectable Beacon TX/RX & BLE Audio BIS/ADPCM/I2S) PASS in 40,668 cycles.
- [x] **Cold-Boot Silicon Test (`make sim-boot`):** Booting from completely empty SRAM via Mask BootROM (`0x3000_0000`) over JEDEC SPI Flash (`0x03`) PASS.
- [x] **Off-Grid Store-and-Forward & SIM-less Bring-Up (`make sim-mesh`):** Verified with `sim_det_i = 0`, zero LTE base station, and zero BLE host — SIM-less auto-provisioning (`ID=0x42`), duplicate suppression, TTL decrement, and cross-radio LTE D2D ↔ BLE forwarding PASS.
- [x] **8× Autonomous Sequencers, Accel Wakeup & Whole-SoC 32.768 kHz ULP (`make sim-ulp`):** All 8 SSMs (`SSM0..SSM7`), CPU sleep ICG during 32.768 kHz RTC→SSM0→SSM1→DMA, accelerometer sub-threshold filtering (0 CPU wakeups) vs shock wakeup + SSM3 BLE alert beacon, and glitch-free whole-SoC 32.768 kHz XTAL mode (`tcxo_en_o = 0`) PASS.
- [x] **Switchable GPS/1PPS & Dual UART HAM Radio (`make sim-gps-uart`):** Default-OFF & full-OFF zero-clock-edge gating (`gps_pwr_en_o=0`, `u_icg_gps` frozen), IS-GPS-200 L1 C/A PRN-1 (octal `1440`, `+1023`) & PRN-2 rejection, 1PPS capture + AutoSeq8 sync + GPS-RF-OFF holdover, UART0 debug console TX/RX, and UART1 HAM Auto-PTT lead/tail + DCD hold-off + KISS/CAT framing PASS.
- [x] **Scalable Clocks (`32kHz..128MHz`) & 1–16 Mbps UART (`make sim-clk-uart`):** All 9 frequencies (`32.768 kHz, 1, 2, 4, 8, 16, 32, 64, 128 MHz`) verified against exact wall-clock ns periods (err <= 0.006%), GPS 1PPS scaled 4× from 16 MHz to 64 MHz, and Dual UART verified at `1, 2, 4, 8, and 16 Mbps` PASS.
- [x] **LTE Pseudo-Basestation & BLE Sensor Pseudo-Host (`make sim-pseudo-host`):** Band-12/Band-28 LTE-M downlink MIB/SIB1 + UE uplink RSSI + RRC-ACK, 2 external whitened/CRC-24 BLE environmental sensor packets, BLE host sync beacon + I2S BIS audio, and BLE→LTE telemetry relay PASS.
- [x] **Peripherals & 32kHz / Ext-GPIO ULP Wakeups (`make sim-periph-ulp`):** Timers/PWM, INTC priority claim, GPIO loopback/IRQ, I2C, SPI, ExtWB+DMA, internal 32.768 kHz RTC wakeup (TCXO=0, PLL=0), and external active-high (`gpio_in[10]`) & active-low (`gpio_in[11]`) GPIO wakeups PASS.
- [x] **Dual-Chip Standalone Emergency Proofs (`make sim-emerg-lte`, `make sim-emerg-ble-audio`):** Two independent `lte_iot_soc_top` ASICs running SIM-less & tower-less verified end-to-end: Band-28 LTE Central Broadcast → Storm-Faded RF Channel → Field Receiver (`OTA_IQ=275`, DTN cached, UART0 `'WX_ALERT_RX!'`) and BLE Audio BIS TX → Air Link → BLE Audio RX (`OTA_BITS=512`, `PCM=[-19412..+18114]`, `I2S_BCLK=544`, UART0 `'BLE_AUD_OK!'`) PASS.
- [x] **3-Node Cross-Over Interoperability Audio Proofs (`make sim-xover-lte2ble`, `make sim-xover-ble2lte`):** Three live `lte_iot_soc_top` ASICs (`Node X ↔ Gateway Bridge G ↔ Node Y`) verified bit-exact end-to-end in both directions: LTE TX Audio (Band-28 6-PRB OFDM + K=7 TBCC/Viterbi) → DTN Bridge → BLE RX Audio (`LTE_IQ=549`, `BLE_BITS=512`, exact `PCM=[-19412..+18114]`, `I2S=544`, UART0 `'XOVER_L2B_OK!'`) and BLE TX Audio → DTN Bridge → LTE RX Audio (`BLE_BITS=512`, `LTE_IQ=549`, exact `PCM=[-19412..+18114]`, `I2S=544`, UART0 `'XOVER_B2L_OK!'`) PASS.

## 2. Design-For-Testability (DFT) & Silicon Bring-Up Hooks
- [x] **ICG & Clock-Mux Scan Bypass:** All 8 `icg_cell` instances and all 3 `clk_mux_glitchfree` instances wired to top-level `dft_scan_en_i`.
- [x] **Zero-CPU Host SPI Backdoor:** `host_spi_*` allows reading `CHIP_ID=0x1305` and controlling LTE/PMU registers even if CPU/SRAM fails.
- [x] **Mask BootROM Revision Signature:** Readable at `0x3000_01FC` (`0x1305_B001`).
- [x] **Internal Digital Loopbacks (BIST):** Built-in loopback bits for both LTE I/Q (`LTE_CTRL[4]`) and BLE radio (`BLE_CTRL[4]`).

## 3. Synthesis, Hard Macros & Physical Implementation
- [x] **Hard SRAM Macro RTL Mapping (`wb_sram.v`, `sram_128x32.v`):** Both IHP SG13G2 (`4× RM_IHPSG13_1P_1024x32_c2_bm_bist` + `2× RM_IHPSG13_1P_256x32_c2_bm_bist`) and SKY130A (`8× sky130_sram_2kbyte_1rw1r_32x512_8` + `2× sky130_sram_1kbyte_1rw1r_32x256_8`) hard-macro builds compile with **0 errors and 0 warnings** (`-DPDK_SG13G2_SRAM` / `-DPDK_SKY130_SRAM`).
- [x] **Yosys 0.71 Logic Synthesis (`make synth` / `flow/scripts/synth_check.ys`):** Complete SoC synthesized cleanly to `build/lte_iot_soc_synth.v` with **`check -noinit -assert` = 0 problems** and **0 unintended latches**.
- [x] **Post-Synthesis Gate-Level Simulation (`make sim-gls` / `tb_gls_bootrom_synth.v`):** Yosys-synthesized gate-level netlist cold-booted from Mask BootROM over JEDEC SPI Flash into empty SRAM in **7,713 cycles** (`result = 0x600D_B007`, **0 X-propagation**, cycle-exact to RTL).
- [ ] **LibreLane RTL-to-GDSII (`make gds-ihp` / `make gds-sky130` — requires Docker/Nix Linux host):** Complete floorplan, PDN, placement, CTS, detailed routing, multi-corner OpenSTA (`WNS >= 0`), UPF power verification, padring/sealring merge, KLayout/Magic DRC (0 errors), Netgen LVS (100% match), and post-PnR SDF gate-level sim.
