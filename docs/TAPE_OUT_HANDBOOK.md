# Lumina-IoT-130 — Master Architecture, Design & Tapeout Handbook

**Target Processes:** IHP SG13G2 (130nm SiGe BiCMOS, 1.2 V Core / 3.3 V I/O — Primary) & SkyWater SKY130A (130nm CMOS, 1.8 V Core / 3.3 V I/O — Secondary)  
**Top-Level Core:** `rtl/lte_iot_soc_top.v` | **Foundry Padring Top:** `rtl/pdk/lumina_sg13g2_padring_top.v`  
**Silicon IDs:** LTE Modem `CHIP_ID = 0x1305` | Mask BootROM Signature `0x1305_B001`

---

## 1. Novel Architecture Overview & Design Philosophy

**Lumina-IoT-130** is an open-source, ultra-low-power **Global Cellular IoT + Short-Range BLE Broadcaster/Audio System-on-Chip (SoC)** tailored specifically for open-source 130nm silicon shuttles. Its core architectural innovations are:

1. **Unified 1.92 MSPS Dual-Mode 4G/5G Air Interface (`LTE-M` + `NB-IoT`):**
   - Both 3GPP NB-IoT (180 kHz / 1 PRB = 12 subcarriers) and LTE-M Cat-M1 (1.4 MHz / 6 PRBs = 72 subcarriers) share the exact same **128-point FFT @ 1.92 MSPS** ($128 \times 15\text{ kHz}$). Running the entire digital SoC at **15.36 MHz** ($8\times$ oversampled, $T_{\text{clk}} = 65.1\text{ ns}$) eliminates high-speed PLL timing risk on 130nm open-source standard cells while supporting both global cellular IoT modes via a single hardware bit (`LTE_CTRL_LTEM_6PRB`).
2. **Conflict-Free XOR-Parity Dual-Bank FFT (`rtl/lte_fft128.v`):**
   - Mapping sample address `a` to `(bank = ^a, offset = a[6:1])` guarantees that every Radix-2 butterfly pair $(A, B)$ resides in opposite single-port SRAM banks across all 7 stages—completing a 128-pt FFT/IFFT in 896 cycles (58.3 µs, comfortably inside one 71.4 µs OFDM symbol) with zero bank conflicts, 52.90 dB SQNR, and 0.18% round-trip EVM.
3. **Autonomous PicoRISC-V Control + Zero-CPU-Overhead DMA (`picorv32_lite.v` + `wb_dma.v`):**
   - A compact RV32I + Zicsr CPU (~2.6 kGE) manages 3GPP PSM/eDRX sleep, Nano-SIM APDU exchange, AES-128 security, global RF band switching, BLE beacons/audio, and sensor I2C/SPI polling, while a 2-channel Wishbone Master DMA streams packets directly between SRAM and LTE FIFOs.
4. **Strictly Non-Connectable BLE 5.x + Connectionless BLE Audio (BIS + 4:1 IMA-ADPCM + I2S):**
   - Eliminates the complex GATT/L2CAP connection state machine by enforcing `ADV_NONCONN_IND` (`0x2`) for customizable beacons and Unframed `BIS` (`0x0`) for broadcast audio—sharing one 7-bit whitening LFSR, 24-bit BLE CRC engine, and 64-byte TX/RX RAM alongside a multiplier-free 4:1 IMA-ADPCM codec and I2S serial audio output.
5. **Dual Power Domains + Cold-Boot Mask BootROM + Full DFT Clock Bypass:**
   - Always-on `PD_AON` (32.768 kHz RTC PMU) power-gates `PD_BB` during 3GPP PSM (~1.2 µA est. on IHP SG13G2). Six PDK-mapped ICG cells (`5` in `lte_iot_asic_top` + `u_icg_cpu` CPU sleep gate in `lte_iot_soc_top`) plus the glitch-free ULP clock mux (`u_clk_mux_ulp`) all connect to `dft_scan_en_i` for ATPG scan testing, and a synthesizable **Mask BootROM (`0x3000_0000`)** enables cold booting fabricated silicon directly from external JEDEC SPI NOR Flash (`0x03`).
6. **Off-Grid Delay-Tolerant "Receive, Store, and Forward" Mesh & SIM-less Node Bring-Up (`wb_sf_router.v` + `LTE_CTRL_D2D_SL`):**
   - Operates with **zero LTE eNodeB base station**, **zero BLE central host**, and **zero Nano-SIM (`sim_det_i = 0`)**.
   - Hardware 8-slot × 32-byte circular message store, 16-entry duplicate suppression Seen-Cache (prevents broadcast storms), automatic TTL decrement (`ttl > 1 → ttl - 1`), cross-radio **LTE D2D Sidelink ↔ BLE Beacon bridging**, and automatic **SIM-less Node Bring-Up** (`magic = 0x4255` `"BU"` assigns Node ID, Mesh Group, and RF Band to unprovisioned field nodes).
7. **8× Programmable Autonomous Sequence State Machines + External Wakeup + Whole-SoC 32.768 kHz ULP Mode (`wb_autoseq8.v`, `aon_ulp_ctrl.v`, `clk_mux_glitchfree.v`):**
   - **8 Independent Micro-FSMs (`SSM0..SSM7`):** Dedicated Wishbone Master M2 with 4 micro-instructions/channel (32-slot ISA: `WAIT_EVT`, `WB_WRITE`, `WB_READ`, `WAIT_MASK`, `CMP_WAKE`, `CHAIN_TRIG`, `WAKE_CPU`, `END`) and a 13-source hardware event matrix (32 kHz RTC, External GPIO/Accel Wake, Timers 0/1, DMA, I2C, SPI, BLE, S&F, LTE, Ext IRQ, inter-SSM chaining).
   - **Zero-Wakeup Sensor Filtering & CPU Clock Gating:** `aon_ulp_ctrl` safely gates the PicoRISC-V clock (`u_icg_cpu`, `cpu_sleeping_o = 1`) once the CPU Wishbone bus is idle (`~m0_cyc`), letting `SSM0..SSM7` autonomously sample external sensors (e.g., accelerometer over I2C/SPI/ExtWB), trigger DMA transfers, filter sub-threshold events via `CMP_WAKE` with **zero CPU wakeups**, and only wake the CPU (or fire an emergency BLE alert beacon) on real threshold breaches.
   - **External Pin Wakeup + Glitch-Free Scalable Clocks (`32.768 kHz, 15.36 MHz, 1..128 MHz`):** 16-bit configurable rising/falling external GPIO wakeup detector (`gpio_wake_mask`, `gpio_wake_pol`), an always-on 32-bit internal RTC timer clocked directly by external 32.768 kHz XTAL (`clk_aon`), and a 3-stage glitch-free scalable clock generator (`clk_gen_scalable.v`, `AON_CLK_CFG`) supporting dynamic runtime switching across **`32.768 kHz, 1, 2, 4, 8, 16, 32, 64, 128 MHz`** (plus `15.36 MHz` LTE TCXO), automatically gating unused oscillators (`tcxo_en_o`, `pll_en_o`) and enabling UART bit rates up to **16 Mbps**!
8. **ON/OFF Power-Switchable GPS L1 C/A & 1PPS + Dual UART (Debug & HAM Radio Remote Control) (`wb_gps_1pps.v`, `wb_uart_dual.v`):**
   - **Zero-Power Default-OFF GPS & 1PPS:** Defaults completely OFF at reset (`gps_pwr_en_o = 0`, internal `u_icg_gps` clock-gated OFF). Supports 3 power states: **Full OFF** (0 dynamic power), **GPS-RF-OFF 1PPS Holdover** (`gps_pwr_en_o = 0` while maintaining disciplined `gps_1pps_o` & UTC epoch), and **Full GPS+1PPS** (authentic IS-GPS-200 10-bit G1/G2 L1 C/A PRN 1..32 Early/Prompt/Late correlator + 32-bit 1PPS TCXO period calibration + AutoSeq8 `SSM_EV_GPS_1PPS` trigger).
   - **Dual UART0 (Debug) + UART1 (HAM Radio CAT/KISS/APRS/NMEA):** Independent full-duplex 16-byte TX/RX FIFOs, configurable baud/parity/stop bits, hardware **Auto-PTT** (`uart1_rts_o`) with programmable lead/tail bit-times, hardware **DCD/Squelch collision hold-off** (`uart1_cts_i`), and programmable delimiter-match IRQ/AutoSeq8 event (`'\n'` for CLI/NMEA or `0xC0` FEND for HAM KISS AX.25 packets).

---

## 2. Complete Code & Subsystem Reference Map

| Layer | Files | Key Responsibility |
| :--- | :--- | :--- |
| **SoC Top & Padframe** | `rtl/lte_iot_soc_top.v`, `rtl/pdk/lumina_sg13g2_padring_top.v` | Top-level SoC integration & IHP SG13G2 QFN-64 ESD bondpad ring |
| **CPU & Boot** | `rtl/soc/picorv32_lite.v`, `rtl/soc/wb_sram.v`, `rtl/soc/wb_bootrom.v`, `fw/bootrom.S` | RV32I+Zicsr CPU (`boot_sel_i`), 16 KB SRAM, 148 B SPI-Flash BootROM |
| **Wishbone Fabric** | `rtl/soc/wb_interconnect.v` | 3-Master (CPU + DMA + AutoSeq8) × 19-Slave Wishbone B4 arbiter & decoder + `ext_wb_*` |
| **4G/5G LTE Baseband** | `rtl/lte_iot_asic_top.v`, `lte_pmu_aon.v`, `lte_spi_regfile.v`, `lte_dfe_dcoc.v`, `lte_npss_sync.v`, `lte_fft128.v`, `lte_fec_codec.v`, `lte_crc.v`, `lte_gold_scrambler.v`, `lte_tx_mod.v` | Dual-mode LTE-M/NB-IoT PHY, PSM/eDRX PMU, Zero-IF DFE, NPSS sync, 128-pt FFT/IFFT, K=7 TBCC/64-state Viterbi, CRC-16/24A, Gold-31, Rel-17 Mod/Demap |
| **Cellular Security & SIM** | `rtl/soc/wb_usim.v`, `rtl/soc/wb_aes128.v` | ISO/IEC 7816-3 Nano-SIM (1.8V/3.0V, ATR, even parity, PSM clock-stop) + FIPS-197 AES-128 |
| **BLE Beacon & Audio** | `rtl/soc/wb_ble_radio.v` | Non-connectable BLE beacon TX (`ADV_NONCONN_IND`), passive scanner RX, BLE Audio BIS + 4:1 IMA-ADPCM + I2S |
| **Off-Grid DTN Relay** | `rtl/soc/wb_sf_router.v`, `fw/mesh_sf_bringup.c`, `tb/tb_store_forward_mesh.v` | Receive-Store-Forward 8×32 B queue, 16-entry dup cache, TTL decrement, LTE D2D ↔ BLE bridge & SIM-less node bring-up |
| **8× AutoSeq & Scalable Clocks** | `rtl/soc/wb_autoseq8.v`, `rtl/soc/aon_ulp_ctrl.v`, `rtl/pdk/clk_gen_scalable.v`, `rtl/pdk/clk_mux_glitchfree.v`, `fw/ulp_autoseq_test.c`, `fw/clk_scale_uart_mbps_test.c`, `fw/periph_ulp_wakeup_test.c` | 8× programmable autonomous SSMs (Master M2), scalable `32.768 kHz..128 MHz` glitch-free clocks, AON 32.768 kHz RTC, external GPIO rising/falling wakeup, and CPU sleep ICG |
| **GPS/1PPS & Dual UART** | `rtl/soc/wb_gps_1pps.v`, `rtl/soc/uart_channel.v`, `rtl/soc/wb_uart_dual.v`, `fw/gps_uart_ham_test.c`, `tb/tb_gps_uart_ham.v` | ON/OFF switchable GPS L1 C/A + 1PPS (`u_icg_gps`, `gps_pwr_en_o`) & Dual UART (UART0 Debug + UART1 HAM CAT/KISS/Auto-PTT/DCD) |
| **Core Peripherals** | `rtl/soc/wb_gpio.v`, `wb_intc.v`, `wb_dma.v`, `wb_i2c.v`, `wb_spi_master.v`, `wb_timer.v`, `wb_debug_console.v` | 16-bit GPIO, 16-src INTC, 2-ch DMA, I2C Master, SPI Master (4×CS), Dual Timers+PWM, Debug Tube |
| **PDK Wrappers** | `rtl/pdk/icg_cell.v`, `rtl/pdk/sram_128x32.v`, `rtl/pdk/clk_mux_glitchfree.v` | IHP SG13G2 & SKY130 standard-cell ICG, hard SRAM macro, and glitch-free 2:1 clock mux wrappers |
| **Firmware & Host C** | `fw/include/soc_regs.h`, `fw/crt0.S`, `fw/linker.ld`, `fw/sanity_soc_test.c`, `sw/lte_phy_sanity.c` | Bare-metal RV32I 12-test suite + portable ANSI C99 PHY/BLE reference verifier |
| **RTL Testbenches** | `tb/tb_lte_iot_soc_top.v`, `tb_bootrom_spi_flash.v`, `tb_lte_iot_asic_top.v`, `tb_fft128.v`, `tb_fec_codec.v`, `tb_npss_sync.v` | Full SoC + cold-boot SPI Flash + standalone DSP block Verilog testbenches |
| **Physical Flow & AFE** | `flow/ihp_sg13g2/*`, `flow/sky130/*`, `flow/upf/lte_iot_asic.upf`, `flow/scripts/*`, `analog/*` | LibreLane configs, SDCs, pin orders, IEEE 1801 UPF, Yosys script, SPICE LNA/Mixer |

---

## 3. Unified SoC Memory Map & Interrupt Table

### Wishbone Address Map
| Range | Slave | Peripheral |
| :--- | :---: | :--- |
| `0x0000_0000` – `0x0000_3FFF` | S0 | 16 KB On-Chip Program & Data SRAM (`wb_sram`) |
| `0x1000_0000` – `0x1000_00FF` | S1 | 4G/5G LTE-M / NB-IoT Modem CSRs, Global RF Band & TX/RX FIFOs |
| `0x2000_0000` – `0x2000_00FF` | S2 | 16-bit Bidirectional GPIO Controller (`wb_gpio`) |
| `0x2000_0100` – `0x2000_01FF` | S3 | 16-Source Interrupt Controller (`wb_intc`) |
| `0x2000_0200` – `0x2000_02FF` | S4 | 2-Channel Wishbone Master DMA (`wb_dma`) |
| `0x2000_0300` – `0x2000_03FF` | S5 | Open-Drain I2C Master (`wb_i2c`) |
| `0x2000_0400` – `0x2000_04FF` | S6 | SPI Master with 4× `CS_N` (`wb_spi_master`) |
| `0x2000_0500` – `0x2000_05FF` | S7 | Dual 32-bit Timers + Hardware PWM (`wb_timer`) |
| `0x2000_0600` – `0x2000_06FF` | S8 | Debug Console / Firmware Test Tube (`wb_debug_console`) |
| `0x2000_0700` – `0x2000_07FF` | S9 | ISO/IEC 7816-3 Nano-SIM / USIM Controller (`wb_usim`) |
| `0x2000_0800` – `0x2000_08FF` | S10 | FIPS-197 AES-128 Security Accelerator (`wb_aes128`) |
| `0x2000_0900` – `0x2000_09FF` | S11 | BLE Non-Connectable Beacon TX/RX & BLE Audio BIS (`wb_ble_radio`) |
| `0x2000_0A00` – `0x2000_0AFF` | S14 | Off-Grid Store-and-Forward DTN & SIM-less Bring-Up Router (`wb_sf_router`, IRQ 11) |
| `0x2000_0B00` – `0x2000_0BFF` | S15 | 8× Programmable Autonomous Sequence State Machines (`wb_autoseq8`, Master M2, IRQ 12) |
| `0x2000_0C00` – `0x2000_0CFF` | S16 | Always-On 32.768 kHz RTC, External GPIO/Accel Wakeup & Whole-SoC ULP Mode (`aon_ulp_ctrl`, IRQ 13) |
| `0x2000_0D00` – `0x2000_0DFF` | S17 | ON/OFF Switchable GPS L1 C/A Correlator & Precision 1PPS Controller (`wb_gps_1pps`, IRQ 14) |
| `0x2000_0E00` – `0x2000_0EFF` | S18 | Dual UART: UART0 Debug Console + UART1 HAM Radio CAT/KISS/Auto-PTT/DCD (`wb_uart_dual`, IRQ 15) |
| `0x3000_0000` – `0x3000_01FF` | S13 | On-Chip Mask BootROM (`wb_bootrom`, Rev ID `0x1305_B001` @ `0x3000_01FC`) |
| `0x4000_0000` – `0x7FFF_FFFF` | S12 | External Wishbone B4 Expansion Bus (`ext_wb_*`) |

### Interrupt Controller (`wb_intc`) Source Map
| Bit | Source | Bit | Source |
| :-: | :--- | :-: | :--- |
| `0` | LTE Modem (`~lte_irq_n`) | `8` | ISO 7816-3 Nano-SIM (`usim_irq`) |
| `1` | Timer 0 Match (`timer0_irq`) | `9` | FIPS-197 AES-128 Done (`aes_irq`) |
| `2` | Timer 1 Match (`timer1_irq`) | `10` | BLE Beacon / Audio BIS (`ble_irq`) |
| `3` | DMA Channel Done (`dma_irq`) | `11` | Store-and-Forward DTN (`sf_irq`) |
| `4` | GPIO Edge/Level (`gpio_irq`) | `12` | 8× Autonomous Sequencers (`ssm_irq`) |
| `5` | I2C Done (`i2c_irq`) | `13` | AON 32.768 kHz RTC / Ext GPIO Wake (`aon_ulp_irq`) |
| `6` | SPI Master Done (`spi_m_irq`) | `14` | Switchable GPS L1 C/A & 1PPS (`gps_1pps_irq`) |
| `7` | External Pin (`ext_irq_i`) | `15` | Dual UART0 Debug / UART1 HAM Radio (`uart_irq`) |

---

## 4. Step-by-Step RTL-to-GDSII Tapeout Flow

### Phase 1 — Pre-Tapeout RTL Verification & Zero-Warning Signoff (Local Host)
```bash
cd ~/lte-asic
make signoff
```
This runs:
1. `sim/rtl_static_check.py`: Full module/port-binding and LibreLane JSON consistency audit.
2. `sim/tapeout_readiness_check.py`: Strict `iverilog -g2001 -Wall -DSYNTHESIS` **zero-warning** check, forbidden non-synthesizable construct scan, 8/8 ICG + 3/3 glitch-free clock mux DFT scan-bypass verification, SDC port validation, and 130nm area budget check.
3. `sw/lte_phy_sanity.c` & `sim/lte_asic_sim.py`: Bit-accurate C99 (10 checks) & Python golden DSP/PHY/AutoSeq8/GPS/Clock verification.
4. `make sim-all`: All 16 Icarus Verilog RTL testbenches including the 12-test RV32I SoC suite (`tb_lte_iot_soc_top`), SPI Flash cold-boot (`tb_bootrom_spi_flash`), off-grid SIM-less mesh (`tb_store_forward_mesh`), 8× AutoSeq8 + 32 kHz ULP (`tb_ulp_autoseq8`), switchable GPS/1PPS + Dual UART HAM (`tb_gps_uart_ham`), scalable `32kHz..128MHz` clocks + `1..16 Mbps` UART (`tb_clk_scale_uart_mbps`), LTE Pseudo-Basestation + BLE Sensor Pseudo-Host (`tb_pseudo_host_lte_ble`), full Peripherals + 32 kHz / Ext-GPIO ULP Wakeups (`tb_periph_ulp_wakeup`), **2 dual-chip standalone emergency severe-weather proofs** (`tb_emergency_lte_tx_to_rx`, `tb_emergency_ble_audio_tx_to_rx`), and **2 three-node cross-over interoperability audio proofs** (`tb_xover_lte_tx_to_ble_rx_audio`, `tb_xover_ble_tx_to_lte_rx_audio`).

### Phase 2 — Logic Synthesis, Zero-Latch Audit & Post-Synthesis Gate-Level Sim (Yosys 0.71)
Automatically executed during `make signoff` (or standalone via `make synth && make sim-gls`):
```bash
make synth    # Runs Yosys 0.71 (tools/eda-venv/bin/yowasp-yosys) -> build/lte_iot_soc_synth.v
make sim-gls  # Runs Post-Synthesis Gate-Level Cold-Boot Sim (tb/tb_gls_bootrom_synth.v)
```
Verified on host:
- `check -noinit -assert`: **0 problems**, **0 unintended latches** across all 36 RTL modules.
- Post-synthesis gate-level netlist (`build/lte_iot_soc_synth.v`) cold-boots from Mask BootROM over JEDEC SPI Flash in **7,713 cycles** (`result = 0x600D_B007`, zero X-propagation).
- Total logic + macros fits comfortably within **~68.7 kGE** (~1.67 mm² total core+macros on IHP SG13G2; ~2.62 mm² on SKY130A).

### Phase 3 — Hard SRAM Macro Integration (Mandatory Before Foundry Tapeout)
For real foundry silicon (to avoid synthesizing 16 KB of `wb_sram` + FFT banks out of flip-flops):
1. **IHP SG13G2:** Enable `-DPDK_SG13G2_SRAM` and instantiate 4× `RM_IHPSG13_1P_1024x32_c2_bm_bist` for `wb_sram` (16 KB) + 2× `RM_IHPSG13_1P_256x32_c2_bm_bist` for `lte_fft128` using the `MACROS_TEMPLATE` already provided in `flow/ihp_sg13g2/config.json`.
2. **SKY130A:** Enable `-DPDK_SKY130_SRAM` and instantiate OpenRAM `sky130_sram_2kbyte_1rw1r_32x512_8` / `sky130_sram_1kbyte_1rw1r_32x256_8` macros from `flow/sky130/config.json`.

### Phase 4 — Automated Physical Implementation (LibreLane)
```bash
# Primary 1.2V IHP SG13G2 SiGe BiCMOS Tapeout Flow
make gds-ihp

# Secondary 1.8V SkyWater SKY130A CMOS Tapeout Flow
make gds-sky130
```
Key physical signoff checks inside LibreLane (`runs/<tag>/final/`):
- **Multi-Corner Static Timing Analysis (OpenSTA):** Confirm `WNS >= 0.0 ns` and `TNS == 0.0 ns` across **SS (slow-1.08V-125C)**, **TT (typ-1.20V-25C)**, and **FF (fast-1.32V--40C)** corners for setup and hold on `clk_bb` (15.36 MHz), `clk_aon` (32.768 kHz), and `host_spi_sclk` (4 MHz).
- **Power Intent (UPF):** Verify isolation cells (`ISO_PD_BB`), retention flops (`RET_PD_BB`), and header switches (`SW_PD_BB`) against `flow/upf/lte_iot_asic.upf`.
- **Physical Verification:**
  - **DRC:** 0 violations in **KLayout** (`sg13g2_maximal.lydrc`) / **Magic** (`sky130A.tech`).
  - **LVS:** Netgen matches extracted SPICE layout vs gate-level Verilog netlist 100% (`Circuits match uniquely`).
  - **Antenna & Metal Density:** 0 antenna violations (diode insertion enabled) and metal fill meets foundry density rules (20%–80% per layer).

### Phase 5 — Padframe, Sealring & Gate-Level Post-Layout Simulation
1. Wrap the hardened core macro inside `rtl/pdk/lumina_sg13g2_padring_top.v` (with `-DPDK_SG13G2_PADS`) or the Caravel `user_project_wrapper` for SKY130.
2. Add the foundry **sealring** and bondpad passivation openings.
3. Run **post-PnR SDF-annotated gate-level simulation** of `tb_bootrom_spi_flash.v` and `tb_lte_iot_soc_top.v` (using the extracted `.sdf` and `.pnl.v` netlist) to confirm zero timing/X-propagation issues before GDSII upload!
