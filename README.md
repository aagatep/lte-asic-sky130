# Lumina-IoT-130: Open-Source 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC ASIC (`SKY130A` & `IHP SG13G2`)

An open-source, synthesizable, pre-tapeout-verified **4G/5G LTE-M / NB-IoT (3GPP Rel-15/17) + Non-Connectable BLE Beacon & BLE Audio + PicoRISC-V Ultra-Low-Power System-on-Chip (SoC) ASIC** targeting **SkyWater SKY130A (130nm CMOS, 1.8V)** and **IHP SG13G2 (130nm SiGe BiCMOS, 1.2V)**.

Designed for autonomous ultra-low-power embedded IoT connectivity, global Nano-SIM cellular operation, off-grid SIM-less/tower-less emergency communications (Store-and-Forward DTN mesh & cross-radio LTE ↔ BLE voice audio bridging), switchable GPS/1PPS timing, HAM radio remote control, and 32.768 kHz ultra-low-power autonomous peripheral operation.

> **Citation Notice:** If this work—its RTL architecture, DSP/PHY blocks, firmware, testbenches, or pre-tapeout flow—benefits your research, engineering efforts, or silicon designs, please cite **`aagatep`** (see [Citation & Attribution](#9-citation--attribution) and [`CITATION.cff`](CITATION.cff)).

---

## 1. Key Capabilities & Integrated Subsystems (36 Synthesizable RTL Modules)

| Subsystem | RTL Module(s) | Description |
| :--- | :--- | :--- |
| **PicoRISC-V CPU** | `rtl/soc/picorv32_lite.v` | Compact RV32I + Zicsr machine-mode IRQ Wishbone master (~2.6 kGE), pure constant async reset (`$adff`-clean for LibreLane `dfflibmap`) |
| **Wishbone B4 Fabric** | `rtl/soc/wb_interconnect.v` | 3-Master (CPU + DMA + AutoSeq8) × 19-Slave arbiter & address decoder |
| **On-Chip 16 KB SRAM** | `rtl/soc/wb_sram.v` | 4096×32b byte-masked SRAM with hard foundry macro mappings (`8× sky130_sram_2kbyte_1rw1r_32x512_8` / `4× RM_IHPSG13_1P_1024x32_c2_bm_bist`) |
| **4G/5G LTE-M / NB-IoT Modem** | `rtl/lte_iot_asic_top.v`, `rtl/lte_*.v` | Full 3GPP baseband PHY: Always-On PMU (PSM/eDRX), Zero-IF DFE (DCOC + RSSI + AGC), NPSS Timing/CFO Sync, Shared 128-pt Radix-2 Parity-Banked FFT/IFFT + Normal CP, Rel-17 Modulator/Soft-Demapper (`π/2-BPSK`, `QPSK`, `π/4-QPSK`, `16-QAM`), K=7 Rate-1/3 TBCC + 64-State Viterbi Decoder, CRC-16/24A, Length-31 Gold Scrambler, Global 11-Band RF (`B1..B28` for US/CA/JP/TW/EU/MX/CR/AR), Dual Wishbone + Host SPI Backdoor CSR |
| **Nano-SIM / USIM (4FF)** | `rtl/soc/wb_usim.v` | ISO/IEC 7816-3 smart-card controller (1.8V/3.0V class switching, ATR parser, even-parity UART, PSM clock-stop) |
| **FIPS-197 AES-128** | `rtl/soc/wb_aes128.v` | Hardware 10-round AES-128 accelerator for 3GPP EEA2/EIA2, USIM AKA & BLE CCM |
| **BLE Beacon & Audio** | `rtl/soc/wb_ble_radio.v` | Strictly non-connectable BLE 5.x custom beacon TX + passive RX scanner (whitening + CRC-24) + connectionless BLE Audio BIS + hardware 4:1 IMA-ADPCM codec + live I2S audio output |
| **Off-Grid Store-and-Forward DTN** | `rtl/soc/wb_sf_router.v` | Receive-Store-Forward mesh router (8×32 B store, 16-entry duplicate cache, TTL decrement, SIM-less node auto-provisioning, cross-radio LTE D2D ↔ BLE bridging) |
| **8× Autonomous Sequencers** | `rtl/soc/wb_autoseq8.v` | 8 programmable micro-FSMs (`SSM0..SSM7`, 32-slot ISA, 14-source event matrix, Wishbone Master M2) autonomously driving peripherals while CPU sleeps |
| **AON 32.768 kHz ULP & Scalable Clocks** | `rtl/soc/aon_ulp_ctrl.v`, `rtl/pdk/clk_gen_scalable.v`, `rtl/pdk/clk_mux_glitchfree.v` | Glitch-free runtime clock scaling across **`32.768 kHz, 15.36 MHz, 1, 2, 4, 8, 16, 32, 64, 128 MHz`** (`tcxo_en_o`, `pll_en_o`), 32-bit 32.768 kHz internal RTC wakeup, 16-bit external GPIO rising/falling wakeup (e.g. accelerometer shock), and CPU sleep ICG |
| **Switchable GPS L1 C/A & 1PPS** | `rtl/soc/wb_gps_1pps.v` | Power-switchable (`gps_pwr_en_o` + dedicated ICG `u_icg_gps`, default OFF) IS-GPS-200 L1 C/A PRN correlator + precision 1PPS capture, TCXO calibration, UTC epoch & GPS-RF-OFF holdover |
| **Dual UART (Debug + HAM Radio)** | `rtl/soc/wb_uart_dual.v`, `rtl/soc/uart_channel.v` | UART0 Debug/Bring-Up console (verified up to **16 Mbps**) + UART1 HAM Radio Remote Control (CAT / KISS AX.25 / APRS / NMEA) with 16 B FIFOs, hardware Auto-PTT lead/tail (`uart1_rts_o`), DCD squelch hold-off (`uart1_cts_i`) & delimiter IRQ |
| **Core Embedded Peripherals** | `rtl/soc/wb_gpio.v`, `wb_intc.v`, `wb_dma.v`, `wb_i2c.v`, `wb_spi_master.v`, `wb_timer.v` | 16-bit bidirectional GPIO + IRQ, 16-source PLIC-Lite INTC, 2-Ch Wishbone Master DMA, Open-Drain I2C Master, Mode-0 SPI Master (4× `CS_N`), Dual 32-bit Timers + hardware PWM |
| **Mask BootROM & Expansion** | `rtl/soc/wb_bootrom.v`, `ext_wb_*` | Cold-boot JEDEC `0x03` SPI NOR Flash loader (`0x3000_0000`, Rev ID `0x1305_B001`) + 1 GB External Wishbone B4 Expansion Bus (`0x4000_0000`) |
| **DFT & Foundry Padring** | `rtl/pdk/icg_cell.v`, `rtl/pdk/sram_128x32.v`, `rtl/pdk/lumina_sg13g2_padring_top.v` | Full ATPG scan bypass (`dft_scan_en_i`) across all 8 ICG cells + 3 glitch-free clock muxes; QFN-64 ESD padring wrapper |

---

## 2. Repository Structure

```text
lte-asic/
├── Makefile                          # Complete build, sim, synthesis, GLS & GDSII targets
├── README.md                         # Project overview, steps, verification & citation
├── CITATION.cff                      # GitHub citation metadata (cite aagatep)
├── LICENSE                           # MIT License
├── rtl/                              # 36 synthesizable Verilog-2001 RTL modules
│   ├── lte_iot_soc_top.v             # Full SoC top-level (CPU + 19 WB slaves + LTE + BLE + GPS)
│   ├── lte_iot_asic_top.v            # Standalone 4G/5G LTE-M / NB-IoT baseband modem top
│   ├── lte_*.v                       # PMU, SPI CSR, DFE/DCOC, NPSS, 128-pt FFT, TBCC/Viterbi, CRC, Gold, Mod
│   ├── pdk/                          # PDK-portable ICG, glitch-free ClkMux, scalable ClkGen, SRAM, Padring
│   └── soc/                          # PicoRISC-V, WB fabric, SRAM, BootROM, GPIO, INTC, DMA, I2C, SPI,
│                                     # Timers, USIM, AES-128, BLE, SF DTN, AutoSeq8, AON ULP, GPS, Dual UART
├── fw/                               # 16 bare-metal RV32I C firmware programs + crt0.S + bootrom.S + linker.ld
├── tb/                               # 17 Verilog testbenches (16 RTL + 1 Post-Synthesis Gate-Level Sim)
├── sw/lte_phy_sanity.c               # 10-check Host C99 golden PHY & register-map verification suite
├── sim/                              # Python golden DSP/PHY/PPA model, static lint & tapeout readiness audit
├── flow/                             # Physical implementation & signoff collateral
│   ├── sky130/                       # SkyWater SKY130A (1.8V) LibreLane config.json, constraints.sdc, pin_order.cfg
│   ├── ihp_sg13g2/                   # IHP SG13G2 (1.2V) LibreLane config.json, constraints.sdc, pin_order.cfg
│   ├── upf/lte_iot_asic.upf          # IEEE 1801 UPF power intent (PD_AON / PD_BB switch, isolation, retention)
│   └── scripts/                      # Yosys synth_check.ys, tapeout_signoff.sh, pdk_macro_stubs.v
├── analog/                           # RF AFE specification & 130nm LNA SPICE front-end deck
└── docs/                             # Architecture, Pinout, Bring-Up & Debug Guide, Tapeout Handbook & Checklist
```

Additional deep-dive documentation:
- [`docs/architecture.md`](docs/architecture.md) — Full SoC architecture, clock domains, and power states
- [`docs/pinout.md`](docs/pinout.md) — Package pinout & QFN-64 / 176-pad I/O allocation
- [`docs/BRINGUP_AND_DEBUG_GUIDE.md`](docs/BRINGUP_AND_DEBUG_GUIDE.md) — Step-by-step silicon bring-up, SPI backdoor & lab debug manual
- [`docs/TAPE_OUT_HANDBOOK.md`](docs/TAPE_OUT_HANDBOOK.md) — End-to-end RTL-to-GDSII tapeout handbook
- [`docs/TAPEOUT_CHECKLIST.md`](docs/TAPEOUT_CHECKLIST.md) — Pre-tapeout signoff checklist

---

## 3. Memory Map (`fw/include/soc_regs.h`)

| Base Address | Size | Slave | Peripheral |
| :--- | :---: | :---: | :--- |
| `0x0000_0000` | 16 KB | S0 | On-Chip Program & Data SRAM (`wb_sram`) |
| `0x1000_0000` | 256 B | S1 | 4G/5G LTE-M / NB-IoT Modem CSRs, Global Band RF & TX/RX FIFOs |
| `0x2000_0000` | 256 B | S2 | 16-bit Bidirectional GPIO Controller (`wb_gpio`, IRQ 4) |
| `0x2000_0100` | 256 B | S3 | 16-Source Interrupt Controller (`wb_intc`) |
| `0x2000_0200` | 256 B | S4 | 2-Channel Wishbone Master DMA (`wb_dma`, IRQ 3) |
| `0x2000_0300` | 256 B | S5 | Open-Drain I2C Master (`wb_i2c`, IRQ 5) |
| `0x2000_0400` | 256 B | S6 | Mode-0 SPI Master with 4× `CS_N` (`wb_spi_master`, IRQ 6) |
| `0x2000_0500` | 256 B | S7 | Dual 32-bit Timers + Hardware PWM (`wb_timer`, IRQ 1/2) |
| `0x2000_0600` | 256 B | S8 | Debug Console / Simulation Test Tube (`wb_debug_console`) |
| `0x2000_0700` | 256 B | S9 | ISO/IEC 7816-3 Nano-SIM (4FF) / eSIM Controller (`wb_usim`, IRQ 8) |
| `0x2000_0800` | 256 B | S10 | FIPS-197 AES-128 Security Accelerator (`wb_aes128`, IRQ 9) |
| `0x2000_0900` | 256 B | S11 | Non-Connectable BLE Beacon TX/RX & BLE Audio BIS (`wb_ble_radio`, IRQ 10) |
| `0x2000_0A00` | 256 B | S14 | Off-Grid Store-and-Forward DTN & SIM-less Bring-Up Router (`wb_sf_router`, IRQ 11) |
| `0x2000_0B00` | 256 B | S15 | 8× Programmable Autonomous Sequence State Machines (`wb_autoseq8`, Master M2, IRQ 12) |
| `0x2000_0C00` | 256 B | S16 | Always-On 32.768 kHz RTC, External GPIO/Accel Wakeup & Scalable Clocks (`aon_ulp_ctrl`, IRQ 13) |
| `0x2000_0D00` | 256 B | S17 | ON/OFF Switchable GPS L1 C/A Correlator & Precision 1PPS Engine (`wb_gps_1pps`, IRQ 14) |
| `0x2000_0E00` | 256 B | S18 | Dual UART: UART0 Debug Console + UART1 HAM Radio CAT/KISS/Auto-PTT/DCD (`wb_uart_dual`, IRQ 15) |
| `0x3000_0000` | 512 B | S13 | On-Chip Mask BootROM (`wb_bootrom`, Rev ID `0x1305_B001` @ `0x3000_01FC`) |
| `0x4000_0000` | 1 GB | S12 | External Wishbone B4 Expansion Bus (`ext_wb_*`) |

---

## 4. Prerequisites & Local Toolchain Setup

To run the full verification, firmware build, Yosys synthesis, and post-synthesis gate-level simulation locally:

1. **Icarus Verilog** (`iverilog` / `vvp`), **Python 3**, and a **host C99 compiler** (`cc` / `gcc` / `clang`)
2. **Bare-metal RISC-V GCC (`riscv-none-elf-gcc`)**:
   - Install via xPack (`xpack-riscv-none-elf-gcc`) into `tools/xpack-riscv-none-elf-gcc*/bin` (auto-detected by `Makefile`) or anywhere on `$PATH`.
3. **Yosys 0.71+**:
   - Either install system `yosys` (OSS CAD Suite / package manager), OR install lightweight `yowasp-yosys` into a local venv (auto-detected by `Makefile` and `flow/scripts/tapeout_signoff.sh`):
     ```bash
     python3 -m venv tools/eda-venv
     tools/eda-venv/bin/pip install yowasp-yosys
     ```

---

## 5. Step-by-Step Build, Verification & Pre-Tapeout Signoff

### Run the Complete Pre-Tapeout Signoff Pipeline (One Command)
```bash
make signoff
```
`make signoff` executes all four verification stages end-to-end:
1. **Static Lint, Tapeout Audit, Host C99 (10 checks), Python Golden PHY/PPA & All 16 RTL Testbenches** (`make verify`)
2. **Strict `-g2001 -Wall -DSYNTHESIS` Zero-Warning Audits** for Behavioral RTL, **IHP SG13G2** hard macros (`-DPDK_SG13G2 -DPDK_SG13G2_SRAM -DPDK_SG13G2_PADS`), and **SkyWater SKY130A** hard macros (`-DPDK_SKY130 -DPDK_SKY130_SRAM`)
3. **Yosys 0.71 Logic Synthesis (`flow/scripts/synth_check.ys`), Zero-Latch Audit & Post-Synthesis Gate-Level Cold-Boot Simulation (`make sim-gls`)**
4. **LibreLane Flow Config, SDC & UPF Readiness Verification**

### Individual Verification Targets
```bash
# Static RTL/port/LibreLane JSON lint & pre-tapeout readiness audit
make lint
make tapeout-audit

# Host C99 reference sanity suite (10 checks) & Python golden PHY/PPA suite
make c-sanity
make sim-py

# Standalone LTE baseband PHY block simulations
make sim-fft              # 128-pt Q1.14 parity-banked FFT/IFFT + 3GPP CP
make sim-fec              # 3GPP K=7 Rate-1/3 TBCC + 64-State Viterbi + CRC-16/24A
make sim-npss             # 3GPP TS 36.211 NPSS timing & CFO synchronizer
make sim-top              # Standalone LTE-IoT baseband top-level + SPI CSR + PMU

# Full-Chip SoC Bare-Metal RV32I C Firmware Co-Simulations
make sim-soc              # 12-subsystem SoC sanity (LTE/GPIO/Timers/DMA/I2C/SPI/ExtWB/USIM/AES/BLE)
make sim-boot             # Real cold-boot from empty SRAM via Mask BootROM + JEDEC SPI NOR Flash
make sim-mesh             # Off-grid SIM-less Store-and-Forward DTN (LTE D2D <-> BLE) & node bring-up
make sim-ulp              # 8x AutoSeq8 SSMs, accel wakeup & whole-SoC 32.768 kHz XTAL ULP mode
make sim-gps-uart         # Power-switchable GPS L1 C/A & 1PPS + Dual UART (Debug & HAM CAT/KISS/Auto-PTT)
make sim-clk-uart         # Scalable clocks (32.768 kHz, 1..128 MHz), GPS 1PPS scaling & 1..16 Mbps UART
make sim-pseudo-host      # LTE Pseudo-Basestation (MIB/SIB1/RRC) & BLE Sensor Pseudo-Host relay
make sim-periph-ulp       # All core peripherals + internal 32.768 kHz RTC & active-H/L ext-GPIO wakeups

# Dual-Chip Standalone Emergency Severe-Weather Boilerplate Proofs (Zero Tower / Zero SIM)
make sim-emerg-lte        # Chip A (Band-28 LTE Broadcast) -> Storm RF Channel -> Chip B (LTE RX + DTN)
make sim-emerg-ble-audio  # Chip A (BLE Audio BIS TX) -> Air Link -> Chip B (BLE Audio RX -> I2S)

# 3-Node Cross-Over Interoperability Audio Proofs (Node X <-> Gateway Bridge <-> Node Y)
make sim-xover-lte2ble    # Node X (LTE TX Audio) -> Storm RF -> Node G (Bridge) -> Node Y (BLE RX Audio -> I2S)
make sim-xover-ble2lte    # Node X (BLE TX Audio) -> Node G (Bridge) -> Storm RF -> Node Y (LTE RX Audio -> I2S)

# Yosys Logic Synthesis & Post-Synthesis Gate-Level Simulation
make synth                # Synthesizes full SoC -> build/lte_iot_soc_synth.v (0 unintended latches)
make sim-gls              # Cold-boots synthesized gate-level netlist via Mask BootROM & SPI Flash
```

---

## 6. Verified Testbench Matrix (All 17 Verilog Suites + C99 + Python + Yosys PASS)

| # | Target / Suite | Scope & Verified Evidence | Status |
| :-: | :--- | :--- | :-: |
| 1 | `make lint` | 36 RTL modules, 17 testbenches, 70 port-checked instances, 2 LibreLane configs | **PASS** |
| 2 | `make tapeout-audit` | 0-warning `-DSYNTHESIS`, 8/8 ICG + 3/3 ClkMux wired to `dft_scan_en_i`, BootROM `0x3000_0000` | **PASS** |
| 3 | `make c-sanity` | 10/10 Host C99 checks: CRC-16/24A, Gold-31+Viterbi (0 err @ 10% flips), FFT EVM 0.15%, BLE Ch-37, GPS PRN-1, 1–16 Mbps UART | **PASS** |
| 4 | `make sim-py` | FFT SQNR 52.90 dB, round-trip EVM 0.18%, NPSS +1200 Hz CFO sync, 0-BER QPSK waterfall @ Es/N0 >= 2 dB | **PASS** |
| 5 | `sim-fft` / `sim-fec` / `sim-npss` / `sim-top` | All 4 standalone LTE baseband RTL block testbenches | **PASS** |
| 6 | `sim-soc` (`tb_lte_iot_soc_top.v`) | All 12 SoC subsystems incl. global 11-band LTE-M, ISO 7816-3 Nano-SIM, NIST AES-128, BLE Beacon & Audio (`40,883` cyc, `0x600d0001`) | **PASS** |
| 7 | `sim-boot` (`tb_bootrom_spi_flash.v`) | Cold-boot 76 B RV32I app from JEDEC SPI Flash into empty SRAM (`7,714` cyc, `0x600db007`) + DFT scan toggle | **PASS** |
| 8 | `sim-mesh` (`tb_store_forward_mesh.v`) | SIM-less (`sim_det=0`) auto-provisioning (`ID=0x42`), dedup, TTL decrement, LTE D2D ↔ BLE bridge | **PASS** |
| 9 | `sim-ulp` (`tb_ulp_autoseq8.v`) | All 8 SSMs (`SSM0..7`), CPU sleep ICG, accel sub-threshold filtering vs shock wake, whole-SoC 32.768 kHz (`tcxo_en=0`) | **PASS** |
| 10 | `sim-gps-uart` (`tb_gps_uart_ham.v`) | Default-OFF & full-OFF zero-clock-edge GPS gating, PRN-1 `+1023` lock, 1PPS holdover, UART0 debug + UART1 HAM Auto-PTT/DCD/KISS | **PASS** |
| 11 | `sim-clk-uart` (`tb_clk_scale_uart_mbps.v`) | All 9 frequencies (`32.768 kHz`, `1..128 MHz`, err <= 0.006%), GPS 1PPS 4× scaling, UART at `1, 2, 4, 8, 16 Mbps` | **PASS** |
| 12 | `sim-pseudo-host` (`tb_pseudo_host_lte_ble.v`) | Band-12/28 LTE-M pseudo-basestation + external BLE sensor pseudo-host + BLE→LTE relay | **PASS** |
| 13 | `sim-periph-ulp` (`tb_periph_ulp_wakeup.v`) | Timers/PWM, INTC, GPIO, I2C, SPI, ExtWB+DMA, internal 32.768 kHz RTC wakeup & ext-GPIO active-H/L wakeups | **PASS** |
| 14 | `sim-emerg-lte` (`tb_emergency_lte_tx_to_rx.v`) | 2 live ASICs: Band-28 LTE Central Broadcast → Storm RF → Field Receiver (`OTA_IQ=275`, UART0 `'WX_ALERT_RX!'`) | **PASS** |
| 15 | `sim-emerg-ble-audio` (`tb_emergency_ble_audio_tx_to_rx.v`) | 2 live ASICs: BLE Audio BIS TX → Air Link → BLE RX (`OTA_BITS=512`, `PCM=[-19412..+18114]`, `I2S=544`, UART0 `'BLE_AUD_OK!'`) | **PASS** |
| 16 | `sim-xover-lte2ble` (`tb_xover_lte_tx_to_ble_rx_audio.v`) | 3 live ASICs: Node X LTE Audio TX → Storm RF → Node G DTN Bridge → Node Y BLE Audio RX (`LTE_IQ=549`, `BLE_BITS=512`, exact `PCM=[-19412..+18114]`, `I2S=544`, UART0 `'XOVER_L2B_OK!'`) | **PASS** |
| 17 | `sim-xover-ble2lte` (`tb_xover_ble_tx_to_lte_rx_audio.v`) | 3 live ASICs: Node X BLE Audio TX → Node G DTN Bridge → Storm RF → Node Y LTE Audio RX (`BLE_BITS=512`, `LTE_IQ=549`, exact `PCM=[-19412..+18114]`, `I2S=544`, UART0 `'XOVER_B2L_OK!'`) | **PASS** |
| 18 | `make synth` + `make sim-gls` (`tb_gls_bootrom_synth.v`) | **Yosys 0.71 synthesis** (`0` unintended latches, `0` async-reset warnings) + **Post-Synthesis Gate-Level Cold-Boot** (`7,714` cyc, `0x600db007`, `0` X-prop, cycle-exact to RTL) | **PASS** |
| 19 | Hard-Macro PDK Compiles | `-DPDK_SKY130 -DPDK_SKY130_SRAM` and `-DPDK_SG13G2 -DPDK_SG13G2_SRAM -DPDK_SG13G2_PADS`: **0 errors, 0 warnings** | **PASS** |

---

## 7. Estimated 130nm Gate-Count & Area Budget

| Target Process | Logic Budget | Hard SRAM Macros | Est. Core + Macros | Target Die Area | Utilization |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **SkyWater SKY130A (1.8V CMOS)** | ~68.7 kGE | 0.53 mm² (OpenRAM 16 KB + FFT) | ~2.62 mm² | 2.20 × 2.20 mm (4.84 mm²) | ~54.2% |
| **IHP SG13G2 (1.2V SiGe BiCMOS)** | ~68.7 kGE | 0.53 mm² (IHP 1P SRAM 16 KB + FFT) | ~1.67 mm² | 1.75 × 1.75 mm (3.06 mm²) | ~54.4% |

---

## 8. Only Remaining Foundry Step: Physical Place-and-Route (RTL-to-GDSII)

All RTL design, bare-metal RISC-V verification, multi-node RF/audio interoperability proofs, hard-macro PDK integration, Yosys 0.71 logic synthesis, zero-latch checking, and post-synthesis gate-level simulation are **complete and passing**.

The **only remaining step** prior to foundry MPW GDSII submission is running **automated physical Place-and-Route (RTL-to-GDSII)** and foundry physical signoff inside a **LibreLane** environment (Docker or Nix on Linux/macOS):

### Option A — SkyWater SKY130A (1.8V CMOS / ChipFoundry / TinyTapeout-class MPW)
```bash
# Using LibreLane with Docker (recommended)
python3 -m pip install --upgrade librelane
librelane --dockerized flow/sky130/config.json

# Or natively inside a Nix LibreLane shell
make gds-sky130
```
*(Enable `"PDK_SKY130_SRAM"` in `flow/sky130/config.json` and activate the `MACROS_TEMPLATE` OpenRAM `sky130_sram_2kbyte_1rw1r_32x512_8` entries before final shuttle tapeout.)*

### Option B — IHP SG13G2 (1.2V 130nm SiGe BiCMOS MPW)
```bash
# Using LibreLane with Docker
librelane --dockerized flow/ihp_sg13g2/config.json

# Or natively inside a Nix LibreLane shell
make gds-ihp
```
*(Enable `"PDK_SG13G2_SRAM"` in `flow/ihp_sg13g2/config.json` and activate the `MACROS_TEMPLATE` IHP `RM_IHPSG13_1P_1024x32_c2_bm_bist` entries before final shuttle tapeout.)*

### Final Post-PnR Signoff Checklist (Executed Inside LibreLane / Foundry PDK Container)
1. **Multi-Corner OpenSTA Timing Signoff:** Verify `WNS >= 0.0 ns` and `TNS == 0.0 ns` across SS/TT/FF corners against `flow/<pdk>/constraints.sdc`.
2. **IEEE 1801 UPF Power-Domain Check:** Verify `PD_AON` / `PD_BB` power switch (`SW_PD_BB`), isolation clamps (`ISO_PD_BB`), and retention cells (`RET_PD_BB`) against `flow/upf/lte_iot_asic.upf`.
3. **Padring & Sealring Integration:** Wrap the hardened core inside `rtl/pdk/lumina_sg13g2_padring_top.v` (`-DPDK_SG13G2_PADS`) or the SKY130 Caravel `user_project_wrapper`, and attach the foundry sealring.
4. **Physical Verification:** Confirm **0 KLayout/Magic DRC errors**, **100% Netgen LVS match**, **0 antenna violations**, and foundry metal density compliance.
5. **Post-PnR SDF Gate-Level Simulation:** Re-run `tb/tb_gls_bootrom_synth.v` and `tb/tb_lte_iot_soc_top.v` against the routed `.pnl.v` netlist + extracted `.sdf` timing file.

---

## 9. Citation & Attribution

If this ASIC architecture, RTL codebase, verification suite, C firmware, or open-source tapeout workflow benefits your research, academic publication, engineering effort, or silicon design, please cite **`aagatep`**:

```bibtex
@misc{aagatep2026lumina_iot_130,
  author       = {aagatep},
  title        = {Lumina-IoT-130: Open-Source 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V Ultra-Low-Power SoC ASIC (SKY130A / IHP SG13G2)},
  year         = {2026},
  publisher    = {GitHub},
  howpublished = {\url{https://github.com/aagatep/lte-asic-sky130}},
  note         = {Open-source synthesizable LTE-M/NB-IoT, BLE Beacon/Audio, Nano-SIM, DTN Mesh, GPS/1PPS, Dual UART HAM, and PicoRISC-V SoC ASIC}
}
```

You can also click **"Cite this repository"** on GitHub (powered by [`CITATION.cff`](CITATION.cff)).
