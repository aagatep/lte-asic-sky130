# Lumina-IoT-130 SoC Architecture Specification

## 1. System-on-Chip Block Diagram (`lte_iot_soc_top`)

```text
 ┌────────────────────────────────────────────────────────────────────────────────────────┐
 │                       Lumina-IoT-130 Autonomous 4G/5G IoT SoC ASIC                     │
 │                                                                                        │
 │  ┌────────────────────┐      ┌────────────────────┐      ┌──────────────────────────┐  │
 │  │ PicoRISC-V CPU     │ M0   │ 2-Master x 10-Slave│ M1   │ 2-Channel DMA Engine     │  │
 │  │ RV32I + Zicsr IRQ  ├─────►│ Wishbone B4 Fabric │◄─────┤ (Mem<->Mem, Mem<->LTE)   │  │
 │  │ (picorv32_lite.v)  │      │ (wb_interconnect.v)│      │ (wb_dma.v)               │  │
 │  └─────────▲──────────┘      └──┬──┬──┬──┬──┬──┬──┘      └──────────────────────────┘  │
 │            │ cpu_irq            │  │  │  │  │  │                                       │
 │  ┌─────────┴──────────┐         │  │  │  │  │  └────────────► External Wishbone B4     │
 │  │ 16-Src INTC        │◄────────┘  │  │  │  │                 Bus (0x4000_0000)        │
 │  │ (wb_intc.v)        │            │  │  │  │                                          │
 │  └────────────────────┘            │  │  │  ├──► 16 KB On-Chip SRAM (0x0000_0000)      │
 │                                    │  │  │  ├──► 16-bit GPIO + IRQ  (0x2000_0000)      │
 │                                    │  │  │  ├──► I2C Master         (0x2000_0300)      │
 │                                    │  │  │  ├──► SPI Master (4xCS)  (0x2000_0400)      │
 │                                    │  │  │  └──► Dual Timers + PWM  (0x2000_0500)      │
 │                                    │  │  │                                             │
 │                                    ▼  ▼  ▼  (0x1000_0000 Wishbone CSR & FIFOs)         │
 │  ┌──────────────────────────────────────────────────────────────────────────────────┐  │
 │  │              4G LTE NB-IoT / 5G mMTC Baseband Modem (lte_iot_asic_top)           │  │
 │  │  • PD_AON (32.768 kHz): PSM (T3324/T3412) + eDRX PMU + ICG/ISO/RET Sequencing    │  │
 │  │  • PD_BB  (15.36 MHz) : Zero-IF DFE (DCOC/RSSI/AGC) + NPSS Sync + 128-pt FFT/IFFT│  │
 │  │                         + CRC-16/24A + Gold-31 + K=7 TBCC/64-state Viterbi       │  │
 │  │                         + Rel-17 Modulator (pi/2-BPSK..16-QAM) + Host SPI Slave  │  │
 │  └────────────────────────────────────────┬─────────────────────────────────────────┘  │
 └───────────────────────────────────────────┼────────────────────────────────────────────┘
                                             ▼ 10-bit 1.92 MSPS I/Q + RF AGC
                                  Zero-IF RF Front-End (IHP SG13G2 SiGe HBT / External RFIC)
```

---

## 2. Power Architecture & Ultra-Low-Power Strategy

Cellular IoT nodes spend >99% of their lifetime asleep. To achieve **10+ years on a 2400 mAh Li-SOCl2 cell** (or multi-year operation on a CR2032 coin cell), the ASIC partitions logic into two power domains (specified in `flow/upf/lte_iot_asic.upf`):

| Power Domain | Voltage (SG13G2 / SKY130) | Clock | Contents | Sleep State |
| :--- | :--- | :--- | :--- | :--- |
| **`PD_AON`** | 1.2V / 1.8V (Always-On) | 32.768 kHz RTC | `lte_pmu_aon`, wake-up detector, SPI wake latch | Always powered (~0.8 µA est. SG13G2) |
| **`PD_BB`** | 1.2V / 1.8V (Switchable) | 15.36 MHz (ICG) | DFE, NPSS Sync, 128-pt FFT/IFFT, FEC/Viterbi, Modulator, FIFOs | Power-gated in PSM; clock-gated in eDRX |

### Fine-Grained Clock Gating Hierarchy
Even inside `PD_BB`, five independent Integrated Clock Gating (ICG) branches prevent unused accelerators from toggling:
1. `clk_dfe`: Enabled during `RX_SYNC`, `ACTIVE_RX`, and `RF_CAL`.
2. `clk_sync`: Enabled only during `RX_SYNC` until NPSS timing & CFO lock; gated off during payload reception.
3. `clk_fft`: Shared between RX FFT and TX IFFT; gated off during idle symbol intervals (128-pt radix-2 completes in ~450 cycles = 29.3 µs, leaving >55% of each 66.7 µs OFDM symbol clock-gated!).
4. `clk_fec`: Enabled only when a transport block or control burst is actively being encoded/decoded.
5. `clk_tx`: Enabled only during `ACTIVE_TX`.

---

## 3. Baseband DSP & 3GPP PHY Details

### 3.1 Timing & Numerology (3GPP TS 36.211)
- **Subcarrier Spacing ($\Delta f$):** 15 kHz (standard LTE / 5G NR $\mu=0$ / NB-IoT DL & multi-tone UL).
- **FFT Size ($N_{\text{FFT}}$):** 128 points ($f_s = N_{\text{FFT}} \cdot \Delta f = 1.92\text{ MSPS}$).
- **Normal Cyclic Prefix at 1.92 MSPS:**
  - Symbol 0 of each 0.5 ms slot: $N_{\text{CP},0} = 10$ samples ($5.21\ \mu\text{s}$).
  - Symbols 1–6 of each 0.5 ms slot: $N_{\text{CP},1..6} = 9$ samples ($4.69\ \mu\text{s}$).
  - Total samples per 0.5 ms slot: $(128+10) + 6 \times (128+9) = 960$ samples ($960 / 1.92\text{ MHz} = 0.500\text{ ms}$ exact!).
- **Active Resource Block:** 12 subcarriers (indices $-6 \dots -1$ and $+1 \dots +6$ around DC = 180 kHz).

### 3.2 NPSS Synchronization (`lte_npss_sync.v`)
Per 3GPP TS 36.211 §10.2.7.1, the NB-IoT Primary Synchronization Signal occupies OFDM symbols $l = 3 \dots 13$ of Subframe 5 in every 10 ms radio frame:
$$d_l(n) = S(l) \cdot e^{-j \frac{\pi u n (n+1)}{11}}, \quad u = 5, \quad n = 0 \dots 10$$
where $S(l) = [1, 1, 1, 1, -1, -1, 1, 1, 1, -1, 1]$.
The hardware correlator exploits the known 11-symbol sign pattern $S(l)$ across consecutive symbol-spaced lags ($D = 137$ samples at 1.92 MSPS) to compute a normalized timing metric $M(n)$ that is invariant to large Carrier Frequency Offsets (CFO), then extracts the fractional CFO angle $\hat{\epsilon} = \frac{1}{2\pi}\arg(R_D)$ without requiring a full-rate matched filter bank.

### 3.3 Shared 128-Point Radix-2 FFT/IFFT (`lte_fft128.v`)
- **Fixed-Point Format:** Q1.14 (16-bit signed I, 16-bit signed Q = 32-bit complex words).
- **Architecture:** Single in-place Radix-2 butterfly with bit-reversed input addressing, 7 stages × 64 butterflies = 448 computation cycles per OFDM symbol.
- **Dynamic Scaling:** Per-stage $1/2$ right-shift with round-to-nearest prevents overflow across all 7 stages while maintaining >55 dB SQNR (far exceeding the 3GPP EVM floor of ~17.5% for QPSK and 12.5% for 16-QAM).
- **Dual Mode:** Setting `inv_mode = 1` swaps I/Q before and after the forward FFT (using $\text{IFFT}(X) = \frac{1}{N} \text{swap}(\text{FFT}(\text{swap}(X)))$), avoiding duplicate hardware.

### 3.4 Channel Coding (`lte_fec_codec.v`, `lte_crc.v`, `lte_gold_scrambler.v`)
- **CRC:** 3GPP CRC-16 ($x^{16}+x^{12}+x^5+1$) and CRC-24A ($x^{24}+x^{23}+x^{18}+x^{17}+x^{14}+x^{11}+x^{10}+x^7+x^6+x^5+x^4+x^3+x+1$).
- **TBCC Encoder:** Constraint length $K = 7$ (6-bit shift register), Rate 1/3, octal generators $G_0 = 133_8$, $G_1 = 171_8$, $G_2 = 165_8$. Tail-biting initializes the encoder register with the last 6 bits of the payload so zero tail overhead is wasted on short IoT packets.
- **Viterbi Decoder:** Time-multiplexed 64-state Add-Compare-Select (ACS) engine processing 1 butterfly (2 states) per clock cycle (32 cycles per decoded bit) with 4-bit soft-decision LLR inputs and configurable traceback depth (32 stages). At 15.36 MHz this sustains up to 480 kbps net decoded throughput — nearly $4\times$ the Cat-NB2 peak downlink rate (127 kbps) while using minimal gate count (~12 kGE).
- **Gold-31 Scrambler:** Exact 3GPP TS 36.211 §7.2 dual-LFSR $c(n) = (x_1(n + N_c) + x_2(n + N_c)) \bmod 2$ with $N_c = 1600$.

---

## 4. SPI Register Map (`lte_spi_regfile.v`)

SPI Frame Format (Mode 0, MSB first): `[R/W (1b) | Addr (7b)] [Data (16b)]` (24-bit transaction).

| Addr | Name | Access | Reset | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0x00` | `CHIP_ID` | R | `0x1305` | ASIC ID (`0x130` = 130nm, `5` = 4G/5G mMTC) |
| `0x01` | `CTRL` | R/W | `0x0000` | `[0]` soft_rst, `[1]` tx_start, `[2]` rx_en, `[3]` sync_en, `[4]` loopback_en, `[6:5]` mod_order (00=pi/2-BPSK, 01=QPSK, 10=pi/4-QPSK, 11=16-QAM), `[7]` crc24_sel |
| `0x02` | `STATUS` | R | `0x0000` | `[2:0]` pmu_state, `[3]` sync_locked, `[4]` tx_busy, `[5]` rx_valid, `[6]` crc_ok, `[7]` fft_busy, `[15:8]` rx_fifo_cnt |
| `0x03` | `IRQ_STATUS` | R/W1C | `0x0000` | `[0]` sync_lock_irq, `[1]` rx_pkt_irq, `[2]` tx_done_irq, `[3]` pmu_wake_irq, `[4]` crc_err_irq |
| `0x04` | `IRQ_MASK` | R/W | `0x001F` | Interrupt enable mask corresponding to `IRQ_STATUS` |
| `0x05` | `PMU_CTRL` | R/W | `0x0001` | `[0]` enter_psm, `[1]` enter_edrx, `[2]` force_active, `[7:3]` manual clock-gate override |
| `0x06` | `PMU_T3324` | R/W | `0x0020` | Active timer ticks (units of 1024 AON clocks = 31.25 ms) |
| `0x07` | `PMU_T3412` | R/W | `0x0100` | PSM deep-sleep timer ticks (units of 1024 AON clocks) |
| `0x08` | `PMU_EDRX` | R/W | `0x0040` | eDRX sleep cycle ticks |
| `0x09` | `CELL_ID` | R/W | `0x0000` | `[8:0]` Physical Cell ID ($N_{\text{ID}}^{\text{Ncell}} \in [0..503]$) |
| `0x0A` | `SCRAM_SEED_LO` | R/W | `0x0001` | Gold-31 scrambler $c_{\text{init}}[15:0]$ |
| `0x0B` | `SCRAM_SEED_HI` | R/W | `0x0000` | Gold-31 scrambler $c_{\text{init}}[30:16]$ |
| `0x0C` | `DFE_CTRL` | R/W | `0x0013` | `[0]` dcoc_en, `[3:1]` dcoc_shift, `[4]` agc_en, `[15:8]` agc_target |
| `0x0D` | `DFE_RSSI` | R | `0x0000` | `[11:0]` Filtered RSSI energy, `[15:12]` current RF gain step |
| `0x0E` | `SYNC_METRIC` | R | `0x0000` | Peak NPSS correlation metric |
| `0x0F` | `SYNC_CFO` | R | `0x0000` | Estimated signed CFO word |
| `0x10` | `TX_LEN` | R/W | `0x0008` | TX payload length in bytes (1..64) |
| `0x11` | `TX_FIFO_DATA` | W | — | Push byte (`[7:0]`) into TX FIFO |
| `0x12` | `RX_FIFO_DATA` | R | — | Pop byte (`[7:0]`) from RX FIFO |
| `0x13` | `SYNC_THRESH` | R/W | `0x0400` | Programmable NPSS detection threshold |

---

## 5. Estimated 130nm PPA Budget

(Detailed dynamic simulation & battery model generated by `sim/lte_asic_sim.py`.)

| Metric | IHP SG13G2 (130nm, 1.2V) | SkyWater SKY130A (130nm, 1.8V) |
| :--- | :--- | :--- |
| **Estimated Logic Gate Count** | ~38 kGE + 2× SRAM (128×32b, 64×64b) | ~38 kGE + 2× SRAM |
| **Core Die Footprint** | ~1.0 × 1.0 mm (1.0 mm²) | ~1.3 × 1.3 mm (1.69 mm²) |
| **Max Baseband Frequency** | > 45 MHz (target 15.36 MHz) | > 35 MHz (target 15.36 MHz) |
| **Active RX Baseband Power** | ~1.05 mW | ~2.45 mW |
| **Active TX Baseband Power** | ~0.88 mW | ~2.05 mW |
| **PSM Deep-Sleep Current (AON)** | ~1.2 µA | ~3.5 µA |
| **10-Year Battery Life (2400 mAh, 1 msg/hr)** | **> 14 years** (baseband + sleep budget) | **> 11 years** |
