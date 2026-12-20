# Companion RF Analog Front-End (AFE) Specification

## 1. Global Multi-Band Zero-IF + 2.4 GHz BLE RF Partitioning
The **Lumina-IoT-130** SoC exposes:
- **Cellular I/Q + Multi-Band Control:** 10-bit 1.92 MSPS zero-IF I/Q (`iq_rx/tx_i/q`), 4-bit RF AGC (`rf_gain_ctrl[3:0]`), 5-bit band selector (`rf_band_sel[4:0]`), and 3-bit RF antenna/duplexer switch control (`rf_ant_sw[2:0]`).
- **2.4 GHz BLE GFSK Baseband:** 1 Mbps TX/RX bitstream (`ble_tx_en_o`, `ble_tx_bit_o`, `ble_rx_bit_i`, `ble_ch_o[5:0]`) for non-connectable beacons (Ch 37/38/39) and connectionless BLE Audio BIS (Ch 0..36).

### Global 1-SKU LTE-M (6-PRB) & NB-IoT (1-PRB) Band Coverage
| Region | Modes | Bands Controlled via `LTE_RF_BAND_CTRL` (`0x14`) |
| :--- | :--- | :--- |
| **US / Canada** | LTE-M + NB-IoT | B2 (1900), B4/66 (AWS), B5 (850), B12 (700), B13 (700) |
| **Japan** | LTE-M + NB-IoT | B1 (2100), B8 (900), B18/19 (800/850) |
| **Taiwan** | NB-IoT + LTE-M | B3 (1800), B8 (900), B28 (700 APT) |
| **Europe** | NB-IoT + LTE-M | B3 (1800), B8 (900), B20 (800), B28 (700) |
| **Mexico** | LTE-M + NB-IoT | B2 (1900), B4 (AWS), B5 (850) |
| **Costa Rica** | LTE-M | B3 (1800), B4 (AWS) |
| **Argentina** | LTE-M + NB-IoT | B4 (AWS), B28 (700 APT) |
| **Global BLE** | BLE 5.x Non-Conn Beacon + Audio BIS | 2402–2480 MHz ISM (Ch 0..39) |

## 2. RF Link Budget Targets (3GPP TS 36.101 Cat-NB1/NB2)

| Parameter | Target | Notes |
| :--- | :--- | :--- |
| **RF Frequency Range** | 700 – 960 MHz (Sub-GHz IoT) | Extendable to 1.8/2.1 GHz (Bands 3/1) |
| **Receiver Noise Figure (NF)** | $\le 3.5\text{ dB}$ | Enabled by SiGe HBT `npn13G2` LNA |
| **Channel Bandwidth** | 180 kHz (1 PRB) | 3rd-order Butterworth baseband LPF @ 110 kHz |
| **Minimum RX Sensitivity** | $-126\text{ dBm}$ (CE0) / $-141\text{ dBm}$ (with repetitions) | Supported by NPSS sync & K=7 Viterbi |
| **ADC / DAC Resolution** | 10-bit SAR ADC / Current-steering DAC @ 1.92 MSPS | ENOB $\ge 8.5$ bits (< 0.4 mW per converter) |
| **AGC Gain Range** | 0 to 60 dB in 4 dB steps (`rf_gain_ctrl[3:0]`) | Controlled autonomously by `lte_dfe_dcoc.v` |
| **LNA + Mixer Active Power** | ~3.2 mW @ 1.2V (IHP SG13G2) | Powered off by `pmu_rf_en=0` during PSM/eDRX |

## 3. Reference SPICE Netlist
See `analog/sg13g2_lna_frontend.spice` for an ngspice-ready 800 MHz (LTE Band 20) inductively degenerated SiGe HBT cascode LNA + quadrature passive switching mixer schematic targeting the IHP SG13G2 PDK.
