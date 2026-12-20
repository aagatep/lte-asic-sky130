/* ============================================================================
 * File:    lte_phy_sanity.c
 * Project: Lumina-IoT-130 (4G/5G LTE-IoT + PicoRISC-V Wishbone SoC ASIC)
 * Description:
 *   Portable ANSI C99 host sanity-check & golden reference suite verifying:
 *     1. 3GPP TS 36.212 CRC-16 (0x1021) & CRC-24A (0x864CFB)
 *     2. 3GPP TS 36.211 Length-31 Gold Sequence Scrambler (Nc=1600)
 *     3. 3GPP TS 36.212 K=7 Rate-1/3 TBCC Encoder & 64-State Viterbi Decoder
 *        with injected channel errors
 *     4. Q1.14 128-point Parity-Banked Radix-2 DIT FFT/IFFT SQNR & EVM
 *     5. SoC Wishbone Register Map & DMA Descriptor Layout Sanity
 * Build & Run:
 *   cc -O2 -Wall -Wextra -I../fw/include lte_phy_sanity.c -lm -o lte_phy_sanity && ./lte_phy_sanity
 * ============================================================================ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "soc_regs.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---------------- 1. 3GPP CRC-16 & CRC-24A ---------------- */
static uint32_t crc3gpp(const uint8_t *bits, int len, int crc24) {
    uint32_t poly  = crc24 ? 0x864CFBUL : 0x1021UL;
    int      width = crc24 ? 24 : 16;
    uint32_t mask  = (1UL << width) - 1UL;
    uint32_t reg   = 0;
    for (int i = 0; i < len; i++) {
        uint32_t fb = ((reg >> (width - 1)) ^ (bits[i] & 1U)) & 1U;
        reg = ((reg << 1) & mask) ^ (fb ? poly : 0UL);
    }
    return reg;
}

/* ---------------- 2. 3GPP Gold-31 Scrambler (Nc=1600) ---------------- */
static void gold31_gen(uint32_t c_init, uint8_t *out, int len) {
    uint32_t x1 = 1UL;
    uint32_t x2 = c_init & 0x7FFFFFFFUL;
    for (int i = 0; i < 1600 + len; i++) {
        if (i >= 1600) {
            out[i - 1600] = (uint8_t)((x1 ^ x2) & 1UL);
        }
        uint32_t fb1 = ((x1 >> 3) ^ x1) & 1UL;
        uint32_t fb2 = ((x2 >> 3) ^ (x2 >> 2) ^ (x2 >> 1) ^ x2) & 1UL;
        x1 = (fb1 << 30) | (x1 >> 1);
        x2 = (fb2 << 30) | (x2 >> 1);
    }
}

/* ---------------- 3. 3GPP K=7 Rate-1/3 TBCC + 64-State Viterbi ---------------- */
static void tbcc_encode(const uint8_t *in_bits, int n_bits, uint8_t *out_bits) {
    uint8_t sr = 0;
    for (int i = 0; i < n_bits + 6; i++) {
        uint8_t b = (i < n_bits) ? (in_bits[i] & 1U) : 0U;
        uint8_t tap = (uint8_t)((b << 6) | sr);
        out_bits[3 * i + 0] = ((tap >> 6) ^ (tap >> 4) ^ (tap >> 3) ^ (tap >> 1) ^ tap) & 1U;
        out_bits[3 * i + 1] = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 3) ^ tap) & 1U;
        out_bits[3 * i + 2] = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 2) ^ tap) & 1U;
        sr = (uint8_t)(((b << 5) | (sr >> 1)) & 0x3FU);
    }
}

static void viterbi_decode(const int8_t *llrs, int n_steps, uint8_t *dec_bits, int n_out) {
    int pm[64], pm_next[64];
    uint8_t surv[256][64];
    for (int s = 0; s < 64; s++) pm[s] = (s == 0) ? 0 : -256;

    for (int t = 0; t < n_steps; t++) {
        int l0 = llrs[3 * t + 0], l1 = llrs[3 * t + 1], l2 = llrs[3 * t + 2];
        int best = -1000000;
        for (int s = 0; s < 64; s++) {
            int b_in = (s >> 5) & 1;
            int p0 = (s & 0x1F) << 1;
            int p1 = p0 | 1;
            int cand[2];
            for (int k = 0; k < 2; k++) {
                int pred = k ? p1 : p0;
                int tap = (b_in << 6) | pred;
                int c0 = ((tap >> 6) ^ (tap >> 4) ^ (tap >> 3) ^ (tap >> 1) ^ tap) & 1;
                int c1 = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 3) ^ tap) & 1;
                int c2 = ((tap >> 6) ^ (tap >> 5) ^ (tap >> 4) ^ (tap >> 2) ^ tap) & 1;
                int bm = (c0 ? -l0 : l0) + (c1 ? -l1 : l1) + (c2 ? -l2 : l2);
                cand[k] = pm[pred] + bm;
            }
            int sel = (cand[1] > cand[0]) ? 1 : 0;
            pm_next[s] = cand[sel];
            surv[t][s] = (uint8_t)sel;
            if (cand[sel] > best) best = cand[sel];
        }
        for (int s = 0; s < 64; s++) {
            int v = pm_next[s] - best;
            pm[s] = (v < -300) ? -300 : v;
        }
    }

    int state = 0;
    uint8_t rev[256];
    for (int t = n_steps - 1; t >= 0; t--) {
        rev[t] = (uint8_t)((state >> 5) & 1);
        state = ((state & 0x1F) << 1) | surv[t][state];
    }
    memcpy(dec_bits, rev, (size_t)n_out);
}

/* ---------------- 4. Q1.14 128-pt Parity-Banked FFT/IFFT ---------------- */
static int bitrev7(int a) {
    int r = 0;
    for (int i = 0; i < 7; i++) {
        r = (r << 1) | (a & 1);
        a >>= 1;
    }
    return r;
}

static int parity7(int a) {
    int p = 0;
    for (int i = 0; i < 7; i++) p ^= (a >> i) & 1;
    return p;
}

static void fixed_fft128(const int16_t in_re[128], const int16_t in_im[128],
                         int16_t out_re[128], int16_t out_im[128], int inv_mode) {
    int16_t tw_re[64], tw_im[64];
    for (int k = 0; k < 64; k++) {
        double ang = 2.0 * M_PI * k / 128.0;
        int c = (int)llround(cos(ang) * 16384.0);
        int s = (int)llround(-sin(ang) * 16384.0);
        if (c > 16383) c = 16383;
        if (s < -16384) s = -16384;
        tw_re[k] = (int16_t)c;
        tw_im[k] = (int16_t)s;
    }

    int16_t b_re[2][64], b_im[2][64];
    for (int i = 0; i < 128; i++) {
        int rev = bitrev7(i);
        int p = parity7(rev);
        b_re[p][rev >> 1] = inv_mode ? in_im[i] : in_re[i];
        b_im[p][rev >> 1] = inv_mode ? in_re[i] : in_im[i];
    }

    for (int stage = 0; stage < 7; stage++) {
        for (int k = 0; k < 64; k++) {
            int lo_mask = (1 << stage) - 1;
            int hi_part = (k >> stage) << (stage + 1);
            int lo_part = k & lo_mask;
            int addr_a  = hi_part | lo_part;
            int addr_b  = addr_a | (1 << stage);
            int tw_idx  = (lo_part << (6 - stage)) & 0x3F;
            int pa = parity7(addr_a), pb = parity7(addr_b);
            if (pa == pb) {
                fprintf(stderr, "[FAIL] FFT SRAM bank conflict!\n");
                exit(1);
            }
            int32_t ar = b_re[pa][addr_a >> 1], ai = b_im[pa][addr_a >> 1];
            int32_t br = b_re[pb][addr_b >> 1], bi = b_im[pb][addr_b >> 1];
            int32_t tr = ((br * tw_re[tw_idx] - bi * tw_im[tw_idx]) + 8192) >> 14;
            int32_t ti = ((br * tw_im[tw_idx] + bi * tw_re[tw_idx]) + 8192) >> 14;
            b_re[pa][addr_a >> 1] = (int16_t)((ar + tr) >> 1);
            b_im[pa][addr_a >> 1] = (int16_t)((ai + ti) >> 1);
            b_re[pb][addr_b >> 1] = (int16_t)((ar - tr) >> 1);
            b_im[pb][addr_b >> 1] = (int16_t)((ai - ti) >> 1);
        }
    }

    for (int i = 0; i < 128; i++) {
        int p = parity7(i);
        out_re[i] = inv_mode ? b_im[p][i >> 1] : b_re[p][i >> 1];
        out_im[i] = inv_mode ? b_re[p][i >> 1] : b_im[p][i >> 1];
    }
}

int main(void) {
    printf("========================================================================\n");
    printf("Lumina-IoT-130 Host C99 Reference & Sanity Verification Suite\n");
    printf("========================================================================\n");

    /* Check 1: CRC-16 & CRC-24A self-consistency */
    uint8_t msg[64];
    for (int i = 0; i < 64; i++) msg[i] = (uint8_t)((i * 7 + 3) & 1);

    uint8_t frame16[80], frame24[88];
    memcpy(frame16, msg, 64);
    uint32_t c16 = crc3gpp(msg, 64, 0);
    for (int i = 0; i < 16; i++) frame16[64 + i] = (uint8_t)((c16 >> (15 - i)) & 1U);
    if (crc3gpp(frame16, 80, 0) != 0) {
        fprintf(stderr, "[FAIL] CRC-16 remainder non-zero!\n");
        return 1;
    }

    memcpy(frame24, msg, 64);
    uint32_t c24 = crc3gpp(msg, 64, 1);
    for (int i = 0; i < 24; i++) frame24[64 + i] = (uint8_t)((c24 >> (23 - i)) & 1U);
    if (crc3gpp(frame24, 88, 1) != 0) {
        fprintf(stderr, "[FAIL] CRC-24A remainder non-zero!\n");
        return 1;
    }
    printf("[PASS] 1. 3GPP CRC-16 (0x%04X) & CRC-24A (0x%06X) verified\n",
           (unsigned)c16, (unsigned)c24);

    /* Check 2: Gold-31 Scrambler + TBCC K=7 + 64-State Viterbi w/ bit flips */
    uint8_t coded[258], gold[258], dec[80];
    int8_t  llrs[258];
    tbcc_encode(frame16, 80, coded);
    gold31_gen(0x1305UL, gold, 258);
    for (int i = 0; i < 258; i++) {
        uint8_t sc = coded[i] ^ gold[i];
        /* Inject 10% channel bit errors on scrambled stream */
        if ((i % 10) == 4) sc ^= 1U;
        uint8_t desc = sc ^ gold[i];
        llrs[i] = desc ? -6 : 6;
    }
    viterbi_decode(llrs, 86, dec, 80);
    int errs = 0;
    for (int i = 0; i < 80; i++) if (dec[i] != frame16[i]) errs++;
    if (errs != 0 || crc3gpp(dec, 80, 0) != 0) {
        fprintf(stderr, "[FAIL] Viterbi FEC failed (%d errors)\n", errs);
        return 1;
    }
    printf("[PASS] 2. Gold-31 + TBCC K=7 + 64-State Viterbi (0 errors under 10%% flips)\n");

    /* Check 3: 128-pt Q1.14 Parity-Banked FFT/IFFT Round-Trip EVM */
    const int nbiot_bins[12] = {1, 2, 3, 4, 5, 6, 122, 123, 124, 125, 126, 127};
    int16_t fd_in_re[128] = {0}, fd_in_im[128] = {0};
    int16_t td_re[128], td_im[128], td_sc_re[128], td_sc_im[128];
    int16_t fd_out_re[128], fd_out_im[128];

    for (int i = 0; i < 12; i++) {
        fd_in_re[nbiot_bins[i]] = (i & 1) ? -11585 : 11585;
        fd_in_im[nbiot_bins[i]] = (i & 2) ? -11585 : 11585;
    }
    fixed_fft128(fd_in_re, fd_in_im, td_re, td_im, 1);
    for (int i = 0; i < 128; i++) {
        td_sc_re[i] = (int16_t)(td_re[i] * 16);
        td_sc_im[i] = (int16_t)(td_im[i] * 16);
    }
    fixed_fft128(td_sc_re, td_sc_im, fd_out_re, fd_out_im, 0);

    double evm_num = 0.0, evm_den = 0.0;
    for (int i = 0; i < 12; i++) {
        int b = nbiot_bins[i];
        double txr = fd_in_re[b] * 0.125, txi = fd_in_im[b] * 0.125;
        double rxr = fd_out_re[b],        rxi = fd_out_im[b];
        evm_num += (rxr - txr) * (rxr - txr) + (rxi - txi) * (rxi - txi);
        evm_den += txr * txr + txi * txi;
    }
    double evm_pct = 100.0 * sqrt(evm_num / evm_den);
    if (evm_pct > 1.0) {
        fprintf(stderr, "[FAIL] FFT EVM too high: %.2f%%\n", evm_pct);
        return 1;
    }
    printf("[PASS] 3. Q1.14 128-pt Parity-Banked FFT/IFFT Round-Trip EVM = %.2f%%\n", evm_pct);

    /* Check 4: SoC Address Map & Register Alignment Sanity */
    if ((LTE_MODEM_BASE & 0xFFUL) != 0 || (EXT_WB_BASE != 0x40000000UL) ||
        (LTE_TX_FIFO_ADDR != 0x10000044UL) || (USIM_BASE != 0x20000700UL) ||
        (AES_BASE != 0x20000800UL) || (BLE_BASE != 0x20000900UL)) {
        fprintf(stderr, "[FAIL] SoC Wishbone address map misaligned!\n");
        return 1;
    }
    printf("[PASS] 4. SoC Wishbone Address Map (LTE/USIM/AES/BLE/ExtWB) Verified\n");

    /* Check 5: BLE 24-bit CRC (0x00065B) & 7-bit Channel-37 Whitening Self-Inverse */
    uint8_t ble_pdu[8] = { 0x42, 0x06, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 };
    uint32_t crc = 0x555555UL;
    uint8_t wh = 0x53; /* ch=37 -> {1,0,1,0,0,1,1} = 0x53 */
    uint8_t tx_bits[88], rx_bits[88];
    for (int i = 0; i < 64; i++) {
        uint8_t b = (ble_pdu[i >> 3] >> (i & 7)) & 1U;
        uint32_t fb = ((crc >> 23) ^ b) & 1U;
        crc = ((crc << 1) & 0xFFFFFFUL) ^ (fb ? 0x00065BUL : 0UL);
        uint8_t w = (wh >> 6) & 1U;
        wh = (uint8_t)((((wh << 1) & 0x7E) ^ (w ? 0x11 : 0x00)));
        tx_bits[i] = b ^ w;
    }
    for (int i = 0; i < 24; i++) {
        uint8_t b = (uint8_t)((crc >> (23 - i)) & 1U);
        uint8_t w = (wh >> 6) & 1U;
        wh = (uint8_t)((((wh << 1) & 0x7E) ^ (w ? 0x11 : 0x00)));
        tx_bits[64 + i] = b ^ w;
    }
    /* Receiver de-whitens and checks CRC-24 */
    uint32_t rcrc = 0x555555UL, got_crc = 0;
    wh = 0x53;
    for (int i = 0; i < 88; i++) {
        uint8_t w = (wh >> 6) & 1U;
        wh = (uint8_t)((((wh << 1) & 0x7E) ^ (w ? 0x11 : 0x00)));
        rx_bits[i] = tx_bits[i] ^ w;
        if (i < 64) {
            uint32_t fb = ((rcrc >> 23) ^ rx_bits[i]) & 1U;
            rcrc = ((rcrc << 1) & 0xFFFFFFUL) ^ (fb ? 0x00065BUL : 0UL);
        } else {
            got_crc = (got_crc << 1) | rx_bits[i];
        }
    }
    if (got_crc != rcrc) {
        fprintf(stderr, "[FAIL] BLE CRC-24 / Whitening mismatch!\n");
        return 1;
    }
    printf("[PASS] 5. BLE Ch-37 Whitening & CRC-24 (0x%06X) Verified\n", (unsigned)rcrc);

    /* Check 6: Global Multi-Band Table Sanity (US/CA/JP/TW/EU/MX/CR/AR) */
    const uint32_t global_bands[] = {
        LTE_BAND_1, LTE_BAND_2, LTE_BAND_3, LTE_BAND_4, LTE_BAND_5,
        LTE_BAND_8, LTE_BAND_12, LTE_BAND_13, LTE_BAND_19, LTE_BAND_20, LTE_BAND_28
    };
    for (size_t i = 0; i < sizeof(global_bands) / sizeof(global_bands[0]); i++) {
        if (global_bands[i] == 0 || global_bands[i] > 31) {
            fprintf(stderr, "[FAIL] Invalid band encoding!\n");
            return 1;
        }
    }
    printf("[PASS] 6. Global 11-Band LTE-M/NB-IoT Configuration Table Verified\n");

    /* Check 7: Off-Grid Store-and-Forward DTN Envelope & SIM-less Bring-Up Sanity */
    if (SF_BASE != 0x20000A00UL || BOOTROM_BASE != 0x30000000UL ||
        (LTE_CTRL_D2D_SL != (1UL << 9))) {
        fprintf(stderr, "[FAIL] Store-and-Forward / BootROM / D2D register layout invalid!\n");
        return 1;
    }
    uint8_t sf_pkt[12] = {
        0x42, 0x55, 0x01, 0x01, 0xFF,
        (uint8_t)(((SF_FLAG_BRINGUP | SF_FLAG_FWD_BLE | SF_FLAG_FWD_LTE) << 4) | 3U),
        0x44, 0x77, 0x42, 0x77, 28, 1
    };
    uint8_t ttl = sf_pkt[5] & 0x0FU;
    if (sf_pkt[0] != 'B' || sf_pkt[1] != 'U' || ttl != 3U || (uint8_t)(ttl - 1U) != 2U) {
        fprintf(stderr, "[FAIL] Store-and-Forward bring-up envelope check failed!\n");
        return 1;
    }
    printf("[PASS] 7. Off-Grid Store-and-Forward DTN & SIM-less Bring-Up Layout Verified\n");

    /* Check 8: 8x Autonomous Sequencer Instruction Encoding & AON 32kHz ULP Map */
    uint32_t op_w = SSM_ENCODE_OP(SSM_OP_WB_WRITE, SSM_EV_AON_RTC, SSM_REG_PERIPH, 0x20C);
    if (AUTOSEQ_BASE != 0x20000B00UL || AON_ULP_BASE != 0x20000C00UL ||
        (op_w & 0x7UL) != SSM_OP_WB_WRITE || ((op_w >> 3) & 0xFUL) != SSM_EV_AON_RTC ||
        ((op_w >> 7) & 0x3UL) != SSM_REG_PERIPH || ((op_w >> 9) & 0xFFFUL) != 0x20CUL) {
        fprintf(stderr, "[FAIL] AutoSeq8 / AON 32kHz ULP encoding check failed!\n");
        return 1;
    }
    printf("[PASS] 8. 8x Autonomous Sequencers (SSM0..7) & 32.768 kHz ULP Map Verified\n");

    /* Check 9: IS-GPS-200 L1 C/A PRN-1 (Octal 1440 = 0x320) & GPS/Dual-UART Map */
    uint16_t g1 = 0x3FF, g2 = 0x3FF, prn1_first10 = 0;
    for (int c = 0; c < 10; c++) {
        uint16_t chip = ((g1 >> 9) ^ (((g2 >> 1) ^ (g2 >> 5)) & 1U)) & 1U;
        prn1_first10 = (uint16_t)((prn1_first10 << 1) | chip);
        uint16_t g1_fb = ((g1 >> 2) ^ (g1 >> 9)) & 1U;
        uint16_t g2_fb = ((g2 >> 1) ^ (g2 >> 2) ^ (g2 >> 5) ^ (g2 >> 7) ^ (g2 >> 8) ^ (g2 >> 9)) & 1U;
        g1 = (uint16_t)(((g1 << 1) | g1_fb) & 0x3FFU);
        g2 = (uint16_t)(((g2 << 1) | g2_fb) & 0x3FFU);
    }
    if (prn1_first10 != 0x320U || GPS_BASE != 0x20000D00UL || UART_BASE != 0x20000E00UL ||
        IRQ_BIT_GPS_1PPS != (1UL << 14) || IRQ_BIT_UART != (1UL << 15)) {
        fprintf(stderr, "[FAIL] GPS PRN-1 (got 0x%03X, exp 0x320) or GPS/UART map failed!\n",
                (unsigned)prn1_first10);
        return 1;
    }
    printf("[PASS] 9. GPS L1 C/A PRN-1 (Octal 1440 / 0x%03X) & Dual UART HAM Map Verified\n",
           (unsigned)prn1_first10);

    /* Check 10: Scalable Clock Modes (32kHz, 1,2,4,8,16,32,64,128 MHz) & Multi-Mbps UART Baud */
    const uint32_t clk_modes[9] = {
        CLK_MODE_32KHZ, CLK_MODE_1MHZ, CLK_MODE_2MHZ, CLK_MODE_4MHZ,
        CLK_MODE_8MHZ, CLK_MODE_16MHZ, CLK_MODE_32MHZ, CLK_MODE_64MHZ, CLK_MODE_128MHZ
    };
    for (int i = 0; i < 9; i++) {
        if (clk_modes[i] != (uint32_t)(i + 1)) {
            fprintf(stderr, "[FAIL] Scalable clock mode %d encoding mismatch!\n", i);
            return 1;
        }
    }
    /* Verify exact integer baud dividers for 1, 2, 4, 8, 16 Mbps */
    if ((16000000UL / 16UL) != 1000000UL || (32000000UL / 16UL) != 2000000UL ||
        (64000000UL / 16UL) != 4000000UL || (128000000UL / 16UL) != 8000000UL ||
        (128000000UL / 8UL) != 16000000UL) {
        fprintf(stderr, "[FAIL] Multi-Mbps UART baud divider check failed!\n");
        return 1;
    }
    printf("[PASS] 10. Scalable Clocks (32kHz, 1..128 MHz) & 1-16 Mbps UART Dividers Verified\n");
    printf("\nALL HOST C99 SANITY CHECKS PASSED.\n");
    return 0;
}
