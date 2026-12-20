/* ============================================================================
 * File:    emergency_ble_audio_rx.c
 * Project: Lumina-IoT-130 (Standalone Off-Grid 4G/5G LTE-IoT + BLE SoC ASIC)
 * Role:    CHIP B — Standalone Emergency BLE Audio Receiver (BIS + ADPCM + I2S)
 * Description:
 *   Boilerplate firmware proving a second independent Lumina-IoT-130 ASIC can
 *   passively receive emergency connectionless BLE Audio BIS voice broadcasts
 *   over the air from Chip A with ZERO cell network, ZERO SIM, and ZERO BLE
 *   pairing:
 *     1. Tunes passive BLE Audio BIS scanner to Ch 12 (`AA=0x71764129`,
 *        `CRC_INIT=0x334455`), enables hardware I2S audio output (`BLE_CTRL_I2S_EN`).
 *     2. Receives all 4 consecutive BIS frames over the air from Chip A,
 *        verifying BLE CRC-24 == OK, BIS PDU header == 0x00, and sequence 0..3.
 *     3. Decodes all 32 received 4-bit IMA-ADPCM nibbles back into signed 16-bit
 *        PCM via hardware decoder (`BLE_AUD_DEC_IN` -> `BLE_AUD_DEC_OUT`),
 *        streaming live serial I2S (`aud_bclk_o`, `aud_lrclk_o`, `aud_sdata_o`)
 *        to an external speaker DAC!
 *     4. Verifies reconstructed audio waveform dynamic range (peak > +12000,
 *        trough < -12000) and outputs "BLE_AUD_OK!\n" on UART0!
 * ============================================================================ */
#include "soc_regs.h"

#define BLE_AUD_RX_PASS_MAGIC 0x600DB1E2UL

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBADC0000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

void soc_irq_handler(void) {
    uint32_t a = INTC_ACTIVE;
    if (a) INTC_ACK = a;
}

static void uart0_puts(const char *s) {
    while (*s) {
        while (UART0_STATUS & UART_STAT_TX_FULL) { }
        UART0_DATA = (uint32_t)(unsigned char)(*s++);
    }
}

int main(void) {
    dbg_puts("[CHIP-B BLE AUDIO RX] Booting Standalone Emergency BIS Audio Receiver (Ch 12, No SIM)...\n");

    /* Confirm standalone SIM-less operation */
    if (USIM_STATUS & 0x10UL) fail(0x0201);

    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0000UL;

    /* Configure UART0 debug/status console */
    UART0_BAUD = 16UL;
    UART0_CTRL = UART_CTRL_TX_EN | UART_CTRL_RX_EN;

    /* Configure passive BLE Audio BIS Scanner + Hardware 4:1 ADPCM Decoder + I2S Out */
    BLE_CH_CFG     = (2UL << 8) | 12UL;
    BLE_ACCESS_ADR = 0x71764129UL;
    BLE_CRC_INIT   = 0x00334455UL;
    BLE_AUD_CTRL   = 0x00000003UL; /* Reset ADPCM decoder state to match TX */
    BLE_STATUS     = 0x08UL;       /* Clear stale rx_pkt_valid */
    BLE_CTRL       = BLE_CTRL_RX_SCAN | BLE_CTRL_AUD_BIS | BLE_CTRL_WHITEN | BLE_CTRL_I2S_EN;

    int16_t max_pcm = -32768;
    int16_t min_pcm =  32767;

    /* Receive & decode all 4 emergency BIS audio broadcast frames (32 PCM samples) */
    for (uint32_t f = 0; f < 4; f++) {
        uint32_t t = 0;
        while ((BLE_STATUS & 0x08UL) == 0UL) {
            if (++t > 50000UL) fail(0x0210UL | f);
        }

        uint32_t st = BLE_STATUS;
        if ((st & 0x10UL) == 0UL)          fail(0x0220UL | f); /* BLE CRC-24 must pass */
        if (((st >> 16) & 0xFFUL) != 0x00UL) fail(0x0230UL | f); /* Must be Unframed BIS (0x00) */
        if (((st >> 8) & 0x3FUL) != 6UL)   fail(0x0240UL | f); /* Expected 6-byte BIS frame */

        BLE_BUF_IDX = 0UL;
        uint8_t hdr_magic = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        uint8_t hdr_seq   = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        if (hdr_magic != 'E' || hdr_seq != (uint8_t)f) fail(0x0250UL | f);

        uint8_t adpcm_bytes[4];
        for (int i = 0; i < 4; i++) adpcm_bytes[i] = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);

        /* Re-arm RX immediately for next incoming BIS frame */
        BLE_STATUS = 0x08UL;

        /* Hardware 4:1 IMA-ADPCM decode -> 16-bit PCM + live I2S serial audio output */
        for (int i = 0; i < 4; i++) {
            BLE_AUD_DEC_IN = (uint32_t)(adpcm_bytes[i] & 0x0FUL);
            int16_t s0 = (int16_t)(BLE_AUD_DEC_OUT & 0xFFFFUL);
            if (s0 > max_pcm) max_pcm = s0;
            if (s0 < min_pcm) min_pcm = s0;
            for (volatile int d = 0; d < 12; d++) { } /* Allow I2S bit-clock shift */

            BLE_AUD_DEC_IN = (uint32_t)((adpcm_bytes[i] >> 4) & 0x0FUL);
            int16_t s1 = (int16_t)(BLE_AUD_DEC_OUT & 0xFFFFUL);
            if (s1 > max_pcm) max_pcm = s1;
            if (s1 < min_pcm) min_pcm = s1;
            for (volatile int d = 0; d < 12; d++) { }
        }
        GPIO_DATA_OUT = (1UL << f) | 0x0080UL;
    }

    /* Verify decoded emergency audio waveform faithfully reproduced dynamic swing */
    if (max_pcm < 12000 || min_pcm > -12000) fail(0x0260UL);

    uart0_puts("BLE_AUD_OK!\n");
    while (UART0_STATUS & UART_STAT_TX_BUSY) { }

    GPIO_DATA_OUT = 0x00FFUL;
    dbg_puts("[CHIP-B BLE AUDIO RX] Decoded All 4 BIS Frames (32 PCM Samples -> I2S Speaker Out)!\n");

    DEBUG_RESULT = BLE_AUD_RX_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
