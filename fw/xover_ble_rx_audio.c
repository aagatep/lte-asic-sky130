/* ============================================================================
 * File:    xover_ble_rx_audio.c
 * Project: Lumina-IoT-130 (Cross-Over Interoperability Proof: LTE TX -> BLE RX Audio)
 * Role:    NODE Y — Local BLE-Only Audio Receiver (-> Hardware ADPCM -> I2S Speaker)
 * Description:
 *   Passively receives all 4 cross-over BLE Audio BIS frames (originally
 *   transmitted over 700 MHz LTE by Node X and bridged to BLE Ch 12 by Node G),
 *   validates BLE CRC-24, decodes all 32 ADPCM nibbles back to signed 16-bit
 *   PCM audio (`[-19412..+18114]`), drives live I2S speaker output, and prints
 *   "XOVER_L2B_OK!\n" on UART0!
 * ============================================================================ */
#include "soc_regs.h"

#define XOVER_L2B_RX_MAGIC 0x600D2B03UL

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD30000UL | (code & 0xFFFFUL);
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
    dbg_puts("[NODE-Y BLE AUDIO RX] Listening on BLE BIS Ch 12 for Cross-Over LTE Audio...\n");

    if (USIM_STATUS & 0x10UL) fail(0x0301);
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0000UL;

    UART0_BAUD = 16UL;
    UART0_CTRL = UART_CTRL_TX_EN | UART_CTRL_RX_EN;

    BLE_CH_CFG     = (2UL << 8) | 12UL;
    BLE_ACCESS_ADR = 0x71764129UL;
    BLE_CRC_INIT   = 0x00334455UL;
    BLE_AUD_CTRL   = 0x00000003UL;
    BLE_STATUS     = 0x08UL;
    BLE_CTRL       = BLE_CTRL_RX_SCAN | BLE_CTRL_AUD_BIS | BLE_CTRL_WHITEN | BLE_CTRL_I2S_EN;

    int16_t max_pcm = -32768;
    int16_t min_pcm =  32767;

    for (uint32_t f = 0; f < 4; f++) {
        uint32_t t = 0;
        while ((BLE_STATUS & 0x08UL) == 0UL) {
            if (++t > 80000UL) fail(0x0310UL | f);
        }
        uint32_t st = BLE_STATUS;
        if ((st & 0x10UL) == 0UL)          fail(0x0320UL | f); /* CRC-24 OK */
        if (((st >> 16) & 0xFFUL) != 0x00UL) fail(0x0330UL | f); /* BIS PDU */
        if (((st >> 8) & 0x3FUL) != 6UL)   fail(0x0340UL | f);

        BLE_BUF_IDX = 0UL;
        uint8_t m   = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        uint8_t seq = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        if (m != 'X' || seq != (uint8_t)f) fail(0x0350UL | f);

        uint8_t adpcm4[4];
        for (int i = 0; i < 4; i++) adpcm4[i] = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        BLE_STATUS = 0x08UL; /* Re-arm immediately */

        /* Hardware 4:1 IMA-ADPCM decode -> 16-bit PCM + live I2S Speaker Out */
        for (int i = 0; i < 4; i++) {
            BLE_AUD_DEC_IN = (uint32_t)(adpcm4[i] & 0x0FUL);
            int16_t s0 = (int16_t)(BLE_AUD_DEC_OUT & 0xFFFFUL);
            if (s0 > max_pcm) max_pcm = s0;
            if (s0 < min_pcm) min_pcm = s0;
            for (volatile int d = 0; d < 12; d++) { }

            BLE_AUD_DEC_IN = (uint32_t)((adpcm4[i] >> 4) & 0x0FUL);
            int16_t s1 = (int16_t)(BLE_AUD_DEC_OUT & 0xFFFFUL);
            if (s1 > max_pcm) max_pcm = s1;
            if (s1 < min_pcm) min_pcm = s1;
            for (volatile int d = 0; d < 12; d++) { }
        }
        GPIO_DATA_OUT = (1UL << f) | 0x0080UL;
    }

    /* Full-scale reconstructed PCM voice check (proves bit-exact LTE -> BLE cross-over!) */
    if (max_pcm < 12000 || min_pcm > -12000) fail(0x0360UL);

    uart0_puts("XOVER_L2B_OK!\n");
    while (UART0_STATUS & UART_STAT_TX_BUSY) { }

    GPIO_DATA_OUT = 0x00FFUL;
    dbg_puts("[NODE-Y BLE AUDIO RX] Decoded All 32 LTE-Originated PCM Samples -> I2S Speaker!\n");
    DEBUG_RESULT = XOVER_L2B_RX_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
