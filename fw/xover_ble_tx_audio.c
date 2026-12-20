/* ============================================================================
 * File:    xover_ble_tx_audio.c
 * Project: Lumina-IoT-130 (Cross-Over Interoperability Proof: BLE TX -> LTE RX Audio)
 * Role:    NODE X — Local Handheld BLE Audio Transmitter (Ch 12, No SIM)
 * Description:
 *   Encodes 32 signed 16-bit PCM voice/alert samples (4 frames x 8 samples)
 *   via hardware 4:1 IMA-ADPCM and broadcasts 4 consecutive connectionless
 *   BLE Audio BIS frames (`['B', seq, adpcm[0..3]]`, Ch 12, AA 0x71764129,
 *   whitened + CRC-24) to Gateway Node G for long-range LTE relay!
 * ============================================================================ */
#include "soc_regs.h"

#define XOVER_B2L_TX_MAGIC 0x600D3L01UL

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD40000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

void soc_irq_handler(void) {
    uint32_t a = INTC_ACTIVE;
    if (a) INTC_ACK = a;
}

int main(void) {
    dbg_puts("[NODE-X BLE AUDIO TX] Starting Handheld BLE BIS Voice Broadcast (Ch 12, No SIM)...\n");

    if (USIM_STATUS & 0x10UL) fail(0x0101);
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0001UL;

    static const int16_t pcm_voice[32] = {
         2000,  7500, 14000, 18000, 14000,  7500,  2000, -4000,
        -9500,-15000,-18000,-15000, -9500, -4000,  3000, 10000,
        16000, 18500, 16000, 10000,  3000, -5000,-12000,-17500,
       -18500,-14000, -7000,  1000,  9000, 16000, 12000,  4000
    };

    BLE_CH_CFG     = (2UL << 8) | 12UL;
    BLE_ACCESS_ADR = 0x71764129UL;
    BLE_CRC_INIT   = 0x00334455UL;
    BLE_AUD_CTRL   = 0x00000003UL;

    /* Startup dwell so Gateway Node G is scanning Ch 12 & Node Y is armed in LTE RX */
    for (volatile int d = 0; d < 400; d++) { }

    for (uint32_t f = 0; f < 4; f++) {
        uint8_t bis_pkt[6];
        bis_pkt[0] = 'B';
        bis_pkt[1] = (uint8_t)f;

        for (uint32_t i = 0; i < 4; i++) {
            BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_voice[f * 8 + 2 * i];
            uint8_t n0 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
            BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_voice[f * 8 + 2 * i + 1];
            uint8_t n1 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
            bis_pkt[2 + i] = (uint8_t)((n1 << 4) | n0);
        }

        BLE_TX_LEN  = 6UL;
        BLE_BUF_IDX = 0UL;
        for (uint32_t i = 0; i < 6; i++) BLE_TX_BUF_DAT = (uint32_t)bis_pkt[i];

        BLE_STATUS = 0x02UL;
        BLE_CTRL   = BLE_CTRL_TX_START | BLE_CTRL_AUD_BIS | BLE_CTRL_WHITEN;
        uint32_t t = 0;
        while ((BLE_STATUS & 0x02UL) == 0UL) { if (++t > 20000UL) fail(0x0110UL | f); }

        GPIO_DATA_OUT = (1UL << (f + 1UL)) | 1UL;
        /* Pacing gap: allows Gateway G's DTN + LTE OFDM TX & Node Y's Viterbi decode */
        for (volatile int d = 0; d < 1000; d++) { }
    }

    dbg_puts("[NODE-X BLE AUDIO TX] Broadcast All 4 BLE BIS Voice Frames (32 PCM Samples)!\n");
    DEBUG_RESULT = 0x600D3B01UL;
    while (1) { __asm__ volatile ("nop"); }
}
