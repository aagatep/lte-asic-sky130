/* ============================================================================
 * File:    emergency_ble_audio_tx.c
 * Project: Lumina-IoT-130 (Standalone Off-Grid 4G/5G LTE-IoT + BLE SoC ASIC)
 * Role:    CHIP A — Emergency Connectionless BLE Audio Broadcaster (BIS + ADPCM)
 * Description:
 *   Boilerplate firmware proving Lumina-IoT-130 can broadcast emergency voice
 *   / weather alert audio directly to any number of nearby Lumina-IoT-130
 *   receivers with ZERO cell towers, ZERO internet, ZERO Nano-SIM, and ZERO
 *   Bluetooth pairing/connection overhead:
 *     1. Encodes 32 signed 16-bit PCM alert/voice samples (4 frames x 8 samples)
 *        using the on-chip 4:1 IMA-ADPCM hardware encoder (`BLE_AUD_ENC_IN`).
 *     2. Packages each 4-byte ADPCM frame with a 2-byte broadcast header
 *        (`'E', frame_seq`) into a strictly non-connectable BLE Audio BIS
 *        packet (`PDU=0x00`, Ch 12, BIS AA `0x71764129`, 7-bit whitening,
 *        24-bit BLE CRC).
 *     3. Transmits all 4 frames unidirectionally over the air to Chip B!
 * ============================================================================ */
#include "soc_regs.h"

#define BLE_AUD_TX_PASS_MAGIC 0x600DB1E1UL

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBADB0000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

void soc_irq_handler(void) {
    uint32_t a = INTC_ACTIVE;
    if (a) INTC_ACK = a;
}

int main(void) {
    dbg_puts("[CHIP-A BLE AUDIO TX] Starting Off-Grid Emergency BIS Audio Broadcast (Ch 12, No SIM)...\n");

    /* Confirm standalone SIM-less operation */
    if (USIM_STATUS & 0x10UL) fail(0x0101);

    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0001UL; /* LED0: Voice Broadcast Active */

    /* 32-sample emergency two-tone alert / voice envelope (4 BIS frames x 8 PCM samples) */
    static const int16_t pcm_alert[32] = {
         2000,  7500, 14000, 18000, 14000,  7500,  2000, -4000,
        -9500,-15000,-18000,-15000, -9500, -4000,  3000, 10000,
        16000, 18500, 16000, 10000,  3000, -5000,-12000,-17500,
       -18500,-14000, -7000,  1000,  9000, 16000, 12000,  4000
    };

    /* Configure BLE Audio BIS Channel 12 (connectionless, whitened, CRC-24) */
    BLE_CH_CFG     = (2UL << 8) | 12UL;  /* Ch 12, bit_div=2 */
    BLE_ACCESS_ADR = 0x71764129UL;       /* Emergency BIS Broadcast Access Address */
    BLE_CRC_INIT   = 0x00334455UL;
    BLE_AUD_CTRL   = 0x00000003UL;       /* Reset ADPCM encoder & decoder state */

    /* Startup dwell so independent BLE receivers (Chip B) are scanning Ch 12 */
    for (volatile int d = 0; d < 400; d++) { }

    /* Broadcast 4 consecutive connectionless BLE Audio BIS frames */
    for (uint32_t f = 0; f < 4; f++) {
        uint8_t bis_pkt[6];
        bis_pkt[0] = 'E';             /* Emergency Audio Broadcast magic */
        bis_pkt[1] = (uint8_t)f;      /* Frame sequence 0..3 */

        /* Hardware 4:1 IMA-ADPCM encode: 8 x 16-bit PCM -> 4 compressed bytes */
        for (uint32_t i = 0; i < 4; i++) {
            BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_alert[f * 8 + 2 * i];
            uint8_t n0 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
            BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_alert[f * 8 + 2 * i + 1];
            uint8_t n1 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
            bis_pkt[2 + i] = (uint8_t)((n1 << 4) | n0);
        }

        /* Load 6-byte BIS payload & transmit over the air (strictly non-connectable) */
        BLE_TX_LEN  = 6UL;
        BLE_BUF_IDX = 0UL;
        for (uint32_t i = 0; i < 6; i++) BLE_TX_BUF_DAT = (uint32_t)bis_pkt[i];

        BLE_STATUS = 0x02UL; /* Clear tx_done */
        BLE_CTRL   = BLE_CTRL_TX_START | BLE_CTRL_AUD_BIS | BLE_CTRL_WHITEN;

        uint32_t t = 0;
        while ((BLE_STATUS & 0x02UL) == 0UL) { if (++t > 20000UL) fail(0x0110UL | f); }

        GPIO_DATA_OUT = (1UL << (f + 1UL)) | 1UL;
        /* Unidirectional inter-frame spacing (gives receiver time to shift I2S audio) */
        for (volatile int d = 0; d < 450; d++) { }
    }

    dbg_puts("[CHIP-A BLE AUDIO TX] All 4 Emergency BIS Audio Frames (32 PCM Samples) Broadcast!\n");
    DEBUG_RESULT = BLE_AUD_TX_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
