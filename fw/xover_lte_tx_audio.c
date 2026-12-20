/* ============================================================================
 * File:    xover_lte_tx_audio.c
 * Project: Lumina-IoT-130 (Cross-Over Interoperability Proof: LTE TX -> BLE RX Audio)
 * Role:    NODE X — Distant LTE-Only Voice/Alert Audio Broadcaster (Band 28, No SIM)
 * Description:
 *   Encodes 32 signed 16-bit PCM voice/alert samples (4 frames x 8 samples)
 *   via hardware 4:1 IMA-ADPCM (4 compressed bytes per frame) and transmits
 *   each 4-byte audio frame over long-range 700 MHz Band-28 LTE-M 6-PRB D2D
 *   OFDM (`K=7 TBCC + Gold-31 + QPSK + 72-SC 128-pt IFFT + CP -> 10-bit DAC`).
 * ============================================================================ */
#include "soc_regs.h"

#define XOVER_L2B_TX_MAGIC 0x600D2B01UL

static volatile uint32_t g_irq_lte = 0;

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD10000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

static inline void cpu_enable_irqs(void) {
    uint32_t mie_bit     = (1UL << 11);
    uint32_t mstatus_mie = (1UL << 3);
    __asm__ volatile ("csrs mie, %0" :: "r"(mie_bit));
    __asm__ volatile ("csrs mstatus, %0" :: "r"(mstatus_mie));
}

void soc_irq_handler(void) {
    uint32_t active = INTC_ACTIVE;
    if (active & IRQ_BIT_LTE) {
        g_irq_lte++;
        LTE_IRQ_STATUS = 0x1FUL;
        INTC_ACK = IRQ_BIT_LTE;
    } else if (active) {
        INTC_ACK = active;
    }
}

int main(void) {
    dbg_puts("[NODE-X LTE AUDIO TX] Starting Long-Range Band-28 LTE Audio Broadcast (No SIM)...\n");

    if (USIM_STATUS & 0x10UL) fail(0x0101);
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0001UL;

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Configure LTE-M 6-PRB D2D Sidelink on Band 28 */
    LTE_PMU_CTRL      = 0x00FCUL;
    LTE_IRQ_MASK      = 0x001FUL;
    LTE_CELL_ID       = 0x0142UL;
    LTE_SCRAM_SEED_LO = 0xA0D1UL; /* Shared cross-over audio scrambling seed */
    LTE_SCRAM_SEED_HI = 0x0002UL;
    LTE_RF_BAND_CTRL  = LTE_BAND_28 | (1UL << 5);

    /* Reset on-chip 4:1 IMA-ADPCM hardware encoder */
    BLE_AUD_CTRL = 0x00000003UL;

    /* 32-sample voice/alert waveform (+/-18500 full-scale swing) */
    static const int16_t pcm_voice[32] = {
         2000,  7500, 14000, 18000, 14000,  7500,  2000, -4000,
        -9500,-15000,-18000,-15000, -9500, -4000,  3000, 10000,
        16000, 18500, 16000, 10000,  3000, -5000,-12000,-17500,
       -18500,-14000, -7000,  1000,  9000, 16000, 12000,  4000
    };

    /* Startup dwell so Gateway Node G is armed in LTE RX FFT */
    for (volatile int d = 0; d < 400; d++) { }

    /* Encode & transmit 4 consecutive LTE OFDM audio bursts (4 ADPCM bytes = 8 PCM samples each) */
    for (uint32_t f = 0; f < 4; f++) {
        LTE_IRQ_STATUS = 0x1FUL;
        LTE_TX_LEN     = 4UL;
        for (uint32_t i = 0; i < 4; i++) {
            BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_voice[f * 8 + 2 * i];
            uint8_t n0 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
            BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_voice[f * 8 + 2 * i + 1];
            uint8_t n1 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
            LTE_TX_FIFO_DATA = (uint32_t)((n1 << 4) | n0);
        }

        uint32_t prev = g_irq_lte;
        LTE_CTRL = LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL | 0x0022UL; /* 6PRB|D2D|QPSK|tx_start */

        uint32_t t = 0;
        while (g_irq_lte == prev) { if (++t > 20000UL) fail(0x0110UL | f); }

        GPIO_DATA_OUT = (1UL << (f + 1UL)) | 1UL;
        /* Pacing gap: allows Gateway G's 64-state Viterbi + DTN + BLE BIS TX to finish */
        for (volatile int d = 0; d < 900; d++) { }
    }

    dbg_puts("[NODE-X LTE AUDIO TX] Sent All 4 LTE OFDM Voice Frames (32 PCM Samples)!\n");
    DEBUG_RESULT = XOVER_L2B_TX_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
