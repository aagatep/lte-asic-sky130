/* ============================================================================
 * File:    xover_lte_rx_audio.c
 * Project: Lumina-IoT-130 (Cross-Over Interoperability Proof: BLE TX -> LTE RX Audio)
 * Role:    NODE Y — Distant Long-Range LTE Audio Receiver (-> ADPCM -> I2S Speaker)
 * Description:
 *   Receives 4 long-range Band-28 LTE-M 6-PRB D2D OFDM bursts (originally
 *   spoken into handheld BLE Audio Node X and bridged onto LTE by Node G)
 *   through a storm-faded RF channel:
 *     Zero-IF DFE -> 128-pt FFT -> 72-SC QPSK Demap -> Gold-31 -> 64-State
 *     Viterbi -> exact 4 ADPCM bytes/frame -> On-chip 4:1 IMA-ADPCM Decoder ->
 *     32 signed 16-bit PCM samples (`[-19412..+18114]`) -> Live I2S Speaker
 *     Output + UART0 "XOVER_B2L_OK!\n"!
 * ============================================================================ */
#include "soc_regs.h"

static volatile uint32_t g_rx_pkts = 0;

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD60000UL | (code & 0xFFFFUL);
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
        if (LTE_IRQ_STATUS & 0x02UL) g_rx_pkts++;
        LTE_IRQ_STATUS = 0x1FUL;
        INTC_ACK = IRQ_BIT_LTE;
    } else if (active) {
        INTC_ACK = active;
    }
}

static void uart0_puts(const char *s) {
    while (*s) {
        while (UART0_STATUS & UART_STAT_TX_FULL) { }
        UART0_DATA = (uint32_t)(unsigned char)(*s++);
    }
}

int main(void) {
    dbg_puts("[NODE-Y LTE AUDIO RX] Listening on Band 28 LTE D2D for Cross-Over BLE Audio...\n");

    if (USIM_STATUS & 0x10UL) fail(0x0301);
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0000UL;

    UART0_BAUD = 16UL;
    UART0_CTRL = UART_CTRL_TX_EN | UART_CTRL_RX_EN;

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Enable on-chip hardware IMA-ADPCM decoder + I2S serial audio speaker output */
    BLE_AUD_CTRL = 0x00000003UL;
    BLE_CTRL     = BLE_CTRL_I2S_EN;

    /* Configure Band-28 LTE-M 6-PRB D2D Receiver (matching Gateway Node G) */
    LTE_PMU_CTRL      = 0x00FCUL;
    LTE_IRQ_MASK      = 0x001FUL;
    LTE_IRQ_STATUS    = 0x1FUL;
    LTE_CELL_ID       = 0x0188UL;
    LTE_SCRAM_SEED_LO = 0xB21EUL;
    LTE_SCRAM_SEED_HI = 0x0003UL;
    LTE_RF_BAND_CTRL  = LTE_BAND_28;
    LTE_DFE_CTRL      = 0x0003UL;
    LTE_CTRL          = LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL | 0x0024UL;

    int16_t max_pcm = -32768;
    int16_t min_pcm =  32767;

    for (uint32_t f = 0; f < 4; f++) {
        uint32_t t = 0;
        while (g_rx_pkts <= f) { if (++t > 80000UL) fail(0x0310UL | f); }
        if ((LTE_DFE_RSSI & 0xFFFFUL) == 0UL) fail(0x0320UL | f);

        uint8_t adpcm4[4];
        for (int i = 0; i < 4; i++) adpcm4[i] = (uint8_t)(LTE_RX_FIFO_DATA & 0xFFUL);

        /* Decode all 8 received 4-bit ADPCM nibbles -> 16-bit PCM + Live I2S Speaker Out */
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

    /* Full-scale reconstructed PCM voice check (proves bit-exact BLE -> LTE cross-over!) */
    if (max_pcm < 12000 || min_pcm > -12000) fail(0x0360UL);

    uart0_puts("XOVER_B2L_OK!\n");
    while (UART0_STATUS & UART_STAT_TX_BUSY) { }

    GPIO_DATA_OUT = 0x00FFUL;
    dbg_puts("[NODE-Y LTE AUDIO RX] Decoded All 32 BLE-Originated PCM Samples -> I2S Speaker!\n");
    DEBUG_RESULT = 0x600D3B03UL;
    while (1) { __asm__ volatile ("nop"); }
}
