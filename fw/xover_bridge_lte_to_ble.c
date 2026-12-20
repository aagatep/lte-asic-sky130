/* ============================================================================
 * File:    xover_bridge_lte_to_ble.c
 * Project: Lumina-IoT-130 (Cross-Over Interoperability Proof: LTE TX -> BLE RX Audio)
 * Role:    NODE G — Standalone Cross-Radio LTE-to-BLE Audio Bridge Gateway
 * Description:
 *   Receives 4 long-range Band-28 LTE-M 6-PRB D2D OFDM bursts from Node X
 *   (Zero-IF DFE -> 128-pt FFT -> 72-SC QPSK Demap -> Gold-31 -> 64-State
 *   Viterbi -> exact 4 ADPCM bytes in RX FIFO), stores/deduplicates each frame
 *   through `wb_sf_router`, and forwards it live over 2.4 GHz Connectionless
 *   BLE Audio BIS (Ch 12, AA 0x71764129, whitened + CRC-24) to Node Y!
 * ============================================================================ */
#include "soc_regs.h"

#define XOVER_L2B_GW_MAGIC 0x600D2B02UL

static volatile uint32_t g_rx_pkts = 0;

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD20000UL | (code & 0xFFFFUL);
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

int main(void) {
    dbg_puts("[NODE-G BRIDGE LTE->BLE] Cross-Radio Gateway Active (Band 28 LTE -> Ch 12 BLE BIS)...\n");

    if (USIM_STATUS & 0x10UL) fail(0x0201);
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0001UL;

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Configure Store-and-Forward DTN Cross-Radio Bridge Queue */
    SF_NODE_CFG = 0x0010UL | (0x00A1UL << 8);
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD | SF_CTRL_CLR_STORE | SF_CTRL_CLR_SEEN;
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD;

    /* Configure BLE Audio BIS Broadcaster on Ch 12 */
    BLE_CH_CFG     = (2UL << 8) | 12UL;
    BLE_ACCESS_ADR = 0x71764129UL;
    BLE_CRC_INIT   = 0x00334455UL;

    /* Configure LTE-M 6-PRB D2D Receiver on Band 28 (matching Node X seed) */
    LTE_PMU_CTRL      = 0x00FCUL;
    LTE_IRQ_MASK      = 0x001FUL;
    LTE_IRQ_STATUS    = 0x1FUL;
    LTE_CELL_ID       = 0x0142UL;
    LTE_SCRAM_SEED_LO = 0xA0D1UL;
    LTE_SCRAM_SEED_HI = 0x0002UL;
    LTE_RF_BAND_CTRL  = LTE_BAND_28;
    LTE_DFE_CTRL      = 0x0003UL;
    LTE_CTRL          = LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL | 0x0024UL; /* 6PRB|D2D|QPSK|rx_en */

    for (uint32_t f = 0; f < 4; f++) {
        /* 1. Wait for Viterbi-decoded LTE OFDM audio burst from Node X */
        uint32_t t = 0;
        while (g_rx_pkts <= f) { if (++t > 60000UL) fail(0x0210UL | f); }

        uint8_t adpcm4[4];
        for (int i = 0; i < 4; i++) adpcm4[i] = (uint8_t)(LTE_RX_FIFO_DATA & 0xFFUL);

        /* 2. Commit frame through Store-and-Forward DTN cross-radio router */
        uint8_t sf_pkt[32];
        for (int i = 0; i < 32; i++) sf_pkt[i] = 0;
        sf_pkt[0] = 'M'; sf_pkt[1] = 'S'; sf_pkt[2] = 0x01; sf_pkt[3] = (uint8_t)(f + 1);
        sf_pkt[4] = 0xFF; sf_pkt[5] = (uint8_t)((SF_FLAG_FWD_BLE << 4) | 2U);
        sf_pkt[6] = 0xA1; sf_pkt[7] = 0x04;
        for (int i = 0; i < 4; i++) sf_pkt[8 + i] = adpcm4[i];

        SF_IN_IDX = 0UL;
        for (int i = 0; i < 32; i++) SF_IN_DATA = sf_pkt[i];
        SF_CMD = SF_CMD_COMMIT;
        t = 0;
        while (SF_STATUS & (1UL << 24)) { if (++t > 1000UL) fail(0x0220UL | f); }

        /* Pop decremented packet from DTN bridge queue */
        SF_CMD = SF_CMD_POP_FWD;
        t = 0;
        while (SF_STATUS & (1UL << 24)) { if (++t > 1000UL) fail(0x0230UL | f); }
        SF_OUT_IDX = 8UL;
        uint8_t fwd_adpcm[4];
        for (int i = 0; i < 4; i++) fwd_adpcm[i] = (uint8_t)(SF_OUT_DATA & 0xFFUL);

        /* 3. Forward exact 4 ADPCM bytes over 2.4 GHz BLE Audio BIS (Ch 12) to Node Y! */
        BLE_TX_LEN  = 6UL;
        BLE_BUF_IDX = 0UL;
        BLE_TX_BUF_DAT = (uint32_t)'X';
        BLE_TX_BUF_DAT = f;
        for (int i = 0; i < 4; i++) BLE_TX_BUF_DAT = (uint32_t)fwd_adpcm[i];

        BLE_STATUS = 0x02UL;
        BLE_CTRL   = BLE_CTRL_TX_START | BLE_CTRL_AUD_BIS | BLE_CTRL_WHITEN;
        t = 0;
        while ((BLE_STATUS & 0x02UL) == 0UL) { if (++t > 20000UL) fail(0x0240UL | f); }

        GPIO_DATA_OUT = (1UL << (f + 1UL)) | 1UL;
    }

    dbg_puts("[NODE-G BRIDGE LTE->BLE] Bridged All 4 Voice Frames (LTE OFDM -> DTN -> BLE BIS)!\n");
    DEBUG_RESULT = XOVER_L2B_GW_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
