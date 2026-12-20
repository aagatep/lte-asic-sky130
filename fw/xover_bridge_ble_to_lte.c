/* ============================================================================
 * File:    xover_bridge_ble_to_lte.c
 * Project: Lumina-IoT-130 (Cross-Over Interoperability Proof: BLE TX -> LTE RX Audio)
 * Role:    NODE G — Standalone Cross-Radio BLE-to-LTE Audio Bridge Gateway
 * Description:
 *   Passively receives 4 connectionless BLE Audio BIS voice frames on Ch 12
 *   from handheld Node X (validates BLE CRC-24 = OK, PDU = 0x00, seq 0..3),
 *   commits each frame through `wb_sf_router` (Store-and-Forward DTN bridge),
 *   and forwards the exact 4-byte ADPCM audio payload over long-range 700 MHz
 *   Band-28 LTE-M 6-PRB D2D OFDM (`K=7 TBCC + Gold-31 + QPSK + 128-pt IFFT`)
 *   to distant LTE Receiver Node Y!
 * ============================================================================ */
#include "soc_regs.h"

static volatile uint32_t g_irq_lte = 0;

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD50000UL | (code & 0xFFFFUL);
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
    dbg_puts("[NODE-G BRIDGE BLE->LTE] Cross-Radio Gateway Active (Ch 12 BLE BIS -> Band 28 LTE)...\n");

    if (USIM_STATUS & 0x10UL) fail(0x0201);
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0001UL;

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Configure Store-and-Forward DTN Cross-Radio Bridge Queue */
    SF_NODE_CFG = 0x0020UL | (0x00B2UL << 8);
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD | SF_CTRL_CLR_STORE | SF_CTRL_CLR_SEEN;
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD;

    /* Configure LTE-M 6-PRB D2D Broadcaster on Band 28 */
    LTE_PMU_CTRL      = 0x00FCUL;
    LTE_IRQ_MASK      = 0x001FUL;
    LTE_CELL_ID       = 0x0188UL;
    LTE_SCRAM_SEED_LO = 0xB21EUL;
    LTE_SCRAM_SEED_HI = 0x0003UL;
    LTE_RF_BAND_CTRL  = LTE_BAND_28 | (1UL << 5);

    /* Configure Passive BLE Audio BIS Scanner on Ch 12 */
    BLE_CH_CFG     = (2UL << 8) | 12UL;
    BLE_ACCESS_ADR = 0x71764129UL;
    BLE_CRC_INIT   = 0x00334455UL;
    BLE_STATUS     = 0x08UL;
    BLE_CTRL       = BLE_CTRL_RX_SCAN | BLE_CTRL_AUD_BIS | BLE_CTRL_WHITEN;

    for (uint32_t f = 0; f < 4; f++) {
        /* 1. Wait for BLE Audio BIS frame from Node X */
        uint32_t t = 0;
        while ((BLE_STATUS & 0x08UL) == 0UL) { if (++t > 60000UL) fail(0x0210UL | f); }

        uint32_t st = BLE_STATUS;
        if ((st & 0x10UL) == 0UL || (((st >> 16) & 0xFFUL) != 0x00UL)) fail(0x0220UL | f);

        BLE_BUF_IDX = 0UL;
        uint8_t m   = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        uint8_t seq = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        if (m != 'B' || seq != (uint8_t)f) fail(0x0230UL | f);

        uint8_t adpcm4[4];
        for (int i = 0; i < 4; i++) adpcm4[i] = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        BLE_STATUS = 0x08UL; /* Re-arm BLE RX immediately */

        /* 2. Pass frame through Store-and-Forward DTN cross-radio router */
        uint8_t sf_pkt[32];
        for (int i = 0; i < 32; i++) sf_pkt[i] = 0;
        sf_pkt[0] = 'M'; sf_pkt[1] = 'S'; sf_pkt[2] = 0x02; sf_pkt[3] = (uint8_t)(f + 1);
        sf_pkt[4] = 0xFF; sf_pkt[5] = (uint8_t)((SF_FLAG_FWD_LTE << 4) | 2U);
        sf_pkt[6] = 0xB2; sf_pkt[7] = 0x04;
        for (int i = 0; i < 4; i++) sf_pkt[8 + i] = adpcm4[i];

        SF_IN_IDX = 0UL;
        for (int i = 0; i < 32; i++) SF_IN_DATA = sf_pkt[i];
        SF_CMD = SF_CMD_COMMIT;
        t = 0;
        while (SF_STATUS & (1UL << 24)) { if (++t > 1000UL) fail(0x0240UL | f); }

        SF_CMD = SF_CMD_POP_FWD;
        t = 0;
        while (SF_STATUS & (1UL << 24)) { if (++t > 1000UL) fail(0x0250UL | f); }
        SF_OUT_IDX = 8UL;

        /* 3. Forward exact 4 ADPCM bytes over long-range Band-28 LTE-M OFDM to Node Y! */
        LTE_IRQ_STATUS = 0x1FUL;
        LTE_TX_LEN     = 4UL;
        for (int i = 0; i < 4; i++) LTE_TX_FIFO_DATA = SF_OUT_DATA & 0xFFUL;

        uint32_t prev = g_irq_lte;
        LTE_CTRL = LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL | 0x0022UL;
        t = 0;
        while (g_irq_lte == prev) { if (++t > 20000UL) fail(0x0260UL | f); }

        GPIO_DATA_OUT = (1UL << (f + 1UL)) | 1UL;
    }

    dbg_puts("[NODE-G BRIDGE BLE->LTE] Bridged All 4 Voice Frames (BLE BIS -> DTN -> LTE OFDM)!\n");
    DEBUG_RESULT = 0x600D3B02UL;
    while (1) { __asm__ volatile ("nop"); }
}
