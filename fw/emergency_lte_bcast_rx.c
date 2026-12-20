/* ============================================================================
 * File:    emergency_lte_bcast_rx.c
 * Project: Lumina-IoT-130 (Standalone Off-Grid 4G/5G LTE-IoT + BLE SoC ASIC)
 * Role:    CHIP B — Standalone Field LTE Emergency Receiver (Zero Tower / Zero SIM)
 * Description:
 *   Boilerplate firmware demonstrating a second independent Lumina-IoT-130 ASIC
 *   deployed in the field with NO SIM card and NO cellular base station,
 *   receiving severe-weather emergency LTE D2D broadcasts directly from Chip A:
 *     1. Tunes to Band 28 (700 MHz), enables Zero-IF DFE (DCOC + AGC + RSSI)
 *        and off-grid LTE-M 6-PRB D2D Sidelink RX (`LTE_CTRL_D2D_SL | rx_en`).
 *     2. Receives 2 consecutive over-the-air OFDM bursts transmitted by Chip A
 *        through a simulated severe-weather RF channel (attenuation + storm noise):
 *        Hardware 128-pt FFT -> 72-SC Demap -> Gold-31 Descramble -> 64-State
 *        Viterbi Decode -> RX FIFO -> `IRQ_BIT_LTE` (`rx_pkt_done`).
 *     3. Confirms live RF signal energy (`LTE_DFE_RSSI > 0`), reads decoded
 *        bytes from `LTE_RX_FIFO_DATA`, commits the alert into `wb_sf_router`
 *        (for further mesh store-and-forward relay), prints status on UART0,
 *        and asserts the emergency buzzer/LED GPIO!
 * ============================================================================ */
#include "soc_regs.h"

#define LTE_RX_PASS_MAGIC 0x600D17E2UL

static volatile uint32_t g_rx_pkts = 0;

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBADA0000UL | (code & 0xFFFFUL);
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
        uint32_t st = LTE_IRQ_STATUS;
        if (st & 0x02UL) { /* evt_rx_pkt */
            g_rx_pkts++;
        }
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
    dbg_puts("[CHIP-B LTE BCAST RX] Booting Standalone Field Emergency Receiver (Band 28, No SIM)...\n");

    /* Confirm standalone SIM-less operation */
    if (USIM_STATUS & 0x10UL) fail(0x0201);

    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0000UL;

    /* Configure UART0 local alert terminal (fast sim baud) */
    UART0_BAUD = 16UL;
    UART0_CTRL = UART_CTRL_TX_EN | UART_CTRL_RX_EN;

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Configure Store-and-Forward DTN router to cache received emergency alerts */
    SF_NODE_CFG = 0x0022UL | (0x0077UL << 8);
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD | SF_CTRL_CLR_STORE | SF_CTRL_CLR_SEEN;
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD;

    /* Tune to Band 28 (700 MHz), matching emergency scrambling seed & D2D RX mode */
    LTE_PMU_CTRL      = 0x00FCUL;
    LTE_IRQ_MASK      = 0x001FUL;
    LTE_IRQ_STATUS    = 0x1FUL;
    LTE_CELL_ID       = 0x0199UL;
    LTE_SCRAM_SEED_LO = 0x5758UL;
    LTE_SCRAM_SEED_HI = 0x0001UL;
    LTE_RF_BAND_CTRL  = LTE_BAND_28; /* Band 28 RX path */
    LTE_DFE_CTRL      = 0x0003UL;    /* Zero-IF DCOC + AGC enabled for stormy RF channel */

    /* Arm Off-Grid LTE-M 6-PRB D2D Sidelink RX (bit 2 = cfg_rx_en, QPSK) */
    LTE_CTRL = LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL | 0x0024UL;

    /* Wait for Emergency Broadcast Burst #1 from Chip A over the air */
    uint32_t t = 0;
    while (g_rx_pkts < 1UL) {
        if (++t > 40000UL) fail(0x0210);
    }
    uint32_t rssi1 = LTE_DFE_RSSI & 0xFFFFUL;
    if (rssi1 == 0UL) fail(0x0211);

    uint8_t rx_b1[4];
    for (int i = 0; i < 4; i++) rx_b1[i] = (uint8_t)(LTE_RX_FIFO_DATA & 0xFFUL);
    GPIO_DATA_OUT = 0x0010UL; /* Emergency Alert Received LED ON */
    dbg_puts("[CHIP-B LTE BCAST RX] Received Burst #1 via 128-pt FFT + 64-State Viterbi (RSSI>0)!\n");

    /* Wait for Emergency Broadcast Burst #2 from Chip A over the air */
    t = 0;
    while (g_rx_pkts < 2UL) {
        if (++t > 50000UL) fail(0x0220);
    }
    uint32_t rssi2 = LTE_DFE_RSSI & 0xFFFFUL;
    if (rssi2 == 0UL) fail(0x0221);

    uint8_t rx_b2[4];
    for (int i = 0; i < 4; i++) rx_b2[i] = (uint8_t)(LTE_RX_FIFO_DATA & 0xFFUL);

    /* Store received emergency broadcast in Store-and-Forward DTN for mesh relay */
    uint8_t sf_slot[32];
    for (int i = 0; i < 32; i++) sf_slot[i] = 0;
    sf_slot[0] = 'M'; sf_slot[1] = 'S'; sf_slot[2] = 0x01; sf_slot[3] = 0x01;
    sf_slot[4] = 0xFF; sf_slot[5] = (uint8_t)(((SF_FLAG_FWD_LTE | SF_FLAG_FWD_BLE) << 4) | 3U);
    sf_slot[6] = 0x77; sf_slot[7] = 0x08;
    for (int i = 0; i < 4; i++) {
        sf_slot[8 + i]  = rx_b1[i];
        sf_slot[12 + i] = rx_b2[i];
    }
    SF_IN_IDX = 0UL;
    for (int i = 0; i < 32; i++) SF_IN_DATA = sf_slot[i];
    SF_CMD = SF_CMD_COMMIT;
    t = 0;
    while (SF_STATUS & (1UL << 24)) { if (++t > 1000UL) fail(0x0230); }
    if ((SF_STATUS & 0xFUL) == 0UL) fail(0x0231);

    /* Output Emergency Alert Notice to Local UART0 Terminal & Assert Alarm GPIO */
    uart0_puts("WX_ALERT_RX!\n");
    while (UART0_STATUS & (UART_STAT_TX_BUSY)) { }

    GPIO_DATA_OUT = 0x00FFUL; /* Full Emergency Alert Output Active */
    dbg_puts("[CHIP-B LTE BCAST RX] Received Burst #2, Cached in DTN Router & Alerted UART0!\n");

    DEBUG_RESULT = LTE_RX_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
