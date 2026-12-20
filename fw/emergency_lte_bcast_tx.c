/* ============================================================================
 * File:    emergency_lte_bcast_tx.c
 * Project: Lumina-IoT-130 (Standalone Off-Grid 4G/5G LTE-IoT + BLE SoC ASIC)
 * Role:    CHIP A — Central Emergency LTE Broadcast Station (Zero Cell Tower / Zero SIM)
 * Description:
 *   Boilerplate firmware demonstrating Lumina-IoT-130 operating as a standalone
 *   emergency central LTE broadcast station during severe weather / grid-down
 *   conditions when commercial cellular networks and SIM infrastructure are down:
 *     1. Verifies SIM-less operation (`sim_det_i == 0`), tunes to long-range
 *        weather-penetrating 700 MHz Band 28 (`LTE_BAND_28`).
 *     2. Authenticates/encrypts an Emergency Severe-Weather Alert payload via
 *        hardware FIPS-197 AES-128.
 *     3. Streams 2 consecutive off-grid LTE-M 6-PRB D2D Sidelink broadcast
 *        bursts via DMA Ch1 -> Hardware CRC + TBCC K=7 + Gold-31 + QPSK +
 *        128-pt IFFT + Cyclic Prefix -> 10-bit DAC I/Q over the air to Chip B!
 *     4. Logs broadcast status on UART0 debug console and asserts GPS/status LED.
 * ============================================================================ */
#include "soc_regs.h"

#define LTE_TX_PASS_MAGIC 0x600D17E1UL

static volatile uint32_t g_irq_lte = 0;
static volatile uint32_t g_irq_dma = 0;

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD90000UL | (code & 0xFFFFUL);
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
    }
    if (active & IRQ_BIT_DMA) {
        g_irq_dma++;
        INTC_ACK = IRQ_BIT_DMA;
    }
    uint32_t rem = active & ~(IRQ_BIT_LTE | IRQ_BIT_DMA);
    if (rem) INTC_ACK = rem;
}

static void broadcast_lte_d2d_burst(const uint8_t *payload, uint32_t len, uint32_t err_base) {
    static uint8_t tx_buf[16];
    for (uint32_t i = 0; i < len && i < 16; i++) tx_buf[i] = payload[i];

    LTE_IRQ_STATUS = 0x1FUL;
    LTE_TX_LEN     = len;

    /* Stream alert bytes into LTE TX FIFO using DMA Ch1 */
    uint32_t prev_dma = g_irq_dma;
    DMA_CH1_SRC  = (uint32_t)(uintptr_t)tx_buf;
    DMA_CH1_DST  = LTE_TX_FIFO_ADDR;
    DMA_CH1_LEN  = len;
    DMA_CH1_CTRL = DMA_CTRL_START | DMA_CTRL_SRC_INC | DMA_CTRL_IRQ_EN;

    uint32_t t = 0;
    while (g_irq_dma == prev_dma) { if (++t > 10000UL) fail(err_base); }

    /* Trigger Off-Grid LTE-M 6-PRB D2D Sidelink OFDM Broadcast Burst */
    uint32_t prev_lte = g_irq_lte;
    LTE_CTRL = LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL | 0x0022UL; /* 6PRB|D2D|QPSK|tx_start */

    t = 0;
    while (g_irq_lte == prev_lte) { if (++t > 20000UL) fail(err_base + 1UL); }
}

int main(void) {
    dbg_puts("[CHIP-A LTE BCAST TX] Starting Off-Grid Emergency Central Broadcast (Band 28, No SIM)...\n");

    /* Confirm standalone SIM-less operation */
    if (USIM_STATUS & 0x10UL) fail(0x0101);

    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0001UL; /* LED0: Central Broadcaster Active */

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE | IRQ_BIT_DMA;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Wake LTE baseband & tune to 700 MHz Band 28 (severe-weather long-range band) */
    LTE_PMU_CTRL      = 0x00FCUL;
    LTE_IRQ_MASK      = 0x001FUL;
    LTE_CELL_ID       = 0x0199UL; /* Emergency Cell ID 409 */
    LTE_SCRAM_SEED_LO = 0x5758UL; /* "WX" weather emergency scrambling seed */
    LTE_SCRAM_SEED_HI = 0x0001UL;
    LTE_RF_BAND_CTRL  = LTE_BAND_28 | (1UL << 5); /* Band 28 + TX antenna path */

    /* Brief startup dwell so field receivers (Chip B) have finished boot & entered RX */
    for (volatile int d = 0; d < 400; d++) { }

    /* Authenticate/Encrypt Emergency Weather Alert Payload with FIPS-197 AES-128 */
    AES_KEY0 = 0x5758454DUL; /* "WXEM" emergency shared broadcast key */
    AES_KEY1 = 0x45524732UL; /* "ERG2" */
    AES_KEY2 = 0x30323621UL; /* "026!" */
    AES_KEY3 = 0x1305BEEFUL;
    AES_DIN0 = 0x53544F52UL; /* "STOR" */
    AES_DIN1 = 0x4D5F5758UL; /* "M_WX" */
    AES_DIN2 = 0x53484C54UL; /* "SHLT" */
    AES_DIN3 = 0x25031215UL; /* Shelter coords 25.03N, 121.5E */
    AES_CTRL = 1UL;
    uint32_t t = 0;
    while ((AES_STATUS & 2UL) == 0UL) { if (++t > 5000UL) fail(0x0102); }

    uint8_t burst1[8];
    uint32_t c0 = AES_DOUT0, c1 = AES_DOUT1;
    burst1[0] = (uint8_t)(c0 >> 24); burst1[1] = (uint8_t)(c0 >> 16);
    burst1[2] = (uint8_t)(c0 >> 8);  burst1[3] = (uint8_t)(c0);
    burst1[4] = (uint8_t)(c1 >> 24); burst1[5] = (uint8_t)(c1 >> 16);
    burst1[6] = (uint8_t)(c1 >> 8);  burst1[7] = (uint8_t)(c1);

    /* Broadcast Burst #1: AES-Authenticated Emergency Weather Alert Header */
    broadcast_lte_d2d_burst(burst1, 8UL, 0x0110UL);
    GPIO_DATA_OUT = 0x0003UL;
    dbg_puts("[CHIP-A LTE BCAST TX] Broadcast Burst #1 (AES-128 Emergency Alert) Sent Over Air!\n");

    /* Inter-burst gap so receiver processes Burst #1 & re-arms FFT for Burst #2 */
    for (volatile int d = 0; d < 1200; d++) { }

    /* Broadcast Burst #2: Plaintext Emergency Beacon / Shelter Telemetry */
    static const uint8_t burst2[8] = { 'S', 'O', 'S', '!', 'B', '2', '8', 0x55 };
    broadcast_lte_d2d_burst(burst2, 8UL, 0x0120UL);
    GPIO_DATA_OUT = 0x0007UL;
    dbg_puts("[CHIP-A LTE BCAST TX] Broadcast Burst #2 ('SOS!B28') Sent Over Air!\n");

    DEBUG_RESULT = LTE_TX_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
