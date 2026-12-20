/* ============================================================================
 * File:    pseudo_host_lte_ble_test.c
 * Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
 * Description:
 *   Bare-metal RV32I C program verifying dual-radio Pseudo-Hosting:
 *     Stage 1 — LTE Pseudo-Basestation (eNodeB / Local Private Cell):
 *       - Configures Lumina-IoT-130 as a Band-12 LTE-M (6-PRB) Pseudo-eNodeB
 *         (`CELL_ID=0x0123`, `LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL`).
 *       - Encrypts MIB/SIB1 + UE Paging frame using FIPS-197 AES-128.
 *       - Streams downlink TB via DMA Ch1 -> LTE TX FIFO -> OFDM I/Q TX burst.
 *       - Measures UE uplink RSSI on `iq_rx_i/q` & transmits RRC-ACK downlink.
 *     Stage 2 — BLE Pseudo-Host (Environmental Sensor Collector & Gateway):
 *       - Scans BLE Ch 37 (`AA=0x8E89BED6`) for an external BLE Temp/Humidity
 *         sensor broadcasting real whitened + CRC-24 ADV_NONCONN_IND beacons.
 *       - Decodes 2 sensor packets (24.5 C / 58% RH and 25.1 C / 60% RH),
 *         validates CRC-24, stores telemetry in `wb_sf_router`.
 *       - Broadcasts a custom BLE Pseudo-Host Time-Sync/ACK beacon + BLE Audio
 *         BIS voice alert (4:1 IMA-ADPCM -> I2S), and relays sensor telemetry
 *         over the LTE Pseudo-Basestation downlink!
 * ============================================================================ */
#include "soc_regs.h"

#define PSEUDO_HOST_PASS_MAGIC 0x600D4B1EUL

static void console_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD70000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

static inline void cpu_enable_irqs(void) {
    uint32_t mie_bit     = (1UL << 11);
    uint32_t mstatus_mie = (1UL << 3);
    __asm__ volatile ("csrs mie, %0" :: "r"(mie_bit));
    __asm__ volatile ("csrs mstatus, %0" :: "r"(mstatus_mie));
}

static volatile uint32_t g_lte_irqs = 0;
static volatile uint32_t g_dma_irqs = 0;

void soc_irq_handler(void) {
    uint32_t active = INTC_ACTIVE;
    if (active & IRQ_BIT_LTE) {
        g_lte_irqs++;
        LTE_IRQ_STATUS = 0x1FUL;
        INTC_ACK = IRQ_BIT_LTE;
    }
    if (active & IRQ_BIT_DMA) {
        g_dma_irqs++;
        INTC_ACK = IRQ_BIT_DMA;
    }
    if (active & ~(IRQ_BIT_LTE | IRQ_BIT_DMA)) {
        INTC_ACK = active & ~(IRQ_BIT_LTE | IRQ_BIT_DMA);
    }
}

static void lte_send_burst(const uint8_t *buf, uint32_t len, uint32_t band, uint32_t err_code) {
    static uint8_t sram_tx[16];
    for (uint32_t i = 0; i < len && i < 16; i++) sram_tx[i] = buf[i];

    LTE_RF_BAND_CTRL = (band & 0x1FUL) | (1UL << 5);
    LTE_IRQ_STATUS   = 0x1FUL;
    LTE_TX_LEN       = len;

    /* Stream payload into LTE TX FIFO via DMA Channel 1 */
    uint32_t prev_dma = g_dma_irqs;
    DMA_CH1_SRC  = (uint32_t)(uintptr_t)sram_tx;
    DMA_CH1_DST  = LTE_TX_FIFO_ADDR;
    DMA_CH1_LEN  = len;
    DMA_CH1_CTRL = DMA_CTRL_START | DMA_CTRL_SRC_INC | DMA_CTRL_IRQ_EN;

    uint32_t t = 0;
    while (g_dma_irqs == prev_dma) { if (++t > 10000UL) fail(err_code); }

    /* Trigger LTE-M 6-PRB Pseudo-Basestation OFDM TX burst */
    uint32_t prev = g_lte_irqs;
    LTE_CTRL = LTE_CTRL_LTEM_6PRB | LTE_CTRL_D2D_SL | 0x0022UL; /* 6prb | d2d | qpsk | tx_start */

    t = 0;
    while (g_lte_irqs == prev) {
        if (++t > 20000UL) fail(err_code + 1UL);
    }
}

static void ble_recv_sensor_pkt(uint8_t *out, uint32_t exp_len, uint32_t gpio_req_bit, uint32_t err_code) {
    BLE_STATUS    = 0x08UL; /* Clear stale rx_pkt_valid */
    BLE_CTRL      = BLE_CTRL_RX_SCAN | BLE_CTRL_WHITEN;
    GPIO_DATA_OUT = gpio_req_bit; /* Trigger external BLE sensor beacon in TB */

    uint32_t t = 0;
    while ((BLE_STATUS & 0x08UL) == 0UL) {
        if (++t > 60000UL) fail(err_code);
    }
    if ((BLE_STATUS & 0x10UL) == 0UL) fail(err_code + 1UL); /* CRC-24 must match */

    uint32_t rx_len = (BLE_STATUS >> 8) & 0x3FUL;
    if (rx_len < exp_len) fail(err_code + 2UL);

    BLE_BUF_IDX = 0UL;
    for (uint32_t i = 0; i < exp_len; i++) {
        out[i] = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
    }
    BLE_STATUS = 0x08UL; /* Clear rx_pkt_valid */
    BLE_CTRL   = BLE_CTRL_WHITEN;
}

int main(void) {
    console_puts("\n=== Lumina-IoT-130 LTE Pseudo-Basestation & BLE Sensor Pseudo-Host ===\n");
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0000UL;

    /* Enable LTE & DMA interrupts */
    LTE_IRQ_MASK   = 0x001FUL;
    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE | IRQ_BIT_DMA;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Wait for LTE PMU to wake baseband */
    LTE_PMU_CTRL = 0x00FCUL;
    uint32_t t = 0;
    while ((LTE_STATUS & 0x7UL) < 4UL) { if (++t > 20000UL) fail(0x0100); }

    /* =========================================================================
     * STAGE 1: LTE Pseudo-Basestation (eNodeB) MIB/SIB1 Broadcast + UE Uplink
     * ========================================================================= */
    LTE_CELL_ID       = 0x0123UL;
    LTE_SCRAM_SEED_LO = 0x1234UL;
    LTE_SCRAM_SEED_HI = 0x00ABUL;
    LTE_DFE_CTRL      = 0x0003UL; /* DCOC + AGC enabled for UE uplink RX */

    /* Encrypt Pseudo-Basestation MIB/SIB1 + Paging Payload via FIPS-197 AES-128 */
    AES_KEY0 = 0x2B7E1516UL; AES_KEY1 = 0x28AED2A6UL;
    AES_KEY2 = 0xABF71588UL; AES_KEY3 = 0x09CF4F3CUL;
    AES_DIN0 = 0x4D494231UL; /* "MIB1" */
    AES_DIN1 = 0x53494231UL; /* "SIB1" */
    AES_DIN2 = 0x0123000CUL; /* Cell 0x0123, Band 12 */
    AES_DIN3 = 0x50414745UL; /* "PAGE" */
    AES_CTRL = 1UL;
    t = 0;
    while ((AES_STATUS & 2UL) == 0UL) { if (++t > 5000UL) fail(0x0101); }

    uint8_t mib_frame[8];
    uint32_t c0 = AES_DOUT0, c1 = AES_DOUT1;
    mib_frame[0] = (uint8_t)(c0 >> 24); mib_frame[1] = (uint8_t)(c0 >> 16);
    mib_frame[2] = (uint8_t)(c0 >> 8);  mib_frame[3] = (uint8_t)(c0);
    mib_frame[4] = (uint8_t)(c1 >> 24); mib_frame[5] = (uint8_t)(c1 >> 16);
    mib_frame[6] = (uint8_t)(c1 >> 8);  mib_frame[7] = (uint8_t)(c1);

    /* Broadcast LTE-M Band-12 Downlink MIB/SIB1 Frame */
    lte_send_burst(mib_frame, 8UL, LTE_BAND_12, 0x0110UL);

    /* Ask TB Simulated LTE UE to transmit an Uplink RACH I/Q burst into iq_rx */
    GPIO_DATA_OUT = 0x0001UL;
    for (volatile int d = 0; d < 120; d++) { }
    uint32_t ue_rssi = LTE_DFE_RSSI & 0xFFFFUL;
    if (ue_rssi == 0UL) fail(0x0120); /* Confirm UE uplink RF energy detected by DFE! */

    /* Transmit LTE Pseudo-Basestation RRC-Connection-Setup ACK Downlink */
    static const uint8_t rrc_ack[8] = { 'R','R','C','A','C','K', 0x01, 0x23 };
    lte_send_burst(rrc_ack, 8UL, LTE_BAND_12, 0x0130UL);

    console_puts("[PASS] Stage 1: LTE Pseudo-Basestation (Band 12 MIB/SIB1, UE UL RSSI, RRC-ACK)\n");

    /* =========================================================================
     * STAGE 2: BLE Pseudo-Host (External BLE Environmental Sensor Collector)
     * ========================================================================= */
    BLE_CH_CFG     = 37UL | (2UL << 8);   /* Ch 37, fast sim bit-rate */
    BLE_ACCESS_ADR = 0x8E89BED6UL;
    BLE_CRC_INIT   = 0x00555555UL;

    /* Configure Store-and-Forward Gateway Queue to log sensor packets */
    SF_NODE_CFG = 0x0001UL | (0x0055UL << 8); /* Host ID = 0x01, Group = 0x55 */
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD | SF_CTRL_CLR_STORE | SF_CTRL_CLR_SEEN;
    SF_CTRL     = SF_CTRL_EN | SF_CTRL_AUTO_FWD;

    /* Receive BLE Sensor Packet #1 (Temp=24.5C=0x00F5, RH=58%=0x3A, Batt=3.62V=0x016A) */
    uint8_t sp1[16];
    ble_recv_sensor_pkt(sp1, 14UL, 0x0002UL, 0x0210UL);
    if (sp1[6] != 'S' || sp1[7] != 'N' || sp1[8] != 0x00 || sp1[9] != 0xF5 ||
        sp1[10] != 58 || sp1[13] != 1) fail(0x0215);

    /* Receive BLE Sensor Packet #2 (Temp=25.1C=0x00FB, RH=60%=0x3C, Batt=3.61V=0x0169) */
    uint8_t sp2[16];
    ble_recv_sensor_pkt(sp2, 14UL, 0x0004UL, 0x0220UL);
    if (sp2[6] != 'S' || sp2[7] != 'N' || sp2[8] != 0x00 || sp2[9] != 0xFB ||
        sp2[10] != 60 || sp2[13] != 2) fail(0x0225);

    /* Log Sensor Packet #2 into Store-and-Forward Gateway Queue (32-byte DTN slot) */
    uint8_t dtn_pkt[32];
    for (int i = 0; i < 32; i++) dtn_pkt[i] = 0;
    dtn_pkt[0] = 'M'; dtn_pkt[1] = 'S'; dtn_pkt[2] = 0x01; dtn_pkt[3] = 0x01;
    dtn_pkt[4] = 0xFF; dtn_pkt[5] = (uint8_t)(((SF_FLAG_FWD_LTE | SF_FLAG_FWD_BLE) << 4) | 2U);
    dtn_pkt[6] = 0x55; dtn_pkt[7] = 0x04;
    dtn_pkt[8] = sp2[8]; dtn_pkt[9] = sp2[9]; dtn_pkt[10] = sp2[10]; dtn_pkt[11] = sp2[13];

    SF_IN_IDX = 0UL;
    for (int i = 0; i < 32; i++) SF_IN_DATA = dtn_pkt[i];
    SF_CMD = SF_CMD_COMMIT;
    t = 0;
    while (SF_STATUS & (1UL << 24)) { if (++t > 1000UL) fail(0x022F); }
    if ((SF_STATUS & 0xFUL) == 0UL) fail(0x0230);

    /* Broadcast BLE Pseudo-Host Sync/ACK Beacon on Ch 37 (non-connectable ADV_NONCONN_IND) */
    static const uint8_t host_bcn[12] = {
        0x10, 0x20, 0x30, 0x40, 0x50, 0x60, /* Host AdvA */
        'H', 'O', 'S', 'T', 0x02, 0xFB      /* Ack Seq=2, TempLo=0xFB */
    };
    BLE_TX_LEN  = 12UL;
    BLE_BUF_IDX = 0UL;
    for (uint32_t i = 0; i < 12; i++) BLE_TX_BUF_DAT = (uint32_t)host_bcn[i];
    BLE_STATUS = 0x02UL; /* Clear tx_done */
    BLE_CTRL   = BLE_CTRL_TX_START | BLE_CTRL_TX_RAND | BLE_CTRL_WHITEN;
    t = 0;
    while ((BLE_STATUS & 0x02UL) == 0UL) { if (++t > 20000UL) fail(0x0240); }

    /* Emit BLE Audio BIS Status Tone (4:1 IMA-ADPCM -> I2S serial audio output) */
    BLE_CTRL       = BLE_CTRL_WHITEN | BLE_CTRL_I2S_EN;
    BLE_AUD_CTRL   = 0x00000003UL; /* Reset ADPCM encoder & decoder */
    BLE_AUD_ENC_IN = 0x00001800UL;
    uint32_t nib   = BLE_AUD_ENC_OUT & 0xFUL;
    BLE_AUD_DEC_IN = nib;
    for (volatile int d = 0; d < 40; d++) { }
    BLE_AUD_DEC_IN = nib ^ 0x5UL;
    for (volatile int d = 0; d < 120; d++) { }

    /* Relay collected BLE Sensor Telemetry over LTE Pseudo-Basestation Downlink (Band 28)! */
    uint8_t lte_relay[8] = { 'B','L','E','S', sp2[8], sp2[9], sp2[10], sp2[13] };
    lte_send_burst(lte_relay, 8UL, LTE_BAND_28, 0x0250UL);

    console_puts("[PASS] Stage 2: BLE Pseudo-Host (2 Sensor Pkts, Host Beacon, BIS Audio & LTE Relay)\n");
    console_puts("=== ALL LTE & BLE PSEUDO-HOSTING TESTS PASSED! ===\n");

    DEBUG_RESULT = PSEUDO_HOST_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
