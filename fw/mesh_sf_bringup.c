/* ============================================================================
 * File:    mesh_sf_bringup.c
 * Project: Lumina-IoT-130 (Off-Grid Store-and-Forward DTN & SIM-less Bring-Up)
 * Description:
 *   Bare-metal RV32I firmware demonstrating autonomous off-grid operation
 *   with ZERO Nano-SIM (`sim_det == 0`), ZERO LTE base station, and ZERO BLE
 *   central host:
 *     Stage 1: SIM-less Node Bring-Up over BLE Beacon (magic="BU" 0x4255)
 *              Auto-provisions Node ID=0x42, Group=0x77, Band=28, enables LTE D2D
 *              and relays the bring-up frame (TTL 3->2) to downstream nodes.
 *     Stage 2: BLE RX -> Store -> Dup-Drop -> Forward to BOTH BLE & LTE D2D
 *              Receives off-grid SOS message ("SOS:OFFGRID", TTL=3) over BLE,
 *              proves hardware Seen-Cache drops duplicate retransmission, then
 *              forwards with TTL=2 over BOTH LTE D2D Sidelink & BLE Beacon!
 *     Stage 3: LTE D2D RX -> Store -> Cross-Radio Forward to BLE Beacon
 *              Stores incoming LTE D2D telemetry ("M2M:TEMP=24C", TTL=2),
 *              decrements TTL (2->1), and forwards over BLE Beacon TX; also
 *              verifies TTL=1 leaf message is kept locally and NOT forwarded.
 * ============================================================================ */
#include <stdint.h>
#include "soc_regs.h"

static volatile uint32_t g_irq_sf  = 0;
static volatile uint32_t g_irq_lte = 0;

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(uint8_t)(*s++);
}

static void fail_code(uint32_t code, const char *msg) {
    dbg_puts("[MESH FAIL] ");
    dbg_puts(msg);
    dbg_puts("\n");
    DEBUG_RESULT = 0xBAD10000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("ecall"); }
}

static inline void cpu_enable_irqs(void) {
    uint32_t mie_bit     = (1UL << 11);
    uint32_t mstatus_mie = (1UL << 3);
    __asm__ volatile ("csrs mie, %0" :: "r"(mie_bit));
    __asm__ volatile ("csrs mstatus, %0" :: "r"(mstatus_mie));
}

void soc_irq_handler(void) {
    uint32_t active = INTC_ACTIVE;
    if (active & IRQ_BIT_SF) {
        g_irq_sf++;
        INTC_ACK = IRQ_BIT_SF;
    }
    if (active & IRQ_BIT_LTE) {
        g_irq_lte++;
        LTE_IRQ_STATUS = 0x1FUL;
        INTC_ACK = IRQ_BIT_LTE;
    }
}

static void sf_wait_idle(void) {
    uint32_t t = 500;
    while ((SF_STATUS & (1UL << 24)) && --t) { }
    if (t == 0) fail_code(0x01, "SF router busy timeout");
}

static void ble_rx_wait_pkt(void) {
    uint32_t t = 30000;
    while (!(BLE_STATUS & 0x08UL) && --t) { }
    if (t == 0) fail_code(0x02, "BLE passive scan RX timeout");
    if (!(BLE_STATUS & 0x10UL)) fail_code(0x03, "BLE RX CRC-24 error");
}

static void ble_tx_frame32(const uint8_t *buf, uint32_t len) {
    BLE_TX_LEN  = len;
    BLE_BUF_IDX = 0UL;
    for (uint32_t i = 0; i < len; i++) BLE_TX_BUF_DAT = buf[i];
    BLE_STATUS = 0x02UL; /* Clear tx_done */
    /* Strictly non-connectable ADV_NONCONN_IND on Ch 37, whitened, no loopback */
    BLE_CTRL = BLE_CTRL_TX_START | BLE_CTRL_RX_SCAN | BLE_CTRL_TX_RAND | BLE_CTRL_WHITEN;
    uint32_t t = 15000;
    while (!(BLE_STATUS & 0x02UL) && --t) { }
    if (t == 0) fail_code(0x04, "BLE forward TX timeout");
}

static void lte_d2d_tx_frame(const uint8_t *buf, uint32_t len) {
    LTE_IRQ_STATUS = 0x1FUL;
    LTE_TX_LEN     = len;
    for (uint32_t i = 0; i < len; i++) LTE_TX_FIFO_DATA = buf[i];
    uint32_t prev = g_irq_lte;
    /* Trigger LTE D2D Sidelink TX burst (no eNodeB, no Nano-SIM) */
    LTE_CTRL = LTE_CTRL_D2D_SL | 0x0022UL; /* D2D + QPSK + tx_start */
    uint32_t t = 15000;
    while (g_irq_lte == prev && --t) { }
    if (t == 0) fail_code(0x05, "LTE D2D TX burst timeout");
}

static void sf_ingest_from_ble_rx(uint32_t len) {
    BLE_BUF_IDX = 0UL;
    SF_IN_IDX   = 0UL;
    for (uint32_t i = 0; i < 32; i++) {
        uint8_t b = (i < len) ? (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL) : 0;
        SF_IN_DATA = b;
    }
    BLE_STATUS = 0x08UL; /* Clear rx_pkt_valid */
    SF_CMD     = SF_CMD_COMMIT;
    sf_wait_idle();
}

int main(void) {
    uint8_t fwd_buf[32];

    dbg_puts("\n=== Lumina-IoT-130 Off-Grid Store-and-Forward & SIM-less Bring-Up ===\n");

    /* Confirm we are genuinely SIM-less (no Nano-SIM card inserted) */
    if (USIM_STATUS & 0x10UL)
        fail_code(0x10, "Expected SIM-less operation (sim_det=0)");

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_SF | IRQ_BIT_LTE;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Force LTE baseband active (no eNodeB NPSS required in D2D mode) */
    LTE_PMU_CTRL = 0x00FCUL;
    LTE_IRQ_MASK = 0x1FUL;

    /* Enable Store-and-Forward Router with SIM-less bring-up enabled */
    SF_CTRL = SF_CTRL_EN | SF_CTRL_AUTO_FWD | SF_CTRL_SIMLESS_BU | SF_CTRL_IRQ_EN;

    /* Start Passive BLE Scanner on Ch 37 (no host, non-connectable) */
    BLE_CH_CFG     = (2UL << 8) | 37UL;
    BLE_ACCESS_ADR = 0x8E89BED6UL;
    BLE_CRC_INIT   = 0x555555UL;
    BLE_STATUS     = 0x0AUL;
    BLE_CTRL       = BLE_CTRL_RX_SCAN | BLE_CTRL_WHITEN;

    /* Signal TB (via GPIO[0]=1) that unprovisioned node is scanning for Bring-Up */
    GPIO_DIR      = 0x000FUL;
    GPIO_DATA_OUT = 0x0001UL;

    /* ------------------------------------------------------------------
     * STAGE 1: SIM-less Node Bring-Up via BLE Beacon (No SIM / No eNodeB)
     * ------------------------------------------------------------------ */
    ble_rx_wait_pkt();
    uint32_t rx_len = (BLE_STATUS >> 8) & 0x3FUL;
    sf_ingest_from_ble_rx(rx_len);

    uint32_t node_cfg = SF_NODE_CFG;
    if (!(node_cfg & (1UL << 16)))
        fail_code(0x20, "Hardware SIM-less auto-provisioning failed");
    if ((node_cfg & 0xFFUL) != 0x42UL || ((node_cfg >> 8) & 0xFFUL) != 0x77UL)
        fail_code(0x21, "Provisioned Node ID/Group mismatch");

    /* Pop stored Bring-Up frame (TTL decremented 3 -> 2) & apply RF band */
    SF_CMD = SF_CMD_POP_FWD;
    sf_wait_idle();
    uint32_t meta = SF_OUT_META;
    if (!(meta & (1UL << 19)) || (meta & 0xFUL) != 2UL)
        fail_code(0x22, "Bring-Up egress metadata/TTL-1 invalid");

    SF_OUT_IDX = 0UL;
    for (int i = 0; i < 32; i++) fwd_buf[i] = (uint8_t)(SF_OUT_DATA & 0xFFUL);

    /* Configure LTE D2D Sidelink using provisioned Band (byte 10 = Band 28) & Group */
    LTE_RF_BAND_CTRL  = (uint32_t)fwd_buf[10] | (1UL << 5);
    LTE_SCRAM_SEED_LO = (uint32_t)fwd_buf[9];
    LTE_CTRL          = LTE_CTRL_D2D_SL | 0x0020UL;

    /* Forward Bring-Up beacon (TTL=2) over BLE & LTE D2D to bootstrap next hop */
    if (meta & (1UL << 17)) ble_tx_frame32(fwd_buf, 16);
    if (meta & (1UL << 16)) lte_d2d_tx_frame(fwd_buf, 12);
    dbg_puts("[PASS] Stage 1: SIM-less Node Auto-Provisioned (ID=0x42, Grp=0x77, B28 D2D) & Relayed\n");

    /* ------------------------------------------------------------------
     * STAGE 2: BLE RX -> Store -> Duplicate Suppression -> Forward (LTE+BLE)
     * ------------------------------------------------------------------ */
    GPIO_DATA_OUT = 0x0002UL; /* Ask TB peer to send Off-Grid SOS + Duplicate */

    /* Receive original message (TTL=3) */
    ble_rx_wait_pkt();
    sf_ingest_from_ble_rx((BLE_STATUS >> 8) & 0x3FUL);
    if ((SF_STATUS & 0xFUL) != 1UL)
        fail_code(0x30, "Original SOS message not stored");

    /* Receive duplicate retransmission of same (src=0x11, seq=0x01) -> MUST DROP */
    GPIO_DATA_OUT = 0x0003UL;
    ble_rx_wait_pkt();
    sf_ingest_from_ble_rx((BLE_STATUS >> 8) & 0x3FUL);
    if (!(SF_STATUS & (1UL << 6)) || (((SF_STATUS >> 8) & 0xFFUL) != 1UL))
        fail_code(0x31, "Duplicate message not dropped by Seen-Cache");

    /* Pop stored SOS message -> verify TTL 3->2 & forward on BOTH LTE D2D & BLE */
    SF_CMD = SF_CMD_POP_FWD;
    sf_wait_idle();
    meta = SF_OUT_META;
    if ((meta & 0xFUL) != 2UL || !(meta & (1UL << 16)) || !(meta & (1UL << 17)))
        fail_code(0x32, "SOS forward flags/TTL mismatch");
    SF_OUT_IDX = 0UL;
    for (int i = 0; i < 32; i++) fwd_buf[i] = (uint8_t)(SF_OUT_DATA & 0xFFUL);
    if (fwd_buf[5] != (uint8_t)((0xB << 4) | 2)) /* flags=0xB (urgent|ble|lte), ttl=2 */
        fail_code(0x33, "SOS decremented TTL byte mismatch");

    ble_tx_frame32(fwd_buf, 20);
    lte_d2d_tx_frame(fwd_buf, 16);
    dbg_puts("[PASS] Stage 2: BLE RX -> Store -> Dup-Drop -> Forwarded to LTE D2D & BLE (TTL 3->2)\n");

    /* ------------------------------------------------------------------
     * STAGE 3: LTE D2D RX -> Store -> Cross-Radio Forward to BLE + TTL=1 Drop
     * ------------------------------------------------------------------ */
    /* Simulate decoded LTE D2D Sidelink frame arriving from remote machine (TTL=2) */
    static const uint8_t lte_rx_msg[20] = {
        0x4D, 0x53,       /* Magic "MS" */
        0x99, 0x05,       /* src=0x99, seq=0x05 */
        0xFF,             /* dst=0xFF (broadcast) */
        0x22,             /* flags=0x2 (fwd_ble only), ttl=2 */
        0x2C,             /* rx_radio=1 (LTE), len=12 */
        0x77,             /* mesh group 0x77 */
        'M','2','M',':','T','E','M','P','=','2','4','C'
    };
    SF_IN_IDX = 0UL;
    for (int i = 0; i < 32; i++) SF_IN_DATA = (i < 20) ? lte_rx_msg[i] : 0;
    SF_CMD = SF_CMD_COMMIT;
    sf_wait_idle();

    /* Also store a TTL=1 leaf message addressed to us (0x42) -> must NOT forward */
    static const uint8_t leaf_msg[12] = {
        0x4D, 0x53, 0x88, 0x09, 0x42, 0x31, /* dst=0x42, flags=fwd_ble|lte, ttl=1 */
        0x24, 0x77, 'P','I','N','G'
    };
    SF_IN_IDX = 0UL;
    for (int i = 0; i < 32; i++) SF_IN_DATA = (i < 12) ? leaf_msg[i] : 0;
    SF_CMD = SF_CMD_COMMIT;
    sf_wait_idle();

    /* Pop 1st (LTE D2D msg): TTL 2->1, should_fwd_ble=1, should_fwd_lte=0 -> relay to BLE */
    SF_CMD = SF_CMD_POP_FWD;
    sf_wait_idle();
    meta = SF_OUT_META;
    if ((meta & 0xFUL) != 1UL || !(meta & (1UL << 17)) || (meta & (1UL << 16)))
        fail_code(0x40, "LTE->BLE cross-radio forward metadata mismatch");
    SF_OUT_IDX = 0UL;
    for (int i = 0; i < 32; i++) fwd_buf[i] = (uint8_t)(SF_OUT_DATA & 0xFFUL);
    ble_tx_frame32(fwd_buf, 20);

    /* Pop 2nd (TTL=1 leaf msg): is_for_me=1, should_fwd_ble=0, should_fwd_lte=0 */
    SF_CMD = SF_CMD_POP_FWD;
    sf_wait_idle();
    meta = SF_OUT_META;
    if (!(meta & (1UL << 18)) || (meta & (3UL << 16)) || ((meta & 0xFUL) != 0UL))
        fail_code(0x41, "TTL=1 leaf message erroneously flagged for forwarding");

    dbg_puts("[PASS] Stage 3: LTE D2D -> Store -> BLE Forward (TTL 2->1) & TTL=1 Leaf Termination\n");
    dbg_puts("=== ALL OFF-GRID STORE-AND-FORWARD & SIM-LESS BRING-UP TESTS PASSED! ===\n");
    DEBUG_RESULT = 0x600D5F01UL;
    return 0;
}
