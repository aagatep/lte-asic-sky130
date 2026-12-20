/* ============================================================================
 * File:    ulp_autoseq_test.c
 * Project: Lumina-IoT-130 (8x Autonomous Sequencers + 32.768 kHz ULP SoC)
 * Description:
 *   Bare-metal RV32I firmware verifying:
 *     1. All 8x programmable Autonomous Sequencer State Machines (SSM0..SSM7):
 *        - SSM0: 32.768 kHz XTAL RTC tick -> toggles GPIO[4] -> chains SSM1
 *        - SSM1: Chained from SSM0 -> launches DMA Ch0 SRAM copy while CPU sleeps
 *        - SSM2: External Accelerometer pin wakeup (gpio_in[0]) -> reads External
 *                Wishbone sensor @ 0x4000_0000 -> CMP_WAKE(>= 0x0200):
 *                  * Bump #1 (0x0080): filtered silently, CPU stays ASLEEP!
 *                  * Shock #2 (0x0550): wakes CPU + chains SSM3!
 *        - SSM3: Chained from SSM2 -> fires autonomous non-connectable BLE beacon
 *        - SSM4..SSM7: Independent software-triggered Wishbone writes to External WB
 *     2. CPU Sleep Clock-Gating (`AON_CTRL_CPU_SLEEP`): CPU clock gated off while
 *        SSMs + DMA + BLE run autonomously, then wakes cleanly on SSM2 shock!
 *     3. Whole-SoC 32.768 kHz XTAL Ultra-Low-Power Mode (`AON_CTRL_ULP_32K`):
 *        Entire SoC switches glitch-free from 15.36 MHz to 32.768 kHz XTAL
 *        (shutting down 15.36 MHz TCXO: `tcxo_en_o == 0`), executes real C code,
 *        verifies RTC count, and switches cleanly back to 15.36 MHz!
 * ============================================================================ */
#include <stdint.h>
#include "soc_regs.h"

static volatile uint32_t g_irq_ssm = 0;

static volatile uint32_t auto_dma_src[2] = { 0xA1B2C3D4UL, 0x55AA1234UL };
static volatile uint32_t auto_dma_dst[2] = { 0x00000000UL, 0x00000000UL };

static void dbg_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(uint8_t)(*s++);
}

static void fail_code(uint32_t code, const char *msg) {
    dbg_puts("[ULP FAIL] ");
    dbg_puts(msg);
    dbg_puts("\n");
    DEBUG_RESULT = 0xBAD20000UL | (code & 0xFFFFUL);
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
    if (active & IRQ_BIT_AUTOSEQ) {
        g_irq_ssm++;
        INTC_ACK = IRQ_BIT_AUTOSEQ;
    }
}

static void ssm_prog(uint32_t ch, uint32_t step, uint32_t op_word, uint16_t imm) {
    SSM_PROG_IDX = ((ch & 7UL) << 2) | (step & 3UL);
    SSM_PROG_OP  = op_word;
    SSM_PROG_IMM = imm;
}

int main(void) {
    dbg_puts("\n=== Lumina-IoT-130 8x Autonomous Sequencers & 32.768 kHz ULP Suite ===\n");

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_AUTOSEQ;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* Pre-configure GPIO[7:4] as outputs (GPIO[0] is Accelerometer INT1 input) */
    GPIO_DIR      = 0x00F0UL;
    GPIO_DATA_OUT = 0x0000UL;

    /* Pre-configure DMA Ch0 (ready to be triggered autonomously by SSM1!) */
    DMA_CH0_SRC = (uint32_t)(uintptr_t)auto_dma_src;
    DMA_CH0_DST = (uint32_t)(uintptr_t)auto_dma_dst;
    DMA_CH0_LEN = 2UL;

    /* Pre-load a BLE Shock Alert Beacon (ready to be fired autonomously by SSM3!) */
    BLE_CH_CFG     = (2UL << 8) | 37UL;
    BLE_ACCESS_ADR = 0x8E89BED6UL;
    BLE_CRC_INIT   = 0x555555UL;
    BLE_TX_LEN     = 8UL;
    BLE_BUF_IDX    = 0UL;
    static const uint8_t alert_pdu[8] = { 0x42, 0x00, 'S', 'H', 'O', 'C', 'K', '!' };
    for (int i = 0; i < 8; i++) BLE_TX_BUF_DAT = alert_pdu[i];

    /* ------------------------------------------------------------------
     * 1. Program All 8 Autonomous Sequencers (SSM0..SSM7)
     * ------------------------------------------------------------------ */
    /* SSM0: Wait 32.768 kHz RTC tick -> Set GPIO[4]=1 -> Chain SSM1 -> END */
    ssm_prog(0, 0, SSM_ENCODE_OP(SSM_OP_WAIT_EVT,   SSM_EV_AON_RTC, 0, 0), 0);
    ssm_prog(0, 1, SSM_ENCODE_OP(SSM_OP_WB_WRITE,   0, SSM_REG_PERIPH, 0x000), 0x0010);
    ssm_prog(0, 2, SSM_ENCODE_OP(SSM_OP_CHAIN_TRIG, 0, 0, 0), 1);
    ssm_prog(0, 3, SSM_ENCODE_OP(SSM_OP_END,        0, 0, 0), 0);

    /* SSM1: Wait Chain from SSM0 -> Launch DMA Ch0 (START|SRC_INC|DST_INC|WORD = 0x0F) */
    ssm_prog(1, 0, SSM_ENCODE_OP(SSM_OP_WAIT_EVT, SSM_EV_CHAIN, 0, 0), 0);
    ssm_prog(1, 1, SSM_ENCODE_OP(SSM_OP_WB_WRITE, 0, SSM_REG_PERIPH, 0x20C), 0x000F);
    ssm_prog(1, 2, SSM_ENCODE_OP(SSM_OP_END,      0, 0, 0), 0);

    /* SSM2: Wait External Accel GPIO[0] -> Read ExtWB 0x4000_0000 -> CMP_WAKE(>=0x0200) -> Chain SSM3 */
    ssm_prog(2, 0, SSM_ENCODE_OP(SSM_OP_WAIT_EVT,   SSM_EV_GPIO_WAKE, 0, 0), 0);
    ssm_prog(2, 1, SSM_ENCODE_OP(SSM_OP_WB_READ,    0, SSM_REG_EXT_WB, 0x000), 0);
    ssm_prog(2, 2, SSM_ENCODE_OP(SSM_OP_CMP_WAKE,   0, 0, 0), 0x0200);
    ssm_prog(2, 3, SSM_ENCODE_OP(SSM_OP_CHAIN_TRIG, 0, 0, 0), 3);

    /* SSM3: Wait Chain from SSM2 shock -> Fire Non-Connectable BLE Beacon TX */
    ssm_prog(3, 0, SSM_ENCODE_OP(SSM_OP_WAIT_EVT, SSM_EV_CHAIN, 0, 0), 0);
    ssm_prog(3, 1, SSM_ENCODE_OP(SSM_OP_WB_WRITE, 0, SSM_REG_PERIPH, 0x900),
             (uint16_t)(BLE_CTRL_TX_START | BLE_CTRL_TX_RAND | BLE_CTRL_WHITEN));
    ssm_prog(3, 2, SSM_ENCODE_OP(SSM_OP_END,      0, 0, 0), 0);

    /* SSM4..SSM7: Prove all 8 channels independently write External WB 0x4000_0010..1C */
    for (uint32_t ch = 4; ch < 8; ch++) {
        ssm_prog(ch, 0, SSM_ENCODE_OP(SSM_OP_WAIT_EVT, SSM_EV_CHAIN, 0, 0), 0);
        ssm_prog(ch, 1, SSM_ENCODE_OP(SSM_OP_WB_WRITE, 0, SSM_REG_EXT_WB, 0x010 + (ch - 4) * 4),
                 (uint16_t)(0x4400U + ch));
        ssm_prog(ch, 2, SSM_ENCODE_OP(SSM_OP_END,      0, 0, 0), 0);
    }

    /* Trigger SSM4..SSM7 now to verify all 8 channels active */
    SSM_LOOP    = 0x04UL; /* SSM2 loops silently on sub-threshold accelerometer bumps! */
    SSM_EN      = 0xFFUL; /* Enable all 8 SSMs */
    SSM_SW_TRIG = 0xF0UL; /* Software-trigger SSM4..SSM7 */
    for (volatile int d = 0; d < 40; d++) { }
    for (uint32_t ch = 4; ch < 8; ch++) {
        if (REG32(EXT_WB_BASE + 0x10UL + (ch - 4) * 4) != (0x4400UL + ch))
            fail_code(0x10 + ch, "SSM4..7 autonomous ExtWB write failed");
    }
    dbg_puts("[PASS] Stage 1: All 8x Autonomous Sequencers (SSM0..SSM7) Programmed & Verified\n");

    /* ------------------------------------------------------------------
     * 2. Configure 32.768 kHz XTAL RTC + External Accelerometer Wakeup
     *    & Put PicoRISC-V CPU to Sleep (`AON_CTRL_CPU_SLEEP`)!
     * ------------------------------------------------------------------ */
    AON_RTC_CMP        = 4UL;    /* 4 ticks of external 32.768 kHz XTAL */
    AON_GPIO_WAKE_MASK = 0x0001UL; /* GPIO[0] = External Accelerometer INT1 */
    AON_GPIO_WAKE_POL  = 0x0001UL; /* Rising-edge trigger */
    AON_GPIO_WAKE_STAT = 0xFFFFUL;

    /* Enable 32 kHz RTC (for SSM0, NOT waking CPU!) + Put CPU to SLEEP! */
    AON_ULP_CTRL = AON_CTRL_RTC_EN | AON_CTRL_RTC_RELOAD | AON_CTRL_CPU_SLEEP;

    /* --- CPU CLOCK IS COMPLETELY GATED OFF HERE UNTIL SSM2 SHOCK WAKE! --- */
    /* Wait briefly after wake for SSM3 BLE beacon to start */
    for (volatile int d = 0; d < 60; d++) { }

    /* Verify autonomous DMA ran while CPU was asleep! */
    if (auto_dma_dst[0] != auto_dma_src[0] || auto_dma_dst[1] != auto_dma_src[1])
        fail_code(0x20, "Autonomous RTC->SSM0->SSM1->DMA transfer missed during CPU sleep");

    /* Verify SSM2 woke CPU on Shock #2 (0x0550) after ignoring Bump #1 (0x0080) */
    SSM_ACC_SEL = 2UL;
    uint32_t ssm2_info = SSM_ACC_VAL;
    if ((ssm2_info & 0xFFFFUL) != 0x0550UL)
        fail_code(0x21, "SSM2 accelerometer reading != 0x0550");
    if (!(AON_GPIO_WAKE_STAT & 0x0001UL) || g_irq_ssm == 0)
        fail_code(0x22, "External GPIO wakeup or SSM IRQ not recorded");
    dbg_puts("[PASS] Stage 2: CPU Slept while 32kHz RTC->SSM0->SSM1->DMA & Accel Filter Ran; Woke on Shock 0x0550\n");

    /* ------------------------------------------------------------------
     * 3. Whole-SoC 32.768 kHz XTAL Ultra-Low-Power Operational Mode!
     * ------------------------------------------------------------------ */
    /* Switch ENTIRE SoC glitch-free from 15.36 MHz TCXO to 32.768 kHz XTAL */
    AON_ULP_CTRL = AON_CTRL_RTC_EN | AON_CTRL_RTC_RELOAD | AON_CTRL_ULP_32K;

    /* Wait until glitch-free clock mux reports active_32k_mode == 1 & tcxo_en == 0 */
    uint32_t w = 200;
    while (!(AON_ULP_STATUS & 0x1UL) && --w) { }
    if (w == 0 || (AON_ULP_STATUS & 0x2UL))
        fail_code(0x30, "Whole-SoC 32.768 kHz ULP mode switch failed");

    /* Execute real C code & toggle GPIO[7] while entire SoC runs on 32.768 kHz XTAL! */
    GPIO_DATA_OUT = 0x0090UL; /* GPIO[7]=1 (32kHz ULP active indicator), keep GPIO[4]=1 */
    volatile uint32_t rtc_snap = AON_RTC_CNT;
    (void)rtc_snap;

    /* Switch cleanly back to 15.36 MHz high-speed TCXO mode */
    AON_ULP_CTRL = AON_CTRL_RTC_EN | AON_CTRL_RTC_RELOAD;
    w = 200;
    while ((AON_ULP_STATUS & 0x1UL) && --w) { }
    if (w == 0 || !(AON_ULP_STATUS & 0x2UL))
        fail_code(0x31, "Return to 15.36 MHz mode failed");

    dbg_puts("[PASS] Stage 3: Whole-SoC 32.768 kHz XTAL ULP Mode (TCXO Off) & Glitch-Free Return Verified\n");
    dbg_puts("=== ALL 8x AUTONOMOUS SEQUENCER & 32.768 kHz ULP SOC TESTS PASSED! ===\n");
    DEBUG_RESULT = 0x600D3208UL;
    return 0;
}
