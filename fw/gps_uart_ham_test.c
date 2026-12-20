/* ============================================================================
 * File:    gps_uart_ham_test.c
 * Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
 * Description:
 *   Bare-metal RV32I verification firmware for:
 *     Stage 1: GPS+1PPS default-OFF power conservation (gps_pwr_en=0, ICG OFF)
 *     Stage 2: GPS ON — IS-GPS-200 L1 C/A PRN-1 (octal 1440) +1023 lock &
 *              PRN-2 Gold-code sidelobe rejection
 *     Stage 3: 1PPS capture (1000-cycle period meas), UTC epoch, AutoSeq8
 *              SSM0 triggered by SSM_EV_GPS_1PPS, GPS-RF-OFF 1PPS Holdover,
 *              and Full GPS+1PPS OFF power-down
 *     Stage 4: UART0 Debug/Bring-Up TX/RX ("DBG:OK\n" <-> "PING\n") + '\n' IRQ
 *     Stage 5: UART1 HAM Radio Remote Control (DCD squelch hold-off, Auto-PTT
 *              lead/tail, KISS/CAT TX 0xC0 "FA14074" 0xC0 & RX 0xC0 "OK" 0xC0)
 * ============================================================================ */
#include "soc_regs.h"

#define GPS_UART_PASS_MAGIC 0x600D6951UL

static void console_puts(const char *s) {
    while (*s) {
        DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
    }
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD50000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

static void ssm_prog(uint32_t ch, uint32_t step, uint32_t op_word, uint32_t imm) {
    SSM_PROG_IDX = ((ch & 7UL) << 2) | (step & 3UL);
    SSM_PROG_OP  = op_word;
    SSM_PROG_IMM = imm & 0xFFFFUL;
}

void soc_irq_handler(void) {
    uint32_t active = INTC_ACTIVE;
    if (active) INTC_ACK = active;
}

static void uart0_putc(uint8_t b) {
    while (UART0_STATUS & UART_STAT_TX_FULL) { }
    UART0_DATA = (uint32_t)b;
}

static void uart1_putc(uint8_t b) {
    while (UART1_STATUS & UART_STAT_TX_FULL) { }
    UART1_DATA = (uint32_t)b;
}

int main(void) {
    console_puts("\n=== Lumina-IoT-130 GPS/1PPS (Switchable) & Dual UART HAM Suite ===\n");

    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0000UL;

    /* =========================================================================
     * STAGE 1: Verify GPS & 1PPS Default COMPLETELY OFF at Reset (Zero Power)
     * ========================================================================= */
    if ((GPS_CTRL & (GPS_CTRL_PWR_EN | GPS_CTRL_PPS_EN)) != 0UL) fail(0x0101);
    if ((GPS_STATUS & (GPS_STAT_PWR_ON | GPS_STAT_CLK_EN)) != 0UL) fail(0x0102);

    /* Let TB observe ~30 cycles of zero GPS clock activity in default-OFF state */
    for (volatile int d = 0; d < 25; d++) { }
    GPIO_DATA_OUT = 0x0001UL; /* Signal TB: Stage 1 default-OFF check done */
    console_puts("[PASS] Stage 1: GPS+1PPS Default OFF (gps_pwr_en=0, ICG Gated)\n");

    /* =========================================================================
     * STAGE 2: Switch GPS ON — IS-GPS-200 L1 C/A PRN-1 Lock & PRN-2 Rejection
     * ========================================================================= */
    GPS_CORR_CFG = (512UL << 12) | 1023UL; /* Full 1023-chip 1 ms C/A epoch, thresh 512 */
    GPS_CTRL = GPS_CTRL_PWR_EN | GPS_CTRL_LOOPBACK | GPS_CTRL_CORR_START |
               GPS_CTRL_SV(1) | GPS_CTRL_BIST_SV(1);

    uint32_t timeout = 0;
    while ((GPS_STATUS & GPS_STAT_CORR_DONE) == 0UL) {
        if (++timeout > 20000UL) fail(0x0201);
    }

    uint32_t prn1_first10 = GPS_PRN_SAMPLE & 0x3FFUL;
    int32_t  prompt_match = (int32_t)GPS_CORR_PROMPT;
    uint32_t st_match     = GPS_STATUS;
    if (prn1_first10 != 0x320UL) fail(0x0202);       /* IS-GPS-200 PRN1 = octal 1440 */
    if (prompt_match != 1023)    fail(0x0203);       /* Exact coherent +1023 peak */
    if ((st_match & GPS_STAT_PRN_LOCK) == 0UL) fail(0x0204);

    /* Cross-correlation rejection test: Local PRN 1 vs BIST TX PRN 2 */
    GPS_STATUS = GPS_STAT_CORR_DONE; /* W1C */
    GPS_CTRL = GPS_CTRL_PWR_EN | GPS_CTRL_LOOPBACK | GPS_CTRL_CORR_START |
               GPS_CTRL_SV(1) | GPS_CTRL_BIST_SV(2);

    timeout = 0;
    while ((GPS_STATUS & GPS_STAT_CORR_DONE) == 0UL) {
        if (++timeout > 20000UL) fail(0x0205);
    }
    int32_t prompt_miss = (int32_t)GPS_CORR_PROMPT;
    if (prompt_miss < 0) prompt_miss = -prompt_miss;
    if (prompt_miss > 65) fail(0x0206);              /* Gold code cross-corr bound <= 65 */
    if ((GPS_STATUS & GPS_STAT_PRN_LOCK) != 0UL) fail(0x0207);

    console_puts("[PASS] Stage 2: GPS ON — IS-GPS-200 PRN-1 (1440, +1023) & PRN-2 Rejected\n");

    /* =========================================================================
     * STAGE 3: Precision 1PPS Capture, AutoSeq8 1PPS Event, Holdover & Full OFF
     * ========================================================================= */
    /* Program SSM0 to wait on SSM_EV_GPS_1PPS (EV 13) and set GPIO_DATA_OUT |= 0x80 */
    ssm_prog(0, 0, SSM_ENCODE_OP(SSM_OP_WAIT_EVT, SSM_EV_GPS_1PPS, 0, 0), 0);
    ssm_prog(0, 1, SSM_ENCODE_OP(SSM_OP_WB_WRITE, 0, SSM_REG_PERIPH, 0x000), 0x0082);
    ssm_prog(0, 2, SSM_ENCODE_OP(SSM_OP_END,      0, 0, 0), 0);
    SSM_LOOP = 0x00UL;
    SSM_EN   = 0x01UL;

    GPS_PPS_EPOCH_SEC  = 1765440000UL;
    GPS_PPS_PERIOD_CFG = 400UL;  /* Used later during holdover */
    GPS_PPS_WIDTH_CFG  = 40UL;
    GPS_STATUS         = GPS_STAT_PPS_EVT | GPS_STAT_CORR_DONE;
    GPS_CTRL           = GPS_CTRL_PWR_EN | GPS_CTRL_PPS_EN | GPS_CTRL_PPS_OUT_EN |
                         GPS_CTRL_IRQ_EN | GPS_CTRL_SV(1);

    /* Notify TB: Ready for 2 external 1PPS pulses spaced 1000 cycles apart */
    GPIO_DATA_OUT = 0x0002UL;

    timeout = 0;
    while ((GPS_STATUS & GPS_STAT_PPS_LOCKED) == 0UL) {
        if (++timeout > 20000UL) fail(0x0301);
    }

    uint32_t meas = GPS_PPS_PERIOD_MEAS;
    if (meas < 998UL || meas > 1002UL) fail(0x0302);
    if (GPS_PPS_EPOCH_SEC != 1765440002UL) fail(0x0303);
    if ((GPIO_DATA_OUT & 0x0080UL) == 0UL) fail(0x0304); /* AutoSeq8 SSM0 fired on 1PPS! */

    /* Switch GPS RF OFF while keeping 1PPS Holdover ON (power-saving holdover mode) */
    GPS_STATUS = GPS_STAT_PPS_EVT;
    GPS_CTRL   = GPS_CTRL_PPS_EN | GPS_CTRL_PPS_OUT_EN | GPS_CTRL_HOLDOVER;
    if ((GPS_STATUS & GPS_STAT_PWR_ON) != 0UL) fail(0x0305); /* RF power MUST be OFF */

    timeout = 0;
    while ((GPS_STATUS & GPS_STAT_PPS_EVT) == 0UL) {
        if (++timeout > 5000UL) fail(0x0306);
    }
    if (GPS_PPS_EPOCH_SEC != 1765440003UL) fail(0x0307);

    /* Switch BOTH GPS RF & 1PPS COMPLETELY OFF (zero dynamic power!) */
    GPS_CTRL = 0UL;
    if ((GPS_STATUS & (GPS_STAT_PWR_ON | GPS_STAT_CLK_EN)) != 0UL) fail(0x0308);
    GPIO_DATA_OUT = 0x0004UL; /* Signal TB: GPS+1PPS now fully OFF (verify clk_gps_g frozen!) */
    for (volatile int d = 0; d < 25; d++) { }

    console_puts("[PASS] Stage 3: 1PPS Capture (1000 cyc), AutoSeq8 Sync, Holdover & Full OFF\n");

    /* =========================================================================
     * STAGE 4: UART0 Debug & Silicon Bring-Up Console TX/RX
     * ========================================================================= */
    UART0_BAUD    = 16UL;
    UART0_HAM_CFG = UART_HAM_CFG_PACK('\n', 0, 0);
    UART0_CTRL    = UART_CTRL_TX_EN | UART_CTRL_RX_EN | UART_CTRL_RX_IRQ_EN | UART_CTRL_MATCH_ONLY;
    UART0_STATUS  = UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR | UART_STAT_MATCH_EVT;

    static const char dbg_msg[7] = { 'D', 'B', 'G', ':', 'O', 'K', '\n' };
    for (int i = 0; i < 7; i++) uart0_putc((uint8_t)dbg_msg[i]);

    /* Wait for TB serial console to reply "PING\n" and trigger '\n' match event */
    timeout = 0;
    while ((UART0_STATUS & UART_STAT_MATCH_EVT) == 0UL) {
        if (++timeout > 20000UL) fail(0x0401);
    }
    if ((UART0_STATUS & (UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR)) != 0UL)
        fail(0x0402);

    static const char exp_ping[5] = { 'P', 'I', 'N', 'G', '\n' };
    for (int i = 0; i < 5; i++) {
        if (UART0_STATUS & UART_STAT_RX_EMPTY) fail(0x0403);
        if ((UART0_DATA & 0xFFUL) != (uint32_t)(uint8_t)exp_ping[i]) fail(0x0404);
    }
    console_puts("[PASS] Stage 4: UART0 Debug Console TX ('DBG:OK') & RX ('PING') Verified\n");

    /* =========================================================================
     * STAGE 5: UART1 HAM Radio Remote Control (DCD Hold-Off + Auto-PTT + KISS/CAT)
     * ========================================================================= */
    UART1_BAUD    = 16UL;
    UART1_HAM_CFG = UART_HAM_CFG_PACK(0xC0UL, 3UL, 3UL); /* KISS FEND 0xC0, PTT lead=3, tail=3 */
    UART1_CTRL    = UART_CTRL_TX_EN | UART_CTRL_RX_EN | UART_CTRL_AUTO_PTT |
                    UART_CTRL_DCD_HOLD | UART_CTRL_RX_IRQ_EN | UART_CTRL_MATCH_ONLY;
    UART1_STATUS  = UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR | UART_STAT_MATCH_EVT;

    /* Queue HAM KISS/CAT frame while TB holds DCD (uart1_cts_i=1) busy! */
    static const uint8_t ham_tx[9] = { 0xC0, 'F', 'A', '1', '4', '0', '7', '4', 0xC0 };
    for (int i = 0; i < 9; i++) uart1_putc(ham_tx[i]);

    /* Verify TX is held off by DCD (channel busy) before signaling TB to clear channel */
    for (volatile int d = 0; d < 10; d++) { }
    if ((UART1_STATUS & UART_STAT_DCD_ACT) == 0UL) fail(0x0501);
    if ((UART1_STATUS & UART_STAT_PTT_ACT) != 0UL) fail(0x0502); /* Must NOT key PTT on busy ch! */

    /* Tell TB: HAM frame queued & DCD hold-off confirmed; TB may now release DCD */
    GPIO_DATA_OUT = 0x0040UL;

    /* Wait for TX + Auto-PTT tail to finish */
    timeout = 0;
    while ((UART1_STATUS & (UART_STAT_TX_BUSY | UART_STAT_PTT_ACT)) != 0UL ||
           (UART1_STATUS & UART_STAT_TX_EMPTY) == 0UL) {
        if (++timeout > 30000UL) fail(0x0503);
    }

    /* Wait for remote HAM radio reply: 0xC0, 'O', 'K', 0xC0 (2nd 0xC0 sets match) */
    timeout = 0;
    while (((UART1_STATUS >> 16) & 0xFUL) < 4UL) {
        if (++timeout > 30000UL) fail(0x0504);
    }
    if ((UART1_STATUS & UART_STAT_MATCH_EVT) == 0UL) fail(0x0505);
    if ((UART1_STATUS & (UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR)) != 0UL)
        fail(0x0506);

    static const uint8_t exp_ham_rx[4] = { 0xC0, 'O', 'K', 0xC0 };
    for (int i = 0; i < 4; i++) {
        if ((UART1_DATA & 0xFFUL) != (uint32_t)exp_ham_rx[i]) fail(0x0507);
    }

    console_puts("[PASS] Stage 5: UART1 HAM Radio Auto-PTT, DCD Hold-Off & KISS/CAT Verified\n");
    console_puts("=== ALL GPS/1PPS & DUAL UART HAM RADIO TESTS PASSED! ===\n");

    DEBUG_RESULT = GPS_UART_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
