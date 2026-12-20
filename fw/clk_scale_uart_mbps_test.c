/* ============================================================================
 * File:    clk_scale_uart_mbps_test.c
 * Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
 * Description:
 *   Bare-metal RV32I verification C program testing:
 *     1. Dynamic Glitch-Free Clock Scaling across ALL 9 requested frequencies:
 *        32.768 kHz -> 1 MHz -> 2 MHz -> 4 MHz -> 8 MHz -> 16 MHz ->
 *        32 MHz -> 64 MHz -> 128 MHz (verifying hardware AON_CLK_STAT &
 *        real-time ns period measurement in TB at every step!)
 *     2. Switchable GPS L1 C/A & 1PPS frequency-calibrated period capture at
 *        both 16 MHz (800 cyc / 50 us) and 64 MHz (3200 cyc / 50 us) + OFF.
 *     3. High-Speed Dual UART TX/RX at & above 1 Mbps:
 *        -  1.0 Mbps on UART0 @ 16 MHz  (BAUD=16)
 *        -  2.0 Mbps on UART0 @ 32 MHz  (BAUD=16)
 *        -  4.0 Mbps on UART1 @ 64 MHz  (BAUD=16)
 *        -  8.0 Mbps on UART1 @ 128 MHz (BAUD=16)
 *        - 16.0 Mbps on UART0 @ 128 MHz (BAUD=8)
 * ============================================================================ */
#include "soc_regs.h"

#define CLK_UART_PASS_MAGIC 0x600D1280UL

static void console_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD60000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

void soc_irq_handler(void) {
    uint32_t a = INTC_ACTIVE;
    if (a) INTC_ACK = a;
}

static void switch_clk(uint32_t mode, uint32_t exp_mhz) {
    AON_CLK_CFG = mode;
    uint32_t t = 0;
    while (AON_CLK_STAT & AON_CLK_STAT_BUSY) {
        if (++t > 20000UL) fail(0x0100UL | mode);
    }
    uint32_t st = AON_CLK_STAT;
    if (AON_CLK_STAT_MODE(st) != mode)   fail(0x0110UL | mode);
    if (AON_CLK_STAT_MHZ(st) != exp_mhz) fail(0x0120UL | mode);
}

static void uart0_txrx_test(uint32_t baud_div, const char tx4[4], const char rx4[4], uint32_t err_base) {
    UART0_BAUD    = baud_div;
    UART0_HAM_CFG = UART_HAM_CFG_PACK('\n', 0, 0);
    UART0_CTRL    = UART_CTRL_TX_EN | UART_CTRL_RX_EN;
    UART0_STATUS  = UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR | UART_STAT_MATCH_EVT;

    for (int i = 0; i < 4; i++) {
        while (UART0_STATUS & UART_STAT_TX_FULL) { }
        UART0_DATA = (uint32_t)(uint8_t)tx4[i];
    }

    uint32_t t = 0;
    while ((UART0_STATUS & UART_STAT_MATCH_EVT) == 0UL) {
        if (++t > 40000UL) fail(err_base + 1UL);
    }
    if (UART0_STATUS & (UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR))
        fail(err_base + 2UL);

    for (int i = 0; i < 4; i++) {
        if (UART0_STATUS & UART_STAT_RX_EMPTY) fail(err_base + 3UL);
        if ((UART0_DATA & 0xFFUL) != (uint32_t)(uint8_t)rx4[i]) fail(err_base + 4UL);
    }
}

static void uart1_txrx_test(uint32_t baud_div, const char tx4[4], const char rx4[4], uint32_t err_base) {
    UART1_BAUD    = baud_div;
    UART1_HAM_CFG = UART_HAM_CFG_PACK('\n', 0, 0);
    UART1_CTRL    = UART_CTRL_TX_EN | UART_CTRL_RX_EN;
    UART1_STATUS  = UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR | UART_STAT_MATCH_EVT;

    for (int i = 0; i < 4; i++) {
        while (UART1_STATUS & UART_STAT_TX_FULL) { }
        UART1_DATA = (uint32_t)(uint8_t)tx4[i];
    }

    uint32_t t = 0;
    while ((UART1_STATUS & UART_STAT_MATCH_EVT) == 0UL) {
        if (++t > 40000UL) fail(err_base + 1UL);
    }
    if (UART1_STATUS & (UART_STAT_FRAME_ERR | UART_STAT_OVERRUN | UART_STAT_PARITY_ERR))
        fail(err_base + 2UL);

    for (int i = 0; i < 4; i++) {
        if (UART1_STATUS & UART_STAT_RX_EMPTY) fail(err_base + 3UL);
        if ((UART1_DATA & 0xFFUL) != (uint32_t)(uint8_t)rx4[i]) fail(err_base + 4UL);
    }
}

int main(void) {
    console_puts("\n=== Lumina-IoT-130 Scalable Clocks (32kHz-128MHz), GPS/1PPS & 1-16 Mbps UART ===\n");
    GPIO_DIR      = 0x00FFUL;
    GPIO_DATA_OUT = 0x0000UL;

    /* =========================================================================
     * STAGE 1: Step Through ALL 9 Scalable Frequencies & Signal TB to Measure
     * ========================================================================= */
    static const uint8_t modes[9] = {
        CLK_MODE_32KHZ, CLK_MODE_1MHZ, CLK_MODE_2MHZ, CLK_MODE_4MHZ,
        CLK_MODE_8MHZ,  CLK_MODE_16MHZ, CLK_MODE_32MHZ, CLK_MODE_64MHZ, CLK_MODE_128MHZ
    };
    static const uint8_t mhz_exp[9] = { 0, 1, 2, 4, 8, 16, 32, 64, 128 };

    for (int idx = 0; idx < 9; idx++) {
        switch_clk(modes[idx], mhz_exp[idx]);
        /* Announce active mode to TB on GPIO[3:0] and dwell so TB measures exact period */
        GPIO_DATA_OUT = (uint32_t)modes[idx] | 0x0010UL;
        for (volatile int d = 0; d < 6; d++) { }
        GPIO_DATA_OUT = (uint32_t)modes[idx];
    }
    console_puts("[PASS] Stage 1: All 9 Scalable Clocks (32kHz, 1,2,4,8,16,32,64,128 MHz) Verified\n");

    /* =========================================================================
     * STAGE 2: GPS L1 C/A & 1PPS Period Calibration at 16 MHz & 64 MHz + OFF
     * ========================================================================= */
    switch_clk(CLK_MODE_16MHZ, 16);
    GPS_CORR_CFG = (512UL << 12) | 1023UL;
    GPS_CTRL = GPS_CTRL_PWR_EN | GPS_CTRL_LOOPBACK | GPS_CTRL_CORR_START |
               GPS_CTRL_SV(1) | GPS_CTRL_BIST_SV(1);
    uint32_t t = 0;
    while ((GPS_STATUS & GPS_STAT_CORR_DONE) == 0UL) { if (++t > 20000UL) fail(0x0201); }
    if ((GPS_PRN_SAMPLE & 0x3FFUL) != 0x320UL || (int32_t)GPS_CORR_PROMPT != 1023) fail(0x0202);

    /* Measure 50 us external 1PPS spacing @ 16 MHz -> expect 800 cycles */
    GPS_PPS_EPOCH_SEC = 1000UL;
    GPS_PPS_WIDTH_CFG = 32UL;
    GPS_STATUS        = GPS_STAT_PPS_EVT | GPS_STAT_CORR_DONE;
    GPS_CTRL          = GPS_CTRL_PWR_EN | GPS_CTRL_PPS_EN | GPS_CTRL_PPS_OUT_EN | GPS_CTRL_SV(1);
    GPIO_DATA_OUT     = 0x0020UL; /* Request TB 50 us 1PPS pair #1 */

    t = 0;
    while ((GPS_STATUS & GPS_STAT_PPS_LOCKED) == 0UL) { if (++t > 20000UL) fail(0x0203); }
    uint32_t p16 = GPS_PPS_PERIOD_MEAS;
    if (p16 < 796UL || p16 > 804UL) fail(0x0204);

    /* Now scale up 4x to 64 MHz and measure the SAME 50 us 1PPS spacing -> expect 3200 cycles */
    GPS_CTRL = 0UL; /* Reset 1PPS lock state cleanly while switching clock */
    switch_clk(CLK_MODE_64MHZ, 64);
    GPS_STATUS    = GPS_STAT_PPS_EVT;
    GPS_CTRL      = GPS_CTRL_PWR_EN | GPS_CTRL_PPS_EN | GPS_CTRL_PPS_OUT_EN | GPS_CTRL_SV(1);
    GPIO_DATA_OUT = 0x0040UL; /* Request TB 50 us 1PPS pair #2 */

    t = 0;
    while ((GPS_STATUS & GPS_STAT_PPS_LOCKED) == 0UL) { if (++t > 40000UL) fail(0x0205); }
    uint32_t p64 = GPS_PPS_PERIOD_MEAS;
    if (p64 < 3190UL || p64 > 3210UL) fail(0x0206);

    /* Power GPS completely OFF to conserve energy */
    GPS_CTRL = 0UL;
    if ((GPS_STATUS & (GPS_STAT_PWR_ON | GPS_STAT_CLK_EN)) != 0UL) fail(0x0207);
    console_puts("[PASS] Stage 2: GPS PRN-1 & 1PPS Freq-Scaled Calibration (16MHz=800, 64MHz=3200)\n");

    /* =========================================================================
     * STAGE 3: High-Speed Dual UART at 1, 2, 4, 8, and 16 Mbps!
     * ========================================================================= */
    /* 3a. 1.0 Mbps on UART0 @ 16 MHz (div=16) */
    switch_clk(CLK_MODE_16MHZ, 16);
    GPIO_DATA_OUT = 0x0081UL;
    static const char tx1m[4] = {'1','M','!','\n'}, rx1m[4] = {'O','K','1','\n'};
    uart0_txrx_test(16UL, tx1m, rx1m, 0x0310UL);

    /* 3b. 2.0 Mbps on UART0 @ 32 MHz (div=16) */
    switch_clk(CLK_MODE_32MHZ, 32);
    GPIO_DATA_OUT = 0x0082UL;
    static const char tx2m[4] = {'2','M','!','\n'}, rx2m[4] = {'O','K','2','\n'};
    uart0_txrx_test(16UL, tx2m, rx2m, 0x0320UL);

    /* 3c. 4.0 Mbps on UART1 @ 64 MHz (div=16) */
    switch_clk(CLK_MODE_64MHZ, 64);
    GPIO_DATA_OUT = 0x0083UL;
    static const char tx4m[4] = {'4','M','!','\n'}, rx4m[4] = {'O','K','4','\n'};
    uart1_txrx_test(16UL, tx4m, rx4m, 0x0330UL);

    /* 3d. 8.0 Mbps on UART1 @ 128 MHz (div=16) */
    switch_clk(CLK_MODE_128MHZ, 128);
    GPIO_DATA_OUT = 0x0084UL;
    static const char tx8m[4] = {'8','M','!','\n'}, rx8m[4] = {'O','K','8','\n'};
    uart1_txrx_test(16UL, tx8m, rx8m, 0x0340UL);

    /* 3e. 16.0 Mbps on UART0 @ 128 MHz (div=8) */
    GPIO_DATA_OUT = 0x0085UL;
    static const char tx16[4] = {'H','I','!','\n'}, rx16[4] = {'O','K','F','\n'};
    uart0_txrx_test(8UL, tx16, rx16, 0x0350UL);

    console_puts("[PASS] Stage 3: Dual UART Verified at 1, 2, 4, 8, and 16 Mbps!\n");
    console_puts("=== ALL SCALABLE CLOCK, GPS/1PPS & MULTI-MBPS UART TESTS PASSED! ===\n");

    DEBUG_RESULT = CLK_UART_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
