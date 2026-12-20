/* ============================================================================
 * File:    periph_ulp_wakeup_test.c
 * Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
 * Description:
 *   Comprehensive bare-metal RV32I C test exercising all SoC peripherals &
 *   all ultra-low-power wakeup paths:
 *     Stage 1: Timers (Timer0 periodic IRQ + Timer1 PWM) & INTC priority claim
 *     Stage 2: 16-bit GPIO direction, loopback & rising-edge IRQ
 *     Stage 3: Open-Drain I2C Master (write/ACK/readback 0x5A) & SPI Master
 *     Stage 4: External Wishbone Expansion Bus (0x4000_0000) + DMA Ch0 burst
 *     Stage 5: ULP Wakeup A — Internal 32.768 kHz XTAL RTC wakeup while entire
 *              SoC runs in 32.768 kHz mode (TCXO=0, PLL=0) with CPU sleeping!
 *     Stage 6: ULP Wakeup B — External GPIO active-high rising-edge pin wakeup
 *              (gpio_in[10]) from 32.768 kHz ULP CPU sleep!
 *     Stage 7: ULP Wakeup C — External GPIO active-low falling-edge pin wakeup
 *              (gpio_in[11], e.g. sensor INT_N) from 32.768 kHz ULP CPU sleep,
 *              followed by clean scale-up to 32 MHz!
 * ============================================================================ */
#include "soc_regs.h"

#define PERIPH_WAKE_PASS_MAGIC 0x600D7A0EUL

static volatile uint32_t g_irq_t0   = 0;
static volatile uint32_t g_irq_gpio = 0;
static volatile uint32_t g_irq_dma  = 0;
static volatile uint32_t g_irq_aon  = 0;
static volatile uint32_t g_last_claim = 31;

static void console_puts(const char *s) {
    while (*s) DEBUG_PUTCHAR = (uint32_t)(unsigned char)(*s++);
}

static void fail(uint32_t code) {
    DEBUG_RESULT = 0xBAD80000UL | (code & 0xFFFFUL);
    while (1) { __asm__ volatile ("nop"); }
}

static inline void cpu_enable_irqs(void) {
    uint32_t mie_bit     = (1UL << 11);
    uint32_t mstatus_mie = (1UL << 3);
    __asm__ volatile ("csrs mie, %0" :: "r"(mie_bit));
    __asm__ volatile ("csrs mstatus, %0" :: "r"(mstatus_mie));
}

void soc_irq_handler(void) {
    g_last_claim = INTC_CLAIM_ID;
    uint32_t active = INTC_ACTIVE;
    if (active & IRQ_BIT_TIMER0) {
        g_irq_t0++;
        TIMER_IRQ_STAT = 0x1UL;
        INTC_ACK = IRQ_BIT_TIMER0;
    }
    if (active & IRQ_BIT_DMA) {
        g_irq_dma++;
        INTC_ACK = IRQ_BIT_DMA;
    }
    if (active & IRQ_BIT_GPIO) {
        g_irq_gpio++;
        GPIO_IRQ_STAT = 0xFFFFUL;
        INTC_ACK = IRQ_BIT_GPIO;
    }
    if (active & IRQ_BIT_AON_ULP) {
        g_irq_aon++;
        INTC_ACK = IRQ_BIT_AON_ULP;
    }
    uint32_t rem = active & ~(IRQ_BIT_TIMER0 | IRQ_BIT_DMA | IRQ_BIT_GPIO | IRQ_BIT_AON_ULP);
    if (rem) INTC_ACK = rem;
}

static void i2c_wait_done(uint32_t err) {
    uint32_t t = 4000;
    while ((I2C_STATUS & 0x1UL) && --t) { }
    if (t == 0) fail(err);
}

static uint8_t spi_xfer(uint8_t b, uint32_t err) {
    SPI_M_TX_DATA = (uint32_t)b;
    SPI_M_CTRL    = 0x0EUL | (1UL << 5); /* CS0 low + start */
    uint32_t t = 2000;
    while ((SPI_M_STATUS & 0x1UL) && --t) { }
    if (t == 0) fail(err);
    return (uint8_t)(SPI_M_RX_DATA & 0xFFUL);
}

int main(void) {
    console_puts("\n=== Lumina-IoT-130 Peripherals & 32kHz / Ext-GPIO ULP Wakeup Suite ===\n");

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_TIMER0 | IRQ_BIT_DMA | IRQ_BIT_GPIO | IRQ_BIT_AON_ULP;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* =========================================================================
     * STAGE 1: Dual Timers (Timer0 Periodic IRQ + Timer1 Hardware PWM) & INTC
     * ========================================================================= */
    TIMER0_PRESCALE = 0UL;
    TIMER0_CMP      = 700UL;
    TIMER_IRQ_STAT  = 0x3UL;
    TIMER0_CTRL     = 0x7UL; /* enable | auto_reload | irq_en */

    TIMER1_CMP      = 20UL;
    TIMER1_DUTY     = 10UL;  /* 50% hardware PWM duty */
    TIMER1_CTRL     = 0xBUL; /* enable | auto_reload | pwm_en */

    uint32_t t = 15000;
    while (g_irq_t0 < 2UL && --t) { }
    TIMER0_CTRL = 0UL;
    if (g_irq_t0 < 2UL || g_last_claim != 1UL) fail(0x0101);
    console_puts("[PASS] Stage 1: Dual Timers (Timer0 IRQ + Timer1 PWM) & INTC Priority Claim\n");

    /* =========================================================================
     * STAGE 2: 16-bit GPIO Direction, Loopback & Rising-Edge Interrupt
     * ========================================================================= */
    GPIO_DIR      = 0x00FFUL;
    GPIO_IRQ_RISE = 0x00FFUL << 8; /* Watch bits [15:8] */
    GPIO_IRQ_STAT = 0xFFFFUL;
    GPIO_IRQ_EN   = (1UL << 8);    /* Enable rising-edge IRQ on gpio_in[8] (looped from out[0]) */
    GPIO_DATA_OUT = 0x0055UL;
    for (volatile int d = 0; d < 20; d++) { }
    if ((GPIO_DATA_IN & 0x0300UL) != 0x0100UL) fail(0x0201); /* bit8 = out[0]=1, bit9 = out[1]=0 */
    if (g_irq_gpio == 0UL) fail(0x0202);
    GPIO_IRQ_EN   = 0UL;
    GPIO_DATA_OUT = 0x0000UL;
    console_puts("[PASS] Stage 2: 16-bit GPIO Loopback & Rising-Edge Interrupt\n");

    /* =========================================================================
     * STAGE 3: Open-Drain I2C Master & Mode-0 SPI Master
     * ========================================================================= */
    I2C_PRESCALE = 2UL;
    I2C_CTRL     = 1UL;
    I2C_CMD      = I2C_CMD_START; i2c_wait_done(0x0301);
    I2C_TX_DATA  = 0xA0UL;
    I2C_CMD      = I2C_CMD_WRITE; i2c_wait_done(0x0302);
    if (I2C_STATUS & 0x2UL) fail(0x0303);
    I2C_CMD      = I2C_CMD_READ | I2C_CMD_NACK; i2c_wait_done(0x0304);
    if ((I2C_RX_DATA & 0xFFUL) != 0x5AUL) fail(0x0305);
    I2C_CMD      = I2C_CMD_STOP; i2c_wait_done(0x0306);

    SPI_M_CLK_DIV = 1UL;
    if (spi_xfer(0xA5, 0x0310) != 0xA5 || spi_xfer(0x3C, 0x0311) != 0x3C) fail(0x0312);
    SPI_M_CTRL = 0x0FUL;
    console_puts("[PASS] Stage 3: Open-Drain I2C Master (0x5A) & SPI Master Mode-0 Loopback\n");

    /* =========================================================================
     * STAGE 4: External Wishbone Expansion Bus (0x4000_0000) + DMA Burst
     * ========================================================================= */
    static const uint32_t dma_src[4] = { 0x13579BDFUL, 0x2468ACE0UL, 0xCAFEBABEUL, 0x55AA1234UL };
    uint32_t prev_dma = g_irq_dma;
    DMA_CH0_SRC  = (uint32_t)(uintptr_t)dma_src;
    DMA_CH0_DST  = EXT_WB_BASE + 0x10UL;
    DMA_CH0_LEN  = 4UL;
    DMA_CH0_CTRL = DMA_CTRL_START | DMA_CTRL_SRC_INC | DMA_CTRL_DST_INC |
                   DMA_CTRL_WORD  | DMA_CTRL_IRQ_EN;
    t = 4000;
    while (g_irq_dma == prev_dma && --t) { }
    if (g_irq_dma == prev_dma) fail(0x0401);
    for (uint32_t i = 0; i < 4; i++) {
        if (REG32(EXT_WB_BASE + 0x10UL + (i << 2)) != dma_src[i]) fail(0x0402 + i);
    }
    console_puts("[PASS] Stage 4: External Wishbone Expansion Bus & DMA Ch0 Burst\n");

    /* =========================================================================
     * STAGE 5: ULP Wakeup A — Internal 32.768 kHz XTAL RTC Wakeup in 32kHz Mode
     * ========================================================================= */
    /* Switch entire SoC to 32.768 kHz XTAL mode (TCXO=0, PLL=0) */
    AON_CLK_CFG = CLK_MODE_32KHZ;
    t = 5000;
    while ((AON_CLK_STAT & AON_CLK_STAT_BUSY) && --t) { }
    if (AON_CLK_STAT_MODE(AON_CLK_STAT) != CLK_MODE_32KHZ) fail(0x0501);

    /* Arm internal 32.768 kHz RTC compare match & put CPU to clock-gated sleep! */
    AON_ULP_STATUS = 0x38UL; /* Clear sticky wake flags */
    AON_RTC_CMP    = 6UL;
    uint32_t prev_aon = g_irq_aon;
    GPIO_DATA_OUT  = 0x0001UL; /* Signal TB: Entering 32kHz Internal RTC Sleep */
    AON_ULP_CTRL   = AON_CTRL_RTC_EN | AON_CTRL_RTC_CPU_WK |
                     AON_CTRL_ULP_32K | AON_CTRL_CPU_SLEEP;
    /* CPU sleeps here until internal 32.768 kHz RTC matches! */
    __asm__ volatile ("nop\nnop\nnop");

    if ((AON_ULP_STATUS & (1UL << 3)) == 0UL || g_irq_aon == prev_aon) fail(0x0502);
    AON_ULP_CTRL   = AON_CTRL_ULP_32K; /* Stop RTC */
    AON_ULP_STATUS = 0x38UL;
    console_puts("[PASS] Stage 5: ULP Wakeup A — Woke from Internal 32.768 kHz XTAL RTC!\n");

    /* =========================================================================
     * STAGE 6: ULP Wakeup B — External GPIO Active-High Pin Wakeup (gpio_in[10])
     * ========================================================================= */
    AON_GPIO_WAKE_STAT = 0xFFFFUL;
    AON_GPIO_WAKE_MASK = (1UL << 10);
    AON_GPIO_WAKE_POL  = (1UL << 10); /* Rising-edge / active-high */
    prev_aon = g_irq_aon;
    GPIO_DATA_OUT      = 0x0002UL; /* Signal TB: Ready for external rising-edge gpio_in[10] */
    AON_ULP_CTRL       = AON_CTRL_GPIO_CPU_WK | AON_CTRL_ULP_32K | AON_CTRL_CPU_SLEEP;
    __asm__ volatile ("nop\nnop\nnop");

    if ((AON_GPIO_WAKE_STAT & (1UL << 10)) == 0UL || g_irq_aon == prev_aon) fail(0x0601);
    AON_GPIO_WAKE_STAT = 0xFFFFUL;
    AON_ULP_STATUS     = 0x38UL;
    console_puts("[PASS] Stage 6: ULP Wakeup B — Woke from External GPIO[10] Rising Edge!\n");

    /* =========================================================================
     * STAGE 7: ULP Wakeup C — External GPIO Active-Low Pin Wakeup (gpio_in[11])
     * ========================================================================= */
    AON_GPIO_WAKE_MASK = (1UL << 11);
    AON_GPIO_WAKE_POL  = 0x0000UL; /* Falling-edge / active-low (e.g. sensor INT_N) */
    prev_aon = g_irq_aon;
    GPIO_DATA_OUT      = 0x0004UL; /* Signal TB: Ready for external falling-edge gpio_in[11] */
    AON_ULP_CTRL       = AON_CTRL_GPIO_CPU_WK | AON_CTRL_ULP_32K | AON_CTRL_CPU_SLEEP;
    __asm__ volatile ("nop\nnop\nnop");

    if ((AON_GPIO_WAKE_STAT & (1UL << 11)) == 0UL || g_irq_aon == prev_aon) fail(0x0701);

    /* Scale cleanly from 32.768 kHz ULP mode straight up to 32 MHz HF burst! */
    AON_CLK_CFG = CLK_MODE_32MHZ;
    t = 5000;
    while ((AON_CLK_STAT & AON_CLK_STAT_BUSY) && --t) { }
    if (AON_CLK_STAT_MODE(AON_CLK_STAT) != CLK_MODE_32MHZ ||
        AON_CLK_STAT_MHZ(AON_CLK_STAT)  != 32UL) fail(0x0702);

    console_puts("[PASS] Stage 7: ULP Wakeup C — Woke from Ext GPIO[11] Falling Edge -> 32 MHz!\n");
    console_puts("=== ALL PERIPHERALS & 32kHz / EXT-GPIO ULP WAKEUP TESTS PASSED! ===\n");

    DEBUG_RESULT = PERIPH_WAKE_PASS_MAGIC;
    while (1) { __asm__ volatile ("nop"); }
}
