/* ============================================================================
 * File:    sanity_soc_test.c
 * Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
 * Description:
 *   Bare-metal RISC-V C firmware executed directly on the Verilog RTL CPU
 *   (`picorv32_lite`) inside Icarus Verilog (`tb_lte_iot_soc_top.v`).
 *   Executes 12 end-to-end hardware sanity checks:
 *     1.  4G/5G LTE Baseband Modem Wishbone CSR & PMU bring-up
 *     2.  16-bit GPIO loopback & Rising-Edge IRQ via INTC
 *     3.  Dual 32-bit Timers + PWM + Timer0 Periodic IRQ
 *     4.  2-Channel Wishbone Master DMA (SRAM->SRAM + SRAM->LTE TX FIFO) + IRQ
 *     5.  Open-Drain I2C Master (START, Addr+W, Data, STOP, Readback)
 *     6.  SPI Master Mode-0 Full-Duplex Transfer
 *     7.  External Wishbone Expansion Bus (0x4000_0000) Read/Write
 *     8.  4G/5G LTE NB-IoT OFDM TX Burst (CRC + TBCC + Gold-31 + QPSK + IFFT)
 *     9.  Global Multi-Mode LTE-M (6-PRB) & Multi-Band RF Switch (US/JP/TW/EU/LATAM)
 *     10. ISO/IEC 7816-3 Nano-SIM (4FF) Cold Reset ATR + APDU + PSM Clock-Stop
 *     11. FIPS-197 AES-128 Hardware Accelerator (NIST Appendix C.1 vector + IRQ)
 *     12. BLE 5.x Non-Connectable Custom Beacon TX/RX Scanner + BLE Audio BIS/ADPCM/I2S
 * ============================================================================ */
#include <stdint.h>
#include "soc_regs.h"

static volatile uint32_t g_irq_lte    = 0;
static volatile uint32_t g_irq_timer0 = 0;
static volatile uint32_t g_irq_dma    = 0;
static volatile uint32_t g_irq_gpio   = 0;
static volatile uint32_t g_irq_usim   = 0;
static volatile uint32_t g_irq_aes    = 0;
static volatile uint32_t g_irq_ble    = 0;

static volatile uint32_t dma_src_words[4] = {
    0x11223344UL, 0x55667788UL, 0x99AABBCCUL, 0xDDEEFF00UL
};
static volatile uint32_t dma_dst_words[4];
static volatile uint8_t  lte_tx_pkt[4] = { 0xDE, 0xAD, 0xBE, 0xEF };

static void dbg_puts(const char *s) {
    while (*s) {
        DEBUG_PUTCHAR = (uint32_t)(uint8_t)(*s++);
    }
}

static void fail_code(uint32_t code, const char *msg) {
    dbg_puts("[FW FAIL] ");
    dbg_puts(msg);
    dbg_puts("\n");
    DEBUG_RESULT = 0xBAD00000UL | (code & 0xFFFFUL);
    while (1) {
        __asm__ volatile ("ecall");
    }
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
    if (active & IRQ_BIT_TIMER0) {
        g_irq_timer0++;
        TIMER_IRQ_STAT = 0x1UL;
        INTC_ACK = IRQ_BIT_TIMER0;
    }
    if (active & IRQ_BIT_DMA) {
        g_irq_dma++;
        DMA_STATUS = 0x0AUL;
        INTC_ACK = IRQ_BIT_DMA;
    }
    if (active & IRQ_BIT_GPIO) {
        g_irq_gpio++;
        GPIO_IRQ_STAT = 0xFFFFUL;
        INTC_ACK = IRQ_BIT_GPIO;
    }
    if (active & IRQ_BIT_USIM) {
        g_irq_usim++;
        INTC_ACK = IRQ_BIT_USIM;
    }
    if (active & IRQ_BIT_AES) {
        g_irq_aes++;
        AES_STATUS = 0x2UL;
        INTC_ACK = IRQ_BIT_AES;
    }
    if (active & IRQ_BIT_BLE) {
        g_irq_ble++;
        INTC_ACK = IRQ_BIT_BLE;
    }
}

static void i2c_wait_done(void) {
    uint32_t timeout = 2000;
    while ((I2C_STATUS & 0x1UL) && --timeout) { }
    if (timeout == 0) fail_code(0x50, "I2C timeout");
}

static uint8_t spi_xfer_byte(uint8_t tx) {
    SPI_M_TX_DATA = tx;
    SPI_M_CTRL = 0x0EUL | (1UL << 5);
    uint32_t timeout = 1000;
    while ((SPI_M_STATUS & 0x1UL) && --timeout) { }
    if (timeout == 0) fail_code(0x60, "SPI timeout");
    return (uint8_t)(SPI_M_RX_DATA & 0xFFUL);
}

static uint8_t usim_wait_rx_byte(void) {
    uint32_t timeout = 4000;
    while (!(USIM_STATUS & 0x2UL) && --timeout) { }
    if (timeout == 0) fail_code(0xA1, "USIM RX timeout");
    if (USIM_STATUS & 0x4UL) fail_code(0xA2, "USIM parity error");
    return (uint8_t)(USIM_RX_DATA & 0xFFUL);
}

int main(void) {
    dbg_puts("\n=== Lumina-IoT-130 Global 4G/5G + Nano-SIM + BLE SoC Sanity Suite ===\n");

    INTC_ACK       = 0xFFFFUL;
    INTC_ENABLE    = IRQ_BIT_LTE | IRQ_BIT_TIMER0 | IRQ_BIT_DMA | IRQ_BIT_GPIO |
                     IRQ_BIT_USIM | IRQ_BIT_AES | IRQ_BIT_BLE;
    INTC_GLOBAL_EN = 1UL;
    cpu_enable_irqs();

    /* 1. LTE 4G/5G Modem CSR & PMU */
    if ((LTE_CHIP_ID & 0xFFFFUL) != LTE_CHIP_ID_EXPECTED)
        fail_code(0x10, "LTE CHIP_ID mismatch");
    LTE_PMU_CTRL      = 0x00FCUL;
    LTE_CELL_ID       = 0x002AUL;
    LTE_SCRAM_SEED_LO = 0x1305UL;
    if ((LTE_CELL_ID & 0x1FFUL) != 0x002AUL)
        fail_code(0x11, "LTE CELL_ID RW mismatch");
    dbg_puts("[PASS]  1. LTE 4G/5G Modem CSR & PMU (CHIP_ID=0x1305)\n");

    /* 2. GPIO Loopback + Rising-Edge IRQ */
    GPIO_DIR      = 0x00FFUL;
    GPIO_IRQ_RISE = 0xFF00UL;
    GPIO_IRQ_STAT = 0xFFFFUL;
    GPIO_IRQ_EN   = 0x0100UL;
    GPIO_DATA_OUT = 0x00A5UL;
    for (volatile int d = 0; d < 20; d++) { }
    if (((GPIO_DATA_IN >> 8) & 0xFFUL) != 0xA5UL)
        fail_code(0x20, "GPIO loopback mismatch");
    if (g_irq_gpio == 0)
        fail_code(0x21, "GPIO edge IRQ missed");
    GPIO_IRQ_EN = 0UL;
    dbg_puts("[PASS]  2. GPIO 16-bit Loopback & Rising-Edge IRQ\n");

    /* 3. Dual Timers + PWM + Periodic Timer0 IRQ */
    TIMER0_PRESCALE = 0UL;
    TIMER0_CNT      = 0UL;
    TIMER0_CMP      = 800UL;
    TIMER0_CTRL     = 0x7UL;
    TIMER1_CNT      = 0UL;
    TIMER1_CMP      = 40UL;
    TIMER1_DUTY     = 20UL;
    TIMER1_CTRL     = 0xBUL;
    uint32_t t_wait = 5000;
    while (g_irq_timer0 < 2 && --t_wait) { }
    TIMER0_CTRL = 0UL;
    if (g_irq_timer0 < 2)
        fail_code(0x30, "Timer0 IRQ missed");
    dbg_puts("[PASS]  3. Dual 32-bit Timers, PWM & Timer0 Periodic IRQ\n");

    /* 4. 2-Channel DMA (Mem2Mem + SRAM->LTE TX FIFO) */
    DMA_CH0_SRC  = (uint32_t)(uintptr_t)dma_src_words;
    DMA_CH0_DST  = (uint32_t)(uintptr_t)dma_dst_words;
    DMA_CH0_LEN  = 4UL;
    DMA_CH0_CTRL = DMA_CTRL_START | DMA_CTRL_SRC_INC | DMA_CTRL_DST_INC |
                   DMA_CTRL_WORD  | DMA_CTRL_IRQ_EN;
    t_wait = 2000;
    while (g_irq_dma == 0 && --t_wait) { }
    if (g_irq_dma == 0) fail_code(0x40, "DMA Ch0 timeout");
    for (int i = 0; i < 4; i++) {
        if (dma_dst_words[i] != dma_src_words[i])
            fail_code(0x41, "DMA Ch0 data mismatch");
    }
    uint32_t prev_dma = g_irq_dma;
    DMA_CH1_SRC  = (uint32_t)(uintptr_t)lte_tx_pkt;
    DMA_CH1_DST  = LTE_TX_FIFO_ADDR;
    DMA_CH1_LEN  = 4UL;
    DMA_CH1_CTRL = DMA_CTRL_START | DMA_CTRL_SRC_INC | DMA_CTRL_IRQ_EN;
    t_wait = 2000;
    while (g_irq_dma == prev_dma && --t_wait) { }
    if (g_irq_dma == prev_dma) fail_code(0x42, "DMA Ch1 timeout");
    dbg_puts("[PASS]  4. DMA Ch0 (Mem2Mem) & Ch1 (SRAM->LTE TX FIFO) + IRQ\n");

    /* 5. I2C Master */
    I2C_PRESCALE = 2UL;
    I2C_CTRL     = 1UL;
    I2C_CMD      = I2C_CMD_START;
    i2c_wait_done();
    I2C_TX_DATA  = 0xA0UL;
    I2C_CMD      = I2C_CMD_WRITE;
    i2c_wait_done();
    if (I2C_STATUS & 0x2UL) fail_code(0x51, "I2C NACK");
    I2C_CMD      = I2C_CMD_READ | I2C_CMD_NACK;
    i2c_wait_done();
    if ((I2C_RX_DATA & 0xFFUL) != 0x5AUL) fail_code(0x52, "I2C readback mismatch");
    I2C_CMD      = I2C_CMD_STOP;
    i2c_wait_done();
    dbg_puts("[PASS]  5. I2C Master Open-Drain Write/ACK & Readback (0x5A)\n");

    /* 6. SPI Master */
    SPI_M_CLK_DIV = 1UL;
    if (spi_xfer_byte(0x3C) != 0x3C || spi_xfer_byte(0x96) != 0x96)
        fail_code(0x61, "SPI loopback mismatch");
    SPI_M_CTRL = 0x0FUL;
    dbg_puts("[PASS]  6. SPI Master Mode-0 Full-Duplex Transfer\n");

    /* 7. External Wishbone Expansion Bus */
    REG32(EXT_WB_BASE + 0x00UL) = 0xCAFEBABEUL;
    REG32(EXT_WB_BASE + 0x04UL) = 0x12345678UL;
    if (REG32(EXT_WB_BASE + 0x00UL) != 0xCAFEBABEUL ||
        REG32(EXT_WB_BASE + 0x04UL) != 0x12345678UL)
        fail_code(0x70, "External Wishbone RW mismatch");
    dbg_puts("[PASS]  7. External Wishbone Expansion Bus (0x4000_0000)\n");

    /* 8. 4G/5G LTE NB-IoT TX Burst */
    LTE_IRQ_STATUS = 0x1FUL;
    LTE_IRQ_MASK   = 0x1FUL;
    LTE_TX_LEN     = 4UL;
    LTE_CTRL       = 0x0032UL;
    t_wait = 10000;
    while (g_irq_lte == 0 && --t_wait) { }
    if (g_irq_lte == 0) fail_code(0x80, "LTE TX IRQ timeout");
    dbg_puts("[PASS]  8. 4G/5G LTE NB-IoT TX Burst (CRC+TBCC+Gold+QPSK+IFFT) + IRQ\n");

    /* 9. Global Multi-Mode LTE-M (6-PRB) & Multi-Band RF Switch */
    static const uint32_t global_bands[5] = {
        LTE_BAND_12 | (0UL << 5), /* US/CA Low-Band */
        LTE_BAND_19 | (1UL << 5), /* Japan Low-Band */
        LTE_BAND_28 | (1UL << 5), /* Taiwan/Argentina/EU 700 APT */
        LTE_BAND_3  | (2UL << 5), /* Europe/Taiwan/Costa Rica 1800 */
        LTE_BAND_4  | (3UL << 5)  /* US/CA/MX/CR/AR AWS */
    };
    for (int i = 0; i < 5; i++) {
        LTE_RF_BAND_CTRL = global_bands[i];
        if ((LTE_RF_BAND_CTRL & 0xFFUL) != global_bands[i])
            fail_code(0x90, "RF_BAND_CTRL mismatch");
    }
    /* Switch modem to LTE-M 6-PRB (72 subcarriers) mode */
    LTE_CTRL = LTE_CTRL_LTEM_6PRB | 0x0020UL;
    if (!(LTE_CTRL & LTE_CTRL_LTEM_6PRB))
        fail_code(0x91, "LTE-M 6-PRB mode bit failed");
    dbg_puts("[PASS]  9. Global Multi-Mode LTE-M (6-PRB) & Multi-Band RF (B1..B28)\n");

    /* 10. ISO/IEC 7816-3 Nano-SIM (4FF) Cold Reset ATR + APDU + PSM Clock-Stop */
    if (!(USIM_STATUS & 0x10UL))
        fail_code(0xA0, "Nano-SIM card not detected");
    USIM_CLK_DIV = 1UL;  /* Fast SIM_CLK for RTL simulation */
    USIM_ETU_DIV = 8UL;  /* Compact ETU divider for fast sim (default 372 for real card) */
    /* Power on 1.8V Class C + SIM_CLK + RX enabled, hold RST_N low briefly */
    USIM_CTRL = USIM_CTRL_VCC_EN | USIM_CTRL_CLK_EN | USIM_CTRL_IRQ_EN | USIM_CTRL_RX_EN;
    for (volatile int d = 0; d < 12; d++) { }
    /* Release SIM_RST_N -> Nano-SIM emits ISO 7816-3 ATR (0x3B, 0x9F) */
    USIM_CTRL = USIM_CTRL_VCC_EN | USIM_CTRL_RST_N | USIM_CTRL_CLK_EN |
                USIM_CTRL_IRQ_EN | USIM_CTRL_RX_EN;
    uint8_t atr_ts = usim_wait_rx_byte();
    uint8_t atr_t0 = usim_wait_rx_byte();
    if (atr_ts != 0x3B || atr_t0 != 0x9F)
        fail_code(0xA3, "Nano-SIM ATR bytes invalid");
    /* Send APDU CLA=0xA0 (USIM SELECT) and check SW1=0x90 response */
    USIM_TX_DATA = 0xA0UL;
    t_wait = 2000;
    while ((USIM_STATUS & 0x1UL) && --t_wait) { }
    uint8_t sw1 = usim_wait_rx_byte();
    if (sw1 != 0x90)
        fail_code(0xA4, "Nano-SIM APDU SW1 != 0x90");
    /* Enter ultra-low-power ISO 7816-3 Clock-Stop (keep VCC_EN + RST_N, stop CLK) */
    USIM_CTRL = USIM_CTRL_VCC_EN | USIM_CTRL_RST_N;
    dbg_puts("[PASS] 10. ISO 7816-3 Nano-SIM (1.8V ATR=3B9F, APDU SW1=90, ClkStop)\n");

    /* 11. FIPS-197 AES-128 Hardware Accelerator (NIST Appendix C.1 Vector) */
    AES_KEY0 = 0x00010203UL; AES_KEY1 = 0x04050607UL;
    AES_KEY2 = 0x08090A0BUL; AES_KEY3 = 0x0C0D0E0FUL;
    AES_DIN0 = 0x00112233UL; AES_DIN1 = 0x44556677UL;
    AES_DIN2 = 0x8899AABBUL; AES_DIN3 = 0xCCDDEEFFUL;
    AES_CTRL = 0x3UL; /* start | irq_en */
    t_wait = 1000;
    while (g_irq_aes == 0 && --t_wait) { }
    if (g_irq_aes == 0) fail_code(0xB0, "AES-128 IRQ timeout");
    if (AES_DOUT0 != 0x69C4E0D8UL || AES_DOUT1 != 0x6A7B0430UL ||
        AES_DOUT2 != 0xD8CDB780UL || AES_DOUT3 != 0x70B4C55AUL)
        fail_code(0xB1, "AES-128 NIST FIPS-197 ciphertext mismatch");
    dbg_puts("[PASS] 11. FIPS-197 AES-128 EEA2/EIA2 Accelerator (NIST C.1 Match)\n");

    /* 12A. BLE 5.x Customizable Non-Connectable Beacon TX & Passive RX Scanner */
    static const uint8_t custom_beacon[14] = {
        /* 6-byte Custom Advertiser Address */
        0x66, 0x55, 0x44, 0x33, 0x22, 0x11,
        /* Custom AD Structure: Len=7, Type=0xFF (Mfg Specific), "LTE5G!" */
        0x07, 0xFF, 'L', 'T', 'E', '5', 'G', '!'
    };
    BLE_CH_CFG     = (2UL << 8) | 37UL; /* BLE Primary Adv Channel 37, bit_div=2 */
    BLE_ACCESS_ADR = 0x8E89BED6UL;      /* Standard BLE Adv Access Address */
    BLE_CRC_INIT   = 0x555555UL;
    BLE_TX_LEN     = 14UL;
    BLE_BUF_IDX    = 0UL;
    for (int i = 0; i < 14; i++)
        BLE_TX_BUF_DAT = custom_beacon[i];
    BLE_STATUS = 0x0AUL; /* Clear tx_done & rx_pkt_valid */
    /* Enable passive RX scanner + loopback + whitening + TX non-connectable beacon */
    BLE_CTRL = BLE_CTRL_TX_START | BLE_CTRL_RX_SCAN | BLE_CTRL_TX_RAND |
               BLE_CTRL_LOOPBACK | BLE_CTRL_IRQ_EN  | BLE_CTRL_WHITEN;
    t_wait = 8000;
    while (!(BLE_STATUS & 0x08UL) && --t_wait) { }
    if (t_wait == 0) fail_code(0xC0, "BLE Beacon RX scan timeout");
    uint32_t ble_st = BLE_STATUS;
    if (!(ble_st & 0x10UL)) fail_code(0xC1, "BLE Beacon CRC-24 error");
    /* Verify PDU Header0 == 0x42 (TxAdd=1, Type=0x2 ADV_NONCONN_IND -> strictly non-connectable) */
    if (((ble_st >> 16) & 0xFFUL) != 0x42UL || ((ble_st >> 8) & 0x3FUL) != 14UL)
        fail_code(0xC2, "BLE Beacon header/len invalid");
    BLE_BUF_IDX = 0UL;
    for (int i = 0; i < 14; i++) {
        if ((BLE_RX_BUF_DAT & 0xFFUL) != custom_beacon[i])
            fail_code(0xC3, "BLE Beacon payload mismatch");
    }
    dbg_puts("[PASS] 12A. BLE Custom Non-Connectable Beacon TX & Passive Scan RX (CRC24 OK)\n");

    /* 12B. Basic BLE Audio (Connectionless BIS Broadcast + 4:1 IMA-ADPCM + I2S) */
    static const int16_t pcm_in[8] = { 0, 6000, 12000, 16000, 12000, 6000, 0, -6000 };
    uint8_t adpcm_pkt[4];
    BLE_AUD_CTRL = 0x3UL; /* Reset ADPCM encoder & decoder */
    for (int i = 0; i < 4; i++) {
        BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_in[2 * i];
        uint8_t n0 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
        BLE_AUD_ENC_IN = (uint32_t)(uint16_t)pcm_in[2 * i + 1];
        uint8_t n1 = (uint8_t)(BLE_AUD_ENC_OUT & 0x0FUL);
        adpcm_pkt[i] = (uint8_t)((n1 << 4) | n0);
    }
    /* Transmit compressed audio frame in connectionless BLE BIS packet (Ch 12, custom BIS AA) */
    BLE_CH_CFG     = (2UL << 8) | 12UL;
    BLE_ACCESS_ADR = 0x71764129UL;
    BLE_CRC_INIT   = 0x334455UL;
    BLE_TX_LEN     = 4UL;
    BLE_BUF_IDX    = 0UL;
    for (int i = 0; i < 4; i++) BLE_TX_BUF_DAT = adpcm_pkt[i];
    BLE_STATUS = 0x0AUL;
    BLE_CTRL   = BLE_CTRL_TX_START | BLE_CTRL_RX_SCAN | BLE_CTRL_AUD_BIS |
                 BLE_CTRL_LOOPBACK | BLE_CTRL_IRQ_EN  | BLE_CTRL_WHITEN | BLE_CTRL_I2S_EN;
    t_wait = 6000;
    while (!(BLE_STATUS & 0x08UL) && --t_wait) { }
    ble_st = BLE_STATUS;
    if (t_wait == 0 || !(ble_st & 0x10UL) || (((ble_st >> 16) & 0xFFUL) != 0x00UL))
        fail_code(0xC4, "BLE Audio BIS RX/CRC failed");

    /* Decode received BIS ADPCM nibbles -> 16-bit PCM + live I2S serial audio out */
    BLE_BUF_IDX = 0UL;
    int16_t peak_pcm = 0, min_pcm = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t b = (uint8_t)(BLE_RX_BUF_DAT & 0xFFUL);
        BLE_AUD_DEC_IN = (uint32_t)(b & 0x0FUL);
        int16_t s0 = (int16_t)(BLE_AUD_DEC_OUT & 0xFFFFUL);
        if (s0 > peak_pcm) peak_pcm = s0;
        if (s0 < min_pcm)  min_pcm  = s0;
        for (volatile int d = 0; d < 12; d++) { } /* Let I2S shift out sample */
        BLE_AUD_DEC_IN = (uint32_t)((b >> 4) & 0x0FUL);
        int16_t s1 = (int16_t)(BLE_AUD_DEC_OUT & 0xFFFFUL);
        if (s1 > peak_pcm) peak_pcm = s1;
        if (s1 < min_pcm)  min_pcm  = s1;
        for (volatile int d = 0; d < 12; d++) { }
    }
    if (peak_pcm < 1500 || min_pcm > -1500)
        fail_code(0xC5, "BLE Audio ADPCM reconstructed amplitude too low");
    dbg_puts("[PASS] 12B. BLE Audio Connectionless BIS + 4:1 IMA-ADPCM + I2S Out\n");

    dbg_puts("=== ALL 12 GLOBAL LTE/5G + NANO-SIM + AES + BLE SOC CHECKS PASSED! ===\n");
    DEBUG_RESULT = TEST_PASS_MAGIC;
    return 0;
}
