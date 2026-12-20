/* ============================================================================
 * File:    soc_regs.h
 * Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
 * Description:
 *   Memory-mapped register definitions for bare-metal RISC-V firmware & host C.
 * ============================================================================ */
#ifndef LUMINA_SOC_REGS_H
#define LUMINA_SOC_REGS_H

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

/* ---------------- Base Addresses ---------------- */
#define SRAM_BASE        0x00000000UL
#define LTE_MODEM_BASE   0x10000000UL
#define GPIO_BASE        0x20000000UL
#define INTC_BASE        0x20000100UL
#define DMA_BASE         0x20000200UL
#define I2C_BASE         0x20000300UL
#define SPI_M_BASE       0x20000400UL
#define TIMER_BASE       0x20000500UL
#define DEBUG_BASE       0x20000600UL
#define USIM_BASE        0x20000700UL
#define AES_BASE         0x20000800UL
#define BLE_BASE         0x20000900UL
#define SF_BASE          0x20000A00UL
#define AUTOSEQ_BASE     0x20000B00UL
#define AON_ULP_BASE     0x20000C00UL
#define GPS_BASE         0x20000D00UL
#define UART_BASE        0x20000E00UL
#define BOOTROM_BASE     0x30000000UL
#define EXT_WB_BASE      0x40000000UL

/* ---------------- 4G/5G LTE-M / NB-IoT Baseband Modem ---------------- */
#define LTE_CHIP_ID        REG32(LTE_MODEM_BASE + 0x00UL)
#define LTE_CTRL           REG32(LTE_MODEM_BASE + 0x04UL)
#define LTE_STATUS         REG32(LTE_MODEM_BASE + 0x08UL)
#define LTE_IRQ_STATUS     REG32(LTE_MODEM_BASE + 0x0CUL)
#define LTE_IRQ_MASK       REG32(LTE_MODEM_BASE + 0x10UL)
#define LTE_PMU_CTRL       REG32(LTE_MODEM_BASE + 0x14UL)
#define LTE_PMU_T3324      REG32(LTE_MODEM_BASE + 0x18UL)
#define LTE_PMU_T3412      REG32(LTE_MODEM_BASE + 0x1CUL)
#define LTE_PMU_EDRX       REG32(LTE_MODEM_BASE + 0x20UL)
#define LTE_CELL_ID        REG32(LTE_MODEM_BASE + 0x24UL)
#define LTE_SCRAM_SEED_LO  REG32(LTE_MODEM_BASE + 0x28UL)
#define LTE_SCRAM_SEED_HI  REG32(LTE_MODEM_BASE + 0x2CUL)
#define LTE_DFE_CTRL       REG32(LTE_MODEM_BASE + 0x30UL)
#define LTE_DFE_RSSI       REG32(LTE_MODEM_BASE + 0x34UL)
#define LTE_SYNC_METRIC    REG32(LTE_MODEM_BASE + 0x38UL)
#define LTE_SYNC_CFO       REG32(LTE_MODEM_BASE + 0x3CUL)
#define LTE_TX_LEN         REG32(LTE_MODEM_BASE + 0x40UL)
#define LTE_TX_FIFO_ADDR   (LTE_MODEM_BASE + 0x44UL)
#define LTE_TX_FIFO_DATA   REG32(LTE_TX_FIFO_ADDR)
#define LTE_RX_FIFO_DATA   REG32(LTE_MODEM_BASE + 0x48UL)
#define LTE_SYNC_THRESH    REG32(LTE_MODEM_BASE + 0x4CUL)
#define LTE_RF_BAND_CTRL   REG32(LTE_MODEM_BASE + 0x50UL)

#define LTE_CHIP_ID_EXPECTED 0x1305UL
#define LTE_CTRL_LTEM_6PRB   (1UL << 8)
#define LTE_CTRL_D2D_SL      (1UL << 9) /* Off-grid SIM-less LTE D2D Sidelink */

/* Global 1-SKU LTE Band IDs (US, CA, JP, TW, EU, MX, CR, AR) */
#define LTE_BAND_1   1UL   /* 2100 MHz (JP) */
#define LTE_BAND_2   2UL   /* 1900 MHz (US, CA, MX) */
#define LTE_BAND_3   3UL   /* 1800 MHz (TW, EU, CR) */
#define LTE_BAND_4   4UL   /* AWS 1700/2100 (US, CA, MX, CR, AR) */
#define LTE_BAND_5   5UL   /* 850 MHz (US, CA, MX) */
#define LTE_BAND_8   8UL   /* 900 MHz (JP, TW, EU) */
#define LTE_BAND_12  12UL  /* 700 MHz (US, CA) */
#define LTE_BAND_13  13UL  /* 700 MHz (US Verizon) */
#define LTE_BAND_19  19UL  /* 800 MHz (JP Docomo) */
#define LTE_BAND_20  20UL  /* 800 MHz (EU) */
#define LTE_BAND_28  28UL  /* 700 MHz APT (TW, EU, AR) */

/* ---------------- GPIO Controller ---------------- */
#define GPIO_DATA_OUT    REG32(GPIO_BASE + 0x00UL)
#define GPIO_DATA_IN     REG32(GPIO_BASE + 0x04UL)
#define GPIO_DIR         REG32(GPIO_BASE + 0x08UL)
#define GPIO_IRQ_EN      REG32(GPIO_BASE + 0x0CUL)
#define GPIO_IRQ_RISE    REG32(GPIO_BASE + 0x10UL)
#define GPIO_IRQ_STAT    REG32(GPIO_BASE + 0x14UL)

/* ---------------- Interrupt Controller (INTC) ---------------- */
#define INTC_PENDING     REG32(INTC_BASE + 0x00UL)
#define INTC_ENABLE      REG32(INTC_BASE + 0x04UL)
#define INTC_ACTIVE      REG32(INTC_BASE + 0x08UL)
#define INTC_ACK         REG32(INTC_BASE + 0x0CUL)
#define INTC_GLOBAL_EN   REG32(INTC_BASE + 0x10UL)
#define INTC_CLAIM_ID    REG32(INTC_BASE + 0x14UL)

#define IRQ_BIT_LTE      (1UL << 0)
#define IRQ_BIT_TIMER0   (1UL << 1)
#define IRQ_BIT_TIMER1   (1UL << 2)
#define IRQ_BIT_DMA      (1UL << 3)
#define IRQ_BIT_GPIO     (1UL << 4)
#define IRQ_BIT_I2C      (1UL << 5)
#define IRQ_BIT_SPI_M    (1UL << 6)
#define IRQ_BIT_EXT      (1UL << 7)
#define IRQ_BIT_USIM     (1UL << 8)
#define IRQ_BIT_AES      (1UL << 9)
#define IRQ_BIT_BLE      (1UL << 10)
#define IRQ_BIT_SF       (1UL << 11)
#define IRQ_BIT_AUTOSEQ  (1UL << 12)
#define IRQ_BIT_AON_ULP  (1UL << 13)
#define IRQ_BIT_GPS_1PPS (1UL << 14)
#define IRQ_BIT_UART     (1UL << 15)

/* ---------------- 2-Channel DMA Controller ---------------- */
#define DMA_CH0_SRC      REG32(DMA_BASE + 0x00UL)
#define DMA_CH0_DST      REG32(DMA_BASE + 0x04UL)
#define DMA_CH0_LEN      REG32(DMA_BASE + 0x08UL)
#define DMA_CH0_CTRL     REG32(DMA_BASE + 0x0CUL)
#define DMA_CH1_SRC      REG32(DMA_BASE + 0x10UL)
#define DMA_CH1_DST      REG32(DMA_BASE + 0x14UL)
#define DMA_CH1_LEN      REG32(DMA_BASE + 0x18UL)
#define DMA_CH1_CTRL     REG32(DMA_BASE + 0x1CUL)
#define DMA_STATUS       REG32(DMA_BASE + 0x20UL)

#define DMA_CTRL_START   (1UL << 0)
#define DMA_CTRL_SRC_INC (1UL << 1)
#define DMA_CTRL_DST_INC (1UL << 2)
#define DMA_CTRL_WORD    (1UL << 3)
#define DMA_CTRL_IRQ_EN  (1UL << 4)

/* ---------------- I2C Master Controller ---------------- */
#define I2C_PRESCALE     REG32(I2C_BASE + 0x00UL)
#define I2C_CTRL         REG32(I2C_BASE + 0x04UL)
#define I2C_TX_DATA      REG32(I2C_BASE + 0x08UL)
#define I2C_RX_DATA      REG32(I2C_BASE + 0x0CUL)
#define I2C_CMD          REG32(I2C_BASE + 0x10UL)
#define I2C_STATUS       REG32(I2C_BASE + 0x14UL)

#define I2C_CMD_START    (1UL << 0)
#define I2C_CMD_STOP     (1UL << 1)
#define I2C_CMD_WRITE    (1UL << 2)
#define I2C_CMD_READ     (1UL << 3)
#define I2C_CMD_NACK     (1UL << 4)

/* ---------------- SPI Master Controller ---------------- */
#define SPI_M_CLK_DIV    REG32(SPI_M_BASE + 0x00UL)
#define SPI_M_CTRL       REG32(SPI_M_BASE + 0x04UL)
#define SPI_M_TX_DATA    REG32(SPI_M_BASE + 0x08UL)
#define SPI_M_RX_DATA    REG32(SPI_M_BASE + 0x0CUL)
#define SPI_M_STATUS     REG32(SPI_M_BASE + 0x10UL)

/* ---------------- Dual Timers + PWM ---------------- */
#define TIMER0_CTRL      REG32(TIMER_BASE + 0x00UL)
#define TIMER0_CNT       REG32(TIMER_BASE + 0x04UL)
#define TIMER0_CMP       REG32(TIMER_BASE + 0x08UL)
#define TIMER0_PRESCALE  REG32(TIMER_BASE + 0x0CUL)
#define TIMER1_CTRL      REG32(TIMER_BASE + 0x10UL)
#define TIMER1_CNT       REG32(TIMER_BASE + 0x14UL)
#define TIMER1_CMP       REG32(TIMER_BASE + 0x18UL)
#define TIMER1_DUTY      REG32(TIMER_BASE + 0x1CUL)
#define TIMER_IRQ_STAT   REG32(TIMER_BASE + 0x20UL)

/* ---------------- ISO/IEC 7816-3 Nano-SIM / USIM Controller ---------------- */
#define USIM_CTRL        REG32(USIM_BASE + 0x00UL)
#define USIM_CLK_DIV     REG32(USIM_BASE + 0x04UL)
#define USIM_ETU_DIV     REG32(USIM_BASE + 0x08UL)
#define USIM_TX_DATA     REG32(USIM_BASE + 0x0CUL)
#define USIM_RX_DATA     REG32(USIM_BASE + 0x10UL)
#define USIM_STATUS      REG32(USIM_BASE + 0x14UL)

#define USIM_CTRL_VCC_EN (1UL << 0)
#define USIM_CTRL_3V0    (1UL << 1)
#define USIM_CTRL_RST_N  (1UL << 2)
#define USIM_CTRL_CLK_EN (1UL << 3)
#define USIM_CTRL_IRQ_EN (1UL << 4)
#define USIM_CTRL_RX_EN  (1UL << 5)

/* ---------------- FIPS-197 AES-128 Security Accelerator ---------------- */
#define AES_KEY0         REG32(AES_BASE + 0x00UL)
#define AES_KEY1         REG32(AES_BASE + 0x04UL)
#define AES_KEY2         REG32(AES_BASE + 0x08UL)
#define AES_KEY3         REG32(AES_BASE + 0x0CUL)
#define AES_DIN0         REG32(AES_BASE + 0x10UL)
#define AES_DIN1         REG32(AES_BASE + 0x14UL)
#define AES_DIN2         REG32(AES_BASE + 0x18UL)
#define AES_DIN3         REG32(AES_BASE + 0x1CUL)
#define AES_DOUT0        REG32(AES_BASE + 0x20UL)
#define AES_DOUT1        REG32(AES_BASE + 0x24UL)
#define AES_DOUT2        REG32(AES_BASE + 0x28UL)
#define AES_DOUT3        REG32(AES_BASE + 0x2CUL)
#define AES_CTRL         REG32(AES_BASE + 0x30UL)
#define AES_STATUS       REG32(AES_BASE + 0x34UL)

/* ---------------- BLE Non-Connectable Beacon & Audio BIS Engine ---------------- */
#define BLE_CTRL         REG32(BLE_BASE + 0x00UL)
#define BLE_CH_CFG       REG32(BLE_BASE + 0x04UL)
#define BLE_ACCESS_ADR   REG32(BLE_BASE + 0x08UL)
#define BLE_CRC_INIT     REG32(BLE_BASE + 0x0CUL)
#define BLE_TX_LEN       REG32(BLE_BASE + 0x10UL)
#define BLE_BUF_IDX      REG32(BLE_BASE + 0x14UL)
#define BLE_TX_BUF_DAT   REG32(BLE_BASE + 0x18UL)
#define BLE_RX_BUF_DAT   REG32(BLE_BASE + 0x1CUL)
#define BLE_STATUS       REG32(BLE_BASE + 0x20UL)
#define BLE_AUD_CTRL     REG32(BLE_BASE + 0x24UL)
#define BLE_AUD_ENC_IN   REG32(BLE_BASE + 0x28UL)
#define BLE_AUD_ENC_OUT  REG32(BLE_BASE + 0x2CUL)
#define BLE_AUD_DEC_IN   REG32(BLE_BASE + 0x30UL)
#define BLE_AUD_DEC_OUT  REG32(BLE_BASE + 0x34UL)

#define BLE_CTRL_TX_START  (1UL << 0)
#define BLE_CTRL_RX_SCAN   (1UL << 1)
#define BLE_CTRL_AUD_BIS   (1UL << 2)
#define BLE_CTRL_TX_RAND   (1UL << 3)
#define BLE_CTRL_LOOPBACK  (1UL << 4)
#define BLE_CTRL_IRQ_EN    (1UL << 5)
#define BLE_CTRL_WHITEN    (1UL << 6)
#define BLE_CTRL_I2S_EN    (1UL << 7)

/* ---------------- Off-Grid Store-and-Forward DTN Router (0x2000_0A00) ---------------- */
#define SF_CTRL          REG32(SF_BASE + 0x00UL)
#define SF_NODE_CFG      REG32(SF_BASE + 0x04UL)
#define SF_STATUS        REG32(SF_BASE + 0x08UL)
#define SF_IN_IDX        REG32(SF_BASE + 0x0CUL)
#define SF_IN_DATA       REG32(SF_BASE + 0x10UL)
#define SF_CMD           REG32(SF_BASE + 0x14UL)
#define SF_OUT_IDX       REG32(SF_BASE + 0x18UL)
#define SF_OUT_DATA      REG32(SF_BASE + 0x1CUL)
#define SF_OUT_META      REG32(SF_BASE + 0x20UL)

#define SF_CTRL_EN            (1UL << 0)
#define SF_CTRL_AUTO_FWD      (1UL << 1)
#define SF_CTRL_SIMLESS_BU    (1UL << 2)
#define SF_CTRL_IRQ_EN        (1UL << 3)
#define SF_CTRL_CLR_STORE     (1UL << 4)
#define SF_CTRL_CLR_SEEN      (1UL << 5)

#define SF_CMD_COMMIT         (1UL << 0)
#define SF_CMD_POP_FWD        (1UL << 1)
#define SF_CMD_PEEK           (1UL << 2)

#define SF_FLAG_FWD_LTE       0x1U
#define SF_FLAG_FWD_BLE       0x2U
#define SF_FLAG_BRINGUP       0x4U
#define SF_FLAG_URGENT        0x8U

/* ---------------- 8x Programmable Autonomous Sequencers (0x2000_0B00) ---------------- */
#define SSM_EN           REG32(AUTOSEQ_BASE + 0x00UL)
#define SSM_LOOP         REG32(AUTOSEQ_BASE + 0x04UL)
#define SSM_STATUS       REG32(AUTOSEQ_BASE + 0x08UL)
#define SSM_PROG_IDX     REG32(AUTOSEQ_BASE + 0x0CUL)
#define SSM_PROG_OP      REG32(AUTOSEQ_BASE + 0x10UL)
#define SSM_PROG_IMM     REG32(AUTOSEQ_BASE + 0x14UL)
#define SSM_SW_TRIG      REG32(AUTOSEQ_BASE + 0x18UL)
#define SSM_ACC_SEL      REG32(AUTOSEQ_BASE + 0x1CUL)
#define SSM_ACC_VAL      REG32(AUTOSEQ_BASE + 0x20UL)

#define SSM_OP_END        0UL
#define SSM_OP_WAIT_EVT   1UL
#define SSM_OP_WB_WRITE   2UL
#define SSM_OP_WB_READ    3UL
#define SSM_OP_WAIT_MASK  4UL
#define SSM_OP_CMP_WAKE   5UL
#define SSM_OP_CHAIN_TRIG 6UL
#define SSM_OP_WAKE_CPU   7UL

#define SSM_EV_IMMED      0UL
#define SSM_EV_AON_RTC    1UL
#define SSM_EV_GPIO_WAKE  2UL
#define SSM_EV_TIMER0     3UL
#define SSM_EV_TIMER1     4UL
#define SSM_EV_DMA        5UL
#define SSM_EV_I2C        6UL
#define SSM_EV_SPI_M      7UL
#define SSM_EV_BLE        8UL
#define SSM_EV_SF         9UL
#define SSM_EV_LTE        10UL
#define SSM_EV_EXT_IRQ    11UL
#define SSM_EV_CHAIN      12UL
#define SSM_EV_GPS_1PPS   13UL
#define SSM_EV_UART_RX    14UL

#define SSM_REG_SRAM      0UL
#define SSM_REG_LTE       1UL
#define SSM_REG_PERIPH    2UL
#define SSM_REG_EXT_WB    3UL

#define SSM_ENCODE_OP(op, ev, reg_id, off) \
    (((uint32_t)(op) & 0x7UL) | (((uint32_t)(ev) & 0xFUL) << 3) | \
     (((uint32_t)(reg_id) & 0x3UL) << 7) | (((uint32_t)(off) & 0xFFFUL) << 9))

/* ---------------- Always-On 32.768 kHz ULP RTC & Wakeup Ctrl (0x2000_0C00) ---------------- */
#define AON_ULP_CTRL       REG32(AON_ULP_BASE + 0x00UL)
#define AON_ULP_STATUS     REG32(AON_ULP_BASE + 0x04UL)
#define AON_RTC_CNT        REG32(AON_ULP_BASE + 0x08UL)
#define AON_RTC_CMP        REG32(AON_ULP_BASE + 0x0CUL)
#define AON_GPIO_WAKE_MASK REG32(AON_ULP_BASE + 0x10UL)
#define AON_GPIO_WAKE_POL  REG32(AON_ULP_BASE + 0x14UL)
#define AON_GPIO_WAKE_STAT REG32(AON_ULP_BASE + 0x18UL)
#define AON_CLK_CFG        REG32(AON_ULP_BASE + 0x20UL)
#define AON_CLK_STAT       REG32(AON_ULP_BASE + 0x24UL)

#define AON_CTRL_RTC_EN      (1UL << 0)
#define AON_CTRL_RTC_RELOAD  (1UL << 1)
#define AON_CTRL_RTC_CPU_WK  (1UL << 2)
#define AON_CTRL_GPIO_CPU_WK (1UL << 3)
#define AON_CTRL_ULP_32K     (1UL << 4)
#define AON_CTRL_CPU_SLEEP   (1UL << 5)

/* Scalable Clock Frequency Modes for AON_CLK_CFG (0x2000_0C20) */
#define CLK_MODE_15M36       0UL   /* 15.36 MHz LTE-M / NB-IoT TCXO (default) */
#define CLK_MODE_32KHZ       1UL   /* 32.768 kHz XTAL ULP (TCXO & PLL OFF) */
#define CLK_MODE_1MHZ        2UL   /*  1.0 MHz (128M / 128) */
#define CLK_MODE_2MHZ        3UL   /*  2.0 MHz (128M / 64) */
#define CLK_MODE_4MHZ        4UL   /*  4.0 MHz (128M / 32) */
#define CLK_MODE_8MHZ        5UL   /*  8.0 MHz (128M / 16) */
#define CLK_MODE_16MHZ       6UL   /* 16.0 MHz (128M / 8) */
#define CLK_MODE_32MHZ       7UL   /* 32.0 MHz (128M / 4) */
#define CLK_MODE_64MHZ       8UL   /* 64.0 MHz (128M / 2) */
#define CLK_MODE_128MHZ      9UL   /* 128.0 MHz (128M / 1, full-speed burst) */

#define AON_CLK_STAT_MODE(v) ((v) & 0xFUL)
#define AON_CLK_STAT_BUSY    (1UL << 4)
#define AON_CLK_STAT_PLL_EN  (1UL << 5)
#define AON_CLK_STAT_TCXO_EN (1UL << 6)
#define AON_CLK_STAT_MHZ(v)  (((v) >> 8) & 0xFFUL)

/* ---------------- Switchable GPS L1 C/A & 1PPS Controller (0x2000_0D00) ---------------- */
#define GPS_CTRL             REG32(GPS_BASE + 0x00UL)
#define GPS_STATUS           REG32(GPS_BASE + 0x04UL)
#define GPS_PPS_PERIOD_CFG   REG32(GPS_BASE + 0x08UL)
#define GPS_PPS_WIDTH_CFG    REG32(GPS_BASE + 0x0CUL)
#define GPS_PPS_PERIOD_MEAS  REG32(GPS_BASE + 0x10UL)
#define GPS_PPS_EPOCH_SEC    REG32(GPS_BASE + 0x14UL)
#define GPS_PPS_SUBSEC_CNT   REG32(GPS_BASE + 0x18UL)
#define GPS_CORR_CFG         REG32(GPS_BASE + 0x1CUL)
#define GPS_CORR_PROMPT      REG32(GPS_BASE + 0x20UL)
#define GPS_CORR_EARLY_LATE  REG32(GPS_BASE + 0x24UL)
#define GPS_PRN_SAMPLE       REG32(GPS_BASE + 0x28UL)

#define GPS_CTRL_PWR_EN      (1UL << 0)  /* External GPS RF switch & correlator ON/OFF */
#define GPS_CTRL_PPS_EN      (1UL << 1)  /* 1PPS capture & generator ON/OFF */
#define GPS_CTRL_PPS_OUT_EN  (1UL << 2)  /* Drive gps_1pps_o pin */
#define GPS_CTRL_HOLDOVER    (1UL << 3)  /* Local disciplined 1PPS when GPS RF is OFF */
#define GPS_CTRL_LOOPBACK    (1UL << 4)  /* Internal BIST PRN loopback */
#define GPS_CTRL_CORR_START  (1UL << 5)  /* Start coherent L1 C/A correlation */
#define GPS_CTRL_IRQ_EN      (1UL << 6)  /* Enable GPS/1PPS IRQ */
#define GPS_CTRL_SV(id)      (((uint32_t)(id) & 0x1FUL) << 8)
#define GPS_CTRL_BIST_SV(id) (((uint32_t)(id) & 0x1FUL) << 16)

#define GPS_STAT_PWR_ON      (1UL << 0)
#define GPS_STAT_CLK_EN      (1UL << 1)
#define GPS_STAT_PPS_LOCKED  (1UL << 2)
#define GPS_STAT_CORR_BUSY   (1UL << 3)
#define GPS_STAT_PPS_EVT     (1UL << 4)
#define GPS_STAT_CORR_DONE   (1UL << 5)
#define GPS_STAT_PRN_LOCK    (1UL << 6)
#define GPS_STAT_PPS_RAW     (1UL << 7)

/* ---------------- Dual UART: Debug (UART0) & HAM Radio Remote Ctrl (UART1) (0x2000_0E00) ---------------- */
#define UART0_DATA           REG32(UART_BASE + 0x00UL)
#define UART0_STATUS         REG32(UART_BASE + 0x04UL)
#define UART0_CTRL           REG32(UART_BASE + 0x08UL)
#define UART0_BAUD           REG32(UART_BASE + 0x0CUL)
#define UART0_HAM_CFG        REG32(UART_BASE + 0x10UL)

#define UART1_DATA           REG32(UART_BASE + 0x20UL)
#define UART1_STATUS         REG32(UART_BASE + 0x24UL)
#define UART1_CTRL           REG32(UART_BASE + 0x28UL)
#define UART1_BAUD           REG32(UART_BASE + 0x2CUL)
#define UART1_HAM_CFG        REG32(UART_BASE + 0x30UL)

#define UART_IRQ_STAT        REG32(UART_BASE + 0x40UL)

#define UART_CTRL_TX_EN        (1UL << 0)
#define UART_CTRL_RX_EN        (1UL << 1)
#define UART_CTRL_PARITY_EN    (1UL << 2)
#define UART_CTRL_PARITY_ODD   (1UL << 3)
#define UART_CTRL_STOP_2B      (1UL << 4)
#define UART_CTRL_LOOPBACK     (1UL << 5)
#define UART_CTRL_RX_IRQ_EN    (1UL << 6)
#define UART_CTRL_MATCH_ONLY   (1UL << 7)
#define UART_CTRL_TX_DONE_IRQ  (1UL << 8)
#define UART_CTRL_AUTO_PTT     (1UL << 9)  /* HAM Radio Auto Push-To-Talk on RTS */
#define UART_CTRL_DCD_HOLD     (1UL << 10) /* HAM Radio Squelch/DCD Carrier Hold-Off on CTS */
#define UART_CTRL_MANUAL_PTT   (1UL << 11)
#define UART_CTRL_RTS_CTS      (1UL << 12)

#define UART_STAT_TX_FULL      (1UL << 0)
#define UART_STAT_TX_EMPTY     (1UL << 1)
#define UART_STAT_TX_BUSY      (1UL << 2)
#define UART_STAT_RX_EMPTY     (1UL << 3)
#define UART_STAT_RX_FULL      (1UL << 4)
#define UART_STAT_FRAME_ERR    (1UL << 5)
#define UART_STAT_OVERRUN      (1UL << 6)
#define UART_STAT_PARITY_ERR   (1UL << 7)
#define UART_STAT_MATCH_EVT    (1UL << 8)
#define UART_STAT_PTT_ACT      (1UL << 9)
#define UART_STAT_DCD_ACT      (1UL << 10)

#define UART_HAM_CFG_PACK(match, lead, tail) \
    (((uint32_t)(match) & 0xFFUL) | (((uint32_t)(lead) & 0xFFUL) << 8) | (((uint32_t)(tail) & 0xFFUL) << 16))

/* ---------------- Debug Console / Test Tube ---------------- */
#define DEBUG_PUTCHAR    REG32(DEBUG_BASE + 0x00UL)
#define DEBUG_RESULT     REG32(DEBUG_BASE + 0x04UL)

#define TEST_PASS_MAGIC  0x600D0001UL

#endif /* LUMINA_SOC_REGS_H */
