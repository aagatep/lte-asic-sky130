/* ============================================================================
 * File:    bootrom.S
 * Project: Lumina-IoT-130 Mask Boot ROM Source (0x3000_0000)
 * Description:
 *   Assembled into rtl/soc/wb_bootrom.v.
 *   Cold-boots fabricated silicon from external SPI NOR Flash (CS0, JEDEC 0x03)
 *   into on-chip SRAM (0x0000_0000) and jumps cleanly to 0x0000_0000.
 * ============================================================================ */
    .section .text
    .globl _bootrom_start

_bootrom_start:
    /* s0 = SPI_M_BASE = 0x2000_0400 */
    lui  s0, 0x20000
    addi s0, s0, 0x400

    /* SPI_M_CLK_DIV = 1 */
    addi t0, zero, 1
    sw   t0, 0(s0)

    /* Issue JEDEC 0x03 Read Data @ 24-bit flash address 0x000000 */
    addi a0, zero, 0x03
    jal  ra, spi_xfer
    addi a0, zero, 0
    jal  ra, spi_xfer
    addi a0, zero, 0
    jal  ra, spi_xfer
    addi a0, zero, 0
    jal  ra, spi_xfer

    /* Read 16-bit little-endian image length (bytes) from flash header */
    addi a0, zero, 0xFF
    jal  ra, spi_xfer
    mv   s2, a0
    addi a0, zero, 0xFF
    jal  ra, spi_xfer
    slli a0, a0, 8
    or   s2, s2, a0

    /* Copy s2 bytes from SPI Flash into SRAM starting at 0x0000_0000 */
    addi s1, zero, 0
copy_loop:
    bgeu s1, s2, copy_done
    addi a0, zero, 0xFF
    jal  ra, spi_xfer
    sb   a0, 0(s1)
    addi s1, s1, 1
    j    copy_loop

copy_done:
    /* Deassert all SPI CS_N lines (0x0F) */
    addi t0, zero, 0x0F
    sw   t0, 4(s0)
    /* Jump to loaded application firmware at SRAM 0x0000_0000 */
    jalr zero, 0(zero)

spi_xfer:
    sw   a0, 8(s0)         /* SPI_M_TX_DATA = a0 */
    addi t0, zero, 0x2E    /* CS0 active-low (0xE) | start (0x20) */
    sw   t0, 4(s0)         /* SPI_M_CTRL = 0x2E */
spi_wait:
    lw   t0, 16(s0)        /* SPI_M_STATUS */
    andi t0, t0, 1         /* busy bit */
    bne  t0, zero, spi_wait
    lw   a0, 12(s0)        /* return SPI_M_RX_DATA */
    jalr zero, 0(ra)
