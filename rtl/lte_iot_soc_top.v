// =============================================================================
// Module:  lte_iot_soc_top
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC ASIC)
// Target:  IHP SG13G2 (130nm SiGe BiCMOS, 1.2V) / SkyWater SKY130 (130nm, 1.8V)
// Description:
//   Complete Autonomous Global Cellular IoT + BLE SoC ASIC combining:
//   - PicoRISC-V (RV32I + Zicsr IRQ) CPU Core (`picorv32_lite`)
//   - 16 KB On-Chip Program/Data Wishbone SRAM (`wb_sram`)
//   - 2-Master (CPU + DMA) x 13-Slave Wishbone B4 Interconnect
//   - Dual-Mode 4G/5G LTE-M (6-PRB) / NB-IoT (1-PRB) Modem + Global RF Band Control
//   - ISO/IEC 7816-3 Nano-SIM (4FF) / eSIM (MFF2) Controller (`wb_usim`)
//   - FIPS-197 AES-128 Hardware Accelerator (`wb_aes128`, 3GPP EEA2/EIA2 & BLE)
//   - Non-Connectable BLE 5.x Beacon TX/RX Scanner + BLE Audio BIS/ADPCM + I2S (`wb_ble_radio`)
//   - 16-bit GPIO (`wb_gpio`), 16-Src INTC (`wb_intc`), 2-Ch DMA (`wb_dma`)
//   - Open-Drain I2C (`wb_i2c`), SPI Master (`wb_spi_master`), Dual Timers/PWM (`wb_timer`)
//   - External Wishbone B4 Expansion Bus (`ext_wb_*`, 0x4000_0000..0x7FFF_FFFF)
// =============================================================================
`timescale 1ns/1ps

module lte_iot_soc_top #(
    parameter SRAM_WORDS    = 4096,
    parameter SRAM_ADDR_W   = 12,
    parameter SRAM_INIT_HEX = ""
)(
    // Clocks, Reset, Boot Mode & DFT Scan Enable
    input  wire               clk_bb,          // 15.36 MHz LTE-M / NB-IoT TCXO Clock
    input  wire               clk_aon,         // 32.768 kHz Always-On XTAL Clock
    input  wire               clk_hf_128m,     // 128.0 MHz Scalable HF PLL Clock (1..128 MHz)
    input  wire               rst_n,           // Global Active-Low Reset
    input  wire               boot_sel_i,      // 0 = Boot SRAM, 1 = Cold-Boot SPI Flash via Mask BootROM
    input  wire               dft_scan_en_i,   // DFT Scan-Enable (bypasses all ICG clock gates)

    // External Host SPI Slave (optional bypass control to LTE modem)
    input  wire               host_spi_sclk,
    input  wire               host_spi_cs_n,
    input  wire               host_spi_mosi,
    output wire               host_spi_miso,
    input  wire               wake_in,
    input  wire               ext_irq_i,

    // Power-Domain & RF Front-End Control
    output wire               pmu_bb_pwr_en,
    output wire               pmu_bb_iso_en,
    output wire               pmu_bb_ret_en,
    output wire               pmu_rf_en,
    output wire               pmu_rx_en,
    output wire               pmu_tx_en,

    // Zero-IF Baseband RX/TX I/Q, RF AGC & Global Multi-Band Switch
    input  wire               iq_rx_valid,
    input  wire signed [9:0]  iq_rx_i,
    input  wire signed [9:0]  iq_rx_q,
    output wire               iq_tx_valid,
    output wire signed [9:0]  iq_tx_i,
    output wire signed [9:0]  iq_tx_q,
    output wire [3:0]         rf_gain_ctrl,
    output wire [4:0]         rf_band_sel,
    output wire [2:0]         rf_ant_sw,

    // ISO/IEC 7816-3 Nano-SIM (4FF) / eSIM Interface
    output wire               sim_clk_o,
    output wire               sim_rst_n_o,
    output wire               sim_vcc_en_o,
    output wire               sim_vcc_3v0_o,
    input  wire               sim_io_i,
    output wire               sim_io_oe,
    input  wire               sim_det_i,

    // 2.4 GHz BLE Non-Connectable Beacon & Audio BIS Baseband + I2S Audio Out
    output wire               ble_tx_en_o,
    output wire               ble_tx_bit_o,
    output wire               ble_tx_valid_o,
    output wire [5:0]         ble_ch_o,
    input  wire               ble_rx_bit_i,
    input  wire               ble_rx_valid_i,
    output wire               aud_bclk_o,
    output wire               aud_lrclk_o,
    output wire               aud_sdata_o,

    // 16-bit Bidirectional GPIO Pads
    input  wire [15:0]        gpio_in,
    output wire [15:0]        gpio_out,
    output wire [15:0]        gpio_oe,

    // Open-Drain I2C Master Pads
    input  wire               i2c_scl_i,
    output wire               i2c_scl_oe,
    input  wire               i2c_sda_i,
    output wire               i2c_sda_oe,

    // SPI Master Pads (4x CS_N)
    output wire               spi_m_sclk,
    output wire               spi_m_mosi,
    input  wire               spi_m_miso,
    output wire [3:0]         spi_m_cs_n,

    // Timer 1 Hardware PWM Output
    output wire               pwm_o,

    // External Wishbone B4 Master Expansion Bus (0x4000_0000 - 0x7FFF_FFFF)
    output wire               ext_wb_cyc_o,
    output wire               ext_wb_stb_o,
    output wire               ext_wb_we_o,
    output wire [3:0]         ext_wb_sel_o,
    output wire [31:0]        ext_wb_adr_o,
    output wire [31:0]        ext_wb_dat_o,
    input  wire [31:0]        ext_wb_dat_i,
    input  wire               ext_wb_ack_i,

    // Power-Switchable GPS L1 C/A & 1PPS Interface
    output wire               gps_pwr_en_o,    // External GPS LNA/AFE power switch (0=OFF)
    input  wire               gps_rf_valid_i,  // External GPS 1-bit IF chip strobe
    input  wire               gps_rf_i_i,      // External GPS 1-bit IF I sign bit
    input  wire               gps_1pps_i,      // External 1PPS pulse input
    output wire               gps_1pps_o,      // Disciplined / holdover 1PPS pulse output

    // Dual UART Interface (UART0: Debug/Bring-Up, UART1: HAM Radio CAT/KISS/Auto-PTT)
    output wire               uart0_tx_o,
    input  wire               uart0_rx_i,
    output wire               uart1_tx_o,
    input  wire               uart1_rx_i,
    output wire               uart1_rts_o,     // RTS or HAM Radio Auto-PTT
    input  wire               uart1_cts_i,     // CTS or HAM Radio DCD/Squelch

    // Debug & Ultra-Low-Power Status Outputs
    output wire               tcxo_en_o,       // 0 when 15.36 MHz TCXO can be powered down
    output wire               pll_en_o,        // 1 when 128 MHz HF PLL is active (1..128 MHz)
    output wire               cpu_sleeping_o,  // 1 when PicoRISC-V CPU is clock-gated asleep
    output wire               cpu_halted_o,
    output wire               test_done_o,
    output wire [31:0]        test_result_o
);

    wire        m0_cyc, m0_stb, m0_we, m0_ack;
    wire [3:0]  m0_sel;
    wire [31:0] m0_adr, m0_dat_o, m0_dat_i;

    wire        m1_cyc, m1_stb, m1_we, m1_ack;
    wire [3:0]  m1_sel;
    wire [31:0] m1_adr, m1_dat_o, m1_dat_i;

    wire        m2_cyc, m2_stb, m2_we, m2_ack;
    wire [3:0]  m2_sel;
    wire [31:0] m2_adr, m2_dat_o, m2_dat_i;

    // Whole-SoC Scalable Glitch-Free Clock Generator (32.768 kHz, 15.36 MHz, 1..128 MHz) & CPU Sleep ICG
    wire [3:0]  clk_mode_req;
    wire [3:0]  clk_active_mode;
    wire        clk_switch_busy;
    wire        ulp_32k_sel_unused;
    wire        clk_mux_32k_active;
    wire        clk_sys;
    wire        cpu_clk_en;
    wire        clk_cpu_g;
    wire        ssm_cpu_wake;
    wire        aon_rtc_evt;
    wire        aon_gpio_wake_evt;

    assign cpu_sleeping_o = ~cpu_clk_en;

    clk_gen_scalable u_clk_gen (
        .clk_bb        (clk_bb),
        .clk_aon       (clk_aon),
        .clk_hf_128m   (clk_hf_128m),
        .rst_n         (rst_n),
        .dft_scan_en_i (dft_scan_en_i),
        .clk_mode_i    (clk_mode_req),
        .clk_sys_o     (clk_sys),
        .active_mode_o (clk_active_mode),
        .active_32k_o  (clk_mux_32k_active),
        .switch_busy_o (clk_switch_busy),
        .tcxo_en_o     (tcxo_en_o),
        .pll_en_o      (pll_en_o)
    );

    icg_cell u_icg_cpu (
        .clk_in  (clk_sys),
        .en      (cpu_clk_en),
        .test_en (dft_scan_en_i),
        .clk_out (clk_cpu_g)
    );

    wire        s_we;
    wire [3:0]  s_sel;
    wire [31:0] s_adr, s_dat_o;

    wire s0_cyc,  s0_stb,  s0_ack;  wire [31:0] s0_dat;
    wire s1_cyc,  s1_stb,  s1_ack;  wire [31:0] s1_dat;
    wire s2_cyc,  s2_stb,  s2_ack;  wire [31:0] s2_dat;
    wire s3_cyc,  s3_stb,  s3_ack;  wire [31:0] s3_dat;
    wire s4_cyc,  s4_stb,  s4_ack;  wire [31:0] s4_dat;
    wire s5_cyc,  s5_stb,  s5_ack;  wire [31:0] s5_dat;
    wire s6_cyc,  s6_stb,  s6_ack;  wire [31:0] s6_dat;
    wire s7_cyc,  s7_stb,  s7_ack;  wire [31:0] s7_dat;
    wire s8_cyc,  s8_stb,  s8_ack;  wire [31:0] s8_dat;
    wire s9_cyc,  s9_stb,  s9_ack;  wire [31:0] s9_dat;
    wire s10_cyc, s10_stb, s10_ack; wire [31:0] s10_dat;
    wire s11_cyc, s11_stb, s11_ack; wire [31:0] s11_dat;
    wire s13_cyc, s13_stb, s13_ack; wire [31:0] s13_dat;
    wire s14_cyc, s14_stb, s14_ack; wire [31:0] s14_dat;
    wire s15_cyc, s15_stb, s15_ack; wire [31:0] s15_dat;
    wire s16_cyc, s16_stb, s16_ack; wire [31:0] s16_dat;
    wire s17_cyc, s17_stb, s17_ack; wire [31:0] s17_dat;
    wire s18_cyc, s18_stb, s18_ack; wire [31:0] s18_dat;

    assign ext_wb_we_o  = s_we;
    assign ext_wb_sel_o = s_sel;
    assign ext_wb_adr_o = s_adr;
    assign ext_wb_dat_o = s_dat_o;

    // Interrupt Sources:
    //   [0] LTE Modem, [1] Timer0, [2] Timer1, [3] DMA, [4] GPIO,
    //   [5] I2C, [6] SPI Master, [7] External IRQ,
    //   [8] Nano-SIM (USIM), [9] AES-128, [10] BLE Beacon/Audio,
    //   [11] Store-and-Forward DTN, [12] 8x Autonomous Sequencers,
    //   [13] Always-On 32.768 kHz RTC / External GPIO Wakeup,
    //   [14] GPS & 1PPS, [15] Dual UART (Debug + HAM Radio Remote Control)
    wire lte_irq_n;
    wire timer0_irq, timer1_irq, dma_irq, gpio_irq, i2c_irq, spi_m_irq;
    wire usim_irq, aes_irq, ble_irq, sf_irq, ssm_irq, aon_ulp_irq;
    wire gps_1pps_irq, uart_irq;
    wire gps_pps_evt, uart_rx_evt;
    wire sf_node_provisioned_unused;
    wire cpu_irq;

    wire [15:0] intc_src = {
        uart_irq,
        gps_1pps_irq,
        aon_ulp_irq,
        ssm_irq,
        sf_irq,
        ble_irq,
        aes_irq,
        usim_irq,
        ext_irq_i,
        spi_m_irq,
        i2c_irq,
        gpio_irq,
        dma_irq,
        timer1_irq,
        timer0_irq,
        ~lte_irq_n
    };

    // 1. PicoRISC-V CPU Core (Clock-Gated via u_icg_cpu during autonomous SSM sleep!)
    picorv32_lite #(
        .RESET_ADDR(32'h0000_0000)
    ) u_cpu (
        .clk        (clk_cpu_g),
        .rst_n      (rst_n),
        .boot_sel_i (boot_sel_i),
        .irq_i      (cpu_irq),
        .wb_cyc_o (m0_cyc),
        .wb_stb_o (m0_stb),
        .wb_we_o  (m0_we),
        .wb_sel_o (m0_sel),
        .wb_adr_o (m0_adr),
        .wb_dat_o (m0_dat_o),
        .wb_dat_i (m0_dat_i),
        .wb_ack_i (m0_ack),
        .halted_o (cpu_halted_o)
    );

    // 2. Wishbone B4 Interconnect (3 Masters x 19 Slaves on clk_sys)
    wb_interconnect u_wb_ic (
        .clk       (clk_sys),
        .rst_n     (rst_n),
        .m0_cyc_i  (m0_cyc),  .m0_stb_i  (m0_stb),  .m0_we_i   (m0_we),
        .m0_sel_i  (m0_sel),  .m0_adr_i  (m0_adr),  .m0_dat_i  (m0_dat_o),
        .m0_dat_o  (m0_dat_i), .m0_ack_o (m0_ack),
        .m1_cyc_i  (m1_cyc),  .m1_stb_i  (m1_stb),  .m1_we_i   (m1_we),
        .m1_sel_i  (m1_sel),  .m1_adr_i  (m1_adr),  .m1_dat_i  (m1_dat_o),
        .m1_dat_o  (m1_dat_i), .m1_ack_o (m1_ack),
        .m2_cyc_i  (m2_cyc),  .m2_stb_i  (m2_stb),  .m2_we_i   (m2_we),
        .m2_sel_i  (m2_sel),  .m2_adr_i  (m2_adr),  .m2_dat_i  (m2_dat_o),
        .m2_dat_o  (m2_dat_i), .m2_ack_o (m2_ack),
        .s_we_o    (s_we),    .s_sel_o   (s_sel),   .s_adr_o   (s_adr),  .s_dat_o  (s_dat_o),
        .s0_cyc_o  (s0_cyc),  .s0_stb_o  (s0_stb),  .s0_dat_i  (s0_dat),  .s0_ack_i  (s0_ack),
        .s1_cyc_o  (s1_cyc),  .s1_stb_o  (s1_stb),  .s1_dat_i  (s1_dat),  .s1_ack_i  (s1_ack),
        .s2_cyc_o  (s2_cyc),  .s2_stb_o  (s2_stb),  .s2_dat_i  (s2_dat),  .s2_ack_i  (s2_ack),
        .s3_cyc_o  (s3_cyc),  .s3_stb_o  (s3_stb),  .s3_dat_i  (s3_dat),  .s3_ack_i  (s3_ack),
        .s4_cyc_o  (s4_cyc),  .s4_stb_o  (s4_stb),  .s4_dat_i  (s4_dat),  .s4_ack_i  (s4_ack),
        .s5_cyc_o  (s5_cyc),  .s5_stb_o  (s5_stb),  .s5_dat_i  (s5_dat),  .s5_ack_i  (s5_ack),
        .s6_cyc_o  (s6_cyc),  .s6_stb_o  (s6_stb),  .s6_dat_i  (s6_dat),  .s6_ack_i  (s6_ack),
        .s7_cyc_o  (s7_cyc),  .s7_stb_o  (s7_stb),  .s7_dat_i  (s7_dat),  .s7_ack_i  (s7_ack),
        .s8_cyc_o  (s8_cyc),  .s8_stb_o  (s8_stb),  .s8_dat_i  (s8_dat),  .s8_ack_i  (s8_ack),
        .s9_cyc_o  (s9_cyc),  .s9_stb_o  (s9_stb),  .s9_dat_i  (s9_dat),  .s9_ack_i  (s9_ack),
        .s10_cyc_o (s10_cyc), .s10_stb_o (s10_stb), .s10_dat_i (s10_dat), .s10_ack_i (s10_ack),
        .s11_cyc_o (s11_cyc), .s11_stb_o (s11_stb), .s11_dat_i (s11_dat), .s11_ack_i (s11_ack),
        .s12_cyc_o (ext_wb_cyc_o), .s12_stb_o (ext_wb_stb_o),
        .s12_dat_i (ext_wb_dat_i), .s12_ack_i (ext_wb_ack_i),
        .s13_cyc_o (s13_cyc),      .s13_stb_o (s13_stb),
        .s13_dat_i (s13_dat),      .s13_ack_i (s13_ack),
        .s14_cyc_o (s14_cyc),      .s14_stb_o (s14_stb),
        .s14_dat_i (s14_dat),      .s14_ack_i (s14_ack),
        .s15_cyc_o (s15_cyc),      .s15_stb_o (s15_stb),
        .s15_dat_i (s15_dat),      .s15_ack_i (s15_ack),
        .s16_cyc_o (s16_cyc),      .s16_stb_o (s16_stb),
        .s16_dat_i (s16_dat),      .s16_ack_i (s16_ack),
        .s17_cyc_o (s17_cyc),      .s17_stb_o (s17_stb),
        .s17_dat_i (s17_dat),      .s17_ack_i (s17_ack),
        .s18_cyc_o (s18_cyc),      .s18_stb_o (s18_stb),
        .s18_dat_i (s18_dat),      .s18_ack_i (s18_ack)
    );

    // 3. Slave 0: On-Chip Program & Data SRAM
    wb_sram #(
        .WORDS    (SRAM_WORDS),
        .ADDR_W   (SRAM_ADDR_W),
        .INIT_HEX (SRAM_INIT_HEX)
    ) u_sram (
        .clk      (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i (s0_cyc), .wb_stb_i (s0_stb), .wb_we_i  (s_we),
        .wb_sel_i (s_sel),  .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o (s0_dat), .wb_ack_o (s0_ack)
    );

    // 4. Slave 1: Dual-Mode 4G/5G LTE-M / NB-IoT Baseband Modem
    lte_iot_asic_top u_lte_modem (
        .clk_bb        (clk_sys),       .clk_aon       (clk_aon),       .rst_n         (rst_n),
        .dft_scan_en_i (dft_scan_en_i),
        .spi_sclk      (host_spi_sclk), .spi_cs_n      (host_spi_cs_n),
        .spi_mosi      (host_spi_mosi), .spi_miso      (host_spi_miso),
        .irq_n         (lte_irq_n),     .wake_in       (wake_in),
        .wb_cyc_i      (s1_cyc),        .wb_stb_i      (s1_stb),        .wb_we_i       (s_we),
        .wb_sel_i      (s_sel),         .wb_adr_i      (s_adr),         .wb_dat_i      (s_dat_o),
        .wb_dat_o      (s1_dat),        .wb_ack_o      (s1_ack),
        .pmu_bb_pwr_en (pmu_bb_pwr_en), .pmu_bb_iso_en (pmu_bb_iso_en), .pmu_bb_ret_en (pmu_bb_ret_en),
        .pmu_rf_en     (pmu_rf_en),     .pmu_rx_en     (pmu_rx_en),     .pmu_tx_en     (pmu_tx_en),
        .iq_rx_valid   (iq_rx_valid),   .iq_rx_i       (iq_rx_i),       .iq_rx_q       (iq_rx_q),
        .iq_tx_valid   (iq_tx_valid),   .iq_tx_i       (iq_tx_i),       .iq_tx_q       (iq_tx_q),
        .rf_gain_ctrl  (rf_gain_ctrl),  .rf_band_sel   (rf_band_sel),   .rf_ant_sw     (rf_ant_sw)
    );

    // 5. Slave 2: GPIO
    wb_gpio #(.WIDTH(16)) u_gpio (
        .clk        (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i   (s2_cyc),  .wb_stb_i (s2_stb), .wb_we_i  (s_we),
        .wb_sel_i   (s_sel),   .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o   (s2_dat),  .wb_ack_o (s2_ack),
        .gpio_in    (gpio_in), .gpio_out (gpio_out), .gpio_oe (gpio_oe),
        .gpio_irq_o (gpio_irq)
    );

    // 6. Slave 3: INTC
    wb_intc #(.N_IRQS(16)) u_intc (
        .clk       (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i  (s3_cyc),  .wb_stb_i (s3_stb), .wb_we_i  (s_we),
        .wb_sel_i  (s_sel),   .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o  (s3_dat),  .wb_ack_o (s3_ack),
        .irq_src_i (intc_src), .cpu_irq_o (cpu_irq)
    );

    // 7. Slave 4 / Master 1: DMA
    wb_dma u_dma (
        .clk       (clk_sys), .rst_n     (rst_n),
        .wbs_cyc_i (s4_cyc),  .wbs_stb_i (s4_stb), .wbs_we_i  (s_we),
        .wbs_sel_i (s_sel),   .wbs_adr_i (s_adr),  .wbs_dat_i (s_dat_o),
        .wbs_dat_o (s4_dat),  .wbs_ack_o (s4_ack),
        .wbm_cyc_o (m1_cyc),  .wbm_stb_o (m1_stb), .wbm_we_o  (m1_we),
        .wbm_sel_o (m1_sel),  .wbm_adr_o (m1_adr), .wbm_dat_o (m1_dat_o),
        .wbm_dat_i (m1_dat_i), .wbm_ack_i (m1_ack),
        .dma_irq_o (dma_irq)
    );

    // 8. Slave 5: I2C Master
    wb_i2c u_i2c (
        .clk        (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i   (s5_cyc),  .wb_stb_i (s5_stb), .wb_we_i  (s_we),
        .wb_sel_i   (s_sel),   .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o   (s5_dat),  .wb_ack_o (s5_ack),
        .i2c_scl_i  (i2c_scl_i), .i2c_scl_oe (i2c_scl_oe),
        .i2c_sda_i  (i2c_sda_i), .i2c_sda_oe (i2c_sda_oe),
        .i2c_irq_o  (i2c_irq)
    );

    // 9. Slave 6: SPI Master
    wb_spi_master u_spi_master (
        .clk        (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i   (s6_cyc),  .wb_stb_i (s6_stb), .wb_we_i  (s_we),
        .wb_sel_i   (s_sel),   .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o   (s6_dat),  .wb_ack_o (s6_ack),
        .spi_m_sclk (spi_m_sclk), .spi_m_mosi (spi_m_mosi),
        .spi_m_miso (spi_m_miso), .spi_m_cs_n (spi_m_cs_n),
        .spi_irq_o  (spi_m_irq)
    );

    // 10. Slave 7: Dual Timers + PWM
    wb_timer u_timer (
        .clk          (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i     (s7_cyc),  .wb_stb_i (s7_stb), .wb_we_i  (s_we),
        .wb_sel_i     (s_sel),   .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o     (s7_dat),  .wb_ack_o (s7_ack),
        .timer0_irq_o (timer0_irq), .timer1_irq_o (timer1_irq), .pwm_o (pwm_o)
    );

    // 11. Slave 8: Debug Console / Test Tube
    wire [7:0] debug_last_char_unused;
    wb_debug_console u_debug (
        .clk           (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i      (s8_cyc),  .wb_stb_i (s8_stb), .wb_we_i  (s_we),
        .wb_sel_i      (s_sel),   .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o      (s8_dat),  .wb_ack_o (s8_ack),
        .last_char_o   (debug_last_char_unused),
        .test_result_o (test_result_o),
        .test_done_o   (test_done_o)
    );

    // 12. Slave 9: ISO/IEC 7816-3 Nano-SIM / USIM Controller (0x2000_0700)
    wb_usim u_usim (
        .clk           (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i      (s9_cyc),  .wb_stb_i (s9_stb), .wb_we_i  (s_we),
        .wb_sel_i      (s_sel),   .wb_adr_i (s_adr),  .wb_dat_i (s_dat_o),
        .wb_dat_o      (s9_dat),  .wb_ack_o (s9_ack),
        .sim_clk_o     (sim_clk_o),     .sim_rst_n_o   (sim_rst_n_o),
        .sim_vcc_en_o  (sim_vcc_en_o),  .sim_vcc_3v0_o (sim_vcc_3v0_o),
        .sim_io_i      (sim_io_i),      .sim_io_oe     (sim_io_oe),
        .sim_det_i     (sim_det_i),     .usim_irq_o    (usim_irq)
    );

    // 13. Slave 10: FIPS-197 AES-128 Security Accelerator (0x2000_0800)
    wb_aes128 u_aes128 (
        .clk       (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i  (s10_cyc), .wb_stb_i (s10_stb), .wb_we_i  (s_we),
        .wb_sel_i  (s_sel),   .wb_adr_i (s_adr),   .wb_dat_i (s_dat_o),
        .wb_dat_o  (s10_dat), .wb_ack_o (s10_ack),
        .aes_irq_o (aes_irq)
    );

    // 14. Slave 11: Non-Connectable BLE Beacon TX/RX & BLE Audio BIS + I2S (0x2000_0900)
    wb_ble_radio u_ble_radio (
        .clk            (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i       (s11_cyc), .wb_stb_i (s11_stb), .wb_we_i  (s_we),
        .wb_sel_i       (s_sel),   .wb_adr_i (s_adr),   .wb_dat_i (s_dat_o),
        .wb_dat_o       (s11_dat), .wb_ack_o (s11_ack),
        .ble_tx_en_o    (ble_tx_en_o),    .ble_tx_bit_o   (ble_tx_bit_o),
        .ble_tx_valid_o (ble_tx_valid_o), .ble_ch_o       (ble_ch_o),
        .ble_rx_bit_i   (ble_rx_bit_i),   .ble_rx_valid_i (ble_rx_valid_i),
        .aud_bclk_o     (aud_bclk_o),     .aud_lrclk_o    (aud_lrclk_o),
        .aud_sdata_o    (aud_sdata_o),    .ble_irq_o      (ble_irq)
    );

    // 15. Slave 13: Synthesizable On-Chip Mask BootROM (0x3000_0000)
    wb_bootrom u_bootrom (
        .clk      (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i (s13_cyc), .wb_stb_i (s13_stb), .wb_we_i  (s_we),
        .wb_sel_i (s_sel),   .wb_adr_i (s_adr),   .wb_dat_i (s_dat_o),
        .wb_dat_o (s13_dat), .wb_ack_o (s13_ack)
    );

    // 16. Slave 14: Off-Grid Store-and-Forward DTN & SIM-less Bring-Up Router (0x2000_0A00)
    wb_sf_router u_sf_router (
        .clk                (clk_sys), .rst_n    (rst_n),
        .wb_cyc_i           (s14_cyc), .wb_stb_i (s14_stb), .wb_we_i  (s_we),
        .wb_sel_i           (s_sel),   .wb_adr_i (s_adr),   .wb_dat_i (s_dat_o),
        .wb_dat_o           (s14_dat), .wb_ack_o (s14_ack),
        .node_provisioned_o (sf_node_provisioned_unused),
        .sf_irq_o           (sf_irq)
    );

    // 17. Slave 15 / Master 2: 8x Programmable Autonomous Sequencers (0x2000_0B00)
    wb_autoseq8 u_autoseq8 (
        .clk            (clk_sys),  .rst_n    (rst_n),
        .wbs_cyc_i      (s15_cyc),  .wbs_stb_i (s15_stb), .wbs_we_i  (s_we),
        .wbs_sel_i      (s_sel),    .wbs_adr_i (s_adr),   .wbs_dat_i (s_dat_o),
        .wbs_dat_o      (s15_dat),  .wbs_ack_o (s15_ack),
        .wbm_cyc_o      (m2_cyc),   .wbm_stb_o (m2_stb),  .wbm_we_o  (m2_we),
        .wbm_sel_o      (m2_sel),   .wbm_adr_o (m2_adr),  .wbm_dat_o (m2_dat_o),
        .wbm_dat_i      (m2_dat_i), .wbm_ack_i (m2_ack),
        .ev_aon_rtc_i   (aon_rtc_evt),
        .ev_gpio_wake_i (aon_gpio_wake_evt),
        .ev_timer0_i    (timer0_irq),
        .ev_timer1_i    (timer1_irq),
        .ev_dma_i       (dma_irq),
        .ev_i2c_i       (i2c_irq),
        .ev_spi_m_i     (spi_m_irq),
        .ev_ble_i       (ble_irq),
        .ev_sf_i        (sf_irq),
        .ev_lte_i       (~lte_irq_n),
        .ev_ext_irq_i   (ext_irq_i),
        .ev_gps_1pps_i  (gps_pps_evt),
        .ev_uart_rx_i   (uart_rx_evt),
        .cpu_wake_req_o (ssm_cpu_wake),
        .ssm_irq_o      (ssm_irq)
    );

    // 18. Slave 16: Always-On 32.768 kHz XTAL RTC, External GPIO Wakeup & ULP Clock Ctrl (0x2000_0C00)
    aon_ulp_ctrl u_aon_ulp (
        .clk_sys              (clk_sys),
        .clk_aon              (clk_aon),
        .rst_n                (rst_n),
        .wb_cyc_i             (s16_cyc),  .wb_stb_i (s16_stb), .wb_we_i  (s_we),
        .wb_sel_i             (s_sel),    .wb_adr_i (s_adr),   .wb_dat_i (s_dat_o),
        .wb_dat_o             (s16_dat),  .wb_ack_o (s16_ack),
        .gpio_in              (gpio_in),
        .wake_in              (wake_in),
        .ssm_cpu_wake_i       (ssm_cpu_wake),
        .cpu_bus_idle_i       (~m0_cyc),
        .clk_mux_32k_active_i (clk_mux_32k_active),
        .clk_active_mode_i    (clk_active_mode),
        .clk_switch_busy_i    (clk_switch_busy),
        .tcxo_en_i            (tcxo_en_o),
        .pll_en_i             (pll_en_o),
        .aon_rtc_evt_o        (aon_rtc_evt),
        .aon_gpio_wake_evt_o  (aon_gpio_wake_evt),
        .clk_mode_o           (clk_mode_req),
        .ulp_32k_sel_o        (ulp_32k_sel_unused),
        .cpu_clk_en_o         (cpu_clk_en),
        .aon_irq_o            (aon_ulp_irq)
    );

    // 19. Slave 17: Power-Switchable GPS L1 C/A & 1PPS Controller (0x2000_0D00)
    wb_gps_1pps u_gps_1pps (
        .clk            (clk_sys),
        .rst_n          (rst_n),
        .dft_scan_en_i  (dft_scan_en_i),
        .wb_cyc_i       (s17_cyc),  .wb_stb_i (s17_stb), .wb_we_i  (s_we),
        .wb_sel_i       (s_sel),    .wb_adr_i (s_adr),   .wb_dat_i (s_dat_o),
        .wb_dat_o       (s17_dat),  .wb_ack_o (s17_ack),
        .gps_pwr_en_o   (gps_pwr_en_o),
        .gps_rf_valid_i (gps_rf_valid_i),
        .gps_rf_i_i     (gps_rf_i_i),
        .gps_1pps_i     (gps_1pps_i),
        .gps_1pps_o     (gps_1pps_o),
        .gps_1pps_irq_o (gps_1pps_irq),
        .pps_evt_o      (gps_pps_evt)
    );

    // 20. Slave 18: Dual UART (UART0 Debug/Bring-Up + UART1 HAM Radio CAT/KISS/Auto-PTT) (0x2000_0E00)
    wb_uart_dual u_uart_dual (
        .clk           (clk_sys),
        .rst_n         (rst_n),
        .wb_cyc_i      (s18_cyc),  .wb_stb_i (s18_stb), .wb_we_i  (s_we),
        .wb_sel_i      (s_sel),    .wb_adr_i (s_adr),   .wb_dat_i (s_dat_o),
        .wb_dat_o      (s18_dat),  .wb_ack_o (s18_ack),
        .uart0_tx_o    (uart0_tx_o),
        .uart0_rx_i    (uart0_rx_i),
        .uart1_tx_o    (uart1_tx_o),
        .uart1_rx_i    (uart1_rx_i),
        .uart1_rts_o   (uart1_rts_o),
        .uart1_cts_i   (uart1_cts_i),
        .uart_irq_o    (uart_irq),
        .uart_rx_evt_o (uart_rx_evt)
    );

endmodule
