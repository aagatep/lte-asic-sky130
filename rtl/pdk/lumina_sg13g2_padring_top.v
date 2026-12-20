// =============================================================================
// Module:  lumina_sg13g2_padring_top
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Target:  IHP SG13G2 130nm SiGe BiCMOS Foundry Bondpad Ring (QFN-64 / MPW)
// Description:
//   Chip-level padframe wrapper instantiating IHP SG13G2 ESD I/O pad cells
//   (`sg13g2_IOPadIn`, `sg13g2_IOPadOut16mA`, `sg13g2_IOPadInOut16mA`) around
//   `lte_iot_soc_top` for direct MPW tapeout.
//   Note: For QFN-64 packaging, the external Wishbone expansion bus is tied off
//   internally (use the full 176-pad variant for exposed `ext_wb_*`).
// =============================================================================
`timescale 1ns/1ps

module lumina_sg13g2_padring_top (
    // Clocks, Reset, Boot & DFT
    input  wire       pad_clk_bb,
    input  wire       pad_clk_aon,
    input  wire       pad_clk_hf_128m,
    input  wire       pad_rst_n,
    input  wire       pad_boot_sel,
    input  wire       pad_dft_scan_en,
    input  wire       pad_wake_in,
    input  wire       pad_ext_irq,

    // Host SPI Slave
    input  wire       pad_host_sclk,
    input  wire       pad_host_cs_n,
    input  wire       pad_host_mosi,
    output wire       pad_host_miso,

    // SPI Master (External Boot NOR Flash + RFIC)
    output wire       pad_spi_m_sclk,
    output wire       pad_spi_m_mosi,
    input  wire       pad_spi_m_miso,
    output wire [1:0] pad_spi_m_cs_n,

    // Open-Drain I2C Master
    inout  wire       pad_i2c_scl,
    inout  wire       pad_i2c_sda,

    // ISO/IEC 7816-3 Nano-SIM (4FF)
    output wire       pad_sim_clk,
    output wire       pad_sim_rst_n,
    output wire       pad_sim_vcc_en,
    output wire       pad_sim_vcc_3v0,
    inout  wire       pad_sim_io,
    input  wire       pad_sim_det,

    // 8-bit Bidirectional GPIO + PWM
    inout  wire [7:0] pad_gpio,
    output wire       pad_pwm,

    // PMU & RF Control
    output wire       pad_pmu_rf_en,
    output wire       pad_pmu_rx_en,
    output wire       pad_pmu_tx_en,
    output wire [3:0] pad_rf_gain,
    output wire [4:0] pad_rf_band,

    // 2.4 GHz BLE Baseband & I2S Audio Out
    output wire       pad_ble_tx_en,
    output wire       pad_ble_tx_bit,
    input  wire       pad_ble_rx_bit,
    output wire       pad_aud_bclk,
    output wire       pad_aud_lrclk,
    output wire       pad_aud_sdata,

    // Power-Switchable GPS/1PPS & Dual UART (Debug + HAM Radio CAT/PTT)
    output wire       pad_gps_pwr_en,
    input  wire       pad_gps_1pps_in,
    output wire       pad_gps_1pps_out,
    output wire       pad_uart0_tx,
    input  wire       pad_uart0_rx,
    output wire       pad_uart1_tx,
    input  wire       pad_uart1_rx,
    output wire       pad_uart1_rts,
    input  wire       pad_uart1_cts
);

    wire clk_bb, clk_aon, clk_hf_128m, rst_n, boot_sel, dft_scan_en, wake_in, ext_irq;
    wire host_sclk, host_cs_n, host_mosi, host_miso;
    wire spi_m_sclk, spi_m_mosi, spi_m_miso;
    wire [3:0] spi_m_cs_n;
    wire i2c_scl_i, i2c_scl_oe, i2c_sda_i, i2c_sda_oe;
    wire sim_clk, sim_rst_n, sim_vcc_en, sim_vcc_3v0, sim_io_i, sim_io_oe, sim_det;
    wire [15:0] gpio_in, gpio_out, gpio_oe;
    wire pwm_o, pmu_rf_en, pmu_rx_en, pmu_tx_en;
    wire [3:0] rf_gain_ctrl;
    wire [4:0] rf_band_sel;
    wire ble_tx_en, ble_tx_bit, ble_rx_bit;
    wire aud_bclk, aud_lrclk, aud_sdata;
    wire gps_pwr_en, gps_1pps_in, gps_1pps_out;
    wire uart0_tx, uart0_rx, uart1_tx, uart1_rx, uart1_rts, uart1_cts;

`ifdef PDK_SG13G2_PADS
    // IHP SG13G2 Standard IO Pad Instances (3.3V IO ring / 1.2V core)
    sg13g2_IOPadIn u_pad_clk_bb    (.pad(pad_clk_bb),      .p2c(clk_bb));
    sg13g2_IOPadIn u_pad_clk_aon   (.pad(pad_clk_aon),     .p2c(clk_aon));
    sg13g2_IOPadIn u_pad_clk_hf    (.pad(pad_clk_hf_128m), .p2c(clk_hf_128m));
    sg13g2_IOPadIn u_pad_rst_n     (.pad(pad_rst_n),       .p2c(rst_n));
    sg13g2_IOPadIn u_pad_boot_sel  (.pad(pad_boot_sel),    .p2c(boot_sel));
    sg13g2_IOPadIn u_pad_scan_en   (.pad(pad_dft_scan_en), .p2c(dft_scan_en));
    sg13g2_IOPadIn u_pad_wake_in   (.pad(pad_wake_in),     .p2c(wake_in));
    sg13g2_IOPadIn u_pad_ext_irq   (.pad(pad_ext_irq),     .p2c(ext_irq));
    sg13g2_IOPadIn u_pad_h_sclk    (.pad(pad_host_sclk),   .p2c(host_sclk));
    sg13g2_IOPadIn u_pad_h_cs_n    (.pad(pad_host_cs_n),   .p2c(host_cs_n));
    sg13g2_IOPadIn u_pad_h_mosi    (.pad(pad_host_mosi),   .p2c(host_mosi));
    sg13g2_IOPadOut16mA u_pad_h_miso (.pad(pad_host_miso), .c2p(host_miso));

    // Open-drain I2C & Nano-SIM pads (drive 0 when oe=1, Hi-Z when oe=0)
    sg13g2_IOPadInOut16mA u_pad_scl (.pad(pad_i2c_scl), .c2p(1'b0), .c2p_en(i2c_scl_oe), .p2c(i2c_scl_i));
    sg13g2_IOPadInOut16mA u_pad_sda (.pad(pad_i2c_sda), .c2p(1'b0), .c2p_en(i2c_sda_oe), .p2c(i2c_sda_i));
    sg13g2_IOPadInOut16mA u_pad_sio (.pad(pad_sim_io),  .c2p(1'b0), .c2p_en(sim_io_oe),  .p2c(sim_io_i));
    sg13g2_IOPadIn u_pad_sdet      (.pad(pad_sim_det), .p2c(sim_det));
    sg13g2_IOPadOut16mA u_pad_sclk (.pad(pad_sim_clk),     .c2p(sim_clk));
    sg13g2_IOPadOut16mA u_pad_srst (.pad(pad_sim_rst_n),   .c2p(sim_rst_n));
    sg13g2_IOPadOut16mA u_pad_svcc (.pad(pad_sim_vcc_en),  .c2p(sim_vcc_en));
    sg13g2_IOPadOut16mA u_pad_s3v0 (.pad(pad_sim_vcc_3v0), .c2p(sim_vcc_3v0));

    // Power & Ground ESD Clamp Ring (2x core VDD/VSS + 2x IO IOVDD/IOVSS)
    sg13g2_IOPadVdd   u_vdd_n ();  sg13g2_IOPadVss   u_vss_n ();
    sg13g2_IOPadVdd   u_vdd_s ();  sg13g2_IOPadVss   u_vss_s ();
    sg13g2_IOPadIOVdd u_iovdd_e (); sg13g2_IOPadIOVss u_iovss_e ();
    sg13g2_IOPadIOVdd u_iovdd_w (); sg13g2_IOPadIOVss u_iovss_w ();
`else
    // Behavioral pass-through pad model for RTL simulation
    assign clk_bb          = pad_clk_bb;
    assign clk_aon         = pad_clk_aon;
    assign clk_hf_128m     = pad_clk_hf_128m;
    assign rst_n           = pad_rst_n;
    assign boot_sel        = pad_boot_sel;
    assign dft_scan_en     = pad_dft_scan_en;
    assign wake_in         = pad_wake_in;
    assign ext_irq         = pad_ext_irq;
    assign host_sclk       = pad_host_sclk;
    assign host_cs_n       = pad_host_cs_n;
    assign host_mosi       = pad_host_mosi;
    assign pad_host_miso   = host_miso;
    assign pad_spi_m_sclk  = spi_m_sclk;
    assign pad_spi_m_mosi  = spi_m_mosi;
    assign spi_m_miso      = pad_spi_m_miso;
    assign pad_spi_m_cs_n  = spi_m_cs_n[1:0];
    assign pad_i2c_scl     = i2c_scl_oe ? 1'b0 : 1'bz;
    assign i2c_scl_i       = pad_i2c_scl;
    assign pad_i2c_sda     = i2c_sda_oe ? 1'b0 : 1'bz;
    assign i2c_sda_i       = pad_i2c_sda;
    assign pad_sim_clk     = sim_clk;
    assign pad_sim_rst_n   = sim_rst_n;
    assign pad_sim_vcc_en  = sim_vcc_en;
    assign pad_sim_vcc_3v0 = sim_vcc_3v0;
    assign pad_sim_io      = sim_io_oe ? 1'b0 : 1'bz;
    assign sim_io_i        = pad_sim_io;
    assign sim_det         = pad_sim_det;
    assign pad_pwm         = pwm_o;
    assign pad_pmu_rf_en   = pmu_rf_en;
    assign pad_pmu_rx_en   = pmu_rx_en;
    assign pad_pmu_tx_en   = pmu_tx_en;
    assign pad_rf_gain     = rf_gain_ctrl;
    assign pad_rf_band     = rf_band_sel;
    assign pad_ble_tx_en   = ble_tx_en;
    assign pad_ble_tx_bit  = ble_tx_bit;
    assign ble_rx_bit      = pad_ble_rx_bit;
    assign pad_aud_bclk     = aud_bclk;
    assign pad_aud_lrclk    = aud_lrclk;
    assign pad_aud_sdata    = aud_sdata;
    assign pad_gps_pwr_en   = gps_pwr_en;
    assign gps_1pps_in      = pad_gps_1pps_in;
    assign pad_gps_1pps_out = gps_1pps_out;
    assign pad_uart0_tx     = uart0_tx;
    assign uart0_rx         = pad_uart0_rx;
    assign pad_uart1_tx     = uart1_tx;
    assign uart1_rx         = pad_uart1_rx;
    assign pad_uart1_rts    = uart1_rts;
    assign uart1_cts        = pad_uart1_cts;
`endif

    genvar gi;
    generate
        for (gi = 0; gi < 8; gi = gi + 1) begin : gen_gpio_pads
            assign pad_gpio[gi] = gpio_oe[gi] ? gpio_out[gi] : 1'bz;
            assign gpio_in[gi]  = pad_gpio[gi];
        end
    endgenerate
    assign gpio_in[15:8] = 8'd0;

    lte_iot_soc_top u_core (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (clk_hf_128m),
        .rst_n          (rst_n),
        .boot_sel_i     (boot_sel),
        .dft_scan_en_i  (dft_scan_en),
        .host_spi_sclk  (host_sclk),
        .host_spi_cs_n  (host_cs_n),
        .host_spi_mosi  (host_mosi),
        .host_spi_miso  (host_miso),
        .wake_in        (wake_in),
        .ext_irq_i      (ext_irq),
        .pmu_bb_pwr_en  (),
        .pmu_bb_iso_en  (),
        .pmu_bb_ret_en  (),
        .pmu_rf_en      (pmu_rf_en),
        .pmu_rx_en      (pmu_rx_en),
        .pmu_tx_en      (pmu_tx_en),
        .iq_rx_valid    (1'b0),
        .iq_rx_i        (10'sd0),
        .iq_rx_q        (10'sd0),
        .iq_tx_valid    (),
        .iq_tx_i        (),
        .iq_tx_q        (),
        .rf_gain_ctrl   (rf_gain_ctrl),
        .rf_band_sel    (rf_band_sel),
        .rf_ant_sw      (),
        .sim_clk_o      (sim_clk),
        .sim_rst_n_o    (sim_rst_n),
        .sim_vcc_en_o   (sim_vcc_en),
        .sim_vcc_3v0_o  (sim_vcc_3v0),
        .sim_io_i       (sim_io_i),
        .sim_io_oe      (sim_io_oe),
        .sim_det_i      (sim_det),
        .ble_tx_en_o    (ble_tx_en),
        .ble_tx_bit_o   (ble_tx_bit),
        .ble_tx_valid_o (),
        .ble_ch_o       (),
        .ble_rx_bit_i   (ble_rx_bit),
        .ble_rx_valid_i (1'b1),
        .aud_bclk_o     (aud_bclk),
        .aud_lrclk_o    (aud_lrclk),
        .aud_sdata_o    (aud_sdata),
        .gpio_in        (gpio_in),
        .gpio_out       (gpio_out),
        .gpio_oe        (gpio_oe),
        .i2c_scl_i      (i2c_scl_i),
        .i2c_scl_oe     (i2c_scl_oe),
        .i2c_sda_i      (i2c_sda_i),
        .i2c_sda_oe     (i2c_sda_oe),
        .spi_m_sclk     (spi_m_sclk),
        .spi_m_mosi     (spi_m_mosi),
        .spi_m_miso     (spi_m_miso),
        .spi_m_cs_n     (spi_m_cs_n),
        .pwm_o          (pwm_o),
        .ext_wb_cyc_o   (),
        .ext_wb_stb_o   (),
        .ext_wb_we_o    (),
        .ext_wb_sel_o   (),
        .ext_wb_adr_o   (),
        .ext_wb_dat_o   (),
        .ext_wb_dat_i   (32'd0),
        .ext_wb_ack_i   (1'b1),
        .gps_pwr_en_o   (gps_pwr_en),
        .gps_rf_valid_i (1'b0),
        .gps_rf_i_i     (1'b0),
        .gps_1pps_i     (gps_1pps_in),
        .gps_1pps_o     (gps_1pps_out),
        .uart0_tx_o     (uart0_tx),
        .uart0_rx_i     (uart0_rx),
        .uart1_tx_o     (uart1_tx),
        .uart1_rx_i     (uart1_rx),
        .uart1_rts_o    (uart1_rts),
        .uart1_cts_i    (uart1_cts),
        .tcxo_en_o      (),
        .pll_en_o       (),
        .cpu_sleeping_o (),
        .cpu_halted_o   (),
        .test_done_o    (),
        .test_result_o  ()
    );

endmodule
