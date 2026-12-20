// =============================================================================
// Testbench: tb_emergency_lte_tx_to_rx
// Project:   Lumina-IoT-130 (Standalone Off-Grid 4G/5G LTE-IoT + BLE SoC ASIC)
// Description:
//   DUAL-CHIP STANDALONE COMMUNICATION PROOF (Severe Weather / Grid-Down Mode):
//   Instantiates TWO independent live `lte_iot_soc_top` silicon ASICs with
//   ZERO cellular base station and ZERO Nano-SIM (`sim_det_i = 0`):
//     - u_chip_tx (Central Emergency Broadcast LTE Node) running compiled RV32I
//       C firmware `build/emergency_lte_bcast_tx.hex`
//     - u_chip_rx (Standalone Field Receiver LTE Node) running compiled RV32I
//       C firmware `build/emergency_lte_bcast_rx.hex`
//   Over-the-Air Severe-Weather RF Channel Model connects u_chip_tx's 10-bit
//   OFDM I/Q DAC outputs (`iq_tx_i/q`) -> rain/storm attenuation + additive
//   LFSR storm noise -> u_chip_rx's 10-bit ADC inputs (`iq_rx_i/q`), confirming
//   both chips tune to Band 28 (700 MHz), transmit/receive 2 OFDM bursts via
//   hardware 128-pt IFFT/FFT + 64-state Viterbi, cache in DTN, and output
//   "WX_ALERT_RX!\n" on u_chip_rx's UART0 terminal!
// =============================================================================
`timescale 1ns/1ps

module tb_emergency_lte_tx_to_rx;

    reg clk_bb;
    reg clk_aon;
    reg rst_n;

    // Chip A (Central Broadcast LTE TX) Signals
    wire               tx_iq_valid;
    wire signed [9:0]  tx_iq_i, tx_iq_q;
    wire [4:0]         tx_band_sel;
    wire [15:0]        tx_gpio_out;
    wire               tx_done;
    wire [31:0]        tx_result;

    // Chip B (Field Receiver LTE RX) Signals
    wire               rx_iq_valid;
    wire signed [9:0]  rx_iq_i, rx_iq_q;
    wire [4:0]         rx_band_sel;
    wire [15:0]        rx_gpio_out;
    wire               rx_uart0_tx;
    wire               rx_done;
    wire [31:0]        rx_result;

    // -------------------------------------------------------------------------
    // Severe-Weather Over-the-Air RF Channel Model (Band-Matched + Storm Noise)
    // Only propagates RF energy when BOTH chips are tuned to the same band!
    // Applies ~3 dB rain fade attenuation + deterministic 3-bit AWGN storm noise.
    // -------------------------------------------------------------------------
    reg [15:0] noise_lfsr;
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n)
            noise_lfsr <= 16'hACE1;
        else
            noise_lfsr <= {noise_lfsr[14:0], noise_lfsr[15] ^ noise_lfsr[13] ^ noise_lfsr[12] ^ noise_lfsr[10]};
    end

    wire        band_match = (tx_band_sel == rx_band_sel) && (tx_band_sel == 5'd28);
    wire signed [9:0] storm_n_i = {{7{noise_lfsr[2]}}, noise_lfsr[2:0]}; // -4..+3 LSB storm noise
    wire signed [9:0] storm_n_q = {{7{noise_lfsr[6]}}, noise_lfsr[6:4]};
    // ~0.75x rain-fade amplitude (tx - tx/4) + additive storm noise
    wire signed [9:0] faded_i = tx_iq_i - {{2{tx_iq_i[9]}}, tx_iq_i[9:2]} + storm_n_i;
    wire signed [9:0] faded_q = tx_iq_q - {{2{tx_iq_q[9]}}, tx_iq_q[9:2]} + storm_n_q;

    assign rx_iq_valid = tx_iq_valid & band_match;
    assign rx_iq_i     = band_match ? faded_i : 10'sd0;
    assign rx_iq_q     = band_match ? faded_q : 10'sd0;

    // -------------------------------------------------------------------------
    // CHIP A: Standalone Central Emergency LTE Broadcaster
    // -------------------------------------------------------------------------
    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/emergency_lte_bcast_tx.hex")
    ) u_chip_tx (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (1'b0),
        .rst_n          (rst_n),
        .boot_sel_i     (1'b0),
        .dft_scan_en_i  (1'b0),
        .host_spi_sclk  (1'b0),
        .host_spi_cs_n  (1'b1),
        .host_spi_mosi  (1'b0),
        .host_spi_miso  (),
        .wake_in        (1'b1),
        .ext_irq_i      (1'b0),
        .pmu_bb_pwr_en  (), .pmu_bb_iso_en  (), .pmu_bb_ret_en (),
        .pmu_rf_en      (), .pmu_rx_en      (), .pmu_tx_en     (),
        .iq_rx_valid    (1'b0),
        .iq_rx_i        (10'sd0),
        .iq_rx_q        (10'sd0),
        .iq_tx_valid    (tx_iq_valid),
        .iq_tx_i        (tx_iq_i),
        .iq_tx_q        (tx_iq_q),
        .rf_gain_ctrl   (),
        .rf_band_sel    (tx_band_sel),
        .rf_ant_sw      (),
        .sim_clk_o      (), .sim_rst_n_o (), .sim_vcc_en_o (), .sim_vcc_3v0_o (),
        .sim_io_i       (1'b1), .sim_io_oe (), .sim_det_i (1'b0), // NO SIM!
        .ble_tx_en_o    (), .ble_tx_bit_o (), .ble_tx_valid_o (), .ble_ch_o (),
        .ble_rx_bit_i   (1'b0), .ble_rx_valid_i (1'b0),
        .aud_bclk_o     (), .aud_lrclk_o (), .aud_sdata_o (),
        .gpio_in        (16'd0), .gpio_out (tx_gpio_out), .gpio_oe (),
        .i2c_scl_i      (1'b1), .i2c_scl_oe (), .i2c_sda_i (1'b1), .i2c_sda_oe (),
        .spi_m_sclk     (), .spi_m_mosi (), .spi_m_miso (1'b0), .spi_m_cs_n (),
        .pwm_o          (),
        .ext_wb_cyc_o   (), .ext_wb_stb_o (), .ext_wb_we_o (), .ext_wb_sel_o (),
        .ext_wb_adr_o   (), .ext_wb_dat_o (), .ext_wb_dat_i (32'd0), .ext_wb_ack_i (1'b1),
        .gps_pwr_en_o   (), .gps_rf_valid_i (1'b0), .gps_rf_i_i (1'b0),
        .gps_1pps_i     (1'b0), .gps_1pps_o (),
        .uart0_tx_o     (), .uart0_rx_i (1'b1),
        .uart1_tx_o     (), .uart1_rx_i (1'b1), .uart1_rts_o (), .uart1_cts_i (1'b0),
        .tcxo_en_o      (), .pll_en_o (), .cpu_sleeping_o (), .cpu_halted_o (),
        .test_done_o    (tx_done),
        .test_result_o  (tx_result)
    );

    // -------------------------------------------------------------------------
    // CHIP B: Standalone Field Emergency LTE Receiver
    // -------------------------------------------------------------------------
    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/emergency_lte_bcast_rx.hex")
    ) u_chip_rx (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (1'b0),
        .rst_n          (rst_n),
        .boot_sel_i     (1'b0),
        .dft_scan_en_i  (1'b0),
        .host_spi_sclk  (1'b0),
        .host_spi_cs_n  (1'b1),
        .host_spi_mosi  (1'b0),
        .host_spi_miso  (),
        .wake_in        (1'b1),
        .ext_irq_i      (1'b0),
        .pmu_bb_pwr_en  (), .pmu_bb_iso_en  (), .pmu_bb_ret_en (),
        .pmu_rf_en      (), .pmu_rx_en      (), .pmu_tx_en     (),
        .iq_rx_valid    (rx_iq_valid),
        .iq_rx_i        (rx_iq_i),
        .iq_rx_q        (rx_iq_q),
        .iq_tx_valid    (),
        .iq_tx_i        (),
        .iq_tx_q        (),
        .rf_gain_ctrl   (),
        .rf_band_sel    (rx_band_sel),
        .rf_ant_sw      (),
        .sim_clk_o      (), .sim_rst_n_o (), .sim_vcc_en_o (), .sim_vcc_3v0_o (),
        .sim_io_i       (1'b1), .sim_io_oe (), .sim_det_i (1'b0), // NO SIM!
        .ble_tx_en_o    (), .ble_tx_bit_o (), .ble_tx_valid_o (), .ble_ch_o (),
        .ble_rx_bit_i   (1'b0), .ble_rx_valid_i (1'b0),
        .aud_bclk_o     (), .aud_lrclk_o (), .aud_sdata_o (),
        .gpio_in        (16'd0), .gpio_out (rx_gpio_out), .gpio_oe (),
        .i2c_scl_i      (1'b1), .i2c_scl_oe (), .i2c_sda_i (1'b1), .i2c_sda_oe (),
        .spi_m_sclk     (), .spi_m_mosi (), .spi_m_miso (1'b0), .spi_m_cs_n (),
        .pwm_o          (),
        .ext_wb_cyc_o   (), .ext_wb_stb_o (), .ext_wb_we_o (), .ext_wb_sel_o (),
        .ext_wb_adr_o   (), .ext_wb_dat_o (), .ext_wb_dat_i (32'd0), .ext_wb_ack_i (1'b1),
        .gps_pwr_en_o   (), .gps_rf_valid_i (1'b0), .gps_rf_i_i (1'b0),
        .gps_1pps_i     (1'b0), .gps_1pps_o (),
        .uart0_tx_o     (rx_uart0_tx), .uart0_rx_i (1'b1),
        .uart1_tx_o     (), .uart1_rx_i (1'b1), .uart1_rts_o (), .uart1_cts_i (1'b0),
        .tcxo_en_o      (), .pll_en_o (), .cpu_sleeping_o (), .cpu_halted_o (),
        .test_done_o    (rx_done),
        .test_result_o  (rx_result)
    );

    initial clk_bb  = 1'b0;
    always #32.55 clk_bb = ~clk_bb;

    initial clk_aon = 1'b0;
    always #500 clk_aon = ~clk_aon;

    // Count over-the-air OFDM I/Q samples delivered through severe-weather channel
    integer ota_iq_samples;
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n)
            ota_iq_samples <= 0;
        else if (rx_iq_valid)
            ota_iq_samples <= ota_iq_samples + 1;
    end

    // Decode Chip B's UART0 local emergency alert banner ("WX_ALERT_RX!\n")
    reg [7:0] u0_str [0:12];
    integer   u0_ok, ui, bi;
    initial begin
        u0_ok = 0;
        wait (rst_n === 1'b1);
        for (ui = 0; ui < 13; ui = ui + 1) begin
            wait (rx_uart0_tx === 1'b0);
            repeat (8) @(posedge clk_bb);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                repeat (16) @(posedge clk_bb);
                u0_str[ui][bi] = rx_uart0_tx;
            end
            repeat (16) @(posedge clk_bb);
        end
        if (u0_str[0] == "W" && u0_str[1] == "X" && u0_str[2] == "_" &&
            u0_str[3] == "A" && u0_str[4] == "L" && u0_str[5] == "E" &&
            u0_str[6] == "R" && u0_str[7] == "T" && u0_str[8] == "_" &&
            u0_str[9] == "R" && u0_str[10] == "X" && u0_str[11] == "!" &&
            u0_str[12] == 8'h0A) begin
            u0_ok = 1;
            $display("[TB] Chip-B UART0 Emergency Terminal Decoded: 'WX_ALERT_RX!'");
        end
    end

    integer cyc;
    initial begin
        $dumpfile("build/tb_emergency_lte_tx_to_rx.vcd");
        $dumpvars(0, tb_emergency_lte_tx_to_rx);

        rst_n = 1'b0;
        repeat (8) @(posedge clk_bb);
        rst_n = 1'b1;

        for (cyc = 0; cyc < 100000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (tx_done && rx_done) begin
                repeat (20) @(posedge clk_bb);
                $display("[TB] Dual-Chip LTE Broadcast Done in %0d cyc | TX=0x%08x | RX=0x%08x | OTA_IQ=%0d | UART0_OK=%0d",
                         cyc, tx_result, rx_result, ota_iq_samples, u0_ok);
                if (tx_result === 32'h600D_17E1 &&
                    rx_result === 32'h600D_17E2 &&
                    ota_iq_samples >= 270 &&
                    rx_gpio_out === 16'h00FF &&
                    u0_ok == 1) begin
                    $display("[PASS] tb_emergency_lte_tx_to_rx: Standalone Dual-Chip Off-Grid LTE Broadcast VERIFIED!");
                end else begin
                    $display("[FAIL] tb_emergency_lte_tx_to_rx failed assertions!");
                end
                $finish;
            end
        end

        $display("[FAIL] tb_emergency_lte_tx_to_rx TIMED OUT! tx_done=%b (0x%08x) rx_done=%b (0x%08x) ota_iq=%0d",
                 tx_done, tx_result, rx_done, rx_result, ota_iq_samples);
        $finish;
    end

endmodule
