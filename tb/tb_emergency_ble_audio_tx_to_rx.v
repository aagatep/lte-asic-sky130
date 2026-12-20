// =============================================================================
// Testbench: tb_emergency_ble_audio_tx_to_rx
// Project:   Lumina-IoT-130 (Standalone Off-Grid 4G/5G LTE-IoT + BLE SoC ASIC)
// Description:
//   DUAL-CHIP STANDALONE EMERGENCY BLE AUDIO BROADCAST PROOF:
//   Instantiates TWO independent live `lte_iot_soc_top` silicon ASICs with
//   ZERO cell towers, ZERO internet, ZERO Nano-SIM, and ZERO BLE pairing:
//     - u_chip_tx (Emergency Voice Broadcaster) running compiled RV32I C
//       firmware `build/emergency_ble_audio_tx.hex`
//     - u_chip_rx (Standalone Audio Receiver) running compiled RV32I C
//       firmware `build/emergency_ble_audio_rx.hex`
//   Channel-Matched 2.4 GHz Over-the-Air BLE Link connects u_chip_tx's
//   `ble_tx_bit_o / ble_tx_valid_o` directly to u_chip_rx's `ble_rx_bit_i /
//   ble_rx_valid_i` ONLY when both chips are tuned to the same BLE BIS
//   channel (`tx_ble_ch == rx_ble_ch == 12`) and `tx_ble_en == 1`.
//   Verifies all 4 whitened + CRC-24 BLE BIS audio frames are received,
//   hardware ADPCM-decoded to 32 signed 16-bit PCM samples, streamed over live
//   I2S (`aud_bclk_o / aud_lrclk_o / aud_sdata_o`), and confirmed on UART0!
// =============================================================================
`timescale 1ns/1ps

module tb_emergency_ble_audio_tx_to_rx;

    reg clk_bb;
    reg clk_aon;
    reg rst_n;

    // Chip A (Emergency BLE Audio TX Broadcaster) Signals
    wire        tx_ble_en, tx_ble_bit, tx_ble_valid;
    wire [5:0]  tx_ble_ch;
    wire [15:0] tx_gpio_out;
    wire        tx_done;
    wire [31:0] tx_result;

    // Chip B (Standalone BLE Audio RX Receiver) Signals
    wire [5:0]  rx_ble_ch;
    wire        rx_aud_bclk, rx_aud_lrclk, rx_aud_sdata;
    wire [15:0] rx_gpio_out;
    wire        rx_uart0_tx;
    wire        rx_done;
    wire [31:0] rx_result;

    // Channel-Matched Over-the-Air 2.4 GHz BLE GFSK Link
    wire ble_ch_match = tx_ble_en && (tx_ble_ch == rx_ble_ch) && (tx_ble_ch == 6'd12);
    wire air_ble_valid = tx_ble_valid & ble_ch_match;
    wire air_ble_bit   = ble_ch_match ? tx_ble_bit : 1'b0;

    // -------------------------------------------------------------------------
    // CHIP A: Standalone Emergency BLE Audio Broadcaster
    // -------------------------------------------------------------------------
    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/emergency_ble_audio_tx.hex")
    ) u_chip_tx (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (1'b0),
        .rst_n          (rst_n),
        .boot_sel_i     (1'b0),
        .dft_scan_en_i  (1'b0),
        .host_spi_sclk  (1'b0), .host_spi_cs_n (1'b1), .host_spi_mosi (1'b0), .host_spi_miso (),
        .wake_in        (1'b1), .ext_irq_i (1'b0),
        .pmu_bb_pwr_en  (), .pmu_bb_iso_en (), .pmu_bb_ret_en (),
        .pmu_rf_en      (), .pmu_rx_en     (), .pmu_tx_en     (),
        .iq_rx_valid    (1'b0), .iq_rx_i (10'sd0), .iq_rx_q (10'sd0),
        .iq_tx_valid    (), .iq_tx_i (), .iq_tx_q (),
        .rf_gain_ctrl   (), .rf_band_sel (), .rf_ant_sw (),
        .sim_clk_o      (), .sim_rst_n_o (), .sim_vcc_en_o (), .sim_vcc_3v0_o (),
        .sim_io_i       (1'b1), .sim_io_oe (), .sim_det_i (1'b0), // NO SIM!
        .ble_tx_en_o    (tx_ble_en),
        .ble_tx_bit_o   (tx_ble_bit),
        .ble_tx_valid_o (tx_ble_valid),
        .ble_ch_o       (tx_ble_ch),
        .ble_rx_bit_i   (1'b0),
        .ble_rx_valid_i (1'b0),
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
    // CHIP B: Standalone Emergency BLE Audio Receiver (BIS -> ADPCM -> I2S Out)
    // -------------------------------------------------------------------------
    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/emergency_ble_audio_rx.hex")
    ) u_chip_rx (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (1'b0),
        .rst_n          (rst_n),
        .boot_sel_i     (1'b0),
        .dft_scan_en_i  (1'b0),
        .host_spi_sclk  (1'b0), .host_spi_cs_n (1'b1), .host_spi_mosi (1'b0), .host_spi_miso (),
        .wake_in        (1'b1), .ext_irq_i (1'b0),
        .pmu_bb_pwr_en  (), .pmu_bb_iso_en (), .pmu_bb_ret_en (),
        .pmu_rf_en      (), .pmu_rx_en     (), .pmu_tx_en     (),
        .iq_rx_valid    (1'b0), .iq_rx_i (10'sd0), .iq_rx_q (10'sd0),
        .iq_tx_valid    (), .iq_tx_i (), .iq_tx_q (),
        .rf_gain_ctrl   (), .rf_band_sel (), .rf_ant_sw (),
        .sim_clk_o      (), .sim_rst_n_o (), .sim_vcc_en_o (), .sim_vcc_3v0_o (),
        .sim_io_i       (1'b1), .sim_io_oe (), .sim_det_i (1'b0), // NO SIM!
        .ble_tx_en_o    (), .ble_tx_bit_o (), .ble_tx_valid_o (),
        .ble_ch_o       (rx_ble_ch),
        .ble_rx_bit_i   (air_ble_bit),
        .ble_rx_valid_i (air_ble_valid),
        .aud_bclk_o     (rx_aud_bclk),
        .aud_lrclk_o    (rx_aud_lrclk),
        .aud_sdata_o    (rx_aud_sdata),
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

    // Monitor OTA BLE BIS bits transmitted and Chip-B I2S speaker audio output
    integer ota_ble_bits, i2s_bclk_cnt, i2s_sdata_ones;
    reg signed [15:0] tb_pcm_max, tb_pcm_min;
    reg     bclk_d;
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            ota_ble_bits   <= 0;
            i2s_bclk_cnt   <= 0;
            i2s_sdata_ones <= 0;
            tb_pcm_max     <= -16'sd32768;
            tb_pcm_min     <= 16'sd32767;
            bclk_d         <= 1'b0;
        end else begin
            if (air_ble_valid) ota_ble_bits <= ota_ble_bits + 1;
            bclk_d <= rx_aud_bclk;
            if (rx_aud_bclk && !bclk_d) begin
                i2s_bclk_cnt <= i2s_bclk_cnt + 1;
                if (rx_aud_sdata) i2s_sdata_ones <= i2s_sdata_ones + 1;
            end
            if (u_chip_rx.u_ble_radio.dec_pcm_out > tb_pcm_max)
                tb_pcm_max <= u_chip_rx.u_ble_radio.dec_pcm_out;
            if (u_chip_rx.u_ble_radio.dec_pcm_out < tb_pcm_min)
                tb_pcm_min <= u_chip_rx.u_ble_radio.dec_pcm_out;
        end
    end

    // Decode Chip B's UART0 terminal status ("BLE_AUD_OK!\n")
    reg [7:0] u0_str [0:11];
    integer   u0_ok, ui, bi;
    initial begin
        u0_ok = 0;
        wait (rst_n === 1'b1);
        for (ui = 0; ui < 12; ui = ui + 1) begin
            wait (rx_uart0_tx === 1'b0);
            repeat (8) @(posedge clk_bb);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                repeat (16) @(posedge clk_bb);
                u0_str[ui][bi] = rx_uart0_tx;
            end
            repeat (16) @(posedge clk_bb);
        end
        if (u0_str[0] == "B" && u0_str[1] == "L" && u0_str[2] == "E" &&
            u0_str[3] == "_" && u0_str[4] == "A" && u0_str[5] == "U" &&
            u0_str[6] == "D" && u0_str[7] == "_" && u0_str[8] == "O" &&
            u0_str[9] == "K" && u0_str[10] == "!" && u0_str[11] == 8'h0A) begin
            u0_ok = 1;
            $display("[TB] Chip-B UART0 Emergency Audio Terminal Decoded: 'BLE_AUD_OK!'");
        end
    end

    integer cyc;
    initial begin
        $dumpfile("build/tb_emergency_ble_audio_tx_to_rx.vcd");
        $dumpvars(0, tb_emergency_ble_audio_tx_to_rx);

        rst_n = 1'b0;
        repeat (8) @(posedge clk_bb);
        rst_n = 1'b1;

        for (cyc = 0; cyc < 100000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (tx_done && rx_done) begin
                repeat (20) @(posedge clk_bb);
                $display("[TB] Dual-Chip BLE Audio Done in %0d cyc | TX=0x%08x | RX=0x%08x | OTA_BITS=%0d | PCM=[%0d..%0d] | I2S_BCLK=%0d (SDATA_1s=%0d) | UART0_OK=%0d",
                         cyc, tx_result, rx_result, ota_ble_bits, tb_pcm_min, tb_pcm_max, i2s_bclk_cnt, i2s_sdata_ones, u0_ok);
                if (tx_result === 32'h600D_B1E1 &&
                    rx_result === 32'h600D_B1E2 &&
                    ota_ble_bits >= 500 &&
                    i2s_bclk_cnt >= 256 &&
                    i2s_sdata_ones > 20 &&
                    rx_gpio_out === 16'h00FF &&
                    u0_ok == 1) begin
                    $display("[PASS] tb_emergency_ble_audio_tx_to_rx: Standalone Dual-Chip Off-Grid BLE Audio Broadcast VERIFIED!");
                end else begin
                    $display("[FAIL] tb_emergency_ble_audio_tx_to_rx failed assertions!");
                end
                $finish;
            end
        end

        $display("[FAIL] tb_emergency_ble_audio_tx_to_rx TIMED OUT! tx_done=%b (0x%08x) rx_done=%b (0x%08x) ota_bits=%0d",
                 tx_done, tx_result, rx_done, rx_result, ota_ble_bits);
        $finish;
    end

endmodule
