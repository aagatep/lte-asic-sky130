// =============================================================================
// Testbench: tb_pseudo_host_lte_ble
// Project:   Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Full-Chip RTL + Bare-Metal RV32I Co-Simulation verifying:
//     1. LTE Pseudo-Basestation (eNodeB) Mode:
//        - Monitors Band-12 & Band-28 LTE-M 6-PRB OFDM I/Q Downlink bursts
//          (MIB/SIB1 encrypted via AES-128, RRC-ACK, and BLE-sensor LTE relay).
//        - Injects a simulated remote LTE UE Uplink RACH I/Q burst into iq_rx.
//     2. BLE Pseudo-Hosting (BLE Environmental Sensor Collector):
//        - Simulates an external BLE Temperature/Humidity/Battery sensor
//          transmitting 2 authentic whitened + CRC-24 ADV_NONCONN_IND beacons
//          on Ch 37 (`AA=0x8E89BED6`).
//        - Verifies SoC transmits a BLE Pseudo-Host Sync/ACK Beacon & I2S BIS
//          audio stream, and bridges the BLE sensor telemetry to LTE!
// =============================================================================
`timescale 1ns/1ps

module tb_pseudo_host_lte_ble;

    reg                clk_bb;
    reg                clk_aon;
    reg                rst_n;
    reg                iq_rx_valid;
    reg  signed [9:0]  iq_rx_i, iq_rx_q;
    wire               iq_tx_valid;
    wire signed [9:0]  iq_tx_i, iq_tx_q;
    wire [4:0]         rf_band_sel;
    wire               ble_tx_en, ble_tx_bit, ble_tx_valid;
    wire [5:0]         ble_ch;
    reg                ble_rx_bit, ble_rx_valid;
    wire               aud_bclk, aud_lrclk, aud_sdata;
    wire [15:0]        gpio_out;
    wire               cpu_halted, test_done;
    wire [31:0]        test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/pseudo_host_lte_ble_test.hex")
    ) dut (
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
        .pmu_bb_pwr_en  (),
        .pmu_bb_iso_en  (),
        .pmu_bb_ret_en  (),
        .pmu_rf_en      (),
        .pmu_rx_en      (),
        .pmu_tx_en      (),
        .iq_rx_valid    (iq_rx_valid),
        .iq_rx_i        (iq_rx_i),
        .iq_rx_q        (iq_rx_q),
        .iq_tx_valid    (iq_tx_valid),
        .iq_tx_i        (iq_tx_i),
        .iq_tx_q        (iq_tx_q),
        .rf_gain_ctrl   (),
        .rf_band_sel    (rf_band_sel),
        .rf_ant_sw      (),
        .sim_clk_o      (),
        .sim_rst_n_o    (),
        .sim_vcc_en_o   (),
        .sim_vcc_3v0_o  (),
        .sim_io_i       (1'b1),
        .sim_io_oe      (),
        .sim_det_i      (1'b0),
        .ble_tx_en_o    (ble_tx_en),
        .ble_tx_bit_o   (ble_tx_bit),
        .ble_tx_valid_o (ble_tx_valid),
        .ble_ch_o       (ble_ch),
        .ble_rx_bit_i   (ble_rx_bit),
        .ble_rx_valid_i (ble_rx_valid),
        .aud_bclk_o     (aud_bclk),
        .aud_lrclk_o    (aud_lrclk),
        .aud_sdata_o    (aud_sdata),
        .gpio_in        (16'd0),
        .gpio_out       (gpio_out),
        .gpio_oe        (),
        .i2c_scl_i      (1'b1),
        .i2c_scl_oe     (),
        .i2c_sda_i      (1'b1),
        .i2c_sda_oe     (),
        .spi_m_sclk     (),
        .spi_m_mosi     (),
        .spi_m_miso     (1'b0),
        .spi_m_cs_n     (),
        .pwm_o          (),
        .ext_wb_cyc_o   (),
        .ext_wb_stb_o   (),
        .ext_wb_we_o    (),
        .ext_wb_sel_o   (),
        .ext_wb_adr_o   (),
        .ext_wb_dat_o   (),
        .ext_wb_dat_i   (32'd0),
        .ext_wb_ack_i   (1'b1),
        .gps_pwr_en_o   (),
        .gps_rf_valid_i (1'b0),
        .gps_rf_i_i     (1'b0),
        .gps_1pps_i     (1'b0),
        .gps_1pps_o     (),
        .uart0_tx_o     (),
        .uart0_rx_i     (1'b1),
        .uart1_tx_o     (),
        .uart1_rx_i     (1'b1),
        .uart1_rts_o    (),
        .uart1_cts_i    (1'b0),
        .tcxo_en_o      (),
        .pll_en_o       (),
        .cpu_sleeping_o (),
        .cpu_halted_o   (cpu_halted),
        .test_done_o    (test_done),
        .test_result_o  (test_result)
    );

    initial clk_bb  = 1'b0;
    always #32.55 clk_bb = ~clk_bb;

    initial clk_aon = 1'b0;
    always #500 clk_aon = ~clk_aon;

    // -------------------------------------------------------------------------
    // Monitor LTE Pseudo-Basestation Downlink I/Q, BLE Host Beacon & I2S Audio
    // -------------------------------------------------------------------------
    integer lte_dl_iq_cnt, ble_host_tx_bits, i2s_bclk_edges;
    reg     saw_band12, saw_band28;
    reg     aud_bclk_d;

    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            lte_dl_iq_cnt    <= 0;
            ble_host_tx_bits <= 0;
            i2s_bclk_edges   <= 0;
            saw_band12       <= 1'b0;
            saw_band28       <= 1'b0;
            aud_bclk_d       <= 1'b0;
        end else begin
            if (iq_tx_valid) begin
                lte_dl_iq_cnt <= lte_dl_iq_cnt + 1;
                if (rf_band_sel == 5'd12) saw_band12 <= 1'b1;
                if (rf_band_sel == 5'd28) saw_band28 <= 1'b1;
            end
            if (ble_tx_valid) ble_host_tx_bits <= ble_host_tx_bits + 1;
            aud_bclk_d <= aud_bclk;
            if (aud_bclk && !aud_bclk_d) i2s_bclk_edges <= i2s_bclk_edges + 1;
        end
    end

    // -------------------------------------------------------------------------
    // Simulated External BLE Environmental Sensor (Ch 37, Whitened + CRC-24)
    // -------------------------------------------------------------------------
    reg [7:0] sensor_pdu [0:31];

    task send_ble_bit;
        input b;
        begin
            @(negedge clk_bb);
            ble_rx_bit   = b;
            ble_rx_valid = 1'b1;
            @(negedge clk_bb);
            ble_rx_valid = 1'b0;
            repeat (2) @(negedge clk_bb);
        end
    endtask

    task send_ble_sensor_beacon;
        input [5:0]  plen;
        reg   [31:0] aa;
        reg   [7:0]  pre;
        reg   [6:0]  wh;
        reg   [23:0] crc;
        reg          fb, wbit, rbit;
        integer      bi, k;
        begin
            aa  = 32'h8E89_BED6;
            pre = 8'hAA;
            wh  = 7'b1010011; // Ch 37 whitening seed
            crc = 24'h555555;

            for (k = 0; k < 8; k = k + 1)  send_ble_bit(pre[k]);
            for (k = 0; k < 32; k = k + 1) send_ble_bit(aa[k]);

            // Header0 = 0x42 (ADV_NONCONN_IND, TxAdd=1)
            for (k = 0; k < 8; k = k + 1) begin
                rbit = (k == 1 || k == 6) ? 1'b1 : 1'b0;
                fb   = crc[23] ^ rbit;
                crc  = {crc[22:0], 1'b0} ^ (fb ? 24'h00065B : 24'h000000);
                wbit = wh[6];
                wh   = {wh[5:0], 1'b0} ^ (wbit ? 7'b0010001 : 7'b0);
                send_ble_bit(rbit ^ wbit);
            end

            // Header1 = plen
            for (k = 0; k < 8; k = k + 1) begin
                rbit = (k < 6) ? plen[k] : 1'b0;
                fb   = crc[23] ^ rbit;
                crc  = {crc[22:0], 1'b0} ^ (fb ? 24'h00065B : 24'h000000);
                wbit = wh[6];
                wh   = {wh[5:0], 1'b0} ^ (wbit ? 7'b0010001 : 7'b0);
                send_ble_bit(rbit ^ wbit);
            end

            // Payload bytes
            for (bi = 0; bi < plen; bi = bi + 1) begin
                for (k = 0; k < 8; k = k + 1) begin
                    rbit = sensor_pdu[bi][k];
                    fb   = crc[23] ^ rbit;
                    crc  = {crc[22:0], 1'b0} ^ (fb ? 24'h00065B : 24'h000000);
                    wbit = wh[6];
                    wh   = {wh[5:0], 1'b0} ^ (wbit ? 7'b0010001 : 7'b0);
                    send_ble_bit(rbit ^ wbit);
                end
            end

            // CRC-24 MSB-first
            for (k = 23; k >= 0; k = k - 1) begin
                rbit = crc[k];
                wbit = wh[6];
                wh   = {wh[5:0], 1'b0} ^ (wbit ? 7'b0010001 : 7'b0);
                send_ble_bit(rbit ^ wbit);
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Stimulus: Remote LTE UE Uplink Burst + 2 External BLE Sensor Beacons
    // -------------------------------------------------------------------------
    integer si;
    initial begin
        iq_rx_valid  = 1'b0;
        iq_rx_i      = 10'sd0;
        iq_rx_q      = 10'sd0;
        ble_rx_bit   = 1'b0;
        ble_rx_valid = 1'b0;
        for (si = 0; si < 32; si = si + 1) sensor_pdu[si] = 8'h00;

        // Stage 1: Remote LTE UE sends Uplink RACH I/Q burst when Pseudo-eNodeB requests
        wait (gpio_out[0] === 1'b1);
        $display("[TB] Remote LTE UE transmitting Uplink RACH I/Q burst into Pseudo-Basestation...");
        for (si = 0; si < 64; si = si + 1) begin
            @(negedge clk_bb);
            iq_rx_valid = 1'b1;
            iq_rx_i     = (si[0]) ? 10'sd220 : -10'sd220;
            iq_rx_q     = (si[1]) ? 10'sd180 : -10'sd180;
        end
        @(negedge clk_bb);
        iq_rx_valid = 1'b0;

        // Stage 2a: External BLE Sensor Packet #1 (Temp=24.5C=0x00F5, RH=58%, Batt=3.62V, Seq=1)
        wait (gpio_out[1] === 1'b1);
        repeat (10) @(negedge clk_bb);
        sensor_pdu[0] = 8'hA1; sensor_pdu[1] = 8'hB2; sensor_pdu[2] = 8'hC3;
        sensor_pdu[3] = 8'hD4; sensor_pdu[4] = 8'hE5; sensor_pdu[5] = 8'hF6;
        sensor_pdu[6] = "S";   sensor_pdu[7] = "N";
        sensor_pdu[8] = 8'h00; sensor_pdu[9] = 8'hF5; // 24.5 C
        sensor_pdu[10] = 8'd58;                        // 58% RH
        sensor_pdu[11] = 8'h01; sensor_pdu[12] = 8'h6A; // 3.62 V
        sensor_pdu[13] = 8'd1;                         // Seq 1
        $display("[TB] External BLE Sensor broadcasting Packet #1 (24.5C, 58%% RH, 3.62V)...");
        send_ble_sensor_beacon(6'd14);

        // Stage 2b: External BLE Sensor Packet #2 (Temp=25.1C=0x00FB, RH=60%, Batt=3.61V, Seq=2)
        wait (gpio_out[2] === 1'b1);
        repeat (10) @(negedge clk_bb);
        sensor_pdu[8] = 8'h00; sensor_pdu[9] = 8'hFB; // 25.1 C
        sensor_pdu[10] = 8'd60;                        // 60% RH
        sensor_pdu[11] = 8'h01; sensor_pdu[12] = 8'h69; // 3.61 V
        sensor_pdu[13] = 8'd2;                         // Seq 2
        $display("[TB] External BLE Sensor broadcasting Packet #2 (25.1C, 60%% RH, 3.61V)...");
        send_ble_sensor_beacon(6'd14);
    end

    integer cyc;
    initial begin
        $dumpfile("build/tb_pseudo_host_lte_ble.vcd");
        $dumpvars(0, tb_pseudo_host_lte_ble);

        rst_n = 1'b0;
        repeat (8) @(posedge clk_bb);
        rst_n = 1'b1;

        for (cyc = 0; cyc < 120000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (test_done) begin
                $display("[TB] Pseudo-Host Done in %0d cyc | res=0x%08x | LTE_DL_IQ=%0d (B12=%b,B28=%b) | BLE_HOST_BITS=%0d | I2S_BCLK=%0d",
                         cyc, test_result, lte_dl_iq_cnt, saw_band12, saw_band28, ble_host_tx_bits, i2s_bclk_edges);
                if (test_result === 32'h600D_4B1E &&
                    lte_dl_iq_cnt >= 384 && saw_band12 && saw_band28 &&
                    ble_host_tx_bits >= 160 && i2s_bclk_edges >= 16) begin
                    $display("[PASS] tb_pseudo_host_lte_ble: LTE Pseudo-Basestation & BLE Sensor Pseudo-Host VERIFIED!");
                    $finish;
                end else begin
                    $display("[FAIL] tb_pseudo_host_lte_ble failed assertions!");
                    $finish;
                end
            end
        end

        $display("[FAIL] tb_pseudo_host_lte_ble TIMED OUT! gpio=0x%04x res=0x%08x", gpio_out, test_result);
        $finish;
    end

endmodule
