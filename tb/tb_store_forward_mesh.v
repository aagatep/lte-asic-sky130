// =============================================================================
// Testbench: tb_store_forward_mesh
// Project:   Lumina-IoT-130 (Off-Grid Store-and-Forward & SIM-less Bring-Up)
// Description:
//   End-to-end RTL verification of SIM-less (`sim_det_i = 0`), base-station-less
//   (no LTE eNodeB NPSS), host-less BLE/LTE-D2D Store-and-Forward Mesh & Node
//   Bring-Up:
//     - Behavioral peer BLE broadcaster injects real whitened + CRC-24 packets
//       on Ch 37 into `ble_rx_bit_i` (Bring-Up frame, Off-Grid SOS, Duplicate)
//     - Monitors forwarded BLE non-connectable packets (`ble_tx_valid_o`) AND
//       forwarded LTE D2D Sidelink OFDM bursts (`iq_tx_valid`) + Band 28 select
// =============================================================================
`timescale 1ns/1ps

module tb_store_forward_mesh;

    reg               clk_bb;
    reg               clk_aon;
    reg               rst_n;

    wire              iq_tx_valid;
    wire signed [9:0] iq_tx_i, iq_tx_q;
    wire [4:0]        rf_band_sel;
    wire [2:0]        rf_ant_sw;

    wire              ble_tx_en, ble_tx_bit, ble_tx_valid;
    wire [5:0]        ble_ch;
    reg               ble_rx_bit;
    reg               ble_rx_valid;

    wire [15:0]       gpio_out;
    wire              cpu_halted, test_done;
    wire [31:0]       test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/mesh_sf_bringup.hex")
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
        .iq_rx_valid    (1'b0),   // NO LTE Base Station present!
        .iq_rx_i        (10'sd0),
        .iq_rx_q        (10'sd0),
        .iq_tx_valid    (iq_tx_valid),
        .iq_tx_i        (iq_tx_i),
        .iq_tx_q        (iq_tx_q),
        .rf_gain_ctrl   (),
        .rf_band_sel    (rf_band_sel),
        .rf_ant_sw      (rf_ant_sw),
        .sim_clk_o      (),
        .sim_rst_n_o    (),
        .sim_vcc_en_o   (),
        .sim_vcc_3v0_o  (),
        .sim_io_i       (1'b1),
        .sim_io_oe      (),
        .sim_det_i      (1'b0),   // NO Nano-SIM inserted!
        .ble_tx_en_o    (ble_tx_en),
        .ble_tx_bit_o   (ble_tx_bit),
        .ble_tx_valid_o (ble_tx_valid),
        .ble_ch_o       (ble_ch),
        .ble_rx_bit_i   (ble_rx_bit),
        .ble_rx_valid_i (ble_rx_valid),
        .aud_bclk_o     (),
        .aud_lrclk_o    (),
        .aud_sdata_o    (),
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
    // Behavioral Off-Grid Peer BLE Beacon Broadcaster (Ch 37, Whitened + CRC24)
    // -------------------------------------------------------------------------
    reg [7:0] peer_pkt [0:31];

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

    task transmit_peer_ble_beacon;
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
            // Ch 37 = 6'b100101 -> wh_seed = {ch[0],ch[1],ch[2],ch[3],ch[4],ch[5],1'b1} = 7'b1010011
            wh  = 7'b1010011;
            crc = 24'h555555;

            // Preamble (8 bits) + Access Address (32 bits) unwhitened LSB-first
            for (k = 0; k < 8; k = k + 1)  send_ble_bit(pre[k]);
            for (k = 0; k < 32; k = k + 1) send_ble_bit(aa[k]);

            // Header0 = 0x42 (ADV_NONCONN_IND, TxAdd=1)
            for (k = 0; k < 8; k = k + 1) begin
                rbit = (k == 1 || k == 6) ? 1'b1 : 1'b0;
                fb   = crc[23] ^ rbit;
                crc  = {crc[22:0], 1'b0} ^ (fb ? 24'h00065B : 24'h000000);
                wbit = wh[6];
                wh   = {wh[5], wh[4], wh[3] ^ wbit, wh[2], wh[1], wh[0], wbit};
                send_ble_bit(rbit ^ wbit);
            end

            // Header1 = Length
            for (k = 0; k < 8; k = k + 1) begin
                rbit = (k < 6) ? plen[k] : 1'b0;
                fb   = crc[23] ^ rbit;
                crc  = {crc[22:0], 1'b0} ^ (fb ? 24'h00065B : 24'h000000);
                wbit = wh[6];
                wh   = {wh[5], wh[4], wh[3] ^ wbit, wh[2], wh[1], wh[0], wbit};
                send_ble_bit(rbit ^ wbit);
            end

            // Payload bytes LSB-first
            for (bi = 0; bi < plen; bi = bi + 1) begin
                for (k = 0; k < 8; k = k + 1) begin
                    rbit = peer_pkt[bi][k];
                    fb   = crc[23] ^ rbit;
                    crc  = {crc[22:0], 1'b0} ^ (fb ? 24'h00065B : 24'h000000);
                    wbit = wh[6];
                    wh   = {wh[5], wh[4], wh[3] ^ wbit, wh[2], wh[1], wh[0], wbit};
                    send_ble_bit(rbit ^ wbit);
                end
            end

            // CRC-24 MSB-first
            for (k = 23; k >= 0; k = k - 1) begin
                rbit = crc[k];
                wbit = wh[6];
                wh   = {wh[5], wh[4], wh[3] ^ wbit, wh[2], wh[1], wh[0], wbit};
                send_ble_bit(rbit ^ wbit);
            end
            repeat (20) @(posedge clk_bb);
        end
    endtask

    // Peer Stimulus Process driven by DUT's GPIO stage handshake
    integer pi;
    initial begin
        ble_rx_bit   = 1'b0;
        ble_rx_valid = 1'b0;
        for (pi = 0; pi < 32; pi = pi + 1)
            peer_pkt[pi] = 8'h00;

        // Stage 1: Wait until unprovisioned node enters passive scan (gpio_out == 1)
        wait (gpio_out[3:0] == 4'd1);
        repeat (40) @(posedge clk_bb);
        for (pi = 0; pi < 32; pi = pi + 1) peer_pkt[pi] = 8'h00;
        // Construct SIM-less Bring-Up Frame (magic="BU", src=0x01, seq=0x01, dst=0xFF, flags=0x7, ttl=3)
        peer_pkt[0]  = 8'h42; peer_pkt[1]  = 8'h55; // "BU"
        peer_pkt[2]  = 8'h01; peer_pkt[3]  = 8'h01; // MsgID (src=1, seq=1)
        peer_pkt[4]  = 8'hFF;                       // Broadcast to unprovisioned node
        peer_pkt[5]  = 8'h73;                       // flags=bringup|ble|lte (0x7), ttl=3
        peer_pkt[6]  = 8'h44;                       // rx_radio=2 (BLE), len=4
        peer_pkt[7]  = 8'h77;                       // Group 0x77
        peer_pkt[8]  = 8'h42;                       // Assigned Node ID = 0x42
        peer_pkt[9]  = 8'h77;                       // Assigned Mesh Group = 0x77
        peer_pkt[10] = 8'd28;                       // Assigned LTE D2D Band = 28
        peer_pkt[11] = 8'h01;                       // D2D Sidelink enable
        transmit_peer_ble_beacon(6'd16);

        // Stage 2A: Wait for gpio_out == 2 -> send Off-Grid SOS message (TTL=3)
        wait (gpio_out[3:0] == 4'd2);
        repeat (40) @(posedge clk_bb);
        peer_pkt[0]  = 8'h4D; peer_pkt[1]  = 8'h53; // "MS"
        peer_pkt[2]  = 8'h11; peer_pkt[3]  = 8'h01; // MsgID (src=0x11, seq=1)
        peer_pkt[4]  = 8'hFF;                       // Broadcast
        peer_pkt[5]  = 8'hB3;                       // flags=urgent|ble|lte (0xB), ttl=3
        peer_pkt[6]  = 8'h4B;                       // rx_radio=2 (BLE), len=11
        peer_pkt[7]  = 8'h77;
        peer_pkt[8]  = "S"; peer_pkt[9]  = "O"; peer_pkt[10] = "S"; peer_pkt[11] = ":";
        peer_pkt[12] = "O"; peer_pkt[13] = "F"; peer_pkt[14] = "F"; peer_pkt[15] = "G";
        peer_pkt[16] = "R"; peer_pkt[17] = "I"; peer_pkt[18] = "D"; peer_pkt[19] = 8'h00;
        transmit_peer_ble_beacon(6'd20);

        // Stage 2B: Wait for gpio_out == 3 -> retransmit EXACT SAME duplicate packet!
        wait (gpio_out[3:0] == 4'd3);
        repeat (40) @(posedge clk_bb);
        transmit_peer_ble_beacon(6'd20);
    end

    // Monitor forwarded LTE D2D OFDM bursts & BLE forwarded packets
    integer lte_d2d_iq_cnt, ble_fwd_bits_cnt;
    always @(posedge clk_bb) begin
        if (iq_tx_valid)  lte_d2d_iq_cnt   = lte_d2d_iq_cnt + 1;
        if (ble_tx_valid) ble_fwd_bits_cnt = ble_fwd_bits_cnt + 1;
    end

    integer cyc;
    initial begin
        $dumpfile("build/tb_store_forward_mesh.vcd");
        $dumpvars(0, tb_store_forward_mesh);

        rst_n            = 1'b0;
        lte_d2d_iq_cnt   = 0;
        ble_fwd_bits_cnt = 0;
        #500;
        rst_n = 1'b1;

        for (cyc = 0; cyc < 200000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (test_done) begin
                repeat (20) @(posedge clk_bb);
                $display("[TB] Mesh Done in %0d cyc | res=0x%08h | LTE_D2D_IQ=%0d | BLE_FWD_BITS=%0d | BAND=%0d",
                         cyc, test_result, lte_d2d_iq_cnt, ble_fwd_bits_cnt, rf_band_sel);
                if (test_result == 32'h600D5F01 && lte_d2d_iq_cnt >= 274 &&
                    ble_fwd_bits_cnt >= 600 && rf_band_sel == 5'd28) begin
                    $display("[PASS] tb_store_forward_mesh: Off-Grid LTE D2D + BLE Store-and-Forward & SIM-less Bring-Up VERIFIED!");
                    $finish;
                end else begin
                    $display("[FAIL] tb_store_forward_mesh: Check failed!");
                    $fatal(1);
                end
            end
        end

        $display("[FAIL] tb_store_forward_mesh: Simulation timeout! pc=0x%08h gpio=0x%04h ble_rx_st=%0d ble_pkt=%b sf_cnt=%0d lte_iq=%0d ble_tx=%0d",
                 dut.u_cpu.pc, gpio_out, dut.u_ble_radio.rx_state, dut.u_ble_radio.rx_pkt_valid,
                 dut.u_sf_router.stored_cnt, lte_d2d_iq_cnt, ble_fwd_bits_cnt);
        $fatal(1);
    end

endmodule
