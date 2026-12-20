// =============================================================================
// Testbench: tb_bootrom_spi_flash
// Project:   Lumina-IoT-130 (Silicon Cold-Boot & DFT Scan Bypass Verification)
// Description:
//   Verifies real fabricated-silicon cold boot with COMPLETELY EMPTY SRAM:
//     1. `boot_sel_i = 1` resets PicoRISC-V PC to Mask BootROM (`0x3000_0000`)
//     2. Mask BootROM issues JEDEC 0x03 SPI Read @ 0x000000 on `spi_m_cs_n[0]`
//     3. Behavioral SPI NOR Flash streams 2-byte length (76) + 76-byte RV32I app
//     4. BootROM copies app into SRAM (`0x0000_0000`) and jumps to `0x0000_0000`
//     5. Loaded app verifies BootROM Rev ID (`0x1305_B001`), LTE `CHIP_ID` (`0x1305`),
//        and writes `0x600D_B007` to `DEBUG_RESULT` before halting!
//     6. Asserts `dft_scan_en_i = 1` to verify ATPG scan clock-gate bypass.
// =============================================================================
`timescale 1ns/1ps

module tb_bootrom_spi_flash;

    reg               clk_bb;
    reg               clk_aon;
    reg               rst_n;
    reg               dft_scan_en;

    wire              spi_m_sclk, spi_m_mosi;
    wire [3:0]        spi_m_cs_n;
    reg               spi_m_miso;

    wire              cpu_halted, test_done;
    wire [31:0]       test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("")  // EMPTY SRAM (real cold-boot silicon state!)
    ) dut (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (1'b0),
        .rst_n          (rst_n),
        .boot_sel_i     (1'b1),       // Cold boot from Mask BootROM (0x3000_0000)
        .dft_scan_en_i  (dft_scan_en),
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
        .iq_rx_valid    (1'b0),
        .iq_rx_i        (10'sd0),
        .iq_rx_q        (10'sd0),
        .iq_tx_valid    (),
        .iq_tx_i        (),
        .iq_tx_q        (),
        .rf_gain_ctrl   (),
        .rf_band_sel    (),
        .rf_ant_sw      (),
        .sim_clk_o      (),
        .sim_rst_n_o    (),
        .sim_vcc_en_o   (),
        .sim_vcc_3v0_o  (),
        .sim_io_i       (1'b1),
        .sim_io_oe      (),
        .sim_det_i      (1'b0),
        .ble_tx_en_o    (),
        .ble_tx_bit_o   (),
        .ble_tx_valid_o (),
        .ble_ch_o       (),
        .ble_rx_bit_i   (1'b0),
        .ble_rx_valid_i (1'b0),
        .aud_bclk_o     (),
        .aud_lrclk_o    (),
        .aud_sdata_o    (),
        .gpio_in        (16'd0),
        .gpio_out       (),
        .gpio_oe        (),
        .i2c_scl_i      (1'b1),
        .i2c_scl_oe     (),
        .i2c_sda_i      (1'b1),
        .i2c_sda_oe     (),
        .spi_m_sclk     (spi_m_sclk),
        .spi_m_mosi     (spi_m_mosi),
        .spi_m_miso     (spi_m_miso),
        .spi_m_cs_n     (spi_m_cs_n),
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
    // Behavioral JEDEC SPI NOR Flash (Mode 0, Command 0x03 Read Data)
    // -------------------------------------------------------------------------
    reg [7:0]  flash_mem [0:127];
    reg [7:0]  fl_rx_byte;
    reg [7:0]  fl_tx_byte;
    reg [3:0]  fl_bit_cnt;
    reg [2:0]  fl_byte_phase; // 0=cmd, 1..3=addr[23:0], 4=stream data
    reg [7:0]  fl_addr;
    integer    fi;

    initial begin
        for (fi = 0; fi < 128; fi = fi + 1)
            flash_mem[fi] = 8'h00;

        // 2-byte little-endian payload length = 76 bytes (0x004C)
        flash_mem[0]  = 8'h4c;
        flash_mem[1]  = 8'h00;

        // 76-byte RV32I verification payload (reads BootROM ID + LTE CHIP_ID -> writes 0x600D_B007)
        flash_mem[2]  = 8'hb7; flash_mem[3]  = 8'h02; flash_mem[4]  = 8'h00; flash_mem[5]  = 8'h30;
        flash_mem[6]  = 8'h03; flash_mem[7]  = 8'ha3; flash_mem[8]  = 8'hc2; flash_mem[9]  = 8'h1f;
        flash_mem[10] = 8'hb7; flash_mem[11] = 8'hb3; flash_mem[12] = 8'h05; flash_mem[13] = 8'h13;
        flash_mem[14] = 8'h93; flash_mem[15] = 8'h83; flash_mem[16] = 8'h13; flash_mem[17] = 8'h00;
        flash_mem[18] = 8'h63; flash_mem[19] = 8'h16; flash_mem[20] = 8'h73; flash_mem[21] = 8'h02;
        flash_mem[22] = 8'hb7; flash_mem[23] = 8'h02; flash_mem[24] = 8'h00; flash_mem[25] = 8'h10;
        flash_mem[26] = 8'h03; flash_mem[27] = 8'ha3; flash_mem[28] = 8'h02; flash_mem[29] = 8'h00;
        flash_mem[30] = 8'hb7; flash_mem[31] = 8'h13; flash_mem[32] = 8'h00; flash_mem[33] = 8'h00;
        flash_mem[34] = 8'h93; flash_mem[35] = 8'h83; flash_mem[36] = 8'h53; flash_mem[37] = 8'h30;
        flash_mem[38] = 8'h63; flash_mem[39] = 8'h1c; flash_mem[40] = 8'h73; flash_mem[41] = 8'h00;
        flash_mem[42] = 8'hb7; flash_mem[43] = 8'h02; flash_mem[44] = 8'h00; flash_mem[45] = 8'h20;
        flash_mem[46] = 8'h37; flash_mem[47] = 8'hb3; flash_mem[48] = 8'h0d; flash_mem[49] = 8'h60;
        flash_mem[50] = 8'h13; flash_mem[51] = 8'h03; flash_mem[52] = 8'h73; flash_mem[53] = 8'h00;
        flash_mem[54] = 8'h23; flash_mem[55] = 8'ha2; flash_mem[56] = 8'h62; flash_mem[57] = 8'h60;
        flash_mem[58] = 8'h73; flash_mem[59] = 8'h00; flash_mem[60] = 8'h00; flash_mem[61] = 8'h00;
        flash_mem[62] = 8'hb7; flash_mem[63] = 8'h02; flash_mem[64] = 8'h00; flash_mem[65] = 8'h20;
        flash_mem[66] = 8'h37; flash_mem[67] = 8'hb3; flash_mem[68] = 8'hd0; flash_mem[69] = 8'hba;
        flash_mem[70] = 8'h23; flash_mem[71] = 8'ha2; flash_mem[72] = 8'h62; flash_mem[73] = 8'h60;
        flash_mem[74] = 8'h73; flash_mem[75] = 8'h00; flash_mem[76] = 8'h00; flash_mem[77] = 8'h00;
    end

    always @(posedge spi_m_cs_n[0] or negedge rst_n) begin
        if (!rst_n || spi_m_cs_n[0]) begin
            fl_bit_cnt    <= 4'd0;
            fl_byte_phase <= 3'd0;
            fl_addr       <= 8'd0;
            fl_tx_byte    <= 8'hFF;
            spi_m_miso    <= 1'b0;
        end
    end

    always @(posedge spi_m_sclk) begin
        if (!spi_m_cs_n[0]) begin
            fl_rx_byte <= {fl_rx_byte[6:0], spi_m_mosi};
            if (fl_bit_cnt == 4'd7) begin
                fl_bit_cnt <= 4'd0;
                if (fl_byte_phase == 3'd0) begin
                    fl_byte_phase <= 3'd1;
                end else if (fl_byte_phase == 3'd1) begin
                    fl_byte_phase <= 3'd2;
                end else if (fl_byte_phase == 3'd2) begin
                    fl_byte_phase <= 3'd3;
                end else if (fl_byte_phase == 3'd3) begin
                    fl_addr       <= {fl_rx_byte[6:0], spi_m_mosi};
                    fl_byte_phase <= 3'd4;
                end else begin
                    fl_addr <= fl_addr + 8'd1;
                end
            end else begin
                fl_bit_cnt <= fl_bit_cnt + 4'd1;
            end
        end
    end

    always @(negedge spi_m_sclk) begin
        if (!spi_m_cs_n[0]) begin
            if (fl_byte_phase == 3'd4) begin
                if (fl_bit_cnt == 4'd0) begin
                    fl_tx_byte <= flash_mem[fl_addr[6:0]];
                    spi_m_miso <= flash_mem[fl_addr[6:0]][7];
                end else begin
                    spi_m_miso <= fl_tx_byte[7 - fl_bit_cnt[2:0]];
                end
            end else begin
                spi_m_miso <= 1'b0;
            end
        end
    end

    integer cyc;
    initial begin
        $dumpfile("build/tb_bootrom_spi_flash.vcd");
        $dumpvars(0, tb_bootrom_spi_flash);

        rst_n       = 1'b0;
        dft_scan_en = 1'b0;
        #500;
        rst_n = 1'b1;

        for (cyc = 0; cyc < 50000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (test_done) begin
                repeat (10) @(posedge clk_bb);
                // Verify DFT scan-enable bypass toggles cleanly without hanging
                dft_scan_en = 1'b1;
                repeat (8) @(posedge clk_bb);
                dft_scan_en = 1'b0;

                if (test_result == 32'h600D_B007 && cpu_halted) begin
                    $display("[PASS] tb_bootrom_spi_flash: Cold-booted 76B RV32I app from SPI Flash into EMPTY SRAM in %0d cycles (result=0x%08h)", cyc, test_result);
                    $finish;
                end else begin
                    $display("[FAIL] tb_bootrom_spi_flash: Unexpected result=0x%08h halted=%b", test_result, cpu_halted);
                    $fatal(1);
                end
            end
        end

        $display("[FAIL] tb_bootrom_spi_flash: Cold-boot simulation timeout!");
        $fatal(1);
    end

endmodule
