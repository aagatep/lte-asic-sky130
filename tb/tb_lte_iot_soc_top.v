// =============================================================================
// Testbench: tb_lte_iot_soc_top
// Project:   Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Full-chip SoC RTL testbench booting compiled RV32I C firmware
//   (`build/sanity_soc_test.hex`) on `picorv32_lite` with behavioral models:
//     - GPIO Loopback (`gpio_in[15:8] = gpio_out[7:0]`)
//     - Open-Drain I2C Slave Responder (ACKs writes & returns 0x5A on reads)
//     - SPI Master Loopback (`spi_m_miso = spi_m_mosi`)
//     - External Wishbone B4 Expansion Slave RAM at `0x4000_0000`
//     - Behavioral ISO/IEC 7816-3 Nano-SIM (4FF) Card Model (emits ATR 3B 9F,
//       receives APDU 0xA0, responds SW1 0x90 with even parity)
//     - Monitors for LTE TX OFDM, Timer PWM, BLE GFSK bitstream & I2S Audio
// =============================================================================
`timescale 1ns/1ps

module tb_lte_iot_soc_top;

    reg               clk_bb;
    reg               clk_aon;
    reg               rst_n;

    reg               host_spi_sclk;
    reg               host_spi_cs_n;
    reg               host_spi_mosi;
    wire              host_spi_miso;
    reg               wake_in;
    reg               ext_irq_i;

    wire              pmu_bb_pwr_en, pmu_bb_iso_en, pmu_bb_ret_en;
    wire              pmu_rf_en, pmu_rx_en, pmu_tx_en;

    reg               iq_rx_valid;
    reg  signed [9:0] iq_rx_i, iq_rx_q;
    wire              iq_tx_valid;
    wire signed [9:0] iq_tx_i, iq_tx_q;
    wire [3:0]        rf_gain_ctrl;
    wire [4:0]        rf_band_sel;
    wire [2:0]        rf_ant_sw;

    // ISO/IEC 7816-3 Nano-SIM Open-Drain Bus
    wire              sim_clk, sim_rst_n, sim_vcc_en, sim_vcc_3v0, sim_io_oe;
    reg               sim_card_io_oe;
    reg               sim_det;
    wire              sim_io_line = ~(sim_io_oe | sim_card_io_oe);

    // 2.4 GHz BLE Radio & I2S Audio
    wire              ble_tx_en, ble_tx_bit, ble_tx_valid;
    wire [5:0]        ble_ch;
    wire              aud_bclk, aud_lrclk, aud_sdata;

    wire [15:0]       gpio_out, gpio_oe;
    wire [15:0]       gpio_in = {gpio_out[7:0], 8'h00};

    // Open-drain I2C bus with slave responder
    wire              i2c_scl_oe, i2c_sda_oe;
    reg               i2c_slv_sda_oe;
    wire              i2c_scl_line = ~i2c_scl_oe;
    wire              i2c_sda_line = ~(i2c_sda_oe | i2c_slv_sda_oe);

    // SPI Master loopback
    wire              spi_m_sclk, spi_m_mosi;
    wire [3:0]        spi_m_cs_n;
    wire              spi_m_miso = spi_m_mosi;

    wire              pwm_o;

    // External Wishbone B4 Expansion Bus
    wire              ext_wb_cyc, ext_wb_stb, ext_wb_we;
    wire [3:0]        ext_wb_sel;
    wire [31:0]       ext_wb_adr, ext_wb_dat_o;
    reg  [31:0]       ext_wb_dat_i;
    reg               ext_wb_ack_i;

    wire              cpu_halted, test_done;
    wire [31:0]       test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/sanity_soc_test.hex")
    ) dut (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (1'b0),
        .rst_n          (rst_n),
        .boot_sel_i     (1'b0),
        .dft_scan_en_i  (1'b0),
        .host_spi_sclk  (host_spi_sclk),
        .host_spi_cs_n  (host_spi_cs_n),
        .host_spi_mosi  (host_spi_mosi),
        .host_spi_miso  (host_spi_miso),
        .wake_in        (wake_in),
        .ext_irq_i      (ext_irq_i),
        .pmu_bb_pwr_en  (pmu_bb_pwr_en),
        .pmu_bb_iso_en  (pmu_bb_iso_en),
        .pmu_bb_ret_en  (pmu_bb_ret_en),
        .pmu_rf_en      (pmu_rf_en),
        .pmu_rx_en      (pmu_rx_en),
        .pmu_tx_en      (pmu_tx_en),
        .iq_rx_valid    (iq_rx_valid),
        .iq_rx_i        (iq_rx_i),
        .iq_rx_q        (iq_rx_q),
        .iq_tx_valid    (iq_tx_valid),
        .iq_tx_i        (iq_tx_i),
        .iq_tx_q        (iq_tx_q),
        .rf_gain_ctrl   (rf_gain_ctrl),
        .rf_band_sel    (rf_band_sel),
        .rf_ant_sw      (rf_ant_sw),
        .sim_clk_o      (sim_clk),
        .sim_rst_n_o    (sim_rst_n),
        .sim_vcc_en_o   (sim_vcc_en),
        .sim_vcc_3v0_o  (sim_vcc_3v0),
        .sim_io_i       (sim_io_line),
        .sim_io_oe      (sim_io_oe),
        .sim_det_i      (sim_det),
        .ble_tx_en_o    (ble_tx_en),
        .ble_tx_bit_o   (ble_tx_bit),
        .ble_tx_valid_o (ble_tx_valid),
        .ble_ch_o       (ble_ch),
        .ble_rx_bit_i   (ble_tx_bit),
        .ble_rx_valid_i (ble_tx_valid),
        .aud_bclk_o     (aud_bclk),
        .aud_lrclk_o    (aud_lrclk),
        .aud_sdata_o    (aud_sdata),
        .gpio_in        (gpio_in),
        .gpio_out       (gpio_out),
        .gpio_oe        (gpio_oe),
        .i2c_scl_i      (i2c_scl_line),
        .i2c_scl_oe     (i2c_scl_oe),
        .i2c_sda_i      (i2c_sda_line),
        .i2c_sda_oe     (i2c_sda_oe),
        .spi_m_sclk     (spi_m_sclk),
        .spi_m_mosi     (spi_m_mosi),
        .spi_m_miso     (spi_m_miso),
        .spi_m_cs_n     (spi_m_cs_n),
        .pwm_o          (pwm_o),
        .ext_wb_cyc_o   (ext_wb_cyc),
        .ext_wb_stb_o   (ext_wb_stb),
        .ext_wb_we_o    (ext_wb_we),
        .ext_wb_sel_o   (ext_wb_sel),
        .ext_wb_adr_o   (ext_wb_adr),
        .ext_wb_dat_o   (ext_wb_dat_o),
        .ext_wb_dat_i   (ext_wb_dat_i),
        .ext_wb_ack_i   (ext_wb_ack_i),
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
    // External Wishbone B4 Expansion RAM Slave (16 x 32-bit words @ 0x4000_0000)
    // -------------------------------------------------------------------------
    reg [31:0] ext_ram [0:15];
    integer ei;
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            ext_wb_ack_i <= 1'b0;
            ext_wb_dat_i <= 32'd0;
            for (ei = 0; ei < 16; ei = ei + 1)
                ext_ram[ei] <= 32'd0;
        end else begin
            ext_wb_ack_i <= ext_wb_cyc && ext_wb_stb && !ext_wb_ack_i;
            if (ext_wb_cyc && ext_wb_stb && !ext_wb_ack_i) begin
                if (ext_wb_we)
                    ext_ram[ext_wb_adr[5:2]] <= ext_wb_dat_o;
                ext_wb_dat_i <= ext_ram[ext_wb_adr[5:2]];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Behavioral Open-Drain I2C Slave Model
    // -------------------------------------------------------------------------
    reg        prev_scl, prev_sda;
    reg [3:0]  i2c_bit_cnt;
    reg        i2c_active;
    reg        i2c_read_phase;
    localparam [7:0] I2C_SLAVE_RESP = 8'h5A;

    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            prev_scl       <= 1'b1;
            prev_sda       <= 1'b1;
            i2c_bit_cnt    <= 4'd0;
            i2c_active     <= 1'b0;
            i2c_read_phase <= 1'b0;
            i2c_slv_sda_oe <= 1'b0;
        end else begin
            prev_scl <= i2c_scl_line;
            prev_sda <= i2c_sda_line;

            if (i2c_scl_line && prev_sda && !i2c_sda_line) begin
                i2c_active     <= 1'b1;
                i2c_read_phase <= 1'b0;
                i2c_bit_cnt    <= 4'd0;
                i2c_slv_sda_oe <= 1'b0;
            end else if (i2c_scl_line && !prev_sda && i2c_sda_line) begin
                i2c_active     <= 1'b0;
                i2c_slv_sda_oe <= 1'b0;
            end else if (i2c_active && prev_scl && !i2c_scl_line) begin
                if (!i2c_read_phase) begin
                    if (i2c_bit_cnt == 4'd8) begin
                        i2c_slv_sda_oe <= 1'b1;
                        i2c_bit_cnt    <= 4'd9;
                    end else if (i2c_bit_cnt == 4'd9) begin
                        i2c_slv_sda_oe <= ~I2C_SLAVE_RESP[7];
                        i2c_read_phase <= 1'b1;
                        i2c_bit_cnt    <= 4'd1;
                    end else begin
                        i2c_slv_sda_oe <= 1'b0;
                        i2c_bit_cnt    <= i2c_bit_cnt + 4'd1;
                    end
                end else begin
                    if (i2c_bit_cnt < 4'd8) begin
                        i2c_slv_sda_oe <= ~I2C_SLAVE_RESP[7 - i2c_bit_cnt];
                        i2c_bit_cnt    <= i2c_bit_cnt + 4'd1;
                    end else begin
                        i2c_slv_sda_oe <= 1'b0;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Behavioral ISO/IEC 7816-3 Nano-SIM (4FF) Smart Card Model
    //   On cold reset (sim_vcc_en && sim_rst_n rising): sends ATR (0x3B, 0x9F)
    //   Then waits for APDU byte (0xA0) from ASIC and replies SW1 = 0x90!
    // -------------------------------------------------------------------------
    task sim_send_byte;
        input [7:0] b;
        reg   [9:0] frame;
        integer k;
        begin
            frame = {^b, b, 1'b0}; // even parity, LSB-first, start=0
            for (k = 0; k < 10; k = k + 1) begin
                sim_card_io_oe = ~frame[k];
                repeat (8) @(posedge sim_clk); // ETU = 8 SIM clocks in fast sim
            end
            sim_card_io_oe = 1'b0;
            repeat (16) @(posedge sim_clk); // 2-ETU guard time
        end
    endtask

    task sim_recv_byte;
        output [7:0] b;
        integer k;
        begin
            b = 8'd0;
            wait (sim_io_line == 1'b0);       // Wait for start bit from ASIC
            repeat (4) @(posedge sim_clk);    // Mid-bit of start
            for (k = 0; k < 8; k = k + 1) begin
                repeat (8) @(posedge sim_clk);
                b[k] = sim_io_line;
            end
            repeat (24) @(posedge sim_clk);   // Parity + 2 guard ETUs
        end
    endtask

    reg [7:0] sim_cmd_byte;
    initial begin
        sim_card_io_oe = 1'b0;
        wait (rst_n === 1'b1);
        wait (sim_vcc_en === 1'b1 && sim_rst_n === 1'b1);
        repeat (16) @(posedge sim_clk);
        // Send ISO 7816-3 ATR: TS=0x3B (direct convention), T0=0x9F
        sim_send_byte(8'h3B);
        sim_send_byte(8'h9F);
        // Receive APDU CLA byte from ASIC and reply SW1=0x90 (OK)
        sim_recv_byte(sim_cmd_byte);
        repeat (8) @(posedge sim_clk);
        if (sim_cmd_byte == 8'hA0)
            sim_send_byte(8'h90);
        else
            sim_send_byte(8'h6E); // CLA not supported
    end

    // Hardware Activity Monitors
    integer tx_iq_cnt, pwm_hi_cnt, ble_bits_cnt, i2s_bclk_cnt;
    always @(posedge clk_bb) begin
        if (iq_tx_valid)  tx_iq_cnt    = tx_iq_cnt + 1;
        if (pwm_o)        pwm_hi_cnt   = pwm_hi_cnt + 1;
        if (ble_tx_valid) ble_bits_cnt = ble_bits_cnt + 1;
        if (aud_bclk)     i2s_bclk_cnt = i2s_bclk_cnt + 1;
    end

    integer cyc;
    initial begin
        $dumpfile("build/tb_lte_iot_soc_top.vcd");
        $dumpvars(0, tb_lte_iot_soc_top);

        rst_n         = 1'b0;
        host_spi_sclk = 1'b0;
        host_spi_cs_n = 1'b1;
        host_spi_mosi = 1'b0;
        wake_in       = 1'b1;
        ext_irq_i     = 1'b0;
        sim_det       = 1'b1; // Nano-SIM inserted
        iq_rx_valid   = 1'b0;
        iq_rx_i       = 10'sd0;
        iq_rx_q       = 10'sd0;
        tx_iq_cnt     = 0;
        pwm_hi_cnt    = 0;
        ble_bits_cnt  = 0;
        i2s_bclk_cnt  = 0;

        #500;
        rst_n = 1'b1;

        for (cyc = 0; cyc < 350000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (test_done) begin
                repeat (30) @(posedge clk_bb);
                $display("[TB] Done in %0d cyc | res=0x%08h | LTE_IQ=%0d | BLE_BITS=%0d | I2S_BCLK=%0d | BAND=%0d",
                         cyc, test_result, tx_iq_cnt, ble_bits_cnt, i2s_bclk_cnt, rf_band_sel);
                if (test_result == 32'h600D_0001 && tx_iq_cnt >= 137 &&
                    ble_bits_cnt >= 200 && i2s_bclk_cnt > 20 && pwm_hi_cnt > 10) begin
                    $display("[PASS] tb_lte_iot_soc_top: Full Global LTE/5G + Nano-SIM + AES + BLE Beacon/Audio SoC VERIFIED!");
                    $finish;
                end else begin
                    $display("[FAIL] tb_lte_iot_soc_top: Hardware monitor or firmware status check failed!");
                    $fatal(1);
                end
            end
        end

        $display("[FAIL] tb_lte_iot_soc_top: Simulation timeout!");
        $fatal(1);
    end

endmodule
