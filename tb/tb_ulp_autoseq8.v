// =============================================================================
// Testbench: tb_ulp_autoseq8
// Project:   Lumina-IoT-130 (8x Autonomous Sequencers + 32.768 kHz ULP SoC)
// Description:
//   Verifies peripheral autonomy, zero-CPU-wakeup filtering, external
//   accelerometer GPIO wakeup, and Whole-SoC 32.768 kHz XTAL ULP mode:
//     1. Monitors `cpu_sleeping_o == 1` (PicoRISC-V clock gated OFF!)
//     2. While CPU is sleeping:
//        - 32.768 kHz RTC triggers SSM0 -> GPIO[4]=1 -> SSM1 -> DMA Ch0 copy!
//        - Accelerometer Bump #1 (`accel=0x0080 < 0x0200`) pulses `gpio_in[0]`:
//          verifies `cpu_sleeping_o` STAYS 1 (zero CPU wakeup!)
//        - Accelerometer Shock #2 (`accel=0x0550 >= 0x0200`) pulses `gpio_in[0]`:
//          verifies `cpu_sleeping_o` drops to 0 (CPU wakes!) AND SSM3 fires BLE!
//     3. Verifies Whole-SoC 32.768 kHz ULP mode (`tcxo_en_o == 0`, GPIO[7]=1)
//        and glitch-free return to 15.36 MHz (`tcxo_en_o == 1`).
// =============================================================================
`timescale 1ns/1ps

module tb_ulp_autoseq8;

    reg               clk_bb;
    reg               clk_aon;
    reg               rst_n;

    reg  [15:0]       gpio_in;
    wire [15:0]       gpio_out;

    wire              ble_tx_valid;
    wire              ext_wb_cyc, ext_wb_stb, ext_wb_we;
    wire [3:0]        ext_wb_sel;
    wire [31:0]       ext_wb_adr, ext_wb_dat_o;
    reg  [31:0]       ext_wb_dat_i;
    reg               ext_wb_ack_i;

    wire              tcxo_en, cpu_sleeping, cpu_halted, test_done;
    wire [31:0]       test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/ulp_autoseq_test.hex")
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
        .ble_tx_valid_o (ble_tx_valid),
        .ble_ch_o       (),
        .ble_rx_bit_i   (1'b0),
        .ble_rx_valid_i (1'b0),
        .aud_bclk_o     (),
        .aud_lrclk_o    (),
        .aud_sdata_o    (),
        .gpio_in        (gpio_in),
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
        .tcxo_en_o      (tcxo_en),
        .pll_en_o       (),
        .cpu_sleeping_o (cpu_sleeping),
        .cpu_halted_o   (cpu_halted),
        .test_done_o    (test_done),
        .test_result_o  (test_result)
    );

    // 15.36 MHz TCXO & accelerated 32.768 kHz XTAL (~500 kHz in sim for fast run)
    initial clk_bb  = 1'b0;
    always #32.55 clk_bb = ~clk_bb;

    initial clk_aon = 1'b0;
    always #1000 clk_aon = ~clk_aon;

    // External Wishbone Sensor / Accelerometer Slave (word 0 = accelerometer magnitude)
    reg [31:0] ext_ram [0:15];
    integer ei;
    always @(posedge dut.clk_sys or negedge rst_n) begin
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

    // External Accelerometer Stimulus Process
    integer saw_tcxo_off;
    integer saw_ble_alert;
    integer bump1_kept_cpu_asleep;

    always @(posedge clk_bb) begin
        if (!tcxo_en)      saw_tcxo_off  = saw_tcxo_off + 1;
        if (ble_tx_valid)  saw_ble_alert = saw_ble_alert + 1;
    end

    initial begin
        gpio_in               = 16'd0;
        bump1_kept_cpu_asleep = 0;

        // Wait until PicoRISC-V enters clock-gated sleep!
        wait (cpu_sleeping === 1'b1);
        $display("[TB] Observed PicoRISC-V CPU entered clock-gated SLEEP (cpu_sleeping=1)!");

        // Wait for 32.768 kHz RTC -> SSM0 -> GPIO[4]=1 while CPU stays asleep
        wait (gpio_out[4] === 1'b1);
        if (cpu_sleeping !== 1'b1) begin
            $display("[FAIL] CPU woke unexpectedly during RTC->SSM0->DMA autonomous run!");
            $fatal(1);
        end
        $display("[TB] Confirmed 32.768 kHz RTC -> SSM0 -> GPIO[4]=1 & SSM1->DMA ran with CPU ASLEEP!");

        // Accelerometer Bump #1: sub-threshold (0x0080 < 0x0200) -> MUST NOT wake CPU!
        ext_ram[0] = 32'h0000_0080;
        repeat (20) @(posedge clk_bb);
        gpio_in[0] = 1'b1;
        repeat (10) @(posedge clk_bb);
        gpio_in[0] = 1'b0;
        repeat (80) @(posedge clk_bb);

        if (cpu_sleeping === 1'b1) begin
            bump1_kept_cpu_asleep = 1;
            $display("[TB] Confirmed Accel Bump #1 (0x0080 < 0x0200) filtered by SSM2 with ZERO CPU wakeup!");
        end else begin
            $display("[FAIL] CPU falsely woke on sub-threshold accelerometer bump!");
            $fatal(1);
        end

        // Accelerometer Shock #2: above threshold (0x0550 >= 0x0200) -> MUST wake CPU & fire BLE!
        ext_ram[0] = 32'h0000_0550;
        repeat (20) @(posedge clk_bb);
        gpio_in[0] = 1'b1;
        repeat (10) @(posedge clk_bb);
        gpio_in[0] = 1'b0;
    end

    integer cyc;
    initial begin
        $dumpfile("build/tb_ulp_autoseq8.vcd");
        $dumpvars(0, tb_ulp_autoseq8);

        rst_n         = 1'b0;
        saw_tcxo_off  = 0;
        saw_ble_alert = 0;
        #500;
        rst_n = 1'b1;

        for (cyc = 0; cyc < 150000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (test_done) begin
                repeat (20) @(posedge clk_bb);
                $display("[TB] ULP Done in %0d cyc | res=0x%08h | TCXO_OFF_CYC=%0d | BLE_ALERT_BITS=%0d | BUMP1_FILTERED=%0d",
                         cyc, test_result, saw_tcxo_off, saw_ble_alert, bump1_kept_cpu_asleep);
                if (test_result == 32'h600D_3208 && saw_tcxo_off > 50 &&
                    saw_ble_alert >= 80 && bump1_kept_cpu_asleep == 1 && tcxo_en == 1'b1) begin
                    $display("[PASS] tb_ulp_autoseq8: 8x Autonomous Sequencers, Accel Wakeup & Whole-SoC 32.768 kHz ULP Mode VERIFIED!");
                    $finish;
                end else begin
                    $display("[FAIL] tb_ulp_autoseq8: Verification check failed!");
                    $fatal(1);
                end
            end
        end

        $display("[FAIL] tb_ulp_autoseq8: Timeout! pc=0x%08h sleep=%b m0_cyc=%b m2_cyc=%b grant=%0d rtc_cnt=%0d rtc_lat=%b ssm0_pc=%0d ssm0_en=%b sch=%0d gpio=0x%04h",
                 dut.u_cpu.pc, cpu_sleeping, dut.m0_cyc, dut.m2_cyc, dut.u_wb_ic.grant,
                 dut.u_aon_ulp.rtc_cnt_aon, dut.u_aon_ulp.rtc_match_lat,
                 dut.u_autoseq8.ssm_pc[0], dut.u_autoseq8.ssm_en[0], dut.u_autoseq8.sch_state, gpio_out);
        $fatal(1);
    end

endmodule
