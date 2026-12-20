// =============================================================================
// Testbench: tb_periph_ulp_wakeup
// Project:   Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   End-to-End Verification of ALL Core Peripherals & ULP Wakeup Paths:
//     - Dual Timers (Timer0 IRQ + Timer1 hardware PWM edges) & INTC priority
//     - 16-bit GPIO loopback & rising-edge IRQ
//     - Open-Drain I2C Master (simulated I2C slave returning 0x5A)
//     - SPI Master Mode-0 loopback (0xA5, 0x3C)
//     - External Wishbone Expansion RAM (0x4000_0000) + DMA Ch0 burst
//     - ULP Wakeup A: Internal 32.768 kHz XTAL RTC wakeup while TCXO=0 & PLL=0
//     - ULP Wakeup B: External GPIO[10] active-high wakeup from 32kHz sleep
//     - ULP Wakeup C: External GPIO[11] active-low wakeup from 32kHz sleep -> 32 MHz
// =============================================================================
`timescale 1ns/1ps

module tb_periph_ulp_wakeup;

    reg         clk_bb;
    reg         clk_aon;
    reg         clk_hf_128m;
    reg         rst_n;
    wire [15:0] gpio_out, gpio_oe;
    reg         ext_wake_hi; // gpio_in[10] active-high wakeup pin
    reg         ext_wake_lo; // gpio_in[11] active-low wakeup pin (INT_N)
    wire [15:0] gpio_in = {4'd0, ext_wake_lo, ext_wake_hi, gpio_out[1:0], gpio_out[7:0]};
    wire        i2c_scl_oe, i2c_sda_oe;
    reg         i2c_slave_sda_low;
    wire        i2c_scl_line = i2c_scl_oe ? 1'b0 : 1'b1;
    wire        i2c_sda_line = (i2c_sda_oe || i2c_slave_sda_low) ? 1'b0 : 1'b1;
    wire        spi_m_sclk, spi_m_mosi;
    wire [3:0]  spi_m_cs_n;
    wire        pwm_o;
    wire        ext_wb_cyc, ext_wb_stb, ext_wb_we;
    wire [3:0]  ext_wb_sel;
    wire [31:0] ext_wb_adr, ext_wb_dat_o;
    reg  [31:0] ext_wb_dat_i;
    reg         ext_wb_ack_i;
    wire        tcxo_en, pll_en, cpu_sleeping, cpu_halted, test_done;
    wire [31:0] test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/periph_ulp_wakeup_test.hex")
    ) dut (
        .clk_bb         (clk_bb),
        .clk_aon        (clk_aon),
        .clk_hf_128m    (clk_hf_128m),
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
        .ble_tx_valid_o (),
        .ble_ch_o       (),
        .ble_rx_bit_i   (1'b0),
        .ble_rx_valid_i (1'b0),
        .aud_bclk_o     (),
        .aud_lrclk_o    (),
        .aud_sdata_o    (),
        .gpio_in        (gpio_in),
        .gpio_out       (gpio_out),
        .gpio_oe        (gpio_oe),
        .i2c_scl_i      (i2c_scl_line),
        .i2c_scl_oe     (i2c_scl_oe),
        .i2c_sda_i      (i2c_sda_line),
        .i2c_sda_oe     (i2c_sda_oe),
        .spi_m_sclk     (spi_m_sclk),
        .spi_m_mosi     (spi_m_mosi),
        .spi_m_miso     (spi_m_mosi), // Mode-0 loopback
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
        .tcxo_en_o      (tcxo_en),
        .pll_en_o       (pll_en),
        .cpu_sleeping_o (cpu_sleeping),
        .cpu_halted_o   (cpu_halted),
        .test_done_o    (test_done),
        .test_result_o  (test_result)
    );

    // Clocks: 128 MHz HF, 15.36 MHz TCXO, and accelerated 32.768 kHz XTAL for fast sim
    initial clk_hf_128m = 1'b0;
    always #3.90625 clk_hf_128m = ~clk_hf_128m;

    initial clk_bb = 1'b0;
    always #32.552 clk_bb = ~clk_bb;

    initial clk_aon = 1'b0;
    always #1000 clk_aon = ~clk_aon;

    // -------------------------------------------------------------------------
    // External Wishbone B4 Expansion RAM (16 x 32-bit words @ 0x4000_0000)
    // -------------------------------------------------------------------------
    reg [31:0] ext_ram [0:15];
    integer ei;
    always @(posedge dut.clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            ext_wb_ack_i <= 1'b0;
            ext_wb_dat_i <= 32'd0;
            for (ei = 0; ei < 16; ei = ei + 1) ext_ram[ei] <= 32'd0;
        end else begin
            ext_wb_ack_i <= ext_wb_cyc && ext_wb_stb && !ext_wb_ack_i;
            if (ext_wb_cyc && ext_wb_stb && !ext_wb_ack_i) begin
                if (ext_wb_we) ext_ram[ext_wb_adr[5:2]] <= ext_wb_dat_o;
                ext_wb_dat_i <= ext_ram[ext_wb_adr[5:2]];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Behavioral Open-Drain I2C Slave (ACKs address 0xA0, returns 0x5A)
    // -------------------------------------------------------------------------
    reg       i2c_active;
    reg [3:0] i2c_bit;
    reg       i2c_read_phase;
    reg [7:0] i2c_resp;

    always @(negedge i2c_sda_line) begin
        if (i2c_scl_line) begin
            i2c_active        <= 1'b1;
            i2c_bit           <= 4'd0;
            i2c_read_phase    <= 1'b0;
            i2c_resp          <= 8'h5A;
            i2c_slave_sda_low <= 1'b0;
        end
    end
    always @(posedge i2c_sda_line) begin
        if (i2c_scl_line) begin
            i2c_active        <= 1'b0;
            i2c_slave_sda_low <= 1'b0;
        end
    end
    always @(negedge i2c_scl_line) begin
        if (i2c_active) begin
            if (!i2c_read_phase) begin
                if (i2c_bit == 4'd8) begin
                    i2c_slave_sda_low <= 1'b1; // Drive ACK
                    i2c_bit           <= 4'd9;
                end else if (i2c_bit == 4'd9) begin
                    i2c_slave_sda_low <= ~i2c_resp[7];
                    i2c_read_phase    <= 1'b1;
                    i2c_bit           <= 4'd1;
                end else begin
                    i2c_slave_sda_low <= 1'b0;
                    i2c_bit           <= i2c_bit + 4'd1;
                end
            end else begin
                if (i2c_bit < 4'd8) begin
                    i2c_slave_sda_low <= ~i2c_resp[7 - i2c_bit];
                    i2c_bit           <= i2c_bit + 4'd1;
                end else begin
                    i2c_slave_sda_low <= 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Monitor PWM edges + 3 ULP Wakeup Sequences (Internal 32kHz + Ext GPIO Hi/Lo)
    // -------------------------------------------------------------------------
    integer pwm_edges, sleep_episodes;
    reg     pwm_d, sleep_d;

    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            pwm_d          <= 1'b0;
            sleep_d        <= 1'b0;
            pwm_edges      <= 0;
            sleep_episodes <= 0;
        end else begin
            pwm_d   <= pwm_o;
            sleep_d <= cpu_sleeping;
            if (pwm_o && !pwm_d)             pwm_edges      <= pwm_edges + 1;
            if (cpu_sleeping && !sleep_d)    sleep_episodes <= sleep_episodes + 1;
        end
    end

    initial begin
        ext_wake_hi       = 1'b0;
        ext_wake_lo       = 1'b1; // Idle high for active-low INT_N
        i2c_active        = 1'b0;
        i2c_slave_sda_low = 1'b0;

        // Stage 5: Confirm CPU sleeps in 32.768 kHz mode with TCXO=0 & PLL=0, wakes on RTC!
        wait (gpio_out === 16'h0001);
        wait (cpu_sleeping === 1'b1);
        if (tcxo_en !== 1'b0 || pll_en !== 1'b0) begin
            $display("[FAIL] Stage 5 not in 32kHz ULP mode: tcxo=%b pll=%b", tcxo_en, pll_en);
            $finish;
        end
        $display("[TB] Stage 5: Observed CPU asleep in 32kHz ULP mode (TCXO=0, PLL=0); waiting for internal RTC wake...");
        wait (cpu_sleeping === 1'b0);
        $display("[TB] Stage 5: CPU woke cleanly from internal 32.768 kHz XTAL RTC!");

        // Stage 6: External GPIO[10] active-high wakeup
        wait (gpio_out === 16'h0002);
        wait (cpu_sleeping === 1'b1);
        repeat (3) @(posedge clk_aon);
        $display("[TB] Stage 6: Pulsing External GPIO[10] (Active-High Wakeup)...");
        ext_wake_hi = 1'b1;
        wait (cpu_sleeping === 1'b0);
        repeat (2) @(posedge clk_aon);
        ext_wake_hi = 1'b0;

        // Stage 7: External GPIO[11] active-low wakeup (INT_N)
        wait (gpio_out === 16'h0004);
        wait (cpu_sleeping === 1'b1);
        repeat (3) @(posedge clk_aon);
        $display("[TB] Stage 7: Asserting External GPIO[11] LOW (Active-Low INT_N Wakeup)...");
        ext_wake_lo = 1'b0;
        wait (cpu_sleeping === 1'b0);
        repeat (2) @(posedge clk_aon);
        ext_wake_lo = 1'b1;
    end

    initial begin
        $dumpfile("build/tb_periph_ulp_wakeup.vcd");
        $dumpvars(0, tb_periph_ulp_wakeup);

        rst_n = 1'b0;
        #300;
        rst_n = 1'b1;

        wait (test_done === 1'b1);
        #200;
        $display("[TB] Periph+ULP Wakeup Done | res=0x%08x | PWM_EDGES=%0d | SLEEP_EPISODES=%0d | FINAL_MODE=%0d",
                 test_result, pwm_edges, sleep_episodes, dut.clk_active_mode);
        if (test_result === 32'h600D_7A0E &&
            pwm_edges >= 20 &&
            sleep_episodes >= 3 &&
            dut.clk_active_mode === 4'd7) begin
            $display("[PASS] tb_periph_ulp_wakeup: All Peripherals & 32kHz/Ext-GPIO ULP Wakeups VERIFIED!");
        end else begin
            $display("[FAIL] tb_periph_ulp_wakeup failed assertions!");
        end
        $finish;
    end

    initial begin
        #15000000;
        $display("[FAIL] tb_periph_ulp_wakeup TIMED OUT! gpio=0x%04x sleep=%b res=0x%08x",
                 gpio_out, cpu_sleeping, test_result);
        $finish;
    end

endmodule
