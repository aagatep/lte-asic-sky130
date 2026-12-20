// =============================================================================
// Testbench: tb_clk_scale_uart_mbps
// Project:   Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Verifies live hardware operation across:
//     - ALL 9 scalable clock frequencies (32.768 kHz, 1, 2, 4, 8, 16, 32, 64,
//       128 MHz) with exact wall-clock nanosecond period measurement!
//     - GPS L1 C/A PRN-1 & 1PPS calibration at 16 MHz (800 cyc / 50 us) and
//       64 MHz (3200 cyc / 50 us), plus full power-off conservation.
//     - Dual UART bit-timed serial communication at 1 Mbps (1000 ns/bit),
//       2 Mbps (500 ns/bit), 4 Mbps (250 ns/bit), 8 Mbps (125 ns/bit), and
//       16 Mbps (62.5 ns/bit)!
// =============================================================================
`timescale 1ns/1ps

module tb_clk_scale_uart_mbps;

    reg         clk_bb;
    reg         clk_aon;
    reg         clk_hf_128m;
    reg         rst_n;
    wire [15:0] gpio_out;
    wire        gps_pwr_en;
    reg         gps_1pps_in;
    wire        gps_1pps_out;
    wire        uart0_tx;
    reg         uart0_rx;
    wire        uart1_tx;
    reg         uart1_rx;
    wire        uart1_rts;
    wire        tcxo_en;
    wire        pll_en;
    wire        cpu_halted;
    wire        test_done;
    wire [31:0] test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/clk_scale_uart_mbps_test.hex")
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
        .uart1_cts_i    (1'b0),
        .tcxo_en_o      (tcxo_en),
        .pll_en_o       (pll_en),
        .cpu_sleeping_o (),
        .cpu_halted_o   (cpu_halted),
        .test_done_o    (test_done),
        .test_result_o  (test_result)
    );

    // Exact physical reference clocks:
    //   clk_hf_128m = 128.000 MHz (period = 7.8125 ns -> half = 3.90625 ns -> 3906 ps)
    //   clk_bb      =  15.360 MHz (period = 65.104 ns -> half = 32.552 ns)
    //   clk_aon     =  32.768 kHz (period = 30517.58 ns -> half = 15258.79 ns)
    initial clk_hf_128m = 1'b0;
    always #3.90625 clk_hf_128m = ~clk_hf_128m;

    initial clk_bb = 1'b0;
    always #32.552 clk_bb = ~clk_bb;

    initial clk_aon = 1'b0;
    always #15258.789 clk_aon = ~clk_aon;

    // -------------------------------------------------------------------------
    // Wall-Clock Timed UART Tasks (real nanosecond bit periods: 1..16 Mbps!)
    // -------------------------------------------------------------------------
    task u0_rx_byte_ns;
        input real bit_ns;
        output [7:0] b;
        integer k;
        begin
            wait (uart0_tx === 1'b0);
            #(bit_ns * 0.5);
            for (k = 0; k < 8; k = k + 1) begin
                #(bit_ns);
                b[k] = uart0_tx;
            end
            #(bit_ns);
        end
    endtask

    task u0_tx_byte_ns;
        input real bit_ns;
        input [7:0] b;
        integer k;
        begin
            uart0_rx = 1'b0; #(bit_ns);
            for (k = 0; k < 8; k = k + 1) begin
                uart0_rx = b[k]; #(bit_ns);
            end
            uart0_rx = 1'b1; #(bit_ns);
        end
    endtask

    task u1_rx_byte_ns;
        input real bit_ns;
        output [7:0] b;
        integer k;
        begin
            wait (uart1_tx === 1'b0);
            #(bit_ns * 0.5);
            for (k = 0; k < 8; k = k + 1) begin
                #(bit_ns);
                b[k] = uart1_tx;
            end
            #(bit_ns);
        end
    endtask

    task u1_tx_byte_ns;
        input real bit_ns;
        input [7:0] b;
        integer k;
        begin
            uart1_rx = 1'b0; #(bit_ns);
            for (k = 0; k < 8; k = k + 1) begin
                uart1_rx = b[k]; #(bit_ns);
            end
            uart1_rx = 1'b1; #(bit_ns);
        end
    endtask

    // -------------------------------------------------------------------------
    // Stage 1 Monitor: Measure Exact Wall-Clock Period of ALL 9 Frequencies!
    // -------------------------------------------------------------------------
    real t0, t1, meas_ns, exp_ns, err_pct;
    integer mode_idx, freq_pass_cnt;
    reg [3:0] m;

    initial begin
        freq_pass_cnt = 0;
        for (mode_idx = 1; mode_idx <= 9; mode_idx = mode_idx + 1) begin
            m = mode_idx[3:0];
            wait (gpio_out[4:0] === {1'b1, m});
            @(posedge dut.clk_sys);
            t0 = $realtime;
            @(posedge dut.clk_sys);
            t1 = $realtime;
            meas_ns = t1 - t0;

            case (m)
                4'd1: exp_ns = 30517.578; // 32.768 kHz
                4'd2: exp_ns = 1000.0;    //  1 MHz
                4'd3: exp_ns = 500.0;     //  2 MHz
                4'd4: exp_ns = 250.0;     //  4 MHz
                4'd5: exp_ns = 125.0;     //  8 MHz
                4'd6: exp_ns = 62.5;      // 16 MHz
                4'd7: exp_ns = 31.25;     // 32 MHz
                4'd8: exp_ns = 15.625;    // 64 MHz
                4'd9: exp_ns = 7.8125;    // 128 MHz
                default: exp_ns = 65.104;
            endcase

            err_pct = (meas_ns > exp_ns) ? (100.0 * (meas_ns - exp_ns) / exp_ns) :
                                           (100.0 * (exp_ns - meas_ns) / exp_ns);
            $display("[TB] Clock Mode %0d: measured T = %0.3f ns (expected %0.3f ns, err=%0.3f%%) | TCXO=%b PLL=%b",
                     m, meas_ns, exp_ns, err_pct, tcxo_en, pll_en);

            if (err_pct > 0.5) begin
                $display("[FAIL] Clock period mismatch for mode %0d!", m);
                $finish;
            end
            if (m == 4'd1 && (tcxo_en !== 1'b0 || pll_en !== 1'b0)) begin
                $display("[FAIL] 32.768 kHz mode did not disable TCXO & PLL!");
                $finish;
            end
            if (m >= 4'd2 && (pll_en !== 1'b1 || tcxo_en !== 1'b0)) begin
                $display("[FAIL] HF mode %0d oscillator enable wrong: tcxo=%b pll=%b", m, tcxo_en, pll_en);
                $finish;
            end
            freq_pass_cnt = freq_pass_cnt + 1;
            wait (gpio_out[4] === 1'b0);
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: Exact 50 us External 1PPS Pulse Pairs (at 16 MHz & 64 MHz)
    // -------------------------------------------------------------------------
    initial begin
        gps_1pps_in = 1'b0;
        // Pair #1 @ 16 MHz (50,000 ns = 800 cycles)
        wait (gpio_out === 16'h0020);
        #500;
        gps_1pps_in = 1'b1; #500; gps_1pps_in = 1'b0;
        #49500;
        gps_1pps_in = 1'b1; #500; gps_1pps_in = 1'b0;

        // Pair #2 @ 64 MHz (50,000 ns = 3200 cycles)
        wait (gpio_out === 16'h0040);
        #500;
        gps_1pps_in = 1'b1; #500; gps_1pps_in = 1'b0;
        #49500;
        gps_1pps_in = 1'b1; #500; gps_1pps_in = 1'b0;
    end

    // -------------------------------------------------------------------------
    // Stage 3: Real Wall-Clock Multi-Mbps Serial Responder (1, 2, 4, 8, 16 Mbps)
    // -------------------------------------------------------------------------
    reg [7:0] rxbuf [0:3];
    integer   j;
    initial begin
        uart0_rx = 1'b1;
        uart1_rx = 1'b1;

        // 3a. 1.0 Mbps (1000 ns/bit) on UART0
        wait (gpio_out === 16'h0081);
        for (j = 0; j < 4; j = j + 1) u0_rx_byte_ns(1000.0, rxbuf[j]);
        if (rxbuf[0] != "1" || rxbuf[1] != "M" || rxbuf[2] != "!" || rxbuf[3] != 8'h0A) begin
            $display("[FAIL] 1 Mbps UART0 RX mismatch!"); $finish;
        end
        $display("[TB] Verified UART0 @  1.0 Mbps (1000 ns/bit): '1M!' -> replying 'OK1'");
        #500;
        u0_tx_byte_ns(1000.0, "O"); u0_tx_byte_ns(1000.0, "K");
        u0_tx_byte_ns(1000.0, "1"); u0_tx_byte_ns(1000.0, 8'h0A);

        // 3b. 2.0 Mbps (500 ns/bit) on UART0
        wait (gpio_out === 16'h0082);
        for (j = 0; j < 4; j = j + 1) u0_rx_byte_ns(500.0, rxbuf[j]);
        if (rxbuf[0] != "2" || rxbuf[1] != "M" || rxbuf[2] != "!" || rxbuf[3] != 8'h0A) begin
            $display("[FAIL] 2 Mbps UART0 RX mismatch!"); $finish;
        end
        $display("[TB] Verified UART0 @  2.0 Mbps ( 500 ns/bit): '2M!' -> replying 'OK2'");
        #250;
        u0_tx_byte_ns(500.0, "O"); u0_tx_byte_ns(500.0, "K");
        u0_tx_byte_ns(500.0, "2"); u0_tx_byte_ns(500.0, 8'h0A);

        // 3c. 4.0 Mbps (250 ns/bit) on UART1
        wait (gpio_out === 16'h0083);
        for (j = 0; j < 4; j = j + 1) u1_rx_byte_ns(250.0, rxbuf[j]);
        if (rxbuf[0] != "4" || rxbuf[1] != "M" || rxbuf[2] != "!" || rxbuf[3] != 8'h0A) begin
            $display("[FAIL] 4 Mbps UART1 RX mismatch!"); $finish;
        end
        $display("[TB] Verified UART1 @  4.0 Mbps ( 250 ns/bit): '4M!' -> replying 'OK4'");
        #125;
        u1_tx_byte_ns(250.0, "O"); u1_tx_byte_ns(250.0, "K");
        u1_tx_byte_ns(250.0, "4"); u1_tx_byte_ns(250.0, 8'h0A);

        // 3d. 8.0 Mbps (125 ns/bit) on UART1
        wait (gpio_out === 16'h0084);
        for (j = 0; j < 4; j = j + 1) u1_rx_byte_ns(125.0, rxbuf[j]);
        if (rxbuf[0] != "8" || rxbuf[1] != "M" || rxbuf[2] != "!" || rxbuf[3] != 8'h0A) begin
            $display("[FAIL] 8 Mbps UART1 RX mismatch!"); $finish;
        end
        $display("[TB] Verified UART1 @  8.0 Mbps ( 125 ns/bit): '8M!' -> replying 'OK8'");
        #65;
        u1_tx_byte_ns(125.0, "O"); u1_tx_byte_ns(125.0, "K");
        u1_tx_byte_ns(125.0, "8"); u1_tx_byte_ns(125.0, 8'h0A);

        // 3e. 16.0 Mbps (62.5 ns/bit) on UART0 @ 128 MHz!
        wait (gpio_out === 16'h0085);
        for (j = 0; j < 4; j = j + 1) u0_rx_byte_ns(62.5, rxbuf[j]);
        if (rxbuf[0] != "H" || rxbuf[1] != "I" || rxbuf[2] != "!" || rxbuf[3] != 8'h0A) begin
            $display("[FAIL] 16 Mbps UART0 RX mismatch!"); $finish;
        end
        $display("[TB] Verified UART0 @ 16.0 Mbps (62.5 ns/bit): 'HI!' -> replying 'OKF'");
        #40;
        u0_tx_byte_ns(62.5, "O"); u0_tx_byte_ns(62.5, "K");
        u0_tx_byte_ns(62.5, "F"); u0_tx_byte_ns(62.5, 8'h0A);
    end

    // -------------------------------------------------------------------------
    // Main Timeout & Completion
    // -------------------------------------------------------------------------
    initial begin
        $dumpfile("build/tb_clk_scale_uart_mbps.vcd");
        $dumpvars(0, tb_clk_scale_uart_mbps);

        rst_n = 1'b0;
        #300;
        rst_n = 1'b1;

        wait (test_done === 1'b1);
        #200;
        $display("[TB] Scalable Clock + Multi-Mbps UART Done | res=0x%08x | FREQS_VERIFIED=%0d/9",
                 test_result, freq_pass_cnt);
        if (test_result === 32'h600D_1280 && freq_pass_cnt == 9) begin
            $display("[PASS] tb_clk_scale_uart_mbps: All 9 Clocks (32kHz-128MHz), GPS/1PPS & 1-16 Mbps UART VERIFIED!");
        end else begin
            $display("[FAIL] tb_clk_scale_uart_mbps failed! res=0x%08x freqs=%0d", test_result, freq_pass_cnt);
        end
        $finish;
    end

    initial begin
        #50000000; // 50 ms hard timeout
        $display("[FAIL] tb_clk_scale_uart_mbps TIMED OUT! gpio=0x%04x mode=%0d",
                 gpio_out, dut.clk_active_mode);
        $finish;
    end

endmodule
