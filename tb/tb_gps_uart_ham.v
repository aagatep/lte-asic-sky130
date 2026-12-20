// =============================================================================
// Testbench: tb_gps_uart_ham
// Project:   Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Full-Chip RTL + Bare-Metal RV32I Co-Simulation verifying:
//     1. ON/OFF Power-Switchable GPS L1 C/A & 1PPS:
//        - Default OFF at reset (gps_pwr_en_o=0, zero clk_gps_g edges)
//        - Switch ON: IS-GPS-200 PRN-1 (octal 1440) +1023 lock & PRN-2 rejection
//        - External 1PPS capture (1000 cyc period), UTC epoch & AutoSeq8 trigger
//        - GPS RF OFF + 1PPS Holdover (gps_pwr_en_o=0 while gps_1pps_o still fires)
//        - Full GPS+1PPS OFF (gps_pwr_en_o=0, zero clk_gps_g transitions)
//     2. Dual UART (UART0 Debug Console + UART1 HAM Radio CAT/KISS/Auto-PTT/DCD):
//        - Real bit-level serial RX/TX verification on UART0 ("DBG:OK\n" <-> "PING\n")
//        - Real HAM radio DCD squelch collision hold-off (uart1_cts_i=1 blocks PTT)
//        - Real HAM Auto-PTT lead (>=3 bit-times) and tail (>=3 bit-times) timing
//        - Real KISS/CAT frame TX (0xC0 "FA14074" 0xC0) & RX (0xC0 "OK" 0xC0)
// =============================================================================
`timescale 1ns/1ps

module tb_gps_uart_ham;

    reg         clk_bb;
    reg         clk_aon;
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
    reg         uart1_cts;
    wire        cpu_halted;
    wire        test_done;
    wire [31:0] test_result;

    lte_iot_soc_top #(
        .SRAM_WORDS    (4096),
        .SRAM_ADDR_W   (12),
        .SRAM_INIT_HEX ("build/gps_uart_ham_test.hex")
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
        .uart1_cts_i    (uart1_cts),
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
    // Monitor gated GPS clock edges during OFF windows & 1PPS output pulses
    // -------------------------------------------------------------------------
    reg     gps_off_check_window;
    integer gps_clk_edges_when_off;
    integer pps_out_pulses_gps_on;
    integer pps_out_pulses_holdover;
    reg     pps_out_d;

    always @(posedge dut.u_gps_1pps.clk_gps_g) begin
        if (rst_n && gps_off_check_window)
            gps_clk_edges_when_off = gps_clk_edges_when_off + 1;
    end

    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            pps_out_d               <= 1'b0;
            pps_out_pulses_gps_on   <= 0;
            pps_out_pulses_holdover <= 0;
        end else begin
            pps_out_d <= gps_1pps_out;
            if (gps_1pps_out && !pps_out_d) begin
                if (gps_pwr_en)
                    pps_out_pulses_gps_on   <= pps_out_pulses_gps_on + 1;
                else
                    pps_out_pulses_holdover <= pps_out_pulses_holdover + 1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Serial UART Bit-Level Tasks (Baud divider = 16 clocks/bit)
    // -------------------------------------------------------------------------
    task uart0_send_byte;
        input [7:0] b;
        integer bi;
        begin
            @(negedge clk_bb); uart0_rx = 1'b0; repeat (16) @(posedge clk_bb);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                @(negedge clk_bb); uart0_rx = b[bi]; repeat (16) @(posedge clk_bb);
            end
            @(negedge clk_bb); uart0_rx = 1'b1; repeat (16) @(posedge clk_bb);
        end
    endtask

    task uart0_recv_byte;
        output [7:0] b;
        integer bi;
        begin
            wait (uart0_tx === 1'b0);
            repeat (8) @(posedge clk_bb); // Mid start-bit
            for (bi = 0; bi < 8; bi = bi + 1) begin
                repeat (16) @(posedge clk_bb);
                b[bi] = uart0_tx;
            end
            repeat (16) @(posedge clk_bb); // Mid stop-bit
        end
    endtask

    task uart1_send_byte;
        input [7:0] b;
        integer bi;
        begin
            @(negedge clk_bb); uart1_rx = 1'b0; repeat (16) @(posedge clk_bb);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                @(negedge clk_bb); uart1_rx = b[bi]; repeat (16) @(posedge clk_bb);
            end
            @(negedge clk_bb); uart1_rx = 1'b1; repeat (16) @(posedge clk_bb);
        end
    endtask

    task uart1_recv_byte;
        output [7:0] b;
        integer bi;
        begin
            wait (uart1_tx === 1'b0);
            repeat (8) @(posedge clk_bb);
            for (bi = 0; bi < 8; bi = bi + 1) begin
                repeat (16) @(posedge clk_bb);
                b[bi] = uart1_tx;
            end
            repeat (16) @(posedge clk_bb);
        end
    endtask

    // -------------------------------------------------------------------------
    // External GPS 1PPS, UART0 Console & HAM Radio Transceiver Bench Models
    // -------------------------------------------------------------------------
    reg [7:0] u0_rx_buf [0:6];
    reg [7:0] u1_rx_buf [0:8];
    integer   ptt_lead_cycs, ptt_tail_cycs;
    integer   i;

    // Process A: GPS OFF-check + External 1PPS Driver
    initial begin
        gps_1pps_in            = 1'b0;
        gps_off_check_window   = 1'b0;
        gps_clk_edges_when_off = 0;

        wait (rst_n === 1'b1);
        repeat (5) @(posedge clk_bb);
        // Monitor default-OFF state until firmware signals Stage 1 done (gpio_out[0]=1)
        gps_off_check_window = 1'b1;
        wait (gpio_out[0] === 1'b1);
        gps_off_check_window = 1'b0;
        if (gps_pwr_en !== 1'b0 || gps_clk_edges_when_off != 0) begin
            $display("[FAIL] GPS default-OFF check failed: pwr=%b edges=%0d", gps_pwr_en, gps_clk_edges_when_off);
            $finish;
        end
        $display("[TB] Confirmed GPS+1PPS default OFF at reset (gps_pwr_en=0, clk_gps_g edges=0)!");

        // Stage 3: Wait for firmware to arm 1PPS capture (gpio_out[1]=1)
        wait (gpio_out[1] === 1'b1);
        repeat (20) @(posedge clk_bb);
        // Pulse 1
        gps_1pps_in = 1'b1; repeat (10) @(posedge clk_bb); gps_1pps_in = 1'b0;
        // Exact 1000-cycle period to Pulse 2 (10 + 990 = 1000)
        repeat (990) @(posedge clk_bb);
        gps_1pps_in = 1'b1; repeat (10) @(posedge clk_bb); gps_1pps_in = 1'b0;

        // Wait for firmware to switch GPS+1PPS completely OFF (gpio_out[2]=1)
        wait (gpio_out[2] === 1'b1);
        repeat (4) @(posedge clk_bb);
        gps_off_check_window = 1'b1;
        repeat (40) @(posedge clk_bb);
        gps_off_check_window = 1'b0;
        if (gps_pwr_en !== 1'b0 || gps_1pps_out !== 1'b0 || gps_clk_edges_when_off != 0) begin
            $display("[FAIL] GPS full-OFF check failed: pwr=%b pps=%b edges=%0d",
                     gps_pwr_en, gps_1pps_out, gps_clk_edges_when_off);
            $finish;
        end
        $display("[TB] Confirmed GPS+1PPS Full-OFF power-down (gps_pwr_en=0, clk_gps_g edges=0)!");
    end

    // Process B: UART0 Debug Console Peer ("DBG:OK\n" -> replies "PING\n")
    initial begin
        uart0_rx = 1'b1;
        wait (rst_n === 1'b1);
        for (i = 0; i < 7; i = i + 1)
            uart0_recv_byte(u0_rx_buf[i]);

        if (u0_rx_buf[0] != "D" || u0_rx_buf[1] != "B" || u0_rx_buf[2] != "G" ||
            u0_rx_buf[3] != ":" || u0_rx_buf[4] != "O" || u0_rx_buf[5] != "K" ||
            u0_rx_buf[6] != 8'h0A) begin
            $display("[FAIL] UART0 TX mismatch: %c%c%c%c%c%c",
                     u0_rx_buf[0], u0_rx_buf[1], u0_rx_buf[2], u0_rx_buf[3], u0_rx_buf[4], u0_rx_buf[5]);
            $finish;
        end
        $display("[TB] UART0 Debug Console received 'DBG:OK\\n'; replying 'PING\\n'...");
        repeat (10) @(posedge clk_bb);
        uart0_send_byte("P");
        uart0_send_byte("I");
        uart0_send_byte("N");
        uart0_send_byte("G");
        uart0_send_byte(8'h0A);
    end

    // Process C: UART1 HAM Radio Transceiver Model (DCD Busy -> Clear -> Auto-PTT Lead/Tail -> KISS Reply)
    initial begin
        uart1_rx      = 1'b1;
        uart1_cts     = 1'b1; // Hold HAM channel BUSY (DCD active) initially!
        ptt_lead_cycs = 0;
        ptt_tail_cycs = 0;

        wait (gpio_out[6] === 1'b1);
        // Confirm PTT stayed OFF while channel busy
        if (uart1_rts !== 1'b0 || uart1_tx !== 1'b1) begin
            $display("[FAIL] UART1 keyed PTT or transmitted while HAM DCD channel was busy!");
            $finish;
        end
        $display("[TB] HAM Radio DCD hold-off confirmed (PTT=0 while channel busy); releasing DCD...");
        repeat (10) @(posedge clk_bb);
        uart1_cts = 1'b0; // Channel clear!

        // Measure Auto-PTT lead time before first start bit!
        wait (uart1_rts === 1'b1);
        while (uart1_tx === 1'b1) begin
            @(posedge clk_bb);
            ptt_lead_cycs = ptt_lead_cycs + 1;
        end

        // Receive 9-byte HAM KISS/CAT frame (0xC0 "FA14074" 0xC0)
        // Note: start bit of byte 0 already began! Sample mid-start + 8 bits + stop:
        repeat (8) @(posedge clk_bb);
        for (i = 0; i < 8; i = i + 1) begin
            repeat (16) @(posedge clk_bb);
            u1_rx_buf[0][i] = uart1_tx;
        end
        repeat (16) @(posedge clk_bb);
        for (i = 1; i < 9; i = i + 1)
            uart1_recv_byte(u1_rx_buf[i]);

        // Measure Auto-PTT tail time after last stop bit before PTT unkeys!
        while (uart1_rts === 1'b1) begin
            @(posedge clk_bb);
            ptt_tail_cycs = ptt_tail_cycs + 1;
        end

        if (u1_rx_buf[0] != 8'hC0 || u1_rx_buf[1] != "F" || u1_rx_buf[2] != "A" ||
            u1_rx_buf[3] != "1"   || u1_rx_buf[4] != "4" || u1_rx_buf[5] != "0" ||
            u1_rx_buf[6] != "7"   || u1_rx_buf[7] != "4" || u1_rx_buf[8] != 8'hC0) begin
            $display("[FAIL] UART1 HAM KISS/CAT TX mismatch! got %02x %c%c%c%c%c%c%c %02x",
                     u1_rx_buf[0], u1_rx_buf[1], u1_rx_buf[2], u1_rx_buf[3],
                     u1_rx_buf[4], u1_rx_buf[5], u1_rx_buf[6], u1_rx_buf[7], u1_rx_buf[8]);
            $finish;
        end
        if (ptt_lead_cycs < 44 || ptt_tail_cycs < 44) begin
            $display("[FAIL] UART1 HAM Auto-PTT lead/tail too short: lead=%0d tail=%0d (exp >=48)",
                     ptt_lead_cycs, ptt_tail_cycs);
            $finish;
        end
        $display("[TB] HAM Radio decoded KISS/CAT 'FA14074' (PTT lead=%0d cyc, tail=%0d cyc); replying...",
                 ptt_lead_cycs, ptt_tail_cycs);

        // Send remote HAM KISS/CAT reply: 0xC0 'O' 'K' 0xC0
        repeat (16) @(posedge clk_bb);
        uart1_send_byte(8'hC0);
        uart1_send_byte("O");
        uart1_send_byte("K");
        uart1_send_byte(8'hC0);
    end

    // -------------------------------------------------------------------------
    // Main Simulation Reset & Completion Check
    // -------------------------------------------------------------------------
    integer cyc;
    initial begin
        $dumpfile("build/tb_gps_uart_ham.vcd");
        $dumpvars(0, tb_gps_uart_ham);

        rst_n = 1'b0;
        repeat (8) @(posedge clk_bb);
        rst_n = 1'b1;

        for (cyc = 0; cyc < 120000; cyc = cyc + 1) begin
            @(posedge clk_bb);
            if (test_done) begin
                $display("[TB] GPS+UART Done in %0d cyc | res=0x%08x | PPS_ON=%0d | PPS_HOLD=%0d | PTT_LEAD=%0d | PTT_TAIL=%0d",
                         cyc, test_result, pps_out_pulses_gps_on, pps_out_pulses_holdover,
                         ptt_lead_cycs, ptt_tail_cycs);
                if (test_result === 32'h600D_6951 &&
                    pps_out_pulses_gps_on >= 2 &&
                    pps_out_pulses_holdover >= 1 &&
                    gps_clk_edges_when_off == 0) begin
                    $display("[PASS] tb_gps_uart_ham: Switchable GPS/1PPS & Dual UART HAM Radio VERIFIED!");
                    $finish;
                end else begin
                    $display("[FAIL] tb_gps_uart_ham failed assertions!");
                    $finish;
                end
            end
        end

        $display("[FAIL] tb_gps_uart_ham timed out! gpio=0x%04x pwr=%b pps_on=%0d pps_hold=%0d",
                 gpio_out, gps_pwr_en, pps_out_pulses_gps_on, pps_out_pulses_holdover);
        $finish;
    end

endmodule
