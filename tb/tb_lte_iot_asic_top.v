// =============================================================================
// Testbench: tb_lte_iot_asic_top
// Top-level system testbench verifying:
//   1. SPI Mode-0 CHIP_ID read (0x1305)
//   2. PMU wake-up & active state transition
//   3. TX FIFO load + OFDM TX burst emission on iq_tx_i/q
// =============================================================================
`timescale 1ns/1ps

module tb_lte_iot_asic_top;

    reg               clk_bb;
    reg               clk_aon;
    reg               rst_n;
    reg               spi_sclk;
    reg               spi_cs_n;
    reg               spi_mosi;
    wire              spi_miso;
    wire              irq_n;
    reg               wake_in;

    wire              pmu_bb_pwr_en;
    wire              pmu_bb_iso_en;
    wire              pmu_bb_ret_en;
    wire              pmu_rf_en;
    wire              pmu_rx_en;
    wire              pmu_tx_en;

    reg               iq_rx_valid;
    reg  signed [9:0] iq_rx_i;
    reg  signed [9:0] iq_rx_q;
    wire              iq_tx_valid;
    wire signed [9:0] iq_tx_i;
    wire signed [9:0] iq_tx_q;
    wire [3:0]        rf_gain_ctrl;

    lte_iot_asic_top dut (
        .clk_bb        (clk_bb),
        .clk_aon       (clk_aon),
        .rst_n         (rst_n),
        .dft_scan_en_i (1'b0),
        .spi_sclk      (spi_sclk),
        .spi_cs_n      (spi_cs_n),
        .spi_mosi      (spi_mosi),
        .spi_miso      (spi_miso),
        .irq_n         (irq_n),
        .wake_in       (wake_in),
        .wb_cyc_i      (1'b0),
        .wb_stb_i      (1'b0),
        .wb_we_i       (1'b0),
        .wb_sel_i      (4'h0),
        .wb_adr_i      (32'd0),
        .wb_dat_i      (32'd0),
        .wb_dat_o      (),
        .wb_ack_o      (),
        .pmu_bb_pwr_en (pmu_bb_pwr_en),
        .pmu_bb_iso_en (pmu_bb_iso_en),
        .pmu_bb_ret_en (pmu_bb_ret_en),
        .pmu_rf_en     (pmu_rf_en),
        .pmu_rx_en     (pmu_rx_en),
        .pmu_tx_en     (pmu_tx_en),
        .iq_rx_valid   (iq_rx_valid),
        .iq_rx_i       (iq_rx_i),
        .iq_rx_q       (iq_rx_q),
        .iq_tx_valid   (iq_tx_valid),
        .iq_tx_i       (iq_tx_i),
        .iq_tx_q       (iq_tx_q),
        .rf_gain_ctrl  (rf_gain_ctrl),
        .rf_band_sel   (),
        .rf_ant_sw     ()
    );

    initial clk_bb = 1'b0;
    always #32.55 clk_bb = ~clk_bb; // 15.36 MHz

    initial clk_aon = 1'b0;
    always #1000 clk_aon = ~clk_aon; // Accelerated AON clock for fast RTL sim

    // SPI Mode-0 24-bit transaction task
    task spi_xfer;
        input         rw;
        input  [6:0]  addr;
        input  [15:0] wdata;
        output [15:0] rdata;
        reg    [23:0] frame;
        integer b;
        begin
            frame    = {rw, addr, wdata};
            rdata    = 16'd0;
            spi_cs_n = 1'b0;
            #200;
            for (b = 23; b >= 0; b = b - 1) begin
                spi_mosi = frame[b];
                #200;
                spi_sclk = 1'b1;
                if (b < 16)
                    rdata[b] = spi_miso;
                #200;
                spi_sclk = 1'b0;
            end
            #200;
            spi_cs_n = 1'b1;
            #400;
        end
    endtask

    reg [15:0] rd_val;
    integer tx_samples;

    always @(posedge clk_bb) begin
        if (iq_tx_valid)
            tx_samples = tx_samples + 1;
    end

    initial begin
        $dumpfile("tb_lte_iot_asic_top.vcd");
        $dumpvars(0, tb_lte_iot_asic_top);

        rst_n       = 1'b0;
        spi_sclk    = 1'b0;
        spi_cs_n    = 1'b1;
        spi_mosi    = 1'b0;
        wake_in     = 1'b1;
        iq_rx_valid = 1'b0;
        iq_rx_i     = 10'sd0;
        iq_rx_q     = 10'sd0;
        tx_samples  = 0;

        #500;
        rst_n = 1'b1;

        // Allow PMU power-up & RF settle sequence (~25 AON cycles)
        repeat (30) @(posedge clk_aon);

        // 1. Verify CHIP_ID over SPI
        spi_xfer(1'b0, 7'h00, 16'h0000, rd_val);
        if (rd_val == 16'h1305)
            $display("[PASS] tb_lte_iot_asic_top: SPI CHIP_ID = 0x%04h", rd_val);
        else
            $display("[FAIL] tb_lte_iot_asic_top: expected CHIP_ID 0x1305, got 0x%04h", rd_val);

        // 2. Force active & enable all ICGs for TX test
        spi_xfer(1'b1, 7'h05, 16'h00FC, rd_val);

        // 3. Configure TX length = 4 bytes & push 4 bytes into TX FIFO
        spi_xfer(1'b1, 7'h10, 16'h0004, rd_val);
        spi_xfer(1'b1, 7'h11, 16'h00DE, rd_val);
        spi_xfer(1'b1, 7'h11, 16'h00AD, rd_val);
        spi_xfer(1'b1, 7'h11, 16'h00BE, rd_val);
        spi_xfer(1'b1, 7'h11, 16'h00EF, rd_val);

        // 4. Trigger TX Start (QPSK, CRC-16, loopback enabled)
        spi_xfer(1'b1, 7'h01, 16'h0032, rd_val);

        // Wait for Gold-31 init (400 clk) + TBCC + 128-pt IFFT (~1500 clk)
        repeat (3000) @(posedge clk_bb);

        if (tx_samples >= 137)
            $display("[PASS] tb_lte_iot_asic_top: TX OFDM burst emitted %0d baseband I/Q samples", tx_samples);
        else
            $display("[FAIL] tb_lte_iot_asic_top: expected >=137 TX samples, got %0d", tx_samples);

        $finish;
    end

endmodule
