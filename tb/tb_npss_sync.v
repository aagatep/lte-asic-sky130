// =============================================================================
// Testbench: tb_npss_sync
// Verifies 3GPP TS 36.211 NPSS 11-OFDM-symbol code-cover detector lock
// =============================================================================
`timescale 1ns/1ps

module tb_npss_sync;

    reg               clk;
    reg               rst_n;
    reg               sync_en;
    reg               sync_clear;
    reg  [15:0]       cfg_threshold;
    reg               rx_valid;
    reg  signed [15:0] rx_i;
    reg  signed [15:0] rx_q;
    wire              sync_locked;
    wire              sync_pulse;
    wire [15:0]       peak_metric;
    wire signed [15:0] cfo_est;

    lte_npss_sync dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .sync_en       (sync_en),
        .sync_clear    (sync_clear),
        .cfg_threshold (cfg_threshold),
        .rx_valid      (rx_valid),
        .rx_i          (rx_i),
        .rx_q          (rx_q),
        .sync_locked   (sync_locked),
        .sync_pulse    (sync_pulse),
        .peak_metric   (peak_metric),
        .cfo_est       (cfo_est)
    );

    initial clk = 1'b0;
    always #32.55 clk = ~clk;

    // 3GPP NPSS 11-symbol code cover: S(0..10) = {+1,+1,+1,+1,-1,-1,+1,+1,+1,-1,+1}
    reg [10:0] npss_s;
    integer sym, s, sign_val;

    initial begin
        $dumpfile("tb_npss_sync.vcd");
        $dumpvars(0, tb_npss_sync);

        npss_s        = 11'b11110011101;
        rst_n         = 1'b0;
        sync_en       = 1'b0;
        sync_clear    = 1'b0;
        cfg_threshold = 16'd500;
        rx_valid      = 1'b0;
        rx_i          = 16'sd0;
        rx_q          = 16'sd0;

        #200;
        rst_n   = 1'b1;
        sync_en = 1'b1;

        // Stream 11 NPSS OFDM symbols (17*8 = 136 samples per symbol @ 1.92 MSPS)
        for (sym = 0; sym < 11; sym = sym + 1) begin
            sign_val = npss_s[10 - sym] ? 1 : -1;
            for (s = 0; s < 136; s = s + 1) begin
                @(posedge clk);
                rx_valid = 1'b1;
                rx_i     = sign_val * 16'sd4096;
                rx_q     = sign_val * 16'sd2048;
                @(posedge clk);
                rx_valid = 1'b0;
                repeat (6) @(posedge clk);
            end
        end

        repeat (200) @(posedge clk);

        if (sync_locked)
            $display("[PASS] tb_npss_sync: NPSS sync_locked=1, peak_metric=%0d, cfo_est=%0d", peak_metric, cfo_est);
        else
            $display("[FAIL] tb_npss_sync: did not lock (peak_metric=%0d)", peak_metric);

        $finish;
    end

endmodule
