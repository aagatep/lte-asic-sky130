// =============================================================================
// Testbench: tb_fft128
// Verifies 128-point Radix-2 FFT/IFFT Engine (single-tone peak & IFFT+CP mode)
// =============================================================================
`timescale 1ns/1ps

module tb_fft128;

    reg               clk;
    reg               rst_n;
    reg               start;
    reg               inv_mode;
    reg               cp_enable;
    reg  [2:0]        sym_in_slot;
    reg               in_valid;
    reg  signed [15:0] in_re;
    reg  signed [15:0] in_im;
    wire              in_ready;
    wire              out_valid;
    wire [6:0]        out_idx;
    wire signed [15:0] out_re;
    wire signed [15:0] out_im;
    wire              busy;
    wire              done;

    lte_fft128 dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .start       (start),
        .inv_mode    (inv_mode),
        .cp_enable   (cp_enable),
        .sym_in_slot (sym_in_slot),
        .in_valid    (in_valid),
        .in_re       (in_re),
        .in_im       (in_im),
        .in_ready    (in_ready),
        .out_valid   (out_valid),
        .out_idx     (out_idx),
        .out_re      (out_re),
        .out_im      (out_im),
        .busy        (busy),
        .done        (done)
    );

    initial clk = 1'b0;
    always #32.55 clk = ~clk; // 15.36 MHz

    integer k;
    integer out_count;
    integer max_mag;
    integer max_bin;
    integer mag;

    initial begin
        $dumpfile("tb_fft128.vcd");
        $dumpvars(0, tb_fft128);

        rst_n       = 1'b0;
        start       = 1'b0;
        inv_mode    = 1'b0;
        cp_enable   = 1'b0;
        sym_in_slot = 3'd0;
        in_valid    = 1'b0;
        in_re       = 16'sd0;
        in_im       = 16'sd0;
        out_count   = 0;
        max_mag     = 0;
        max_bin     = -1;

        #200;
        rst_n = 1'b1;
        @(posedge clk);

        // Test 1: Forward FFT of DC impulse -> flat spectrum (bin 0 peak on constant input)
        start = 1'b1;
        @(posedge clk);
        start = 1'b0;

        for (k = 0; k < 128; k = k + 1) begin
            wait(in_ready);
            in_valid = 1'b1;
            in_re    = 16'sd8192; // Constant DC tone -> should concentrate at bin 0
            in_im    = 16'sd0;
            @(posedge clk);
        end
        in_valid = 1'b0;

        while (!done) begin
            @(posedge clk);
            if (out_valid) begin
                mag = (out_re < 0 ? -out_re : out_re) + (out_im < 0 ? -out_im : out_im);
                if (mag > max_mag) begin
                    max_mag = mag;
                    max_bin = out_idx;
                end
                out_count = out_count + 1;
            end
        end

        if (max_bin == 0 && out_count == 128)
            $display("[PASS] tb_fft128 Test 1 (Forward FFT DC tone): peak bin=%0d mag=%0d", max_bin, max_mag);
        else
            $display("[FAIL] tb_fft128 Test 1: peak bin=%0d count=%0d", max_bin, out_count);

        // Test 2: IFFT with 3GPP normal CP enabled on sym 0 (expects 128 + 10 = 138 outputs)
        @(posedge clk);
        inv_mode    = 1'b1;
        cp_enable   = 1'b1;
        sym_in_slot = 3'd0;
        out_count   = 0;
        start       = 1'b1;
        @(posedge clk);
        start       = 1'b0;

        for (k = 0; k < 128; k = k + 1) begin
            wait(in_ready);
            in_valid = 1'b1;
            in_re    = (k == 3) ? 16'sd11585 : 16'sd0;
            in_im    = (k == 3) ? 16'sd11585 : 16'sd0;
            @(posedge clk);
        end
        in_valid = 1'b0;

        while (!done) begin
            @(posedge clk);
            if (out_valid)
                out_count = out_count + 1;
        end

        if (out_count == 138)
            $display("[PASS] tb_fft128 Test 2 (IFFT + 3GPP CP=10): emitted %0d samples", out_count);
        else
            $display("[FAIL] tb_fft128 Test 2: expected 138 samples, got %0d", out_count);

        $finish;
    end

endmodule
