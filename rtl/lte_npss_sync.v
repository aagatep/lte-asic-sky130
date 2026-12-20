// =============================================================================
// Module:  lte_npss_sync
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   3GPP TS 36.211 §10.2.7.1 Ultra-Low-Power NPSS Timing & CFO Synchronizer.
//   Exploits the 11-OFDM-symbol NPSS binary code cover:
//     S(l) = [ +1, +1, +1, +1, -1, -1, +1, +1, +1, -1, +1 ]  (l = 3..13)
//   The differential adjacent-symbol sign sequence is:
//     D(m) = S(m) * S(m+1) = [ +1, +1, +1, -1, +1, -1, +1, +1, -1, -1 ] (10 transitions)
//   To minimize 130nm SRAM/FF area, incoming 1.92 MSPS I/Q is decimated by 8x
//   (240 kSPS -> 17 samples per OFDM symbol), requiring only a 17-entry delay
//   line for single-symbol differential correlation + a 10-symbol matched
//   filter on the differential products!
//   - CFO-invariant magnitude peak detects subframe timing
//   - Phase of the complex sum directly yields coarse/fractional CFO estimate.
// =============================================================================
`timescale 1ns/1ps

module lte_npss_sync #(
    parameter DECIM_FACTOR = 8,   // 1.92 MSPS / 8 = 240 kSPS
    parameter SYM_LEN_DEC  = 17   // 137 samples / 8 ~= 17 decimated samples/symbol
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire               sync_en,
    input  wire               sync_clear,
    input  wire [15:0]        cfg_threshold,

    // 1.92 MSPS Q1.14 I/Q input from DFE
    input  wire               rx_valid,
    input  wire signed [15:0] rx_i,
    input  wire signed [15:0] rx_q,

    // Sync lock & telemetry outputs
    output reg                sync_locked,
    output reg                sync_pulse,   // Single-cycle pulse on peak detection
    output reg  [15:0]        peak_metric,
    output reg  signed [15:0] cfo_est       // Proportional to Im(R) for AFC loop
);

    // 3GPP NPSS differential sign code D(0..9) = S(l)*S(l+1)
    // S = {+1,+1,+1,+1,-1,-1,+1,+1,+1,-1,+1} -> 10 diffs (1=+1, 0=-1):
    // D = {+1,+1,+1,-1,+1,-1,+1,+1,-1,-1} -> MSB first: 10'b1110101100
    localparam [9:0] NPSS_DIFF_SIGN = 10'b1110101100;

    // 8x Decimation (boxcar integrate-and-dump -> natural anti-aliasing for 180 kHz)
    reg [2:0]         dec_cnt;
    reg signed [18:0] acc_i;
    reg signed [18:0] acc_q;
    reg               dec_valid;
    reg signed [11:0] dec_i;
    reg signed [11:0] dec_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dec_cnt   <= 3'd0;
            acc_i     <= 19'sd0;
            acc_q     <= 19'sd0;
            dec_valid <= 1'b0;
            dec_i     <= 12'sd0;
            dec_q     <= 12'sd0;
        end else if (sync_clear || !sync_en) begin
            dec_cnt   <= 3'd0;
            acc_i     <= 19'sd0;
            acc_q     <= 19'sd0;
            dec_valid <= 1'b0;
        end else begin
            dec_valid <= 1'b0;
            if (rx_valid) begin
                if (dec_cnt == 3'd7) begin
                    dec_cnt   <= 3'd0;
                    dec_i     <= (acc_i + rx_i) >>> 7;
                    dec_q     <= (acc_q + rx_q) >>> 7;
                    acc_i     <= 19'sd0;
                    acc_q     <= 19'sd0;
                    dec_valid <= 1'b1;
                end else begin
                    dec_cnt <= dec_cnt + 3'd1;
                    acc_i   <= acc_i + rx_i;
                    acc_q   <= acc_q + rx_q;
                end
            end
        end
    end

    // 1-OFDM-symbol delay line at 240 kSPS (17 samples)
    reg signed [11:0] dl_i [0:SYM_LEN_DEC-1];
    reg signed [11:0] dl_q [0:SYM_LEN_DEC-1];
    integer idx;

    // Complex conjugate differential product: P(n) = r(n) * conj(r(n - 17))
    wire signed [11:0] prev_i = dl_i[SYM_LEN_DEC-1];
    wire signed [11:0] prev_q = dl_q[SYM_LEN_DEC-1];

    wire signed [23:0] mult_re = (dec_i * prev_i) + (dec_q * prev_q);
    wire signed [23:0] mult_im = (dec_q * prev_i) - (dec_i * prev_q);

    // Sliding 16-sample symbol integrator for P(n)
    reg signed [15:0] sym_re_buf [0:9]; // History of last 10 symbol-spaced integrals
    reg signed [15:0] sym_im_buf [0:9];

    reg [4:0]         sym_sample_cnt;
    reg signed [23:0] sym_sum_re;
    reg signed [23:0] sym_sum_im;

    // Code-cover matched filter across 10 symbol transitions
    // Explicit element wires avoid Verilog-2001 array sensitivity warnings
    wire signed [15:0] sr0 = sym_re_buf[0], sr1 = sym_re_buf[1], sr2 = sym_re_buf[2];
    wire signed [15:0] sr3 = sym_re_buf[3], sr4 = sym_re_buf[4], sr5 = sym_re_buf[5];
    wire signed [15:0] sr6 = sym_re_buf[6], sr7 = sym_re_buf[7], sr8 = sym_re_buf[8], sr9 = sym_re_buf[9];
    wire signed [15:0] si0 = sym_im_buf[0], si1 = sym_im_buf[1], si2 = sym_im_buf[2];
    wire signed [15:0] si3 = sym_im_buf[3], si4 = sym_im_buf[4], si5 = sym_im_buf[5];
    wire signed [15:0] si6 = sym_im_buf[6], si7 = sym_im_buf[7], si8 = sym_im_buf[8], si9 = sym_im_buf[9];

    // NPSS_DIFF_SIGN = 10'b1110101100: [0]=0(-), [1]=0(-), [2]=1(+), [3]=1(+), [4]=0(-),
    //                                  [5]=1(+), [6]=0(-), [7]=1(+), [8]=1(+), [9]=1(+)
    wire signed [20:0] mf_re = -sr0 - sr1 + sr2 + sr3 - sr4 + sr5 - sr6 + sr7 + sr8 + sr9;
    wire signed [20:0] mf_im = -si0 - si1 + si2 + si3 - si4 + si5 - si6 + si7 + si8 + si9;

    // Multiplier-free magnitude approximation: |re| + |im|
    wire [20:0] abs_mf_re = mf_re[20] ? (~mf_re + 21'd1) : mf_re;
    wire [20:0] abs_mf_im = mf_im[20] ? (~mf_im + 21'd1) : mf_im;
    wire [21:0] metric_raw = {1'b0, abs_mf_re} + {1'b0, abs_mf_im};
    wire [15:0] metric_sat = (|metric_raw[21:16]) ? 16'hFFFF : metric_raw[15:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (idx = 0; idx < SYM_LEN_DEC; idx = idx + 1) begin
                dl_i[idx] <= 12'sd0;
                dl_q[idx] <= 12'sd0;
            end
            for (idx = 0; idx < 10; idx = idx + 1) begin
                sym_re_buf[idx] <= 16'sd0;
                sym_im_buf[idx] <= 16'sd0;
            end
            sym_sample_cnt <= 5'd0;
            sym_sum_re     <= 24'sd0;
            sym_sum_im     <= 24'sd0;
            sync_locked    <= 1'b0;
            sync_pulse     <= 1'b0;
            peak_metric    <= 16'd0;
            cfo_est        <= 16'sd0;
        end else if (sync_clear) begin
            sync_locked    <= 1'b0;
            sync_pulse     <= 1'b0;
            peak_metric    <= 16'd0;
            cfo_est        <= 16'sd0;
            sym_sample_cnt <= 5'd0;
            sym_sum_re     <= 24'sd0;
            sym_sum_im     <= 24'sd0;
        end else begin
            sync_pulse <= 1'b0;

            if (sync_en && dec_valid) begin
                // Shift 1-symbol delay line
                dl_i[0] <= dec_i;
                dl_q[0] <= dec_q;
                for (idx = 1; idx < SYM_LEN_DEC; idx = idx + 1) begin
                    dl_i[idx] <= dl_i[idx-1];
                    dl_q[idx] <= dl_q[idx-1];
                end

                // Accumulate over 1 symbol period (17 decimated samples)
                if (sym_sample_cnt == (SYM_LEN_DEC - 1)) begin
                    sym_sample_cnt <= 5'd0;
                    sym_sum_re     <= 24'sd0;
                    sym_sum_im     <= 24'sd0;

                    // Shift new symbol correlation into 10-symbol NPSS code-cover buffer
                    sym_re_buf[0] <= (sym_sum_re + mult_re) >>> 8;
                    sym_im_buf[0] <= (sym_sum_im + mult_im) >>> 8;
                    for (idx = 1; idx < 10; idx = idx + 1) begin
                        sym_re_buf[idx] <= sym_re_buf[idx-1];
                        sym_im_buf[idx] <= sym_im_buf[idx-1];
                    end

                    // Evaluate matched filter peak
                    if (metric_sat > peak_metric) begin
                        peak_metric <= metric_sat;
                    end
                    if (metric_sat >= cfg_threshold) begin
                        sync_locked <= 1'b1;
                        sync_pulse  <= 1'b1;
                        peak_metric <= metric_sat;
                        // Imaginary part of differential sum is proportional to sin(2*pi*CFO*T_sym)
                        cfo_est     <= mf_im[19:4];
                    end
                end else begin
                    sym_sample_cnt <= sym_sample_cnt + 5'd1;
                    sym_sum_re     <= sym_sum_re + mult_re;
                    sym_sum_im     <= sym_sum_im + mult_im;
                end
            end
        end
    end

endmodule
