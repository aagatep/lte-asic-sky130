// =============================================================================
// Testbench: tb_fec_codec
// Verifies 3GPP TS 36.212 K=7 Rate-1/3 TBCC Encoder & 64-State Viterbi Decoder
// including noisy channel bit-flip correction.
// =============================================================================
`timescale 1ns/1ps

module tb_fec_codec;

    reg              clk;
    reg              rst_n;
    reg              enc_init;
    reg  [5:0]       enc_init_state;
    reg              enc_in_valid;
    reg              enc_in_bit;
    wire             enc_out_valid;
    wire [2:0]       enc_out_bits;

    reg              dec_init;
    reg              dec_in_valid;
    reg  signed [3:0] dec_llr0, dec_llr1, dec_llr2;
    reg              dec_flush;
    wire             dec_ready;
    wire             dec_out_valid;
    wire             dec_out_bit;

    lte_fec_codec #(
        .TB_DEPTH(32)
    ) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .enc_init       (enc_init),
        .enc_init_state (enc_init_state),
        .enc_in_valid   (enc_in_valid),
        .enc_in_bit     (enc_in_bit),
        .enc_out_valid  (enc_out_valid),
        .enc_out_bits   (enc_out_bits),
        .dec_init       (dec_init),
        .dec_in_valid   (dec_in_valid),
        .dec_llr0       (dec_llr0),
        .dec_llr1       (dec_llr1),
        .dec_llr2       (dec_llr2),
        .dec_flush      (dec_flush),
        .dec_ready      (dec_ready),
        .dec_out_valid  (dec_out_valid),
        .dec_out_bit    (dec_out_bit)
    );

    initial clk = 1'b0;
    always #32.55 clk = ~clk;

    localparam NBITS = 48;
    reg [NBITS-1:0] tx_msg;
    reg [2:0]       coded_mem [0:NBITS+31];
    reg [NBITS-1:0] rx_msg;
    integer i, rx_idx, errs;

    initial begin
        $dumpfile("tb_fec_codec.vcd");
        $dumpvars(0, tb_fec_codec);

        tx_msg         = 48'hA5_3C_7E_19_C0_5A;
        rx_msg         = 48'd0;
        rst_n          = 1'b0;
        enc_init       = 1'b0;
        enc_init_state = 6'd0;
        enc_in_valid   = 1'b0;
        enc_in_bit     = 1'b0;
        dec_init       = 1'b0;
        dec_in_valid   = 1'b0;
        dec_llr0       = 4'sd0;
        dec_llr1       = 4'sd0;
        dec_llr2       = 4'sd0;
        dec_flush      = 1'b0;

        #200;
        rst_n = 1'b1;
        @(posedge clk);

        // Initialize encoder & decoder
        enc_init = 1'b1;
        dec_init = 1'b1;
        @(posedge clk);
        enc_init = 1'b0;
        dec_init = 1'b0;

        // Encode NBITS payload + 32 zero flush bits
        for (i = 0; i < NBITS + 32; i = i + 1) begin
            enc_in_valid = 1'b1;
            enc_in_bit   = (i < NBITS) ? tx_msg[NBITS - 1 - i] : 1'b0;
            @(posedge clk);
            #1;
            coded_mem[i] = enc_out_bits;
        end
        enc_in_valid = 1'b0;

        // Feed into Viterbi decoder with injected single-bit channel errors every 10th symbol
        rx_idx = 0;
        for (i = 0; i < NBITS + 32; i = i + 1) begin
            wait(dec_ready);
            @(posedge clk);
            dec_in_valid = 1'b1;
            // Flip bit 1 every 10th symbol to test FEC error correction
            dec_llr0 = coded_mem[i][2] ? -4'sd6 : 4'sd6;
            dec_llr1 = ((i % 10) == 5) ? (coded_mem[i][1] ? 4'sd5 : -4'sd5)
                                       : (coded_mem[i][1] ? -4'sd6 : 4'sd6);
            dec_llr2 = coded_mem[i][0] ? -4'sd6 : 4'sd6;
            @(posedge clk);
            dec_in_valid = 1'b0;

            // Wait for ACS + optional traceback output
            repeat (110) begin
                @(posedge clk);
                if (dec_out_valid && rx_idx < NBITS) begin
                    rx_msg[NBITS - 1 - rx_idx] = dec_out_bit;
                    rx_idx = rx_idx + 1;
                end
            end
        end

        errs = 0;
        for (i = 0; i < NBITS; i = i + 1) begin
            if (rx_msg[i] !== tx_msg[i])
                errs = errs + 1;
        end

        if (errs == 0)
            $display("[PASS] tb_fec_codec: 48-bit payload decoded with 0 errors under injected channel flips (TX=%h RX=%h)", tx_msg, rx_msg);
        else
            $display("[FAIL] tb_fec_codec: %0d bit errors (TX=%h RX=%h)", errs, tx_msg, rx_msg);

        $finish;
    end

endmodule
