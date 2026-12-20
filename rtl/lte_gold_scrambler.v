// =============================================================================
// Module:  lte_gold_scrambler
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   Exact 3GPP TS 36.211 §7.2 Pseudo-Random Length-31 Gold Sequence Generator
//   used for LTE / NB-IoT / 5G NR physical channel scrambling & descrambling:
//     x1(n+31) = (x1(n+3) + x1(n)) mod 2
//     x2(n+31) = (x2(n+3) + x2(n+2) + x2(n+1) + x2(n)) mod 2
//     c(n)     = (x1(n+1600) + x2(n+1600)) mod 2
//   Performs the 1600-cycle Nc fast-forward automatically in 400 cycles (4b/clk)
//   upon seed_load so minimal power and latency are spent on initialization.
// =============================================================================
`timescale 1ns/1ps

module lte_gold_scrambler (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        seed_load,
    input  wire [30:0] c_init,
    input  wire        step_en,      // Advance 1 bit when ready
    input  wire        bit_in,       // Data bit to scramble / descramble
    output reg         ready,        // 1 once Nc=1600 advance is complete
    output wire        c_bit,        // Raw Gold PRBS bit c(n)
    output wire        bit_out       // bit_in ^ c(n)
);

    reg [30:0] x1;
    reg [30:0] x2;
    reg [8:0]  ff_cnt; // 400 cycles * 4 bits/cycle = 1600 bits exact

    // 1-step next-state functions
    function [30:0] step_x1;
        input [30:0] s;
        reg fb;
        begin
            fb      = s[3] ^ s[0];
            step_x1 = {fb, s[30:1]};
        end
    endfunction

    function [30:0] step_x2;
        input [30:0] s;
        reg fb;
        begin
            fb      = s[3] ^ s[2] ^ s[1] ^ s[0];
            step_x2 = {fb, s[30:1]};
        end
    endfunction

    // 4-step unrolled advance for Nc=1600 initialization (400 cycles)
    wire [30:0] x1_s1 = step_x1(x1);
    wire [30:0] x1_s2 = step_x1(x1_s1);
    wire [30:0] x1_s3 = step_x1(x1_s2);
    wire [30:0] x1_s4 = step_x1(x1_s3);

    wire [30:0] x2_s1 = step_x2(x2);
    wire [30:0] x2_s2 = step_x2(x2_s1);
    wire [30:0] x2_s3 = step_x2(x2_s2);
    wire [30:0] x2_s4 = step_x2(x2_s3);

    assign c_bit   = x1[0] ^ x2[0];
    assign bit_out = bit_in ^ c_bit;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x1     <= 31'h0000_0001;
            x2     <= 31'h0000_0001;
            ff_cnt <= 9'd0;
            ready  <= 1'b0;
        end else if (seed_load) begin
            x1     <= 31'h0000_0001; // x1(0)=1, x1(1..30)=0 per TS 36.211
            x2     <= c_init;
            ff_cnt <= 9'd400;
            ready  <= 1'b0;
        end else if (ff_cnt != 9'd0) begin
            x1     <= x1_s4;
            x2     <= x2_s4;
            ff_cnt <= ff_cnt - 9'd1;
            if (ff_cnt == 9'd1)
                ready <= 1'b1;
        end else if (step_en && ready) begin
            x1 <= x1_s1;
            x2 <= x2_s1;
        end
    end

endmodule
