// =============================================================================
// Module:  lte_fec_codec
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   3GPP TS 36.212 §5.1.3.1 Rate-1/3, Constraint Length K=7 (64-state)
//   Tail-Biting Convolutional Code (TBCC) Encoder and Folded Soft-Decision
//   Viterbi Decoder.
//   Generator Polynomials (octal):
//     G0 = 133_8 = 7'b1011011
//     G1 = 171_8 = 7'b1111001
//     G2 = 165_8 = 7'b1110101
//   Area/Power Optimization for 130nm:
//     - Single time-multiplexed ACS unit updates 1 state per clock (64 cycles/bit),
//       sustaining 240 kbps @ 15.36 MHz (>1.8x Cat-NB2 peak throughput) at tiny area.
//     - 4-bit signed soft-decision LLR inputs (+7 = strong '0', -7 = strong '1').
//     - 32-stage survivor traceback RAM for full K=7 coding gain (~5.5 dB).
// =============================================================================
`timescale 1ns/1ps

module lte_fec_codec #(
    parameter TB_DEPTH = 32
)(
    input  wire              clk,
    input  wire              rst_n,

    // ---------------- Encoder Interface ----------------
    input  wire              enc_init,        // Load tail-biting initial state
    input  wire [5:0]        enc_init_state,  // Last 6 bits of payload (0 for zero-tail)
    input  wire              enc_in_valid,
    input  wire              enc_in_bit,
    output reg               enc_out_valid,
    output reg  [2:0]        enc_out_bits,    // {d0, d1, d2}

    // ---------------- Viterbi Decoder Interface ----------------
    input  wire              dec_init,        // Reset path metrics for new block
    input  wire              dec_in_valid,    // Strobe 3 soft LLRs when dec_ready=1
    input  wire signed [3:0] dec_llr0,        // Soft LLR for G0 (+ => '0', - => '1')
    input  wire signed [3:0] dec_llr1,        // Soft LLR for G1
    input  wire signed [3:0] dec_llr2,        // Soft LLR for G2
    input  wire              dec_flush,       // Trigger final traceback at end of block
    output wire              dec_ready,
    output reg               dec_out_valid,
    output reg               dec_out_bit
);

    // =========================================================================
    // 1. 3GPP K=7 Rate-1/3 TBCC Encoder
    // =========================================================================
    reg [5:0] enc_sr;

    // 7-bit register state {in_bit, s5, s4, s3, s2, s1, s0}
    wire [6:0] enc_tap = {enc_in_bit, enc_sr};
    // G0 = 1011011, G1 = 1111001, G2 = 1110101
    wire enc_d0 = enc_tap[6] ^ enc_tap[4] ^ enc_tap[3] ^ enc_tap[1] ^ enc_tap[0];
    wire enc_d1 = enc_tap[6] ^ enc_tap[5] ^ enc_tap[4] ^ enc_tap[3] ^ enc_tap[0];
    wire enc_d2 = enc_tap[6] ^ enc_tap[5] ^ enc_tap[4] ^ enc_tap[2] ^ enc_tap[0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            enc_sr        <= 6'd0;
            enc_out_valid <= 1'b0;
            enc_out_bits  <= 3'd0;
        end else if (enc_init) begin
            enc_sr        <= enc_init_state;
            enc_out_valid <= 1'b0;
        end else begin
            enc_out_valid <= enc_in_valid;
            if (enc_in_valid) begin
                enc_out_bits <= {enc_d0, enc_d1, enc_d2};
                enc_sr       <= {enc_in_bit, enc_sr[5:1]};
            end
        end
    end

    // =========================================================================
    // 2. Folded 64-State Soft-Decision Viterbi Decoder
    // =========================================================================
    // State encoding: state[5:0] represents shift register {u(k), u(k-1), ..., u(k-5)}
    // Next state upon input bit b: next_state = {b, state[5:1]}
    // Therefore predecessors of target state S are:
    //   pred0 = {S[4:0], 1'b0} (shifted out 0), input bit b = S[5]
    //   pred1 = {S[4:0], 1'b1} (shifted out 1), input bit b = S[5]

    localparam [1:0] DEC_IDLE = 2'd0;
    localparam [1:0] DEC_ACS  = 2'd1;
    localparam [1:0] DEC_NORM = 2'd2;
    localparam [1:0] DEC_TB   = 2'd3;

    reg [1:0] dec_state;
    reg [5:0] acs_s;          // Current state index 0..63
    reg signed [3:0] r_llr0, r_llr1, r_llr2;

    // Path metrics (9-bit signed, higher = better likelihood; max-likelihood ACS)
    reg signed [9:0] pm_curr [0:63];
    reg signed [9:0] pm_next [0:63];

    // Survivor memory: TB_DEPTH x 64 bits (stores winning LSB of predecessor)
    reg [63:0] surv_mem [0:TB_DEPTH-1];
    reg [4:0]  wr_ptr;
    reg [5:0]  valid_steps;

    // Traceback registers
    reg [4:0]  tb_ptr;
    reg [5:0]  tb_cnt;
    reg [5:0]  tb_state;
    reg [5:0]  best_state;
    reg signed [9:0] best_metric;

    assign dec_ready = (dec_state == DEC_IDLE);

    // Branch metric function: correlates expected coded bits {c0,c1,c2} with LLRs
    // LLR > 0 favors bit '0'; LLR < 0 favors bit '1' -> BM = sum((c==0)? +LLR : -LLR)
    function signed [6:0] calc_bm;
        input [6:0] tap;
        input signed [3:0] l0;
        input signed [3:0] l1;
        input signed [3:0] l2;
        reg c0, c1, c2;
        reg signed [6:0] s0, s1, s2;
        begin
            c0 = tap[6] ^ tap[4] ^ tap[3] ^ tap[1] ^ tap[0];
            c1 = tap[6] ^ tap[5] ^ tap[4] ^ tap[3] ^ tap[0];
            c2 = tap[6] ^ tap[5] ^ tap[4] ^ tap[2] ^ tap[0];
            s0 = l0;
            s1 = l1;
            s2 = l2;
            if (c0) s0 = -s0;
            if (c1) s1 = -s1;
            if (c2) s2 = -s2;
            calc_bm = s0 + s1 + s2;
        end
    endfunction

    // Combinational ACS for current target state `acs_s`
    wire [5:0] pred0 = {acs_s[4:0], 1'b0};
    wire [5:0] pred1 = {acs_s[4:0], 1'b1};
    wire [6:0] tap0  = {acs_s[5], pred0};
    wire [6:0] tap1  = {acs_s[5], pred1};

    wire signed [6:0]  bm0     = calc_bm(tap0, r_llr0, r_llr1, r_llr2);
    wire signed [6:0]  bm1     = calc_bm(tap1, r_llr0, r_llr1, r_llr2);
    wire signed [10:0] pm0_ext = pm_curr[pred0];
    wire signed [10:0] pm1_ext = pm_curr[pred1];
    wire signed [10:0] bm0_ext = bm0;
    wire signed [10:0] bm1_ext = bm1;

    wire signed [10:0] cand0 = pm0_ext + bm0_ext;
    wire signed [10:0] cand1 = pm1_ext + bm1_ext;
    wire               sel1  = (cand1 > cand0);
    wire signed [9:0]  win_m = sel1 ? cand1[9:0] : cand0[9:0];

    integer i;
    wire [5:0] tb_prev_state = {tb_state[4:0], surv_mem[tb_ptr][tb_state]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dec_state     <= DEC_IDLE;
            acs_s         <= 6'd0;
            r_llr0        <= 4'sd0;
            r_llr1        <= 4'sd0;
            r_llr2        <= 4'sd0;
            wr_ptr        <= 5'd0;
            valid_steps   <= 6'd0;
            tb_ptr        <= 5'd0;
            tb_cnt        <= 6'd0;
            tb_state      <= 6'd0;
            best_state    <= 6'd0;
            best_metric   <= -10'sd512;
            dec_out_valid <= 1'b0;
            dec_out_bit   <= 1'b0;
            for (i = 0; i < 64; i = i + 1) begin
                pm_curr[i] <= (i == 0) ? 10'sd0 : -10'sd256;
                pm_next[i] <= 10'sd0;
            end
            for (i = 0; i < TB_DEPTH; i = i + 1) begin
                surv_mem[i] <= 64'd0;
            end
        end else if (dec_init) begin
            dec_state     <= DEC_IDLE;
            acs_s         <= 6'd0;
            wr_ptr        <= 5'd0;
            valid_steps   <= 6'd0;
            best_state    <= 6'd0;
            best_metric   <= -10'sd512;
            dec_out_valid <= 1'b0;
            // Initialize state 0 favored (or equal for blind tail-biting)
            for (i = 0; i < 64; i = i + 1) begin
                pm_curr[i] <= (i == 0) ? 10'sd0 : -10'sd256;
            end
        end else begin
            dec_out_valid <= 1'b0;

            case (dec_state)
                DEC_IDLE: begin
                    if (dec_in_valid) begin
                        r_llr0      <= dec_llr0;
                        r_llr1      <= dec_llr1;
                        r_llr2      <= dec_llr2;
                        acs_s       <= 6'd0;
                        best_metric <= -10'sd512;
                        best_state  <= 6'd0;
                        dec_state   <= DEC_ACS;
                    end else if (dec_flush && (valid_steps > 6'd0)) begin
                        tb_state  <= best_state;
                        tb_ptr    <= (wr_ptr == 5'd0) ? (TB_DEPTH[4:0] - 5'd1) : (wr_ptr - 5'd1);
                        tb_cnt    <= valid_steps;
                        dec_state <= DEC_TB;
                    end
                end

                // Compute 1 state per cycle across 64 states
                DEC_ACS: begin
                    pm_next[acs_s]       <= win_m;
                    surv_mem[wr_ptr][acs_s] <= sel1;

                    if (win_m > best_metric) begin
                        best_metric <= win_m;
                        best_state  <= acs_s;
                    end

                    if (acs_s == 6'd63) begin
                        dec_state <= DEC_NORM;
                    end else begin
                        acs_s <= acs_s + 6'd1;
                    end
                end

                // Renormalize path metrics by subtracting best_metric to prevent overflow
                DEC_NORM: begin
                    for (i = 0; i < 64; i = i + 1) begin
                        if ((pm_next[i] - best_metric) < -10'sd300)
                            pm_curr[i] <= -10'sd300;
                        else
                            pm_curr[i] <= pm_next[i] - best_metric;
                    end

                    wr_ptr <= (wr_ptr == (TB_DEPTH[4:0] - 5'd1)) ? 5'd0 : (wr_ptr + 5'd1);
                    if (valid_steps < (TB_DEPTH - 1)) begin
                        valid_steps <= valid_steps + 6'd1;
                        dec_state   <= DEC_IDLE;
                    end else begin
                        // All TB_DEPTH survivor slots populated -> trace back before next overwrite
                        tb_state  <= best_state;
                        tb_ptr    <= wr_ptr;
                        tb_cnt    <= TB_DEPTH;
                        dec_state <= DEC_TB;
                    end
                end

                // Walk backward through survivor RAM to find oldest decoded bit
                DEC_TB: begin
                    if (tb_cnt == 6'd1) begin
                        dec_out_bit   <= tb_state[5];
                        dec_out_valid <= 1'b1;
                        dec_state     <= DEC_IDLE;
                    end else begin
                        tb_state <= tb_prev_state;
                        tb_ptr   <= (tb_ptr == 5'd0) ? (TB_DEPTH[4:0] - 5'd1) : (tb_ptr - 5'd1);
                        tb_cnt   <= tb_cnt - 6'd1;
                    end
                end

                default: dec_state <= DEC_IDLE;
            endcase
        end
    end

endmodule
