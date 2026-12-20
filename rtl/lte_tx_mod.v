// =============================================================================
// Module:  lte_tx_mod
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   3GPP TS 36.211 / Rel-17 Modulation Mapper & Soft-Decision RX Demapper
//   Fixed-point Q1.14 constellation outputs (unit average energy = 16384):
//   - mod_order == 2'b00: pi/2-BPSK   (NB-IoT ultra-low-PAPR single-tone UL)
//   - mod_order == 2'b01: QPSK        (NB-IoT DL/UL & 5G mMTC standard)
//   - mod_order == 2'b10: pi/4-QPSK   (NB-IoT single-tone UL low-PAPR)
//   - mod_order == 2'b11: 16-QAM      (3GPP Rel-17 high-throughput NB-IoT)
// =============================================================================
`timescale 1ns/1ps

module lte_tx_mod (
    input  wire               clk,
    input  wire               rst_n,
    input  wire [1:0]         mod_order,
    input  wire               sym_reset,   // Reset pi/2 & pi/4 phase toggle

    // TX Mapper interface (1..4 bits per symbol in bits_in[3:0])
    input  wire               tx_valid_in,
    input  wire [3:0]         tx_bits_in,
    output reg                tx_valid_out,
    output reg  signed [15:0] tx_i_out,
    output reg  signed [15:0] tx_q_out,

    // RX Soft-Decision Demapper (produces 4-bit signed LLRs per bit: +7..-7)
    input  wire               rx_valid_in,
    input  wire signed [15:0] rx_i_in,
    input  wire signed [15:0] rx_q_in,
    output reg                rx_valid_out,
    output reg  signed [3:0]  rx_llr0,
    output reg  signed [3:0]  rx_llr1,
    output reg  signed [3:0]  rx_llr2,
    output reg  signed [3:0]  rx_llr3
);

    // Q1.14 Constellation Amplitudes (1.0 = 16384)
    // 1/sqrt(2)  = 0.707107 -> 11585
    // 1/sqrt(10) = 0.316228 -> 5181
    // 3/sqrt(10) = 0.948683 -> 15543
    // 2/sqrt(10) = 0.632456 -> 10362 (16-QAM inner/outer decision boundary)
    localparam signed [15:0] AMP_QPSK   = 16'sd11585;
    localparam signed [15:0] AMP_UNIT   = 16'sd16384;
    localparam signed [15:0] AMP_16Q_1  = 16'sd5181;
    localparam signed [15:0] AMP_16Q_3  = 16'sd15543;
    localparam signed [15:0] THR_16QAM  = 16'sd10362;

    reg tx_phase_odd;
    reg rx_phase_odd;

    // Clamp 16-bit scaled LLR value to 4-bit signed [-7..+7]
    // Convention: positive LLR => bit '0' more likely; negative => bit '1'
    function signed [3:0] clamp_llr;
        input signed [15:0] x;
        reg signed [15:0] shifted;
        begin
            shifted = x >>> 11; // Scale ~11585 -> ~5
            if (shifted > 16'sd7)
                clamp_llr = 4'sd7;
            else if (shifted < -16'sd7)
                clamp_llr = -4'sd7;
            else
                clamp_llr = shifted[3:0];
        end
    endfunction

    // Helper for 16-QAM magnitude-bit LLR: |x| < 2/sqrt(10) => bit=0 (+)
    function signed [15:0] abs16;
        input signed [15:0] x;
        begin
            abs16 = x[15] ? (-x) : x;
        end
    endfunction

    // TX Constellation Mapper
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_phase_odd <= 1'b0;
            tx_valid_out <= 1'b0;
            tx_i_out     <= 16'sd0;
            tx_q_out     <= 16'sd0;
        end else if (sym_reset) begin
            tx_phase_odd <= 1'b0;
            tx_valid_out <= 1'b0;
        end else begin
            tx_valid_out <= tx_valid_in;
            if (tx_valid_in) begin
                tx_phase_odd <= ~tx_phase_odd;
                case (mod_order)
                    // pi/2-BPSK per 3GPP TS 36.211 §7.1.1
                    2'b00: begin
                        if (!tx_phase_odd) begin
                            tx_i_out <= tx_bits_in[0] ? -AMP_QPSK : AMP_QPSK;
                            tx_q_out <= tx_bits_in[0] ? -AMP_QPSK : AMP_QPSK;
                        end else begin
                            tx_i_out <= tx_bits_in[0] ?  AMP_QPSK : -AMP_QPSK;
                            tx_q_out <= tx_bits_in[0] ? -AMP_QPSK :  AMP_QPSK;
                        end
                    end

                    // Standard QPSK (3GPP TS 36.211 §7.1.2)
                    2'b01: begin
                        tx_i_out <= tx_bits_in[0] ? -AMP_QPSK : AMP_QPSK;
                        tx_q_out <= tx_bits_in[1] ? -AMP_QPSK : AMP_QPSK;
                    end

                    // pi/4-QPSK (alternating 45-deg rotated QPSK for low PAPR)
                    2'b10: begin
                        if (!tx_phase_odd) begin
                            tx_i_out <= tx_bits_in[0] ? -AMP_QPSK : AMP_QPSK;
                            tx_q_out <= tx_bits_in[1] ? -AMP_QPSK : AMP_QPSK;
                        end else begin
                            // +45 deg rotation of QPSK: (I,Q) -> ((I-Q)/sqrt2, (I+Q)/sqrt2)
                            case (tx_bits_in[1:0])
                                2'b00: begin tx_i_out <=  16'sd0;    tx_q_out <=  AMP_UNIT; end
                                2'b01: begin tx_i_out <=  AMP_UNIT;  tx_q_out <=  16'sd0;   end
                                2'b10: begin tx_i_out <= -AMP_UNIT;  tx_q_out <=  16'sd0;   end
                                2'b11: begin tx_i_out <=  16'sd0;    tx_q_out <= -AMP_UNIT; end
                            endcase
                        end
                    end

                    // 16-QAM Gray-coded (3GPP TS 36.211 §7.1.3, Rel-17 NB-IoT)
                    // b0: sign(I), b1: sign(Q), b2: |I| (0=inner,1=outer), b3: |Q|
                    2'b11: begin
                        case ({tx_bits_in[0], tx_bits_in[2]})
                            2'b00: tx_i_out <=  AMP_16Q_1;
                            2'b01: tx_i_out <=  AMP_16Q_3;
                            2'b10: tx_i_out <= -AMP_16Q_1;
                            2'b11: tx_i_out <= -AMP_16Q_3;
                        endcase
                        case ({tx_bits_in[1], tx_bits_in[3]})
                            2'b00: tx_q_out <=  AMP_16Q_1;
                            2'b01: tx_q_out <=  AMP_16Q_3;
                            2'b10: tx_q_out <= -AMP_16Q_1;
                            2'b11: tx_q_out <= -AMP_16Q_3;
                        endcase
                    end
                endcase
            end
        end
    end

    // RX Soft-Decision LLR Demapper
    wire signed [15:0] rot_i_plus_q  = (rx_i_in >>> 1) + (rx_q_in >>> 1);
    wire signed [15:0] rot_q_minus_i = (rx_q_in >>> 1) - (rx_i_in >>> 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_phase_odd <= 1'b0;
            rx_valid_out <= 1'b0;
            rx_llr0      <= 4'sd0;
            rx_llr1      <= 4'sd0;
            rx_llr2      <= 4'sd0;
            rx_llr3      <= 4'sd0;
        end else if (sym_reset) begin
            rx_phase_odd <= 1'b0;
            rx_valid_out <= 1'b0;
        end else begin
            rx_valid_out <= rx_valid_in;
            if (rx_valid_in) begin
                rx_phase_odd <= ~rx_phase_odd;
                case (mod_order)
                    2'b00: begin // pi/2-BPSK
                        rx_llr0 <= clamp_llr(!rx_phase_odd ? rot_i_plus_q : rot_q_minus_i);
                        rx_llr1 <= 4'sd0;
                        rx_llr2 <= 4'sd0;
                        rx_llr3 <= 4'sd0;
                    end
                    2'b01: begin // QPSK
                        rx_llr0 <= clamp_llr(rx_i_in);
                        rx_llr1 <= clamp_llr(rx_q_in);
                        rx_llr2 <= 4'sd0;
                        rx_llr3 <= 4'sd0;
                    end
                    2'b10: begin // pi/4-QPSK
                        if (!rx_phase_odd) begin
                            rx_llr0 <= clamp_llr(rx_i_in);
                            rx_llr1 <= clamp_llr(rx_q_in);
                        end else begin
                            rx_llr0 <= clamp_llr(rot_i_plus_q);
                            rx_llr1 <= clamp_llr(rot_q_minus_i);
                        end
                        rx_llr2 <= 4'sd0;
                        rx_llr3 <= 4'sd0;
                    end
                    2'b11: begin // 16-QAM
                        rx_llr0 <= clamp_llr(rx_i_in);
                        rx_llr1 <= clamp_llr(rx_q_in);
                        rx_llr2 <= clamp_llr(THR_16QAM - abs16(rx_i_in));
                        rx_llr3 <= clamp_llr(THR_16QAM - abs16(rx_q_in));
                    end
                endcase
            end
        end
    end

endmodule
