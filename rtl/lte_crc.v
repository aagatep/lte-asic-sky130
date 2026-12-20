// =============================================================================
// Module:  lte_crc
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   3GPP TS 36.212 §5.1.1 bit-serial CRC generator & checker supporting:
//   - CRC-16:  g(D) = D^16 + D^12 + D^5 + 1                (poly 0x1021)
//   - CRC-24A: g(D) = D^24+D^23+D^18+D^17+D^14+D^11+D^10+
//                     D^7+D^6+D^5+D^4+D^3+D+1              (poly 0x864CFB)
// =============================================================================
`timescale 1ns/1ps

module lte_crc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        init,       // Clear shift register before new packet
    input  wire        crc24_sel,  // 0 = CRC-16, 1 = CRC-24A
    input  wire        bit_valid,
    input  wire        bit_in,
    output reg  [23:0] crc_out,    // [15:0] for CRC-16, [23:0] for CRC-24A
    output wire        crc_zero    // 1 when remainder == 0 (valid received packet)
);

    localparam [15:0] POLY_CRC16  = 16'h1021;
    localparam [23:0] POLY_CRC24A = 24'h864CFB;

    wire fb16 = crc_out[15] ^ bit_in;
    wire fb24 = crc_out[23] ^ bit_in;

    wire [15:0] next_crc16 = {crc_out[14:0], 1'b0} ^ (fb16 ? POLY_CRC16 : 16'h0000);
    wire [23:0] next_crc24 = {crc_out[22:0], 1'b0} ^ (fb24 ? POLY_CRC24A : 24'h000000);

    assign crc_zero = crc24_sel ? (crc_out == 24'h000000) : (crc_out[15:0] == 16'h0000);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_out <= 24'h000000;
        end else if (init) begin
            crc_out <= 24'h000000;
        end else if (bit_valid) begin
            if (crc24_sel)
                crc_out <= next_crc24;
            else
                crc_out <= {8'h00, next_crc16};
        end
    end

endmodule
