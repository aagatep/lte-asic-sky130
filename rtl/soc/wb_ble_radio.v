// =============================================================================
// Module:  wb_ble_radio
// Project: Lumina-IoT-130 (4G/5G LTE-IoT + BLE + PicoRISC-V SoC ASIC)
// Description:
//   Ultra-Low-Power Bluetooth Low Energy (BLE 5.x) Non-Connectable Broadcaster,
//   Passive Beacon Scanner, and Connectionless BLE Audio (BIS-Lite) Baseband
//   with Hardware 4:1 IMA-ADPCM Audio Codec & I2S Serial Audio Interface.
//
//   Features:
//   - Strictly Non-Connectable: TX hardware enforces ADV_NONCONN_IND (0x2) in
//     beacon mode or Unframed BIS (0x0) in BLE Audio mode; RX is passive-only
//     (never transmits SCAN_REQ or CONNECT_IND).
//   - Authentic BLE Packet Engine (Bluetooth Core Spec Vol. 6, Part B):
//       * Preamble (0xAA/0x55) + 32-bit Access Address (default 0x8E89BED6)
//       * 7-bit BLE Data Whitening / De-whitening LFSR (x^7 + x^4 + 1)
//       * 24-bit BLE CRC (poly 0x00065B, default init 0x555555)
//       * 64-byte customizable TX Beacon / Audio payload RAM & 64-byte RX RAM
//   - Basic BLE Audio (BIS Broadcast Audio):
//       * Hardware 4:1 IMA-ADPCM encoder & decoder (16-bit PCM <-> 4-bit ADPCM)
//       * Serial I2S Audio Output (aud_bclk_o, aud_lrclk_o, aud_sdata_o)
//
//   Wishbone Register Map (Base 0x2000_0900):
//     0x00 : CTRL       [0] tx_start (W1S), [1] rx_scan_en, [2] audio_bis_mode,
//                       [3] tx_add_rand, [4] loopback_en, [5] irq_en,
//                       [6] whiten_en (default 1), [7] i2s_en
//     0x04 : CH_CFG     [5:0] ble_ch (37/38/39 adv or 0..36 BIS), [15:8] bit_div
//     0x08 : ACCESS_ADR [31:0] BLE Access Address (default 0x8E89BED6)
//     0x0C : CRC_INIT   [23:0] BLE CRC-24 init (default 0x555555)
//     0x10 : TX_LEN     [5:0]  TX payload length in bytes (0..63)
//     0x14 : BUF_IDX    [5:0]  Auto-incrementing byte index for TX/RX payload RAM
//     0x18 : TX_BUF_DAT [7:0]  Write byte into TX payload RAM (auto-inc index)
//     0x1C : RX_BUF_DAT [7:0]  Read byte from RX payload RAM (auto-inc index)
//     0x20 : STATUS     [0] tx_busy, [1] tx_done (W1C), [2] rx_active,
//                       [3] rx_pkt_valid (W1C), [4] rx_crc_ok,
//                       [13:8] rx_len, [23:16] rx_hdr0
//     0x24 : AUD_CTRL   [0] enc_reset, [1] dec_reset
//     0x28 : AUD_ENC_IN [15:0] Write signed 16-bit PCM -> encodes 4-bit ADPCM nibble
//     0x2C : AUD_ENC_OUT[3:0]  Read encoded 4-bit IMA-ADPCM nibble (RO)
//     0x30 : AUD_DEC_IN [3:0]  Write 4-bit IMA-ADPCM nibble -> decodes 16-bit PCM + I2S
//     0x34 : AUD_DEC_OUT[15:0] Read decoded signed 16-bit PCM sample (RO)
// =============================================================================
`timescale 1ns/1ps

module wb_ble_radio (
    input  wire        clk,
    input  wire        rst_n,

    // Wishbone Slave
    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    // 2.4 GHz BLE GFSK RF Baseband Interface (1 Mbps)
    output reg         ble_tx_en_o,
    output reg         ble_tx_bit_o,
    output reg         ble_tx_valid_o,
    output wire [5:0]  ble_ch_o,
    input  wire        ble_rx_bit_i,
    input  wire        ble_rx_valid_i,

    // I2S Serial Audio Output (for external DAC / Class-D amp / speaker)
    output reg         aud_bclk_o,
    output reg         aud_lrclk_o,
    output reg         aud_sdata_o,

    // Interrupt pulse (TX done / RX beacon or BIS audio packet received)
    output reg         ble_irq_o
);

    // =========================================================================
    // Configuration & Payload Buffers
    // =========================================================================
    reg        rx_scan_en;
    reg        audio_bis_mode;
    reg        tx_add_rand;
    reg        loopback_en;
    reg        irq_en;
    reg        whiten_en;
    reg        i2s_en;

    reg [5:0]  ble_ch;
    reg [7:0]  bit_div;
    reg [31:0] access_addr;
    reg [23:0] crc_init_reg;
    reg [5:0]  tx_len;
    reg [5:0]  buf_idx;

    reg [7:0]  tx_buf [0:63];
    reg [7:0]  rx_buf [0:63];

    reg        tx_done_flag;
    reg        rx_pkt_valid;
    reg        rx_crc_ok;
    reg [5:0]  rx_len;
    reg [7:0]  rx_hdr0;

    assign ble_ch_o = ble_ch;

    // Helper: 7-bit BLE Whitening LFSR initial state from 6-bit channel index
    // Spec Vol 6 Part B §3.2: pos0=1, pos1..6 = ch[5..0] -> bit0=1, bit1=ch[5]..bit6=ch[0]
    function [6:0] wh_seed;
        input [5:0] ch;
        begin
            wh_seed = {ch[0], ch[1], ch[2], ch[3], ch[4], ch[5], 1'b1};
        end
    endfunction

    // 1-step BLE Whitening LFSR (x^7 + x^4 + 1): output is s[6]
    function [6:0] wh_step;
        input [6:0] s;
        reg fb;
        begin
            fb      = s[6];
            wh_step = {s[5], s[4], s[3] ^ fb, s[2], s[1], s[0], fb};
        end
    endfunction

    // 1-step BLE 24-bit CRC (x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1, poly 0x00065B)
    function [23:0] crc24_step;
        input [23:0] c;
        input        d;
        reg fb;
        begin
            fb         = c[23] ^ d;
            crc24_step = {c[22:0], 1'b0} ^ (fb ? 24'h00065B : 24'h000000);
        end
    endfunction

    // =========================================================================
    // 1. BLE Non-Connectable TX Packet Engine (ADV_NONCONN_IND / Audio BIS)
    // =========================================================================
    localparam [2:0] TX_IDLE     = 3'd0;
    localparam [2:0] TX_PREAMBLE = 3'd1;
    localparam [2:0] TX_AA       = 3'd2;
    localparam [2:0] TX_HDR0     = 3'd3;
    localparam [2:0] TX_HDR1     = 3'd4;
    localparam [2:0] TX_PAYLOAD  = 3'd5;
    localparam [2:0] TX_CRC      = 3'd6;

    reg [2:0]  tx_state;
    reg [7:0]  tx_div_cnt;
    reg [5:0]  tx_bit_cnt;
    reg [5:0]  tx_byte_idx;
    reg [6:0]  tx_wh_lfsr;
    reg [23:0] tx_crc_reg;
    reg [7:0]  tx_cur_byte;

    wire tx_busy = (tx_state != TX_IDLE);
    // Strictly non-connectable PDU types: 4'h2 (ADV_NONCONN_IND) or 4'h0 (Unframed BIS)
    wire [7:0] tx_hdr0_byte = audio_bis_mode ? 8'h00 : {1'b0, tx_add_rand, 2'b00, 4'b0010};
    wire [7:0] tx_preamble  = access_addr[0] ? 8'h55 : 8'hAA;

    // =========================================================================
    // 2. BLE Passive RX Scanner & BIS Audio Receiver
    // =========================================================================
    localparam [2:0] RX_SEARCH  = 3'd0;
    localparam [2:0] RX_HDR0    = 3'd1;
    localparam [2:0] RX_HDR1    = 3'd2;
    localparam [2:0] RX_PAYLOAD = 3'd3;
    localparam [2:0] RX_CRC     = 3'd4;

    reg [2:0]  rx_state;
    reg [31:0] rx_aa_shift;
    reg [6:0]  rx_wh_lfsr;
    reg [23:0] rx_crc_reg;
    reg [23:0] rx_crc_recv;
    reg [4:0]  rx_bit_cnt;
    reg [5:0]  rx_byte_idx;
    reg [7:0]  rx_byte_acc;

    wire rx_active   = (rx_state != RX_SEARCH);
    wire rx_in_valid = loopback_en ? ble_tx_valid_o : ble_rx_valid_i;
    wire rx_in_bit   = loopback_en ? ble_tx_bit_o   : ble_rx_bit_i;

    wire rx_dewh_bit = rx_in_bit ^ (whiten_en ? rx_wh_lfsr[6] : 1'b0);

    // =========================================================================
    // 3. Hardware 4:1 IMA-ADPCM Audio Codec + Serial I2S Transmitter
    // =========================================================================
    // Compact 32-level log-spaced IMA-ADPCM step LUT (multiplier-free)
    function [14:0] adpcm_step;
        input [4:0] idx;
        begin
            case (idx)
                5'd0:  adpcm_step = 15'd7;     5'd1:  adpcm_step = 15'd9;
                5'd2:  adpcm_step = 15'd12;    5'd3:  adpcm_step = 15'd16;
                5'd4:  adpcm_step = 15'd21;    5'd5:  adpcm_step = 15'd28;
                5'd6:  adpcm_step = 15'd37;    5'd7:  adpcm_step = 15'd49;
                5'd8:  adpcm_step = 15'd64;    5'd9:  adpcm_step = 15'd85;
                5'd10: adpcm_step = 15'd112;   5'd11: adpcm_step = 15'd148;
                5'd12: adpcm_step = 15'd196;   5'd13: adpcm_step = 15'd259;
                5'd14: adpcm_step = 15'd342;   5'd15: adpcm_step = 15'd452;
                5'd16: adpcm_step = 15'd597;   5'd17: adpcm_step = 15'd788;
                5'd18: adpcm_step = 15'd1041;  5'd19: adpcm_step = 15'd1375;
                5'd20: adpcm_step = 15'd1816;  5'd21: adpcm_step = 15'd2399;
                5'd22: adpcm_step = 15'd3169;  5'd23: adpcm_step = 15'd4186;
                5'd24: adpcm_step = 15'd5529;  5'd25: adpcm_step = 15'd7304;
                5'd26: adpcm_step = 15'd9649;  5'd27: adpcm_step = 15'd12746;
                5'd28: adpcm_step = 15'd16837; 5'd29: adpcm_step = 15'd22241;
                5'd30: adpcm_step = 15'd29380; 5'd31: adpcm_step = 15'd32767;
            endcase
        end
    endfunction

    function [4:0] next_adpcm_idx;
        input [4:0] cur;
        input [2:0] mag;
        reg signed [6:0] adj;
        reg signed [6:0] sum;
        begin
            case (mag)
                3'd0, 3'd1, 3'd2, 3'd3: adj = -7'sd1;
                3'd4: adj = 7'sd1;
                3'd5: adj = 7'sd2;
                3'd6: adj = 7'sd3;
                default: adj = 7'sd4;
            endcase
            sum = $signed({2'b00, cur}) + adj;
            if (sum < 7'sd0)
                next_adpcm_idx = 5'd0;
            else if (sum > 7'sd31)
                next_adpcm_idx = 5'd31;
            else
                next_adpcm_idx = sum[4:0];
        end
    endfunction

    function signed [15:0] clamp_pcm16;
        input signed [17:0] val;
        begin
            if (val > 18'sd32767)
                clamp_pcm16 = 16'sd32767;
            else if (val < -18'sd32768)
                clamp_pcm16 = -16'sd32768;
            else
                clamp_pcm16 = val[15:0];
        end
    endfunction

    // Encoder state
    reg signed [15:0] enc_pred;
    reg [4:0]         enc_idx;
    reg [3:0]         enc_nib_out;

    // Decoder state
    reg signed [15:0] dec_pred;
    reg [4:0]         dec_idx;
    reg signed [15:0] dec_pcm_out;

    // Combinational IMA-ADPCM Encode helper on incoming Wishbone PCM sample
    wire signed [15:0] enc_in_pcm  = wb_dat_i[15:0];
    wire signed [16:0] enc_diff_s  = enc_in_pcm - enc_pred;
    wire               enc_sign    = enc_diff_s[16];
    wire [15:0]        enc_abs     = enc_sign ? (~enc_diff_s[15:0] + 16'd1) : enc_diff_s[15:0];
    wire [14:0]        enc_step    = adpcm_step(enc_idx);

    reg [2:0]  enc_mag;
    reg [15:0] enc_rem;
    reg [16:0] enc_dp;
    always @(*) begin
        enc_mag = 3'd0;
        enc_rem = enc_abs;
        enc_dp  = {2'd0, enc_step[14:3]}; // step / 8
        if (enc_rem >= {1'b0, enc_step}) begin
            enc_mag[2] = 1'b1;
            enc_rem    = enc_rem - {1'b0, enc_step};
            enc_dp     = enc_dp + {2'd0, enc_step};
        end
        if (enc_rem >= {2'd0, enc_step[14:1]}) begin
            enc_mag[1] = 1'b1;
            enc_rem    = enc_rem - {2'd0, enc_step[14:1]};
            enc_dp     = enc_dp + {3'd0, enc_step[14:1]};
        end
        if (enc_rem >= {3'd0, enc_step[14:2]}) begin
            enc_mag[0] = 1'b1;
            enc_dp     = enc_dp + {4'd0, enc_step[14:2]};
        end
    end

    wire signed [17:0] enc_pred_next = enc_sign
                                     ? ($signed({{2{enc_pred[15]}}, enc_pred}) - $signed({1'b0, enc_dp}))
                                     : ($signed({{2{enc_pred[15]}}, enc_pred}) + $signed({1'b0, enc_dp}));

    // Combinational IMA-ADPCM Decode helper on incoming Wishbone 4-bit nibble
    wire [3:0]  dec_in_nib = wb_dat_i[3:0];
    wire [14:0] dec_step   = adpcm_step(dec_idx);
    wire [16:0] dec_dp     = {2'd0, dec_step[14:3]}
                           + (dec_in_nib[2] ? {2'd0, dec_step}       : 17'd0)
                           + (dec_in_nib[1] ? {3'd0, dec_step[14:1]} : 17'd0)
                           + (dec_in_nib[0] ? {4'd0, dec_step[14:2]} : 17'd0);
    wire signed [17:0] dec_pred_next = dec_in_nib[3]
                                     ? ($signed({{2{dec_pred[15]}}, dec_pred}) - $signed({1'b0, dec_dp}))
                                     : ($signed({{2{dec_pred[15]}}, dec_pred}) + $signed({1'b0, dec_dp}));

    // I2S Serial Audio Shift Transmitter (shifts decoded 16-bit PCM MSB-first)
    reg [15:0] i2s_shift;
    reg [4:0]  i2s_bit_cnt;
    reg [2:0]  i2s_div_cnt;
    reg        i2s_active;

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;
    wire [31:0] rx_aa_next = {rx_in_bit, rx_aa_shift[31:1]}; // BLE transmits AA LSB-first

    integer bi;
    reg tx_raw_bit;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_scan_en     <= 1'b0;
            audio_bis_mode <= 1'b0;
            tx_add_rand    <= 1'b1;
            loopback_en    <= 1'b0;
            irq_en         <= 1'b0;
            whiten_en      <= 1'b1;
            i2s_en         <= 1'b0;
            ble_ch         <= 6'd37;           // BLE primary advertising channel 37
            bit_div        <= 8'd3;            // Fast divider (set to 14 for 1 Mbps @ 15.36 MHz)
            access_addr    <= 32'h8E89_BED6;   // Standard BLE Advertising Access Address
            crc_init_reg   <= 24'h555555;      // Standard BLE Advertising CRC Init
            tx_len         <= 6'd0;
            buf_idx        <= 6'd0;
            tx_done_flag   <= 1'b0;
            rx_pkt_valid   <= 1'b0;
            rx_crc_ok      <= 1'b0;
            rx_len         <= 6'd0;
            rx_hdr0        <= 8'd0;
            tx_state       <= TX_IDLE;
            tx_div_cnt     <= 8'd0;
            tx_bit_cnt     <= 6'd0;
            tx_byte_idx    <= 6'd0;
            tx_wh_lfsr     <= 7'h7F;
            tx_crc_reg     <= 24'h555555;
            tx_cur_byte    <= 8'd0;
            ble_tx_en_o    <= 1'b0;
            ble_tx_bit_o   <= 1'b0;
            ble_tx_valid_o <= 1'b0;
            rx_state       <= RX_SEARCH;
            rx_aa_shift    <= 32'd0;
            rx_wh_lfsr     <= 7'h7F;
            rx_crc_reg     <= 24'h555555;
            rx_crc_recv    <= 24'd0;
            rx_bit_cnt     <= 5'd0;
            rx_byte_idx    <= 6'd0;
            rx_byte_acc    <= 8'd0;
            enc_pred       <= 16'sd0;
            enc_idx        <= 5'd0;
            enc_nib_out    <= 4'd0;
            dec_pred       <= 16'sd0;
            dec_idx        <= 5'd0;
            dec_pcm_out    <= 16'sd0;
            i2s_shift      <= 16'd0;
            i2s_bit_cnt    <= 5'd0;
            i2s_div_cnt    <= 3'd0;
            i2s_active     <= 1'b0;
            aud_bclk_o     <= 1'b0;
            aud_lrclk_o    <= 1'b0;
            aud_sdata_o    <= 1'b0;
            ble_irq_o      <= 1'b0;
            wb_dat_o       <= 32'd0;
            wb_ack_o       <= 1'b0;
            for (bi = 0; bi < 64; bi = bi + 1) begin
                tx_buf[bi] <= 8'd0;
                rx_buf[bi] <= 8'd0;
            end
        end else begin
            ble_irq_o      <= 1'b0;
            ble_tx_valid_o <= 1'b0;
            wb_ack_o       <= req;

            // =================================================================
            // Wishbone Register Interface
            // =================================================================
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: begin
                            rx_scan_en     <= wb_dat_i[1];
                            audio_bis_mode <= wb_dat_i[2];
                            tx_add_rand    <= wb_dat_i[3];
                            loopback_en    <= wb_dat_i[4];
                            irq_en         <= wb_dat_i[5];
                            whiten_en      <= wb_dat_i[6];
                            i2s_en         <= wb_dat_i[7];
                            if (wb_dat_i[0] && !tx_busy) begin
                                tx_state     <= TX_PREAMBLE;
                                tx_bit_cnt   <= 6'd0;
                                tx_byte_idx  <= 6'd0;
                                tx_div_cnt   <= 8'd0;
                                tx_wh_lfsr   <= wh_seed(ble_ch);
                                tx_crc_reg   <= crc_init_reg;
                                tx_done_flag <= 1'b0;
                                ble_tx_en_o  <= 1'b1;
                            end
                        end
                        4'h1: begin
                            ble_ch  <= wb_dat_i[5:0];
                            bit_div <= wb_dat_i[15:8];
                        end
                        4'h2: access_addr  <= wb_dat_i;
                        4'h3: crc_init_reg <= wb_dat_i[23:0];
                        4'h4: tx_len       <= wb_dat_i[5:0];
                        4'h5: buf_idx      <= wb_dat_i[5:0];
                        4'h6: begin
                            tx_buf[buf_idx] <= wb_dat_i[7:0];
                            buf_idx         <= buf_idx + 6'd1;
                        end
                        4'h8: begin
                            if (wb_dat_i[1]) tx_done_flag <= 1'b0;
                            if (wb_dat_i[3]) rx_pkt_valid <= 1'b0;
                        end
                        4'h9: begin
                            if (wb_dat_i[0]) begin enc_pred <= 16'sd0; enc_idx <= 5'd0; end
                            if (wb_dat_i[1]) begin dec_pred <= 16'sd0; dec_idx <= 5'd0; end
                        end
                        4'hA: begin
                            // Encode 16-bit PCM sample -> 4-bit IMA-ADPCM nibble
                            enc_nib_out <= {enc_sign, enc_mag};
                            enc_pred    <= clamp_pcm16(enc_pred_next);
                            enc_idx     <= next_adpcm_idx(enc_idx, enc_mag);
                        end
                        4'hC: begin
                            // Decode 4-bit IMA-ADPCM nibble -> 16-bit PCM + trigger I2S
                            dec_pcm_out <= clamp_pcm16(dec_pred_next);
                            dec_pred    <= clamp_pcm16(dec_pred_next);
                            dec_idx     <= next_adpcm_idx(dec_idx, dec_in_nib[2:0]);
                            if (i2s_en) begin
                                i2s_shift   <= clamp_pcm16(dec_pred_next);
                                i2s_bit_cnt <= 5'd16;
                                i2s_active  <= 1'b1;
                                aud_lrclk_o <= ~aud_lrclk_o;
                            end
                        end
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {24'd0, i2s_en, whiten_en, irq_en, loopback_en,
                                           tx_add_rand, audio_bis_mode, rx_scan_en, 1'b0};
                        4'h1: wb_dat_o <= {16'd0, bit_div, 2'd0, ble_ch};
                        4'h2: wb_dat_o <= access_addr;
                        4'h3: wb_dat_o <= {8'd0, crc_init_reg};
                        4'h4: wb_dat_o <= {26'd0, tx_len};
                        4'h5: wb_dat_o <= {26'd0, buf_idx};
                        4'h7: begin
                            wb_dat_o <= {24'd0, rx_buf[buf_idx]};
                            buf_idx  <= buf_idx + 6'd1;
                        end
                        4'h8: wb_dat_o <= {8'd0, rx_hdr0, 2'd0, rx_len, 3'd0,
                                           rx_crc_ok, rx_pkt_valid, rx_active, tx_done_flag, tx_busy};
                        4'hB: wb_dat_o <= {28'd0, enc_nib_out};
                        4'hD: wb_dat_o <= {{16{dec_pcm_out[15]}}, dec_pcm_out};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end

            // =================================================================
            // BLE TX Bitstream Engine (LSB-first, Whitened PDU + CRC-24)
            // =================================================================
            if (tx_state != TX_IDLE) begin
                if (tx_div_cnt != 8'd0) begin
                    tx_div_cnt <= tx_div_cnt - 8'd1;
                end else begin
                    tx_div_cnt     <= bit_div;
                    ble_tx_valid_o <= 1'b1;

                    case (tx_state)
                        TX_PREAMBLE: begin
                            ble_tx_bit_o <= tx_preamble[tx_bit_cnt[2:0]];
                            if (tx_bit_cnt == 6'd7) begin
                                tx_bit_cnt <= 6'd0;
                                tx_state   <= TX_AA;
                            end else begin
                                tx_bit_cnt <= tx_bit_cnt + 6'd1;
                            end
                        end

                        TX_AA: begin
                            ble_tx_bit_o <= access_addr[tx_bit_cnt[4:0]];
                            if (tx_bit_cnt == 6'd31) begin
                                tx_bit_cnt  <= 6'd0;
                                tx_cur_byte <= tx_hdr0_byte;
                                tx_state    <= TX_HDR0;
                            end else begin
                                tx_bit_cnt <= tx_bit_cnt + 6'd1;
                            end
                        end

                        TX_HDR0: begin
                            tx_raw_bit   = tx_cur_byte[tx_bit_cnt[2:0]];
                            ble_tx_bit_o <= tx_raw_bit ^ (whiten_en ? tx_wh_lfsr[6] : 1'b0);
                            tx_wh_lfsr   <= wh_step(tx_wh_lfsr);
                            tx_crc_reg   <= crc24_step(tx_crc_reg, tx_raw_bit);
                            if (tx_bit_cnt == 6'd7) begin
                                tx_bit_cnt  <= 6'd0;
                                tx_cur_byte <= {2'd0, tx_len};
                                tx_state    <= TX_HDR1;
                            end else begin
                                tx_bit_cnt <= tx_bit_cnt + 6'd1;
                            end
                        end

                        TX_HDR1: begin
                            tx_raw_bit   = tx_cur_byte[tx_bit_cnt[2:0]];
                            ble_tx_bit_o <= tx_raw_bit ^ (whiten_en ? tx_wh_lfsr[6] : 1'b0);
                            tx_wh_lfsr   <= wh_step(tx_wh_lfsr);
                            tx_crc_reg   <= crc24_step(tx_crc_reg, tx_raw_bit);
                            if (tx_bit_cnt == 6'd7) begin
                                tx_bit_cnt  <= 6'd0;
                                tx_byte_idx <= 6'd0;
                                if (tx_len == 6'd0)
                                    tx_state <= TX_CRC;
                                else begin
                                    tx_cur_byte <= tx_buf[0];
                                    tx_state    <= TX_PAYLOAD;
                                end
                            end else begin
                                tx_bit_cnt <= tx_bit_cnt + 6'd1;
                            end
                        end

                        TX_PAYLOAD: begin
                            tx_raw_bit   = tx_cur_byte[tx_bit_cnt[2:0]];
                            ble_tx_bit_o <= tx_raw_bit ^ (whiten_en ? tx_wh_lfsr[6] : 1'b0);
                            tx_wh_lfsr   <= wh_step(tx_wh_lfsr);
                            tx_crc_reg   <= crc24_step(tx_crc_reg, tx_raw_bit);
                            if (tx_bit_cnt == 6'd7) begin
                                tx_bit_cnt <= 6'd0;
                                if (tx_byte_idx + 6'd1 >= tx_len) begin
                                    tx_state <= TX_CRC;
                                end else begin
                                    tx_byte_idx <= tx_byte_idx + 6'd1;
                                    tx_cur_byte <= tx_buf[tx_byte_idx + 6'd1];
                                end
                            end else begin
                                tx_bit_cnt <= tx_bit_cnt + 6'd1;
                            end
                        end

                        TX_CRC: begin
                            // BLE transmits CRC MSB-first (pos 23 down to 0) per Core Spec §3.1.1
                            tx_raw_bit   = tx_crc_reg[23 - tx_bit_cnt[4:0]];
                            ble_tx_bit_o <= tx_raw_bit ^ (whiten_en ? tx_wh_lfsr[6] : 1'b0);
                            tx_wh_lfsr   <= wh_step(tx_wh_lfsr);
                            if (tx_bit_cnt == 6'd23) begin
                                tx_done_flag <= 1'b1;
                                tx_state     <= TX_IDLE;
                                if (irq_en) ble_irq_o <= 1'b1;
                            end else begin
                                tx_bit_cnt <= tx_bit_cnt + 6'd1;
                            end
                        end

                        default: tx_state <= TX_IDLE;
                    endcase
                end
            end else if (!(req && wb_we_i && (wb_adr_i[5:2] == 4'h0) && wb_dat_i[0])) begin
                ble_tx_en_o <= 1'b0;
            end

            // =================================================================
            // BLE Passive RX Scanner & BIS Audio Receiver Engine
            // =================================================================
            if (!rx_scan_en) begin
                rx_state    <= RX_SEARCH;
                rx_aa_shift <= 32'd0;
            end else if (rx_in_valid) begin
                case (rx_state)
                    RX_SEARCH: begin
                        rx_aa_shift <= rx_aa_next;
                        if (rx_aa_next == access_addr) begin
                            rx_wh_lfsr  <= wh_seed(ble_ch);
                            rx_crc_reg  <= crc_init_reg;
                            rx_bit_cnt  <= 5'd0;
                            rx_byte_idx <= 6'd0;
                            rx_byte_acc <= 8'd0;
                            rx_state    <= RX_HDR0;
                        end
                    end

                    RX_HDR0: begin
                        rx_wh_lfsr  <= wh_step(rx_wh_lfsr);
                        rx_crc_reg  <= crc24_step(rx_crc_reg, rx_dewh_bit);
                        rx_byte_acc <= {rx_dewh_bit, rx_byte_acc[7:1]};
                        if (rx_bit_cnt == 5'd7) begin
                            rx_hdr0    <= {rx_dewh_bit, rx_byte_acc[7:1]};
                            rx_bit_cnt <= 5'd0;
                            rx_state   <= RX_HDR1;
                        end else begin
                            rx_bit_cnt <= rx_bit_cnt + 5'd1;
                        end
                    end

                    RX_HDR1: begin
                        rx_wh_lfsr  <= wh_step(rx_wh_lfsr);
                        rx_crc_reg  <= crc24_step(rx_crc_reg, rx_dewh_bit);
                        rx_byte_acc <= {rx_dewh_bit, rx_byte_acc[7:1]};
                        if (rx_bit_cnt == 5'd7) begin
                            rx_len      <= rx_byte_acc[6:1]; // {rx_dewh_bit, rx_byte_acc[7:1]}[5:0]
                            rx_bit_cnt  <= 5'd0;
                            rx_byte_idx <= 6'd0;
                            if (rx_byte_acc[6:1] == 6'd0)
                                rx_state <= RX_CRC;
                            else
                                rx_state <= RX_PAYLOAD;
                        end else begin
                            rx_bit_cnt <= rx_bit_cnt + 5'd1;
                        end
                    end

                    RX_PAYLOAD: begin
                        rx_wh_lfsr  <= wh_step(rx_wh_lfsr);
                        rx_crc_reg  <= crc24_step(rx_crc_reg, rx_dewh_bit);
                        rx_byte_acc <= {rx_dewh_bit, rx_byte_acc[7:1]};
                        if (rx_bit_cnt == 5'd7) begin
                            rx_buf[rx_byte_idx] <= {rx_dewh_bit, rx_byte_acc[7:1]};
                            rx_bit_cnt          <= 5'd0;
                            if (rx_byte_idx + 6'd1 >= rx_len) begin
                                rx_crc_recv <= 24'd0;
                                rx_state    <= RX_CRC;
                            end else begin
                                rx_byte_idx <= rx_byte_idx + 6'd1;
                            end
                        end else begin
                            rx_bit_cnt <= rx_bit_cnt + 5'd1;
                        end
                    end

                    RX_CRC: begin
                        rx_wh_lfsr  <= wh_step(rx_wh_lfsr);
                        rx_crc_recv <= {rx_crc_recv[22:0], rx_dewh_bit};
                        if (rx_bit_cnt == 5'd23) begin
                            rx_crc_ok    <= ({rx_crc_recv[22:0], rx_dewh_bit} == rx_crc_reg);
                            rx_pkt_valid <= 1'b1;
                            rx_aa_shift  <= 32'd0;
                            rx_state     <= RX_SEARCH;
                            if (irq_en) ble_irq_o <= 1'b1;
                        end else begin
                            rx_bit_cnt <= rx_bit_cnt + 5'd1;
                        end
                    end

                    default: rx_state <= RX_SEARCH;
                endcase
            end

            // =================================================================
            // Serial I2S Audio Output Shifter
            // =================================================================
            if (i2s_en && i2s_active) begin
                if (i2s_div_cnt != 3'd0) begin
                    i2s_div_cnt <= i2s_div_cnt - 3'd1;
                end else begin
                    i2s_div_cnt <= 3'd1;
                    aud_bclk_o  <= ~aud_bclk_o;
                    if (aud_bclk_o) begin
                        // Falling edge: shift next MSB out
                        if (i2s_bit_cnt == 5'd0) begin
                            i2s_active <= 1'b0;
                        end else begin
                            aud_sdata_o <= i2s_shift[15];
                            i2s_shift   <= {i2s_shift[14:0], 1'b0};
                            i2s_bit_cnt <= i2s_bit_cnt - 5'd1;
                        end
                    end
                end
            end else begin
                aud_bclk_o <= 1'b0;
            end
        end
    end

endmodule
