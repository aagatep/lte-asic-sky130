// =============================================================================
// Module:  wb_aes128
// Project: Lumina-IoT-130 (4G/5G LTE-IoT + BLE + PicoRISC-V SoC ASIC)
// Description:
//   Compact, FIPS-197 Compliant 10-Round Iterative AES-128 Hardware Accelerator
//   on Wishbone B4 for 3GPP EEA2/EIA2 (AES-CTR / AES-CMAC) NAS/RRC Security,
//   USIM Milenage AKA, and BLE AES-CCM Broadcast Audio Encryption.
//   - Byte-order: Big-endian FIPS-197 words (KEY0 = bytes[0..3], KEY3 = bytes[12..15])
//   - Latency: 11 clock cycles per 128-bit block (~716 ns @ 15.36 MHz)
//
//   Registers (Base 0x2000_0800):
//     0x00..0x0C : KEY0..KEY3    (128-bit AES Key, KEY0 = MSB word [127:96])
//     0x10..0x1C : DIN0..DIN3    (128-bit Plaintext block, DIN0 = MSB word)
//     0x20..0x2C : DOUT0..DOUT3  (128-bit Ciphertext block, RO)
//     0x30       : CTRL          [0] start (write 1), [1] irq_en
//     0x34       : STATUS        [0] busy, [1] done (W1C)
// =============================================================================
`timescale 1ns/1ps

module wb_aes128 (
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

    // Interrupt pulse
    output reg         aes_irq_o
);

    // FIPS-197 AES Forward S-Box
    function [7:0] sbox;
        input [7:0] b;
        begin
            case (b)
                8'h00: sbox = 8'h63; 8'h01: sbox = 8'h7c; 8'h02: sbox = 8'h77; 8'h03: sbox = 8'h7b;
                8'h04: sbox = 8'hf2; 8'h05: sbox = 8'h6b; 8'h06: sbox = 8'h6f; 8'h07: sbox = 8'hc5;
                8'h08: sbox = 8'h30; 8'h09: sbox = 8'h01; 8'h0a: sbox = 8'h67; 8'h0b: sbox = 8'h2b;
                8'h0c: sbox = 8'hfe; 8'h0d: sbox = 8'hd7; 8'h0e: sbox = 8'hab; 8'h0f: sbox = 8'h76;
                8'h10: sbox = 8'hca; 8'h11: sbox = 8'h82; 8'h12: sbox = 8'hc9; 8'h13: sbox = 8'h7d;
                8'h14: sbox = 8'hfa; 8'h15: sbox = 8'h59; 8'h16: sbox = 8'h47; 8'h17: sbox = 8'hf0;
                8'h18: sbox = 8'had; 8'h19: sbox = 8'hd4; 8'h1a: sbox = 8'ha2; 8'h1b: sbox = 8'haf;
                8'h1c: sbox = 8'h9c; 8'h1d: sbox = 8'ha4; 8'h1e: sbox = 8'h72; 8'h1f: sbox = 8'hc0;
                8'h20: sbox = 8'hb7; 8'h21: sbox = 8'hfd; 8'h22: sbox = 8'h93; 8'h23: sbox = 8'h26;
                8'h24: sbox = 8'h36; 8'h25: sbox = 8'h3f; 8'h26: sbox = 8'hf7; 8'h27: sbox = 8'hcc;
                8'h28: sbox = 8'h34; 8'h29: sbox = 8'ha5; 8'h2a: sbox = 8'he5; 8'h2b: sbox = 8'hf1;
                8'h2c: sbox = 8'h71; 8'h2d: sbox = 8'hd8; 8'h2e: sbox = 8'h31; 8'h2f: sbox = 8'h15;
                8'h30: sbox = 8'h04; 8'h31: sbox = 8'hc7; 8'h32: sbox = 8'h23; 8'h33: sbox = 8'hc3;
                8'h34: sbox = 8'h18; 8'h35: sbox = 8'h96; 8'h36: sbox = 8'h05; 8'h37: sbox = 8'h9a;
                8'h38: sbox = 8'h07; 8'h39: sbox = 8'h12; 8'h3a: sbox = 8'h80; 8'h3b: sbox = 8'he2;
                8'h3c: sbox = 8'heb; 8'h3d: sbox = 8'h27; 8'h3e: sbox = 8'hb2; 8'h3f: sbox = 8'h75;
                8'h40: sbox = 8'h09; 8'h41: sbox = 8'h83; 8'h42: sbox = 8'h2c; 8'h43: sbox = 8'h1a;
                8'h44: sbox = 8'h1b; 8'h45: sbox = 8'h6e; 8'h46: sbox = 8'h5a; 8'h47: sbox = 8'ha0;
                8'h48: sbox = 8'h52; 8'h49: sbox = 8'h3b; 8'h4a: sbox = 8'hd6; 8'h4b: sbox = 8'hb3;
                8'h4c: sbox = 8'h29; 8'h4d: sbox = 8'he3; 8'h4e: sbox = 8'h2f; 8'h4f: sbox = 8'h84;
                8'h50: sbox = 8'h53; 8'h51: sbox = 8'hd1; 8'h52: sbox = 8'h00; 8'h53: sbox = 8'hed;
                8'h54: sbox = 8'h20; 8'h55: sbox = 8'hfc; 8'h56: sbox = 8'hb1; 8'h57: sbox = 8'h5b;
                8'h58: sbox = 8'h6a; 8'h59: sbox = 8'hcb; 8'h5a: sbox = 8'hbe; 8'h5b: sbox = 8'h39;
                8'h5c: sbox = 8'h4a; 8'h5d: sbox = 8'h4c; 8'h5e: sbox = 8'h58; 8'h5f: sbox = 8'hcf;
                8'h60: sbox = 8'hd0; 8'h61: sbox = 8'hef; 8'h62: sbox = 8'haa; 8'h63: sbox = 8'hfb;
                8'h64: sbox = 8'h43; 8'h65: sbox = 8'h4d; 8'h66: sbox = 8'h33; 8'h67: sbox = 8'h85;
                8'h68: sbox = 8'h45; 8'h69: sbox = 8'hf9; 8'h6a: sbox = 8'h02; 8'h6b: sbox = 8'h7f;
                8'h6c: sbox = 8'h50; 8'h6d: sbox = 8'h3c; 8'h6e: sbox = 8'h9f; 8'h6f: sbox = 8'ha8;
                8'h70: sbox = 8'h51; 8'h71: sbox = 8'ha3; 8'h72: sbox = 8'h40; 8'h73: sbox = 8'h8f;
                8'h74: sbox = 8'h92; 8'h75: sbox = 8'h9d; 8'h76: sbox = 8'h38; 8'h77: sbox = 8'hf5;
                8'h78: sbox = 8'hbc; 8'h79: sbox = 8'hb6; 8'h7a: sbox = 8'hda; 8'h7b: sbox = 8'h21;
                8'h7c: sbox = 8'h10; 8'h7d: sbox = 8'hff; 8'h7e: sbox = 8'hf3; 8'h7f: sbox = 8'hd2;
                8'h80: sbox = 8'hcd; 8'h81: sbox = 8'h0c; 8'h82: sbox = 8'h13; 8'h83: sbox = 8'hec;
                8'h84: sbox = 8'h5f; 8'h85: sbox = 8'h97; 8'h86: sbox = 8'h44; 8'h87: sbox = 8'h17;
                8'h88: sbox = 8'hc4; 8'h89: sbox = 8'ha7; 8'h8a: sbox = 8'h7e; 8'h8b: sbox = 8'h3d;
                8'h8c: sbox = 8'h64; 8'h8d: sbox = 8'h5d; 8'h8e: sbox = 8'h19; 8'h8f: sbox = 8'h73;
                8'h90: sbox = 8'h60; 8'h91: sbox = 8'h81; 8'h92: sbox = 8'h4f; 8'h93: sbox = 8'hdc;
                8'h94: sbox = 8'h22; 8'h95: sbox = 8'h2a; 8'h96: sbox = 8'h90; 8'h97: sbox = 8'h88;
                8'h98: sbox = 8'h46; 8'h99: sbox = 8'hee; 8'h9a: sbox = 8'hb8; 8'h9b: sbox = 8'h14;
                8'h9c: sbox = 8'hde; 8'h9d: sbox = 8'h5e; 8'h9e: sbox = 8'h0b; 8'h9f: sbox = 8'hdb;
                8'ha0: sbox = 8'he0; 8'ha1: sbox = 8'h32; 8'ha2: sbox = 8'h3a; 8'ha3: sbox = 8'h0a;
                8'ha4: sbox = 8'h49; 8'ha5: sbox = 8'h06; 8'ha6: sbox = 8'h24; 8'ha7: sbox = 8'h5c;
                8'ha8: sbox = 8'hc2; 8'ha9: sbox = 8'hd3; 8'haa: sbox = 8'hac; 8'hab: sbox = 8'h62;
                8'hac: sbox = 8'h91; 8'had: sbox = 8'h95; 8'hae: sbox = 8'he4; 8'haf: sbox = 8'h79;
                8'hb0: sbox = 8'he7; 8'hb1: sbox = 8'hc8; 8'hb2: sbox = 8'h37; 8'hb3: sbox = 8'h6d;
                8'hb4: sbox = 8'h8d; 8'hb5: sbox = 8'hd5; 8'hb6: sbox = 8'h4e; 8'hb7: sbox = 8'ha9;
                8'hb8: sbox = 8'h6c; 8'hb9: sbox = 8'h56; 8'hba: sbox = 8'hf4; 8'hbb: sbox = 8'hea;
                8'hbc: sbox = 8'h65; 8'hbd: sbox = 8'h7a; 8'hbe: sbox = 8'hae; 8'hbf: sbox = 8'h08;
                8'hc0: sbox = 8'hba; 8'hc1: sbox = 8'h78; 8'hc2: sbox = 8'h25; 8'hc3: sbox = 8'h2e;
                8'hc4: sbox = 8'h1c; 8'hc5: sbox = 8'ha6; 8'hc6: sbox = 8'hb4; 8'hc7: sbox = 8'hc6;
                8'hc8: sbox = 8'he8; 8'hc9: sbox = 8'hdd; 8'hca: sbox = 8'h74; 8'hcb: sbox = 8'h1f;
                8'hcc: sbox = 8'h4b; 8'hcd: sbox = 8'hbd; 8'hce: sbox = 8'h8b; 8'hcf: sbox = 8'h8a;
                8'hd0: sbox = 8'h70; 8'hd1: sbox = 8'h3e; 8'hd2: sbox = 8'hb5; 8'hd3: sbox = 8'h66;
                8'hd4: sbox = 8'h48; 8'hd5: sbox = 8'h03; 8'hd6: sbox = 8'hf6; 8'hd7: sbox = 8'h0e;
                8'hd8: sbox = 8'h61; 8'hd9: sbox = 8'h35; 8'hda: sbox = 8'h57; 8'hdb: sbox = 8'hb9;
                8'hdc: sbox = 8'h86; 8'hdd: sbox = 8'hc1; 8'hde: sbox = 8'h1d; 8'hdf: sbox = 8'h9e;
                8'he0: sbox = 8'he1; 8'he1: sbox = 8'hf8; 8'he2: sbox = 8'h98; 8'he3: sbox = 8'h11;
                8'he4: sbox = 8'h69; 8'he5: sbox = 8'hd9; 8'he6: sbox = 8'h8e; 8'he7: sbox = 8'h94;
                8'he8: sbox = 8'h9b; 8'he9: sbox = 8'h1e; 8'hea: sbox = 8'h87; 8'heb: sbox = 8'he9;
                8'hec: sbox = 8'hce; 8'hed: sbox = 8'h55; 8'hee: sbox = 8'h28; 8'hef: sbox = 8'hdf;
                8'hf0: sbox = 8'h8c; 8'hf1: sbox = 8'ha1; 8'hf2: sbox = 8'h89; 8'hf3: sbox = 8'h0d;
                8'hf4: sbox = 8'hbf; 8'hf5: sbox = 8'he6; 8'hf6: sbox = 8'h42; 8'hf7: sbox = 8'h68;
                8'hf8: sbox = 8'h41; 8'hf9: sbox = 8'h99; 8'hfa: sbox = 8'h2d; 8'hfb: sbox = 8'h0f;
                8'hfc: sbox = 8'hb0; 8'hfd: sbox = 8'h54; 8'hfe: sbox = 8'hbb; 8'hff: sbox = 8'h16;
            endcase
        end
    endfunction

    // GF(2^8) multiply by 2 (xtime) and by 3
    function [7:0] xtime;
        input [7:0] x;
        begin
            xtime = {x[6:0], 1'b0} ^ (x[7] ? 8'h1b : 8'h00);
        end
    endfunction

    function [31:0] mix_col;
        input [31:0] col;
        reg [7:0] s0, s1, s2, s3;
        reg [7:0] t0, t1, t2, t3;
        begin
            s0 = col[31:24]; s1 = col[23:16]; s2 = col[15:8]; s3 = col[7:0];
            t0 = xtime(s0) ^ (xtime(s1) ^ s1) ^ s2 ^ s3;
            t1 = s0 ^ xtime(s1) ^ (xtime(s2) ^ s2) ^ s3;
            t2 = s0 ^ s1 ^ xtime(s2) ^ (xtime(s3) ^ s3);
            t3 = (xtime(s0) ^ s0) ^ s1 ^ s2 ^ xtime(s3);
            mix_col = {t0, t1, t2, t3};
        end
    endfunction

    function [7:0] rcon_val;
        input [3:0] rnd; // 1..10
        begin
            case (rnd)
                4'd1:  rcon_val = 8'h01;
                4'd2:  rcon_val = 8'h02;
                4'd3:  rcon_val = 8'h04;
                4'd4:  rcon_val = 8'h08;
                4'd5:  rcon_val = 8'h10;
                4'd6:  rcon_val = 8'h20;
                4'd7:  rcon_val = 8'h40;
                4'd8:  rcon_val = 8'h80;
                4'd9:  rcon_val = 8'h1b;
                4'd10: rcon_val = 8'h36;
                default: rcon_val = 8'h00;
            endcase
        end
    endfunction

    // User registers
    reg [127:0] key_reg;
    reg [127:0] din_reg;
    reg [127:0] dout_reg;
    reg         irq_en;
    reg         busy;
    reg         done_flag;

    // Active round state & key schedule
    reg [3:0]   round;     // 1..10
    reg [127:0] st_reg;
    reg [127:0] rk_reg;

    // SubBytes + ShiftRows on st_reg
    // Byte indexing: b0=st[127:120] (col0,row0), b1=st[119:112] (col0,row1), ...
    wire [7:0] sb0  = sbox(st_reg[127:120]);
    wire [7:0] sb1  = sbox(st_reg[119:112]);
    wire [7:0] sb2  = sbox(st_reg[111:104]);
    wire [7:0] sb3  = sbox(st_reg[103:96]);
    wire [7:0] sb4  = sbox(st_reg[95:88]);
    wire [7:0] sb5  = sbox(st_reg[87:80]);
    wire [7:0] sb6  = sbox(st_reg[79:72]);
    wire [7:0] sb7  = sbox(st_reg[71:64]);
    wire [7:0] sb8  = sbox(st_reg[63:56]);
    wire [7:0] sb9  = sbox(st_reg[55:48]);
    wire [7:0] sb10 = sbox(st_reg[47:40]);
    wire [7:0] sb11 = sbox(st_reg[39:32]);
    wire [7:0] sb12 = sbox(st_reg[31:24]);
    wire [7:0] sb13 = sbox(st_reg[23:16]);
    wire [7:0] sb14 = sbox(st_reg[15:8]);
    wire [7:0] sb15 = sbox(st_reg[7:0]);

    // ShiftRows columns
    wire [31:0] sr_c0 = {sb0,  sb5,  sb10, sb15};
    wire [31:0] sr_c1 = {sb4,  sb9,  sb14, sb3};
    wire [31:0] sr_c2 = {sb8,  sb13, sb2,  sb7};
    wire [31:0] sr_c3 = {sb12, sb1,  sb6,  sb11};

    // MixColumns (bypassed on round 10)
    wire [127:0] sr_full = {sr_c0, sr_c1, sr_c2, sr_c3};
    wire [127:0] mc_full = {mix_col(sr_c0), mix_col(sr_c1), mix_col(sr_c2), mix_col(sr_c3)};

    // On-the-fly Next Round Key Expansion
    wire [31:0] kw0 = rk_reg[127:96];
    wire [31:0] kw1 = rk_reg[95:64];
    wire [31:0] kw2 = rk_reg[63:32];
    wire [31:0] kw3 = rk_reg[31:0];

    wire [31:0] rot_sub = {sbox(kw3[23:16]), sbox(kw3[15:8]), sbox(kw3[7:0]), sbox(kw3[31:24])};
    wire [31:0] nw0     = kw0 ^ rot_sub ^ {rcon_val(round), 24'd0};
    wire [31:0] nw1     = nw0 ^ kw1;
    wire [31:0] nw2     = nw1 ^ kw2;
    wire [31:0] nw3     = nw2 ^ kw3;
    wire [127:0] next_rk = {nw0, nw1, nw2, nw3};

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            key_reg   <= 128'd0;
            din_reg   <= 128'd0;
            dout_reg  <= 128'd0;
            irq_en    <= 1'b0;
            busy      <= 1'b0;
            done_flag <= 1'b0;
            round     <= 4'd0;
            st_reg    <= 128'd0;
            rk_reg    <= 128'd0;
            aes_irq_o <= 1'b0;
            wb_dat_o  <= 32'd0;
            wb_ack_o  <= 1'b0;
        end else begin
            aes_irq_o <= 1'b0;
            wb_ack_o  <= req;

            // Wishbone Register Interface
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: key_reg[127:96] <= wb_dat_i;
                        4'h1: key_reg[95:64]  <= wb_dat_i;
                        4'h2: key_reg[63:32]  <= wb_dat_i;
                        4'h3: key_reg[31:0]   <= wb_dat_i;
                        4'h4: din_reg[127:96] <= wb_dat_i;
                        4'h5: din_reg[95:64]  <= wb_dat_i;
                        4'h6: din_reg[63:32]  <= wb_dat_i;
                        4'h7: din_reg[31:0]   <= wb_dat_i;
                        4'hC: begin
                            irq_en <= wb_dat_i[1];
                            if (wb_dat_i[0] && !busy) begin
                                // Initial AddRoundKey (Round 0)
                                st_reg    <= din_reg ^ key_reg;
                                rk_reg    <= key_reg;
                                round     <= 4'd1;
                                busy      <= 1'b1;
                                done_flag <= 1'b0;
                            end
                        end
                        4'hD: begin
                            if (wb_dat_i[1]) done_flag <= 1'b0;
                        end
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= key_reg[127:96];
                        4'h1: wb_dat_o <= key_reg[95:64];
                        4'h2: wb_dat_o <= key_reg[63:32];
                        4'h3: wb_dat_o <= key_reg[31:0];
                        4'h4: wb_dat_o <= din_reg[127:96];
                        4'h5: wb_dat_o <= din_reg[95:64];
                        4'h6: wb_dat_o <= din_reg[63:32];
                        4'h7: wb_dat_o <= din_reg[31:0];
                        4'h8: wb_dat_o <= dout_reg[127:96];
                        4'h9: wb_dat_o <= dout_reg[95:64];
                        4'hA: wb_dat_o <= dout_reg[63:32];
                        4'hB: wb_dat_o <= dout_reg[31:0];
                        4'hC: wb_dat_o <= {30'd0, irq_en, 1'b0};
                        4'hD: wb_dat_o <= {30'd0, done_flag, busy};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end

            // 10-Round AES-128 Datapath
            if (busy) begin
                rk_reg <= next_rk;
                if (round == 4'd10) begin
                    dout_reg  <= sr_full ^ next_rk;
                    busy      <= 1'b0;
                    done_flag <= 1'b1;
                    if (irq_en) aes_irq_o <= 1'b1;
                end else begin
                    st_reg <= mc_full ^ next_rk;
                    round  <= round + 4'd1;
                end
            end
        end
    end

endmodule
