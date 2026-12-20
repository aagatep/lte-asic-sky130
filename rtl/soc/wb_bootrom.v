// =============================================================================
// Module:  wb_bootrom
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Synthesizable On-Chip Mask Boot ROM (0x3000_0000, 128 x 32-bit words).
//   Machine code assembled directly from fw/bootrom.S via riscv-none-elf-gcc:
//     1. Configures SPI Master CS0 (0x2000_0400)
//     2. Issues JEDEC 0x03 Read Data @ 24-bit flash address 0x000000
//     3. Reads 16-bit little-endian image length from SPI Flash header
//     4. Copies firmware image bytes into on-chip SRAM (0x0000_0000)
//     5. Deasserts CS0 and jumps to SRAM 0x0000_0000!
//   Also exposes BootROM Silicon Revision ID `0x1305_B001` at 0x3000_01FC.
// =============================================================================
`timescale 1ns/1ps

module wb_bootrom (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o
);

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;
    wire [6:0] word_idx = wb_adr_i[8:2];

    reg [31:0] rom_word;
    always @(*) begin
        case (word_idx)
            // Assembled from fw/bootrom.S (-march=rv32i -Ttext=0x30000000)
            7'd0:   rom_word = 32'h20000437;
            7'd1:   rom_word = 32'h40040413;
            7'd2:   rom_word = 32'h00100293;
            7'd3:   rom_word = 32'h00542023;
            7'd4:   rom_word = 32'h00300513;
            7'd5:   rom_word = 32'h060000ef;
            7'd6:   rom_word = 32'h00000513;
            7'd7:   rom_word = 32'h058000ef;
            7'd8:   rom_word = 32'h00000513;
            7'd9:   rom_word = 32'h050000ef;
            7'd10:  rom_word = 32'h00000513;
            7'd11:  rom_word = 32'h048000ef;
            7'd12:  rom_word = 32'h0ff00513;
            7'd13:  rom_word = 32'h040000ef;
            7'd14:  rom_word = 32'h00050913;
            7'd15:  rom_word = 32'h0ff00513;
            7'd16:  rom_word = 32'h034000ef;
            7'd17:  rom_word = 32'h00851513;
            7'd18:  rom_word = 32'h00a96933;
            7'd19:  rom_word = 32'h00000493;
            7'd20:  rom_word = 32'h0124fc63;
            7'd21:  rom_word = 32'h0ff00513;
            7'd22:  rom_word = 32'h01c000ef;
            7'd23:  rom_word = 32'h00a48023;
            7'd24:  rom_word = 32'h00148493;
            7'd25:  rom_word = 32'hfedff06f;
            7'd26:  rom_word = 32'h00f00293;
            7'd27:  rom_word = 32'h00542223;
            7'd28:  rom_word = 32'h00000067;
            7'd29:  rom_word = 32'h00a42423;
            7'd30:  rom_word = 32'h02e00293;
            7'd31:  rom_word = 32'h00542223;
            7'd32:  rom_word = 32'h01042283;
            7'd33:  rom_word = 32'h0012f293;
            7'd34:  rom_word = 32'hfe029ce3;
            7'd35:  rom_word = 32'h00c42503;
            7'd36:  rom_word = 32'h00008067;
            // BootROM Silicon Signature & Revision ID at 0x3000_01FC
            7'd127: rom_word = 32'h1305_B001;
            default: rom_word = 32'h0000_0013; // NOP
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb_ack_o <= 1'b0;
            wb_dat_o <= 32'd0;
        end else begin
            wb_ack_o <= req;
            if (req && !wb_we_i)
                wb_dat_o <= rom_word;
        end
    end

endmodule
