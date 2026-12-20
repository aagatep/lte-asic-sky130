// =============================================================================
// Module:  wb_sram
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   32-bit Wishbone B4 On-Chip Program & Data SRAM (default 16 KB = 4096 x 32b)
//   with byte-lane write enables (`wb_sel_i`) and optional `$readmemh` boot
//   firmware preloading for RTL simulation.
//   Hard Foundry SRAM Macro Mapping:
//   - `define PDK_SG13G2_SRAM : 4x IHP RM_IHPSG13_1P_1024x32_c2_bm_bist (16 KB)
//   - `define PDK_SKY130_SRAM : 8x OpenRAM sky130_sram_2kbyte_1rw1r_32x512_8 (16 KB)
//   - Default                 : Synthesizable behavioral array for sim/FPGA
// =============================================================================
`timescale 1ns/1ps

module wb_sram #(
    parameter WORDS    = 4096, // 16 KB
    parameter ADDR_W   = 12,
    parameter INIT_HEX = ""
)(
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

    wire [ADDR_W-1:0] word_addr = wb_adr_i[ADDR_W+1:2];
    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

`ifdef PDK_SG13G2_SRAM
    // 4 x 4 KB IHP SG13G2 1P 1024x32 Bit-Masked SRAM Hard Macros = 16 KB
    wire [1:0]  bank_sel = word_addr[11:10];
    wire [9:0]  bank_adr = word_addr[9:0];
    wire [31:0] bit_mask = { {8{wb_sel_i[3]}}, {8{wb_sel_i[2]}},
                             {8{wb_sel_i[1]}}, {8{wb_sel_i[0]}} };
    wire [31:0] bank_dout [0:3];
    reg  [1:0]  bank_sel_d;

    genvar b;
    generate
        for (b = 0; b < 4; b = b + 1) begin : gen_ihp_sram
            wire b_en = req && (bank_sel == b[1:0]);
            RM_IHPSG13_1P_1024x32_c2_bm_bist u_bank (
                .A_CLK      (clk),
                .A_MEN      (b_en),
                .A_WEN      (b_en & wb_we_i),
                .A_REN      (b_en & ~wb_we_i),
                .A_ADDR     (bank_adr),
                .A_DIN      (wb_dat_i),
                .A_DLY      (1'b1),
                .A_DOUT     (bank_dout[b]),
                .A_BM       (bit_mask),
                .A_BIST_EN  (1'b0),
                .A_BIST_CLK (1'b0),
                .A_BIST_MEN (1'b0),
                .A_BIST_WEN (1'b0),
                .A_BIST_REN (1'b0),
                .A_BIST_ADDR(10'd0),
                .A_BIST_DIN (32'd0),
                .A_BIST_BM  (32'd0)
            );
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb_ack_o   <= 1'b0;
            bank_sel_d <= 2'd0;
        end else begin
            wb_ack_o   <= req;
            if (req) bank_sel_d <= bank_sel;
        end
    end
    wire [31:0] bd0 = bank_dout[0];
    wire [31:0] bd1 = bank_dout[1];
    wire [31:0] bd2 = bank_dout[2];
    wire [31:0] bd3 = bank_dout[3];
    always @(*) begin
        case (bank_sel_d)
            2'd0:    wb_dat_o = bd0;
            2'd1:    wb_dat_o = bd1;
            2'd2:    wb_dat_o = bd2;
            default: wb_dat_o = bd3;
        endcase
    end

`elsif PDK_SKY130_SRAM
    // 8 x 2 KB OpenRAM SKY130 512x32 Byte-Masked SRAM Hard Macros = 16 KB
    wire [2:0]  bank_sel = word_addr[11:9];
    wire [8:0]  bank_adr = word_addr[8:0];
    wire [31:0] bank_dout [0:7];
    reg  [2:0]  bank_sel_d;

    genvar b;
    generate
        for (b = 0; b < 8; b = b + 1) begin : gen_sky_sram
            wire b_en = req && (bank_sel == b[2:0]);
            sky130_sram_2kbyte_1rw1r_32x512_8 u_bank (
                .clk0   (clk),
                .csb0   (~b_en),
                .web0   (~(b_en & wb_we_i)),
                .wmask0 (wb_sel_i),
                .addr0  (bank_adr),
                .din0   (wb_dat_i),
                .dout0  (bank_dout[b]),
                .clk1   (clk),
                .csb1   (1'b1),
                .addr1  (9'd0),
                .dout1  ()
            );
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb_ack_o   <= 1'b0;
            bank_sel_d <= 3'd0;
        end else begin
            wb_ack_o   <= req;
            if (req) bank_sel_d <= bank_sel;
        end
    end
    wire [31:0] sbd0 = bank_dout[0];
    wire [31:0] sbd1 = bank_dout[1];
    wire [31:0] sbd2 = bank_dout[2];
    wire [31:0] sbd3 = bank_dout[3];
    wire [31:0] sbd4 = bank_dout[4];
    wire [31:0] sbd5 = bank_dout[5];
    wire [31:0] sbd6 = bank_dout[6];
    wire [31:0] sbd7 = bank_dout[7];
    always @(*) begin
        case (bank_sel_d)
            3'd0:    wb_dat_o = sbd0;
            3'd1:    wb_dat_o = sbd1;
            3'd2:    wb_dat_o = sbd2;
            3'd3:    wb_dat_o = sbd3;
            3'd4:    wb_dat_o = sbd4;
            3'd5:    wb_dat_o = sbd5;
            3'd6:    wb_dat_o = sbd6;
            default: wb_dat_o = sbd7;
        endcase
    end

`else
    reg [31:0] mem [0:WORDS-1];

`ifndef SYNTHESIS
    integer k;
    initial begin
        for (k = 0; k < WORDS; k = k + 1)
            mem[k] = 32'h0000_0013; // RISC-V NOP
        if (INIT_HEX != "") begin
            $readmemh(INIT_HEX, mem);
        end
    end
`endif

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb_ack_o <= 1'b0;
            wb_dat_o <= 32'd0;
        end else begin
            wb_ack_o <= req;
            if (req) begin
                if (wb_we_i) begin
                    if (wb_sel_i[0]) mem[word_addr][7:0]   <= wb_dat_i[7:0];
                    if (wb_sel_i[1]) mem[word_addr][15:8]  <= wb_dat_i[15:8];
                    if (wb_sel_i[2]) mem[word_addr][23:16] <= wb_dat_i[23:16];
                    if (wb_sel_i[3]) mem[word_addr][31:24] <= wb_dat_i[31:24];
                end
                wb_dat_o <= mem[word_addr];
            end
        end
    end
`endif

endmodule
