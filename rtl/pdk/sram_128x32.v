// =============================================================================
// Module:  sram_128x32
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   Single-port synchronous SRAM abstraction for FFT parity banks.
//   - `define PDK_SG13G2_SRAM : Maps onto IHP RM_IHPSG13_1P_256x32_c2_bm_bist
//   - `define PDK_SKY130_SRAM : Maps onto OpenRAM sky130_sram_1kbyte_1rw1r_32x256_8
//   - Default                 : Synthesizable synchronous memory array
// =============================================================================
`timescale 1ns/1ps

module sram_128x32 #(
    parameter DEPTH  = 64,
    parameter ADDR_W = 6,
    parameter DATA_W = 32
)(
    input  wire              clk,
    input  wire              en,
    input  wire              we,
    input  wire [ADDR_W-1:0] addr,
    input  wire [DATA_W-1:0] din,
    output reg  [DATA_W-1:0] dout
);

`ifdef PDK_SG13G2_SRAM
    wire [7:0]  sram_addr = {{(8-ADDR_W){1'b0}}, addr};
    wire [31:0] sram_dout;
    RM_IHPSG13_1P_256x32_c2_bm_bist u_ihp_sram (
        .A_CLK      (clk),
        .A_MEN      (en),
        .A_WEN      (we),
        .A_REN      (~we),
        .A_ADDR     (sram_addr),
        .A_DIN      (din),
        .A_DLY      (1'b1),
        .A_DOUT     (sram_dout),
        .A_BM       (32'hFFFF_FFFF),
        .A_BIST_EN  (1'b0),
        .A_BIST_CLK (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (32'd0),
        .A_BIST_BM  (32'd0)
    );
    always @(*) dout = sram_dout[DATA_W-1:0];
`elsif PDK_SKY130_SRAM
    wire [7:0]  sram_addr = {{(8-ADDR_W){1'b0}}, addr};
    wire [31:0] sram_dout;
    sky130_sram_1kbyte_1rw1r_32x256_8 u_sky_sram (
        .clk0   (clk),
        .csb0   (~en),
        .web0   (~we),
        .wmask0 (4'hF),
        .addr0  (sram_addr),
        .din0   (din),
        .dout0  (sram_dout),
        .clk1   (clk),
        .csb1   (1'b1),
        .addr1  (8'd0),
        .dout1  ()
    );
    always @(*) dout = sram_dout[DATA_W-1:0];
`else
    reg [DATA_W-1:0] mem [0:DEPTH-1];
    always @(posedge clk) begin
        if (en) begin
            if (we)
                mem[addr] <= din;
            dout <= mem[addr];
        end
    end
`endif

endmodule
