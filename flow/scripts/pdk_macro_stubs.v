// =============================================================================
// File:    flow/scripts/pdk_macro_stubs.v
// Project: Lumina-IoT-130 (Foundry Hard-Macro & Pad-Cell Interface Lint Stubs)
// Description:
//   Interface-exact stub models for IHP SG13G2 and SkyWater SKY130A hard SRAM
//   macros, ICG standard cells, and ESD IO pads. Used strictly by
//   `tapeout_signoff.sh` to verify 0-warning compilation of `-DPDK_SG13G2*`
//   and `-DPDK_SKY130*` hard-macro netlists prior to LibreLane handoff.
// =============================================================================
`timescale 1ns/1ps

module sg13g2_lgcp_1 (input wire CLK, input wire GATE, output wire GCLK);
    assign GCLK = CLK & GATE;
endmodule

module sky130_fd_sc_hd__dlclkp_1 (input wire CLK, input wire GATE, output wire GCLK);
    assign GCLK = CLK & GATE;
endmodule

module RM_IHPSG13_1P_1024x32_c2_bm_bist (
    input  wire        A_CLK, A_MEN, A_WEN, A_REN, A_DLY,
    input  wire [9:0]  A_ADDR,
    input  wire [31:0] A_DIN, A_BM,
    output wire [31:0] A_DOUT,
    input  wire        A_BIST_EN, A_BIST_CLK, A_BIST_MEN, A_BIST_WEN, A_BIST_REN,
    input  wire [9:0]  A_BIST_ADDR,
    input  wire [31:0] A_BIST_DIN, A_BIST_BM
);
    assign A_DOUT = 32'd0;
endmodule

module RM_IHPSG13_1P_256x32_c2_bm_bist (
    input  wire        A_CLK, A_MEN, A_WEN, A_REN, A_DLY,
    input  wire [7:0]  A_ADDR,
    input  wire [31:0] A_DIN, A_BM,
    output wire [31:0] A_DOUT,
    input  wire        A_BIST_EN, A_BIST_CLK, A_BIST_MEN, A_BIST_WEN, A_BIST_REN,
    input  wire [7:0]  A_BIST_ADDR,
    input  wire [31:0] A_BIST_DIN, A_BIST_BM
);
    assign A_DOUT = 32'd0;
endmodule

module sky130_sram_2kbyte_1rw1r_32x512_8 (
    input  wire        clk0, csb0, web0, clk1, csb1,
    input  wire [3:0]  wmask0,
    input  wire [8:0]  addr0, addr1,
    input  wire [31:0] din0,
    output wire [31:0] dout0, dout1
);
    assign dout0 = 32'd0;
    assign dout1 = 32'd0;
endmodule

module sky130_sram_1kbyte_1rw1r_32x256_8 (
    input  wire        clk0, csb0, web0, clk1, csb1,
    input  wire [3:0]  wmask0,
    input  wire [7:0]  addr0, addr1,
    input  wire [31:0] din0,
    output wire [31:0] dout0, dout1
);
    assign dout0 = 32'd0;
    assign dout1 = 32'd0;
endmodule

module sg13g2_IOPadIn (input wire pad, output wire p2c);
    assign p2c = pad;
endmodule

module sg13g2_IOPadOut16mA (output wire pad, input wire c2p);
    assign pad = c2p;
endmodule

module sg13g2_IOPadInOut16mA (inout wire pad, input wire c2p, input wire c2p_en, output wire p2c);
    assign pad = c2p_en ? c2p : 1'bz;
    assign p2c = pad;
endmodule

module sg13g2_IOPadVdd (); endmodule
module sg13g2_IOPadVss (); endmodule
module sg13g2_IOPadIOVdd (); endmodule
module sg13g2_IOPadIOVss (); endmodule
