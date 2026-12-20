// =============================================================================
// Module:  icg_cell
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   Glitch-free Integrated Clock Gating (ICG) wrapper supporting:
//   - `define PDK_SG13G2 : IHP SG13G2 standard cell `sg13g2_lgcp_1`
//   - `define PDK_SKY130 : SkyWater SKY130 standard cell `sky130_fd_sc_hd__dlclkp_1`
//   - Default            : Behavioral latch-based glitch-free clock gate
// =============================================================================
`timescale 1ns/1ps

module icg_cell (
    input  wire clk_in,
    input  wire en,
    input  wire test_en,   // DFT scan clock-gate bypass
    output wire clk_out
);

`ifdef PDK_SG13G2
    wire gate_en = en | test_en;
    sg13g2_lgcp_1 u_icg_sg13g2 (
        .CLK  (clk_in),
        .GATE (gate_en),
        .GCLK (clk_out)
    );
`elsif PDK_SKY130
    wire gate_en = en | test_en;
    sky130_fd_sc_hd__dlclkp_1 u_icg_sky130 (
        .CLK  (clk_in),
        .GATE (gate_en),
        .GCLK (clk_out)
    );
`else
    reg en_latched;
    always @(clk_in or en or test_en) begin
        if (!clk_in)
            en_latched <= en | test_en;
    end
    assign clk_out = clk_in & en_latched;
`endif

endmodule
