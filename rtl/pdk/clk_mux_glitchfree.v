// =============================================================================
// Module:  clk_mux_glitchfree
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Classic dual-synchronizer glitch-free 2:1 clock multiplexer switching the
//   entire SoC clock (`clk_sys`) cleanly between:
//     sel = 0 : High-Speed 15.36 MHz TCXO (`clk_fast`)
//     sel = 1 : Ultra-Low-Power 32.768 kHz XTAL (`clk_slow`)
//   Includes `dft_scan_en_i` bypass (forces `clk_fast` during ATPG scan).
// =============================================================================
`timescale 1ns/1ps

module clk_mux_glitchfree (
    input  wire clk_fast,       // 15.36 MHz TCXO
    input  wire clk_slow,       // 32.768 kHz XTAL
    input  wire rst_n,
    input  wire sel_slow,       // 0 = 15.36 MHz, 1 = 32.768 kHz ULP mode
    input  wire dft_scan_en_i,  // DFT ATPG bypass -> forces clk_fast
    output wire clk_out,
    output wire active_slow_o   // 1 once clock switch to 32.768 kHz is complete
);

    wire req_slow = sel_slow & (~dft_scan_en_i);

    // Synchronize enable into clk_fast domain (falling-edge latch prevents glitches)
    reg [1:0] en_fast_sync;
    reg       en_fast_neg;

    // Synchronize enable into clk_slow domain
    reg [1:0] en_slow_sync;
    reg       en_slow_neg;

    always @(posedge clk_fast or negedge rst_n) begin
        if (!rst_n)
            en_fast_sync <= 2'b11; // Default active on clk_fast after reset
        else
            en_fast_sync <= {en_fast_sync[0], (~req_slow) & (~en_slow_neg)};
    end

    always @(negedge clk_fast or negedge rst_n) begin
        if (!rst_n)
            en_fast_neg <= 1'b1;
        else
            en_fast_neg <= en_fast_sync[1];
    end

    always @(posedge clk_slow or negedge rst_n) begin
        if (!rst_n)
            en_slow_sync <= 2'b00;
        else
            en_slow_sync <= {en_slow_sync[0], req_slow & (~en_fast_neg)};
    end

    always @(negedge clk_slow or negedge rst_n) begin
        if (!rst_n)
            en_slow_neg <= 1'b0;
        else
            en_slow_neg <= en_slow_sync[1];
    end

    wire g_fast = clk_fast & (en_fast_neg | dft_scan_en_i);
    wire g_slow = clk_slow & (en_slow_neg & (~dft_scan_en_i));

    assign clk_out       = g_fast | g_slow;
    assign active_slow_o = en_slow_neg;

endmodule
