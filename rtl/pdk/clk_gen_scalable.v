// =============================================================================
// Module:  clk_gen_scalable
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Glitch-Free Scalable System Clock Generator & Power-Aware Clock Switch.
//   Supports ALL 10 operational SoC clock frequencies dynamically at runtime:
//     4'd0 : 15.36 MHz  (LTE-M / NB-IoT TCXO `clk_bb` — default at reset)
//     4'd1 : 32.768 kHz (External XTAL `clk_aon` ULP mode; TCXO & PLL OFF)
//     4'd2 :  1.00 MHz  (clk_hf_128m / 128)
//     4'd3 :  2.00 MHz  (clk_hf_128m / 64)
//     4'd4 :  4.00 MHz  (clk_hf_128m / 32)
//     4'd5 :  8.00 MHz  (clk_hf_128m / 16)
//     4'd6 : 16.00 MHz  (clk_hf_128m / 8)
//     4'd7 : 32.00 MHz  (clk_hf_128m / 4)
//     4'd8 : 64.00 MHz  (clk_hf_128m / 2)
//     4'd9 : 128.0 MHz  (clk_hf_128m / 1, full-speed burst & multi-Mbps UART)
//
//   Architecture:
//     - Synchronous 50%-duty power-of-2 divider (`clk_div_q`) on `clk_hf_128m`,
//       clock-gated by PDK `icg_cell u_icg_hf_div` when HF PLL is unused.
//     - 3 cascaded dual-synchronizer glitch-free 2:1 muxes (`clk_mux_glitchfree`),
//       all wired to `dft_scan_en_i` so ATPG scan forces `clk_bb` cleanly.
//     - Power control outputs: `tcxo_en_o` (0 when on 32 kHz or HF PLL) and
//       `pll_en_o` (0 when on 32 kHz or 15.36 MHz TCXO).
// =============================================================================
`timescale 1ns/1ps

module clk_gen_scalable (
    input  wire       clk_bb,          // 15.36 MHz LTE TCXO
    input  wire       clk_aon,         // 32.768 kHz XTAL
    input  wire       clk_hf_128m,     // 128.0 MHz HF PLL / Root Clock
    input  wire       rst_n,
    input  wire       dft_scan_en_i,

    input  wire [3:0] clk_mode_i,      // Requested clock mode (0..9)

    output wire       clk_sys_o,       // Glitch-free active SoC clock
    output wire [3:0] active_mode_o,   // Confirmed active clock mode (0..9)
    output wire       active_32k_o,    // 1 when safely running on 32.768 kHz XTAL
    output wire       switch_busy_o,   // 1 while glitch-free handshake is in flight
    output wire       tcxo_en_o,       // External 15.36 MHz TCXO power enable
    output wire       pll_en_o         // On-chip / external 128 MHz PLL power enable
);

    wire want_32k  = (clk_mode_i == 4'd1);
    wire want_hf   = (clk_mode_i >= 4'd2) && (clk_mode_i <= 4'd9);
    wire want_128m = (clk_mode_i == 4'd9);

    // Map clk_mode_i (2..8) -> div_sel_req (7..1): 7=/128(1M)..1=/2(64M)
    reg [2:0] div_sel_req;
    always @(*) begin
        case (clk_mode_i)
            4'd2: div_sel_req = 3'd7; // 1 MHz   (/128)
            4'd3: div_sel_req = 3'd6; // 2 MHz   (/64)
            4'd4: div_sel_req = 3'd5; // 4 MHz   (/32)
            4'd5: div_sel_req = 3'd4; // 8 MHz   (/16)
            4'd6: div_sel_req = 3'd3; // 16 MHz  (/8)
            4'd7: div_sel_req = 3'd2; // 32 MHz  (/4)
            4'd8: div_sel_req = 3'd1; // 64 MHz  (/2)
            default: div_sel_req = 3'd1; // Keep /2 running during 128 MHz transition
        endcase
    end

    // Clock-gate the HF divider when neither requested nor currently active
    wire active_hf;
    wire active_128m;
    wire active_32k;
    wire hf_clk_en = want_hf | active_hf;
    wire clk_hf_g;

    icg_cell u_icg_hf_div (
        .clk_in  (clk_hf_128m),
        .en      (hf_clk_en),
        .test_en (dft_scan_en_i),
        .clk_out (clk_hf_g)
    );

    // Synchronize requested divider ratio into clk_hf_g domain & update cleanly at boundary
    reg [2:0] div_sel_s0, div_sel_s1, div_sel_act;
    reg [5:0] div_cnt;
    reg       clk_div_q;

    function [5:0] half_period_m1;
        input [2:0] sel;
        begin
            case (sel)
                3'd1: half_period_m1 = 6'd0;  // 64 MHz: toggle every 1 cycle
                3'd2: half_period_m1 = 6'd1;  // 32 MHz: toggle every 2 cycles
                3'd3: half_period_m1 = 6'd3;  // 16 MHz: toggle every 4 cycles
                3'd4: half_period_m1 = 6'd7;  //  8 MHz: toggle every 8 cycles
                3'd5: half_period_m1 = 6'd15; //  4 MHz: toggle every 16 cycles
                3'd6: half_period_m1 = 6'd31; //  2 MHz: toggle every 32 cycles
                default: half_period_m1 = 6'd63; // 1 MHz: toggle every 64 cycles
            endcase
        end
    endfunction

    always @(posedge clk_hf_g or negedge rst_n) begin
        if (!rst_n) begin
            div_sel_s0  <= 3'd1;
            div_sel_s1  <= 3'd1;
            div_sel_act <= 3'd1;
            div_cnt     <= 6'd0;
            clk_div_q   <= 1'b0;
        end else begin
            div_sel_s0 <= div_sel_req;
            div_sel_s1 <= div_sel_s0;
            if (div_cnt == 6'd0) begin
                clk_div_q <= ~clk_div_q;
                if (clk_div_q) begin
                    // Apply new divider ratio cleanly on falling edge of clk_div_q
                    div_sel_act <= div_sel_s1;
                    div_cnt     <= half_period_m1(div_sel_s1);
                end else begin
                    div_cnt     <= half_period_m1(div_sel_act);
                end
            end else begin
                div_cnt <= div_cnt - 6'd1;
            end
        end
    end

    // Stage 1 Glitch-Free Mux: Divided HF (1..64 MHz) <-> Full-Speed 128 MHz
    wire clk_hf_out;
    clk_mux_glitchfree u_mux_hf_128 (
        .clk_fast      (clk_div_q),
        .clk_slow      (clk_hf_g),
        .rst_n         (rst_n),
        .sel_slow      (want_128m),
        .dft_scan_en_i (dft_scan_en_i),
        .clk_out       (clk_hf_out),
        .active_slow_o (active_128m)
    );

    // Stage 2 Glitch-Free Mux: 15.36 MHz LTE TCXO (`clk_bb`) <-> Scalable HF (1..128 MHz)
    wire clk_fast_stage;
    clk_mux_glitchfree u_mux_bb_hf (
        .clk_fast      (clk_bb),
        .clk_slow      (clk_hf_out),
        .rst_n         (rst_n),
        .sel_slow      (want_hf),
        .dft_scan_en_i (dft_scan_en_i),
        .clk_out       (clk_fast_stage),
        .active_slow_o (active_hf)
    );

    // Stage 3 Glitch-Free Mux: Fast Domain (15.36 MHz or 1..128 MHz) <-> 32.768 kHz XTAL
    clk_mux_glitchfree u_mux_ulp (
        .clk_fast      (clk_fast_stage),
        .clk_slow      (clk_aon),
        .rst_n         (rst_n),
        .sel_slow      (want_32k),
        .dft_scan_en_i (dft_scan_en_i),
        .clk_out       (clk_sys_o),
        .active_slow_o (active_32k)
    );

    // Decode confirmed active mode (0..9)
    reg [3:0] act_mode_comb;
    always @(*) begin
        if (active_32k) begin
            act_mode_comb = 4'd1;
        end else if (active_hf) begin
            if (active_128m) begin
                act_mode_comb = 4'd9;
            end else begin
                case (div_sel_act)
                    3'd7: act_mode_comb = 4'd2; // 1 MHz
                    3'd6: act_mode_comb = 4'd3; // 2 MHz
                    3'd5: act_mode_comb = 4'd4; // 4 MHz
                    3'd4: act_mode_comb = 4'd5; // 8 MHz
                    3'd3: act_mode_comb = 4'd6; // 16 MHz
                    3'd2: act_mode_comb = 4'd7; // 32 MHz
                    default: act_mode_comb = 4'd8; // 64 MHz
                endcase
            end
        end else begin
            act_mode_comb = 4'd0; // 15.36 MHz LTE TCXO
        end
    end

    assign active_mode_o = act_mode_comb;
    assign active_32k_o  = active_32k;
    assign switch_busy_o = (act_mode_comb != clk_mode_i);

    // Power-aware oscillator enables:
    //   - TCXO ON only when using 15.36 MHz (or switching away/toward it)
    //   - PLL  ON only when using 1..128 MHz (or switching away/toward it)
    assign tcxo_en_o = (~active_32k) & ((~active_hf) | (~want_hf));
    assign pll_en_o  = want_hf | active_hf;

endmodule
