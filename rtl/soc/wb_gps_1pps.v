// =============================================================================
// Module:  wb_gps_1pps
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   ON/OFF Power-Switchable GPS L1 C/A Baseband Correlator & Precision 1PPS
//   Timing Controller (Wishbone B4 Slave 17 @ 0x2000_0D00, INTC IRQ 14).
//
//   Power Conservation Architecture:
//     - Default state out of reset is COMPLETELY OFF (`gps_pwr_en = 0`,
//       `pps_en = 0`): external GPS LNA/AFE power switch `gps_pwr_en_o = 0` AND
//       internal PDK ICG cell `u_icg_gps` gates `clk_gps_g` to zero switching!
//     - Supports 3 power modes via `GPS_CTRL[1:0]`:
//         2'b00: FULL OFF      (gps_pwr_en_o=0, clk_gps_g GATED OFF -> 0 dyn pwr)
//         2'b10: 1PPS HOLDOVER (gps_pwr_en_o=0, GPS RF OFF, 1PPS disciplined)
//         2'b11: FULL GPS+1PPS (gps_pwr_en_o=1, L1 C/A correlator + 1PPS active)
//     - Full DFT compliance: `u_icg_gps` wired to `dft_scan_en_i`.
//
//   GPS L1 C/A Engine (IS-GPS-200 Table 3-Ia):
//     - Authentic 10-bit G1 (1+x^3+x^10) and G2 (1+x^2+x^3+x^6+x^8+x^9+x^10)
//       Gold code generator with real phase-tap table for SV PRNs 1..32
//       (PRN 1 first 10 chips = octal 1440 = 10'b1100100000).
//     - Coherent Early / Prompt / Late code-phase correlator operating on
//       external 1-bit sign IF I/Q (`gps_rf_i`, `gps_rf_valid_i`) OR internal
//       BIST loopback (`GPS_CTRL[4]`) with selectable test SV PRN.
//
//   Precision 1PPS Engine:
//     - 2-FF synchronized external `gps_1pps_i` rising-edge detector.
//     - 32-bit `clk_sys` cycle-period measurement (`PPS_PERIOD_MEAS`) for
//       sub-ppm TCXO frequency calibration & LTE/HAM/DTN time sync.
//     - 32-bit UTC Epoch seconds counter (`PPS_EPOCH_SEC`) + sub-second cycle
//       counter (`PPS_SUBSEC_CNT`).
//     - Disciplined `gps_1pps_o` output (external pass-through/resync or
//       local holdover when GPS RF is switched OFF).
//     - Emits 1-cycle `pps_evt_o` pulse to `wb_autoseq8` (SSM_EV_GPS_1PPS).
//
//   Register Map (0x2000_0D00):
//     0x00 GPS_CTRL            : [0] gps_pwr_en, [1] pps_en, [2] pps_out_en,
//                                [3] pps_holdover, [4] loopback, [5] corr_start,
//                                [6] irq_en, [12:8] sv_id (1..32),
//                                [20:16] b_sv_id (BIST loopback TX SV 1..32)
//     0x04 GPS_STATUS          : [0] pwr_on, [1] clk_en, [2] pps_locked,
//                                [3] corr_busy, [4] pps_evt(W1C), [5] corr_done(W1C),
//                                [6] prn_lock, [7] pps_pin_raw
//     0x08 GPS_PPS_PERIOD_CFG  : [31:0] Nominal 1PPS period in clk_sys cycles
//     0x0C GPS_PPS_WIDTH_CFG   : [31:0] Output 1PPS pulse width in clk_sys cycles
//     0x10 GPS_PPS_PERIOD_MEAS : [31:0] Last measured external 1PPS period (RO)
//     0x14 GPS_PPS_EPOCH_SEC   : [31:0] UTC / GPS Epoch seconds counter (R/W)
//     0x18 GPS_PPS_SUBSEC_CNT  : [31:0] Cycles elapsed since last 1PPS edge (RO)
//     0x1C GPS_CORR_CFG        : [10:0] corr_len (1..1023), [21:12] corr_thresh
//     0x20 GPS_CORR_PROMPT     : [15:0] Signed prompt correlation peak (RO)
//     0x24 GPS_CORR_EARLY_LATE : [31:16] Signed Early, [15:0] Signed Late (RO)
//     0x28 GPS_PRN_SAMPLE      : [9:0] First 10 PRN chips (MSB first, PRN1=0x320)
//                                [19:10] G1 LFSR, [29:20] G2 LFSR (RO)
// =============================================================================
`timescale 1ns/1ps

module wb_gps_1pps (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        dft_scan_en_i,

    // Wishbone Slave CSR Interface
    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    // External GPS RF/AFE & 1PPS Pins
    output wire        gps_pwr_en_o,    // External GPS LNA/AFE power switch (0=OFF)
    input  wire        gps_rf_valid_i,  // External GPS 1-bit IF chip strobe
    input  wire        gps_rf_i_i,      // External GPS 1-bit IF I sign (1=+1, 0=-1)
    input  wire        gps_1pps_i,      // External 1PPS pulse input (from GNSS)
    output wire        gps_1pps_o,      // Disciplined / holdover 1PPS pulse output

    // Interrupt & Autonomous Sequencer Event Outputs
    output wire        gps_1pps_irq_o,
    output wire        pps_evt_o
);

    // =========================================================================
    // Always-Reachable CSR Control Registers (on ungated clk)
    // =========================================================================
    reg        gps_pwr_en;
    reg        pps_en;
    reg        pps_out_en;
    reg        pps_holdover;
    reg        gps_loopback;
    reg        gps_irq_en;
    reg [4:0]  sv_id;
    reg [4:0]  bist_sv_id;

    reg [31:0] pps_period_cfg;
    reg [31:0] pps_width_cfg;
    reg [10:0] corr_len_cfg;
    reg [9:0]  corr_thresh_cfg;

    // One-cycle CSR command pulses into gated domain
    reg        corr_start_req;
    reg        epoch_load_req;
    reg [31:0] epoch_load_val;
    reg        clr_pps_evt;
    reg        clr_corr_done;

    assign gps_pwr_en_o = gps_pwr_en;

    // Internal PDK-mapped clock gate: ZERO dynamic power when GPS & 1PPS are OFF
    wire gps_clk_en = gps_pwr_en | pps_en | corr_start_req | epoch_load_req | clr_pps_evt | clr_corr_done;
    wire clk_gps_g;

    icg_cell u_icg_gps (
        .clk_in  (clk),
        .en      (gps_clk_en),
        .test_en (dft_scan_en_i),
        .clk_out (clk_gps_g)
    );

    // =========================================================================
    // IS-GPS-200 Table 3-Ia G2 Phase-Select Tap Pairs (0-indexed: stage-1)
    // =========================================================================
    function [7:0] sv_g2_taps;
        input [4:0] prn;
        begin
            case (prn)
                5'd1:  sv_g2_taps = {4'd1, 4'd5}; // 2,6
                5'd2:  sv_g2_taps = {4'd2, 4'd6}; // 3,7
                5'd3:  sv_g2_taps = {4'd3, 4'd7}; // 4,8
                5'd4:  sv_g2_taps = {4'd4, 4'd8}; // 5,9
                5'd5:  sv_g2_taps = {4'd0, 4'd8}; // 1,9
                5'd6:  sv_g2_taps = {4'd1, 4'd9}; // 2,10
                5'd7:  sv_g2_taps = {4'd0, 4'd7}; // 1,8
                5'd8:  sv_g2_taps = {4'd1, 4'd8}; // 2,9
                5'd9:  sv_g2_taps = {4'd2, 4'd9}; // 3,10
                5'd10: sv_g2_taps = {4'd1, 4'd2}; // 2,3
                5'd11: sv_g2_taps = {4'd2, 4'd3}; // 3,4
                5'd12: sv_g2_taps = {4'd4, 4'd5}; // 5,6
                5'd13: sv_g2_taps = {4'd5, 4'd6}; // 6,7
                5'd14: sv_g2_taps = {4'd6, 4'd7}; // 7,8
                5'd15: sv_g2_taps = {4'd7, 4'd8}; // 8,9
                5'd16: sv_g2_taps = {4'd8, 4'd9}; // 9,10
                5'd17: sv_g2_taps = {4'd0, 4'd3}; // 1,4
                5'd18: sv_g2_taps = {4'd1, 4'd4}; // 2,5
                5'd19: sv_g2_taps = {4'd2, 4'd5}; // 3,6
                5'd20: sv_g2_taps = {4'd3, 4'd6}; // 4,7
                5'd21: sv_g2_taps = {4'd4, 4'd7}; // 5,8
                5'd22: sv_g2_taps = {4'd5, 4'd8}; // 6,9
                5'd23: sv_g2_taps = {4'd0, 4'd2}; // 1,3
                5'd24: sv_g2_taps = {4'd3, 4'd5}; // 4,6
                5'd25: sv_g2_taps = {4'd4, 4'd6}; // 5,7
                5'd26: sv_g2_taps = {4'd5, 4'd7}; // 6,8
                5'd27: sv_g2_taps = {4'd6, 4'd8}; // 7,9
                5'd28: sv_g2_taps = {4'd7, 4'd9}; // 8,10
                5'd29: sv_g2_taps = {4'd0, 4'd5}; // 1,6
                5'd30: sv_g2_taps = {4'd1, 4'd6}; // 2,7
                5'd31: sv_g2_taps = {4'd2, 4'd7}; // 3,8
                default: sv_g2_taps = {4'd3, 4'd8}; // SV 32: 4,9
            endcase
        end
    endfunction

    // =========================================================================
    // Clock-Gated GPS L1 C/A PRN Correlator & Precision 1PPS Datapath
    // =========================================================================
    // 1PPS Synchronizer, Period Capture, UTC Epoch & Disciplined Output
    reg [2:0]  pps_sync;
    reg        pps_seen_first;
    reg        pps_locked;
    reg        pps_evt_flag;
    reg        pps_evt_pulse;
    reg [31:0] pps_period_meas;
    reg [31:0] pps_epoch_sec;
    reg [31:0] pps_subsec_cnt;
    reg [31:0] pps_out_timer;
    reg        pps_out_reg;

    wire pps_ext_rise = pps_en && (!pps_holdover) && (pps_sync[1] && !pps_sync[2]);
    wire pps_hold_hit = pps_en && pps_holdover && (pps_period_cfg != 32'd0) &&
                        (pps_subsec_cnt >= (pps_period_cfg - 32'd1));
    wire pps_tick     = pps_ext_rise || pps_hold_hit;

    assign gps_1pps_o = pps_en & pps_out_en & pps_out_reg;
    assign pps_evt_o  = pps_en & pps_evt_pulse;

    // GPS L1 C/A Local Replica & BIST Loopback PRN Generators
    reg        corr_busy;
    reg        corr_done_flag;
    reg        prn_lock_flag;
    reg [10:0] chip_idx;
    reg [9:0]  g1_loc, g2_loc;
    reg [9:0]  g1_tx,  g2_tx;
    reg        prn_loc_d1;   // Late replica (1 chip delayed)
    reg        rf_chip_d1;   // Aligns Early/Prompt/Late across 3 chip offsets
    reg [9:0]  prn_first10;

    reg signed [15:0] acc_early;
    reg signed [15:0] acc_prompt;
    reg signed [15:0] acc_late;
    reg signed [15:0] corr_early_res;
    reg signed [15:0] corr_prompt_res;
    reg signed [15:0] corr_late_res;

    wire [7:0] loc_taps = sv_g2_taps(sv_id);
    wire [7:0] tx_taps  = sv_g2_taps(bist_sv_id);

    wire loc_chip = g1_loc[9] ^ (g2_loc[loc_taps[7:4]] ^ g2_loc[loc_taps[3:0]]);
    wire tx_chip  = g1_tx[9]  ^ (g2_tx[tx_taps[7:4]]   ^ g2_tx[tx_taps[3:0]]);

    wire g1_loc_fb = g1_loc[2] ^ g1_loc[9];
    wire g2_loc_fb = g2_loc[1] ^ g2_loc[2] ^ g2_loc[5] ^ g2_loc[7] ^ g2_loc[8] ^ g2_loc[9];
    wire g1_tx_fb  = g1_tx[2]  ^ g1_tx[9];
    wire g2_tx_fb  = g2_tx[1]  ^ g2_tx[2]  ^ g2_tx[5]  ^ g2_tx[7]  ^ g2_tx[8]  ^ g2_tx[9];

    wire in_chip_valid = gps_loopback ? 1'b1 : gps_rf_valid_i;
    wire in_chip_bit   = gps_loopback ? tx_chip : gps_rf_i_i;

    // Next-chip correlation deltas (+1 on match, -1 on mismatch)
    wire signed [15:0] d_prompt = (in_chip_bit == loc_chip)   ? 16'sd1 : -16'sd1;
    wire signed [15:0] d_early  = (rf_chip_d1  == loc_chip)   ? 16'sd1 : -16'sd1;
    wire signed [15:0] d_late   = (in_chip_bit == prn_loc_d1) ? 16'sd1 : -16'sd1;

    wire signed [15:0] next_prompt = acc_prompt + d_prompt;
    wire signed [15:0] next_early  = (chip_idx == 11'd0) ? 16'sd0 : (acc_early + d_early);
    wire signed [15:0] next_late   = (chip_idx == 11'd0) ? 16'sd0 : (acc_late  + d_late);
    wire [15:0]        abs_prompt  = next_prompt[15] ? (~next_prompt + 16'd1) : next_prompt;

    always @(posedge clk_gps_g or negedge rst_n) begin
        if (!rst_n) begin
            pps_sync        <= 3'd0;
            pps_seen_first  <= 1'b0;
            pps_locked      <= 1'b0;
            pps_evt_flag    <= 1'b0;
            pps_evt_pulse   <= 1'b0;
            pps_period_meas <= 32'd0;
            pps_epoch_sec   <= 32'd0;
            pps_subsec_cnt  <= 32'd0;
            pps_out_timer   <= 32'd0;
            pps_out_reg     <= 1'b0;

            corr_busy       <= 1'b0;
            corr_done_flag  <= 1'b0;
            prn_lock_flag   <= 1'b0;
            chip_idx        <= 11'd0;
            g1_loc          <= 10'h3FF;
            g2_loc          <= 10'h3FF;
            g1_tx           <= 10'h3FF;
            g2_tx           <= 10'h3FF;
            prn_loc_d1      <= 1'b0;
            rf_chip_d1      <= 1'b0;
            prn_first10     <= 10'd0;
            acc_early       <= 16'sd0;
            acc_prompt      <= 16'sd0;
            acc_late        <= 16'sd0;
            corr_early_res  <= 16'sd0;
            corr_prompt_res <= 16'sd0;
            corr_late_res   <= 16'sd0;
        end else begin
            pps_evt_pulse <= 1'b0;

            if (clr_pps_evt)   pps_evt_flag   <= 1'b0;
            if (clr_corr_done) corr_done_flag <= 1'b0;

            // --- 1PPS Subsystem ---
            pps_sync <= {pps_sync[1:0], gps_1pps_i};

            if (epoch_load_req) begin
                pps_epoch_sec <= epoch_load_val;
            end else if (pps_tick) begin
                pps_epoch_sec <= pps_epoch_sec + 32'd1;
            end

            if (!pps_en) begin
                pps_seen_first <= 1'b0;
                pps_locked     <= 1'b0;
                pps_subsec_cnt <= 32'd0;
                pps_out_timer  <= 32'd0;
                pps_out_reg    <= 1'b0;
            end else begin
                if (pps_tick) begin
                    if (pps_ext_rise) begin
                        if (pps_seen_first) begin
                            pps_period_meas <= pps_subsec_cnt + 32'd1;
                            pps_locked      <= 1'b1;
                        end else begin
                            pps_seen_first <= 1'b1;
                        end
                    end
                    pps_subsec_cnt <= 32'd0;
                    pps_evt_flag   <= 1'b1;
                    pps_evt_pulse  <= 1'b1;
                    if (pps_out_en && (pps_width_cfg != 32'd0)) begin
                        pps_out_reg   <= 1'b1;
                        pps_out_timer <= pps_width_cfg - 32'd1;
                    end
                end else begin
                    pps_subsec_cnt <= pps_subsec_cnt + 32'd1;
                    if (pps_out_reg) begin
                        if (pps_out_timer == 32'd0)
                            pps_out_reg <= 1'b0;
                        else
                            pps_out_timer <= pps_out_timer - 32'd1;
                    end
                end
            end

            // --- GPS L1 C/A Correlator (only active when gps_pwr_en == 1) ---
            if (!gps_pwr_en) begin
                corr_busy <= 1'b0;
            end else if (corr_start_req) begin
                corr_busy      <= 1'b1;
                corr_done_flag <= 1'b0;
                prn_lock_flag  <= 1'b0;
                chip_idx       <= 11'd0;
                g1_loc         <= 10'h3FF;
                g2_loc         <= 10'h3FF;
                g1_tx          <= 10'h3FF;
                g2_tx          <= 10'h3FF;
                prn_loc_d1     <= 1'b0;
                rf_chip_d1     <= 1'b0;
                prn_first10    <= 10'd0;
                acc_early      <= 16'sd0;
                acc_prompt     <= 16'sd0;
                acc_late       <= 16'sd0;
            end else if (corr_busy && in_chip_valid) begin
                if (chip_idx < 11'd10)
                    prn_first10 <= {prn_first10[8:0], loc_chip};

                acc_prompt <= next_prompt;
                acc_early  <= next_early;
                acc_late   <= next_late;

                prn_loc_d1 <= loc_chip;
                rf_chip_d1 <= in_chip_bit;

                // Advance G1/G2 10-bit LFSRs
                g1_loc <= {g1_loc[8:0], g1_loc_fb};
                g2_loc <= {g2_loc[8:0], g2_loc_fb};
                g1_tx  <= {g1_tx[8:0],  g1_tx_fb};
                g2_tx  <= {g2_tx[8:0],  g2_tx_fb};

                if ((chip_idx + 11'd1) >= corr_len_cfg) begin
                    corr_busy       <= 1'b0;
                    corr_done_flag  <= 1'b1;
                    corr_prompt_res <= next_prompt;
                    corr_early_res  <= next_early;
                    corr_late_res   <= next_late;
                    prn_lock_flag   <= (abs_prompt >= {6'd0, corr_thresh_cfg});
                end else begin
                    chip_idx <= chip_idx + 11'd1;
                end
            end
        end
    end

    assign gps_1pps_irq_o = gps_irq_en && (pps_evt_flag || corr_done_flag);

    // =========================================================================
    // Wishbone Slave CSR Interface (Always Responsive even when GPS is OFF)
    // =========================================================================
    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gps_pwr_en      <= 1'b0;   // Default OFF to conserve power!
            pps_en          <= 1'b0;   // Default OFF to conserve power!
            pps_out_en      <= 1'b0;
            pps_holdover    <= 1'b0;
            gps_loopback    <= 1'b0;
            gps_irq_en      <= 1'b0;
            sv_id           <= 5'd1;
            bist_sv_id      <= 5'd1;
            pps_period_cfg  <= 32'd15360000;
            pps_width_cfg   <= 32'd153600;
            corr_len_cfg    <= 11'd1023;
            corr_thresh_cfg <= 10'd512;
            corr_start_req  <= 1'b0;
            epoch_load_req  <= 1'b0;
            epoch_load_val  <= 32'd0;
            clr_pps_evt     <= 1'b0;
            clr_corr_done   <= 1'b0;
            wb_dat_o        <= 32'd0;
            wb_ack_o        <= 1'b0;
        end else begin
            corr_start_req <= 1'b0;
            epoch_load_req <= 1'b0;
            clr_pps_evt    <= 1'b0;
            clr_corr_done  <= 1'b0;
            wb_ack_o       <= req;

            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: begin
                            gps_pwr_en     <= wb_dat_i[0];
                            pps_en         <= wb_dat_i[1];
                            pps_out_en     <= wb_dat_i[2];
                            pps_holdover   <= wb_dat_i[3];
                            gps_loopback   <= wb_dat_i[4];
                            corr_start_req <= wb_dat_i[5] & wb_dat_i[0];
                            gps_irq_en     <= wb_dat_i[6];
                            sv_id          <= (wb_dat_i[12:8] == 5'd0) ? 5'd1 : wb_dat_i[12:8];
                            bist_sv_id     <= (wb_dat_i[20:16] == 5'd0) ? 5'd1 : wb_dat_i[20:16];
                        end
                        4'h1: begin
                            clr_pps_evt   <= wb_dat_i[4];
                            clr_corr_done <= wb_dat_i[5];
                        end
                        4'h2: pps_period_cfg <= wb_dat_i;
                        4'h3: pps_width_cfg  <= wb_dat_i;
                        4'h5: begin
                            epoch_load_req <= 1'b1;
                            epoch_load_val <= wb_dat_i;
                        end
                        4'h7: begin
                            corr_len_cfg    <= (wb_dat_i[10:0] == 11'd0) ? 11'd1023 : wb_dat_i[10:0];
                            corr_thresh_cfg <= wb_dat_i[21:12];
                        end
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {11'd0, bist_sv_id, 3'd0, sv_id, 1'b0,
                                           gps_irq_en, 1'b0, gps_loopback, pps_holdover,
                                           pps_out_en, pps_en, gps_pwr_en};
                        4'h1: wb_dat_o <= {24'd0, pps_sync[1], prn_lock_flag, corr_done_flag,
                                           pps_evt_flag, corr_busy, pps_locked, gps_clk_en, gps_pwr_en};
                        4'h2: wb_dat_o <= pps_period_cfg;
                        4'h3: wb_dat_o <= pps_width_cfg;
                        4'h4: wb_dat_o <= pps_period_meas;
                        4'h5: wb_dat_o <= pps_epoch_sec;
                        4'h6: wb_dat_o <= pps_subsec_cnt;
                        4'h7: wb_dat_o <= {10'd0, corr_thresh_cfg, 1'b0, corr_len_cfg};
                        4'h8: wb_dat_o <= {{16{corr_prompt_res[15]}}, corr_prompt_res};
                        4'h9: wb_dat_o <= {corr_early_res, corr_late_res};
                        4'hA: wb_dat_o <= {2'd0, g2_loc, g1_loc, prn_first10};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
