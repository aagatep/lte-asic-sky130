// =============================================================================
// Module:  lte_iot_asic_top
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Target:  IHP SG13G2 (130nm SiGe BiCMOS, 1.2V) / SkyWater SKY130 (130nm, 1.8V)
// Description:
//   Top-level 4G/5G embedded IoT ultra-low-power cellular baseband ASIC.
//   Integrates:
//   - PD_AON : Always-On 32.768 kHz PMU (3GPP PSM T3324/T3412 + eDRX FSM)
//   - PD_BB  : Fine-grained ICG-gated 15.36 MHz baseband accelerators:
//       * SPI Mode-0 Slave CSR + 64-byte TX/RX Packet FIFOs
//       * Zero-IF Digital Front-End (DCOC + RSSI + RF AGC)
//       * 3GPP TS 36.211 NPSS Timing & CFO Synchronizer
//       * Shared 128-pt Radix-2 FFT/IFFT + Normal CP Unit
//       * Rel-17 Modulator / Soft-Decision Demapper (pi/2-BPSK..16-QAM)
//       * 3GPP TS 36.212 Rate-1/3 K=7 TBCC Encoder & 64-state Viterbi Decoder
//       * 3GPP CRC-16 / CRC-24A + Length-31 Gold Sequence Scrambler
//       * Built-in Digital Loopback (BIST) mode for self-test
// =============================================================================
`timescale 1ns/1ps

module lte_iot_asic_top (
    // Clocks, Reset & DFT Scan Bypass
    input  wire               clk_bb,          // 15.36 MHz Baseband System Clock
    input  wire               clk_aon,         // 32.768 kHz Always-On RTC Clock
    input  wire               rst_n,           // Global Async Active-Low Reset
    input  wire               dft_scan_en_i,   // DFT ATPG scan-enable (bypasses all ICG cells)

    // Host MCU SPI Slave & Interrupts
    input  wire               spi_sclk,
    input  wire               spi_cs_n,
    input  wire               spi_mosi,
    output wire               spi_miso,
    output wire               irq_n,
    input  wire               wake_in,

    // Optional Native Wishbone B4 Slave CSR Interface (for on-chip PicoRISC-V / DMA)
    input  wire               wb_cyc_i,
    input  wire               wb_stb_i,
    input  wire               wb_we_i,
    input  wire [3:0]         wb_sel_i,
    input  wire [31:0]        wb_adr_i,
    input  wire [31:0]        wb_dat_i,
    output wire [31:0]        wb_dat_o,
    output wire               wb_ack_o,

    // Power-Domain & RF Front-End Control Outputs
    output wire               pmu_bb_pwr_en,
    output wire               pmu_bb_iso_en,
    output wire               pmu_bb_ret_en,
    output wire               pmu_rf_en,
    output wire               pmu_rx_en,
    output wire               pmu_tx_en,

    // Zero-IF Baseband RX I/Q Interface (10-bit signed @ 1.92 MSPS)
    input  wire               iq_rx_valid,
    input  wire signed [9:0]  iq_rx_i,
    input  wire signed [9:0]  iq_rx_q,

    // Zero-IF Baseband TX I/Q Interface (10-bit signed @ 1.92 MSPS)
    output reg                iq_tx_valid,
    output reg  signed [9:0]  iq_tx_i,
    output reg  signed [9:0]  iq_tx_q,

    // RF LNA/VGA AGC Feedback & Multi-Band Front-End Control
    output wire [3:0]         rf_gain_ctrl,
    output wire [4:0]         rf_band_sel,
    output wire [2:0]         rf_ant_sw
);

    // =========================================================================
    // Internal Configuration & Status Wires
    // =========================================================================
    wire        cfg_soft_rst;
    wire        cfg_tx_start;
    wire        cfg_rx_en;
    wire        cfg_sync_en;
    wire        cfg_loopback_en;
    wire [1:0]  cfg_mod_order;
    wire        cfg_crc24_sel;
    wire        cfg_ltem_mode;
    wire        cfg_d2d_mode;
    wire        cfg_enter_psm;
    wire        cfg_enter_edrx;
    wire        cfg_force_active;
    wire [4:0]  cfg_cg_override;
    wire [15:0] cfg_t3324_ticks;
    wire [15:0] cfg_t3412_ticks;
    wire [15:0] cfg_edrx_ticks;
    wire [8:0]  cfg_cell_id;
    wire [30:0] cfg_scram_seed;
    wire        cfg_dcoc_en;
    wire [2:0]  cfg_dcoc_shift;
    wire        cfg_agc_en;
    wire [7:0]  cfg_agc_target;
    wire [15:0] cfg_sync_thresh;
    wire [6:0]  cfg_tx_len;

    wire [2:0]  pmu_state;
    wire        pmu_bb_rst_n;
    wire        pmu_wake_irq;
    wire        cg_en_dfe, cg_en_sync, cg_en_fft, cg_en_fec, cg_en_tx;

    wire        sync_locked;
    wire        sync_pulse;
    wire [15:0] sync_metric;
    wire signed [15:0] sync_cfo;

    wire [11:0] dfe_rssi;
    wire        dfe_valid;
    wire signed [15:0] dfe_i;
    wire signed [15:0] dfe_q;

    wire        bb_rst_n = rst_n & pmu_bb_rst_n & (~cfg_soft_rst);

    // TX/RX FIFO links
    reg         tx_fifo_pop;
    wire [7:0]  tx_fifo_rdata;
    wire        tx_fifo_empty;
    reg         rx_fifo_push;
    reg  [7:0]  rx_fifo_wdata;
    wire        rx_fifo_full;

    // Datapath status & events
    reg         tx_busy;
    reg         tx_done_pulse;
    reg         rx_pkt_valid;
    reg         rx_pkt_done_pulse;
    reg         rx_crc_ok;
    reg         rx_crc_err_pulse;
    wire        fft_busy;

    // =========================================================================
    // 1. Always-On Power Management Unit (PD_AON @ 32.768 kHz)
    // =========================================================================
    lte_pmu_aon #(
        .TICK_DIV_BITS(10)
    ) u_pmu_aon (
        .clk_aon          (clk_aon),
        .rst_n            (rst_n),
        .wake_in          (wake_in),
        .host_tx_req      (cfg_tx_start | tx_busy),
        .host_rx_req      (cfg_rx_en),
        .sync_locked      (sync_locked),
        .tx_done          (tx_done_pulse),
        .rx_done          (rx_pkt_done_pulse),
        .cfg_enter_psm    (cfg_enter_psm),
        .cfg_enter_edrx   (cfg_enter_edrx),
        .cfg_force_active (cfg_force_active),
        .cfg_cg_override  (cfg_cg_override),
        .cfg_t3324_ticks  (cfg_t3324_ticks),
        .cfg_t3412_ticks  (cfg_t3412_ticks),
        .cfg_edrx_ticks   (cfg_edrx_ticks),
        .pmu_bb_pwr_en    (pmu_bb_pwr_en),
        .pmu_bb_iso_en    (pmu_bb_iso_en),
        .pmu_bb_ret_en    (pmu_bb_ret_en),
        .pmu_bb_rst_n     (pmu_bb_rst_n),
        .pmu_rf_en        (pmu_rf_en),
        .pmu_rx_en        (pmu_rx_en),
        .pmu_tx_en        (pmu_tx_en),
        .cg_en_dfe        (cg_en_dfe),
        .cg_en_sync       (cg_en_sync),
        .cg_en_fft        (cg_en_fft),
        .cg_en_fec        (cg_en_fec),
        .cg_en_tx         (cg_en_tx),
        .pmu_state        (pmu_state),
        .pmu_wake_irq     (pmu_wake_irq)
    );

    // =========================================================================
    // 2. Fine-Grained Integrated Clock Gating (PDK-Mapped ICG Cells)
    // =========================================================================
    wire clk_dfe_g, clk_sync_g, clk_fft_g, clk_fec_g, clk_tx_g;

    icg_cell u_icg_dfe  (.clk_in(clk_bb), .en(cg_en_dfe  | cfg_loopback_en), .test_en(dft_scan_en_i), .clk_out(clk_dfe_g));
    icg_cell u_icg_sync (.clk_in(clk_bb), .en(cg_en_sync | cfg_sync_en),     .test_en(dft_scan_en_i), .clk_out(clk_sync_g));
    icg_cell u_icg_fft  (.clk_in(clk_bb), .en(cg_en_fft  | cfg_loopback_en), .test_en(dft_scan_en_i), .clk_out(clk_fft_g));
    icg_cell u_icg_fec  (.clk_in(clk_bb), .en(cg_en_fec  | cfg_loopback_en), .test_en(dft_scan_en_i), .clk_out(clk_fec_g));
    icg_cell u_icg_tx   (.clk_in(clk_bb), .en(cg_en_tx   | cfg_loopback_en), .test_en(dft_scan_en_i), .clk_out(clk_tx_g));

    // Synchronize PMU wake pulse from clk_aon to clk_bb
    reg [2:0] pmu_wake_sync;
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n)
            pmu_wake_sync <= 3'b000;
        else
            pmu_wake_sync <= {pmu_wake_sync[1:0], pmu_wake_irq};
    end
    wire evt_pmu_wake_bb = (pmu_wake_sync[2:1] == 2'b01);

    // =========================================================================
    // 3. SPI Slave Interface, CSR Register File & TX/RX FIFOs
    // =========================================================================
    lte_spi_regfile u_spi_regfile (
        .clk_bb          (clk_bb),
        .rst_n           (rst_n),
        .spi_sclk        (spi_sclk),
        .spi_cs_n        (spi_cs_n),
        .spi_mosi        (spi_mosi),
        .spi_miso        (spi_miso),
        .wb_cyc_i        (wb_cyc_i),
        .wb_stb_i        (wb_stb_i),
        .wb_we_i         (wb_we_i),
        .wb_sel_i        (wb_sel_i),
        .wb_adr_i        (wb_adr_i),
        .wb_dat_i        (wb_dat_i),
        .wb_dat_o        (wb_dat_o),
        .wb_ack_o        (wb_ack_o),
        .cfg_soft_rst    (cfg_soft_rst),
        .cfg_tx_start    (cfg_tx_start),
        .cfg_rx_en       (cfg_rx_en),
        .cfg_sync_en     (cfg_sync_en),
        .cfg_loopback_en (cfg_loopback_en),
        .cfg_mod_order   (cfg_mod_order),
        .cfg_crc24_sel   (cfg_crc24_sel),
        .cfg_ltem_mode   (cfg_ltem_mode),
        .cfg_d2d_mode    (cfg_d2d_mode),
        .cfg_rf_band_sel (rf_band_sel),
        .cfg_rf_ant_sw   (rf_ant_sw),
        .cfg_enter_psm   (cfg_enter_psm),
        .cfg_enter_edrx  (cfg_enter_edrx),
        .cfg_force_active(cfg_force_active),
        .cfg_cg_override (cfg_cg_override),
        .cfg_t3324_ticks (cfg_t3324_ticks),
        .cfg_t3412_ticks (cfg_t3412_ticks),
        .cfg_edrx_ticks  (cfg_edrx_ticks),
        .cfg_cell_id     (cfg_cell_id),
        .cfg_scram_seed  (cfg_scram_seed),
        .cfg_dcoc_en     (cfg_dcoc_en),
        .cfg_dcoc_shift  (cfg_dcoc_shift),
        .cfg_agc_en      (cfg_agc_en),
        .cfg_agc_target  (cfg_agc_target),
        .cfg_sync_thresh (cfg_sync_thresh),
        .cfg_tx_len      (cfg_tx_len),
        .st_pmu_state    (pmu_state),
        .st_sync_locked  (sync_locked),
        .st_tx_busy      (tx_busy),
        .st_rx_valid     (rx_pkt_valid),
        .st_crc_ok       (rx_crc_ok),
        .st_fft_busy     (fft_busy),
        .st_rssi         (dfe_rssi),
        .st_rf_gain      (rf_gain_ctrl),
        .st_sync_metric  (sync_metric),
        .st_sync_cfo     (sync_cfo),
        .evt_sync_lock   (sync_pulse),
        .evt_rx_pkt      (rx_pkt_done_pulse),
        .evt_tx_done     (tx_done_pulse),
        .evt_pmu_wake    (evt_pmu_wake_bb),
        .evt_crc_err     (rx_crc_err_pulse),
        .irq_n           (irq_n),
        .tx_fifo_pop     (tx_fifo_pop),
        .tx_fifo_rdata   (tx_fifo_rdata),
        .tx_fifo_empty   (tx_fifo_empty),
        .rx_fifo_push    (rx_fifo_push),
        .rx_fifo_wdata   (rx_fifo_wdata),
        .rx_fifo_full    (rx_fifo_full)
    );

    // =========================================================================
    // 4. Digital Front-End (Zero-IF DCOC, RSSI & RF AGC) + Internal Loopback Mux
    // =========================================================================
    wire               rx_mux_valid = cfg_loopback_en ? iq_tx_valid : iq_rx_valid;
    wire signed [9:0]  rx_mux_i     = cfg_loopback_en ? iq_tx_i     : iq_rx_i;
    wire signed [9:0]  rx_mux_q     = cfg_loopback_en ? iq_tx_q     : iq_rx_q;

    lte_dfe_dcoc #(
        .IQ_WIDTH(10)
    ) u_dfe_dcoc (
        .clk           (clk_dfe_g),
        .rst_n         (bb_rst_n),
        .cfg_dcoc_en   (cfg_dcoc_en & ~cfg_loopback_en),
        .cfg_dcoc_shift(cfg_dcoc_shift),
        .cfg_agc_en    (cfg_agc_en & ~cfg_loopback_en),
        .cfg_agc_target(cfg_agc_target),
        .rx_valid_in   (rx_mux_valid),
        .rx_i_in       (rx_mux_i),
        .rx_q_in       (rx_mux_q),
        .rx_valid_out  (dfe_valid),
        .rx_i_out      (dfe_i),
        .rx_q_out      (dfe_q),
        .rssi_out      (dfe_rssi),
        .rf_gain_ctrl  (rf_gain_ctrl)
    );

    // =========================================================================
    // 5. 3GPP TS 36.211 NPSS Synchronizer
    // =========================================================================
    lte_npss_sync u_npss_sync (
        .clk           (clk_sync_g),
        .rst_n         (bb_rst_n),
        .sync_en       (cfg_sync_en),
        .sync_clear    (cfg_soft_rst),
        .cfg_threshold (cfg_sync_thresh),
        .rx_valid      (dfe_valid),
        .rx_i          (dfe_i),
        .rx_q          (dfe_q),
        .sync_locked   (sync_locked),
        .sync_pulse    (sync_pulse),
        .peak_metric   (sync_metric),
        .cfo_est       (sync_cfo)
    );

    // =========================================================================
    // 6. Shared 128-Point Radix-2 FFT / IFFT Engine + Normal CP
    // =========================================================================
    reg               fft_start;
    reg               fft_inv_mode;
    reg               fft_cp_en;
    reg  [2:0]        fft_sym_idx;
    reg               fft_in_valid;
    reg  signed [15:0] fft_in_re;
    reg  signed [15:0] fft_in_im;
    wire              fft_in_ready;
    wire              fft_out_valid;
    wire [6:0]        fft_out_idx;
    wire signed [15:0] fft_out_re;
    wire signed [15:0] fft_out_im;
    wire              fft_done;

    lte_fft128 u_fft128 (
        .clk         (clk_fft_g),
        .rst_n       (bb_rst_n),
        .start       (fft_start),
        .inv_mode    (fft_inv_mode),
        .cp_enable   (fft_cp_en),
        .sym_in_slot (fft_sym_idx),
        .in_valid    (fft_in_valid),
        .in_re       (fft_in_re),
        .in_im       (fft_in_im),
        .in_ready    (fft_in_ready),
        .out_valid   (fft_out_valid),
        .out_idx     (fft_out_idx),
        .out_re      (fft_out_re),
        .out_im      (fft_out_im),
        .busy        (fft_busy),
        .done        (fft_done)
    );

    // =========================================================================
    // 7. 3GPP Channel Coding & Modulation Engines (CRC, TBCC/Viterbi, Gold, Mod)
    // =========================================================================
    reg         tx_crc_init, tx_crc_en, tx_crc_bit;
    wire [23:0] tx_crc_val;
    wire        tx_crc_zero_unused;

    lte_crc u_tx_crc (
        .clk       (clk_tx_g),
        .rst_n     (bb_rst_n),
        .init      (tx_crc_init),
        .crc24_sel (cfg_crc24_sel),
        .bit_valid (tx_crc_en),
        .bit_in    (tx_crc_bit),
        .crc_out   (tx_crc_val),
        .crc_zero  (tx_crc_zero_unused)
    );

    reg         rx_crc_init, rx_crc_en, rx_crc_bit;
    wire [23:0] rx_crc_val_unused;
    wire        rx_crc_zero;

    lte_crc u_rx_crc (
        .clk       (clk_fec_g),
        .rst_n     (bb_rst_n),
        .init      (rx_crc_init),
        .crc24_sel (cfg_crc24_sel),
        .bit_valid (rx_crc_en),
        .bit_in    (rx_crc_bit),
        .crc_out   (rx_crc_val_unused),
        .crc_zero  (rx_crc_zero)
    );

    reg         scram_load, scram_step, scram_in;
    wire        scram_ready, scram_c_bit, scram_out;

    // In Off-Grid D2D Sidelink mode (no eNodeB/SIM), use deterministic D2D seed 0x5A5A_0000 ^ seed
    wire [30:0] active_scram_seed = cfg_d2d_mode
                                  ? (31'h2A5A_0000 ^ cfg_scram_seed)
                                  : (cfg_scram_seed ^ {22'd0, cfg_cell_id});

    lte_gold_scrambler u_gold_scrambler (
        .clk       (clk_fec_g),
        .rst_n     (bb_rst_n),
        .seed_load (scram_load),
        .c_init    (active_scram_seed),
        .step_en   (scram_step),
        .bit_in    (scram_in),
        .ready     (scram_ready),
        .c_bit     (scram_c_bit),
        .bit_out   (scram_out)
    );

    reg               enc_init, enc_in_valid, enc_in_bit;
    wire              enc_out_valid;
    wire [2:0]        enc_out_bits;
    reg               dec_init, dec_in_valid, dec_flush;
    reg  signed [3:0] dec_llr0, dec_llr1, dec_llr2;
    wire              dec_ready, dec_out_valid, dec_out_bit;

    lte_fec_codec #(
        .TB_DEPTH(16)
    ) u_fec_codec (
        .clk            (clk_fec_g),
        .rst_n          (bb_rst_n),
        .enc_init       (enc_init),
        .enc_init_state (6'd0),
        .enc_in_valid   (enc_in_valid),
        .enc_in_bit     (enc_in_bit),
        .enc_out_valid  (enc_out_valid),
        .enc_out_bits   (enc_out_bits),
        .dec_init       (dec_init),
        .dec_in_valid   (dec_in_valid),
        .dec_llr0       (dec_llr0),
        .dec_llr1       (dec_llr1),
        .dec_llr2       (dec_llr2),
        .dec_flush      (dec_flush),
        .dec_ready      (dec_ready),
        .dec_out_valid  (dec_out_valid),
        .dec_out_bit    (dec_out_bit)
    );

    reg               mod_sym_reset;
    reg               mod_tx_valid;
    reg  [3:0]        mod_tx_bits;
    wire              mod_tx_out_valid;
    wire signed [15:0] mod_tx_i, mod_tx_q;
    reg               mod_rx_valid;
    reg  signed [15:0] mod_rx_i, mod_rx_q;
    wire              mod_rx_out_valid;
    wire signed [3:0] mod_llr0, mod_llr1, mod_llr2, mod_llr3;

    lte_tx_mod u_tx_mod (
        .clk          (clk_fec_g),
        .rst_n        (bb_rst_n),
        .mod_order    (cfg_mod_order),
        .sym_reset    (mod_sym_reset),
        .tx_valid_in  (mod_tx_valid),
        .tx_bits_in   (mod_tx_bits),
        .tx_valid_out (mod_tx_out_valid),
        .tx_i_out     (mod_tx_i),
        .tx_q_out     (mod_tx_q),
        .rx_valid_in  (mod_rx_valid),
        .rx_i_in      (mod_rx_i),
        .rx_q_in      (mod_rx_q),
        .rx_valid_out (mod_rx_out_valid),
        .rx_llr0      (mod_llr0),
        .rx_llr1      (mod_llr1),
        .rx_llr2      (mod_llr2),
        .rx_llr3      (mod_llr3)
    );

    // =========================================================================
    // 8. Baseband Burst Sequencer (TX Encode->Mod->IFFT & RX FFT->Demap->Decode)
    // =========================================================================
    // Active subcarrier mask inside 128-pt FFT @ 1.92 MSPS:
    //   NB-IoT (1 PRB = 12 SC): bins 1..6 & 122..127 (180 kHz)
    //   LTE-M  (6 PRB = 72 SC): bins 1..36 & 92..127 (1.08 MHz occupied / 1.4 MHz ch)
    wire is_nbiot_sc = ((fft_out_idx >= 7'd1) && (fft_out_idx <= 7'd6)) ||
                       (fft_out_idx >= 7'd122);
    wire is_ltem_sc  = ((fft_out_idx >= 7'd1) && (fft_out_idx <= 7'd36)) ||
                       (fft_out_idx >= 7'd92);
    wire is_active_sc = cfg_ltem_mode ? is_ltem_sc : is_nbiot_sc;

    localparam [2:0] SEQ_IDLE       = 3'd0;
    localparam [2:0] SEQ_TX_INIT    = 3'd1;
    localparam [2:0] SEQ_TX_ENCODE  = 3'd2;
    localparam [2:0] SEQ_TX_LOAD    = 3'd3;
    localparam [2:0] SEQ_TX_IFFT    = 3'd4;
    localparam [2:0] SEQ_RX_FFT     = 3'd5;
    localparam [2:0] SEQ_RX_VITERBI = 3'd6;

    reg [2:0]  seq_state;
    reg [6:0]  tx_byte_rem;
    reg [2:0]  tx_bit_idx;
    reg [7:0]  tx_cur_byte;
    reg [6:0]  tx_sc_cnt;
    reg [5:0]  tx_enc_cnt;
    reg [7:0]  tx_cbit_idx;
    reg [143:0] tx_code_bits;
    reg        tx_enc_wait;
    reg [7:0]  rx_byte_acc;
    reg [2:0]  rx_bit_idx;
    reg [5:0]  rx_dec_bits;
    reg [7:0]  rx_llr_wr;
    reg [5:0]  rx_vit_k;
    reg        rx_vit_wait;
    reg signed [3:0] rx_llr_mem [0:143];

    // Active-bin check for TX loading index `tx_sc_cnt` (matches RX `is_active_sc`)
    wire tx_bin_nbiot  = ((tx_sc_cnt >= 7'd1) && (tx_sc_cnt <= 7'd6)) || (tx_sc_cnt >= 7'd122);
    wire tx_bin_ltem   = ((tx_sc_cnt >= 7'd1) && (tx_sc_cnt <= 7'd36)) || (tx_sc_cnt >= 7'd92);
    wire tx_bin_active = cfg_ltem_mode ? tx_bin_ltem : tx_bin_nbiot;

    // Saturated 16x scaling of RX FFT active bins into soft QPSK LLR demapper
    wire signed [15:0] rx_fft_sat_re = (fft_out_re > 16'sd1023)  ?  16'sd16383 :
                                       (fft_out_re < -16'sd1024) ? -16'sd16384 :
                                       {fft_out_re[11:0], 4'd0};
    wire signed [15:0] rx_fft_sat_im = (fft_out_im > 16'sd1023)  ?  16'sd16383 :
                                       (fft_out_im < -16'sd1024) ? -16'sd16384 :
                                       {fft_out_im[11:0], 4'd0};

    // Viterbi triplet read wires (explicit continuous assigns -> 0 lint warnings)
    wire [7:0] rx_vit_base = {rx_vit_k, 1'b0} + {2'd0, rx_vit_k}; // 3 * rx_vit_k
    wire signed [3:0] vit_llr0_rd = rx_llr_mem[rx_vit_base];
    wire signed [3:0] vit_llr1_rd = rx_llr_mem[rx_vit_base + 8'd1];
    wire signed [3:0] vit_llr2_rd = rx_llr_mem[rx_vit_base + 8'd2];

    // 1.92 MSPS TX strobe divider (15.36 MHz / 8 = 1.92 MSPS)
    reg [2:0]  sample_div;
    integer    li;

    always @(posedge clk_bb or negedge bb_rst_n) begin
        if (!bb_rst_n) begin
            seq_state         <= SEQ_IDLE;
            tx_busy           <= 1'b0;
            tx_done_pulse     <= 1'b0;
            rx_pkt_valid      <= 1'b0;
            rx_pkt_done_pulse <= 1'b0;
            rx_crc_ok         <= 1'b0;
            rx_crc_err_pulse  <= 1'b0;
            tx_fifo_pop       <= 1'b0;
            rx_fifo_push      <= 1'b0;
            rx_fifo_wdata     <= 8'd0;
            fft_start         <= 1'b0;
            fft_inv_mode      <= 1'b0;
            fft_cp_en         <= 1'b1;
            fft_sym_idx       <= 3'd0;
            fft_in_valid      <= 1'b0;
            fft_in_re         <= 16'sd0;
            fft_in_im         <= 16'sd0;
            tx_crc_init       <= 1'b0;
            tx_crc_en         <= 1'b0;
            tx_crc_bit        <= 1'b0;
            rx_crc_init       <= 1'b0;
            rx_crc_en         <= 1'b0;
            rx_crc_bit        <= 1'b0;
            scram_load        <= 1'b0;
            scram_step        <= 1'b0;
            scram_in          <= 1'b0;
            enc_init          <= 1'b0;
            enc_in_valid      <= 1'b0;
            enc_in_bit        <= 1'b0;
            dec_init          <= 1'b0;
            dec_in_valid      <= 1'b0;
            dec_flush         <= 1'b0;
            dec_llr0          <= 4'sd0;
            dec_llr1          <= 4'sd0;
            dec_llr2          <= 4'sd0;
            mod_sym_reset     <= 1'b0;
            mod_tx_valid      <= 1'b0;
            mod_tx_bits       <= 4'd0;
            mod_rx_valid      <= 1'b0;
            mod_rx_i          <= 16'sd0;
            mod_rx_q          <= 16'sd0;
            iq_tx_valid       <= 1'b0;
            iq_tx_i           <= 10'sd0;
            iq_tx_q           <= 10'sd0;
            tx_byte_rem       <= 7'd0;
            tx_bit_idx        <= 3'd0;
            tx_cur_byte       <= 8'd0;
            tx_sc_cnt         <= 7'd0;
            tx_enc_cnt        <= 6'd0;
            tx_cbit_idx       <= 8'd0;
            tx_code_bits      <= 144'd0;
            tx_enc_wait       <= 1'b0;
            rx_byte_acc       <= 8'd0;
            rx_bit_idx        <= 3'd0;
            rx_dec_bits       <= 6'd0;
            rx_llr_wr         <= 8'd0;
            rx_vit_k          <= 6'd0;
            rx_vit_wait       <= 1'b0;
            sample_div        <= 3'd0;
            for (li = 0; li < 144; li = li + 1)
                rx_llr_mem[li] <= 4'sd0;
        end else begin
            // Default pulse deassertions
            tx_done_pulse     <= 1'b0;
            rx_pkt_done_pulse <= 1'b0;
            rx_crc_err_pulse  <= 1'b0;
            tx_fifo_pop       <= 1'b0;
            rx_fifo_push      <= 1'b0;
            fft_start         <= 1'b0;
            fft_in_valid      <= 1'b0;
            tx_crc_init       <= 1'b0;
            tx_crc_en         <= 1'b0;
            rx_crc_init       <= 1'b0;
            rx_crc_en         <= 1'b0;
            scram_load        <= 1'b0;
            scram_step        <= 1'b0;
            enc_init          <= 1'b0;
            enc_in_valid      <= 1'b0;
            dec_init          <= 1'b0;
            dec_in_valid      <= 1'b0;
            dec_flush         <= 1'b0;
            mod_sym_reset     <= 1'b0;
            mod_tx_valid      <= 1'b0;
            mod_rx_valid      <= 1'b0;
            iq_tx_valid       <= 1'b0;

            sample_div <= sample_div + 3'd1;

            // Collect first 32 Viterbi decoded payload bits into 4 exact bytes -> RX FIFO
            if (dec_out_valid && (rx_dec_bits < 6'd32)) begin
                rx_crc_en   <= 1'b1;
                rx_crc_bit  <= dec_out_bit;
                rx_dec_bits <= rx_dec_bits + 6'd1;
                rx_byte_acc <= {rx_byte_acc[6:0], dec_out_bit};
                if (rx_bit_idx == 3'd7) begin
                    rx_bit_idx    <= 3'd0;
                    rx_fifo_push  <= 1'b1;
                    rx_fifo_wdata <= {rx_byte_acc[6:0], dec_out_bit};
                    rx_pkt_valid  <= 1'b1;
                end else begin
                    rx_bit_idx <= rx_bit_idx + 3'd1;
                end
            end

            // Store descrambled soft QPSK LLRs from active FFT subcarriers into LLR buffer
            if (mod_rx_out_valid && (rx_llr_wr <= 8'd142)) begin
                rx_llr_mem[rx_llr_wr]        <= scram_c_bit ? -mod_llr0 : mod_llr0;
                rx_llr_mem[rx_llr_wr + 8'd1] <= scram_c_bit ? -mod_llr1 : mod_llr1;
                rx_llr_wr                    <= rx_llr_wr + 8'd2;
                scram_step                   <= 1'b1;
            end

            case (seq_state)
                SEQ_IDLE: begin
                    tx_busy <= 1'b0;
                    if (cfg_tx_start && !tx_fifo_empty) begin
                        tx_busy       <= 1'b1;
                        tx_byte_rem   <= cfg_tx_len;
                        tx_bit_idx    <= 3'd0;
                        tx_sc_cnt     <= 7'd0;
                        tx_enc_cnt    <= 6'd0;
                        tx_cbit_idx   <= 8'd0;
                        tx_enc_wait   <= 1'b0;
                        tx_crc_init   <= 1'b1;
                        enc_init      <= 1'b1;
                        scram_load    <= 1'b1;
                        mod_sym_reset <= 1'b1;
                        fft_start     <= 1'b1;
                        fft_inv_mode  <= 1'b1;
                        fft_cp_en     <= 1'b1;
                        seq_state     <= SEQ_TX_INIT;
                    end else if (cfg_rx_en && (sync_locked || cfg_loopback_en || cfg_d2d_mode)) begin
                        fft_start     <= 1'b1;
                        fft_inv_mode  <= 1'b0;
                        fft_cp_en     <= 1'b1;
                        rx_crc_init   <= 1'b1;
                        dec_init      <= 1'b1;
                        scram_load    <= 1'b1;
                        mod_sym_reset <= 1'b1;
                        rx_bit_idx    <= 3'd0;
                        rx_dec_bits   <= 6'd0;
                        rx_llr_wr     <= 8'd0;
                        rx_vit_k      <= 6'd0;
                        rx_vit_wait   <= 1'b0;
                        seq_state     <= SEQ_RX_FFT;
                    end
                end

                // Wait for Gold scrambler Nc=1600 fast-forward & pop first byte
                // Guard with !scram_load because scram_ready remains high on the load cycle
                SEQ_TX_INIT: begin
                    if (scram_ready && !scram_load) begin
                        tx_cur_byte <= tx_fifo_rdata;
                        tx_fifo_pop <= 1'b1;
                        tx_enc_cnt  <= 6'd0;
                        tx_enc_wait <= 1'b0;
                        seq_state   <= SEQ_TX_ENCODE;
                    end
                end

                // Encode 32 payload bits (4 bytes) + 16 zero flush bits -> 144 TBCC coded bits
                SEQ_TX_ENCODE: begin
                    if (!tx_enc_wait) begin
                        enc_in_valid <= 1'b1;
                        if (tx_byte_rem > 7'd0 && tx_enc_cnt < 6'd32) begin
                            tx_crc_en   <= 1'b1;
                            tx_crc_bit  <= tx_cur_byte[7];
                            enc_in_bit  <= tx_cur_byte[7];
                            tx_cur_byte <= {tx_cur_byte[6:0], 1'b0};
                            if (tx_bit_idx == 3'd7) begin
                                tx_bit_idx  <= 3'd0;
                                tx_byte_rem <= tx_byte_rem - 7'd1;
                                if ((tx_byte_rem > 7'd1) && !tx_fifo_empty) begin
                                    tx_cur_byte <= tx_fifo_rdata;
                                    tx_fifo_pop <= 1'b1;
                                end
                            end else begin
                                tx_bit_idx <= tx_bit_idx + 3'd1;
                            end
                        end else begin
                            enc_in_bit <= 1'b0; // Zero tail/flush bits for K=7 TBCC
                        end
                        tx_enc_wait <= 1'b1;
                    end else if (enc_out_valid) begin
                        tx_code_bits[tx_cbit_idx]        <= enc_out_bits[2];
                        tx_code_bits[tx_cbit_idx + 8'd1] <= enc_out_bits[1];
                        tx_code_bits[tx_cbit_idx + 8'd2] <= enc_out_bits[0];
                        tx_cbit_idx <= tx_cbit_idx + 8'd3;
                        tx_enc_wait <= 1'b0;
                        if (tx_enc_cnt == 6'd47) begin
                            tx_sc_cnt   <= 7'd0;
                            tx_cbit_idx <= 8'd0;
                            seq_state   <= SEQ_TX_LOAD;
                        end else begin
                            tx_enc_cnt <= tx_enc_cnt + 6'd1;
                        end
                    end
                end

                // Map 144 Gold-scrambled TBCC bits onto 72 active LTE-M (or 12 NB-IoT) QPSK subcarriers
                SEQ_TX_LOAD: begin
                    if (fft_in_ready) begin
                        fft_in_valid <= 1'b1;
                        if (tx_bin_active) begin
                            fft_in_re   <= (tx_code_bits[tx_cbit_idx] ^ scram_c_bit)        ? -16'sd11585 : 16'sd11585;
                            fft_in_im   <= (tx_code_bits[tx_cbit_idx + 8'd1] ^ scram_c_bit) ? -16'sd11585 : 16'sd11585;
                            scram_step  <= 1'b1;
                            tx_cbit_idx <= tx_cbit_idx + 8'd2;
                        end else begin
                            fft_in_re   <= 16'sd0;
                            fft_in_im   <= 16'sd0;
                        end

                        if (tx_sc_cnt == 7'd127) begin
                            seq_state <= SEQ_TX_IFFT;
                        end else begin
                            tx_sc_cnt <= tx_sc_cnt + 7'd1;
                        end
                    end
                end

                // Wait for IFFT compute and stream time-domain I/Q (+CP) to 10-bit DAC
                // NB-IoT (12 SC): slice [10:1]; LTE-M (72 SC): slice [11:2] for zero DAC clipping!
                SEQ_TX_IFFT: begin
                    if (fft_out_valid) begin
                        iq_tx_valid <= 1'b1;
                        if (cfg_ltem_mode) begin
                            if (fft_out_re > 16'sd2044)
                                iq_tx_i <= 10'sd511;
                            else if (fft_out_re < -16'sd2048)
                                iq_tx_i <= -10'sd512;
                            else
                                iq_tx_i <= fft_out_re[11:2];

                            if (fft_out_im > 16'sd2044)
                                iq_tx_q <= 10'sd511;
                            else if (fft_out_im < -16'sd2048)
                                iq_tx_q <= -10'sd512;
                            else
                                iq_tx_q <= fft_out_im[11:2];
                        end else begin
                            if (fft_out_re > 16'sd1022)
                                iq_tx_i <= 10'sd511;
                            else if (fft_out_re < -16'sd1024)
                                iq_tx_i <= -10'sd512;
                            else
                                iq_tx_i <= fft_out_re[10:1];

                            if (fft_out_im > 16'sd1022)
                                iq_tx_q <= 10'sd511;
                            else if (fft_out_im < -16'sd1024)
                                iq_tx_q <= -10'sd512;
                            else
                                iq_tx_q <= fft_out_im[10:1];
                        end
                    end
                    if (fft_done) begin
                        fft_sym_idx   <= (fft_sym_idx == 3'd6) ? 3'd0 : (fft_sym_idx + 3'd1);
                        tx_done_pulse <= 1'b1;
                        tx_busy       <= 1'b0;
                        seq_state     <= SEQ_IDLE;
                    end
                end

                // RX OFDM Symbol Capture -> 128-pt FFT -> Extract Active Subcarriers -> Soft LLR Buffer
                SEQ_RX_FFT: begin
                    if (dfe_valid && fft_in_ready) begin
                        fft_in_valid <= 1'b1;
                        fft_in_re    <= dfe_i;
                        fft_in_im    <= dfe_q;
                    end

                    if (fft_out_valid && is_active_sc) begin
                        mod_rx_valid <= 1'b1;
                        mod_rx_i     <= rx_fft_sat_re;
                        mod_rx_q     <= rx_fft_sat_im;
                    end

                    if (fft_done) begin
                        rx_vit_k    <= 6'd0;
                        rx_vit_wait <= 1'b0;
                        seq_state   <= SEQ_RX_VITERBI;
                    end
                end

                // Run 64-State K=7 Viterbi Decoder over all 48 buffered soft-LLR triplets -> 4 exact RX bytes
                SEQ_RX_VITERBI: begin
                    if (!rx_vit_wait) begin
                        if (dec_ready) begin
                            if (rx_vit_k < 6'd48) begin
                                dec_in_valid <= 1'b1;
                                dec_llr0     <= vit_llr0_rd;
                                dec_llr1     <= vit_llr1_rd;
                                dec_llr2     <= vit_llr2_rd;
                                rx_vit_k     <= rx_vit_k + 6'd1;
                                rx_vit_wait  <= 1'b1;
                            end else begin
                                dec_flush         <= 1'b1;
                                rx_crc_ok         <= rx_crc_zero;
                                rx_pkt_done_pulse <= 1'b1;
                                fft_sym_idx       <= (fft_sym_idx == 3'd6) ? 3'd0 : (fft_sym_idx + 3'd1);
                                seq_state         <= SEQ_IDLE;
                            end
                        end
                    end else begin
                        // Wait 1 cycle for dec_ready to drop while ACS starts
                        rx_vit_wait <= 1'b0;
                    end
                end

                default: seq_state <= SEQ_IDLE;
            endcase
        end
    end

endmodule
