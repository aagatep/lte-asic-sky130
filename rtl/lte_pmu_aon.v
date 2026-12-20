// =============================================================================
// Module:  lte_pmu_aon
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Domain:  PD_AON (Always-On, 32.768 kHz RTC clock)
// Description:
//   Implements 3GPP Power Saving Mode (PSM, T3324 Active / T3412 Sleep timers)
//   and Extended Discontinuous Reception (eDRX) power state machine, power
//   switch & isolation sequencing for PD_BB, and per-accelerator clock-gate
//   enables.
// =============================================================================
`timescale 1ns/1ps

module lte_pmu_aon #(
    parameter TICK_DIV_BITS = 10  // 2^10 = 1024 clocks of 32.768 kHz = 31.25 ms
)(
    input  wire        clk_aon,
    input  wire        rst_n,

    // Wake / Request inputs (synchronized inside AON domain)
    input  wire        wake_in,
    input  wire        host_tx_req,
    input  wire        host_rx_req,
    input  wire        sync_locked,
    input  wire        tx_done,
    input  wire        rx_done,

    // Configuration registers (from AON shadow registers)
    input  wire        cfg_enter_psm,
    input  wire        cfg_enter_edrx,
    input  wire        cfg_force_active,
    input  wire [4:0]  cfg_cg_override,  // [0]dfe [1]sync [2]fft [3]fec [4]tx
    input  wire [15:0] cfg_t3324_ticks,  // Active timer
    input  wire [15:0] cfg_t3412_ticks,  // PSM sleep timer
    input  wire [15:0] cfg_edrx_ticks,   // eDRX paging sleep timer

    // Power-domain & RF control outputs
    output reg         pmu_bb_pwr_en,    // Power header switch for PD_BB
    output reg         pmu_bb_iso_en,    // Clamp PD_BB outputs when powered off
    output reg         pmu_bb_ret_en,    // Retention flop enable
    output reg         pmu_bb_rst_n,     // Local reset for PD_BB after power-up
    output reg         pmu_rf_en,        // External RFIC / TCXO enable
    output reg         pmu_rx_en,        // RF LNA / RX path enable
    output reg         pmu_tx_en,        // RF PA / TX path enable

    // Fine-grained ICG clock enables for PD_BB accelerators
    output reg         cg_en_dfe,
    output reg         cg_en_sync,
    output reg         cg_en_fft,
    output reg         cg_en_fec,
    output reg         cg_en_tx,

    // Status & IRQ
    output reg  [2:0]  pmu_state,
    output reg         pmu_wake_irq
);

    // PMU States
    localparam [2:0] ST_PSM_SLEEP   = 3'd0;
    localparam [2:0] ST_EDRX_SLEEP  = 3'd1;
    localparam [2:0] ST_PWR_UP_SEQ  = 3'd2;
    localparam [2:0] ST_RF_SETTLE   = 3'd3;
    localparam [2:0] ST_RX_SYNC     = 3'd4;
    localparam [2:0] ST_ACTIVE_RX   = 3'd5;
    localparam [2:0] ST_ACTIVE_TX   = 3'd6;
    localparam [2:0] ST_PWR_DN_SEQ  = 3'd7;

    // Synchronize asynchronous wake/status signals into clk_aon
    reg [1:0] wake_sync_r;
    reg [1:0] tx_req_sync_r;
    reg [1:0] rx_req_sync_r;
    reg [1:0] lock_sync_r;

    always @(posedge clk_aon or negedge rst_n) begin
        if (!rst_n) begin
            wake_sync_r   <= 2'b00;
            tx_req_sync_r <= 2'b00;
            rx_req_sync_r <= 2'b00;
            lock_sync_r   <= 2'b00;
        end else begin
            wake_sync_r   <= {wake_sync_r[0], wake_in};
            tx_req_sync_r <= {tx_req_sync_r[0], host_tx_req};
            rx_req_sync_r <= {rx_req_sync_r[0], host_rx_req};
            lock_sync_r   <= {lock_sync_r[0], sync_locked};
        end
    end

    wire wake_s   = wake_sync_r[1];
    wire tx_req_s = tx_req_sync_r[1];
    wire rx_req_s = rx_req_sync_r[1];
    wire lock_s   = lock_sync_r[1];

    // Prescaler generating 31.25 ms ticks from 32.768 kHz RTC
    reg [TICK_DIV_BITS-1:0] prescaler;
    wire tick_pulse = (prescaler == {TICK_DIV_BITS{1'b1}});

    // State & sequence timers
    reg [15:0] state_timer;
    reg [3:0]  seq_cnt;
    reg        go_tx_after_wake;

    always @(posedge clk_aon or negedge rst_n) begin
        if (!rst_n) begin
            prescaler        <= {TICK_DIV_BITS{1'b0}};
            state_timer      <= 16'd0;
            seq_cnt          <= 4'd0;
            go_tx_after_wake <= 1'b0;
            pmu_state        <= ST_PWR_UP_SEQ;
            pmu_wake_irq     <= 1'b0;
            pmu_bb_pwr_en    <= 1'b1;
            pmu_bb_iso_en    <= 1'b1;
            pmu_bb_ret_en    <= 1'b0;
            pmu_bb_rst_n     <= 1'b0;
            pmu_rf_en        <= 1'b0;
            pmu_rx_en        <= 1'b0;
            pmu_tx_en        <= 1'b0;
        end else begin
            prescaler    <= prescaler + 1'b1;
            pmu_wake_irq <= 1'b0;

            case (pmu_state)
                // ---------------------------------------------------------
                // PSM Deep Sleep: PD_BB power-gated, isolation clamped
                // ---------------------------------------------------------
                ST_PSM_SLEEP: begin
                    pmu_bb_pwr_en <= 1'b0;
                    pmu_bb_iso_en <= 1'b1;
                    pmu_bb_ret_en <= 1'b1;
                    pmu_bb_rst_n  <= 1'b0;
                    pmu_rf_en     <= 1'b0;
                    pmu_rx_en     <= 1'b0;
                    pmu_tx_en     <= 1'b0;

                    if (wake_s || cfg_force_active || tx_req_s || rx_req_s) begin
                        go_tx_after_wake <= tx_req_s;
                        seq_cnt          <= 4'd0;
                        state_timer      <= 16'd0;
                        pmu_wake_irq     <= 1'b1;
                        pmu_state        <= ST_PWR_UP_SEQ;
                    end else if (tick_pulse) begin
                        if (state_timer >= cfg_t3412_ticks) begin
                            // T3412 Tracking Area Update (TAU) wake-up
                            go_tx_after_wake <= 1'b0;
                            seq_cnt          <= 4'd0;
                            state_timer      <= 16'd0;
                            pmu_wake_irq     <= 1'b1;
                            pmu_state        <= ST_PWR_UP_SEQ;
                        end else begin
                            state_timer <= state_timer + 16'd1;
                        end
                    end
                end

                // ---------------------------------------------------------
                // eDRX Sleep: PD_BB retained & clock-gated, RF off
                // ---------------------------------------------------------
                ST_EDRX_SLEEP: begin
                    pmu_bb_pwr_en <= 1'b1;
                    pmu_bb_iso_en <= 1'b0;
                    pmu_bb_ret_en <= 1'b1;
                    pmu_bb_rst_n  <= 1'b1;
                    pmu_rf_en     <= 1'b0;
                    pmu_rx_en     <= 1'b0;
                    pmu_tx_en     <= 1'b0;

                    if (wake_s || cfg_force_active || tx_req_s || rx_req_s) begin
                        go_tx_after_wake <= tx_req_s;
                        seq_cnt          <= 4'd0;
                        state_timer      <= 16'd0;
                        pmu_wake_irq     <= 1'b1;
                        pmu_state        <= ST_RF_SETTLE;
                    end else if (tick_pulse) begin
                        if (state_timer >= cfg_edrx_ticks) begin
                            go_tx_after_wake <= 1'b0;
                            seq_cnt          <= 4'd0;
                            state_timer      <= 16'd0;
                            pmu_wake_irq     <= 1'b1;
                            pmu_state        <= ST_RF_SETTLE;
                        end else begin
                            state_timer <= state_timer + 16'd1;
                        end
                    end
                end

                // ---------------------------------------------------------
                // Power-Up Sequencing for PD_BB (Header -> Release ISO -> Reset)
                // ---------------------------------------------------------
                ST_PWR_UP_SEQ: begin
                    seq_cnt <= seq_cnt + 4'd1;
                    case (seq_cnt)
                        4'd0, 4'd1: begin
                            pmu_bb_pwr_en <= 1'b1;
                            pmu_bb_iso_en <= 1'b1;
                            pmu_bb_rst_n  <= 1'b0;
                        end
                        4'd2, 4'd3: begin
                            pmu_bb_ret_en <= 1'b0;
                            pmu_bb_iso_en <= 1'b0;
                            pmu_bb_rst_n  <= 1'b0;
                        end
                        default: begin
                            pmu_bb_rst_n  <= 1'b1;
                            seq_cnt       <= 4'd0;
                            pmu_state     <= ST_RF_SETTLE;
                        end
                    endcase
                end

                // ---------------------------------------------------------
                // RF / TCXO Warm-Up (~0.5 ms = 16 AON clocks)
                // ---------------------------------------------------------
                ST_RF_SETTLE: begin
                    pmu_bb_pwr_en <= 1'b1;
                    pmu_bb_iso_en <= 1'b0;
                    pmu_bb_ret_en <= 1'b0;
                    pmu_bb_rst_n  <= 1'b1;
                    pmu_rf_en     <= 1'b1;
                    pmu_rx_en     <= 1'b0;
                    pmu_tx_en     <= 1'b0;

                    if (seq_cnt == 4'd15) begin
                        seq_cnt     <= 4'd0;
                        state_timer <= 16'd0;
                        if (go_tx_after_wake || tx_req_s)
                            pmu_state <= ST_ACTIVE_TX;
                        else
                            pmu_state <= ST_RX_SYNC;
                    end else begin
                        seq_cnt <= seq_cnt + 4'd1;
                    end
                end

                // ---------------------------------------------------------
                // RX NPSS Synchronization (only DFE + NPSS Sync clocked)
                // ---------------------------------------------------------
                ST_RX_SYNC: begin
                    pmu_rf_en <= 1'b1;
                    pmu_rx_en <= 1'b1;
                    pmu_tx_en <= 1'b0;

                    if (tx_req_s) begin
                        pmu_state   <= ST_ACTIVE_TX;
                        state_timer <= 16'd0;
                    end else if (lock_s || rx_req_s) begin
                        pmu_state   <= ST_ACTIVE_RX;
                        state_timer <= 16'd0;
                    end else if (!cfg_force_active && tick_pulse) begin
                        if (state_timer >= cfg_t3324_ticks) begin
                            state_timer <= 16'd0;
                            seq_cnt     <= 4'd0;
                            pmu_state   <= cfg_enter_edrx ? ST_EDRX_SLEEP : ST_PWR_DN_SEQ;
                        end else begin
                            state_timer <= state_timer + 16'd1;
                        end
                    end
                end

                // ---------------------------------------------------------
                // Active RX OFDM Demod + FEC Decode
                // ---------------------------------------------------------
                ST_ACTIVE_RX: begin
                    pmu_rf_en <= 1'b1;
                    pmu_rx_en <= 1'b1;
                    pmu_tx_en <= 1'b0;

                    if (tx_req_s) begin
                        pmu_state   <= ST_ACTIVE_TX;
                        state_timer <= 16'd0;
                    end else if (!cfg_force_active && (rx_done || (tick_pulse && state_timer >= cfg_t3324_ticks))) begin
                        state_timer <= 16'd0;
                        seq_cnt     <= 4'd0;
                        if (cfg_enter_psm)
                            pmu_state <= ST_PWR_DN_SEQ;
                        else if (cfg_enter_edrx)
                            pmu_state <= ST_EDRX_SLEEP;
                        else
                            pmu_state <= ST_RX_SYNC;
                    end else if (tick_pulse) begin
                        state_timer <= state_timer + 16'd1;
                    end
                end

                // ---------------------------------------------------------
                // Active TX Modulation + IFFT Burst
                // ---------------------------------------------------------
                ST_ACTIVE_TX: begin
                    pmu_rf_en <= 1'b1;
                    pmu_rx_en <= 1'b0;
                    pmu_tx_en <= 1'b1;

                    if (tx_done && !tx_req_s) begin
                        state_timer <= 16'd0;
                        seq_cnt     <= 4'd0;
                        if (cfg_force_active || rx_req_s)
                            pmu_state <= ST_ACTIVE_RX;
                        else if (cfg_enter_psm)
                            pmu_state <= ST_PWR_DN_SEQ;
                        else if (cfg_enter_edrx)
                            pmu_state <= ST_EDRX_SLEEP;
                        else
                            pmu_state <= ST_RX_SYNC;
                    end
                end

                // ---------------------------------------------------------
                // Power-Down Sequencing for PD_BB (ISO -> RET -> Cut Power)
                // ---------------------------------------------------------
                ST_PWR_DN_SEQ: begin
                    pmu_rf_en <= 1'b0;
                    pmu_rx_en <= 1'b0;
                    pmu_tx_en <= 1'b0;
                    seq_cnt   <= seq_cnt + 4'd1;
                    case (seq_cnt)
                        4'd0: begin
                            pmu_bb_iso_en <= 1'b1;
                            pmu_bb_ret_en <= 1'b1;
                        end
                        4'd1: begin
                            pmu_bb_rst_n  <= 1'b0;
                            pmu_bb_pwr_en <= 1'b0;
                        end
                        default: begin
                            seq_cnt     <= 4'd0;
                            state_timer <= 16'd0;
                            pmu_state   <= ST_PSM_SLEEP;
                        end
                    endcase
                end

                default: pmu_state <= ST_PSM_SLEEP;
            endcase
        end
    end

    // Fine-grained combinational clock-gate enable logic (active high)
    always @(*) begin
        cg_en_dfe  = cfg_cg_override[0] | (pmu_state == ST_RX_SYNC) | (pmu_state == ST_ACTIVE_RX);
        cg_en_sync = cfg_cg_override[1] | (pmu_state == ST_RX_SYNC);
        cg_en_fft  = cfg_cg_override[2] | (pmu_state == ST_ACTIVE_RX) | (pmu_state == ST_ACTIVE_TX);
        cg_en_fec  = cfg_cg_override[3] | (pmu_state == ST_ACTIVE_RX) | (pmu_state == ST_ACTIVE_TX);
        cg_en_tx   = cfg_cg_override[4] | (pmu_state == ST_ACTIVE_TX);
    end

endmodule
