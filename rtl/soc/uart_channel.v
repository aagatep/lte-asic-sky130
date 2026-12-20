// =============================================================================
// Module:  uart_channel
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Full-Duplex Synthesizable UART Channel with 16-Byte TX/RX FIFOs and
//   HAM Radio Remote-Control / Packet TNC Hardware Support:
//     - Standard 8N1, optional Even/Odd parity, 1 or 2 stop bits.
//     - Programmable 16-bit baud divider (`baud_div_i`, clocks per bit).
//     - Hardware Auto-PTT (`auto_ptt_en_i`) driving `rts_o` with configurable
//       lead (`ptt_lead_i` bit-times before start bit) and tail (`ptt_tail_i`
//       bit-times after stop bit) for VHF/UHF/HF HAM transceivers.
//     - Hardware DCD / Squelch Hold-Off (`dcd_hold_en_i`) on `cts_i` to avoid
//       transmitting on a busy HAM channel (or standard RTS/CTS flow control).
//     - Hardware Frame/Delimiter Match Detector (`match_char_i`: e.g. 0x0A '\n'
//       for CLI/NMEA or 0xC0 FEND for HAM KISS AX.25/APRS packets) emitting a
//       clean 1-cycle `rx_match_pulse_o` for `wb_autoseq8` & CPU wakeups.
// =============================================================================
`timescale 1ns/1ps

module uart_channel (
    input  wire        clk,
    input  wire        rst_n,

    // Control & Configuration
    input  wire        tx_en_i,
    input  wire        rx_en_i,
    input  wire        parity_en_i,
    input  wire        parity_odd_i,
    input  wire        stop_2b_i,
    input  wire        loopback_i,
    input  wire        rx_irq_en_i,
    input  wire        match_irq_only_i,
    input  wire        tx_done_irq_en_i,
    input  wire        auto_ptt_en_i,
    input  wire        dcd_hold_en_i,
    input  wire        manual_ptt_i,
    input  wire        rts_cts_flow_i,
    input  wire [15:0] baud_div_i,
    input  wire [7:0]  match_char_i,
    input  wire [7:0]  ptt_lead_i,
    input  wire [7:0]  ptt_tail_i,

    // FIFO Access Interface
    input  wire        tx_push_i,
    input  wire [7:0]  tx_wdata_i,
    input  wire        rx_pop_i,
    output wire [7:0]  rx_rdata_o,
    input  wire        clr_err_i,       // [0] frame, [1] overrun, [2] parity, [3] match
    input  wire        clr_frame_i,
    input  wire        clr_overrun_i,
    input  wire        clr_parity_i,
    input  wire        clr_match_i,

    // Status & Interrupt Outputs
    output wire [19:0] status_o,
    output wire        irq_o,
    output wire        rx_evt_o,

    // External Serial & HAM Radio PTT/DCD Pins
    output wire        tx_o,
    input  wire        rx_i,
    output wire        rts_o,           // RTS or HAM Radio Auto-PTT
    input  wire        cts_i            // CTS or HAM Radio DCD/Squelch
);

    // 16-byte TX & RX Circular FIFOs
    reg [7:0] tx_fifo [0:15];
    reg [3:0] tx_wr_ptr, tx_rd_ptr;
    reg [4:0] tx_cnt;

    reg [7:0] rx_fifo [0:15];
    reg [3:0] rx_wr_ptr, rx_rd_ptr;
    reg [4:0] rx_cnt;

    wire tx_full  = (tx_cnt == 5'd16);
    wire tx_empty = (tx_cnt == 5'd0);
    wire rx_full  = (rx_cnt == 5'd16);
    wire rx_empty = (rx_cnt == 5'd0);

    assign rx_rdata_o = rx_fifo[rx_rd_ptr];

    // Effective baud divider (floor at 4 cycles/bit for safe mid-bit sampling)
    wire [15:0] eff_div  = (baud_div_i < 16'd4) ? 16'd4 : baud_div_i;
    wire [15:0] half_div = {1'b0, eff_div[15:1]};

    // Input synchronizers
    reg [1:0] rx_sync;
    reg [1:0] cts_sync;
    wire rx_in_raw = loopback_i ? tx_o : rx_i;
    wire rx_bit    = rx_sync[1];
    wire cts_val   = cts_sync[1];

    // =========================================================================
    // TX FSM with HAM Auto-PTT Lead/Tail & DCD/CTS Hold-Off
    // =========================================================================
    localparam [2:0] TX_IDLE     = 3'd0;
    localparam [2:0] TX_PTT_LEAD = 3'd1;
    localparam [2:0] TX_START    = 3'd2;
    localparam [2:0] TX_DATA     = 3'd3;
    localparam [2:0] TX_PARITY   = 3'd4;
    localparam [2:0] TX_STOP     = 3'd5;
    localparam [2:0] TX_PTT_TAIL = 3'd6;

    reg [2:0]  tx_state;
    reg [15:0] tx_clk_cnt;
    reg [7:0]  tx_shift;
    reg [2:0]  tx_bit_idx;
    reg        tx_parity_bit;
    reg        tx_stop_cnt;
    reg [7:0]  ptt_bit_cnt;
    reg        tx_reg;
    reg        auto_ptt_reg;
    reg        tx_done_flag;

    wire tx_hold     = (dcd_hold_en_i && cts_val) || (rts_cts_flow_i && cts_val);
    wire tx_mid_hold = (rts_cts_flow_i && cts_val);
    wire tx_busy     = (tx_state != TX_IDLE);

    assign tx_o  = tx_reg;
    // rts_o serves as HAM PTT (active high) when auto_ptt_en or manual_ptt,
    // or standard active-low RTS flow control (assert high when RX nearly full).
    assign rts_o = (auto_ptt_en_i || manual_ptt_i) ? (auto_ptt_reg | manual_ptt_i) :
                   (rts_cts_flow_i ? (rx_cnt >= 5'd12) : 1'b0);

    // =========================================================================
    // RX FSM with Mid-Bit Sampling, Parity/Framing Checks & Delimiter Match
    // =========================================================================
    localparam [2:0] RX_IDLE   = 3'd0;
    localparam [2:0] RX_START  = 3'd1;
    localparam [2:0] RX_DATA   = 3'd2;
    localparam [2:0] RX_PARITY = 3'd3;
    localparam [2:0] RX_STOP   = 3'd4;

    reg [2:0]  rx_state;
    reg [15:0] rx_clk_cnt;
    reg [7:0]  rx_shift;
    reg [2:0]  rx_bit_idx;
    reg        rx_par_calc;
    reg        rx_frame_err;
    reg        rx_overrun;
    reg        rx_parity_err;
    reg        rx_match_flag;
    reg        rx_evt_pulse;

    integer k;
    wire tx_pop_now = (tx_state == TX_IDLE && tx_en_i && !tx_empty && !tx_hold && !auto_ptt_en_i) ||
                      (tx_state == TX_PTT_LEAD && tx_clk_cnt == 16'd0 && ptt_bit_cnt == 8'd0 && !tx_empty) ||
                      (tx_state == TX_STOP && tx_clk_cnt == 16'd0 && (!stop_2b_i || tx_stop_cnt) &&
                       tx_en_i && !tx_empty && !tx_mid_hold);

    wire rx_push_now = (rx_state == RX_STOP) && (rx_clk_cnt == 16'd0) && rx_bit;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync       <= 2'b11;
            cts_sync      <= 2'b00;
            tx_wr_ptr     <= 4'd0;
            tx_rd_ptr     <= 4'd0;
            tx_cnt        <= 5'd0;
            rx_wr_ptr     <= 4'd0;
            rx_rd_ptr     <= 4'd0;
            rx_cnt        <= 5'd0;
            tx_state      <= TX_IDLE;
            tx_clk_cnt    <= 16'd0;
            tx_shift      <= 8'd0;
            tx_bit_idx    <= 3'd0;
            tx_parity_bit <= 1'b0;
            tx_stop_cnt   <= 1'b0;
            ptt_bit_cnt   <= 8'd0;
            tx_reg        <= 1'b1;
            auto_ptt_reg  <= 1'b0;
            tx_done_flag  <= 1'b0;
            rx_state      <= RX_IDLE;
            rx_clk_cnt    <= 16'd0;
            rx_shift      <= 8'd0;
            rx_bit_idx    <= 3'd0;
            rx_par_calc   <= 1'b0;
            rx_frame_err  <= 1'b0;
            rx_overrun    <= 1'b0;
            rx_parity_err <= 1'b0;
            rx_match_flag <= 1'b0;
            rx_evt_pulse  <= 1'b0;
            for (k = 0; k < 16; k = k + 1) begin
                tx_fifo[k] <= 8'd0;
                rx_fifo[k] <= 8'd0;
            end
        end else begin
            rx_sync      <= {rx_sync[0], rx_in_raw};
            cts_sync     <= {cts_sync[0], cts_i};
            rx_evt_pulse <= 1'b0;

            if (clr_frame_i   || clr_err_i) rx_frame_err  <= 1'b0;
            if (clr_overrun_i || clr_err_i) rx_overrun    <= 1'b0;
            if (clr_parity_i  || clr_err_i) rx_parity_err <= 1'b0;
            if (clr_match_i   || clr_err_i) rx_match_flag <= 1'b0;

            // ---------------- TX FIFO Management ----------------
            if (tx_push_i && !tx_full) begin
                tx_fifo[tx_wr_ptr] <= tx_wdata_i;
                tx_wr_ptr          <= tx_wr_ptr + 4'd1;
                tx_done_flag       <= 1'b0;
            end
            if (tx_pop_now) begin
                tx_rd_ptr <= tx_rd_ptr + 4'd1;
            end
            case ({(tx_push_i && !tx_full), tx_pop_now})
                2'b10: tx_cnt <= tx_cnt + 5'd1;
                2'b01: tx_cnt <= tx_cnt - 5'd1;
                default: ;
            endcase

            // ---------------- TX State Machine ----------------
            case (tx_state)
                TX_IDLE: begin
                    tx_reg       <= 1'b1;
                    auto_ptt_reg <= 1'b0;
                    if (tx_en_i && !tx_empty && !tx_hold) begin
                        if (auto_ptt_en_i) begin
                            auto_ptt_reg <= 1'b1;
                            if (ptt_lead_i == 8'd0) begin
                                // Zero lead delay: pop immediately next cycle via PTT_LEAD=0
                                ptt_bit_cnt <= 8'd0;
                                tx_clk_cnt  <= 16'd0;
                            end else begin
                                ptt_bit_cnt <= ptt_lead_i - 8'd1;
                                tx_clk_cnt  <= eff_div - 16'd1;
                            end
                            tx_state <= TX_PTT_LEAD;
                        end else begin
                            tx_shift      <= tx_fifo[tx_rd_ptr];
                            tx_parity_bit <= (^tx_fifo[tx_rd_ptr]) ^ parity_odd_i;
                            tx_reg        <= 1'b0; // Start bit
                            tx_clk_cnt    <= eff_div - 16'd1;
                            tx_state      <= TX_START;
                        end
                    end
                end

                TX_PTT_LEAD: begin
                    tx_reg       <= 1'b1;
                    auto_ptt_reg <= 1'b1;
                    if (tx_clk_cnt == 16'd0) begin
                        if (ptt_bit_cnt == 8'd0) begin
                            if (!tx_empty) begin
                                tx_shift      <= tx_fifo[tx_rd_ptr];
                                tx_parity_bit <= (^tx_fifo[tx_rd_ptr]) ^ parity_odd_i;
                                tx_reg        <= 1'b0; // Start bit
                                tx_clk_cnt    <= eff_div - 16'd1;
                                tx_state      <= TX_START;
                            end else begin
                                tx_state <= TX_IDLE;
                            end
                        end else begin
                            ptt_bit_cnt <= ptt_bit_cnt - 8'd1;
                            tx_clk_cnt  <= eff_div - 16'd1;
                        end
                    end else begin
                        tx_clk_cnt <= tx_clk_cnt - 16'd1;
                    end
                end

                TX_START: begin
                    if (tx_clk_cnt == 16'd0) begin
                        tx_reg     <= tx_shift[0];
                        tx_bit_idx <= 3'd0;
                        tx_clk_cnt <= eff_div - 16'd1;
                        tx_state   <= TX_DATA;
                    end else begin
                        tx_clk_cnt <= tx_clk_cnt - 16'd1;
                    end
                end

                TX_DATA: begin
                    if (tx_clk_cnt == 16'd0) begin
                        if (tx_bit_idx == 3'd7) begin
                            tx_clk_cnt <= eff_div - 16'd1;
                            if (parity_en_i) begin
                                tx_reg   <= tx_parity_bit;
                                tx_state <= TX_PARITY;
                            end else begin
                                tx_reg      <= 1'b1; // Stop bit
                                tx_stop_cnt <= 1'b0;
                                tx_state    <= TX_STOP;
                            end
                        end else begin
                            tx_bit_idx <= tx_bit_idx + 3'd1;
                            tx_reg     <= tx_shift[tx_bit_idx + 3'd1];
                            tx_clk_cnt <= eff_div - 16'd1;
                        end
                    end else begin
                        tx_clk_cnt <= tx_clk_cnt - 16'd1;
                    end
                end

                TX_PARITY: begin
                    if (tx_clk_cnt == 16'd0) begin
                        tx_reg      <= 1'b1; // Stop bit
                        tx_stop_cnt <= 1'b0;
                        tx_clk_cnt  <= eff_div - 16'd1;
                        tx_state    <= TX_STOP;
                    end else begin
                        tx_clk_cnt <= tx_clk_cnt - 16'd1;
                    end
                end

                TX_STOP: begin
                    if (tx_clk_cnt == 16'd0) begin
                        if (stop_2b_i && !tx_stop_cnt) begin
                            tx_stop_cnt <= 1'b1;
                            tx_clk_cnt  <= eff_div - 16'd1;
                        end else if (tx_en_i && !tx_empty && !tx_mid_hold) begin
                            // Back-to-back byte without dropping PTT!
                            tx_shift      <= tx_fifo[tx_rd_ptr];
                            tx_parity_bit <= (^tx_fifo[tx_rd_ptr]) ^ parity_odd_i;
                            tx_reg        <= 1'b0;
                            tx_clk_cnt    <= eff_div - 16'd1;
                            tx_state      <= TX_START;
                        end else if (auto_ptt_en_i && (ptt_tail_i != 8'd0)) begin
                            tx_reg      <= 1'b1;
                            ptt_bit_cnt <= ptt_tail_i - 8'd1;
                            tx_clk_cnt  <= eff_div - 16'd1;
                            tx_state    <= TX_PTT_TAIL;
                        end else begin
                            tx_reg       <= 1'b1;
                            auto_ptt_reg <= 1'b0;
                            tx_done_flag <= 1'b1;
                            tx_state     <= TX_IDLE;
                        end
                    end else begin
                        tx_clk_cnt <= tx_clk_cnt - 16'd1;
                    end
                end

                TX_PTT_TAIL: begin
                    tx_reg       <= 1'b1;
                    auto_ptt_reg <= 1'b1;
                    if (tx_clk_cnt == 16'd0) begin
                        if (ptt_bit_cnt == 8'd0) begin
                            auto_ptt_reg <= 1'b0;
                            tx_done_flag <= 1'b1;
                            tx_state     <= TX_IDLE;
                        end else begin
                            ptt_bit_cnt <= ptt_bit_cnt - 8'd1;
                            tx_clk_cnt  <= eff_div - 16'd1;
                        end
                    end else begin
                        tx_clk_cnt <= tx_clk_cnt - 16'd1;
                    end
                end

                default: tx_state <= TX_IDLE;
            endcase

            // ---------------- RX FIFO & State Machine ----------------
            if (rx_pop_i && !rx_empty) begin
                rx_rd_ptr <= rx_rd_ptr + 4'd1;
            end
            if (rx_push_now) begin
                if (!rx_full) begin
                    rx_fifo[rx_wr_ptr] <= rx_shift;
                    rx_wr_ptr          <= rx_wr_ptr + 4'd1;
                end else begin
                    rx_overrun <= 1'b1;
                end
                if (rx_shift == match_char_i) begin
                    rx_match_flag <= 1'b1;
                    rx_evt_pulse  <= 1'b1;
                end else if (!match_irq_only_i) begin
                    rx_evt_pulse  <= 1'b1;
                end
            end
            case ({(rx_push_now && !rx_full), (rx_pop_i && !rx_empty)})
                2'b10: rx_cnt <= rx_cnt + 5'd1;
                2'b01: rx_cnt <= rx_cnt - 5'd1;
                default: ;
            endcase

            case (rx_state)
                RX_IDLE: begin
                    if (rx_en_i && !rx_bit) begin
                        rx_clk_cnt <= half_div - 16'd1;
                        rx_state   <= RX_START;
                    end
                end

                RX_START: begin
                    if (rx_clk_cnt == 16'd0) begin
                        if (!rx_bit) begin
                            rx_bit_idx  <= 3'd0;
                            rx_par_calc <= parity_odd_i;
                            rx_clk_cnt  <= eff_div - 16'd1;
                            rx_state    <= RX_DATA;
                        end else begin
                            rx_state <= RX_IDLE; // Glitch rejected
                        end
                    end else begin
                        rx_clk_cnt <= rx_clk_cnt - 16'd1;
                    end
                end

                RX_DATA: begin
                    if (rx_clk_cnt == 16'd0) begin
                        rx_shift[rx_bit_idx] <= rx_bit;
                        rx_par_calc          <= rx_par_calc ^ rx_bit;
                        rx_clk_cnt           <= eff_div - 16'd1;
                        if (rx_bit_idx == 3'd7) begin
                            rx_state <= parity_en_i ? RX_PARITY : RX_STOP;
                        end else begin
                            rx_bit_idx <= rx_bit_idx + 3'd1;
                        end
                    end else begin
                        rx_clk_cnt <= rx_clk_cnt - 16'd1;
                    end
                end

                RX_PARITY: begin
                    if (rx_clk_cnt == 16'd0) begin
                        if (rx_bit != rx_par_calc)
                            rx_parity_err <= 1'b1;
                        rx_clk_cnt <= eff_div - 16'd1;
                        rx_state   <= RX_STOP;
                    end else begin
                        rx_clk_cnt <= rx_clk_cnt - 16'd1;
                    end
                end

                RX_STOP: begin
                    if (rx_clk_cnt == 16'd0) begin
                        if (!rx_bit)
                            rx_frame_err <= 1'b1;
                        rx_state <= RX_IDLE;
                    end else begin
                        rx_clk_cnt <= rx_clk_cnt - 16'd1;
                    end
                end

                default: rx_state <= RX_IDLE;
            endcase
        end
    end

    wire rx_irq_cond = rx_irq_en_i && (match_irq_only_i ? rx_match_flag : !rx_empty);
    wire tx_irq_cond = tx_done_irq_en_i && tx_done_flag && tx_empty && !tx_busy;

    assign irq_o    = rx_irq_cond || tx_irq_cond;
    assign rx_evt_o = rx_evt_pulse;

    wire [3:0] tx_cnt_sat = tx_cnt[4] ? 4'hF : tx_cnt[3:0];
    wire [3:0] rx_cnt_sat = rx_cnt[4] ? 4'hF : rx_cnt[3:0];

    assign status_o = {
        rx_cnt_sat,       // [19:16]
        tx_cnt_sat,       // [15:12]
        1'b0,             // [11]
        cts_val,          // [10] DCD / CTS live state
        rts_o,            // [9]  PTT / RTS live state
        rx_match_flag,    // [8]  Frame/Delimiter match (W1C)
        rx_parity_err,    // [7]  Parity error (W1C)
        rx_overrun,       // [6]  RX overrun (W1C)
        rx_frame_err,     // [5]  Framing error (W1C)
        rx_full,          // [4]
        rx_empty,         // [3]
        tx_busy,          // [2]
        tx_empty,         // [1]
        tx_full           // [0]
    };

endmodule
