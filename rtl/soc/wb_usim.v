// =============================================================================
// Module:  wb_usim
// Project: Lumina-IoT-130 (4G/5G LTE-IoT + BLE + PicoRISC-V SoC ASIC)
// Description:
//   Synthesizable ISO/IEC 7816-3 Nano-SIM (4FF) / eSIM (MFF2) Smart-Card
//   Controller on Wishbone B4:
//   - Generates SIM_CLK with programmable divider + ultra-low-power Clock-Stop
//   - Controls SIM_VCC enable, 1.8V (Class C) / 3.0V (Class B) LDO select,
//     and cold/warm SIM_RST_N activation sequence
//   - Open-drain half-duplex single-wire SIM_IO UART with programmable ETU
//     (default 372 SIM clocks/bit for ATR, configurable for TA1 PPS)
//   - Hardware even-parity generation & verification (1 start + 8 data + 1 parity + 2 guard)
//   - Card-present detection (`sim_det_i`) & completion/RX interrupt
//
//   Registers (Base 0x2000_0700):
//     0x00 : CTRL       [0] vcc_en, [1] vcc_3v0 (0=1.8V, 1=3.0V), [2] rst_n_out,
//                       [3] clk_en (0=PSM clock-stop), [4] irq_en, [5] rx_en
//     0x04 : CLK_DIV    [7:0]  SIM_CLK half-period divider (f_sim = f_clk / (2*(div+1)))
//     0x08 : ETU_DIV    [11:0] SIM_CLK cycles per ETU bit (default 372 for ISO 7816-3 ATR)
//     0x0C : TX_DATA    [7:0]  Write byte to transmit on SIM_IO (starts TX immediately)
//     0x10 : RX_DATA    [7:0]  Last received byte (reading clears rx_valid)
//     0x14 : STATUS     [0] tx_busy, [1] rx_valid, [2] parity_err (W1C),
//                       [3] tx_done (W1C), [4] card_present (RO)
// =============================================================================
`timescale 1ns/1ps

module wb_usim (
    input  wire        clk,
    input  wire        rst_n,

    // Wishbone Slave
    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    // ISO/IEC 7816-3 Nano-SIM (4FF) Pad Signals
    output reg         sim_clk_o,
    output reg         sim_rst_n_o,
    output reg         sim_vcc_en_o,
    output reg         sim_vcc_3v0_o,
    input  wire        sim_io_i,
    output reg         sim_io_oe,     // 1 = pull SIM_IO low (open-drain), 0 = release
    input  wire        sim_det_i,     // 1 = Nano-SIM card inserted

    // Interrupt pulse
    output reg         usim_irq_o
);

    reg        clk_en;
    reg        irq_en;
    reg        rx_en;
    reg [7:0]  clk_div;
    reg [7:0]  clk_div_cnt;
    reg [11:0] etu_div;

    reg [7:0]  tx_byte;
    reg [7:0]  rx_byte;
    reg        rx_valid;
    reg        parity_err;
    reg        tx_done;

    // Synchronize SIM_IO and SIM_DET
    reg [1:0]  io_sync;
    reg [1:0]  det_sync;
    wire       io_in  = io_sync[1];
    wire       det_in = det_sync[1];

    // SIM_CLK generator & rising-edge tick
    reg        sim_clk_rise;

    // Half-duplex ISO 7816-3 UART FSM (runs on sim_clk_rise ticks)
    localparam [1:0] ST_IDLE = 2'd0;
    localparam [1:0] ST_TX   = 2'd1;
    localparam [1:0] ST_RX   = 2'd2;

    reg [1:0]  state;
    reg [11:0] etu_cnt;
    reg [3:0]  bit_idx;    // 0=start, 1..8=data[0..7] LSB-first, 9=even parity, 10..11=guard
    reg [9:0]  tx_frame;   // {even_parity, data[7:0], start=0}
    reg [7:0]  rx_shift;
    reg        rx_par_acc;

    wire tx_busy = (state == ST_TX);
    wire req     = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sim_clk_o     <= 1'b0;
            sim_rst_n_o   <= 1'b0;
            sim_vcc_en_o  <= 1'b0;
            sim_vcc_3v0_o <= 1'b0; // Default Class C 1.8V ultra-low-power
            sim_io_oe     <= 1'b0;
            clk_en        <= 1'b0;
            irq_en        <= 1'b0;
            rx_en         <= 1'b0;
            clk_div       <= 8'd1;   // 15.36 MHz / 4 = 3.84 MHz ISO 7816-3 SIM_CLK
            clk_div_cnt   <= 8'd0;
            etu_div       <= 12'd372; // ISO 7816-3 default ATR Fi/Di = 372
            tx_byte       <= 8'd0;
            rx_byte       <= 8'd0;
            rx_valid      <= 1'b0;
            parity_err    <= 1'b0;
            tx_done       <= 1'b0;
            io_sync       <= 2'b11;
            det_sync      <= 2'b00;
            sim_clk_rise  <= 1'b0;
            state         <= ST_IDLE;
            etu_cnt       <= 12'd0;
            bit_idx       <= 4'd0;
            tx_frame      <= 10'h3FF;
            rx_shift      <= 8'd0;
            rx_par_acc    <= 1'b0;
            usim_irq_o    <= 1'b0;
            wb_dat_o      <= 32'd0;
            wb_ack_o      <= 1'b0;
        end else begin
            io_sync      <= {io_sync[0], sim_io_i};
            det_sync     <= {det_sync[0], sim_det_i};
            usim_irq_o   <= 1'b0;
            sim_clk_rise <= 1'b0;
            wb_ack_o     <= req;

            // SIM_CLK generation (stopped cleanly low in PSM clock-stop mode)
            if (clk_en && sim_vcc_en_o) begin
                if (clk_div_cnt == 8'd0) begin
                    clk_div_cnt <= clk_div;
                    sim_clk_o   <= ~sim_clk_o;
                    if (!sim_clk_o)
                        sim_clk_rise <= 1'b1;
                end else begin
                    clk_div_cnt <= clk_div_cnt - 8'd1;
                end
            end else begin
                sim_clk_o   <= 1'b0;
                clk_div_cnt <= clk_div;
            end

            // Wishbone Register Interface
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: begin
                            sim_vcc_en_o  <= wb_dat_i[0];
                            sim_vcc_3v0_o <= wb_dat_i[1];
                            sim_rst_n_o   <= wb_dat_i[2];
                            clk_en        <= wb_dat_i[3];
                            irq_en        <= wb_dat_i[4];
                            rx_en         <= wb_dat_i[5];
                        end
                        4'h1: clk_div <= wb_dat_i[7:0];
                        4'h2: etu_div <= (wb_dat_i[11:0] < 12'd4) ? 12'd4 : wb_dat_i[11:0];
                        4'h3: begin
                            if (state == ST_IDLE && sim_vcc_en_o && clk_en) begin
                                tx_byte  <= wb_dat_i[7:0];
                                // Direct convention: LSB-first, even parity (^data)
                                tx_frame <= {^wb_dat_i[7:0], wb_dat_i[7:0], 1'b0};
                                bit_idx  <= 4'd0;
                                etu_cnt  <= etu_div - 12'd1;
                                sim_io_oe <= 1'b1; // Drive start bit LOW
                                tx_done  <= 1'b0;
                                state    <= ST_TX;
                            end
                        end
                        4'h5: begin
                            if (wb_dat_i[2]) parity_err <= 1'b0;
                            if (wb_dat_i[3]) tx_done    <= 1'b0;
                        end
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {26'd0, rx_en, irq_en, clk_en,
                                           sim_rst_n_o, sim_vcc_3v0_o, sim_vcc_en_o};
                        4'h1: wb_dat_o <= {24'd0, clk_div};
                        4'h2: wb_dat_o <= {20'd0, etu_div};
                        4'h3: wb_dat_o <= {24'd0, tx_byte};
                        4'h4: begin
                            wb_dat_o <= {24'd0, rx_byte};
                            rx_valid <= 1'b0;
                        end
                        4'h5: wb_dat_o <= {27'd0, det_in, tx_done, parity_err, rx_valid, tx_busy};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end

            // Half-Duplex ISO 7816-3 Bit Engine (stepped on SIM_CLK rising edges)
            if (sim_clk_rise) begin
                case (state)
                    ST_IDLE: begin
                        sim_io_oe <= 1'b0;
                        // Detect start bit (SIM_IO pulled low by Nano-SIM card)
                        if (rx_en && !io_in) begin
                            etu_cnt    <= (etu_div >> 1) - 12'd1; // Mid-bit sample
                            bit_idx    <= 4'd0;
                            rx_shift   <= 8'd0;
                            rx_par_acc <= 1'b0;
                            state      <= ST_RX;
                        end
                    end

                    ST_TX: begin
                        if (etu_cnt == 12'd0) begin
                            etu_cnt <= etu_div - 12'd1;
                            if (bit_idx == 4'd11) begin
                                // End of 2-ETU guard time
                                sim_io_oe <= 1'b0;
                                tx_done   <= 1'b1;
                                state     <= ST_IDLE;
                                if (irq_en) usim_irq_o <= 1'b1;
                            end else begin
                                bit_idx <= bit_idx + 4'd1;
                                if (bit_idx < 4'd9) begin
                                    // Drive next bit (bits 1..9 of tx_frame; open-drain low if 0)
                                    sim_io_oe <= ~tx_frame[bit_idx + 4'd1];
                                end else begin
                                    // Guard bits (high-Z pull-up)
                                    sim_io_oe <= 1'b0;
                                end
                            end
                        end else begin
                            etu_cnt <= etu_cnt - 12'd1;
                        end
                    end

                    ST_RX: begin
                        sim_io_oe <= 1'b0;
                        if (etu_cnt == 12'd0) begin
                            etu_cnt <= etu_div - 12'd1;
                            if (bit_idx == 4'd0) begin
                                // Verify valid start bit at mid-ETU
                                if (io_in) begin
                                    state <= ST_IDLE; // Glitch rejected
                                end else begin
                                    bit_idx <= 4'd1;
                                end
                            end else if (bit_idx <= 4'd8) begin
                                // Sample 8 data bits LSB-first
                                rx_shift[bit_idx - 4'd1] <= io_in;
                                rx_par_acc               <= rx_par_acc ^ io_in;
                                bit_idx                  <= bit_idx + 4'd1;
                            end else if (bit_idx == 4'd9) begin
                                // Sample even parity bit
                                if ((rx_par_acc ^ io_in) != 1'b0)
                                    parity_err <= 1'b1;
                                rx_byte  <= rx_shift;
                                rx_valid <= 1'b1;
                                if (irq_en) usim_irq_o <= 1'b1;
                                bit_idx  <= 4'd10;
                            end else begin
                                // Guard ETU complete
                                state <= ST_IDLE;
                            end
                        end else begin
                            etu_cnt <= etu_cnt - 12'd1;
                        end
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
