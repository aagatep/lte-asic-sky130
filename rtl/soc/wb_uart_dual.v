// =============================================================================
// Module:  wb_uart_dual
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Dual Full-Duplex UART Controller (Wishbone B4 Slave 18 @ 0x2000_0E00,
//   INTC IRQ 15):
//     - UART0 (0x00..0x14): Debug & Silicon Bring-Up Serial Console
//                           (uart0_tx_o / uart0_rx_i)
//     - UART1 (0x20..0x34): HAM Radio Remote Control / CAT / KISS AX.25 TNC /
//                           External GNSS NMEA-0183 Port
//                           (uart1_tx_o / uart1_rx_i / uart1_rts_o=PTT /
//                            uart1_cts_i=DCD)
//     - 0x40 UART_IRQ_STAT: [0] uart0_irq, [1] uart1_irq,
//                           [2] uart0_match, [3] uart1_match
// =============================================================================
`timescale 1ns/1ps

module wb_uart_dual (
    input  wire        clk,
    input  wire        rst_n,

    // Wishbone Slave Interface
    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    // UART0: Debug & Silicon Bring-Up Console
    output wire        uart0_tx_o,
    input  wire        uart0_rx_i,

    // UART1: HAM Radio Remote Control (CAT/KISS/APRS) / External GNSS NMEA
    output wire        uart1_tx_o,
    input  wire        uart1_rx_i,
    output wire        uart1_rts_o,     // RTS or HAM Radio Auto-PTT
    input  wire        uart1_cts_i,     // CTS or HAM Radio DCD/Squelch

    // Combined Interrupt & Autonomous Sequencer RX Event
    output wire        uart_irq_o,
    output wire        uart_rx_evt_o
);

    // Channel 0 & Channel 1 Control/Config Registers
    reg [12:0] u0_ctrl,    u1_ctrl;
    reg [15:0] u0_baud,    u1_baud;
    reg [23:0] u0_ham_cfg, u1_ham_cfg;

    wire [7:0]  u0_rx_rdata, u1_rx_rdata;
    wire [19:0] u0_status,   u1_status;
    wire        u0_irq,      u1_irq;
    wire        u0_rx_evt,   u1_rx_evt;
    wire        u0_rts_unused;

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    // Single-cycle FIFO push/pop & W1C clear strobes
    wire u0_tx_push = req &&  wb_we_i && (wb_adr_i[6:2] == 5'h00);
    wire u0_rx_pop  = req && !wb_we_i && (wb_adr_i[6:2] == 5'h00);
    wire u0_stat_wr = req &&  wb_we_i && (wb_adr_i[6:2] == 5'h01);

    wire u1_tx_push = req &&  wb_we_i && (wb_adr_i[6:2] == 5'h08);
    wire u1_rx_pop  = req && !wb_we_i && (wb_adr_i[6:2] == 5'h08);
    wire u1_stat_wr = req &&  wb_we_i && (wb_adr_i[6:2] == 5'h09);

    uart_channel u_uart0 (
        .clk              (clk),
        .rst_n            (rst_n),
        .tx_en_i          (u0_ctrl[0]),
        .rx_en_i          (u0_ctrl[1]),
        .parity_en_i      (u0_ctrl[2]),
        .parity_odd_i     (u0_ctrl[3]),
        .stop_2b_i        (u0_ctrl[4]),
        .loopback_i       (u0_ctrl[5]),
        .rx_irq_en_i      (u0_ctrl[6]),
        .match_irq_only_i (u0_ctrl[7]),
        .tx_done_irq_en_i (u0_ctrl[8]),
        .auto_ptt_en_i    (u0_ctrl[9]),
        .dcd_hold_en_i    (u0_ctrl[10]),
        .manual_ptt_i     (u0_ctrl[11]),
        .rts_cts_flow_i   (u0_ctrl[12]),
        .baud_div_i       (u0_baud),
        .match_char_i     (u0_ham_cfg[7:0]),
        .ptt_lead_i       (u0_ham_cfg[15:8]),
        .ptt_tail_i       (u0_ham_cfg[23:16]),
        .tx_push_i        (u0_tx_push),
        .tx_wdata_i       (wb_dat_i[7:0]),
        .rx_pop_i         (u0_rx_pop),
        .rx_rdata_o       (u0_rx_rdata),
        .clr_err_i        (1'b0),
        .clr_frame_i      (u0_stat_wr & wb_dat_i[5]),
        .clr_overrun_i    (u0_stat_wr & wb_dat_i[6]),
        .clr_parity_i     (u0_stat_wr & wb_dat_i[7]),
        .clr_match_i      (u0_stat_wr & wb_dat_i[8]),
        .status_o         (u0_status),
        .irq_o            (u0_irq),
        .rx_evt_o         (u0_rx_evt),
        .tx_o             (uart0_tx_o),
        .rx_i             (uart0_rx_i),
        .rts_o            (u0_rts_unused),
        .cts_i            (1'b0)
    );

    uart_channel u_uart1 (
        .clk              (clk),
        .rst_n            (rst_n),
        .tx_en_i          (u1_ctrl[0]),
        .rx_en_i          (u1_ctrl[1]),
        .parity_en_i      (u1_ctrl[2]),
        .parity_odd_i     (u1_ctrl[3]),
        .stop_2b_i        (u1_ctrl[4]),
        .loopback_i       (u1_ctrl[5]),
        .rx_irq_en_i      (u1_ctrl[6]),
        .match_irq_only_i (u1_ctrl[7]),
        .tx_done_irq_en_i (u1_ctrl[8]),
        .auto_ptt_en_i    (u1_ctrl[9]),
        .dcd_hold_en_i    (u1_ctrl[10]),
        .manual_ptt_i     (u1_ctrl[11]),
        .rts_cts_flow_i   (u1_ctrl[12]),
        .baud_div_i       (u1_baud),
        .match_char_i     (u1_ham_cfg[7:0]),
        .ptt_lead_i       (u1_ham_cfg[15:8]),
        .ptt_tail_i       (u1_ham_cfg[23:16]),
        .tx_push_i        (u1_tx_push),
        .tx_wdata_i       (wb_dat_i[7:0]),
        .rx_pop_i         (u1_rx_pop),
        .rx_rdata_o       (u1_rx_rdata),
        .clr_err_i        (1'b0),
        .clr_frame_i      (u1_stat_wr & wb_dat_i[5]),
        .clr_overrun_i    (u1_stat_wr & wb_dat_i[6]),
        .clr_parity_i     (u1_stat_wr & wb_dat_i[7]),
        .clr_match_i      (u1_stat_wr & wb_dat_i[8]),
        .status_o         (u1_status),
        .irq_o            (u1_irq),
        .rx_evt_o         (u1_rx_evt),
        .tx_o             (uart1_tx_o),
        .rx_i             (uart1_rx_i),
        .rts_o            (uart1_rts_o),
        .cts_i            (uart1_cts_i)
    );

    assign uart_irq_o    = u0_irq || u1_irq;
    assign uart_rx_evt_o = u0_rx_evt || u1_rx_evt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            u0_ctrl    <= 13'h0003;           // UART0 TX+RX enabled at reset for bring-up
            u0_baud    <= 16'd133;            // 115200 bps @ 15.36 MHz
            u0_ham_cfg <= 24'h00_00_0A;       // Match char = '\n' (0x0A)
            u1_ctrl    <= 13'h0000;           // UART1 disabled until configured
            u1_baud    <= 16'd1600;           // 9600 bps @ 15.36 MHz (HAM CAT / NMEA)
            u1_ham_cfg <= 24'h04_04_C0;       // Match = 0xC0 (KISS FEND), PTT lead=4, tail=4
            wb_dat_o   <= 32'd0;
            wb_ack_o   <= 1'b0;
        end else begin
            wb_ack_o <= req;

            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[6:2])
                        5'h02: u0_ctrl    <= wb_dat_i[12:0];
                        5'h03: u0_baud    <= wb_dat_i[15:0];
                        5'h04: u0_ham_cfg <= wb_dat_i[23:0];
                        5'h0A: u1_ctrl    <= wb_dat_i[12:0];
                        5'h0B: u1_baud    <= wb_dat_i[15:0];
                        5'h0C: u1_ham_cfg <= wb_dat_i[23:0];
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[6:2])
                        5'h00: wb_dat_o <= {24'd0, u0_rx_rdata};
                        5'h01: wb_dat_o <= {12'd0, u0_status};
                        5'h02: wb_dat_o <= {19'd0, u0_ctrl};
                        5'h03: wb_dat_o <= {16'd0, u0_baud};
                        5'h04: wb_dat_o <= {8'd0,  u0_ham_cfg};
                        5'h08: wb_dat_o <= {24'd0, u1_rx_rdata};
                        5'h09: wb_dat_o <= {12'd0, u1_status};
                        5'h0A: wb_dat_o <= {19'd0, u1_ctrl};
                        5'h0B: wb_dat_o <= {16'd0, u1_baud};
                        5'h0C: wb_dat_o <= {8'd0,  u1_ham_cfg};
                        5'h10: wb_dat_o <= {28'd0, u1_status[8], u0_status[8], u1_irq, u0_irq};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
