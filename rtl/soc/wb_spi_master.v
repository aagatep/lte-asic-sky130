// =============================================================================
// Module:  wb_spi_master
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   Wishbone B4 SPI Master Controller (Mode 0, 8-bit full-duplex, 4x CS_N)
//   for external SPI Flash, companion RFIC configuration, or high-speed sensors.
//   Registers:
//     0x00 : CLK_DIV  [7:0] Half-period divider
//     0x04 : CTRL     [3:0] cs_n (1=deasserted, 0=selected), [4] irq_en, [5] start
//     0x08 : TX_DATA  [7:0] Byte to shift out on MOSI
//     0x0C : RX_DATA  [7:0] Byte shifted in on MISO (RO)
//     0x10 : STATUS   [0] busy, [1] done (W1C)
// =============================================================================
`timescale 1ns/1ps

module wb_spi_master (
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

    // SPI Master Pins
    output reg         spi_m_sclk,
    output wire        spi_m_mosi,
    input  wire        spi_m_miso,
    output reg  [3:0]  spi_m_cs_n,

    // Interrupt pulse
    output reg         spi_irq_o
);

    reg [7:0] clk_div;
    reg [7:0] div_cnt;
    reg       irq_en;
    reg       busy;
    reg       done_flag;
    reg [7:0] shift_tx;
    reg [7:0] shift_rx;
    reg [3:0] edge_cnt;

    assign spi_m_mosi = shift_tx[7];
    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            clk_div    <= 8'd2;
            div_cnt    <= 8'd0;
            irq_en     <= 1'b0;
            busy       <= 1'b0;
            done_flag  <= 1'b0;
            shift_tx   <= 8'd0;
            shift_rx   <= 8'd0;
            edge_cnt   <= 4'd0;
            spi_m_sclk <= 1'b0;
            spi_m_cs_n <= 4'hF;
            spi_irq_o  <= 1'b0;
            wb_dat_o   <= 32'd0;
            wb_ack_o   <= 1'b0;
        end else begin
            spi_irq_o <= 1'b0;
            wb_ack_o  <= req;

            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: clk_div <= wb_dat_i[7:0];
                        4'h1: begin
                            spi_m_cs_n <= wb_dat_i[3:0];
                            irq_en     <= wb_dat_i[4];
                            if (wb_dat_i[5] && !busy) begin
                                busy       <= 1'b1;
                                done_flag  <= 1'b0;
                                edge_cnt   <= 4'd0;
                                div_cnt    <= clk_div;
                                spi_m_sclk <= 1'b0;
                            end
                        end
                        4'h2: shift_tx <= wb_dat_i[7:0];
                        4'h4: begin
                            if (wb_dat_i[1]) done_flag <= 1'b0;
                        end
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {24'd0, clk_div};
                        4'h1: wb_dat_o <= {27'd0, irq_en, spi_m_cs_n};
                        4'h2: wb_dat_o <= {24'd0, shift_tx};
                        4'h3: wb_dat_o <= {24'd0, shift_rx};
                        4'h4: wb_dat_o <= {30'd0, done_flag, busy};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end

            // SPI Mode-0 Shift Engine
            if (busy) begin
                if (div_cnt != 8'd0) begin
                    div_cnt <= div_cnt - 8'd1;
                end else begin
                    div_cnt <= clk_div;
                    if (!spi_m_sclk) begin
                        // Rising edge: sample MISO
                        spi_m_sclk <= 1'b1;
                        shift_rx   <= {shift_rx[6:0], spi_m_miso};
                    end else begin
                        // Falling edge: shift next MOSI bit
                        spi_m_sclk <= 1'b0;
                        if (edge_cnt == 4'd7) begin
                            busy      <= 1'b0;
                            done_flag <= 1'b1;
                            if (irq_en) spi_irq_o <= 1'b1;
                        end else begin
                            edge_cnt <= edge_cnt + 4'd1;
                            shift_tx <= {shift_tx[6:0], 1'b0};
                        end
                    end
                end
            end
        end
    end

endmodule
