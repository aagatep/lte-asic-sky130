// =============================================================================
// Module:  wb_i2c
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   Compact Wishbone B4 Open-Drain I2C Master Controller (100/400 kHz) for
//   connecting embedded IoT sensors (temperature, IMU, power monitor).
//   Registers:
//     0x00 : PRESCALE [15:0] Quarter-bit clock divider (f_scl = f_clk / (4*(PRE+1)))
//     0x04 : CTRL     [0] en, [1] irq_en
//     0x08 : TX_DATA  [7:0] Byte to transmit
//     0x0C : RX_DATA  [7:0] Last received byte (RO)
//     0x10 : CMD      [0] START, [1] STOP, [2] WRITE, [3] READ, [4] SEND_NACK
//     0x14 : STATUS   [0] busy, [1] rx_ack_n (0=ACK, 1=NACK), [2] done (W1C)
// =============================================================================
`timescale 1ns/1ps

module wb_i2c (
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

    // Open-drain I2C pad control (oe=1 pulls line LOW; oe=0 releases to pull-up)
    input  wire        i2c_scl_i,
    output reg         i2c_scl_oe,
    input  wire        i2c_sda_i,
    output reg         i2c_sda_oe,

    // Interrupt pulse
    output reg         i2c_irq_o
);

    reg [15:0] prescale;
    reg [15:0] div_cnt;
    reg        core_en;
    reg        irq_en;
    reg [7:0]  tx_reg;
    reg [7:0]  rx_reg;
    reg        rx_ack_n;
    reg        done_flag;

    localparam [2:0] I2C_IDLE  = 3'd0;
    localparam [2:0] I2C_START = 3'd1;
    localparam [2:0] I2C_STOP  = 3'd2;
    localparam [2:0] I2C_WRITE = 3'd3;
    localparam [2:0] I2C_READ  = 3'd4;
    localparam [2:0] I2C_ACK   = 3'd5;

    reg [2:0] state;
    reg [1:0] phase;
    reg [2:0] bit_idx;
    reg       is_read_op;
    reg       send_nack_reg;

    wire busy = (state != I2C_IDLE);
    wire tick = (div_cnt == 16'd0);
    wire req  = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prescale      <= 16'd9;
            div_cnt       <= 16'd0;
            core_en       <= 1'b0;
            irq_en        <= 1'b0;
            tx_reg        <= 8'd0;
            rx_reg        <= 8'd0;
            rx_ack_n      <= 1'b1;
            done_flag     <= 1'b0;
            state         <= I2C_IDLE;
            phase         <= 2'd0;
            bit_idx       <= 3'd0;
            is_read_op    <= 1'b0;
            send_nack_reg <= 1'b0;
            i2c_scl_oe    <= 1'b0;
            i2c_sda_oe    <= 1'b0;
            i2c_irq_o     <= 1'b0;
            wb_dat_o      <= 32'd0;
            wb_ack_o      <= 1'b0;
        end else begin
            i2c_irq_o <= 1'b0;
            wb_ack_o  <= req;

            // Prescaler countdown
            if (busy) begin
                if (div_cnt == 16'd0)
                    div_cnt <= prescale;
                else
                    div_cnt <= div_cnt - 16'd1;
            end else begin
                div_cnt <= prescale;
            end

            // Wishbone CSR access
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: prescale <= wb_dat_i[15:0];
                        4'h1: begin
                            core_en <= wb_dat_i[0];
                            irq_en  <= wb_dat_i[1];
                        end
                        4'h2: tx_reg <= wb_dat_i[7:0];
                        4'h4: begin
                            if (core_en && !busy) begin
                                done_flag     <= 1'b0;
                                phase         <= 2'd0;
                                bit_idx       <= 3'd7;
                                send_nack_reg <= wb_dat_i[4];
                                div_cnt       <= prescale;
                                if (wb_dat_i[0])      state <= I2C_START;
                                else if (wb_dat_i[1]) state <= I2C_STOP;
                                else if (wb_dat_i[2]) begin is_read_op <= 1'b0; state <= I2C_WRITE; end
                                else if (wb_dat_i[3]) begin is_read_op <= 1'b1; state <= I2C_READ;  end
                            end
                        end
                        4'h5: begin
                            if (wb_dat_i[2]) done_flag <= 1'b0;
                        end
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {16'd0, prescale};
                        4'h1: wb_dat_o <= {30'd0, irq_en, core_en};
                        4'h2: wb_dat_o <= {24'd0, tx_reg};
                        4'h3: wb_dat_o <= {24'd0, rx_reg};
                        4'h5: wb_dat_o <= {29'd0, done_flag, rx_ack_n, busy};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end

            // I2C Bit-Level Master FSM
            if (busy && tick) begin
                case (state)
                    I2C_START: begin
                        case (phase)
                            2'd0: begin i2c_sda_oe <= 1'b0; i2c_scl_oe <= 1'b0; phase <= 2'd1; end
                            2'd1: begin i2c_sda_oe <= 1'b1; i2c_scl_oe <= 1'b0; phase <= 2'd2; end // SDA falls while SCL high
                            2'd2: begin i2c_sda_oe <= 1'b1; i2c_scl_oe <= 1'b1; phase <= 2'd3; end
                            2'd3: begin
                                state     <= I2C_IDLE;
                                done_flag <= 1'b1;
                                if (irq_en) i2c_irq_o <= 1'b1;
                            end
                        endcase
                    end

                    I2C_STOP: begin
                        case (phase)
                            2'd0: begin i2c_sda_oe <= 1'b1; i2c_scl_oe <= 1'b1; phase <= 2'd1; end
                            2'd1: begin i2c_sda_oe <= 1'b1; i2c_scl_oe <= 1'b0; phase <= 2'd2; end // SCL rises
                            2'd2: begin i2c_sda_oe <= 1'b0; i2c_scl_oe <= 1'b0; phase <= 2'd3; end // SDA rises while SCL high
                            2'd3: begin
                                state     <= I2C_IDLE;
                                done_flag <= 1'b1;
                                if (irq_en) i2c_irq_o <= 1'b1;
                            end
                        endcase
                    end

                    I2C_WRITE: begin
                        case (phase)
                            2'd0: begin i2c_scl_oe <= 1'b1; i2c_sda_oe <= ~tx_reg[bit_idx]; phase <= 2'd1; end
                            2'd1: begin i2c_scl_oe <= 1'b0; phase <= 2'd2; end
                            2'd2: begin i2c_scl_oe <= 1'b0; phase <= 2'd3; end
                            2'd3: begin
                                i2c_scl_oe <= 1'b1;
                                phase      <= 2'd0;
                                if (bit_idx == 3'd0)
                                    state <= I2C_ACK;
                                else
                                    bit_idx <= bit_idx - 3'd1;
                            end
                        endcase
                    end

                    I2C_READ: begin
                        case (phase)
                            2'd0: begin i2c_scl_oe <= 1'b1; i2c_sda_oe <= 1'b0; phase <= 2'd1; end
                            2'd1: begin i2c_scl_oe <= 1'b0; phase <= 2'd2; end
                            2'd2: begin rx_reg[bit_idx] <= i2c_sda_i; phase <= 2'd3; end
                            2'd3: begin
                                i2c_scl_oe <= 1'b1;
                                phase      <= 2'd0;
                                if (bit_idx == 3'd0)
                                    state <= I2C_ACK;
                                else
                                    bit_idx <= bit_idx - 3'd1;
                            end
                        endcase
                    end

                    I2C_ACK: begin
                        case (phase)
                            2'd0: begin
                                i2c_scl_oe <= 1'b1;
                                i2c_sda_oe <= is_read_op ? (~send_nack_reg) : 1'b0;
                                phase      <= 2'd1;
                            end
                            2'd1: begin i2c_scl_oe <= 1'b0; phase <= 2'd2; end
                            2'd2: begin
                                if (!is_read_op)
                                    rx_ack_n <= i2c_sda_i;
                                phase <= 2'd3;
                            end
                            2'd3: begin
                                i2c_scl_oe <= 1'b1;
                                i2c_sda_oe <= 1'b0;
                                state      <= I2C_IDLE;
                                done_flag  <= 1'b1;
                                if (irq_en) i2c_irq_o <= 1'b1;
                            end
                        endcase
                    end

                    default: state <= I2C_IDLE;
                endcase
            end
        end
    end

endmodule
