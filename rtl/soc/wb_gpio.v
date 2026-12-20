// =============================================================================
// Module:  wb_gpio
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   16-bit Bidirectional Wishbone B4 GPIO Controller with rising-edge IRQ.
//   Registers (word-aligned):
//     0x00 : DATA_OUT  [15:0] Output value
//     0x04 : DATA_IN   [15:0] Synchronized pad input value (RO)
//     0x08 : DIR       [15:0] Direction (1 = output, 0 = input)
//     0x0C : IRQ_EN    [15:0] Per-pin interrupt enable
//     0x10 : IRQ_RISE  [15:0] 1 = rising edge trigger, 0 = high level trigger
//     0x14 : IRQ_STAT  [15:0] Pending interrupt flags (Write-1-to-Clear)
// =============================================================================
`timescale 1ns/1ps

module wb_gpio #(
    parameter WIDTH = 16
)(
    input  wire             clk,
    input  wire             rst_n,

    // Wishbone Slave
    input  wire             wb_cyc_i,
    input  wire             wb_stb_i,
    input  wire             wb_we_i,
    input  wire [3:0]       wb_sel_i,
    input  wire [31:0]      wb_adr_i,
    input  wire [31:0]      wb_dat_i,
    output reg  [31:0]      wb_dat_o,
    output reg              wb_ack_o,

    // GPIO Pad Signals
    input  wire [WIDTH-1:0] gpio_in,
    output reg  [WIDTH-1:0] gpio_out,
    output reg  [WIDTH-1:0] gpio_oe,

    // Interrupt Output
    output wire             gpio_irq_o
);

    reg [WIDTH-1:0] in_sync0;
    reg [WIDTH-1:0] in_sync1;
    reg [WIDTH-1:0] in_prev;
    reg [WIDTH-1:0] irq_en;
    reg [WIDTH-1:0] irq_rise;
    reg [WIDTH-1:0] irq_stat;

    wire [WIDTH-1:0] rise_det = in_sync1 & (~in_prev);
    wire [WIDTH-1:0] trig_vec = (irq_rise & rise_det) | ((~irq_rise) & in_sync1);

    assign gpio_irq_o = |(irq_stat & irq_en);

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            in_sync0 <= {WIDTH{1'b0}};
            in_sync1 <= {WIDTH{1'b0}};
            in_prev  <= {WIDTH{1'b0}};
            gpio_out <= {WIDTH{1'b0}};
            gpio_oe  <= {WIDTH{1'b0}};
            irq_en   <= {WIDTH{1'b0}};
            irq_rise <= {WIDTH{1'b1}};
            irq_stat <= {WIDTH{1'b0}};
            wb_dat_o <= 32'd0;
            wb_ack_o <= 1'b0;
        end else begin
            in_sync0 <= gpio_in;
            in_sync1 <= in_sync0;
            in_prev  <= in_sync1;

            // Latch interrupts
            irq_stat <= irq_stat | (trig_vec & irq_en);

            wb_ack_o <= req;
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: gpio_out <= wb_dat_i[WIDTH-1:0];
                        4'h2: gpio_oe  <= wb_dat_i[WIDTH-1:0];
                        4'h3: irq_en   <= wb_dat_i[WIDTH-1:0];
                        4'h4: irq_rise <= wb_dat_i[WIDTH-1:0];
                        4'h5: irq_stat <= (irq_stat & (~wb_dat_i[WIDTH-1:0])) | (trig_vec & irq_en);
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {{(32-WIDTH){1'b0}}, gpio_out};
                        4'h1: wb_dat_o <= {{(32-WIDTH){1'b0}}, in_sync1};
                        4'h2: wb_dat_o <= {{(32-WIDTH){1'b0}}, gpio_oe};
                        4'h3: wb_dat_o <= {{(32-WIDTH){1'b0}}, irq_en};
                        4'h4: wb_dat_o <= {{(32-WIDTH){1'b0}}, irq_rise};
                        4'h5: wb_dat_o <= {{(32-WIDTH){1'b0}}, irq_stat};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
