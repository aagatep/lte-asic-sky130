// =============================================================================
// Module:  wb_intc
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   16-Source Wishbone B4 Interrupt Controller (PLIC-Lite).
//   Latches single-cycle or level IRQ pulses cleanly and asserts `cpu_irq_o`.
//   Registers:
//     0x00 : PENDING   [15:0] Latched raw pending interrupts (RO)
//     0x04 : ENABLE    [15:0] Per-source interrupt enable mask (R/W)
//     0x08 : ACTIVE    [15:0] PENDING & ENABLE (RO)
//     0x0C : ACK       [15:0] Write-1-to-Clear pending bits (W1C)
//     0x10 : GLOBAL_EN [0]    Global interrupt enable (R/W)
//     0x14 : CLAIM_ID  [4:0]  Lowest active IRQ index (0..15, 31 if none) (RO)
// =============================================================================
`timescale 1ns/1ps

module wb_intc #(
    parameter N_IRQS = 16
)(
    input  wire              clk,
    input  wire              rst_n,

    // Wishbone Slave
    input  wire              wb_cyc_i,
    input  wire              wb_stb_i,
    input  wire              wb_we_i,
    input  wire [3:0]        wb_sel_i,
    input  wire [31:0]       wb_adr_i,
    input  wire [31:0]       wb_dat_i,
    output reg  [31:0]       wb_dat_o,
    output reg               wb_ack_o,

    // Interrupt Sources & CPU Interrupt Output
    input  wire [N_IRQS-1:0] irq_src_i,
    output wire              cpu_irq_o
);

    reg [N_IRQS-1:0] pending;
    reg [N_IRQS-1:0] enable;
    reg              global_en;

    wire [N_IRQS-1:0] active = pending & enable;
    assign cpu_irq_o = global_en & (|active);

    // Priority encoder (lowest index = highest priority)
    reg [4:0] claim_id;
    integer i;
    always @(*) begin
        claim_id = 5'd31;
        for (i = N_IRQS - 1; i >= 0; i = i - 1) begin
            if (active[i])
                claim_id = i[4:0];
        end
    end

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pending   <= {N_IRQS{1'b0}};
            enable    <= {N_IRQS{1'b0}};
            global_en <= 1'b0;
            wb_dat_o  <= 32'd0;
            wb_ack_o  <= 1'b0;
        end else begin
            // Latch incoming IRQ pulses
            pending  <= pending | irq_src_i;
            wb_ack_o <= req;

            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h1: enable    <= wb_dat_i[N_IRQS-1:0];
                        4'h3: pending   <= (pending & (~wb_dat_i[N_IRQS-1:0])) | irq_src_i;
                        4'h4: global_en <= wb_dat_i[0];
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {{(32-N_IRQS){1'b0}}, pending};
                        4'h1: wb_dat_o <= {{(32-N_IRQS){1'b0}}, enable};
                        4'h2: wb_dat_o <= {{(32-N_IRQS){1'b0}}, active};
                        4'h4: wb_dat_o <= {31'd0, global_en};
                        4'h5: wb_dat_o <= {27'd0, claim_id};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
