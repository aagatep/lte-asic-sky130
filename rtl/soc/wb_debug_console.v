// =============================================================================
// Module:  wb_debug_console
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   Lightweight Wishbone Debug Console & Firmware Test Status Register.
//   Registers:
//     0x00 : PUTCHAR [7:0]  Write ASCII byte (prints in RTL sim; readable status)
//     0x04 : TEST_RESULT    Firmware writes 0x600D_0001 (PASS) or 0xBAD0_xxxx (FAIL)
// =============================================================================
`timescale 1ns/1ps

module wb_debug_console (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    output reg  [7:0]  last_char_o,
    output reg  [31:0] test_result_o,
    output reg         test_done_o
);

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_char_o   <= 8'd0;
            test_result_o <= 32'd0;
            test_done_o   <= 1'b0;
            wb_dat_o      <= 32'd0;
            wb_ack_o      <= 1'b0;
        end else begin
            wb_ack_o <= req;
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[3:2])
                        2'h0: begin
                            last_char_o <= wb_dat_i[7:0];
`ifndef SYNTHESIS
                            $write("%c", wb_dat_i[7:0]);
`endif
                        end
                        2'h1: begin
                            test_result_o <= wb_dat_i;
                            test_done_o   <= 1'b1;
                        end
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[3:2])
                        2'h0: wb_dat_o <= {24'd0, last_char_o};
                        2'h1: wb_dat_o <= test_result_o;
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
