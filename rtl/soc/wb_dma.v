// =============================================================================
// Module:  wb_dma
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   2-Channel Wishbone B4 Master DMA Controller for zero-CPU-overhead transfers
//   (SRAM <-> SRAM, SRAM -> LTE TX FIFO, LTE RX FIFO -> SRAM, External WB).
//   Registers:
//     CH0: 0x00 SRC_ADDR, 0x04 DST_ADDR, 0x08 LEN (transfers), 0x0C CTRL
//     CH1: 0x10 SRC_ADDR, 0x14 DST_ADDR, 0x18 LEN (transfers), 0x1C CTRL
//     0x20 STATUS: [0] ch0_busy, [1] ch0_done, [2] ch1_busy, [3] ch1_done (W1C done)
//   CTRL bits:
//     [0] start (write 1 to launch)
//     [1] src_inc (1 = increment source address)
//     [2] dst_inc (1 = increment destination address)
//     [3] width_word (1 = 32-bit word step +4, 0 = 8-bit byte step +1)
//     [4] irq_en
// =============================================================================
`timescale 1ns/1ps

module wb_dma (
    input  wire        clk,
    input  wire        rst_n,

    // Wishbone Slave (CSR Configuration)
    input  wire        wbs_cyc_i,
    input  wire        wbs_stb_i,
    input  wire        wbs_we_i,
    input  wire [3:0]  wbs_sel_i,
    input  wire [31:0] wbs_adr_i,
    input  wire [31:0] wbs_dat_i,
    output reg  [31:0] wbs_dat_o,
    output reg         wbs_ack_o,

    // Wishbone Master (Data Movement)
    output reg         wbm_cyc_o,
    output reg         wbm_stb_o,
    output reg         wbm_we_o,
    output reg  [3:0]  wbm_sel_o,
    output reg  [31:0] wbm_adr_o,
    output reg  [31:0] wbm_dat_o,
    input  wire [31:0] wbm_dat_i,
    input  wire        wbm_ack_i,

    // Interrupt pulse on completion
    output reg         dma_irq_o
);

    // Channel 0 & 1 configuration registers
    reg [31:0] ch_src   [0:1];
    reg [31:0] ch_dst   [0:1];
    reg [15:0] ch_len   [0:1];
    reg [3:0]  ch_cfg   [0:1]; // {irq_en, word_mode, dst_inc, src_inc}
    reg [1:0]  ch_start;
    reg [1:0]  ch_done;

    // Master FSM
    localparam [1:0] DMA_IDLE  = 2'd0;
    localparam [1:0] DMA_READ  = 2'd1;
    localparam [1:0] DMA_WRITE = 2'd2;

    reg [1:0]  state;
    reg        act_ch;
    reg [31:0] cur_src;
    reg [31:0] cur_dst;
    reg [15:0] rem_cnt;
    reg [31:0] rd_buf;

    wire [3:0] act_cfg = ch_cfg[act_ch];
    wire       act_word = act_cfg[2];
    wire       act_dinc = act_cfg[1];
    wire       act_sinc = act_cfg[0];
    wire       act_irqe = act_cfg[3];

    wire [1:0] src_boff = cur_src[1:0];
    wire [1:0] dst_boff = cur_dst[1:0];
    wire [7:0] extracted_byte = (wbm_dat_i >> {src_boff, 3'b000}) & 8'hFF;

    wire csr_req = wbs_cyc_i && wbs_stb_i && !wbs_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ch_src[0] <= 32'd0; ch_src[1] <= 32'd0;
            ch_dst[0] <= 32'd0; ch_dst[1] <= 32'd0;
            ch_len[0] <= 16'd0; ch_len[1] <= 16'd0;
            ch_cfg[0] <= 4'd0;  ch_cfg[1] <= 4'd0;
            ch_start  <= 2'b00;
            ch_done   <= 2'b00;
            wbs_dat_o <= 32'd0;
            wbs_ack_o <= 1'b0;
            state     <= DMA_IDLE;
            act_ch    <= 1'b0;
            cur_src   <= 32'd0;
            cur_dst   <= 32'd0;
            rem_cnt   <= 16'd0;
            rd_buf    <= 32'd0;
            wbm_cyc_o <= 1'b0;
            wbm_stb_o <= 1'b0;
            wbm_we_o  <= 1'b0;
            wbm_sel_o <= 4'hF;
            wbm_adr_o <= 32'd0;
            wbm_dat_o <= 32'd0;
            dma_irq_o <= 1'b0;
        end else begin
            dma_irq_o <= 1'b0;
            wbs_ack_o <= csr_req;

            // CSR Read/Write
            if (csr_req) begin
                if (wbs_we_i) begin
                    case (wbs_adr_i[5:2])
                        4'h0: ch_src[0] <= wbs_dat_i;
                        4'h1: ch_dst[0] <= wbs_dat_i;
                        4'h2: ch_len[0] <= wbs_dat_i[15:0];
                        4'h3: begin
                            ch_cfg[0] <= wbs_dat_i[4:1];
                            if (wbs_dat_i[0]) begin
                                ch_start[0] <= 1'b1;
                                ch_done[0]  <= 1'b0;
                            end
                        end
                        4'h4: ch_src[1] <= wbs_dat_i;
                        4'h5: ch_dst[1] <= wbs_dat_i;
                        4'h6: ch_len[1] <= wbs_dat_i[15:0];
                        4'h7: begin
                            ch_cfg[1] <= wbs_dat_i[4:1];
                            if (wbs_dat_i[0]) begin
                                ch_start[1] <= 1'b1;
                                ch_done[1]  <= 1'b0;
                            end
                        end
                        4'h8: begin
                            if (wbs_dat_i[1]) ch_done[0] <= 1'b0;
                            if (wbs_dat_i[3]) ch_done[1] <= 1'b0;
                        end
                        default: ;
                    endcase
                end else begin
                    case (wbs_adr_i[5:2])
                        4'h0: wbs_dat_o <= ch_src[0];
                        4'h1: wbs_dat_o <= ch_dst[0];
                        4'h2: wbs_dat_o <= {16'd0, ch_len[0]};
                        4'h3: wbs_dat_o <= {27'd0, ch_cfg[0], ch_start[0]};
                        4'h4: wbs_dat_o <= ch_src[1];
                        4'h5: wbs_dat_o <= ch_dst[1];
                        4'h6: wbs_dat_o <= {16'd0, ch_len[1]};
                        4'h7: wbs_dat_o <= {27'd0, ch_cfg[1], ch_start[1]};
                        4'h8: wbs_dat_o <= {28'd0, ch_done[1], (state != DMA_IDLE && act_ch == 1'b1),
                                            ch_done[0], (state != DMA_IDLE && act_ch == 1'b0)};
                        default: wbs_dat_o <= 32'd0;
                    endcase
                end
            end

            // DMA Engine Master FSM
            case (state)
                DMA_IDLE: begin
                    wbm_cyc_o <= 1'b0;
                    wbm_stb_o <= 1'b0;
                    if (ch_start[0] && ch_len[0] != 16'd0) begin
                        act_ch      <= 1'b0;
                        ch_start[0] <= 1'b0;
                        cur_src     <= ch_src[0];
                        cur_dst     <= ch_dst[0];
                        rem_cnt     <= ch_len[0];
                        wbm_cyc_o   <= 1'b1;
                        wbm_stb_o   <= 1'b1;
                        wbm_we_o    <= 1'b0;
                        wbm_sel_o   <= 4'hF;
                        wbm_adr_o   <= {ch_src[0][31:2], 2'b00};
                        state       <= DMA_READ;
                    end else if (ch_start[1] && ch_len[1] != 16'd0) begin
                        act_ch      <= 1'b1;
                        ch_start[1] <= 1'b0;
                        cur_src     <= ch_src[1];
                        cur_dst     <= ch_dst[1];
                        rem_cnt     <= ch_len[1];
                        wbm_cyc_o   <= 1'b1;
                        wbm_stb_o   <= 1'b1;
                        wbm_we_o    <= 1'b0;
                        wbm_sel_o   <= 4'hF;
                        wbm_adr_o   <= {ch_src[1][31:2], 2'b00};
                        state       <= DMA_READ;
                    end
                end

                DMA_READ: begin
                    if (wbm_ack_i) begin
                        rd_buf    <= wbm_dat_i;
                        wbm_cyc_o <= 1'b1;
                        wbm_stb_o <= 1'b1;
                        wbm_we_o  <= 1'b1;
                        wbm_adr_o <= {cur_dst[31:2], 2'b00};
                        if (act_word) begin
                            wbm_sel_o <= 4'hF;
                            wbm_dat_o <= wbm_dat_i;
                        end else begin
                            wbm_sel_o <= (4'b0001 << dst_boff);
                            wbm_dat_o <= {4{extracted_byte}};
                        end
                        state <= DMA_WRITE;
                    end
                end

                DMA_WRITE: begin
                    if (wbm_ack_i) begin
                        if (rem_cnt == 16'd1) begin
                            wbm_cyc_o       <= 1'b0;
                            wbm_stb_o       <= 1'b0;
                            wbm_we_o        <= 1'b0;
                            ch_done[act_ch] <= 1'b1;
                            if (act_irqe)
                                dma_irq_o <= 1'b1;
                            state <= DMA_IDLE;
                        end else begin
                            rem_cnt   <= rem_cnt - 16'd1;
                            cur_src   <= act_sinc ? (cur_src + (act_word ? 32'd4 : 32'd1)) : cur_src;
                            cur_dst   <= act_dinc ? (cur_dst + (act_word ? 32'd4 : 32'd1)) : cur_dst;
                            wbm_cyc_o <= 1'b1;
                            wbm_stb_o <= 1'b1;
                            wbm_we_o  <= 1'b0;
                            wbm_sel_o <= 4'hF;
                            wbm_adr_o <= act_sinc
                                         ? ((cur_src + (act_word ? 32'd4 : 32'd1)) & 32'hFFFF_FFFC)
                                         : {cur_src[31:2], 2'b00};
                            state <= DMA_READ;
                        end
                    end
                end

                default: state <= DMA_IDLE;
            endcase
        end
    end

endmodule
