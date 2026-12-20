// =============================================================================
// Module:  wb_autoseq8
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   8x Programmable Autonomous Sequencer State Machines (SSM0..SSM7) acting
//   as Wishbone B4 Master 2 (`wbm_*`). Executes autonomous peripheral workflows
//   (Timers, GPIO, DMA, I2C, SPI, BLE, LTE, External Wishbone Bus) while the
//   PicoRISC-V CPU remains clock-gated asleep—minimizing CPU wakeups and power.
//
//   Architecture:
//   - 8 independent channels (SSM0..SSM7), 4 micro-instructions each (32 total)
//   - 13-source hardware event matrix (32 kHz RTC, External GPIO/Accelerometer,
//     Timer0/1, DMA, I2C, SPI, BLE, Store-and-Forward, LTE, ExtIRQ, SSM Chain)
//   - Opcodes:
//       0: END        (stop SSM, or wrap to step 0 if loop_en[s]=1)
//       1: WAIT_EVT   (sleep with 0 bus activity until ev_sel pulses)
//       2: WB_WRITE   (Wishbone 32-bit write imm16 -> {region, offset})
//       3: WB_READ    (Wishbone 32-bit read {region, offset} -> acc[s])
//       4: WAIT_MASK  (poll {region, offset} until (rdata & imm16) != 0)
//       5: CMP_WAKE   (if acc[s] >= imm16: wake CPU + IRQ; else loop to step 0 silently!)
//       6: CHAIN_TRIG (trigger target SSM imm16[2:0] via hardware chain event)
//       7: WAKE_CPU   (explicitly wake CPU + assert ssm_irq_o)
//
//   Address Regions (`region[1:0]`):
//       2'b00: 0x0000_0xxx (SRAM)          2'b01: 0x1000_0xxx (LTE Modem)
//       2'b10: 0x2000_0xxx (Peripherals)   2'b11: 0x4000_0xxx (External WB Bus)
//
//   Wishbone Slave CSR Map (Base 0x2000_0B00):
//     0x00 : SSM_EN       [7:0] Channel enable mask (writing 1 resets channel PC=0)
//     0x04 : SSM_LOOP     [7:0] Per-channel auto-loop mask
//     0x08 : SSM_STATUS   [7:0] active_en, [15:8] wake_flags (W1C), [23:16] waiting_evt
//     0x0C : PROG_IDX     [4:0] Instruction slot {ssm[2:0], step[1:0]} (0..31)
//     0x10 : PROG_OP      [2:0] opcode, [6:3] ev_sel, [8:7] region, [20:9] offset[11:0]
//     0x14 : PROG_IMM     [15:0] Immediate data/mask/threshold (commits slot & auto-inc!)
//     0x18 : SSM_SW_TRIG  [7:0] Write 1 to software-trigger chain event on channel s
//     0x1C : SSM_ACC_SEL  [2:0] Select SSM 0..7 to inspect acc & exec_cnt
//     0x20 : SSM_ACC_VAL  [15:0] Selected SSM's last WB_READ acc, [23:16] exec_cnt
// =============================================================================
`timescale 1ns/1ps

module wb_autoseq8 (
    input  wire        clk,
    input  wire        rst_n,

    // Wishbone Slave (CSR Configuration @ 0x2000_0B00)
    input  wire        wbs_cyc_i,
    input  wire        wbs_stb_i,
    input  wire        wbs_we_i,
    input  wire [3:0]  wbs_sel_i,
    input  wire [31:0] wbs_adr_i,
    input  wire [31:0] wbs_dat_i,
    output reg  [31:0] wbs_dat_o,
    output reg         wbs_ack_o,

    // Wishbone Master 2 (Autonomous Bus Control while CPU sleeps)
    output reg         wbm_cyc_o,
    output reg         wbm_stb_o,
    output reg         wbm_we_o,
    output reg  [3:0]  wbm_sel_o,
    output reg  [31:0] wbm_adr_o,
    output reg  [31:0] wbm_dat_o,
    input  wire [31:0] wbm_dat_i,
    input  wire        wbm_ack_i,

    // Hardware Event Inputs (single-cycle pulses or level triggers)
    input  wire        ev_aon_rtc_i,    // 1: 32.768 kHz XTAL RTC tick
    input  wire        ev_gpio_wake_i,  // 2: External GPIO / Accelerometer wakeup
    input  wire        ev_timer0_i,     // 3: Timer 0 match
    input  wire        ev_timer1_i,     // 4: Timer 1 match
    input  wire        ev_dma_i,        // 5: DMA completion
    input  wire        ev_i2c_i,        // 6: I2C done
    input  wire        ev_spi_m_i,      // 7: SPI master done
    input  wire        ev_ble_i,        // 8: BLE beacon/audio event
    input  wire        ev_sf_i,         // 9: Store-and-Forward DTN event
    input  wire        ev_lte_i,        // 10: LTE modem event
    input  wire        ev_ext_irq_i,    // 11: External IRQ pin
    input  wire        ev_gps_1pps_i,   // 13: GPS / 1PPS timing pulse
    input  wire        ev_uart_rx_i,    // 14: Dual UART RX / HAM frame event

    // CPU Wakeup & Interrupt Outputs
    output reg         cpu_wake_req_o,  // Un-gates CPU clock via aon_ulp_ctrl
    output reg         ssm_irq_o        // Interrupt to INTC
);

    // Opcodes
    localparam [2:0] OP_END        = 3'd0;
    localparam [2:0] OP_WAIT_EVT   = 3'd1;
    localparam [2:0] OP_WB_WRITE   = 3'd2;
    localparam [2:0] OP_WB_READ    = 3'd3;
    localparam [2:0] OP_WAIT_MASK  = 3'd4;
    localparam [2:0] OP_CMP_WAKE   = 3'd5;
    localparam [2:0] OP_CHAIN_TRIG = 3'd6;
    localparam [2:0] OP_WAKE_CPU   = 3'd7;

    // 32 Micro-Instructions (8 SSMs x 4 steps)
    reg [20:0] insn_op  [0:31]; // {offset[11:0], region[1:0], ev_sel[3:0], opcode[2:0]}
    reg [15:0] insn_imm [0:31];

    // Per-SSM State (8 channels)
    reg [7:0]  ssm_en;
    reg [7:0]  ssm_loop;
    reg [7:0]  ssm_wake_flags;
    reg [7:0]  ssm_waiting;
    reg [7:0]  ssm_chain_pend;
    reg [1:0]  ssm_pc       [0:7];
    reg [15:0] ssm_acc      [0:7];
    reg [7:0]  ssm_exec_cnt [0:7];

    // Latch external event pulses into per-SSM sticky event bits while SSM is waiting
    reg [7:0]  ssm_ev_latched;

    // Programming & inspection registers
    reg [4:0]  prog_idx;
    reg [20:0] prog_op_buf;
    reg [2:0]  acc_sel;

    // Helper: decode 2-bit region + 12-bit offset into full 32-bit Wishbone address
    function [31:0] decode_addr;
        input [1:0]  reg_id;
        input [11:0] off;
        begin
            case (reg_id)
                2'b00: decode_addr = {20'h00000, off};
                2'b01: decode_addr = {20'h10000, off};
                2'b10: decode_addr = {20'h20000, off};
                2'b11: decode_addr = {20'h40000, off};
            endcase
        end
    endfunction

    // Explicit event bus wire so ev_active() has full IEEE 1364-2001 sensitivity
    wire [12:0] ev_bus = {
        ev_uart_rx_i,
        ev_gps_1pps_i,
        ev_ext_irq_i,
        ev_lte_i,
        ev_sf_i,
        ev_ble_i,
        ev_spi_m_i,
        ev_i2c_i,
        ev_dma_i,
        ev_timer1_i,
        ev_timer0_i,
        ev_gpio_wake_i,
        ev_aon_rtc_i
    };

    // Helper: select event wire for a given 4-bit ev_sel & channel chain bit
    function ev_active;
        input [3:0]  sel;
        input        chain_bit;
        input [12:0] bus;
        begin
            case (sel)
                4'd0:  ev_active = 1'b1;
                4'd1:  ev_active = bus[0];
                4'd2:  ev_active = bus[1];
                4'd3:  ev_active = bus[2];
                4'd4:  ev_active = bus[3];
                4'd5:  ev_active = bus[4];
                4'd6:  ev_active = bus[5];
                4'd7:  ev_active = bus[6];
                4'd8:  ev_active = bus[7];
                4'd9:  ev_active = bus[8];
                4'd10: ev_active = bus[9];
                4'd11: ev_active = bus[10];
                4'd12: ev_active = chain_bit;
                4'd13: ev_active = bus[11];
                4'd14: ev_active = bus[12];
                default: ev_active = 1'b0;
            endcase
        end
    endfunction

    // Pre-decode current instruction for each of the 8 channels (explicit wires -> 0 lint warnings)
    wire [20:0] op_c0 = insn_op[{3'd0, ssm_pc[0]}];
    wire [20:0] op_c1 = insn_op[{3'd1, ssm_pc[1]}];
    wire [20:0] op_c2 = insn_op[{3'd2, ssm_pc[2]}];
    wire [20:0] op_c3 = insn_op[{3'd3, ssm_pc[3]}];
    wire [20:0] op_c4 = insn_op[{3'd4, ssm_pc[4]}];
    wire [20:0] op_c5 = insn_op[{3'd5, ssm_pc[5]}];
    wire [20:0] op_c6 = insn_op[{3'd6, ssm_pc[6]}];
    wire [20:0] op_c7 = insn_op[{3'd7, ssm_pc[7]}];

    wire [7:0] is_wait_op = {
        (op_c7[2:0] == OP_WAIT_EVT),
        (op_c6[2:0] == OP_WAIT_EVT),
        (op_c5[2:0] == OP_WAIT_EVT),
        (op_c4[2:0] == OP_WAIT_EVT),
        (op_c3[2:0] == OP_WAIT_EVT),
        (op_c2[2:0] == OP_WAIT_EVT),
        (op_c1[2:0] == OP_WAIT_EVT),
        (op_c0[2:0] == OP_WAIT_EVT)
    };

    wire [7:0] ev_hit_now = {
        ev_active(op_c7[6:3], ssm_chain_pend[7], ev_bus),
        ev_active(op_c6[6:3], ssm_chain_pend[6], ev_bus),
        ev_active(op_c5[6:3], ssm_chain_pend[5], ev_bus),
        ev_active(op_c4[6:3], ssm_chain_pend[4], ev_bus),
        ev_active(op_c3[6:3], ssm_chain_pend[3], ev_bus),
        ev_active(op_c2[6:3], ssm_chain_pend[2], ev_bus),
        ev_active(op_c1[6:3], ssm_chain_pend[1], ev_bus),
        ev_active(op_c0[6:3], ssm_chain_pend[0], ev_bus)
    };

    // Scheduler FSM
    localparam [1:0] SCH_SCAN = 2'd0;
    localparam [1:0] SCH_EXEC = 2'd1;
    localparam [1:0] SCH_WB   = 2'd2;

    reg [1:0]  sch_state;
    reg [2:0]  cur_ch;
    reg [20:0] cur_op;
    reg [15:0] cur_imm;
    reg        cur_is_poll;

    // Selected channel current instruction & telemetry wires
    wire [20:0] scan_op  = insn_op[{cur_ch, ssm_pc[cur_ch]}];
    wire [15:0] scan_imm = insn_imm[{cur_ch, ssm_pc[cur_ch]}];
    wire [15:0] acc_rd   = ssm_acc[acc_sel];
    wire [7:0]  cnt_rd   = ssm_exec_cnt[acc_sel];

    wire csr_req = wbs_cyc_i && wbs_stb_i && !wbs_ack_o;
    integer i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ssm_en         <= 8'd0;
            ssm_loop       <= 8'd0;
            ssm_wake_flags <= 8'd0;
            ssm_waiting    <= 8'd0;
            ssm_chain_pend <= 8'd0;
            ssm_ev_latched <= 8'd0;
            prog_idx       <= 5'd0;
            prog_op_buf    <= 21'd0;
            acc_sel        <= 3'd0;
            sch_state      <= SCH_SCAN;
            cur_ch         <= 3'd0;
            cur_op         <= 21'd0;
            cur_imm        <= 16'd0;
            cur_is_poll    <= 1'b0;
            wbm_cyc_o      <= 1'b0;
            wbm_stb_o      <= 1'b0;
            wbm_we_o       <= 1'b0;
            wbm_sel_o      <= 4'hF;
            wbm_adr_o      <= 32'd0;
            wbm_dat_o      <= 32'd0;
            cpu_wake_req_o <= 1'b0;
            ssm_irq_o      <= 1'b0;
            wbs_dat_o      <= 32'd0;
            wbs_ack_o      <= 1'b0;
            for (i = 0; i < 8; i = i + 1) begin
                ssm_pc[i]       <= 2'd0;
                ssm_acc[i]      <= 16'd0;
                ssm_exec_cnt[i] <= 8'd0;
            end
            for (i = 0; i < 32; i = i + 1) begin
                insn_op[i]  <= 21'd0;
                insn_imm[i] <= 16'd0;
            end
        end else begin
            cpu_wake_req_o <= 1'b0;
            ssm_irq_o      <= 1'b0;
            wbs_ack_o      <= csr_req;

            // Continuously latch incoming event pulses for enabled channels waiting on WAIT_EVT
            ssm_ev_latched <= ssm_ev_latched | (ssm_en & is_wait_op & ev_hit_now);

            // =================================================================
            // Wishbone Slave CSR Interface
            // =================================================================
            if (csr_req) begin
                if (wbs_we_i) begin
                    case (wbs_adr_i[5:2])
                        4'h0: begin
                            // Newly enabled channels start cleanly at PC = 0
                            for (i = 0; i < 8; i = i + 1) begin
                                if (wbs_dat_i[i] && !ssm_en[i]) begin
                                    ssm_pc[i]          <= 2'd0;
                                    ssm_ev_latched[i]  <= 1'b0;
                                    ssm_chain_pend[i]  <= 1'b0;
                                    ssm_waiting[i]     <= 1'b0;
                                end
                            end
                            ssm_en <= wbs_dat_i[7:0];
                        end
                        4'h1: ssm_loop <= wbs_dat_i[7:0];
                        4'h2: ssm_wake_flags <= ssm_wake_flags & (~wbs_dat_i[15:8]);
                        4'h3: prog_idx       <= wbs_dat_i[4:0];
                        4'h4: prog_op_buf    <= wbs_dat_i[20:0];
                        4'h5: begin
                            insn_op[prog_idx]  <= prog_op_buf;
                            insn_imm[prog_idx] <= wbs_dat_i[15:0];
                            prog_idx           <= prog_idx + 5'd1;
                        end
                        4'h6: ssm_chain_pend <= ssm_chain_pend | wbs_dat_i[7:0];
                        4'h7: acc_sel        <= wbs_dat_i[2:0];
                        default: ;
                    endcase
                end else begin
                    case (wbs_adr_i[5:2])
                        4'h0: wbs_dat_o <= {24'd0, ssm_en};
                        4'h1: wbs_dat_o <= {24'd0, ssm_loop};
                        4'h2: wbs_dat_o <= {8'd0, ssm_waiting, ssm_wake_flags, ssm_en};
                        4'h3: wbs_dat_o <= {27'd0, prog_idx};
                        4'h7: wbs_dat_o <= {29'd0, acc_sel};
                        4'h8: wbs_dat_o <= {8'd0, cnt_rd, acc_rd};
                        default: wbs_dat_o <= 32'd0;
                    endcase
                end
            end

            // =================================================================
            // 8-Channel Round-Robin Autonomous Sequencer Execution Engine
            // =================================================================
            case (sch_state)
                SCH_SCAN: begin
                    wbm_cyc_o <= 1'b0;
                    wbm_stb_o <= 1'b0;
                    if (ssm_en[cur_ch]) begin
                        cur_op    <= scan_op;
                        cur_imm   <= scan_imm;
                        sch_state <= SCH_EXEC;
                    end else begin
                        cur_ch <= cur_ch + 3'd1;
                    end
                end

                SCH_EXEC: begin
                    case (cur_op[2:0])
                        OP_END: begin
                            ssm_waiting[cur_ch] <= 1'b0;
                            if (ssm_loop[cur_ch])
                                ssm_pc[cur_ch] <= 2'd0;
                            else
                                ssm_en[cur_ch] <= 1'b0;
                            cur_ch    <= cur_ch + 3'd1;
                            sch_state <= SCH_SCAN;
                        end

                        OP_WAIT_EVT: begin
                            if (ssm_ev_latched[cur_ch] || ev_hit_now[cur_ch]) begin
                                ssm_ev_latched[cur_ch] <= 1'b0;
                                ssm_chain_pend[cur_ch] <= 1'b0;
                                ssm_waiting[cur_ch]    <= 1'b0;
                                ssm_pc[cur_ch]         <= ssm_pc[cur_ch] + 2'd1;
                                ssm_exec_cnt[cur_ch]   <= ssm_exec_cnt[cur_ch] + 8'd1;
                            end else begin
                                ssm_waiting[cur_ch] <= 1'b1;
                            end
                            cur_ch    <= cur_ch + 3'd1;
                            sch_state <= SCH_SCAN;
                        end

                        OP_WB_WRITE: begin
                            wbm_cyc_o   <= 1'b1;
                            wbm_stb_o   <= 1'b1;
                            wbm_we_o    <= 1'b1;
                            wbm_sel_o   <= 4'hF;
                            wbm_adr_o   <= decode_addr(cur_op[8:7], cur_op[20:9]);
                            wbm_dat_o   <= {16'd0, cur_imm};
                            cur_is_poll <= 1'b0;
                            sch_state   <= SCH_WB;
                        end

                        OP_WB_READ, OP_WAIT_MASK: begin
                            wbm_cyc_o   <= 1'b1;
                            wbm_stb_o   <= 1'b1;
                            wbm_we_o    <= 1'b0;
                            wbm_sel_o   <= 4'hF;
                            wbm_adr_o   <= decode_addr(cur_op[8:7], cur_op[20:9]);
                            cur_is_poll <= (cur_op[2:0] == OP_WAIT_MASK);
                            sch_state   <= SCH_WB;
                        end

                        OP_CMP_WAKE: begin
                            if (ssm_acc[cur_ch] >= cur_imm) begin
                                ssm_wake_flags[cur_ch] <= 1'b1;
                                cpu_wake_req_o         <= 1'b1;
                                ssm_irq_o              <= 1'b1;
                                ssm_pc[cur_ch]         <= ssm_pc[cur_ch] + 2'd1;
                            end else begin
                                // Below threshold: stay silent, keep CPU asleep, loop back!
                                if (ssm_loop[cur_ch])
                                    ssm_pc[cur_ch] <= 2'd0;
                                else
                                    ssm_en[cur_ch] <= 1'b0;
                            end
                            ssm_exec_cnt[cur_ch] <= ssm_exec_cnt[cur_ch] + 8'd1;
                            cur_ch               <= cur_ch + 3'd1;
                            sch_state            <= SCH_SCAN;
                        end

                        OP_CHAIN_TRIG: begin
                            ssm_chain_pend[cur_imm[2:0]] <= 1'b1;
                            ssm_pc[cur_ch]               <= ssm_pc[cur_ch] + 2'd1;
                            ssm_exec_cnt[cur_ch]         <= ssm_exec_cnt[cur_ch] + 8'd1;
                            cur_ch                       <= cur_ch + 3'd1;
                            sch_state                    <= SCH_SCAN;
                        end

                        OP_WAKE_CPU: begin
                            ssm_wake_flags[cur_ch] <= 1'b1;
                            cpu_wake_req_o         <= 1'b1;
                            ssm_irq_o              <= 1'b1;
                            ssm_pc[cur_ch]         <= ssm_pc[cur_ch] + 2'd1;
                            ssm_exec_cnt[cur_ch]   <= ssm_exec_cnt[cur_ch] + 8'd1;
                            cur_ch                 <= cur_ch + 3'd1;
                            sch_state              <= SCH_SCAN;
                        end

                        default: begin
                            cur_ch    <= cur_ch + 3'd1;
                            sch_state <= SCH_SCAN;
                        end
                    endcase
                end

                SCH_WB: begin
                    if (wbm_ack_i) begin
                        wbm_cyc_o <= 1'b0;
                        wbm_stb_o <= 1'b0;
                        wbm_we_o  <= 1'b0;
                        if (!wbm_we_o) begin
                            ssm_acc[cur_ch] <= wbm_dat_i[15:0];
                            if (!cur_is_poll || ((wbm_dat_i[15:0] & cur_imm) != 16'd0)) begin
                                ssm_pc[cur_ch]       <= ssm_pc[cur_ch] + 2'd1;
                                ssm_exec_cnt[cur_ch] <= ssm_exec_cnt[cur_ch] + 8'd1;
                            end
                        end else begin
                            ssm_pc[cur_ch]       <= ssm_pc[cur_ch] + 2'd1;
                            ssm_exec_cnt[cur_ch] <= ssm_exec_cnt[cur_ch] + 8'd1;
                        end
                        cur_ch    <= cur_ch + 3'd1;
                        sch_state <= SCH_SCAN;
                    end
                end

                default: sch_state <= SCH_SCAN;
            endcase
        end
    end

endmodule
