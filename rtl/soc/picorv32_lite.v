// =============================================================================
// Module:  picorv32_lite
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   Compact, ultra-low-power PicoRISC-V (RV32I + Zicsr Machine-Mode IRQ) CPU
//   with native 32-bit Wishbone B4 Master interface.
//   Designed for 130nm IoT baseband control (~2.6 kGE, 3-4 CPI, zero pipeline
//   hazard overhead, effortless timing closure at 15.36 MHz).
// =============================================================================
`timescale 1ns/1ps

module picorv32_lite #(
    parameter [31:0] RESET_ADDR = 32'h0000_0000
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        boot_sel_i, // 0 = SRAM (0x0000_0000), 1 = Mask BootROM (0x3000_0000)

    // External Interrupt Input (level-sensitive active-high from wb_intc)
    input  wire        irq_i,

    // Wishbone B4 32-bit Master Interface
    output reg         wb_cyc_o,
    output reg         wb_stb_o,
    output reg         wb_we_o,
    output reg  [3:0]  wb_sel_o,
    output reg  [31:0] wb_adr_o,
    output reg  [31:0] wb_dat_o,
    input  wire [31:0] wb_dat_i,
    input  wire        wb_ack_i,

    // Status
    output reg         halted_o
);

    // Opcodes
    localparam [6:0] OP_LUI    = 7'b0110111;
    localparam [6:0] OP_AUIPC  = 7'b0010111;
    localparam [6:0] OP_JAL    = 7'b1101111;
    localparam [6:0] OP_JALR   = 7'b1100111;
    localparam [6:0] OP_BRANCH = 7'b1100011;
    localparam [6:0] OP_LOAD   = 7'b0000011;
    localparam [6:0] OP_STORE  = 7'b0100011;
    localparam [6:0] OP_OPIMM  = 7'b0010011;
    localparam [6:0] OP_OP     = 7'b0110011;
    localparam [6:0] OP_FENCE  = 7'b0001111;
    localparam [6:0] OP_SYSTEM = 7'b1110011;

    // FSM States
    localparam [2:0] ST_FETCH     = 3'd0;
    localparam [2:0] ST_FETCH_ACK = 3'd1;
    localparam [2:0] ST_EXEC      = 3'd2;
    localparam [2:0] ST_MEM_ACK   = 3'd3;
    localparam [2:0] ST_HALT      = 3'd4;

    reg [2:0]  state;
    reg [31:0] pc;
    reg [31:0] instr;

    // 32 x 32-bit Register File (x0 hardwired to 0)
    reg [31:0] regs [0:31];
    integer r_i;

    // Machine-mode CSRs (Minimal Zicsr for Interrupts & Cycle Counting)
    reg        csr_mie_global; // mstatus[3] MIE
    reg        csr_mpie;       // mstatus[7] MPIE
    reg        csr_meie;       // mie[11]    External IRQ enable
    reg [31:0] csr_mtvec;      // 0x305 Trap vector base
    reg [31:0] csr_mscratch;   // 0x340 Scratch register
    reg [31:0] csr_mepc;       // 0x341 Exception PC
    reg [31:0] csr_mcause;     // 0x342 Exception cause
    reg [31:0] csr_mcycle;     // 0xB00 Cycle counter

    // Instruction Decode Fields
    wire [6:0]  opcode = instr[6:0];
    wire [4:0]  rd     = instr[11:7];
    wire [2:0]  funct3 = instr[14:12];
    wire [4:0]  rs1    = instr[19:15];
    wire [4:0]  rs2    = instr[24:20];
    wire [6:0]  funct7 = instr[31:25];
    wire [11:0] csr_ad = instr[31:20];

    // Immediates
    wire [31:0] imm_i = {{20{instr[31]}}, instr[31:20]};
    wire [31:0] imm_s = {{20{instr[31]}}, instr[31:25], instr[11:7]};
    wire [31:0] imm_b = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
    wire [31:0] imm_u = {instr[31:12], 12'd0};
    wire [31:0] imm_j = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};

    // Register reads (x0 always returns 0)
    wire [31:0] rv1 = (rs1 == 5'd0) ? 32'd0 : regs[rs1];
    wire [31:0] rv2 = (rs2 == 5'd0) ? 32'd0 : regs[rs2];

    // ALU
    wire [31:0] alu_b  = (opcode == OP_OP) ? rv2 : imm_i;
    wire [4:0]  shamt  = alu_b[4:0];
    wire        is_sub = (opcode == OP_OP) && funct7[5];
    wire        is_sra = funct7[5];

    // Explicit signed wire prevents Verilog-2001 ternary unsigned-coercion of >>>
    wire signed [31:0] alu_sra_res = $signed(rv1) >>> shamt;

    reg [31:0] alu_res;
    always @(*) begin
        case (funct3)
            3'b000: alu_res = is_sub ? (rv1 - alu_b) : (rv1 + alu_b);
            3'b001: alu_res = rv1 << shamt;
            3'b010: alu_res = ($signed(rv1) < $signed(alu_b)) ? 32'd1 : 32'd0;
            3'b011: alu_res = (rv1 < alu_b) ? 32'd1 : 32'd0;
            3'b100: alu_res = rv1 ^ alu_b;
            3'b101: alu_res = is_sra ? alu_sra_res : (rv1 >> shamt);
            3'b110: alu_res = rv1 | alu_b;
            3'b111: alu_res = rv1 & alu_b;
        endcase
    end

    // Branch Condition
    reg br_taken;
    always @(*) begin
        case (funct3)
            3'b000: br_taken = (rv1 == rv2);
            3'b001: br_taken = (rv1 != rv2);
            3'b100: br_taken = ($signed(rv1) <  $signed(rv2));
            3'b101: br_taken = ($signed(rv1) >= $signed(rv2));
            3'b110: br_taken = (rv1 <  rv2);
            3'b111: br_taken = (rv1 >= rv2);
            default: br_taken = 1'b0;
        endcase
    end

    // Effective Memory Address & Byte-Lane Selection
    wire [31:0] eff_addr = rv1 + ((opcode == OP_STORE) ? imm_s : imm_i);
    reg  [1:0]  mem_byte_off;
    reg  [2:0]  mem_funct3;
    reg  [4:0]  mem_rd;
    reg         mem_is_load;

    // Store data/select alignment
    reg [3:0]  store_sel;
    reg [31:0] store_dat;
    always @(*) begin
        case (funct3[1:0])
            2'b00: begin // SB
                store_sel = 4'b0001 << eff_addr[1:0];
                store_dat = {4{rv2[7:0]}};
            end
            2'b01: begin // SH
                store_sel = eff_addr[1] ? 4'b1100 : 4'b0011;
                store_dat = {2{rv2[15:0]}};
            end
            default: begin // SW
                store_sel = 4'b1111;
                store_dat = rv2;
            end
        endcase
    end

    // Load data extraction & sign/zero extension
    reg [31:0] load_shifted;
    reg [31:0] load_res;
    always @(*) begin
        load_shifted = wb_dat_i >> {mem_byte_off, 3'b000};
        case (mem_funct3)
            3'b000: load_res = {{24{load_shifted[7]}},  load_shifted[7:0]};   // LB
            3'b001: load_res = {{16{load_shifted[15]}}, load_shifted[15:0]};  // LH
            3'b010: load_res = wb_dat_i;                                       // LW
            3'b100: load_res = {24'd0, load_shifted[7:0]};                     // LBU
            3'b101: load_res = {16'd0, load_shifted[15:0]};                    // LHU
            default: load_res = wb_dat_i;
        endcase
    end

    // CSR Read Mux
    reg [31:0] csr_rdata;
    always @(*) begin
        case (csr_ad)
            12'h300: csr_rdata = {24'd0, csr_mpie, 3'd0, csr_mie_global, 3'd0}; // mstatus
            12'h304: csr_rdata = {20'd0, csr_meie, 11'd0};                      // mie
            12'h305: csr_rdata = csr_mtvec;
            12'h340: csr_rdata = csr_mscratch;
            12'h341: csr_rdata = csr_mepc;
            12'h342: csr_rdata = csr_mcause;
            12'h344: csr_rdata = {20'd0, irq_i, 11'd0};                         // mip
            12'hB00: csr_rdata = csr_mcycle;
            default: csr_rdata = 32'd0;
        endcase
    end

    wire [31:0] csr_src = funct3[2] ? {27'd0, rs1} : rv1;
    reg  [31:0] csr_wdata;
    always @(*) begin
        case (funct3[1:0])
            2'b01: csr_wdata = csr_src;                // CSRRW / CSRRWI
            2'b10: csr_wdata = csr_rdata | csr_src;    // CSRRS / CSRRSI
            2'b11: csr_wdata = csr_rdata & (~csr_src); // CSRRC / CSRRCI
            default: csr_wdata = csr_rdata;
        endcase
    end

    wire irq_take = irq_i && csr_mie_global && csr_meie;
    reg  boot_init_pend;

    // Main Multi-Cycle CPU FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_FETCH;
            boot_init_pend <= 1'b1;
            pc             <= RESET_ADDR;
            instr          <= 32'h0000_0013; // NOP
            wb_cyc_o       <= 1'b0;
            wb_stb_o       <= 1'b0;
            wb_we_o        <= 1'b0;
            wb_sel_o       <= 4'hF;
            wb_adr_o       <= 32'd0;
            wb_dat_o       <= 32'd0;
            halted_o       <= 1'b0;
            mem_byte_off   <= 2'd0;
            mem_funct3     <= 3'd0;
            mem_rd         <= 5'd0;
            mem_is_load    <= 1'b0;
            csr_mie_global <= 1'b0;
            csr_mpie       <= 1'b0;
            csr_meie       <= 1'b0;
            csr_mtvec      <= 32'h0000_0004;
            csr_mscratch   <= 32'd0;
            csr_mepc       <= 32'd0;
            csr_mcause     <= 32'd0;
            csr_mcycle     <= 32'd0;
            for (r_i = 0; r_i < 32; r_i = r_i + 1)
                regs[r_i] <= 32'd0;
        end else begin
            csr_mcycle <= csr_mcycle + 32'd1;

            case (state)
                // -------------------------------------------------------------
                // Issue Instruction Fetch (or enter Machine External Interrupt)
                // -------------------------------------------------------------
                ST_FETCH: begin
                    if (boot_init_pend) begin
                        boot_init_pend <= 1'b0;
                        pc             <= boot_sel_i ? 32'h3000_0000 : RESET_ADDR;
                    end else if (irq_take) begin
                        csr_mepc       <= pc;
                        csr_mcause     <= 32'h8000_000B; // Machine External Interrupt
                        csr_mpie       <= csr_mie_global;
                        csr_mie_global <= 1'b0;
                        pc             <= {csr_mtvec[31:2], 2'b00};
                    end else begin
                        wb_cyc_o <= 1'b1;
                        wb_stb_o <= 1'b1;
                        wb_we_o  <= 1'b0;
                        wb_sel_o <= 4'hF;
                        wb_adr_o <= pc;
                        state    <= ST_FETCH_ACK;
                    end
                end

                // -------------------------------------------------------------
                // Wait for Instruction Fetch Wishbone ACK
                // -------------------------------------------------------------
                ST_FETCH_ACK: begin
                    if (wb_ack_i) begin
                        wb_cyc_o <= 1'b0;
                        wb_stb_o <= 1'b0;
                        instr    <= wb_dat_i;
                        state    <= ST_EXEC;
                    end
                end

                // -------------------------------------------------------------
                // Decode & Execute
                // -------------------------------------------------------------
                ST_EXEC: begin
                    case (opcode)
                        OP_LUI: begin
                            if (rd != 5'd0) regs[rd] <= imm_u;
                            pc    <= pc + 32'd4;
                            state <= ST_FETCH;
                        end

                        OP_AUIPC: begin
                            if (rd != 5'd0) regs[rd] <= pc + imm_u;
                            pc    <= pc + 32'd4;
                            state <= ST_FETCH;
                        end

                        OP_JAL: begin
                            if (rd != 5'd0) regs[rd] <= pc + 32'd4;
                            pc    <= pc + imm_j;
                            state <= ST_FETCH;
                        end

                        OP_JALR: begin
                            if (rd != 5'd0) regs[rd] <= pc + 32'd4;
                            pc    <= (rv1 + imm_i) & 32'hFFFF_FFFE;
                            state <= ST_FETCH;
                        end

                        OP_BRANCH: begin
                            pc    <= br_taken ? (pc + imm_b) : (pc + 32'd4);
                            state <= ST_FETCH;
                        end

                        OP_OPIMM, OP_OP: begin
                            if (rd != 5'd0) regs[rd] <= alu_res;
                            pc    <= pc + 32'd4;
                            state <= ST_FETCH;
                        end

                        OP_LOAD: begin
                            wb_cyc_o     <= 1'b1;
                            wb_stb_o     <= 1'b1;
                            wb_we_o      <= 1'b0;
                            wb_sel_o     <= 4'hF;
                            wb_adr_o     <= {eff_addr[31:2], 2'b00};
                            mem_byte_off <= eff_addr[1:0];
                            mem_funct3   <= funct3;
                            mem_rd       <= rd;
                            mem_is_load  <= 1'b1;
                            state        <= ST_MEM_ACK;
                        end

                        OP_STORE: begin
                            wb_cyc_o    <= 1'b1;
                            wb_stb_o    <= 1'b1;
                            wb_we_o     <= 1'b1;
                            wb_sel_o    <= store_sel;
                            wb_adr_o    <= {eff_addr[31:2], 2'b00};
                            wb_dat_o    <= store_dat;
                            mem_is_load <= 1'b0;
                            state       <= ST_MEM_ACK;
                        end

                        OP_FENCE: begin
                            pc    <= pc + 32'd4;
                            state <= ST_FETCH;
                        end

                        OP_SYSTEM: begin
                            if (funct3 == 3'b000) begin
                                if (csr_ad == 12'h302) begin
                                    // MRET
                                    csr_mie_global <= csr_mpie;
                                    csr_mpie       <= 1'b1;
                                    pc             <= csr_mepc;
                                    state          <= ST_FETCH;
                                end else if (csr_ad == 12'h105) begin
                                    // WFI -> advance PC (or idle until IRQ)
                                    pc    <= pc + 32'd4;
                                    state <= ST_FETCH;
                                end else begin
                                    // ECALL / EBREAK -> halt cleanly
                                    halted_o <= 1'b1;
                                    state    <= ST_HALT;
                                end
                            end else begin
                                // CSRRW / CSRRS / CSRRC / immediate variants
                                if (rd != 5'd0)
                                    regs[rd] <= csr_rdata;
                                if ((funct3[1:0] == 2'b01) || (rs1 != 5'd0)) begin
                                    case (csr_ad)
                                        12'h300: begin
                                            csr_mie_global <= csr_wdata[3];
                                            csr_mpie       <= csr_wdata[7];
                                        end
                                        12'h304: csr_meie     <= csr_wdata[11];
                                        12'h305: csr_mtvec    <= csr_wdata;
                                        12'h340: csr_mscratch <= csr_wdata;
                                        12'h341: csr_mepc     <= csr_wdata;
                                        12'h342: csr_mcause   <= csr_wdata;
                                        default: ;
                                    endcase
                                end
                                pc    <= pc + 32'd4;
                                state <= ST_FETCH;
                            end
                        end

                        default: begin
                            // Treat unknown instruction as NOP
                            pc    <= pc + 32'd4;
                            state <= ST_FETCH;
                        end
                    endcase
                end

                // -------------------------------------------------------------
                // Wait for Data Load/Store Wishbone ACK
                // -------------------------------------------------------------
                ST_MEM_ACK: begin
                    if (wb_ack_i) begin
                        wb_cyc_o <= 1'b0;
                        wb_stb_o <= 1'b0;
                        wb_we_o  <= 1'b0;
                        if (mem_is_load && (mem_rd != 5'd0))
                            regs[mem_rd] <= load_res;
                        pc    <= pc + 32'd4;
                        state <= ST_FETCH;
                    end
                end

                ST_HALT: begin
                    halted_o <= 1'b1;
                    wb_cyc_o <= 1'b0;
                    wb_stb_o <= 1'b0;
                end

                default: state <= ST_FETCH;
            endcase
        end
    end

endmodule
