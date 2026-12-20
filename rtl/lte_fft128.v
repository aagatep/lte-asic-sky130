// =============================================================================
// Module:  lte_fft128
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   Ultra-low-power shared 128-point Radix-2 DIT FFT / IFFT Engine (Q1.14)
//   for 3GPP NB-IoT / 5G mMTC (15 kHz SCS, 1.92 MSPS sample rate).
//   Key ASIC Optimizations:
//   - Conflict-free XOR-parity dual-bank storage (Bank = ^addr, Idx = addr[6:1])
//     allows simultaneous read of both butterfly operands (A, B) in 1 cycle and
//     simultaneous write-back in 1 cycle -> 896 cycles total (58.3 us @ 15.36 MHz,
//     comfortably within one 71.4 us OFDM symbol).
//   - Conjugate I/Q swap mode supports both RX FFT and TX IFFT with one engine.
//   - Per-stage 1/2 rounding scaling prevents overflow (>55 dB SQNR).
//   - Integrated 3GPP normal Cyclic Prefix counter (CP=10 on sym 0, CP=9 on 1..6).
// =============================================================================
`timescale 1ns/1ps

module lte_fft128 (
    input  wire               clk,
    input  wire               rst_n,

    // Control
    input  wire               start,       // Pulse to begin loading 128 samples
    input  wire               inv_mode,    // 0 = Forward FFT (RX), 1 = IFFT (TX)
    input  wire               cp_enable,   // Enable 3GPP normal CP strip (RX) / prepend (TX)
    input  wire [2:0]         sym_in_slot, // OFDM symbol index 0..6 (0 -> CP=10, 1..6 -> CP=9)

    // Streaming sample input (Q1.14 signed I/Q)
    input  wire               in_valid,
    input  wire signed [15:0] in_re,
    input  wire signed [15:0] in_im,
    output wire               in_ready,

    // Streaming sample output (Q1.14 signed I/Q)
    output reg                out_valid,
    output reg  [6:0]         out_idx,
    output reg  signed [15:0] out_re,
    output reg  signed [15:0] out_im,

    // Status
    output wire               busy,
    output reg                done
);

    // FSM states
    localparam [2:0] ST_IDLE     = 3'd0;
    localparam [2:0] ST_CP_STRIP = 3'd1;
    localparam [2:0] ST_LOAD     = 3'd2;
    localparam [2:0] ST_BF_READ  = 3'd3;
    localparam [2:0] ST_BF_WRITE = 3'd4;
    localparam [2:0] ST_UNLOAD   = 3'd5;

    reg [2:0] state;
    reg       inv_reg;
    reg       cp_reg;
    reg [3:0] cp_len;
    reg [3:0] cp_cnt;
    reg [7:0] io_cnt;
    reg [2:0] stage;      // 0..6
    reg [5:0] bf_idx;     // 0..63 butterflies per stage

    assign busy     = (state != ST_IDLE);
    assign in_ready = (state == ST_CP_STRIP) || (state == ST_LOAD);

    // Bit-reversal of 7-bit address for DIT input loading
    function [6:0] bitrev7;
        input [6:0] a;
        begin
            bitrev7 = {a[0], a[1], a[2], a[3], a[4], a[5], a[6]};
        end
    endfunction

    // Butterfly operand address generation for stage s (0..6) and butterfly k (0..63)
    // Inserts 0 (for A) or 1 (for B) at bit position `stage` of k
    reg [6:0] addr_a;
    reg [6:0] addr_b;
    reg [5:0] tw_idx;

    always @(*) begin
        case (stage)
            3'd0: begin
                addr_a = {bf_idx[5:0], 1'b0};
                addr_b = {bf_idx[5:0], 1'b1};
                tw_idx = 6'd0;
            end
            3'd1: begin
                addr_a = {bf_idx[5:1], 1'b0, bf_idx[0]};
                addr_b = {bf_idx[5:1], 1'b1, bf_idx[0]};
                tw_idx = {bf_idx[0], 5'd0};
            end
            3'd2: begin
                addr_a = {bf_idx[5:2], 1'b0, bf_idx[1:0]};
                addr_b = {bf_idx[5:2], 1'b1, bf_idx[1:0]};
                tw_idx = {bf_idx[1:0], 4'd0};
            end
            3'd3: begin
                addr_a = {bf_idx[5:3], 1'b0, bf_idx[2:0]};
                addr_b = {bf_idx[5:3], 1'b1, bf_idx[2:0]};
                tw_idx = {bf_idx[2:0], 3'd0};
            end
            3'd4: begin
                addr_a = {bf_idx[5:4], 1'b0, bf_idx[3:0]};
                addr_b = {bf_idx[5:4], 1'b1, bf_idx[3:0]};
                tw_idx = {bf_idx[3:0], 2'd0};
            end
            3'd5: begin
                addr_a = {bf_idx[5], 1'b0, bf_idx[4:0]};
                addr_b = {bf_idx[5], 1'b1, bf_idx[4:0]};
                tw_idx = {bf_idx[4:0], 1'b0};
            end
            default: begin // stage 6
                addr_a = {1'b0, bf_idx[5:0]};
                addr_b = {1'b1, bf_idx[5:0]};
                tw_idx = bf_idx[5:0];
            end
        endcase
    end

    // Exact Q1.14 Twiddle Factor ROM: W_128^k = cos(2*pi*k/128) - j*sin(2*pi*k/128)
    reg signed [15:0] tw_re;
    reg signed [15:0] tw_im;

    always @(*) begin
        case (tw_idx)
            6'd0:  begin tw_re =  16'sd16383; tw_im =   16'sd0;     end
            6'd1:  begin tw_re =  16'sd16364; tw_im =  -16'sd804;   end
            6'd2:  begin tw_re =  16'sd16305; tw_im =  -16'sd1606;  end
            6'd3:  begin tw_re =  16'sd16207; tw_im =  -16'sd2404;  end
            6'd4:  begin tw_re =  16'sd16069; tw_im =  -16'sd3196;  end
            6'd5:  begin tw_re =  16'sd15893; tw_im =  -16'sd3981;  end
            6'd6:  begin tw_re =  16'sd15679; tw_im =  -16'sd4756;  end
            6'd7:  begin tw_re =  16'sd15426; tw_im =  -16'sd5520;  end
            6'd8:  begin tw_re =  16'sd15137; tw_im =  -16'sd6270;  end
            6'd9:  begin tw_re =  16'sd14811; tw_im =  -16'sd7005;  end
            6'd10: begin tw_re =  16'sd14449; tw_im =  -16'sd7723;  end
            6'd11: begin tw_re =  16'sd14053; tw_im =  -16'sd8423;  end
            6'd12: begin tw_re =  16'sd13623; tw_im =  -16'sd9102;  end
            6'd13: begin tw_re =  16'sd13160; tw_im =  -16'sd9760;  end
            6'd14: begin tw_re =  16'sd12665; tw_im = -16'sd10394;  end
            6'd15: begin tw_re =  16'sd12140; tw_im = -16'sd11003;  end
            6'd16: begin tw_re =  16'sd11585; tw_im = -16'sd11585;  end
            6'd17: begin tw_re =  16'sd11003; tw_im = -16'sd12140;  end
            6'd18: begin tw_re =  16'sd10394; tw_im = -16'sd12665;  end
            6'd19: begin tw_re =  16'sd9760;  tw_im = -16'sd13160;  end
            6'd20: begin tw_re =  16'sd9102;  tw_im = -16'sd13623;  end
            6'd21: begin tw_re =  16'sd8423;  tw_im = -16'sd14053;  end
            6'd22: begin tw_re =  16'sd7723;  tw_im = -16'sd14449;  end
            6'd23: begin tw_re =  16'sd7005;  tw_im = -16'sd14811;  end
            6'd24: begin tw_re =  16'sd6270;  tw_im = -16'sd15137;  end
            6'd25: begin tw_re =  16'sd5520;  tw_im = -16'sd15426;  end
            6'd26: begin tw_re =  16'sd4756;  tw_im = -16'sd15679;  end
            6'd27: begin tw_re =  16'sd3981;  tw_im = -16'sd15893;  end
            6'd28: begin tw_re =  16'sd3196;  tw_im = -16'sd16069;  end
            6'd29: begin tw_re =  16'sd2404;  tw_im = -16'sd16207;  end
            6'd30: begin tw_re =  16'sd1606;  tw_im = -16'sd16305;  end
            6'd31: begin tw_re =  16'sd804;   tw_im = -16'sd16364;  end
            6'd32: begin tw_re =  16'sd0;     tw_im = -16'sd16384;  end
            6'd33: begin tw_re = -16'sd804;   tw_im = -16'sd16364;  end
            6'd34: begin tw_re = -16'sd1606;  tw_im = -16'sd16305;  end
            6'd35: begin tw_re = -16'sd2404;  tw_im = -16'sd16207;  end
            6'd36: begin tw_re = -16'sd3196;  tw_im = -16'sd16069;  end
            6'd37: begin tw_re = -16'sd3981;  tw_im = -16'sd15893;  end
            6'd38: begin tw_re = -16'sd4756;  tw_im = -16'sd15679;  end
            6'd39: begin tw_re = -16'sd5520;  tw_im = -16'sd15426;  end
            6'd40: begin tw_re = -16'sd6270;  tw_im = -16'sd15137;  end
            6'd41: begin tw_re = -16'sd7005;  tw_im = -16'sd14811;  end
            6'd42: begin tw_re = -16'sd7723;  tw_im = -16'sd14449;  end
            6'd43: begin tw_re = -16'sd8423;  tw_im = -16'sd14053;  end
            6'd44: begin tw_re = -16'sd9102;  tw_im = -16'sd13623;  end
            6'd45: begin tw_re = -16'sd9760;  tw_im = -16'sd13160;  end
            6'd46: begin tw_re = -16'sd10394; tw_im = -16'sd12665;  end
            6'd47: begin tw_re = -16'sd11003; tw_im = -16'sd12140;  end
            6'd48: begin tw_re = -16'sd11585; tw_im = -16'sd11585;  end
            6'd49: begin tw_re = -16'sd12140; tw_im = -16'sd11003;  end
            6'd50: begin tw_re = -16'sd12665; tw_im = -16'sd10394;  end
            6'd51: begin tw_re = -16'sd13160; tw_im =  -16'sd9760;  end
            6'd52: begin tw_re = -16'sd13623; tw_im =  -16'sd9102;  end
            6'd53: begin tw_re = -16'sd14053; tw_im =  -16'sd8423;  end
            6'd54: begin tw_re = -16'sd14449; tw_im =  -16'sd7723;  end
            6'd55: begin tw_re = -16'sd14811; tw_im =  -16'sd7005;  end
            6'd56: begin tw_re = -16'sd15137; tw_im =  -16'sd6270;  end
            6'd57: begin tw_re = -16'sd15426; tw_im =  -16'sd5520;  end
            6'd58: begin tw_re = -16'sd15679; tw_im =  -16'sd4756;  end
            6'd59: begin tw_re = -16'sd15893; tw_im =  -16'sd3981;  end
            6'd60: begin tw_re = -16'sd16069; tw_im =  -16'sd3196;  end
            6'd61: begin tw_re = -16'sd16207; tw_im =  -16'sd2404;  end
            6'd62: begin tw_re = -16'sd16305; tw_im =  -16'sd1606;  end
            6'd63: begin tw_re = -16'sd16364; tw_im =   -16'sd804;  end
        endcase
    end

    // Dual parity-banked 64x32-bit storage (wrapped via PDK SRAM abstraction)
    // Bank 0 holds addresses with XOR-parity 0; Bank 1 holds XOR-parity 1.
    reg        b0_we, b1_we;
    reg  [5:0] b0_addr, b1_addr;
    reg [31:0] b0_din, b1_din;
    wire [31:0] b0_dout, b1_dout;

    sram_128x32 #(
        .DEPTH(64),
        .ADDR_W(6),
        .DATA_W(32)
    ) u_sram_bank0 (
        .clk   (clk),
        .en    (busy),
        .we    (b0_we),
        .addr  (b0_addr),
        .din   (b0_din),
        .dout  (b0_dout)
    );

    sram_128x32 #(
        .DEPTH(64),
        .ADDR_W(6),
        .DATA_W(32)
    ) u_sram_bank1 (
        .clk   (clk),
        .en    (busy),
        .we    (b1_we),
        .addr  (b1_addr),
        .din   (b1_din),
        .dout  (b1_dout)
    );

    // Parity routing for current butterfly
    wire a_par = ^addr_a;
    reg  a_par_d;
    reg [6:0] unload_addr_d;
    reg       unload_valid_d;
    reg       unload_last_d;

    // Extract registered operands from SRAM read outputs
    wire [31:0] op_a_raw = a_par_d ? b1_dout : b0_dout;
    wire [31:0] op_b_raw = a_par_d ? b0_dout : b1_dout;

    wire signed [15:0] a_re = op_a_raw[31:16];
    wire signed [15:0] a_im = op_a_raw[15:0];
    wire signed [15:0] b_re = op_b_raw[31:16];
    wire signed [15:0] b_im = op_b_raw[15:0];

    // Complex multiply: T = B * W (Q1.14 * Q1.14 -> Q2.28 -> round to Q1.14)
    wire signed [31:0] prod_rr = b_re * tw_re;
    wire signed [31:0] prod_ii = b_im * tw_im;
    wire signed [31:0] prod_ri = b_re * tw_im;
    wire signed [31:0] prod_ir = b_im * tw_re;

    wire signed [32:0] t_re_full = (prod_rr - prod_ii) + 33'sd8192;
    wire signed [32:0] t_im_full = (prod_ri + prod_ir) + 33'sd8192;

    wire signed [15:0] t_re = t_re_full[29:14];
    wire signed [15:0] t_im = t_im_full[29:14];

    // Radix-2 Butterfly with 1/2 stage scaling (prevents overflow)
    wire signed [16:0] sum_re  = a_re + t_re;
    wire signed [16:0] sum_im  = a_im + t_im;
    wire signed [16:0] diff_re = a_re - t_re;
    wire signed [16:0] diff_im = a_im - t_im;

    wire signed [15:0] out_a_re = sum_re[16:1];
    wire signed [15:0] out_a_im = sum_im[16:1];
    wire signed [15:0] out_b_re = diff_re[16:1];
    wire signed [15:0] out_b_im = diff_im[16:1];

    wire [31:0] wr_a_word = {out_a_re, out_a_im};
    wire [31:0] wr_b_word = {out_b_re, out_b_im};

    // Unload addressing: when TX IFFT with CP enabled, emit last cp_len samples first
    wire [6:0] load_rev_addr = bitrev7(io_cnt[6:0]);
    wire [6:0] unload_idx    = (inv_reg && cp_reg && (io_cnt < {4'd0, cp_len}))
                             ? (7'd0 - {3'd0, cp_len} + io_cnt[6:0])
                             : (inv_reg && cp_reg) ? (io_cnt[6:0] - {3'd0, cp_len})
                             : io_cnt[6:0];
    wire [7:0] total_unload  = (inv_reg && cp_reg) ? (8'd128 + {4'd0, cp_len}) : 8'd128;

    // Input I/Q swap when inv_mode == 1 (IFFT trick: swap re/im before & after FFT)
    wire [31:0] load_word = inv_reg ? {in_im, in_re} : {in_re, in_im};

    // Combinational SRAM Port Mux
    always @(*) begin
        b0_we   = 1'b0;
        b1_we   = 1'b0;
        b0_addr = 6'd0;
        b1_addr = 6'd0;
        b0_din  = 32'd0;
        b1_din  = 32'd0;

        case (state)
            ST_LOAD: begin
                if (in_valid) begin
                    if (^load_rev_addr) begin
                        b1_we   = 1'b1;
                        b1_addr = load_rev_addr[6:1];
                        b1_din  = load_word;
                    end else begin
                        b0_we   = 1'b1;
                        b0_addr = load_rev_addr[6:1];
                        b0_din  = load_word;
                    end
                end
            end

            ST_BF_READ: begin
                if (a_par) begin
                    b1_addr = addr_a[6:1];
                    b0_addr = addr_b[6:1];
                end else begin
                    b0_addr = addr_a[6:1];
                    b1_addr = addr_b[6:1];
                end
            end

            ST_BF_WRITE: begin
                b0_we = 1'b1;
                b1_we = 1'b1;
                if (a_par) begin
                    b1_addr = addr_a[6:1];
                    b1_din  = wr_a_word;
                    b0_addr = addr_b[6:1];
                    b0_din  = wr_b_word;
                end else begin
                    b0_addr = addr_a[6:1];
                    b0_din  = wr_a_word;
                    b1_addr = addr_b[6:1];
                    b1_din  = wr_b_word;
                end
            end

            ST_UNLOAD: begin
                b0_addr = unload_idx[6:1];
                b1_addr = unload_idx[6:1];
            end

            default: begin
                b0_we = 1'b0;
                b1_we = 1'b0;
            end
        endcase
    end

    // Main Control FSM
    wire [31:0] unload_word = (^unload_addr_d) ? b1_dout : b0_dout;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            inv_reg        <= 1'b0;
            cp_reg         <= 1'b0;
            cp_len         <= 4'd9;
            cp_cnt         <= 4'd0;
            io_cnt         <= 8'd0;
            stage          <= 3'd0;
            bf_idx         <= 6'd0;
            a_par_d        <= 1'b0;
            unload_addr_d  <= 7'd0;
            unload_valid_d <= 1'b0;
            unload_last_d  <= 1'b0;
            out_valid      <= 1'b0;
            out_idx        <= 7'd0;
            out_re         <= 16'sd0;
            out_im         <= 16'sd0;
            done           <= 1'b0;
        end else begin
            done           <= unload_last_d;
            unload_valid_d <= 1'b0;
            unload_last_d  <= 1'b0;
            out_valid      <= unload_valid_d;

            if (unload_valid_d) begin
                out_idx <= unload_addr_d;
                if (inv_reg) begin
                    // Swap back for IFFT output
                    out_re <= unload_word[15:0];
                    out_im <= unload_word[31:16];
                end else begin
                    out_re <= unload_word[31:16];
                    out_im <= unload_word[15:0];
                end
            end

            case (state)
                ST_IDLE: begin
                    if (start) begin
                        inv_reg <= inv_mode;
                        cp_reg  <= cp_enable;
                        cp_len  <= (sym_in_slot == 3'd0) ? 4'd10 : 4'd9;
                        cp_cnt  <= 4'd0;
                        io_cnt  <= 8'd0;
                        stage   <= 3'd0;
                        bf_idx  <= 6'd0;
                        // Strip CP only on RX forward FFT when cp_enable=1
                        if (!inv_mode && cp_enable)
                            state <= ST_CP_STRIP;
                        else
                            state <= ST_LOAD;
                    end
                end

                ST_CP_STRIP: begin
                    if (in_valid) begin
                        if (cp_cnt + 4'd1 >= cp_len) begin
                            cp_cnt <= 4'd0;
                            state  <= ST_LOAD;
                        end else begin
                            cp_cnt <= cp_cnt + 4'd1;
                        end
                    end
                end

                ST_LOAD: begin
                    if (in_valid) begin
                        if (io_cnt == 8'd127) begin
                            io_cnt <= 8'd0;
                            stage  <= 3'd0;
                            bf_idx <= 6'd0;
                            state  <= ST_BF_READ;
                        end else begin
                            io_cnt <= io_cnt + 8'd1;
                        end
                    end
                end

                ST_BF_READ: begin
                    a_par_d <= a_par;
                    state   <= ST_BF_WRITE;
                end

                ST_BF_WRITE: begin
                    if (bf_idx == 6'd63) begin
                        bf_idx <= 6'd0;
                        if (stage == 3'd6) begin
                            io_cnt <= 8'd0;
                            state  <= ST_UNLOAD;
                        end else begin
                            stage <= stage + 3'd1;
                            state <= ST_BF_READ;
                        end
                    end else begin
                        bf_idx <= bf_idx + 6'd1;
                        state  <= ST_BF_READ;
                    end
                end

                ST_UNLOAD: begin
                    unload_valid_d <= 1'b1;
                    unload_addr_d  <= unload_idx;
                    if (io_cnt + 8'd1 >= total_unload) begin
                        io_cnt        <= 8'd0;
                        unload_last_d <= 1'b1;
                        state         <= ST_IDLE;
                    end else begin
                        io_cnt <= io_cnt + 8'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
