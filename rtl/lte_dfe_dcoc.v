// =============================================================================
// Module:  lte_dfe_dcoc
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   Ultra-low-power Zero-IF Digital Front-End (DFE):
//   - Multiplier-free single-pole IIR DC Offset Cancellation (DCOC)
//   - Fast L1-norm RSSI estimator (|I| + |Q|)
//   - Hysteretic 4-bit RF LNA/VGA AGC gain controller
// =============================================================================
`timescale 1ns/1ps

module lte_dfe_dcoc #(
    parameter IQ_WIDTH = 10
)(
    input  wire                        clk,
    input  wire                        rst_n,

    // Configuration
    input  wire                        cfg_dcoc_en,
    input  wire [2:0]                  cfg_dcoc_shift, // 2..7 -> alpha = 2^(-shift-3)
    input  wire                        cfg_agc_en,
    input  wire [7:0]                  cfg_agc_target,

    // Raw 10-bit signed ADC samples at 1.92 MSPS
    input  wire                        rx_valid_in,
    input  wire signed [IQ_WIDTH-1:0]  rx_i_in,
    input  wire signed [IQ_WIDTH-1:0]  rx_q_in,

    // DC-corrected, sign-extended 16-bit Q1.14 samples to PHY
    output reg                         rx_valid_out,
    output reg  signed [15:0]          rx_i_out,
    output reg  signed [15:0]          rx_q_out,

    // Telemetry & RF control
    output wire [11:0]                 rssi_out,
    output reg  [3:0]                  rf_gain_ctrl
);

    // 20-bit signed DC accumulators (10 integer + 10 fractional bits)
    reg signed [19:0] dc_acc_i;
    reg signed [19:0] dc_acc_q;

    // 16-bit RSSI accumulator (12 integer + 4 fractional bits)
    reg [15:0] rssi_acc;
    reg [7:0]  agc_cnt;

    wire signed [IQ_WIDTH-1:0] dc_est_i = dc_acc_i[19:10];
    wire signed [IQ_WIDTH-1:0] dc_est_q = dc_acc_q[19:10];

    wire signed [IQ_WIDTH-1:0] zero_iq  = {IQ_WIDTH{1'b0}};
    wire signed [IQ_WIDTH-1:0] dc_sub_i = cfg_dcoc_en ? dc_est_i : zero_iq;
    wire signed [IQ_WIDTH-1:0] dc_sub_q = cfg_dcoc_en ? dc_est_q : zero_iq;

    wire signed [IQ_WIDTH:0] sub_i = $signed({rx_i_in[IQ_WIDTH-1], rx_i_in})
                                   - $signed({dc_sub_i[IQ_WIDTH-1], dc_sub_i});
    wire signed [IQ_WIDTH:0] sub_q = $signed({rx_q_in[IQ_WIDTH-1], rx_q_in})
                                   - $signed({dc_sub_q[IQ_WIDTH-1], dc_sub_q});

    // Saturate DC-corrected result to IQ_WIDTH bits
    function signed [IQ_WIDTH-1:0] sat_iq;
        input signed [IQ_WIDTH:0] val;
        begin
            if (val > $signed({1'b0, {(IQ_WIDTH-1){1'b1}}}))
                sat_iq = $signed({1'b0, {(IQ_WIDTH-1){1'b1}}});
            else if (val < $signed({1'b1, {(IQ_WIDTH-1){1'b0}}}))
                sat_iq = $signed({1'b1, {(IQ_WIDTH-1){1'b0}}});
            else
                sat_iq = val[IQ_WIDTH-1:0];
        end
    endfunction

    wire signed [IQ_WIDTH-1:0] clean_i = sat_iq(sub_i);
    wire signed [IQ_WIDTH-1:0] clean_q = sat_iq(sub_q);

    // Absolute magnitude approximation for multiplier-free RSSI
    wire [IQ_WIDTH-1:0] abs_i = clean_i[IQ_WIDTH-1] ? (~clean_i + 1'b1) : clean_i;
    wire [IQ_WIDTH-1:0] abs_q = clean_q[IQ_WIDTH-1] ? (~clean_q + 1'b1) : clean_q;
    wire [IQ_WIDTH:0]   inst_mag = {1'b0, abs_i} + {1'b0, abs_q};

    // Shift-based DCOC step (alpha = 2^-(cfg_dcoc_shift+3))
    reg signed [19:0] step_i;
    reg signed [19:0] step_q;

    always @(*) begin
        case (cfg_dcoc_shift)
            3'd0: begin
                step_i = {{3{clean_i[IQ_WIDTH-1]}}, clean_i, 7'd0};
                step_q = {{3{clean_q[IQ_WIDTH-1]}}, clean_q, 7'd0};
            end
            3'd1: begin
                step_i = {{4{clean_i[IQ_WIDTH-1]}}, clean_i, 6'd0};
                step_q = {{4{clean_q[IQ_WIDTH-1]}}, clean_q, 6'd0};
            end
            3'd2: begin
                step_i = {{5{clean_i[IQ_WIDTH-1]}}, clean_i, 5'd0};
                step_q = {{5{clean_q[IQ_WIDTH-1]}}, clean_q, 5'd0};
            end
            3'd3: begin
                step_i = {{6{clean_i[IQ_WIDTH-1]}}, clean_i, 4'd0};
                step_q = {{6{clean_q[IQ_WIDTH-1]}}, clean_q, 4'd0};
            end
            3'd4: begin
                step_i = {{7{clean_i[IQ_WIDTH-1]}}, clean_i, 3'd0};
                step_q = {{7{clean_q[IQ_WIDTH-1]}}, clean_q, 3'd0};
            end
            3'd5: begin
                step_i = {{8{clean_i[IQ_WIDTH-1]}}, clean_i, 2'd0};
                step_q = {{8{clean_q[IQ_WIDTH-1]}}, clean_q, 2'd0};
            end
            3'd6: begin
                step_i = {{9{clean_i[IQ_WIDTH-1]}}, clean_i, 1'd0};
                step_q = {{9{clean_q[IQ_WIDTH-1]}}, clean_q, 1'd0};
            end
            default: begin
                step_i = {{10{clean_i[IQ_WIDTH-1]}}, clean_i};
                step_q = {{10{clean_q[IQ_WIDTH-1]}}, clean_q};
            end
        endcase
    end

    assign rssi_out = rssi_acc[15:4];

    // AGC deadband bounds
    wire [11:0] agc_hi = {cfg_agc_target, 2'b00} + 12'd48;
    wire [11:0] agc_lo = ({cfg_agc_target, 2'b00} > 12'd48) ? ({cfg_agc_target, 2'b00} - 12'd48) : 12'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dc_acc_i     <= 20'sd0;
            dc_acc_q     <= 20'sd0;
            rssi_acc     <= 16'd0;
            agc_cnt      <= 8'd0;
            rf_gain_ctrl <= 4'd8; // Mid-gain default
            rx_valid_out <= 1'b0;
            rx_i_out     <= 16'sd0;
            rx_q_out     <= 16'sd0;
        end else begin
            rx_valid_out <= rx_valid_in;
            if (rx_valid_in) begin
                // Update DC offset estimator
                if (cfg_dcoc_en) begin
                    dc_acc_i <= dc_acc_i + step_i;
                    dc_acc_q <= dc_acc_q + step_q;
                end

                // Scale 10-bit signed [-512..511] to Q1.14 (shift left by 5)
                rx_i_out <= {clean_i[IQ_WIDTH-1], clean_i, 5'd0};
                rx_q_out <= {clean_q[IQ_WIDTH-1], clean_q, 5'd0};

                // Exponential moving average RSSI (alpha = 1/16)
                rssi_acc <= rssi_acc - {4'd0, rssi_acc[15:4]} + {5'd0, inst_mag};

                // Adjust RF gain every 256 samples (~133 us) with hysteresis
                agc_cnt <= agc_cnt + 8'd1;
                if (cfg_agc_en && (agc_cnt == 8'd255)) begin
                    if (rssi_out > agc_hi && rf_gain_ctrl > 4'd0)
                        rf_gain_ctrl <= rf_gain_ctrl - 4'd1;
                    else if (rssi_out < agc_lo && rf_gain_ctrl < 4'd15)
                        rf_gain_ctrl <= rf_gain_ctrl + 4'd1;
                end
            end
        end
    end

endmodule
