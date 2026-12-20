// =============================================================================
// Module:  wb_timer
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power SoC ASIC)
// Description:
//   Dual 32-bit Wishbone B4 Timers with Prescaler, Periodic Auto-Reload,
//   Interrupt Generation, and Hardware PWM Output (Timer 1).
//   Registers:
//     0x00 : T0_CTRL     [0] en, [1] auto_reload, [2] irq_en
//     0x04 : T0_CNT      [31:0] Counter value
//     0x08 : T0_CMP      [31:0] Compare threshold
//     0x0C : T0_PRESCALE [15:0] Clock prescaler
//     0x10 : T1_CTRL     [0] en, [1] auto_reload, [2] irq_en, [3] pwm_en
//     0x14 : T1_CNT      [31:0] Counter value
//     0x18 : T1_CMP      [31:0] Period compare threshold
//     0x1C : T1_DUTY     [31:0] PWM duty compare threshold
//     0x20 : IRQ_STAT    [0] t0_match, [1] t1_match (Write-1-to-Clear)
// =============================================================================
`timescale 1ns/1ps

module wb_timer (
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

    // Timer IRQs & PWM output
    output reg         timer0_irq_o,
    output reg         timer1_irq_o,
    output wire        pwm_o
);

    reg [2:0]  t0_ctrl;
    reg [31:0] t0_cnt, t0_cmp;
    reg [15:0] t0_prescale, t0_pre_cnt;

    reg [3:0]  t1_ctrl;
    reg [31:0] t1_cnt, t1_cmp, t1_duty;

    reg [1:0]  irq_stat;

    assign pwm_o = t1_ctrl[3] && (t1_cnt < t1_duty);

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t0_ctrl      <= 3'd0;
            t0_cnt       <= 32'd0;
            t0_cmp       <= 32'hFFFF_FFFF;
            t0_prescale  <= 16'd0;
            t0_pre_cnt   <= 16'd0;
            t1_ctrl      <= 4'd0;
            t1_cnt       <= 32'd0;
            t1_cmp       <= 32'hFFFF_FFFF;
            t1_duty      <= 32'd0;
            irq_stat     <= 2'b00;
            timer0_irq_o <= 1'b0;
            timer1_irq_o <= 1'b0;
            wb_dat_o     <= 32'd0;
            wb_ack_o     <= 1'b0;
        end else begin
            timer0_irq_o <= 1'b0;
            timer1_irq_o <= 1'b0;
            wb_ack_o     <= req;

            // Timer 0 Tick Logic
            if (t0_ctrl[0]) begin
                if (t0_pre_cnt >= t0_prescale) begin
                    t0_pre_cnt <= 16'd0;
                    if (t0_cnt >= t0_cmp) begin
                        irq_stat[0] <= 1'b1;
                        if (t0_ctrl[2]) timer0_irq_o <= 1'b1;
                        if (t0_ctrl[1]) t0_cnt <= 32'd0;
                        else            t0_ctrl[0] <= 1'b0;
                    end else begin
                        t0_cnt <= t0_cnt + 32'd1;
                    end
                end else begin
                    t0_pre_cnt <= t0_pre_cnt + 16'd1;
                end
            end

            // Timer 1 Tick Logic
            if (t1_ctrl[0]) begin
                if (t1_cnt >= t1_cmp) begin
                    irq_stat[1] <= 1'b1;
                    if (t1_ctrl[2]) timer1_irq_o <= 1'b1;
                    if (t1_ctrl[1]) t1_cnt <= 32'd0;
                    else            t1_ctrl[0] <= 1'b0;
                end else begin
                    t1_cnt <= t1_cnt + 32'd1;
                end
            end

            // Wishbone Register Access
            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: t0_ctrl     <= wb_dat_i[2:0];
                        4'h1: t0_cnt      <= wb_dat_i;
                        4'h2: t0_cmp      <= wb_dat_i;
                        4'h3: t0_prescale <= wb_dat_i[15:0];
                        4'h4: t1_ctrl     <= wb_dat_i[3:0];
                        4'h5: t1_cnt      <= wb_dat_i;
                        4'h6: t1_cmp      <= wb_dat_i;
                        4'h7: t1_duty     <= wb_dat_i;
                        4'h8: irq_stat    <= irq_stat & (~wb_dat_i[1:0]);
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {29'd0, t0_ctrl};
                        4'h1: wb_dat_o <= t0_cnt;
                        4'h2: wb_dat_o <= t0_cmp;
                        4'h3: wb_dat_o <= {16'd0, t0_prescale};
                        4'h4: wb_dat_o <= {28'd0, t1_ctrl};
                        4'h5: wb_dat_o <= t1_cnt;
                        4'h6: wb_dat_o <= t1_cmp;
                        4'h7: wb_dat_o <= t1_duty;
                        4'h8: wb_dat_o <= {30'd0, irq_stat};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
