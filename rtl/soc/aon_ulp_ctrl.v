// =============================================================================
// Module:  aon_ulp_ctrl
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   Always-On Ultra-Low-Power Controller (PD_AON, external 32.768 kHz XTAL):
//   1. Internal 32-bit Always-On RTC Timer driven directly by `clk_aon` (32.768 kHz)
//      with programmable compare match & auto-reload -> wakes SSMs or CPU.
//   2. External GPIO / Accelerometer Pin Wakeup Detector (`gpio_in[15:0]`) with
//      programmable pin mask & polarity -> wakes SSMs autonomously (zero CPU
//      wakeup) OR wakes CPU directly if `gpio_cpu_wake_en` is set.
//   3. Whole-SoC 32.768 kHz Ultra-Low-Power Clock Switch Control (`ulp_32k_sel_o`)
//      & TCXO shutdown output (`tcxo_en_o`), allowing the ENTIRE SoC to run
//      directly off the 32.768 kHz crystal!
//   4. CPU Sleep Clock-Gate Control (`cpu_clk_en_o`): Firmware puts PicoRISC-V
//      to sleep (`CPU_SLEEP_CMD = 1`), keeping SSMs + DMA + peripherals alive;
//      CPU clock re-enables automatically on any enabled wake source (SSM wake,
//      AON RTC alarm, external GPIO wake, or INTC IRQ).
//
//   Wishbone Register Map (Base 0x2000_0C00):
//     0x00 : ULP_CTRL        [0] rtc_en, [1] rtc_auto_reload, [2] rtc_cpu_wake_en,
//                            [3] gpio_cpu_wake_en, [4] ulp_32k_mode_sel,
//                            [5] cpu_sleep_req (W1P: puts CPU to sleep until wake)
//     0x04 : ULP_STATUS      [0] active_32k_mode, [1] tcxo_en, [2] cpu_sleeping,
//                            [3] rtc_match_lat (W1C), [4] gpio_wake_lat (W1C),
//                            [5] ssm_wake_lat (W1C)
//     0x08 : RTC_CNT         [31:0] Live 32.768 kHz RTC counter (RO)
//     0x0C : RTC_CMP         [31:0] 32.768 kHz RTC compare match threshold (R/W)
//     0x10 : GPIO_WAKE_MASK  [15:0] External GPIO/Accelerometer wakeup pin mask
//     0x14 : GPIO_WAKE_POL   [15:0] 1 = rising-edge wakeup, 0 = falling-edge wakeup
//     0x18 : GPIO_WAKE_STAT  [15:0] Latched pin that caused external wakeup (W1C)
//     0x20 : CLK_CFG         [3:0]  Scalable clock mode:
//                                   0=15.36M, 1=32.768k, 2=1M, 3=2M, 4=4M,
//                                   5=8M, 6=16M, 7=32M, 8=64M, 9=128M
//     0x24 : CLK_STAT        [3:0] active_mode, [4] switch_busy, [5] pll_en,
//                            [6] tcxo_en, [15:8] freq_mhz_code (0,15,1..128)
// =============================================================================
`timescale 1ns/1ps

module aon_ulp_ctrl (
    input  wire        clk_sys,         // Active SoC Wishbone clock (15.36 MHz or 32.768 kHz)
    input  wire        clk_aon,         // Always-On external 32.768 kHz XTAL
    input  wire        rst_n,

    // Wishbone Slave (0x2000_0C00)
    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    // External wakeup inputs (e.g. Accelerometer INT1/INT2 on GPIO pins)
    input  wire [15:0] gpio_in,
    input  wire        wake_in,

    // Wakeup request from 8x Autonomous Sequencers (wb_autoseq8) & CPU bus idle status
    input  wire        ssm_cpu_wake_i,
    input  wire        cpu_bus_idle_i,
    input  wire        clk_mux_32k_active_i,
    input  wire [3:0]  clk_active_mode_i,
    input  wire        clk_switch_busy_i,
    input  wire        tcxo_en_i,
    input  wire        pll_en_i,

    // Event pulses to 8x Autonomous Sequencers (in clk_sys domain)
    output wire        aon_rtc_evt_o,
    output wire        aon_gpio_wake_evt_o,

    // Whole-SoC Scalable Clock & CPU Sleep Control
    output reg  [3:0]  clk_mode_o,      // Drives clk_gen_scalable.clk_mode_i
    output wire        ulp_32k_sel_o,   // 1 when mode == 4'd1 (32.768 kHz)
    output wire        cpu_clk_en_o,    // Drives CPU ICG clock gate
    output reg         aon_irq_o        // Interrupt to INTC
);

    // Configuration registers (clk_sys domain, quasi-static)
    reg        rtc_en;
    reg        rtc_auto_reload;
    reg        rtc_cpu_wake_en;
    reg        gpio_cpu_wake_en;
    reg [31:0] rtc_cmp;
    reg [15:0] gpio_wake_mask;
    reg [15:0] gpio_wake_pol;

    // -------------------------------------------------------------------------
    // 1. Always-On 32.768 kHz XTAL Internal RTC Timer (clk_aon domain)
    // -------------------------------------------------------------------------
    reg [31:0] rtc_cnt_aon;
    reg        rtc_toggle_aon; // Toggles on every match for clean CDC

    always @(posedge clk_aon or negedge rst_n) begin
        if (!rst_n) begin
            rtc_cnt_aon    <= 32'd0;
            rtc_toggle_aon <= 1'b0;
        end else if (rtc_en) begin
            if (rtc_cnt_aon == rtc_cmp) begin
                rtc_toggle_aon <= ~rtc_toggle_aon;
                if (rtc_auto_reload)
                    rtc_cnt_aon <= 32'd0;
                else
                    rtc_cnt_aon <= rtc_cnt_aon + 32'd1;
            end else begin
                rtc_cnt_aon <= rtc_cnt_aon + 32'd1;
            end
        end else begin
            rtc_cnt_aon <= 32'd0;
        end
    end

    // Synchronize RTC toggle pulse into clk_sys domain
    reg [2:0] rtc_tog_sync;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n)
            rtc_tog_sync <= 3'b000;
        else
            rtc_tog_sync <= {rtc_tog_sync[1:0], rtc_toggle_aon};
    end
    wire rtc_match_pulse = rtc_tog_sync[2] ^ rtc_tog_sync[1];
    assign aon_rtc_evt_o = rtc_match_pulse;

    // -------------------------------------------------------------------------
    // 2. External GPIO / Accelerometer Pin Wakeup Detector
    // -------------------------------------------------------------------------
    reg [15:0] gpio_s0, gpio_s1, gpio_prev;
    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            gpio_s0   <= 16'd0;
            gpio_s1   <= 16'd0;
            gpio_prev <= 16'd0;
        end else begin
            gpio_s0   <= gpio_in;
            gpio_s1   <= gpio_s0;
            gpio_prev <= gpio_s1;
        end
    end

    wire [15:0] rise_vec = gpio_s1 & (~gpio_prev);
    wire [15:0] fall_vec = (~gpio_s1) & gpio_prev;
    wire [15:0] gpio_wake_hits = gpio_wake_mask &
                                 ((gpio_wake_pol & rise_vec) | ((~gpio_wake_pol) & fall_vec));
    assign aon_gpio_wake_evt_o = |gpio_wake_hits;

    // -------------------------------------------------------------------------
    // 3. CPU Sleep Gate & Whole-SoC 32.768 kHz ULP Control
    // -------------------------------------------------------------------------
    reg        cpu_sleeping;
    reg        sleep_armed;
    reg        rtc_match_lat;
    reg        gpio_wake_lat;
    reg        ssm_wake_lat;
    reg [15:0] gpio_wake_stat;

    // Wake CPU ONLY when an explicitly permitted wake source fires!
    wire cpu_wake_trigger = ssm_cpu_wake_i |
                            (rtc_match_pulse & rtc_cpu_wake_en) |
                            (aon_gpio_wake_evt_o & gpio_cpu_wake_en) |
                            (wake_in & 1'b0);

    // Gate CPU clock cleanly only once CPU has finished its Wishbone store (`cpu_bus_idle_i`)
    assign cpu_clk_en_o  = ~(cpu_sleeping | (sleep_armed & cpu_bus_idle_i));
    assign ulp_32k_sel_o = (clk_mode_o == 4'd1);

    reg [7:0] freq_mhz_code;
    always @(*) begin
        case (clk_active_mode_i)
            4'd0: freq_mhz_code = 8'd15;   // 15.36 MHz
            4'd1: freq_mhz_code = 8'd0;    // 32.768 kHz
            4'd2: freq_mhz_code = 8'd1;    // 1 MHz
            4'd3: freq_mhz_code = 8'd2;    // 2 MHz
            4'd4: freq_mhz_code = 8'd4;    // 4 MHz
            4'd5: freq_mhz_code = 8'd8;    // 8 MHz
            4'd6: freq_mhz_code = 8'd16;   // 16 MHz
            4'd7: freq_mhz_code = 8'd32;   // 32 MHz
            4'd8: freq_mhz_code = 8'd64;   // 64 MHz
            4'd9: freq_mhz_code = 8'd128;  // 128 MHz
            default: freq_mhz_code = 8'd15;
        endcase
    end

    wire req = wb_cyc_i && wb_stb_i && !wb_ack_o;

    always @(posedge clk_sys or negedge rst_n) begin
        if (!rst_n) begin
            rtc_en           <= 1'b0;
            rtc_auto_reload  <= 1'b1;
            rtc_cpu_wake_en  <= 1'b0;
            gpio_cpu_wake_en <= 1'b0;
            clk_mode_o       <= 4'd0;      // 15.36 MHz LTE TCXO default
            rtc_cmp          <= 32'd32768; // 1.0 second default @ 32.768 kHz
            gpio_wake_mask   <= 16'd0;
            gpio_wake_pol    <= 16'hFFFF;  // Rising edge default
            cpu_sleeping     <= 1'b0;
            sleep_armed      <= 1'b0;
            rtc_match_lat    <= 1'b0;
            gpio_wake_lat    <= 1'b0;
            ssm_wake_lat     <= 1'b0;
            gpio_wake_stat   <= 16'd0;
            aon_irq_o        <= 1'b0;
            wb_dat_o         <= 32'd0;
            wb_ack_o         <= 1'b0;
        end else begin
            aon_irq_o <= 1'b0;
            wb_ack_o  <= req;

            if (rtc_match_pulse) begin
                rtc_match_lat <= 1'b1;
                if (rtc_cpu_wake_en) aon_irq_o <= 1'b1;
            end
            if (aon_gpio_wake_evt_o) begin
                gpio_wake_lat  <= 1'b1;
                gpio_wake_stat <= gpio_wake_stat | gpio_wake_hits;
                if (gpio_cpu_wake_en) aon_irq_o <= 1'b1;
            end
            if (ssm_cpu_wake_i) begin
                ssm_wake_lat <= 1'b1;
            end

            // Transition cleanly into CPU sleep once Wishbone cycle completes
            if (sleep_armed && cpu_bus_idle_i) begin
                cpu_sleeping <= 1'b1;
                sleep_armed  <= 1'b0;
            end

            // Wake sleeping CPU immediately on wake trigger
            if ((cpu_sleeping || sleep_armed) && cpu_wake_trigger) begin
                cpu_sleeping <= 1'b0;
                sleep_armed  <= 1'b0;
            end

            if (req) begin
                if (wb_we_i) begin
                    case (wb_adr_i[5:2])
                        4'h0: begin
                            rtc_en           <= wb_dat_i[0];
                            rtc_auto_reload  <= wb_dat_i[1];
                            rtc_cpu_wake_en  <= wb_dat_i[2];
                            gpio_cpu_wake_en <= wb_dat_i[3];
                            if (wb_dat_i[4])
                                clk_mode_o <= 4'd1;
                            else if (clk_mode_o == 4'd1)
                                clk_mode_o <= 4'd0;
                            if (wb_dat_i[5])
                                sleep_armed <= 1'b1;
                        end
                        4'h1: begin
                            if (wb_dat_i[3]) rtc_match_lat <= 1'b0;
                            if (wb_dat_i[4]) gpio_wake_lat <= 1'b0;
                            if (wb_dat_i[5]) ssm_wake_lat  <= 1'b0;
                        end
                        4'h3: rtc_cmp        <= wb_dat_i;
                        4'h4: gpio_wake_mask <= wb_dat_i[15:0];
                        4'h5: gpio_wake_pol  <= wb_dat_i[15:0];
                        4'h6: gpio_wake_stat <= gpio_wake_stat & (~wb_dat_i[15:0]);
                        4'h8: clk_mode_o     <= (wb_dat_i[3:0] <= 4'd9) ? wb_dat_i[3:0] : 4'd0;
                        default: ;
                    endcase
                end else begin
                    case (wb_adr_i[5:2])
                        4'h0: wb_dat_o <= {27'd0, ulp_32k_sel_o, gpio_cpu_wake_en,
                                           rtc_cpu_wake_en, rtc_auto_reload, rtc_en};
                        4'h1: wb_dat_o <= {26'd0, ssm_wake_lat, gpio_wake_lat, rtc_match_lat,
                                           cpu_sleeping, tcxo_en_i, clk_mux_32k_active_i};
                        4'h2: wb_dat_o <= rtc_cnt_aon;
                        4'h3: wb_dat_o <= rtc_cmp;
                        4'h4: wb_dat_o <= {16'd0, gpio_wake_mask};
                        4'h5: wb_dat_o <= {16'd0, gpio_wake_pol};
                        4'h6: wb_dat_o <= {16'd0, gpio_wake_stat};
                        4'h8: wb_dat_o <= {28'd0, clk_mode_o};
                        4'h9: wb_dat_o <= {16'd0, freq_mhz_code, 1'b0, tcxo_en_i, pll_en_i,
                                           clk_switch_busy_i, clk_active_mode_i};
                        default: wb_dat_o <= 32'd0;
                    endcase
                end
            end
        end
    end

endmodule
