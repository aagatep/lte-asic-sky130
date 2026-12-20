// =============================================================================
// Module:  wb_interconnect
// Project: Lumina-IoT-130 (Global 4G/5G LTE-M/NB-IoT + BLE + PicoRISC-V SoC)
// Description:
//   3-Master (M0: PicoRISC-V CPU, M1: DMA Engine, M2: 8x Autonomous Sequencers)
//   to 19-Slave Wishbone B4 Interconnect.
//
//   Memory Map:
//     S0 : 0x0000_0000 - 0x0000_FFFF  On-Chip SRAM (16 KB)
//     S1 : 0x1000_0000 - 0x1000_00FF  4G/5G LTE-M / NB-IoT / D2D Baseband Modem
//     S2 : 0x2000_0000 - 0x2000_00FF  16-bit GPIO Controller
//     S3 : 0x2000_0100 - 0x2000_01FF  16-Source Interrupt Controller (INTC)
//     S4 : 0x2000_0200 - 0x2000_02FF  2-Channel DMA Controller CSR
//     S5 : 0x2000_0300 - 0x2000_03FF  Open-Drain I2C Master
//     S6 : 0x2000_0400 - 0x2000_04FF  SPI Master Controller (4x CS_N)
//     S7 : 0x2000_0500 - 0x2000_05FF  Dual 32-bit Timers + PWM
//     S8 : 0x2000_0600 - 0x2000_06FF  Debug Console / Test Status Tube
//     S9 : 0x2000_0700 - 0x2000_07FF  ISO/IEC 7816-3 Nano-SIM / USIM Controller
//     S10: 0x2000_0800 - 0x2000_08FF  FIPS-197 AES-128 Security Accelerator
//     S11: 0x2000_0900 - 0x2000_09FF  BLE Non-Connectable Beacon TX/RX & Audio BIS
//     S12: 0x4000_0000 - 0x7FFF_FFFF  External Wishbone B4 Expansion Bus
//     S13: 0x3000_0000 - 0x3000_01FF  On-Chip Mask BootROM (SPI Flash Loader)
//     S14: 0x2000_0A00 - 0x2000_0AFF  Off-Grid Store-and-Forward DTN Router
//     S15: 0x2000_0B00 - 0x2000_0BFF  8x Programmable Autonomous Sequencers (SSM0..7)
//     S16: 0x2000_0C00 - 0x2000_0CFF  Always-On 32.768 kHz ULP RTC & Wakeup Ctrl
//     S17: 0x2000_0D00 - 0x2000_0DFF  Power-Switchable GPS L1 C/A & 1PPS Ctrl
//     S18: 0x2000_0E00 - 0x2000_0EFF  Dual UART (Debug + HAM Radio Remote Ctrl)
// =============================================================================
`timescale 1ns/1ps

module wb_interconnect (
    input  wire        clk,
    input  wire        rst_n,

    // Master 0: PicoRISC-V CPU
    input  wire        m0_cyc_i, input wire m0_stb_i, input wire m0_we_i,
    input  wire [3:0]  m0_sel_i, input wire [31:0] m0_adr_i, input wire [31:0] m0_dat_i,
    output wire [31:0] m0_dat_o, output wire m0_ack_o,

    // Master 1: 2-Channel DMA Engine
    input  wire        m1_cyc_i, input wire m1_stb_i, input wire m1_we_i,
    input  wire [3:0]  m1_sel_i, input wire [31:0] m1_adr_i, input wire [31:0] m1_dat_i,
    output wire [31:0] m1_dat_o, output wire m1_ack_o,

    // Master 2: 8x Autonomous Sequencer State Machines (wb_autoseq8)
    input  wire        m2_cyc_i, input wire m2_stb_i, input wire m2_we_i,
    input  wire [3:0]  m2_sel_i, input wire [31:0] m2_adr_i, input wire [31:0] m2_dat_i,
    output wire [31:0] m2_dat_o, output wire m2_ack_o,

    // Shared Slave Bus Signals
    output wire        s_we_o,
    output wire [3:0]  s_sel_o,
    output wire [31:0] s_adr_o,
    output wire [31:0] s_dat_o,

    // Individual Slave CYC/STB/DAT/ACK
    output wire s0_cyc_o,  output wire s0_stb_o,  input wire [31:0] s0_dat_i,  input wire s0_ack_i,
    output wire s1_cyc_o,  output wire s1_stb_o,  input wire [31:0] s1_dat_i,  input wire s1_ack_i,
    output wire s2_cyc_o,  output wire s2_stb_o,  input wire [31:0] s2_dat_i,  input wire s2_ack_i,
    output wire s3_cyc_o,  output wire s3_stb_o,  input wire [31:0] s3_dat_i,  input wire s3_ack_i,
    output wire s4_cyc_o,  output wire s4_stb_o,  input wire [31:0] s4_dat_i,  input wire s4_ack_i,
    output wire s5_cyc_o,  output wire s5_stb_o,  input wire [31:0] s5_dat_i,  input wire s5_ack_i,
    output wire s6_cyc_o,  output wire s6_stb_o,  input wire [31:0] s6_dat_i,  input wire s6_ack_i,
    output wire s7_cyc_o,  output wire s7_stb_o,  input wire [31:0] s7_dat_i,  input wire s7_ack_i,
    output wire s8_cyc_o,  output wire s8_stb_o,  input wire [31:0] s8_dat_i,  input wire s8_ack_i,
    output wire s9_cyc_o,  output wire s9_stb_o,  input wire [31:0] s9_dat_i,  input wire s9_ack_i,
    output wire s10_cyc_o, output wire s10_stb_o, input wire [31:0] s10_dat_i, input wire s10_ack_i,
    output wire s11_cyc_o, output wire s11_stb_o, input wire [31:0] s11_dat_i, input wire s11_ack_i,
    output wire s12_cyc_o, output wire s12_stb_o, input wire [31:0] s12_dat_i, input wire s12_ack_i,
    output wire s13_cyc_o, output wire s13_stb_o, input wire [31:0] s13_dat_i, input wire s13_ack_i,
    output wire s14_cyc_o, output wire s14_stb_o, input wire [31:0] s14_dat_i, input wire s14_ack_i,
    output wire s15_cyc_o, output wire s15_stb_o, input wire [31:0] s15_dat_i, input wire s15_ack_i,
    output wire s16_cyc_o, output wire s16_stb_o, input wire [31:0] s16_dat_i, input wire s16_ack_i,
    output wire s17_cyc_o, output wire s17_stb_o, input wire [31:0] s17_dat_i, input wire s17_ack_i,
    output wire s18_cyc_o, output wire s18_stb_o, input wire [31:0] s18_dat_i, input wire s18_ack_i
);

    // 3-Master Round-Robin / Hold-Until-Done Arbiter (2'd0=CPU, 2'd1=DMA, 2'd2=AutoSeq8)
    reg [1:0] grant;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            grant <= 2'd0;
        end else begin
            case (grant)
                2'd0: begin
                    if (!m0_cyc_i) begin
                        if      (m1_cyc_i) grant <= 2'd1;
                        else if (m2_cyc_i) grant <= 2'd2;
                    end
                end
                2'd1: begin
                    if (!m1_cyc_i) begin
                        if      (m2_cyc_i) grant <= 2'd2;
                        else if (m0_cyc_i) grant <= 2'd0;
                        else               grant <= 2'd0;
                    end
                end
                2'd2: begin
                    if (!m2_cyc_i) begin
                        if      (m0_cyc_i) grant <= 2'd0;
                        else if (m1_cyc_i) grant <= 2'd1;
                        else               grant <= 2'd0;
                    end
                end
                default: grant <= 2'd0;
            endcase
        end
    end

    wire        m_cyc  = (grant == 2'd1) ? m1_cyc_i : (grant == 2'd2) ? m2_cyc_i : m0_cyc_i;
    wire        m_stb  = (grant == 2'd1) ? m1_stb_i : (grant == 2'd2) ? m2_stb_i : m0_stb_i;
    assign      s_we_o  = (grant == 2'd1) ? m1_we_i  : (grant == 2'd2) ? m2_we_i  : m0_we_i;
    assign      s_sel_o = (grant == 2'd1) ? m1_sel_i : (grant == 2'd2) ? m2_sel_i : m0_sel_i;
    assign      s_adr_o = (grant == 2'd1) ? m1_adr_i : (grant == 2'd2) ? m2_adr_i : m0_adr_i;
    assign      s_dat_o = (grant == 2'd1) ? m1_dat_i : (grant == 2'd2) ? m2_dat_i : m0_dat_i;

    wire sel_s0  = (s_adr_o[31:16] == 16'h0000);
    wire sel_s1  = (s_adr_o[31:8]  == 24'h1000_00);
    wire sel_s2  = (s_adr_o[31:8]  == 24'h2000_00);
    wire sel_s3  = (s_adr_o[31:8]  == 24'h2000_01);
    wire sel_s4  = (s_adr_o[31:8]  == 24'h2000_02);
    wire sel_s5  = (s_adr_o[31:8]  == 24'h2000_03);
    wire sel_s6  = (s_adr_o[31:8]  == 24'h2000_04);
    wire sel_s7  = (s_adr_o[31:8]  == 24'h2000_05);
    wire sel_s8  = (s_adr_o[31:8]  == 24'h2000_06);
    wire sel_s9  = (s_adr_o[31:8]  == 24'h2000_07);
    wire sel_s10 = (s_adr_o[31:8]  == 24'h2000_08);
    wire sel_s11 = (s_adr_o[31:8]  == 24'h2000_09);
    wire sel_s12 = (s_adr_o[31:30] == 2'b01);      // 0x4000_0000 - 0x7FFF_FFFF Ext WB
    wire sel_s13 = (s_adr_o[31:16] == 16'h3000);   // 0x3000_0000 Mask BootROM
    wire sel_s14 = (s_adr_o[31:8]  == 24'h2000_0A);
    wire sel_s15 = (s_adr_o[31:8]  == 24'h2000_0B);
    wire sel_s16 = (s_adr_o[31:8]  == 24'h2000_0C);
    wire sel_s17 = (s_adr_o[31:8]  == 24'h2000_0D);
    wire sel_s18 = (s_adr_o[31:8]  == 24'h2000_0E);

    wire sel_any = sel_s0 | sel_s1 | sel_s2 | sel_s3 | sel_s4 | sel_s5 | sel_s6 |
                   sel_s7 | sel_s8 | sel_s9 | sel_s10 | sel_s11 | sel_s12 | sel_s13 |
                   sel_s14 | sel_s15 | sel_s16 | sel_s17 | sel_s18;

    assign s0_cyc_o  = m_cyc & sel_s0;  assign s0_stb_o  = m_stb & sel_s0;
    assign s1_cyc_o  = m_cyc & sel_s1;  assign s1_stb_o  = m_stb & sel_s1;
    assign s2_cyc_o  = m_cyc & sel_s2;  assign s2_stb_o  = m_stb & sel_s2;
    assign s3_cyc_o  = m_cyc & sel_s3;  assign s3_stb_o  = m_stb & sel_s3;
    assign s4_cyc_o  = m_cyc & sel_s4;  assign s4_stb_o  = m_stb & sel_s4;
    assign s5_cyc_o  = m_cyc & sel_s5;  assign s5_stb_o  = m_stb & sel_s5;
    assign s6_cyc_o  = m_cyc & sel_s6;  assign s6_stb_o  = m_stb & sel_s6;
    assign s7_cyc_o  = m_cyc & sel_s7;  assign s7_stb_o  = m_stb & sel_s7;
    assign s8_cyc_o  = m_cyc & sel_s8;  assign s8_stb_o  = m_stb & sel_s8;
    assign s9_cyc_o  = m_cyc & sel_s9;  assign s9_stb_o  = m_stb & sel_s9;
    assign s10_cyc_o = m_cyc & sel_s10; assign s10_stb_o = m_stb & sel_s10;
    assign s11_cyc_o = m_cyc & sel_s11; assign s11_stb_o = m_stb & sel_s11;
    assign s12_cyc_o = m_cyc & sel_s12; assign s12_stb_o = m_stb & sel_s12;
    assign s13_cyc_o = m_cyc & sel_s13; assign s13_stb_o = m_stb & sel_s13;
    assign s14_cyc_o = m_cyc & sel_s14; assign s14_stb_o = m_stb & sel_s14;
    assign s15_cyc_o = m_cyc & sel_s15; assign s15_stb_o = m_stb & sel_s15;
    assign s16_cyc_o = m_cyc & sel_s16; assign s16_stb_o = m_stb & sel_s16;
    assign s17_cyc_o = m_cyc & sel_s17; assign s17_stb_o = m_stb & sel_s17;
    assign s18_cyc_o = m_cyc & sel_s18; assign s18_stb_o = m_stb & sel_s18;

    reg [31:0] m_dat;
    reg        m_ack;
    always @(*) begin
        if      (sel_s0)  begin m_dat = s0_dat_i;  m_ack = s0_ack_i;  end
        else if (sel_s1)  begin m_dat = s1_dat_i;  m_ack = s1_ack_i;  end
        else if (sel_s2)  begin m_dat = s2_dat_i;  m_ack = s2_ack_i;  end
        else if (sel_s3)  begin m_dat = s3_dat_i;  m_ack = s3_ack_i;  end
        else if (sel_s4)  begin m_dat = s4_dat_i;  m_ack = s4_ack_i;  end
        else if (sel_s5)  begin m_dat = s5_dat_i;  m_ack = s5_ack_i;  end
        else if (sel_s6)  begin m_dat = s6_dat_i;  m_ack = s6_ack_i;  end
        else if (sel_s7)  begin m_dat = s7_dat_i;  m_ack = s7_ack_i;  end
        else if (sel_s8)  begin m_dat = s8_dat_i;  m_ack = s8_ack_i;  end
        else if (sel_s9)  begin m_dat = s9_dat_i;  m_ack = s9_ack_i;  end
        else if (sel_s10) begin m_dat = s10_dat_i; m_ack = s10_ack_i; end
        else if (sel_s11) begin m_dat = s11_dat_i; m_ack = s11_ack_i; end
        else if (sel_s12) begin m_dat = s12_dat_i; m_ack = s12_ack_i; end
        else if (sel_s13) begin m_dat = s13_dat_i; m_ack = s13_ack_i; end
        else if (sel_s14) begin m_dat = s14_dat_i; m_ack = s14_ack_i; end
        else if (sel_s15) begin m_dat = s15_dat_i; m_ack = s15_ack_i; end
        else if (sel_s16) begin m_dat = s16_dat_i; m_ack = s16_ack_i; end
        else if (sel_s17) begin m_dat = s17_dat_i; m_ack = s17_ack_i; end
        else if (sel_s18) begin m_dat = s18_dat_i; m_ack = s18_ack_i; end
        else              begin m_dat = 32'hDEAD_BEEF; m_ack = m_cyc & m_stb & ~sel_any; end
    end

    assign m0_dat_o = m_dat;
    assign m1_dat_o = m_dat;
    assign m2_dat_o = m_dat;
    assign m0_ack_o = (grant == 2'd0) ? m_ack : 1'b0;
    assign m1_ack_o = (grant == 2'd1) ? m_ack : 1'b0;
    assign m2_ack_o = (grant == 2'd2) ? m_ack : 1'b0;

endmodule
