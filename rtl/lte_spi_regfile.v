// =============================================================================
// Module:  lte_spi_regfile
// Project: Lumina-IoT-130 (4G LTE NB-IoT / 5G mMTC Ultra-Low-Power ASIC)
// Description:
//   SPI Mode-0 Slave Interface, Control/Status Register (CSR) File, and
//   64-byte TX / RX Packet FIFOs for embedded IoT Host MCU control.
//   Frame format (24-bit MSB-first):
//     Bit [23]    : 1 = Write, 0 = Read
//     Bit [22:16] : 7-bit Register Address
//     Bit [15:0]  : 16-bit Write Data (MOSI) / Read Data (MISO)
// =============================================================================
`timescale 1ns/1ps

module lte_spi_regfile (
    input  wire        clk_bb,
    input  wire        rst_n,

    // SPI Slave Pins (Mode 0: CPOL=0, CPHA=0)
    input  wire        spi_sclk,
    input  wire        spi_cs_n,
    input  wire        spi_mosi,
    output reg         spi_miso,

    // Native Wishbone B4 Slave CSR Interface (for on-chip PicoRISC-V & DMA)
    input  wire        wb_cyc_i,
    input  wire        wb_stb_i,
    input  wire        wb_we_i,
    input  wire [3:0]  wb_sel_i,
    input  wire [31:0] wb_adr_i,
    input  wire [31:0] wb_dat_i,
    output reg  [31:0] wb_dat_o,
    output reg         wb_ack_o,

    // Control Outputs to ASIC Subsystems
    output reg         cfg_soft_rst,
    output reg         cfg_tx_start,
    output reg         cfg_rx_en,
    output reg         cfg_sync_en,
    output reg         cfg_loopback_en,
    output reg  [1:0]  cfg_mod_order,
    output reg         cfg_crc24_sel,
    output reg         cfg_ltem_mode,    // 0 = NB-IoT (1 PRB / 12 SC), 1 = LTE-M (6 PRB / 72 SC)
    output reg         cfg_d2d_mode,     // 1 = Off-grid SIM-less LTE D2D Sidelink (no eNodeB needed)
    output reg  [4:0]  cfg_rf_band_sel,  // Global LTE Band ID (B1..B28/B66)
    output reg  [2:0]  cfg_rf_ant_sw,    // RF Front-End Multi-Band Switch Control

    output reg         cfg_enter_psm,
    output reg         cfg_enter_edrx,
    output reg         cfg_force_active,
    output reg  [4:0]  cfg_cg_override,
    output reg  [15:0] cfg_t3324_ticks,
    output reg  [15:0] cfg_t3412_ticks,
    output reg  [15:0] cfg_edrx_ticks,

    output reg  [8:0]  cfg_cell_id,
    output reg  [30:0] cfg_scram_seed,
    output reg         cfg_dcoc_en,
    output reg  [2:0]  cfg_dcoc_shift,
    output reg         cfg_agc_en,
    output reg  [7:0]  cfg_agc_target,
    output reg  [15:0] cfg_sync_thresh,
    output reg  [6:0]  cfg_tx_len,

    // Status & Telemetry Inputs from Subsystems
    input  wire [2:0]  st_pmu_state,
    input  wire        st_sync_locked,
    input  wire        st_tx_busy,
    input  wire        st_rx_valid,
    input  wire        st_crc_ok,
    input  wire        st_fft_busy,
    input  wire [11:0] st_rssi,
    input  wire [3:0]  st_rf_gain,
    input  wire [15:0] st_sync_metric,
    input  wire [15:0] st_sync_cfo,

    // Event pulses for IRQ latch
    input  wire        evt_sync_lock,
    input  wire        evt_rx_pkt,
    input  wire        evt_tx_done,
    input  wire        evt_pmu_wake,
    input  wire        evt_crc_err,
    output wire        irq_n,

    // TX FIFO read interface (consumed by TX PHY)
    input  wire        tx_fifo_pop,
    output wire [7:0]  tx_fifo_rdata,
    output wire        tx_fifo_empty,

    // RX FIFO write interface (produced by RX PHY)
    input  wire        rx_fifo_push,
    input  wire [7:0]  rx_fifo_wdata,
    output wire        rx_fifo_full
);

    localparam [15:0] CHIP_ID_VAL = 16'h1305; // 130nm 4G/5G mMTC

    // Synchronize SPI pins into clk_bb (oversampled; supports SPI up to clk_bb/4)
    reg [2:0] sclk_s;
    reg [2:0] cs_n_s;
    reg [1:0] mosi_s;

    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            sclk_s <= 3'b000;
            cs_n_s <= 3'b111;
            mosi_s <= 2'b00;
        end else begin
            sclk_s <= {sclk_s[1:0], spi_sclk};
            cs_n_s <= {cs_n_s[1:0], spi_cs_n};
            mosi_s <= {mosi_s[0],   spi_mosi};
        end
    end

    wire sclk_rise = (sclk_s[2:1] == 2'b01);
    wire sclk_fall = (sclk_s[2:1] == 2'b10);
    wire cs_active = ~cs_n_s[1];
    wire cs_fall   = (cs_n_s[2:1] == 2'b10);
    wire mosi_bit  = mosi_s[1];

    // SPI Shift Engine
    reg [4:0]  bit_cnt;
    reg        spi_rw;
    reg [6:0]  spi_addr;
    reg [15:0] rx_shift;
    reg [15:0] tx_shift;
    reg        reg_wr_pulse;
    reg        reg_rd_pop_rx;

    // IRQ Registers
    reg [4:0]  irq_status;
    reg [4:0]  irq_mask;
    assign irq_n = ~|(irq_status & irq_mask);

    // 64-Byte TX & RX FIFOs
    reg [7:0] tx_mem [0:63];
    reg [6:0] tx_wr_ptr, tx_rd_ptr;
    wire [6:0] tx_cnt = tx_wr_ptr - tx_rd_ptr;
    assign tx_fifo_empty = (tx_cnt == 7'd0);
    assign tx_fifo_rdata = tx_mem[tx_rd_ptr[5:0]];

    reg [7:0] rx_mem [0:63];
    reg [6:0] rx_wr_ptr, rx_rd_ptr;
    wire [6:0] rx_cnt = rx_wr_ptr - rx_rd_ptr;
    assign rx_fifo_full = (rx_cnt == 7'd64);

    // Read-mux function (head wire avoids array sensitivity warning in Verilog-2001)
    wire [7:0] rx_fifo_head = rx_mem[rx_rd_ptr[5:0]];

    // Wishbone CSR decode (register index = wb_adr_i[8:2])
    wire       wb_req      = wb_cyc_i && wb_stb_i && !wb_ack_o;
    wire       wb_wr_pulse = wb_req && wb_we_i;
    wire       wb_rd_pop   = wb_req && !wb_we_i && (wb_adr_i[8:2] == 7'h12);

    // Unified CSR Read Mux (shared by SPI Slave & Wishbone)
    wire [6:0] active_rd_addr = wb_req ? wb_adr_i[8:2] : spi_addr;
    reg [15:0] rd_mux;
    always @(*) begin
        case (active_rd_addr)
            7'h00: rd_mux = CHIP_ID_VAL;
            7'h01: rd_mux = {6'd0, cfg_d2d_mode, cfg_ltem_mode, cfg_crc24_sel, cfg_mod_order, cfg_loopback_en,
                             cfg_sync_en, cfg_rx_en, cfg_tx_start, cfg_soft_rst};
            7'h02: rd_mux = {1'b0, rx_cnt, st_fft_busy, st_crc_ok, st_rx_valid,
                             st_tx_busy, st_sync_locked, st_pmu_state};
            7'h03: rd_mux = {11'd0, irq_status};
            7'h04: rd_mux = {11'd0, irq_mask};
            7'h05: rd_mux = {8'd0, cfg_cg_override, cfg_force_active, cfg_enter_edrx, cfg_enter_psm};
            7'h06: rd_mux = cfg_t3324_ticks;
            7'h07: rd_mux = cfg_t3412_ticks;
            7'h08: rd_mux = cfg_edrx_ticks;
            7'h09: rd_mux = {7'd0, cfg_cell_id};
            7'h0A: rd_mux = cfg_scram_seed[15:0];
            7'h0B: rd_mux = {1'b0, cfg_scram_seed[30:16]};
            7'h0C: rd_mux = {cfg_agc_target, 3'd0, cfg_agc_en, cfg_dcoc_shift, cfg_dcoc_en};
            7'h0D: rd_mux = {st_rf_gain, st_rssi};
            7'h0E: rd_mux = st_sync_metric;
            7'h0F: rd_mux = st_sync_cfo;
            7'h10: rd_mux = {9'd0, cfg_tx_len};
            7'h12: rd_mux = {8'd0, rx_fifo_head};
            7'h13: rd_mux = cfg_sync_thresh;
            7'h14: rd_mux = {8'd0, cfg_rf_ant_sw, cfg_rf_band_sel};
            default: rd_mux = 16'h0000;
        endcase
    end

    // SPI Transaction FSM
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            bit_cnt       <= 5'd0;
            spi_rw        <= 1'b0;
            spi_addr      <= 7'd0;
            rx_shift      <= 16'd0;
            tx_shift      <= 16'd0;
            spi_miso      <= 1'b0;
            reg_wr_pulse  <= 1'b0;
            reg_rd_pop_rx <= 1'b0;
        end else begin
            reg_wr_pulse  <= 1'b0;
            reg_rd_pop_rx <= 1'b0;

            if (!cs_active) begin
                bit_cnt  <= 5'd0;
                spi_miso <= 1'b0;
            end else if (cs_fall) begin
                bit_cnt  <= 5'd0;
            end else begin
                if (sclk_rise) begin
                    if (bit_cnt == 5'd0) begin
                        spi_rw <= mosi_bit;
                    end else if (bit_cnt <= 5'd7) begin
                        spi_addr <= {spi_addr[5:0], mosi_bit};
                    end else if (bit_cnt <= 5'd23) begin
                        rx_shift <= {rx_shift[14:0], mosi_bit};
                        if (bit_cnt == 5'd23 && spi_rw) begin
                            reg_wr_pulse <= 1'b1;
                        end
                    end
                    bit_cnt <= bit_cnt + 5'd1;
                end else if (sclk_fall) begin
                    if (bit_cnt == 5'd8 && !spi_rw) begin
                        tx_shift <= rd_mux;
                        spi_miso <= rd_mux[15];
                        if (spi_addr == 7'h12)
                            reg_rd_pop_rx <= 1'b1;
                    end else if (bit_cnt > 5'd8 && !spi_rw) begin
                        tx_shift <= {tx_shift[14:0], 1'b0};
                        spi_miso <= tx_shift[14];
                    end
                end
            end
        end
    end

    // Wishbone Response Register
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            wb_ack_o <= 1'b0;
            wb_dat_o <= 32'd0;
        end else begin
            wb_ack_o <= wb_req;
            if (wb_req && !wb_we_i)
                wb_dat_o <= {16'd0, rd_mux};
        end
    end

    // Unified write address/data (Wishbone takes priority when active)
    wire        csr_wr_en   = wb_wr_pulse | reg_wr_pulse;
    wire [6:0]  csr_wr_addr = wb_wr_pulse ? wb_adr_i[8:2]  : spi_addr;
    wire [15:0] csr_wr_data = wb_wr_pulse ? wb_dat_i[15:0] : rx_shift;

    // CSR Register File & FIFO Control
    always @(posedge clk_bb or negedge rst_n) begin
        if (!rst_n) begin
            cfg_soft_rst     <= 1'b0;
            cfg_tx_start     <= 1'b0;
            cfg_rx_en        <= 1'b0;
            cfg_sync_en      <= 1'b1;
            cfg_loopback_en  <= 1'b0;
            cfg_mod_order    <= 2'b01;     // QPSK default
            cfg_crc24_sel    <= 1'b0;      // CRC-16 default
            cfg_ltem_mode    <= 1'b0;      // NB-IoT 1-PRB default (1 = LTE-M 6-PRB)
            cfg_d2d_mode     <= 1'b0;      // Off-grid SIM-less D2D Sidelink disabled by default
            cfg_rf_band_sel  <= 5'd20;     // Default Band 20 (800 MHz); programmable B1..B28
            cfg_rf_ant_sw    <= 3'd0;
            cfg_enter_psm    <= 1'b1;
            cfg_enter_edrx   <= 1'b0;
            cfg_force_active <= 1'b0;
            cfg_cg_override  <= 5'b00000;
            cfg_t3324_ticks  <= 16'h0020;
            cfg_t3412_ticks  <= 16'h0100;
            cfg_edrx_ticks   <= 16'h0040;
            cfg_cell_id      <= 9'd0;
            cfg_scram_seed   <= 31'd1;
            cfg_dcoc_en      <= 1'b1;
            cfg_dcoc_shift   <= 3'd3;
            cfg_agc_en       <= 1'b1;
            cfg_agc_target   <= 8'd64;
            cfg_sync_thresh  <= 16'h0400;
            cfg_tx_len       <= 7'd8;
            irq_status       <= 5'd0;
            irq_mask         <= 5'h1F;
            tx_wr_ptr        <= 7'd0;
            tx_rd_ptr        <= 7'd0;
            rx_wr_ptr        <= 7'd0;
            rx_rd_ptr        <= 7'd0;
        end else begin
            // Auto-clear single-shot triggers
            cfg_soft_rst <= 1'b0;
            cfg_tx_start <= 1'b0;

            // Latch hardware IRQ events
            if (evt_sync_lock) irq_status[0] <= 1'b1;
            if (evt_rx_pkt)    irq_status[1] <= 1'b1;
            if (evt_tx_done)   irq_status[2] <= 1'b1;
            if (evt_pmu_wake)  irq_status[3] <= 1'b1;
            if (evt_crc_err)   irq_status[4] <= 1'b1;

            // FIFO Hardware Sides
            if (tx_fifo_pop && !tx_fifo_empty)
                tx_rd_ptr <= tx_rd_ptr + 7'd1;

            if (rx_fifo_push && !rx_fifo_full) begin
                rx_mem[rx_wr_ptr[5:0]] <= rx_fifo_wdata;
                rx_wr_ptr              <= rx_wr_ptr + 7'd1;
            end

            if ((reg_rd_pop_rx || wb_rd_pop) && (rx_cnt != 7'd0))
                rx_rd_ptr <= rx_rd_ptr + 7'd1;

            // SPI or Wishbone Register Writes
            if (csr_wr_en) begin
                case (csr_wr_addr)
                    7'h01: begin
                        cfg_soft_rst    <= csr_wr_data[0];
                        cfg_tx_start    <= csr_wr_data[1];
                        cfg_rx_en       <= csr_wr_data[2];
                        cfg_sync_en     <= csr_wr_data[3];
                        cfg_loopback_en <= csr_wr_data[4];
                        cfg_mod_order   <= csr_wr_data[6:5];
                        cfg_crc24_sel   <= csr_wr_data[7];
                        cfg_ltem_mode   <= csr_wr_data[8];
                        cfg_d2d_mode    <= csr_wr_data[9];
                    end
                    7'h03: irq_status       <= irq_status & ~csr_wr_data[4:0]; // W1C
                    7'h04: irq_mask         <= csr_wr_data[4:0];
                    7'h05: begin
                        cfg_enter_psm    <= csr_wr_data[0];
                        cfg_enter_edrx   <= csr_wr_data[1];
                        cfg_force_active <= csr_wr_data[2];
                        cfg_cg_override  <= csr_wr_data[7:3];
                    end
                    7'h06: cfg_t3324_ticks  <= csr_wr_data;
                    7'h07: cfg_t3412_ticks  <= csr_wr_data;
                    7'h08: cfg_edrx_ticks   <= csr_wr_data;
                    7'h09: cfg_cell_id      <= csr_wr_data[8:0];
                    7'h0A: cfg_scram_seed[15:0]  <= csr_wr_data;
                    7'h0B: cfg_scram_seed[30:16] <= csr_wr_data[14:0];
                    7'h0C: begin
                        cfg_dcoc_en    <= csr_wr_data[0];
                        cfg_dcoc_shift <= csr_wr_data[3:1];
                        cfg_agc_en     <= csr_wr_data[4];
                        cfg_agc_target <= csr_wr_data[15:8];
                    end
                    7'h10: cfg_tx_len       <= csr_wr_data[6:0];
                    7'h11: begin
                        if (tx_cnt < 7'd64) begin
                            tx_mem[tx_wr_ptr[5:0]] <= csr_wr_data[7:0];
                            tx_wr_ptr              <= tx_wr_ptr + 7'd1;
                        end
                    end
                    7'h13: cfg_sync_thresh  <= csr_wr_data;
                    7'h14: begin
                        cfg_rf_band_sel <= csr_wr_data[4:0];
                        cfg_rf_ant_sw   <= csr_wr_data[7:5];
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
