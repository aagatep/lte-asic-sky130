# =============================================================================
# Multi-Clock SDC Timing Constraints — Lumina-IoT-130 SoC (IHP SG13G2 1.2V)
# =============================================================================

create_clock -name clk_bb -period 65.104 [get_ports clk_bb]
set_clock_uncertainty 0.50 [get_clocks clk_bb]
set_clock_transition  0.25 [get_clocks clk_bb]

create_clock -name clk_aon -period 1000.0 [get_ports clk_aon]
set_clock_uncertainty 1.00 [get_clocks clk_aon]
set_clock_transition  0.50 [get_clocks clk_aon]

create_clock -name clk_hf_128m -period 7.8125 [get_ports clk_hf_128m]
set_clock_uncertainty 0.25 [get_clocks clk_hf_128m]
set_clock_transition  0.15 [get_clocks clk_hf_128m]

create_clock -name host_spi_sclk -period 250.0 [get_ports host_spi_sclk]

set_clock_groups -asynchronous \
    -group [get_clocks clk_bb] \
    -group [get_clocks clk_aon] \
    -group [get_clocks clk_hf_128m] \
    -group [get_clocks host_spi_sclk]

set_false_path -from [get_ports rst_n]
set_false_path -from [get_ports boot_sel_i]
set_false_path -from [get_ports dft_scan_en_i]
set_false_path -from [get_ports wake_in]
set_false_path -from [get_ports ext_irq_i]

# Baseband I/Q, Global Multi-Band RF & BLE Radio Interface
set_input_delay  -clock clk_bb -max 10.0 [get_ports {iq_rx_valid iq_rx_i[*] iq_rx_q[*] ble_rx_bit_i ble_rx_valid_i}]
set_output_delay -clock clk_bb -max 10.0 [get_ports {iq_tx_valid iq_tx_i[*] iq_tx_q[*] rf_gain_ctrl[*] rf_band_sel[*] rf_ant_sw[*] ble_tx_en_o ble_tx_bit_o ble_tx_valid_o ble_ch_o[*] aud_bclk_o aud_lrclk_o aud_sdata_o}]

# External Wishbone Expansion Bus, Nano-SIM (ISO 7816-3), GPS/1PPS, Dual UART & Peripherals
set_input_delay  -clock clk_bb -max 15.0 [get_ports {ext_wb_dat_i[*] ext_wb_ack_i gpio_in[*] i2c_scl_i i2c_sda_i spi_m_miso host_spi_cs_n host_spi_mosi sim_io_i sim_det_i gps_rf_valid_i gps_rf_i_i gps_1pps_i uart0_rx_i uart1_rx_i uart1_cts_i}]
set_output_delay -clock clk_bb -max 15.0 [get_ports {ext_wb_cyc_o ext_wb_stb_o ext_wb_we_o ext_wb_sel_o[*] ext_wb_adr_o[*] ext_wb_dat_o[*] gpio_out[*] gpio_oe[*] i2c_scl_oe i2c_sda_oe spi_m_sclk spi_m_mosi spi_m_cs_n[*] pwm_o host_spi_miso sim_clk_o sim_rst_n_o sim_vcc_en_o sim_vcc_3v0_o sim_io_oe gps_pwr_en_o gps_1pps_o uart0_tx_o uart1_tx_o uart1_rts_o tcxo_en_o pll_en_o cpu_sleeping_o cpu_halted_o test_done_o test_result_o[*]}]

# AON PMU Outputs
set_output_delay -clock clk_aon -max 25.0 [get_ports {pmu_bb_pwr_en pmu_bb_iso_en pmu_bb_ret_en pmu_rf_en pmu_rx_en pmu_tx_en}]

set_load 0.05 [all_outputs]
set_max_fanout 16 [current_design]
