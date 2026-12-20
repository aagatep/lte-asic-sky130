# =============================================================================
# Makefile — Lumina-IoT-130 (4G/5G LTE-IoT + PicoRISC-V Wishbone SoC ASIC)
# =============================================================================

LTE_RTL_SRCS = \
	rtl/pdk/icg_cell.v \
	rtl/pdk/sram_128x32.v \
	rtl/lte_pmu_aon.v \
	rtl/lte_spi_regfile.v \
	rtl/lte_dfe_dcoc.v \
	rtl/lte_npss_sync.v \
	rtl/lte_fft128.v \
	rtl/lte_fec_codec.v \
	rtl/lte_crc.v \
	rtl/lte_gold_scrambler.v \
	rtl/lte_tx_mod.v \
	rtl/lte_iot_asic_top.v

SOC_RTL_SRCS = \
	$(LTE_RTL_SRCS) \
	rtl/pdk/clk_mux_glitchfree.v \
	rtl/pdk/clk_gen_scalable.v \
	rtl/soc/picorv32_lite.v \
	rtl/soc/wb_sram.v \
	rtl/soc/wb_bootrom.v \
	rtl/soc/wb_interconnect.v \
	rtl/soc/wb_gpio.v \
	rtl/soc/wb_intc.v \
	rtl/soc/wb_dma.v \
	rtl/soc/wb_i2c.v \
	rtl/soc/wb_spi_master.v \
	rtl/soc/wb_timer.v \
	rtl/soc/wb_debug_console.v \
	rtl/soc/wb_usim.v \
	rtl/soc/wb_aes128.v \
	rtl/soc/wb_ble_radio.v \
	rtl/soc/wb_sf_router.v \
	rtl/soc/wb_autoseq8.v \
	rtl/soc/aon_ulp_ctrl.v \
	rtl/soc/wb_gps_1pps.v \
	rtl/soc/uart_channel.v \
	rtl/soc/wb_uart_dual.v \
	rtl/lte_iot_soc_top.v

BUILD_DIR = build
PYTHON    = python3
CC        = cc
IVERILOG  = iverilog
VVP       = vvp

# Auto-detect local xPack RISC-V GCC or system toolchain
LOCAL_RV_BIN := $(firstword $(wildcard tools/xpack-riscv-none-elf-gcc*/bin))
ifneq ($(LOCAL_RV_BIN),)
  RV_PREFIX ?= $(LOCAL_RV_BIN)/riscv-none-elf-
else
  RV_PREFIX ?= riscv-none-elf-
endif

RV_GCC     = $(RV_PREFIX)gcc
RV_OBJCOPY = $(RV_PREFIX)objcopy
RV_OBJDUMP = $(RV_PREFIX)objdump
RV_CFLAGS  = -march=rv32i_zicsr -mabi=ilp32 -Os -Wall -Wextra -ffreestanding -nostdlib -nostartfiles -Ifw/include

.PHONY: all verify lint tapeout-audit signoff synth sim-gls c-sanity sim-py fw fw-mesh fw-ulp fw-gps-uart fw-clk-uart fw-pseudo-host fw-periph-ulp fw-emerg-lte fw-emerg-ble-audio fw-xover-lte2ble fw-xover-ble2lte sim-all sim-top sim-soc sim-boot sim-mesh sim-ulp sim-gps-uart sim-clk-uart sim-pseudo-host sim-periph-ulp sim-emerg-lte sim-emerg-ble-audio sim-xover-lte2ble sim-xover-ble2lte sim-fft sim-fec sim-npss gds-ihp gds-sky130 clean

all: verify

verify: lint tapeout-audit c-sanity sim-py sim-all

lint:
	$(PYTHON) sim/rtl_static_check.py

tapeout-audit:
	$(PYTHON) sim/tapeout_readiness_check.py

signoff:
	bash flow/scripts/tapeout_signoff.sh

c-sanity: $(BUILD_DIR)
	$(CC) -O2 -Wall -Wextra -Ifw/include sw/lte_phy_sanity.c -lm -o $(BUILD_DIR)/lte_phy_sanity
	./$(BUILD_DIR)/lte_phy_sanity

sim-py:
	$(PYTHON) sim/lte_asic_sim.py

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# ---------------- Bare-Metal RISC-V C Firmware Build ----------------
fw: $(BUILD_DIR)/sanity_soc_test.hex

$(BUILD_DIR)/sanity_soc_test.elf: fw/crt0.S fw/sanity_soc_test.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/sanity_soc_test.c -o $@ -lgcc
	$(RV_OBJDUMP) -d $@ > $(BUILD_DIR)/sanity_soc_test.dis

$(BUILD_DIR)/sanity_soc_test.bin: $(BUILD_DIR)/sanity_soc_test.elf
	$(RV_OBJCOPY) -O binary $< $@

$(BUILD_DIR)/sanity_soc_test.hex: $(BUILD_DIR)/sanity_soc_test.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-mesh: $(BUILD_DIR)/mesh_sf_bringup.hex

$(BUILD_DIR)/mesh_sf_bringup.elf: fw/crt0.S fw/mesh_sf_bringup.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/mesh_sf_bringup.c -o $@ -lgcc
	$(RV_OBJDUMP) -d $@ > $(BUILD_DIR)/mesh_sf_bringup.dis

$(BUILD_DIR)/mesh_sf_bringup.bin: $(BUILD_DIR)/mesh_sf_bringup.elf
	$(RV_OBJCOPY) -O binary $< $@

$(BUILD_DIR)/mesh_sf_bringup.hex: $(BUILD_DIR)/mesh_sf_bringup.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-ulp: $(BUILD_DIR)/ulp_autoseq_test.hex

$(BUILD_DIR)/ulp_autoseq_test.elf: fw/crt0.S fw/ulp_autoseq_test.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/ulp_autoseq_test.c -o $@ -lgcc
	$(RV_OBJDUMP) -d $@ > $(BUILD_DIR)/ulp_autoseq_test.dis

$(BUILD_DIR)/ulp_autoseq_test.bin: $(BUILD_DIR)/ulp_autoseq_test.elf
	$(RV_OBJCOPY) -O binary $< $@

$(BUILD_DIR)/ulp_autoseq_test.hex: $(BUILD_DIR)/ulp_autoseq_test.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-gps-uart: $(BUILD_DIR)/gps_uart_ham_test.hex

$(BUILD_DIR)/gps_uart_ham_test.elf: fw/crt0.S fw/gps_uart_ham_test.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/gps_uart_ham_test.c -o $@ -lgcc
	$(RV_OBJDUMP) -d $@ > $(BUILD_DIR)/gps_uart_ham_test.dis

$(BUILD_DIR)/gps_uart_ham_test.bin: $(BUILD_DIR)/gps_uart_ham_test.elf
	$(RV_OBJCOPY) -O binary $< $@

$(BUILD_DIR)/gps_uart_ham_test.hex: $(BUILD_DIR)/gps_uart_ham_test.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-clk-uart: $(BUILD_DIR)/clk_scale_uart_mbps_test.hex

$(BUILD_DIR)/clk_scale_uart_mbps_test.elf: fw/crt0.S fw/clk_scale_uart_mbps_test.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/clk_scale_uart_mbps_test.c -o $@ -lgcc
	$(RV_OBJDUMP) -d $@ > $(BUILD_DIR)/clk_scale_uart_mbps_test.dis

$(BUILD_DIR)/clk_scale_uart_mbps_test.bin: $(BUILD_DIR)/clk_scale_uart_mbps_test.elf
	$(RV_OBJCOPY) -O binary $< $@

$(BUILD_DIR)/clk_scale_uart_mbps_test.hex: $(BUILD_DIR)/clk_scale_uart_mbps_test.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-pseudo-host: $(BUILD_DIR)/pseudo_host_lte_ble_test.hex

$(BUILD_DIR)/pseudo_host_lte_ble_test.elf: fw/crt0.S fw/pseudo_host_lte_ble_test.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/pseudo_host_lte_ble_test.c -o $@ -lgcc
	$(RV_OBJDUMP) -d $@ > $(BUILD_DIR)/pseudo_host_lte_ble_test.dis

$(BUILD_DIR)/pseudo_host_lte_ble_test.bin: $(BUILD_DIR)/pseudo_host_lte_ble_test.elf
	$(RV_OBJCOPY) -O binary $< $@

$(BUILD_DIR)/pseudo_host_lte_ble_test.hex: $(BUILD_DIR)/pseudo_host_lte_ble_test.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-periph-ulp: $(BUILD_DIR)/periph_ulp_wakeup_test.hex

$(BUILD_DIR)/periph_ulp_wakeup_test.elf: fw/crt0.S fw/periph_ulp_wakeup_test.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/periph_ulp_wakeup_test.c -o $@ -lgcc
	$(RV_OBJDUMP) -d $@ > $(BUILD_DIR)/periph_ulp_wakeup_test.dis

$(BUILD_DIR)/periph_ulp_wakeup_test.bin: $(BUILD_DIR)/periph_ulp_wakeup_test.elf
	$(RV_OBJCOPY) -O binary $< $@

$(BUILD_DIR)/periph_ulp_wakeup_test.hex: $(BUILD_DIR)/periph_ulp_wakeup_test.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-emerg-lte: $(BUILD_DIR)/emergency_lte_bcast_tx.hex $(BUILD_DIR)/emergency_lte_bcast_rx.hex

$(BUILD_DIR)/emergency_lte_bcast_tx.elf: fw/crt0.S fw/emergency_lte_bcast_tx.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/emergency_lte_bcast_tx.c -o $@ -lgcc
$(BUILD_DIR)/emergency_lte_bcast_tx.bin: $(BUILD_DIR)/emergency_lte_bcast_tx.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/emergency_lte_bcast_tx.hex: $(BUILD_DIR)/emergency_lte_bcast_tx.bin
	$(PYTHON) fw/bin2hex.py $< $@

$(BUILD_DIR)/emergency_lte_bcast_rx.elf: fw/crt0.S fw/emergency_lte_bcast_rx.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/emergency_lte_bcast_rx.c -o $@ -lgcc
$(BUILD_DIR)/emergency_lte_bcast_rx.bin: $(BUILD_DIR)/emergency_lte_bcast_rx.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/emergency_lte_bcast_rx.hex: $(BUILD_DIR)/emergency_lte_bcast_rx.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-emerg-ble-audio: $(BUILD_DIR)/emergency_ble_audio_tx.hex $(BUILD_DIR)/emergency_ble_audio_rx.hex

$(BUILD_DIR)/emergency_ble_audio_tx.elf: fw/crt0.S fw/emergency_ble_audio_tx.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/emergency_ble_audio_tx.c -o $@ -lgcc
$(BUILD_DIR)/emergency_ble_audio_tx.bin: $(BUILD_DIR)/emergency_ble_audio_tx.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/emergency_ble_audio_tx.hex: $(BUILD_DIR)/emergency_ble_audio_tx.bin
	$(PYTHON) fw/bin2hex.py $< $@

$(BUILD_DIR)/emergency_ble_audio_rx.elf: fw/crt0.S fw/emergency_ble_audio_rx.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/emergency_ble_audio_rx.c -o $@ -lgcc
$(BUILD_DIR)/emergency_ble_audio_rx.bin: $(BUILD_DIR)/emergency_ble_audio_rx.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/emergency_ble_audio_rx.hex: $(BUILD_DIR)/emergency_ble_audio_rx.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-xover-lte2ble: $(BUILD_DIR)/xover_lte_tx_audio.hex $(BUILD_DIR)/xover_bridge_lte_to_ble.hex $(BUILD_DIR)/xover_ble_rx_audio.hex

$(BUILD_DIR)/xover_lte_tx_audio.elf: fw/crt0.S fw/xover_lte_tx_audio.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/xover_lte_tx_audio.c -o $@ -lgcc
$(BUILD_DIR)/xover_lte_tx_audio.bin: $(BUILD_DIR)/xover_lte_tx_audio.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/xover_lte_tx_audio.hex: $(BUILD_DIR)/xover_lte_tx_audio.bin
	$(PYTHON) fw/bin2hex.py $< $@

$(BUILD_DIR)/xover_bridge_lte_to_ble.elf: fw/crt0.S fw/xover_bridge_lte_to_ble.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/xover_bridge_lte_to_ble.c -o $@ -lgcc
$(BUILD_DIR)/xover_bridge_lte_to_ble.bin: $(BUILD_DIR)/xover_bridge_lte_to_ble.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/xover_bridge_lte_to_ble.hex: $(BUILD_DIR)/xover_bridge_lte_to_ble.bin
	$(PYTHON) fw/bin2hex.py $< $@

$(BUILD_DIR)/xover_ble_rx_audio.elf: fw/crt0.S fw/xover_ble_rx_audio.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/xover_ble_rx_audio.c -o $@ -lgcc
$(BUILD_DIR)/xover_ble_rx_audio.bin: $(BUILD_DIR)/xover_ble_rx_audio.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/xover_ble_rx_audio.hex: $(BUILD_DIR)/xover_ble_rx_audio.bin
	$(PYTHON) fw/bin2hex.py $< $@

fw-xover-ble2lte: $(BUILD_DIR)/xover_ble_tx_audio.hex $(BUILD_DIR)/xover_bridge_ble_to_lte.hex $(BUILD_DIR)/xover_lte_rx_audio.hex

$(BUILD_DIR)/xover_ble_tx_audio.elf: fw/crt0.S fw/xover_ble_tx_audio.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/xover_ble_tx_audio.c -o $@ -lgcc
$(BUILD_DIR)/xover_ble_tx_audio.bin: $(BUILD_DIR)/xover_ble_tx_audio.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/xover_ble_tx_audio.hex: $(BUILD_DIR)/xover_ble_tx_audio.bin
	$(PYTHON) fw/bin2hex.py $< $@

$(BUILD_DIR)/xover_bridge_ble_to_lte.elf: fw/crt0.S fw/xover_bridge_ble_to_lte.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/xover_bridge_ble_to_lte.c -o $@ -lgcc
$(BUILD_DIR)/xover_bridge_ble_to_lte.bin: $(BUILD_DIR)/xover_bridge_ble_to_lte.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/xover_bridge_ble_to_lte.hex: $(BUILD_DIR)/xover_bridge_ble_to_lte.bin
	$(PYTHON) fw/bin2hex.py $< $@

$(BUILD_DIR)/xover_lte_rx_audio.elf: fw/crt0.S fw/xover_lte_rx_audio.c fw/include/soc_regs.h fw/linker.ld | $(BUILD_DIR)
	$(RV_GCC) $(RV_CFLAGS) -T fw/linker.ld fw/crt0.S fw/xover_lte_rx_audio.c -o $@ -lgcc
$(BUILD_DIR)/xover_lte_rx_audio.bin: $(BUILD_DIR)/xover_lte_rx_audio.elf
	$(RV_OBJCOPY) -O binary $< $@
$(BUILD_DIR)/xover_lte_rx_audio.hex: $(BUILD_DIR)/xover_lte_rx_audio.bin
	$(PYTHON) fw/bin2hex.py $< $@

# ---------------- Icarus Verilog RTL Simulations ----------------
sim-fft: $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_fft128.vvp rtl/pdk/sram_128x32.v rtl/lte_fft128.v tb/tb_fft128.v
	$(VVP) $(BUILD_DIR)/tb_fft128.vvp

sim-fec: $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_fec_codec.vvp rtl/lte_fec_codec.v rtl/lte_crc.v tb/tb_fec_codec.v
	$(VVP) $(BUILD_DIR)/tb_fec_codec.vvp

sim-npss: $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_npss_sync.vvp rtl/lte_npss_sync.v tb/tb_npss_sync.v
	$(VVP) $(BUILD_DIR)/tb_npss_sync.vvp

sim-top: $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_top.vvp $(LTE_RTL_SRCS) tb/tb_lte_iot_asic_top.v
	$(VVP) $(BUILD_DIR)/tb_top.vvp

sim-soc: fw $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_soc.vvp $(SOC_RTL_SRCS) tb/tb_lte_iot_soc_top.v
	$(VVP) $(BUILD_DIR)/tb_soc.vvp

sim-boot: $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_boot.vvp $(SOC_RTL_SRCS) tb/tb_bootrom_spi_flash.v
	$(VVP) $(BUILD_DIR)/tb_boot.vvp

sim-mesh: fw-mesh $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_mesh.vvp $(SOC_RTL_SRCS) tb/tb_store_forward_mesh.v
	$(VVP) $(BUILD_DIR)/tb_mesh.vvp

sim-ulp: fw-ulp $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_ulp.vvp $(SOC_RTL_SRCS) tb/tb_ulp_autoseq8.v
	$(VVP) $(BUILD_DIR)/tb_ulp.vvp

sim-gps-uart: fw-gps-uart $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_gps_uart.vvp $(SOC_RTL_SRCS) tb/tb_gps_uart_ham.v
	$(VVP) $(BUILD_DIR)/tb_gps_uart.vvp

sim-clk-uart: fw-clk-uart $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_clk_uart.vvp $(SOC_RTL_SRCS) tb/tb_clk_scale_uart_mbps.v
	$(VVP) $(BUILD_DIR)/tb_clk_uart.vvp

sim-pseudo-host: fw-pseudo-host $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_pseudo_host.vvp $(SOC_RTL_SRCS) tb/tb_pseudo_host_lte_ble.v
	$(VVP) $(BUILD_DIR)/tb_pseudo_host.vvp

sim-periph-ulp: fw-periph-ulp $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_periph_ulp.vvp $(SOC_RTL_SRCS) tb/tb_periph_ulp_wakeup.v
	$(VVP) $(BUILD_DIR)/tb_periph_ulp.vvp

sim-emerg-lte: fw-emerg-lte $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_emerg_lte.vvp $(SOC_RTL_SRCS) tb/tb_emergency_lte_tx_to_rx.v
	$(VVP) $(BUILD_DIR)/tb_emerg_lte.vvp

sim-emerg-ble-audio: fw-emerg-ble-audio $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_emerg_ble_aud.vvp $(SOC_RTL_SRCS) tb/tb_emergency_ble_audio_tx_to_rx.v
	$(VVP) $(BUILD_DIR)/tb_emerg_ble_aud.vvp

sim-xover-lte2ble: fw-xover-lte2ble $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_xover_l2b.vvp $(SOC_RTL_SRCS) tb/tb_xover_lte_tx_to_ble_rx_audio.v
	$(VVP) $(BUILD_DIR)/tb_xover_l2b.vvp

sim-xover-ble2lte: fw-xover-ble2lte $(BUILD_DIR)
	$(IVERILOG) -g2001 -Wall -o $(BUILD_DIR)/tb_xover_b2l.vvp $(SOC_RTL_SRCS) tb/tb_xover_ble_tx_to_lte_rx_audio.v
	$(VVP) $(BUILD_DIR)/tb_xover_b2l.vvp

sim-all: sim-fft sim-fec sim-npss sim-top sim-soc sim-boot sim-mesh sim-ulp sim-gps-uart sim-clk-uart sim-pseudo-host sim-periph-ulp sim-emerg-lte sim-emerg-ble-audio sim-xover-lte2ble sim-xover-ble2lte

# Auto-detect local YoWASP Yosys or system Yosys
YOSYS_BIN := $(if $(wildcard tools/eda-venv/bin/yowasp-yosys),tools/eda-venv/bin/yowasp-yosys,yosys)

synth: $(BUILD_DIR)
	$(YOSYS_BIN) -q -l $(BUILD_DIR)/yosys_synth_report.log -s flow/scripts/synth_check.ys
	@echo "[PASS] Yosys synthesis complete -> $(BUILD_DIR)/lte_iot_soc_synth.v"

sim-gls: $(BUILD_DIR)/lte_iot_soc_synth.v
	$(IVERILOG) -g2001 -o $(BUILD_DIR)/tb_gls_bootrom.vvp rtl/pdk/icg_cell.v rtl/pdk/sram_128x32.v rtl/soc/wb_sram.v $(BUILD_DIR)/lte_iot_soc_synth.v tb/tb_gls_bootrom_synth.v
	$(VVP) $(BUILD_DIR)/tb_gls_bootrom.vvp

$(BUILD_DIR)/lte_iot_soc_synth.v: $(SOC_RTL_SRCS) flow/scripts/synth_check.ys | $(BUILD_DIR)
	$(MAKE) synth

# ---------------- LibreLane RTL-to-GDSII Targets ----------------
gds-ihp:
	librelane flow/ihp_sg13g2/config.json

gds-sky130:
	librelane flow/sky130/config.json

clean:
	rm -rf $(BUILD_DIR) *.vcd
