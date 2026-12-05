# GP32 MiSTer Simulation & GHDL VHDL-to-Verilog Co-Simulation Makefile
# Usage (from repository root):
#   make -C sim gba_cpu_sim      # Synthesize rtl/cpu/gba_cpu.vhd -> sim/build/gba_cpu_sim.v
#   make -C sim test_m1          # Run Milestone 1 testbench (tb_bus_sdram.sv)
#   make -C sim test_m2          # Run Milestone 2 testbench (tb_cpu_cp15.sv)

GHDL      ?= ghdl
IVERILOG  ?= iverilog
VVP       ?= vvp
VERILATOR ?= verilator_bin
BUILD_DIR := build

RTL_M1 := \
	../rtl/mem/gp32_boot_stub_rom.sv \
	../rtl/mem/sdram.sv \
	../rtl/soc/gp32_clkgen.sv \
	../rtl/soc/gp32_ioctl_loader.sv \
	../rtl/soc/s3c2400_misc_stubs.sv \
	../rtl/soc/s3c2400_bus.sv

RTL_M2 := \
	$(BUILD_DIR)/gba_cpu_sim.v \
	../rtl/cpu/arm7tdmi_wrap.sv \
	../rtl/cpu/cp15_stub.sv \
	../rtl/soc/s3c2400_timers_intc.sv

RTL_ARM9 := \
	../rtl/cpu/gp32_arm9_pkg.sv \
	../rtl/cpu/gp32_arm9_thumb.sv \
	../rtl/cpu/gp32_arm9_regfile.sv \
	../rtl/cpu/gp32_arm9_alu.sv \
	../rtl/cpu/gp32_arm9_mul.sv \
	../rtl/cpu/gp32_arm9.sv \
	../rtl/cpu/gp32_arm9_mmu.sv

RTL_ALL := \
	$(BUILD_DIR)/gba_cpu_sim.v \
	../rtl/cpu/arm7tdmi_wrap.sv \
	$(RTL_ARM9) \
	../rtl/cpu/cp15_stub.sv \
	../rtl/mem/gp32_boot_stub_rom.sv \
	../rtl/mem/sdram.sv \
	../rtl/soc/gp32_clkgen.sv \
	../rtl/soc/gp32_ioctl_loader.sv \
	../rtl/soc/gp32_icache.sv \
	../rtl/soc/gp32_dcache.sv \
	../rtl/soc/s3c2400_misc_stubs.sv \
	../rtl/soc/s3c2400_bus.sv \
	../rtl/soc/s3c2400_timers_intc.sv \
	../rtl/soc/s3c2400_dma.sv \
	../rtl/soc/s3c2400_lcd.sv \
	../rtl/soc/gp32_debug_osd.sv \
	../rtl/soc/s3c2400_iis.sv \
	../rtl/soc/s3c2400_gpio.sv \
	../rtl/smc/gp32_smc.sv \
	../rtl/gp32_top.sv

.PHONY: all gba_cpu_sim test_m1 test_m2 test_m3 test_m4 test_m5 test_m6 test_m7b test_m7c test_m8 clean

all: test_m1 test_m2 test_m3 test_m4 test_m5 test_m6 test_m7b test_m7c test_m8

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/gba_cpu_sim.v: ../rtl/cpu/gba_cpu.vhd | $(BUILD_DIR)
	$(GHDL) -a --std=08 --workdir=$(BUILD_DIR) ../rtl/cpu/gba_cpu.vhd
	$(GHDL) --synth --std=08 --workdir=$(BUILD_DIR) --out=verilog gba_cpu > $@

gba_cpu_sim: $(BUILD_DIR)/gba_cpu_sim.v

test_m1: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_bus_sdram.vvp $(RTL_M1) tb_bus_sdram.sv
	$(VVP) $(BUILD_DIR)/tb_bus_sdram.vvp

test_m2: $(BUILD_DIR)/gba_cpu_sim.v
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_cpu_cp15.vvp $(RTL_M1) $(RTL_M2) tb_cpu_cp15.sv
	$(VVP) $(BUILD_DIR)/tb_cpu_cp15.vvp

test_m3: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_lcd.vvp ../rtl/soc/s3c2400_lcd.sv tb_lcd.sv
	$(VVP) $(BUILD_DIR)/tb_lcd.vvp

test_m4: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_dma_iis_gpio.vvp ../rtl/mem/gp32_boot_stub_rom.sv ../rtl/soc/s3c2400_bus.sv ../rtl/soc/s3c2400_gpio.sv ../rtl/soc/s3c2400_dma.sv ../rtl/soc/s3c2400_iis.sv tb_dma_iis_gpio.sv
	$(VVP) $(BUILD_DIR)/tb_dma_iis_gpio.vvp

test_m5: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_smc.vvp ../rtl/soc/s3c2400_gpio.sv ../rtl/smc/gp32_smc.sv tb_smc.sv
	$(VVP) $(BUILD_DIR)/tb_smc.vvp

test_m6: $(BUILD_DIR)/gba_cpu_sim.v
	$(IVERILOG) -g2012 -o $(BUILD_DIR)/tb_gp32_boot.vvp $(RTL_ALL) tb_gp32_boot.sv
	$(VVP) $(BUILD_DIR)/tb_gp32_boot.vvp

test_m7b: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -o $(BUILD_DIR)/tb_m7b_wdt_rtc.vvp ../rtl/soc/s3c2400_misc_stubs.sv tb_m7b_wdt_rtc.sv
	$(VVP) $(BUILD_DIR)/tb_m7b_wdt_rtc.vvp

test_m7c: $(BUILD_DIR)/gba_cpu_sim.v
	$(IVERILOG) -g2012 -o $(BUILD_DIR)/tb_arm9_diff.vvp $(RTL_ARM9) ../rtl/cpu/cp15_stub.sv ../rtl/cpu/arm7tdmi_wrap.sv $(BUILD_DIR)/gba_cpu_sim.v tb_arm9_diff.sv
	$(VVP) $(BUILD_DIR)/tb_arm9_diff.vvp

test_m8: $(BUILD_DIR)/gba_cpu_sim.v
	$(IVERILOG) -g2012 -o $(BUILD_DIR)/tb_mmu.vvp $(RTL_ALL) tb_mmu.sv
	$(VVP) $(BUILD_DIR)/tb_mmu.vvp

clean:
	rm -rf $(BUILD_DIR)
