# GP32 MiSTer FPGA Core — System Architecture Blueprint

> **Target Platform:** Terasic DE10-Nano (Intel Cyclone V SE `5CSEBA6U23I7`) — MiSTer FPGA (`Template_MiSTer` framework)  
> **Target Console:** Game Park GP32 (2001) — Samsung S3C2400X01 SoC (ARM920T / ARMv4T), 8 MB / 32 MB SDRAM, 240×320 Portrait-Mounted TFT LCD, Philips UDA1330ATS Audio DAC, SmartMedia NAND Flash  
> **Document Role:** Self-contained, implementation-ready hardware specification for independent module implementation and verification.

---

## 1. Architectural Overview & Hard Constraints

### 1.1 Repository & Synthesis Rules
1. **`sys/` is Immutable:** Never read, modify, or patch files under `sys/`. All MiSTer integration occurs in the root `emu.sv` (renamed `GP32.sv` per `Template_MiSTer` convention, referred to as `emu.sv` below), `files.qip`, and `rtl/`.
2. **Directory Layout:**
   - `rtl/cpu/` — Primary 5-stage pipelined Harvard ARMv4T CPU (`gp32_arm9_pkg.sv`, `gp32_arm9_thumb.sv`, `gp32_arm9_regfile.sv`, `gp32_arm9_alu.sv`, `gp32_arm9_mul.sv`, `gp32_arm9.sv`), ARM920T Hardware MMU (`gp32_arm9_mmu.sv`), full CP15 System Control Coprocessor (`cp15_stub.sv`), plus legacy fallback / lockstep oracle `GBA_MiSTer` ARM7TDMI (`gba_cpu.vhd` + `arm7tdmi_wrap.sv`, selectable via `USE_ARM9 = 0`).
   - `rtl/soc/` — S3C2400X01 SoC peripherals (`gp32_clkgen.sv`, `gp32_icache.sv`, `gp32_dcache.sv`, `s3c2400_bus.sv`, `s3c2400_timers_intc.sv`, `s3c2400_dma.sv`, `s3c2400_lcd.sv`, `gp32_debug_osd.sv`, `s3c2400_iis.sv`, `s3c2400_gpio.sv`, `s3c2400_misc_stubs.sv`, `gp32_ioctl_loader.sv`).
   - `rtl/smc/` — `gp32_smc.sv` (SmartMedia NAND FSM + OOB/ECC synthesizer + `hps_io` SD block cache).
   - `rtl/mem/` — `sdram.sv` (MiSTer external SDRAM controller) and `gp32_boot_stub_rom.sv` (tiny M10K fallback stub).
   - `rtl/gp32_top.sv` — Top-level system interconnect beneath `emu.sv`.
   - `sim/` — Self-checking Verilator / Icarus Verilog / GHDL unit, lockstep differential (`tb_arm9_diff.sv`), and full-SoC integration testbenches.
3. **Cyclone V Synthesis Rules:**
   - **Single master clock domain (`clk_sys = 80.000000 MHz`, exact `50 MHz × 16 / 10`)** with synchronous clock-enable strobes (`ce_cpu`, `ce_hclk`, `ce_pclk`, `ce_pix`). **No gated clocks, no ripple clocks, no runtime PLL reconfiguration.**
   - Strict separation of `always_ff @(posedge clk_sys)` and `always_comb`. **Zero inferred latches** (assign default values at the top of every `always_comb` block).
   - No multi-cycle combinational loops across bus arbiters; register peripheral read muxes or assert explicit wait states.

### 1.2 Cyclone V M10K BRAM Budget (`5CSEBA6U23I7` = 553 M10K blocks ≈ 691 KB)

| Block | Usage | Size | M10K Actual |
|---|---|---:|---:|
| `s3c2400_lcd` Rotation Framebuffer | 320×240×16-bit single VSync-aligned buffer | 153.6 KB | ~154 |
| `s3c2400_lcd` TFT Palette RAM | 256×16-bit dual-port LUT (`0x14A0_0400`) | 0.5 KB | 1 |
| `gp32_icache` 16 KB Harvard I-Cache | 1024×16 B data + 1024×15b tag | 17.9 KB | 18 |
| `gp32_dcache` 16 KB Harvard D-Cache | 1024×16 B byte-enabled data + 1024×15b tag | 17.9 KB | 18 |
| S3C2400X Internal SRAM | 4 KB at `0x4000_0000` (1024×32-bit) | 4.0 KB | 4 |
| `gp32_smc` Sector, Prog & TX Buffers | 512 B read + 512 B prog + split 2×256 B TX M10Ks | 1.5 KB | 4 |
| `s3c2400_iis` TX Audio FIFO | 32×16-bit stereo FIFO | 0.125 KB | 1 |
| `gp32_boot_stub_rom` | 256×32-bit fallback boot stub (×2: I-Cache & bus) | 2.0 KB | 2 |
| MiSTer `sys/` overhead | Video scaler line buffers, OSD, HPS buffers | ~68 KB | ~68 |
| **Total Fitted (Quartus 17.0.1)** | **51% M10K headroom free** | **~266 KB** | **270 / 553 (49%)** |

---

## 2. CPU Core (`gp32_arm9` 5-Stage Pipelined ARMv4T + `gp32_arm9_mmu` + CP15)

### 2.1 Primary CPU & ARM920T Hardware MMU (`rtl/cpu/gp32_arm9*.sv`, `USE_ARM9 = 1'b1`)
To match the GP32's Samsung S3C2400X01 **ARM920T (ARMv4T)** throughput and full architectural parity, Milestones 7c and 8 implement a clean-room **5-stage pipelined Harvard ARMv4T CPU** (`IF → ID → EX → MEM → WB`) coupled through an **ARM920T Hardware MMU (`gp32_arm9_mmu.sv`)** to dedicated 1-cycle PIPT split 16 KB I-Cache (`gp32_icache.sv`) and 16 KB byte-enabled D-Cache + 8-entry coalescing posted write FIFO (`gp32_dcache.sv`):
- **`IF` (`gp32_arm9.sv` + `gp32_arm9_thumb.sv`):** Separate 32-bit read-only instruction port through `gp32_arm9_mmu` to `gp32_icache`, 1-entry `if_skid` stall buffer, IF-stage combinational Thumb-16 → ARM-32 expander (all 19 ARMv4T Thumb formats), speculative-safe Prefetch Abort (`CLS_PABT`) tracking, and precomputed `if_id_ldm_first` register selection.
- **`ID` (`gp32_arm9_regfile.sv`):** 31×32-bit banked FF register file (`R0–R14` across USR/FIQ/IRQ/SVC/ABT/UND + 5× `SPSR`) with Quick-Boot GP32 stack pointer defaults, 3 read / 2 write ports, 4-bit load-use hazard detector, Wait-For-Interrupt (`wfi_halted`) halt/wake gate, and multi-cycle micro-op sequencer (`LDM`/`STM`/`SWP`/`MUL`/`MLA`/`UMULL`/`SMULL`/`UMLAL`/`SMLAL`).
- **`EX` (`gp32_arm9_alu.sv` + `gp32_arm9_mul.sv`):** Full `EX/MEM` and `MEM/WB` operand forwarding, decoupled 1-cycle registered barrel shifter (`sh_busy` on non-zero shifts, 0 extra cycles on unshifted ops), single shared 34-bit carry-in adder for all 8 arithmetic ops, 3-stage Cyclone V DSP multiplier (`mul_busy`), High Exception Vectors (`CP15 c1.V` → `0xFFFF_0000` vs. `0x0000_0000`), precise `SWI`/`UND`/`PABT`/`IRQ`/`FIQ` entry, and synchronous `CP15` `MRC`/`MCR` sideband with pipeline sync flush.
- **`MEM` & `WB`:** Strictly registered `d_req`/`d_we`/`d_size`/`d_addr`/`d_wdata` interface through `gp32_arm9_mmu` to `gp32_dcache`, ARMv4T unaligned load rotation & sign-extension in `WB`, Base-Restored Data Abort (`wb_dabt` → `vec_base | 0x10`, suppressing `Rd` & base `Rn` writeback), 2-port writeback (`Rd` + base writeback `Rn` / `RdHi`+`RdLo`), and `cpu_dispatch` pulse for exact single-instruction stepping.
- **ARM920T Hardware MMU (`rtl/cpu/gp32_arm9_mmu.sv`):** Zero-cycle transparent bypass when `CP15 c1.M == 0`, zero-cycle 1-entry Fast I-uTLB & **4-entry parallel Fast D-uTLB** with `all_sub` uniform-AP bypass (full 4 KB / 64 KB uTLB coverage without 1 KB subpage thrashing), **16-entry Section/Large/Tiny CAM + 128-entry 2-way M10K 4 KB Small-Page TLB** (512 KB simultaneous 4 KB page coverage with 1-cycle bitmask invalidation so double-buffered 153.6 KB BIOS framebuffers never evict code/data/SFR entries or re-walk SDRAM), 2-level hardware Page-Table Walker synchronized with `gp32_dcache.wfifo_empty_out` over a 2:1 mux on `s3c2400_bus` `M_ICACHE`, full FCSE PID (`c13`), Domain Access Control (`DACR c3`), subpage `AP`/`S`/`R`, coherent write-through/DMA-snooped PIPT SDRAM caching + 8-entry coalescing posted writes even on GP32 BIOS `C=0, B=0` (`RW_NCNB`) `0x0C70_0000–0x0C7F_FFFF` pages (keeping MMIO/IRAM strictly uncached/unbuffered), and exact `DFSR`/`IFSR`/`FAR` fault reporting.
- **Verification:** Verified 100% bit-exact against `gba_cpu.vhd` in `sim/tb_arm9_diff.sv` (15,000 real `icy.gxb` GP32 instructions, `0` errors) and full MMU/128-4KB-TLB/4-uTLB/all_sub/NCNB-WriteBuf/High-Vec/Abort/FCSE/WFI parity in `sim/tb_mmu.sv` (30/30 checks PASS).

### 2.1b Legacy Fallback & Oracle (`GBA_MiSTer` `gba_cpu.vhd`, `USE_ARM9 = 1'b0`)
The vendored & patched `GBA_MiSTer` ARM7TDMI VHDL core (`rtl/cpu/gba_cpu.vhd` + `arm7tdmi_wrap.sv`) remains in the repository as both the compile-time fallback (`parameter bit USE_ARM9 = 1'b0`) and the golden differential verification oracle in `sim/tb_arm9_diff.sv`. Its four `-- GP32_PATCH` modifications are:
1. **32-bit Physical Address Bus:** Widen `bus_Adr` from `27 downto 0` (28-bit GBA space) to `31 downto 0` so the CPU can address S3C2400X SFRs (`0x1400_0000–0x15B0_FFFF`) and Internal SRAM (`0x4000_0000`). Remove GBA-specific address mirroring/masking on bits `[31:28]`.
2. **FIQ Exception Input (`FIQ_in`):** Add `FIQ_in : in std_logic` alongside `IRP_in` (IRQ). When `FIQ_in = '1'` and `CPSR.F = '0'`, vector to `0x0000_001C`, switch to FIQ mode (`5'b10001`), bank `R8_fiq–R14_fiq`/`SPSR_fiq`, and set `CPSR.F = 1`, `CPSR.I = 1`.
3. **Synchronous CP15 Sideband Port:** Intercept ARM coprocessor register transfer instructions matching:
   - `instr[27:24] == 4'b1110`, `instr[4] == 1'b1`, `instr[11:8] == 4'd15` (`p15`)
   - `instr[20] == 1'b0` → **`MCR p15, op1, Rd, CRn, CRm, op2`**
   - `instr[20] == 1'b1` → **`MRC p15, op1, Rd, CRn, CRm, op2`**
   - Instead of raising an Undefined Instruction trap (`0x0000_0004`), assert `cp15_req = '1'` for one `ce_cpu` cycle with `cp15_wr = ~instr[20]`, `cp15_crn = instr[19:16]`, `cp15_crm = instr[3:0]`, `cp15_op1 = instr[23:21]`, `cp15_op2 = instr[7:5]`, `cp15_wdata = Rd`. For `MRC`, write `cp15_rdata` back to `Rd` (if `Rd == R15`, update `CPSR[31:28] = cp15_rdata[31:28]` per ARMv4T spec—used by ARM920T `MRC p15, 0, r15, c7, c10, 3` test-and-clean cache loops!).
   - Non-`p15` coprocessor opcodes (`cp_num != 4'd15`) or unimplemented `CDP`/`LDC`/`STC` continue to trap as Undefined Instruction (`0x0000_0004`).
4. **Reset Vector Override Input (`boot_vec_override`, `boot_vec_addr`):** Allow `gp32_top` to release the CPU directly at `0x0C00_0000` (Quick-Boot `.gxb` mode) while keeping BIOS ROM intact at `0x0000_0000` for `SWI` (`0x0000_0008`), `IRQ` (`0x0000_0018`), and `FIQ` (`0x0000_001C`).

### 2.2 Quartus Mixed-Language Wiring & Simulation Flow
- **Quartus Prime (`.qip`):** Intel Quartus natively synthesizes mixed VHDL-2008 + SystemVerilog. `files.qip` lists `rtl/cpu/gba_cpu.vhd` (VHDL) and `rtl/cpu/arm7tdmi_wrap.sv` (SystemVerilog), which instantiates `gba_cpu` directly by entity name.
- **Simulation (GHDL + Verilator / Icarus Verilog):**
  - **Peripheral unit testbenches (Milestones 1, 3, 4, 5):** Pure SystemVerilog simulated directly in **Verilator** or **Icarus Verilog (`iverilog`)** using a bus-master BFM (no VHDL required).
  - **CPU + SoC integration testbenches (Milestone 2+):** Use **GHDL with `ghdl --synth --out=verilog` (or `ghdl` + Verilator/cocotb)** to synthesize `gba_cpu.vhd` into a simulation-only Verilog netlist `sim/build/gba_cpu_sim.v` compiled together with all `rtl/**/*.sv` files in Verilator/Icarus Verilog. This guarantees zero manual translation drift between Quartus VHDL and simulation.

### 2.3 CP15 System Control Coprocessor (`rtl/cpu/cp15_stub.sv`)
All GP32 BIOSes (official 1.0/1.5.7/1.6.6, EuroFW, Slubman, Aqua's FW), SDK startup scripts (`crt0.s`), and MMU-aware OSes/emulators issue `MCR`/`MRC p15` commands to configure clocks/async bus mode, flush/invalidate I/D caches & TLBs, drain the write buffer, enable High Exception Vectors, and enable the ARM920T MMU.

`cp15_stub.sv` implements the full ARM920T CP15 control state wired live into `gp32_arm9`, `gp32_arm9_mmu`, `gp32_icache`, and `gp32_dcache`:

| `CRn` | `CRm` | `op1` | `op2` | Access | ARM920T Register / Operation | `cp15_stub.sv` Behavior |
|---|---|---|---|---|---|---|
| `c0` | `c0` | `0` | `0` | `MRC` | Main ID Register | Returns `32'h4112_9200` (ARM920T rev 0) |
| `c0` | `c0` | `0` | `1` | `MRC` | Cache Type Register | Returns `32'h0D17_2172` (16 KB I/D, 64-way, 32 B line) |
| `c1` | `c0` | `0` | `0` | `MRC`/`MCR` | Control Register (`M, A, C, W, B, S, R, I, V, RR, iA, nF`) | Reset `32'h0000_0078`. Drives live **`M` (`cp15_mmu_en`)**, **`S`/`R` (`cp15_sys_prot`/`cp15_rom_prot`)**, and **`V` (`cp15_high_vec` → `0xFFFF_0000`)**; pulses `cp15_tlb_inv` on write. |
| `c2` | `c0` | `0` | `0` | `MRC`/`MCR` | Translation Table Base (`TTBR`) | Live L1 page-table base `[31:14]` (`cp15_ttbr`); pulses `cp15_tlb_inv`. |
| `c3` | `c0` | `0` | `0` | `MRC`/`MCR` | Domain Access Control (`DACR`) | Live 16×2-bit domain permissions (`cp15_dacr`); pulses `cp15_tlb_inv`. |
| `c5` | `c0` | `0` | `0`/`1` | `MRC`/`MCR` | Fault Status (`DFSR`/`IFSR`) | Hardware-updated by MMU/CPU on Data Abort (`DFSR`) and Prefetch Abort (`IFSR`); software RW-accessible. |
| `c6` | `c0` | `0` | `0` | `MRC`/`MCR` | Fault Address (`FAR`) | Hardware-updated with faulting MVA on Data Abort; software RW-accessible. |
| `c7` | `c0` | `0` | `4` | `MCR` | Wait-For-Interrupt (`WFI`) | Asserts `cp15_wfi_req` halting `gp32_arm9` until `cpu_irq \|\| cpu_fiq`. |
| `c7` | `c5`/`c6`/`c7`/`c14` | `0` | `*` | `MCR` | Cache Invalidate / Clean / Drain WB Ops | `op2=0`: full invalidate (`cp15_icache_inv`/`cp15_dcache_inv`); `op2=1`: fast 4-cycle MVA color-alias invalidate (`cp15_icache_mva_inv`/`cp15_dcache_mva_inv`, 256× faster); `op2=2`: single-pass Set/Way invalidate on `(way=0, set=0)` (eliminates 511× redundant sweeps on write-through D-Cache). |
| `c7` | `c10` / `c14` | `0` | `3` | `MRC` | Test & Clean (and Invalidate) D-Cache | Returns `32'h4000_0000` (`Z=1`, bit 30 set) so `1: mrc p15, 0, r15, c7, c10, 3; bne 1b` loops terminate cleanly (D-Cache is write-through). |
| `c8` | `*` | `0` | `*` | `MCR` | TLB Invalidate Ops (`c5`/`c6`/`c7`) | Pulses `cp15_tlb_inv` invalidating Main TLB + Fast I/D uTLBs. |
| `c9` | `c0` | `0` | `0`/`1` | `MRC`/`MCR` | Cache Lockdown | RW storage. |
| `c10` | `c0` | `0` | `0`/`1` | `MRC`/`MCR` | TLB Lockdown | RW storage. |
| `c13` | `c0` | `0` | `0` | `MRC`/`MCR` | FCSE PID Register | Live `[31:25]` PID (`cp15_fcse_pid`) translating VA `< 32 MB` → `{PID, VA[24:0]}`; pulses `cp15_tlb_inv`. |
| Other | `*` | `*` | `*` | `MRC`/`MCR` | Unimplemented CP15 reg | `MCR`: NOP; `MRC`: returns `32'h0000_0000` (`cp15_unhandled` debug strobe). |

### 2.4 Verification Summary
- **`sim/tb_arm9_diff.sv`:** Lockstep differential verification against `gba_cpu.vhd` across `ISA_CLEAN`, `ISA_STALLS`, `IRQ_FIQ`, and 15,000 real `icy.gxb` GP32 instructions (`0` errors).
- **`sim/tb_mmu.sv`:** End-to-end 26-check Milestone 8 testbench on full `gp32_top` exercising 1 MB Section & 4 KB Small Page remapping, non-cacheable `C=0` SFR/data pages, `C=0, B=1` bufferable posted write-buffer coherence, 4-entry D-uTLB zero-thrash multi-region access, remapped executable code pages, High Exception Vectors (`0xFFFF_0000`), Base-Restored Data Aborts (Translation/Domain/Permission + `DFSR`/`FAR`), Precise Prefetch Aborts (`IFSR`), FCSE PID, Wait-For-Interrupt (`c7,c0,4`) + Timer0 IRQ wake, and runtime TLB/Cache invalidation (`0` errors).

---

## 3. Clocking, `MPLLCON` / `CLKDIVN` Scaling & Reset

### 3.1 Master Clock Architecture (Single Domain — Zero CDC)
The MiSTer PLL (`pll` in `emu.sv`) derives all clocks from the 50 MHz DE10-Nano reference (800 MHz VCO, exact integer-N):
- **`clk_sys` = `80.000000 MHz`** (800 MHz / 10, `0 ps`) — drives the entire GP32 core, 5-stage `gp32_arm9` CPU, split 16 KB I/D caches, SDRAM controller logic, and peripherals (TimeQuest Fmax = `84.34 MHz`, Setup slack `+0.643 ns`, `TNS = 0.000`).
- **`clk_sdram` = `80.000000 MHz`** (800 MHz / 10, `-3125 ps` / `-90°`) — same frequency as `clk_sys` with board-tuned phase shift driving external `SDRAM_CLK` pin only (`CL=3`, `tRCD=2`, `BL=8` burst reads).
- **No runtime PLL reconfiguration.** All GP32 clock domains are synthesized as synchronous 1-cycle clock-enable strobes (`ce_*`) in the `clk_sys` domain.

### 3.2 `MPLLCON` (`0x1480_0004`) & `CLKDIVN` (`0x1480_0014`) Synchronous Scaling
On real S3C2400X (with 12 MHz crystal `Fin = 12 MHz`):
$$F_{\text{CLK}} = \frac{(m + 8) \cdot F_{\text{in}}}{(p + 2) \cdot 2^s}$$
where `m = MPLLCON[19:12]`, `p = MPLLCON[9:4]`, `s = MPLLCON[1:0]`, and `CLKDIVN`:
- `HDIVN = CLKDIVN[1]` (`0` → `HCLK = FCLK`, `1` → `HCLK = FCLK / 2`)
- `PDIVN = CLKDIVN[0]` (`0` → `PCLK = HCLK`, `1` → `PCLK = HCLK / 2`)

**`gp32_clkgen.sv` Fractional NCO Implementation:**
To avoid hardware dividers in the critical path, `gp32_clkgen.sv` runs a 28-cycle sequential shift-subtract divider (updated only when software writes `MPLLCON` or `CLKSLOW`) computing `fclk_raw_step = ((m + 8) * 3 * 65536) / (20 * (p + 2) * (1 << s))` for `FCLK_MHz / 80.00 MHz`, clamped to `<= 1.0` (`ce_cpu` max rate = 80.00 MHz):

| Target GP32 Speed | Typical `MPLLCON` (`m,p,s`) | `CLKDIVN` (`F:H:P`) | Effective `ce_cpu` | Effective `ce_hclk` | Effective `ce_pclk` |
|---|---|---|---:|---:|---:|
| Reset / Slow (`CLKSLOW`) | 12 MHz | 1:1:1 | 12.00 MHz | 12.00 MHz | 12.00 MHz |
| Standard 40 MHz | `0x48013` (40 MHz) | 1:1:1 | 40.00 MHz | 40.00 MHz | 40.00 MHz |
| Standard 66 MHz | `0x25001` / `0x34001` (66 MHz) | 1:1:2 | 66.00 MHz | 66.00 MHz | 33.00 MHz |
| Turbo 132 MHz | `0x3A011` (132 MHz) | 1:2:4 (`0x3`) | **80.00 MHz (capped)** | 66.00 MHz* | 33.00 MHz* |

*\*Note on 132/133+ MHz Mode:* When requested `FCLK > 80.00 MHz`, `ce_cpu` clamps to `1'b1` (80.00 MHz), while `ce_hclk` and `ce_pclk` are derived from the **unclamped** target `FCLK` so **PWM timers (`TCFG`), IIS audio sample rate (`IISPSR`), RTC ticks (`RTC_TICK_DIV = 625,000`), and LCD VSync remain at exact real-time wall-clock speed**! OSD `CPU Clock` (`P3O[13]`) defaults to **`Auto (MPLLCON)`** so dynamic software clock changes take effect automatically, with **`Full 80MHz (Turbo)`** available as an override.

- **Video Pixel Clock Enable (`ce_pix`):** Fixed **6.667 MHz** (`clk_sys / 12`) driving a clean 60.0 Hz `320×240` raster (`416 × 267 × 60 Hz ≈ 6.665 MHz`) compatible with MiSTer `video_mixer`.
- **Reset Synchronization:** `reset_in = RESET | status[0] | buttons[1] | ~pll_locked | ioctl_download_reset`. Synchronized into `clk_sys` via a 2-stage async-assert / sync-deassert synchronizer (`rst_sys`), holding CPU reset for 32 cycles after `sdram_init_done` and `ioctl_download` completion.

---

## 4. Memory Map, SDRAM Physical Layout & Bus Arbiter

### 4.1 S3C2400X Physical Memory Map

| Address Range | Size | Target | Width | Wait States | Notes |
|---|---:|---|---|---|---|
| `0x0000_0000 – 0x0007_FFFF` | 512 KB | **BIOS ROM** (`nGCS0`) | 32-bit | SDRAM (~6 cyc) or 0 cyc stub | Read-only from CPU; writable via `ioctl_index == 0`. Falls back to `gp32_boot_stub_rom` if no BIOS loaded. |
| `0x0200_0000 – 0x0200_FFFF` | 64 KB | **SmartMedia NAND I/O** (`nGCS1`) | 8-bit | 2 cyc (or stall on SD fetch) | Byte accesses drive `gp32_smc.sv` 8-bit data port. |
| `0x0C00_0000 – 0x0C7F_FFFF` | 8 MB | **System SDRAM** (`nGCS6`, default) | 8/16/32 | ~6–8 cyc (SDRAM) | Main RAM; `.gxb` sideloads at `0x0C00_0000`. |
| `0x0C80_0000 – 0x0DFF_FFFF` | +24 MB | **Extended SDRAM** (32 MB mode) | 8/16/32 | ~6–8 cyc (SDRAM) | Active when OSD `RAM Size = 32MB`; wraps to 8 MB in 8 MB mode. |
| `0x1400_0000 – 0x1400_0033` | 52 B | **Memory Controller** | 32-bit | 1 cyc | `BWSCON`, `BANKCON0–7`, `REFRESH`, `BANKSIZE`, `MRSRB6–7` (RW backing). |
| `0x1440_0000 – 0x1440_0017` | 24 B | **Interrupt Controller** | 32-bit | 1 cyc | `SRCPND`, `INTMOD`, `INTMSK`, `PRIORITY`, `INTPND`, `INTOFFSET`. |
| `0x1460_0000 – 0x1460_007F` | 128 B | **DMA Controller (`DMA0–3`)** | 32-bit | 1 cyc | 4 channels × `0x20` stride. |
| `0x1480_0000 – 0x1480_0017` | 24 B | **Clock & Power (`MPLLCON`)** | 32-bit | 1 cyc | `LOCKTIME`, `MPLLCON`, `UPLLCON`, `CLKCON`, `CLKSLOW`, `CLKDIVN`. |
| `0x14A0_0000 – 0x14A0_07FF` | 2 KB | **LCD Controller + Palette SRAM** | 32-bit | 1 cyc | Regs `+0x00..+0x50`; 256-entry Palette at `+0x400..+0x7FF`. |
| `0x1510_0000 – 0x1510_0043` | 68 B | **PWM Timers 0–4** | 32-bit | 1 cyc | `TCFG0–1`, `TCON`, `TCNTB/TCMPB/TCNTO` 0–4. |
| `0x1550_8000 – 0x1550_8013` | 20 B | **IIS / I2S Audio** | 16/32 | 1 cyc | `IISCON`, `IISMOD`, `IISPSR`, `IISFCON`, `IISFIF` (real S3C2400X base `0x1550_8000`, also aliased at `0x1550_0000`). |
| `0x1560_0000 – 0x1560_005B` | 92 B | **GPIO Ports A–G + EXTINT** | 32-bit | 1 cyc | Buttons, SMC control pins, UDA1330 L3 pins. |
| `0x1500/1520/1530/1540/1570/1580/1590/15A0` | — | **Misc Stubs** (UART, USB, WDT, I2C, RTC, ADC, SPI, MMC) | 32-bit | 1 cyc | Safe RW/status stubs (`ADC` returns `0x3FF` full battery; `UART` TX always ready). |
| `0x4000_0000 – 0x4000_0FFF` | 4 KB | **Internal SRAM** | 8/16/32 | 1 cyc (M10K) | Single-cycle M10K BRAM with byte enables (`be[3:0]`). |

### 4.2 External MiSTer SDRAM Physical Address Mapping
MiSTer external SDRAM is 16-bit wide. A 32-bit bus access performs two consecutive 16-bit SDRAM halfword cycles (low halfword `addr[1]=0`, high halfword `addr[1]=1`), while 8-bit and 16-bit accesses perform a single SDRAM cycle using `DQML`/`DQMH` byte masks:
- **System RAM (`0x0C00_0000`):**
  - 8 MB Mode (`ram_32mb = 0`): `sdram_addr = {3'b000, phys_addr[22:0]}` → SDRAM `0x0000_0000 – 0x007F_FFFF` (compatible with 32 MB and 128 MB MiSTer SDRAM modules).
  - 32 MB Mode (`ram_32mb = 1`): `sdram_addr = {1'b0, phys_addr[24:0]}` → SDRAM `0x0000_0000 – 0x01FF_FFFF`.
- **BIOS ROM (`0x0000_0000`):**
  - 8 MB Mode: `sdram_addr = {7'b001_0000, phys_addr[18:0]}` → SDRAM `0x0080_0000 – 0x0087_FFFF` (fits within 32 MB SDRAM).
  - 32 MB Mode: `sdram_addr = {7'b100_0000, phys_addr[18:0]}` → SDRAM `0x0200_0000 – 0x0207_FFFF` (requires 64/128 MB SDRAM).

### 4.3 `hps_io` Sideloading (`ioctl_download`)
- **`ioctl_index == 8'd0` (BIOS ROM `.bin`/`.rom`, up to 512 KB):** Writes directly into SDRAM BIOS region; sets `bios_loaded = 1'b1` and triggers system reset on download end.
- **`ioctl_index == 8'd1` (`.gxb` / Uncompressed `.fxe` Quick-Boot):**
  - Detects ASCII magic `"fxe "` (`32'h20657866`) at offset `0x00` during download.
    - If **not** `"fxe "` (raw `.gxb`): streams bytes directly to SDRAM starting at `0x0C00_0000`.
    - If `"fxe "` header detected: parses header length (standard uncompressed FXE header size field at offset `0x04`—little-endian 32-bit header byte size) and skips those bytes, streaming the raw `.gxb` payload to `0x0C00_0000`. *(Encrypted/compressed `b2fxec` `.fxe` payloads are not decrypted in RTL; launch those via BIOS + `.smc`.)*
  - Asserts `gxb_loaded = 1'b1`. On release of `ioctl_download`, pulses reset with `boot_vec_override = 1'b1` (`boot_vec_addr = 32'h0C00_0000`). If `bios_loaded == 1'b1`, BIOS ROM remains mapped at `0x0000_0000` so SDK `SWI` calls work seamlessly; if `bios_loaded == 1'b0`, `gp32_boot_stub_rom` supplies safe default exception vectors at `0x0000_0000`.

### 4.4 Bus Arbiter (`s3c2400_bus.sv`) Priority & Rules
5-master non-preemptive arbitration (with 1:1 fairness between LCD and CPU/DMA) on `clk_sys`:
1. **Priority 0 (Highest): `hps_io` `ioctl_download` SDRAM writes** (`M_DL`, CPU held in reset during download).
2. **Priority 1: `s3c2400_lcd` DMA Read Bursts** (`M_LCD`, 4-word `lcd_buf` prefetch filled via `BL=8` SDRAM burst, 1:1 fair with CPU/DMA).
3. **Priority 2: `s3c2400_dma` (`DMA0–3`)** (`M_DMA`, `DMA2` IIS audio prioritized if simultaneous).
4. **Priority 3: CPU Data / D-Cache (`gp32_dcache.sv`)** (`M_CPU`, `BL=8` 16-byte line refills, coalesced posted writes via `cpu_be_ov`, MMIO, IRAM, SMC).
5. **Priority 4: CPU Instruction / I-Cache (`gp32_icache.sv`)** (`M_ICACHE`, `BL=8` 16-byte line refills & non-cacheable IRAM fetches).
- **Hardware Cache Coherency:** `s3c2400_bus` emits post-commit `bus_snoop_valid/line` on DMA and `ioctl` writes, and `gp32_dcache` emits `d_snoop_valid/line` on CPU stores so `gp32_icache` automatically invalidates self-modifying or newly loaded code lines.

---

## 5. Peripheral Subsystem Specifications

### 5.1 Interrupt Controller & PWM Timers (`s3c2400_timers_intc.sv`)
- **Interrupt Controller (`0x1440_0000`):**
  - `SRCPND` (`+0x00`, RW1C): Writing `1` to bit `i` clears `SRCPND[i]`. Hardware pulses set `SRCPND[i]`.
  - `INTMOD` (`+0x04`, RW): `0` = IRQ, `1` = FIQ (at most one bit should be `1` per S3C2400X spec).
  - `INTMSK` (`+0x08`, RW, reset `32'hFFFF_FFFF`): `1` = masked, `0` = unmasked.
  - `PRIORITY` (`+0x0C`, RW): Fixed-priority arbiter in M2 (round-robin rotation bit stubbed/optional).
  - `INTPND` (`+0x10`, RW1C): One-hot highest-priority unmasked IRQ bit; cleared by writing `1`.
  - `INTOFFSET` (`+0x14`, RO): Bit index `0..31` of the active `INTPND` bit.
  - **S3C2400X Interrupt Bit Assignments:**
    - `0..3`: `EINT0..3`, `4`: `EINT4`, `5`: `EINT5`, `6`: `EINT6`, `7`: `EINT7`
    - `8`: `TICK` (RTC), `9`: `WDT`, `10`: `TIMER0`, `11`: `TIMER1`, `12`: `TIMER2`, `13`: `TIMER3`, `14`: `TIMER4`
    - `15`: `UERR01`, `16`: `LCD`, `17`: `DMA0`, `18`: `DMA1`, `19`: `DMA2`, `20`: `DMA3`, `21`: `MMC`
    - `22`: `SPI`, `23`: `URXD0`, `24`: `URXD1`, `25`: `USBD`, `26`: `USBH`, `27`: `IIC`
    - `28`: `UTXD0`, `29`: `UTXD1`, `30`: `RTC`, `31`: `ADC`
- **PWM Timers 0–4 (`0x1510_0000`):**
  - Clocked by `ce_pclk`. Two 8-bit prescalers in `TCFG0` (`presc0 = TCFG0[7:0]` for Timers 0–1; `presc1 = TCFG0[15:8]` for Timers 2–4), followed by per-timer MUX dividers in `TCFG1` (`/2, /4, /8, /16`).
  - `TCON` (`+0x08`): per-timer `Start`, `Manual Update` (loads `TCNTB` into down-counter), `Auto-Reload`.
  - Down-counter underflow (`TCNT == 0`) fires `irq_timer[n]` (bits 10..14) and reloads `TCNTB[n]` if Auto-Reload is set. Current count readable via `TCNTO0–4`.

### 5.2 DMA Controller (`s3c2400_dma.sv`, `0x1460_0000`)
4 independent channels (`DMA0–3`, stride `0x20` bytes):
- Registers per channel: `DISRC` (`+0x00`), `DIDST` (`+0x04`), `DCON` (`+0x08`), `DSTAT` (`+0x0C`), `DCSRC` (`+0x10`), `DCDST` (`+0x14`), `DMASKTRIG` (`+0x18`).
- Key `DCON` fields (verified S3C2400X bit positions against MAME `gp32.cpp`):
  - `TC` (`[19:0]`): Transfer count.
  - `DSZ` (`[21:20]`): `00`=8-bit, `01`=16-bit, `10`=32-bit.
  - `RELOAD` (`[22]`): `0`=auto-reload on `TC==0`, `1`=stop (turn off `ON_OFF`) on `TC==0`.
  - `SWHW_SEL` (`[23]`): `0`=software trigger (`DMASKTRIG.SW_TRIG` / `ON_OFF` start), `1`=hardware request (`HWSRCSEL[25:24]`).
  - `HWSRCSEL` (`[25:24]`): 2-bit hardware request source (`2'b00` on `DMA2` = `iis_tx_dreq`).
  - `SERVMODE` (`[26]`): `0`=single service, `1`=whole service.
  - `TSZ` (`[27]`): `0`=1-unit transfer, `1`=4-unit burst.
  - `INT` (`[28]`): Generate `irq_dma[ch]` (bits 17..20) when `TC` reaches 0.
- `DISRC`/`DIDST` address-mode bits on S3C2400X: **`[28:0]` = address, `[29]` = `INC` (`0`=increment, `1`=fixed), `[30]` = `LOC` (`0`=AHB, `1`=APB)** (verified against MAME `gp32.cpp`).
- **Hardware DMA Request Routing:**
  - `DMA2` `HWSRCSEL == 2'b00` → **`iis_tx_dreq`** (primary GP32 audio streaming path: SDRAM → `0x1550_8010` `IISFIF`).

### 5.3 LCD Controller & Portrait-to-Landscape Rotator (`s3c2400_lcd.sv`, `0x14A0_0000`)
- **Supported Modes (`LCDCON1.BPPMODE[4:1]`):**
  - `4'b1000` (1bpp TFT), `4'b1001` (2bpp TFT), `4'b1010` (4bpp TFT), `4'b1011` (8bpp TFT — 256-entry palette at `0x14A0_0400`), `4'b1100` (16bpp TFT).
- **16bpp Pixel Format (`LCDCON5[11]` = `FRM565`):**
  - `FRM565 == 0` (**GP32 default, RGB555+I**): `R = {px[15:11], px[0], px[15:14]}`, `G = {px[10:6], px[0], px[10:9]}`, `B = {px[5:1], px[0], px[5:4]}` (Intensity bit `px[0]` acts as LSB for R, G, B!).
  - `FRM565 == 1` (**RGB565**): `R = {px[15:11], px[15:13]}`, `G = {px[10:5], px[10:9]}`, `B = {px[4:0], px[4:2]}`.
  - Halfword/Byte swap controls: honor `LCDCON5.BSWP` (bit 1) and `LCDCON5.HWSWP` (bit 0) for 8bpp/16bpp endianness.
- **Framebuffer Addressing & Virtual Screen Panning:**
  - Start address: `fb_base = {LCDSADDR1[29:21], LCDSADDR1[20:0], 1'b0}` (byte address = `{LCDBANK[8:0], LCDBASEU[20:0], 1'b0}`).
  - Stride per hardware scanline: `(PAGEWIDTH + OFFSIZE) * 2` bytes (`LCDSADDR3[10:0]` = `PAGEWIDTH` in halfwords, `LCDSADDR3[21:11]` = `OFFSIZE` in halfwords).
  - Active resolution read from `LCDCON2.LINEVAL[23:14] + 1` (typically 320 on GP32) and `LCDCON3.HOZVAL[18:8] + 1` (typically 240 on GP32).
- **M10K Rotation Buffer Architecture (153.6 KB):**
  - **Write side (SDRAM DMA Fetcher):** Triggered at each MiSTer VBlank start when `LCDCON1.ENVID == 1`. Performs sequential 32-bit bursts from SDRAM along each portrait line `col = 0..319`, `row = 0..239`, expands 1/2/4/8bpp via the 256×16 palette SRAM into 16-bit RGB, and writes sequentially into the M10K buffer at linear address `wr_addr = col * 240 + row` (zero SDRAM row thrashing!).
  - **Read side (MiSTer Video Scanout on `ce_pix`):**
    - **`rot_mode == 2'b00` (Landscape 90° CCW — GP32 Default, 320×240 output):** For HDMI pixel `(x = 0..319, y = 0..239)`, reads `rd_addr = x * 240 + (239 - y)`.
    - **`rot_mode == 2'b01` (Unrotated Portrait 240×320):** Reads `rd_addr = y * 240 + x`.
    - **`rot_mode == 2'b10` (Landscape 270° / 90° CW):** Reads `rd_addr = (319 - x) * 240 + y`.
  - Updates `LCDCON1.LINECNT[27:18]` and `LCDCON5.VSTATUS[16:15]` dynamically so software polling for VSync (`LINECNT == 0` or `VSTATUS == 2'b00`) never deadlocks! Also pulses `irq_lcd` (bit 16) at VSync if enabled (`LCDINTMSK`), and honors `TPAL` (`0x14A0_0050`, `TPALEN` bit 24 + 24-bit RGB solid-color display override).

### 5.4 GPIO Ports A–G, GP32 Controls & UDA1330 L3 Stub (`s3c2400_gpio.sv`, `0x1560_0000`)
- Backing registers for Ports A–G (`CON`, `DAT`, `UP` registers at `0x1560_0000–0x1560_004C`) plus `OPENCR` (`+0x50`), `MISCCR` (`+0x54`), `EXTINT` (`+0x58`).
- **GP32 Controls (Active-LOW inputs, `0` = pressed, `1` = released; verified against MAME `gp32.cpp`):**
  - `PBDAT[8]`: **LEFT**, `PBDAT[9]`: **DOWN**, `PBDAT[10]`: **RIGHT**, `PBDAT[11]`: **UP**
  - `PBDAT[12]`: **L**, `PBDAT[13]`: **B**, `PBDAT[14]`: **A**, `PBDAT[15]`: **R**
  - `PEDAT[6]` (`0x0040`): **START**, `PEDAT[7]` (`0x0080`): **SELECT**
- **SmartMedia GPIO Bus & Control Pins (verified against MAME `gp32.cpp`, wired to `gp32_smc.sv`):**
  - `PBCON[0]`: `0` = Read (`PBDAT[7:0]` driven by `smc_datarx`), `1` = Write (`PBDAT[7:0]` drives `smc_datatx`).
  - `PDDAT`: `[9]` = `smc_rnb` (`1`=Ready, `0`=Busy, input), `[8]` = `smc_nre` (`0`=Read strobe, output), `[7]` = `smc_nce` (`0`=Chip Enable, output), `[6]` = `smc_wp_n` (`1`=Writable / `0`=WP, input/output).
  - `PEDAT`: `[5]` = `smc_cle` (`1`=CLE, output), `[4]` = `smc_ale` (`1`=ALE, output), `[3]` = `smc_nwe` (`0`=Write strobe, output), `[2]` = `smc_cd_n` (`0`=Card Inserted, `1`=No Card, input).
- **`UDA1330ATS` L3 Receiver Stub (verified against MAME `gp32.cpp`):**
  - Monitors GPIO Port E L3 bit-bang pins: `PEDAT[9]` = `L3CLOCK`, `PEDAT[10]` = `L3MODE`, `PEDAT[11]` = `L3DATA`. Decodes 8-bit LSB-first L3 address byte (`0x14` = DATA0 volume/mute) and 8-bit data byte, exposing `dac_vol[5:0]` (attenuation) and `dac_mute` to `s3c2400_iis.sv`. **Reset default: `dac_mute = 0`, `dac_vol = 6'd0` (0 dB full volume)** so bare-metal IIS audio works without L3 initialization.

### 5.5 IIS / I2S Stereo Audio (`s3c2400_iis.sv`, `0x1550_0000`)
- Registers: `IISCON` (`+0x00`), `IISMOD` (`+0x04`), `IISPSR` (`+0x08`), `IISFCON` (`+0x0C`), `IISFIF` (`+0x10`).
- **TX FIFO:** 32×16-bit (or 64×16-bit) synchronous FIFO written by CPU or `DMA2` at `0x1550_0010`.
- **DMA Handshake:** Asserts `iis_tx_dreq` whenever `IISCON.TXDMA_EN` is set and TX FIFO count `< 16` (half-empty threshold). Updates `IISFCON[11:6]` (TX FIFO count) and `IISCON[7]` (TX FIFO Ready flag) accurately.
- **Sample Rate Generator:** Derives stereo sample strobe from `ce_pclk` divided by `(IISPSR_A + 1)` and `IISMOD` MCLK/SCLK ratio (`256fs` or `384fs`, e.g., 11.025 / 22.05 / 44.1 kHz).
- **Output:** Pops Left/Right signed 16-bit PCM samples (or 8-bit unsigned→signed expanded when `IISMOD.BLC == 0`), applies `dac_mute` / 64-entry exact 1 dB logarithmic Q15 `dac_vol` attenuation (`0..60 dB`, exact `0 dB` bypass, mute `>= 61`), and outputs registered `audio_l[15:0]` / `audio_r[15:0]` directly to MiSTer `AUDIO_L` / `AUDIO_R` (`AUDIO_S = 1'b1`).

### 5.6 SmartMedia NAND Controller (`gp32_smc.sv`, `0x0200_0000` + GP32 GPIO)
- **Dual-Access NAND Command FSM:** Responds to BOTH the real GP32 GPIO SmartMedia protocol (`PBCON[0]`, `PBDAT[7:0]`, `PDDAT[9:6]`, `PEDAT[5:2]`, full-condition edge detection matching MAME `gp32.cpp` `smc_update()`) AND the 8-bit `0x0200_0000` bus port gated by `smc_nce == 0`:
  - `smc_cle == 1` (Write): Latches command byte:
    - `0x00`: Read1 (Page Data Area A: bytes `0..255`, auto-advances through `256..511` and OOB `512..527`, plus lazy sequential row read on byte `528+`).
    - `0x01`: Read1 (Page Data Area B: starts at byte `256`; auto-resets pointer mode to Area A after column address cycle for reads, or after `0x10` for program).
    - `0x50`: Read2 (Page OOB / Spare Area: starts at byte `512..527`). In 528B mode, fetches ONLY `LBA0 + 1` (single-sector OOB fast path with dedicated `oob_cache_valid`/`oob_cached_page`, cutting BIOS L2P scan time in half).
    - `0x70`: Read Status (`{smc_wp_n, smc_rnb, 5'b0, status_fail}`).
    - `0x90`: Read ID (returns 3 bytes `id_bytes[0..2]` honoring address cycle `id_idx <= addr[1:0]`; populated from Format-2 header when present, or `{0xEC, dev_id, 0x00}` for `4MB=0xE3`, `8MB=0xE6`, `16MB=0x73`, `32MB=0x75`, `64MB=0x76`, `128MB=0x79`).
    - `0x30` → `0x65`: SmartMedia Card Unique ID (UID) Read Mode (reads 8× `{uid_data[0..15], ~uid_data[0..15]}` = 256B + 16B `uid_oob[0..15]` parsed from Format-2 header bytes `256..287`).
    - `0xFF`: Reset FSM to idle and exit `0x30`/`0x65` UID mode.
    - `0x80` / `0x10` (Page Program) & `0x60` / `0xD0` (Block Erase): Full persistent `hps_io` `sd_wr` write-back (Milestone 7a), respecting Format-2 `+2` LBA bias, 512B virtual CIS / spare-block write protection, and `img_readonly` write-protect (`0x70` fail bit 0).
  - `smc_ale == 1` (Write): Latches 3 address bytes (4/8/16/32 MB) or 4 address bytes (64/128 MB), or 2/3 row-only bytes for `0x60` Block Erase, selected automatically from `img_size`.
  - **HPS Latency & Busy-Safe Handshake:** `gp32_smc` exposes `smc_busy` (high during active NAND read/program/erase SD I/O, low during `OP_READ_HDR` mount probe so buttons/`0x90` never block) to `s3c2400_bus`, which defers CPU accesses to `PDDAT` (`0x1560_0024`) / `PBDAT` (`0x1560_000C`) while `smc_busy == 1` (preventing GP32 BIOS `RnB` timeout expiration vs. 0.5–3 ms HPS microSD latency while keeping `M_LCD` and `M_DMA` 100% unblocked). Includes a 210 ms HPS SD watchdog safety abort and `gpio_rd_pending` latch.
  - **3-Format Auto-Detection (`img_mounted` + LBA 0 `OP_READ_HDR` Probe):**
    1. **MAME / GeePee32 Format-2 (`pages × 528 + 1,024` B — `4,326,400` / `8,651,776` / `17,302,528` / `34,604,032` / `69,207,040` / `138,413,056` B):** Reads LBA 0 header to load `id_bytes[0..2]` + `uid_data[0..15]` + `uid_oob[0..15]` and applies `lba_bias = +2` to all read/program/erase LBAs.
    2. **Raw 528B/page NAND dumps (`pages × 528` B):** Direct `lba_bias = 0` cross-sector R/W with raw 16-byte OOB pass-through.
    3. **Raw 512B/page `.smc` images (`4..128 MB`):** Probes LBA 0 bytes `0..9` for the 10-byte SSFDC CIS signature (`01 03 D9 01 FF 18 02 DF 01 20`). If absent (flat FAT12/FAT16 image), synthesizes a valid SSFDC CIS/IDI block at Physical Block 0 (`ba = 0x0000` + hardware-computed Hamming ECC) and maps Zone 0 logical blocks `0..999` to Physical Blocks `1..1000` (Zones `z >= 1` to `0..999`, `file_blk = z*1000 + log_blk`), marking all 24 spare blocks per zone (`1001..1023` in Zone 0, `1000..1023` in Zones `>= 1`) as erased (`0xFF` data & OOB, zero SD traffic) so `smc_make_l2p()` never overwrites Logical Blocks `0..23`.

---

## 6. Module Hierarchy & Exact SystemVerilog Port Interfaces

```text
emu (GP32.sv - MiSTer Top-Level)
 ├── pll (66.67 MHz clk_sys + phase-shifted clk_sdram)
 ├── hps_io (CONF_STR, ioctl BIOS/.gxb loader, SD block mount .smc, joysticks)
 ├── video_mixer (MiSTer HDMI/VGA output)
 └── gp32_top (rtl/gp32_top.sv)
      ├── gp32_clkgen (rtl/soc/gp32_clkgen.sv)
      ├── arm7tdmi_wrap (rtl/cpu/arm7tdmi_wrap.sv) ──> gba_cpu.vhd
      ├── cp15_stub (rtl/cpu/cp15_stub.sv)
      ├── s3c2400_bus (rtl/soc/s3c2400_bus.sv)
      │    ├── sdram (rtl/mem/sdram.sv)
      │    ├── gp32_boot_stub_rom (rtl/mem/gp32_boot_stub_rom.sv)
      │    └── Internal 4 KB SRAM (inferred M10K)
      ├── s3c2400_timers_intc (rtl/soc/s3c2400_timers_intc.sv)
      ├── s3c2400_dma (rtl/soc/s3c2400_dma.sv)
      ├── s3c2400_lcd (rtl/soc/s3c2400_lcd.sv)
      ├── s3c2400_iis (rtl/soc/s3c2400_iis.sv)
      ├── s3c2400_gpio (rtl/soc/s3c2400_gpio.sv)
      ├── s3c2400_misc_stubs (rtl/soc/s3c2400_misc_stubs.sv)
      └── gp32_smc (rtl/smc/gp32_smc.sv)
```

> **Global Timing Contract:** All ports below are synchronous to **`clk_sys` (66.67 MHz)** unless explicitly marked `(async)` or `(sdram_pin)`. Active-high reset `rst_sys`. All MMIO register interfaces use a unified **1-cycle ready** slave protocol: `sel` + `we` + `addr` + `wdata` + `be` sampled on `posedge clk_sys`, with `rdata` valid on the next clock cycle (or combinational + registered inside `s3c2400_bus`).

### 6.1 `gp32_top.sv`
```systemverilog
module gp32_top (
    input  logic        clk_sys,          // 66.67 MHz master system clock
    input  logic        rst_in,           // System reset (active high, from emu)

    // OSD Configuration
    input  logic        cfg_ram_32mb,     // 0 = 8 MB SDRAM, 1 = 32 MB SDRAM
    input  logic [1:0]  cfg_rot_mode,     // 00 = 90° CCW Landscape (GP32 default), 01 = 240x320, 10 = 270°
    input  logic        cfg_quick_boot,   // 1 = Jump to 0x0C00_0000 on reset if GXB loaded

    // Controls (Active HIGH from MiSTer joystick)
    input  logic        btn_up,
    input  logic        btn_down,
    input  logic        btn_left,
    input  logic        btn_right,
    input  logic        btn_a,
    input  logic        btn_b,
    input  logic        btn_l,
    input  logic        btn_r,
    input  logic        btn_start,
    input  logic        btn_select,

    // hps_io Download (index 0 = BIOS, index 1 = GXB/uncompressed FXE)
    input  logic        ioctl_download,
    input  logic [7:0]  ioctl_index,
    input  logic        ioctl_wr,
    input  logic [24:0] ioctl_addr,
    input  logic [15:0] ioctl_dout,
    output logic        ioctl_wait,

    // hps_io SD Block Interface (SmartMedia .smc image)
    input  logic        img_mounted,      // 1-cycle pulse on mount/unmount
    input  logic        img_readonly,
    input  logic [63:0] img_size,         // Mounted .smc byte size (0 = unmounted)
    output logic [31:0] sd_lba,
    output logic        sd_rd,
    output logic        sd_wr,
    input  logic        sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din,
    input  logic        sd_buff_wr,

    // Video Output (to MiSTer video_mixer)
    output logic        ce_pix,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_hblank,
    output logic        vga_vblank,

    // Stereo Audio Output (16-bit signed PCM)
    output logic [15:0] audio_l,
    output logic [15:0] audio_r,

    // External SDRAM Pins (sdram_pin domain, driven by sdram.sv)
    output logic [12:0] sdram_a,
    output logic [1:0]  sdram_ba,
    inout  wire  [15:0] sdram_dq,
    output logic        sdram_dqml,
    output logic        sdram_dqmh,
    output logic        sdram_nwe,
    output logic        sdram_ncas,
    output logic        sdram_nras,
    output logic        sdram_ncs,
    output logic        sdram_cke
);
```

### 6.2 `cp15_stub.sv`
```systemverilog
module cp15_stub (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_cpu,

    // Synchronous sideband from patched gba_cpu.vhd
    input  logic        cp15_req,         // 1-cycle strobe when MRC/MCR p15 executes
    input  logic        cp15_wr,          // 1 = MCR (write to CP15), 0 = MRC (read from CP15)
    input  logic [3:0]  cp15_crn,         // instr[19:16]
    input  logic [3:0]  cp15_crm,         // instr[3:0]
    input  logic [2:0]  cp15_op1,         // instr[23:21]
    input  logic [2:0]  cp15_op2,         // instr[7:5]
    input  logic [31:0] cp15_wdata,       // ARM Rd value (for MCR)
    output logic [31:0] cp15_rdata,       // Combinational/same-cycle read data (for MRC)

    // Architectural status / debug outputs
    output logic        cp15_mmu_en,      // Control Reg bit 0 (informational only; flat map)
    output logic        cp15_high_vec,    // Control Reg bit 13 (0xFFFF_0000 vectors if set)
    output logic        cp15_unhandled    // 1-cycle debug pulse for sim logging
);
```
*Timing contract:* `cp15_rdata` is driven combinationally from registered CP15 state when `cp15_req && !cp15_wr` so `gba_cpu.vhd` latches `Rd` on the same `ce_cpu` edge with zero stall cycles. State updates occur on `posedge clk_sys` when `ce_cpu && cp15_req && cp15_wr`.

### 6.3 `s3c2400_bus.sv`
```systemverilog
module s3c2400_bus (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        cfg_ram_32mb,
    input  logic        bios_loaded,

    // Master 0: ioctl Downloader (Highest Priority)
    input  logic        dl_req,
    input  logic        dl_is_bios,       // 1 = BIOS SDRAM region, 0 = 0x0C00_0000 RAM
    input  logic [24:0] dl_addr,          // Byte address within target region
    input  logic [15:0] dl_wdata,
    output logic        dl_ready,

    // Master 1: LCD DMA Read Burst Port
    input  logic        lcd_req,
    input  logic [31:0] lcd_addr,         // Word-aligned physical address
    output logic [31:0] lcd_rdata,
    output logic        lcd_ready,

    // Master 2: DMA0-3 Controller Port
    input  logic        dma_req,
    input  logic        dma_we,
    input  logic [1:0]  dma_size,         // 00=8b, 01=16b, 10=32b
    input  logic [31:0] dma_addr,
    input  logic [31:0] dma_wdata,
    output logic [31:0] dma_rdata,
    output logic        dma_ready,

    // Master 3: ARM7TDMI CPU Port
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic [1:0]  cpu_size,         // 00=8b, 01=16b, 10=32b
    input  logic [31:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic [31:0] cpu_rdata,
    output logic        cpu_ready,

    // Unified SFR Peripheral Bus (shared address/write data, per-slave select & rdata)
    output logic [15:0] mmio_addr,        // Offset within selected peripheral block
    output logic        mmio_we,
    output logic [3:0]  mmio_be,
    output logic [31:0] mmio_wdata,
    output logic        sel_clkgen,       input logic [31:0] rdata_clkgen,
    output logic        sel_intc,         input logic [31:0] rdata_intc,
    output logic        sel_timers,       input logic [31:0] rdata_timers,
    output logic        sel_dma,          input logic [31:0] rdata_dma,
    output logic        sel_lcd,          input logic [31:0] rdata_lcd,
    output logic        sel_iis,          input logic [31:0] rdata_iis,
    output logic        sel_gpio,         input logic [31:0] rdata_gpio,
    output logic        sel_misc,         input logic [31:0] rdata_misc,

    // SmartMedia 8-bit Port (0x0200_0000)
    output logic        smc_req,
    output logic        smc_we,
    output logic [7:0]  smc_wdata,
    input  logic [7:0]  smc_rdata,
    input  logic        smc_ready,

    // External SDRAM Controller Interface (to sdram.sv)
    output logic        sdram_req,
    output logic        sdram_we,
    output logic [25:0] sdram_addr,       // Byte address (up to 64 MB)
    output logic [1:0]  sdram_be,         // Active-high byte enables for 16-bit word
    output logic [15:0] sdram_wdata,
    input  logic [15:0] sdram_rdata,
    input  logic        sdram_ready
);
```
*Timing contract:* `*_req` remains asserted until `*_ready` pulses high for 1 `clk_sys` cycle; for reads, `*_rdata` is valid on the cycle `*_ready == 1`. 32-bit SDRAM transfers split automatically into two 16-bit `sdram_req` beats inside `s3c2400_bus`.

### 6.4 `s3c2400_lcd.sv`
```systemverilog
module s3c2400_lcd (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pix,           // 6.67 MHz pixel clock enable
    input  logic [1:0]  cfg_rot_mode,     // 00=90° CCW Landscape, 01=240x320, 10=270°

    // MMIO Slave (0x14A0_0000 - 0x14A0_07FF, includes Palette RAM at +0x400)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [11:0] mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Bus Master Read Port (to s3c2400_bus Priority 1)
    output logic        dma_req,
    output logic [31:0] dma_addr,
    input  logic [31:0] dma_rdata,
    input  logic        dma_ready,

    // Interrupt (VSync / Frame Sync -> INTC bit 16)
    output logic        irq_lcd,

    // Video Output (to video_mixer)
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_hblank,
    output logic        vga_vblank
);
```

### 6.5 `s3c2400_dma.sv`
```systemverilog
module s3c2400_dma (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_hclk,

    // MMIO Slave (0x1460_0000 - 0x1460_007F)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [6:0]  mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Hardware Peripheral DMA Requests
    input  logic        dreq_iis_tx,      // DMA2 HWSRCSEL 000 (IIS TX FIFO)
    input  logic        dreq_iis_rx,      // DMA1/2 optional stub
    input  logic [3:0]  dreq_ext,         // Reserved external/UART/SPI stubs

    // Bus Master Port (to s3c2400_bus Priority 2)
    output logic        bus_req,
    output logic        bus_we,
    output logic [1:0]  bus_size,         // 00=8b, 01=16b, 10=32b
    output logic [31:0] bus_addr,
    output logic [31:0] bus_wdata,
    input  logic [31:0] bus_rdata,
    input  logic        bus_ready,

    // Interrupt Pulses (1-cycle pulses -> INTC bits 17..20)
    output logic [3:0]  irq_dma
);
```

### 6.6 `s3c2400_timers_intc.sv`
```systemverilog
module s3c2400_timers_intc (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pclk,          // Scaled peripheral clock enable for timers

    // INTC MMIO Slave (0x1440_0000 - 0x1440_0017)
    input  logic        intc_sel,
    input  logic        intc_we,
    input  logic [4:0]  intc_addr,
    input  logic [31:0] intc_wdata,
    output logic [31:0] intc_rdata,

    // Timers MMIO Slave (0x1510_0000 - 0x1510_0043)
    input  logic        tmr_sel,
    input  logic        tmr_we,
    input  logic [6:0]  tmr_addr,
    input  logic [31:0] tmr_wdata,
    output logic [31:0] tmr_rdata,

    // External Interrupt Sources (1-cycle rising pulses or level per source)
    input  logic [7:0]  irq_eint,         // Bits 0..7
    input  logic        irq_lcd,          // Bit 16
    input  logic [3:0]  irq_dma,          // Bits 17..20
    input  logic [31:0] irq_misc_mask,    // Optional RTC/UART/WDT sources

    // CPU Interrupt Outputs (active HIGH levels to arm7tdmi_wrap)
    output logic        cpu_irq,
    output logic        cpu_fiq
);
```

### 6.7 `s3c2400_iis.sv`
```systemverilog
module s3c2400_iis (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pclk,          // Scaled PCLK enable for IISPSR prescaler

    // MMIO Slave (0x1550_0000 - 0x1550_0013)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [4:0]  mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // UDA1330ATS L3 Control Inputs (from s3c2400_gpio)
    input  logic        dac_mute,         // Reset 0 (unmuted)
    input  logic [5:0]  dac_vol,          // Reset 0 (0 dB attenuation)

    // DMA Request (to s3c2400_dma DMA2)
    output logic        dreq_tx,

    // Stereo Audio Output (16-bit signed PCM)
    output logic [15:0] audio_l,
    output logic [15:0] audio_r
);
```

### 6.8 `gp32_smc.sv`
```systemverilog
module gp32_smc (
    input  logic        clk_sys,
    input  logic        rst_sys,

    // 8-bit NAND Bus Port (from s3c2400_bus at 0x0200_0000)
    input  logic        bus_req,
    input  logic        bus_we,
    input  logic [7:0]  bus_wdata,
    output logic [7:0]  bus_rdata,
    output logic        bus_ready,

    // SmartMedia Control & GPIO Data Pins (from/to s3c2400_gpio, verified against MAME gp32.cpp)
    input  logic        smc_pb_read,      // ~PBCON[0] (1=read direction on PBDAT[7:0])
    input  logic [7:0]  smc_datatx,       // PBDAT[7:0] write data from CPU
    input  logic        smc_nre,          // Read Enable strobe (PDDAT[8], active low)
    input  logic        smc_nwe,          // Write Enable strobe (PEDAT[3], active low)
    input  logic        smc_cle,          // Command Latch Enable (PEDAT[5], active high)
    input  logic        smc_ale,          // Address Latch Enable (PEDAT[4], active high)
    input  logic        smc_nce,          // Chip Enable (PDDAT[7], active low)
    input  logic        smc_nwp,          // Write Protect from host (PDDAT[6], active low)
    output logic [7:0]  smc_datarx,       // PBDAT[7:0] read data to CPU
    output logic        smc_rnb,          // Ready/nBusy (PDDAT[9]: 1=Ready, 0=Busy)
    output logic        smc_cd_n,         // Card Detect (PEDAT[2]: 0=Inserted, 1=Removed)
    output logic        smc_wp_n,         // Write Protect switch (PDDAT[6]: 1=Writable, 0=RO)

    // hps_io SD Block Interface
    input  logic        img_mounted,
    input  logic        img_readonly,
    input  logic [63:0] img_size,
    output logic [31:0] sd_lba,
    output logic        sd_rd,
    output logic        sd_wr,
    input  logic        sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din,
    input  logic        sd_buff_wr
);
```

---

## 7. MiSTer Top-Level (`emu.sv`) Wiring & OSD

### 7.1 `CONF_STR` Definition
```systemverilog
localparam string CONF_STR = {
    "GP32;;",
    "-;",
    "F1,GXBFXE,Load & Run GXB/FXE;",
    "F0,BINROM,Load BIOS ROM;",
    "S0,SMC,Mount SmartMedia;",
    "-;",
    "O[5],Boot Mode,Auto (GXB/FXE),Force BIOS;",
    "O[2],RAM Size,8MB (Stock),32MB (Mod);",
    "O[4:3],Orientation,Landscape 90 CCW,Portrait 240x320,Landscape 270;",
    "-;",
    "P1,Video & Audio;",
    "P1O[7:6],Aspect Ratio,Original (4:3),Full Screen,[ARC1],[ARC2];",
    "P1O[10:8],Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
    "P1O[19:18],Stereo Mix,None,25%,50%,100% (Mono);",
    "P1O[16],Audio Mute,Off,On;",
    "P2,Debug & Diagnostics;",
    "P2O[11],Debug HUD Overlay,Off,On;",
    "P2O[12],LCD Test Pattern,Off,Color Bars;",
    "P2O[13],CPU Clock,Auto (MPLLCON),Force 66.67MHz;",
    "P2O[14],CPU Execution,Run,Paused;",
    "P2T[15],CPU Single Step;",
    "P2-;",
    "P2R[17],Cold Reset (Clear BIOS/FXE);",
    "-;",
    "R[0],Reset;",
    "J1,A,B,L,R,Select,Start;",
    "jn,A,B,L,R,Select,Start;",
    "V,v",`BUILD_DATE
};
```

### 7.2 `hps_io` & Video/Audio Wiring
- **`hps_io #(.CONF_STR(CONF_STR), .WIDE(1), .VDNUM(1))`:**
  - `ioctl_index[5:0] == 0` → BIOS ROM (`.bin` = `0x00`, `.rom` = `0x40`; `boot0.rom` auto-load supported by MiSTer if placed in `/games/GP32/boot0.rom`).
  - `ioctl_index[5:0] == 1` → `.gxb` (`0x01`) / uncompressed `.fxe` (`0x41`) sideload into `0x0C00_0000`.
  - `sd_lba[0]`, `sd_rd[0]`, `sd_wr[0]`, `sd_ack[0]`, `img_mounted[0]`, `img_size` → wired through a 16-bit→8-bit unpacker bridge to `gp32_top` SmartMedia block interface (`BLKSZ = 512`).
- **Joystick Mapping (`joystick_0`):**
  - `btn_right = joystick_0[0]`, `btn_left = joystick_0[1]`, `btn_down = joystick_0[2]`, `btn_up = joystick_0[3]`
  - `btn_a = joystick_0[4]`, `btn_b = joystick_0[5]`, `btn_l = joystick_0[6]`, `btn_r = joystick_0[7]`
  - `btn_select = joystick_0[8]`, `btn_start = joystick_0[9]`
- **`video_mixer`:**
  - `CLK_VIDEO = clk_sys`, `CE_PIXEL = ce_pix`, `R/G/B = vga_r/g/b`, `HSync/VSync = vga_hs/vs`, `HBlank/VBlank = vga_hblank/vblank`.
  - `AUDIO_S = 1'b1`, `AUDIO_L = audio_l`, `AUDIO_R = audio_r`.

---

## 8. Verification Plan (`sim/`)

Every milestone MUST pass its self-checking simulation testbench (returning exit code `0` with `PASS` summary) **before** moving to the next milestone or running Quartus synthesis:

| Testbench | Simulator | Scope & Self-Checking Assertions |
|---|---|---|
| `sim/tb_bus_sdram.sv` | Verilator / Icarus | Behavioral 16-bit SDRAM model + `s3c2400_bus` + `gp32_clkgen`. Tests `ioctl` BIOS & `.gxb` (and `"fxe "` header strip) writes, 8/16/32-bit CPU reads/writes, 4 KB SRAM at `0x4000_0000`, 8 MB vs. 32 MB wrap, and simultaneous LCD+DMA+CPU arbitration without deadlock. |
| `sim/tb_cpu_cp15.sv` | GHDL (`--synth`) + Verilator | Runs patched `gba_cpu.vhd` + `cp15_stub` + `s3c2400_timers_intc` + `s3c2400_bus`. Executes assembled ARMv4T/Thumb test ROM: verifies `MRC c0`, `MCR/MRC c1`, `MRC p15,0,r15,c7,c10,3; BNE` cache loop termination, `BX` Thumb call/return, Timer0 IRQ + `INTPND`/`INTOFFSET` handling, FIQ entry, and `.gxb` jump to `0x0C00_0000`. |
| `sim/tb_lcd.sv` | Verilator / Icarus | Instantiates `s3c2400_lcd` + behavioral SDRAM. Renders 8bpp palette checkerboard and 16bpp `5:5:5:1` & `5:6:5` color bars with `PAGEWIDTH`/`OFFSIZE` panning; checks rotated 90° CCW output coordinates `(x, y)` against expected golden pixel values and verifies `LINECNT`/`VSTATUS` & `irq_lcd`. |
| `sim/tb_dma_iis_gpio.sv` | Verilator / Icarus | Tests GP32 active-low button reads on `PBDAT`/`PEDAT`, UDA1330 L3 mute/volume decode, `DMA0` mem-to-mem burst copy, and `DMA2` hardware-triggered `dreq_iis_tx` streaming stereo sine/ramp samples through `s3c2400_iis` to `audio_l`/`audio_r`. |
| `sim/tb_smc.sv` | Verilator / Icarus | Instantiates `gp32_smc` + mock 16 MB `.smc` `hps_io` SD model. Issues `0x90` (Read ID → `0xEC, 0x73`), `0x00` (Page Read bytes `0..511`), `0x50` (Read Spare bytes `512..527`), verifies synthesized SmartMedia LBA parity + Hamming ECC checksums, and checks `smc_rnb` busy/ready timing. |
| `sim/tb_gp32_boot.sv` | GHDL + Verilator | End-to-end SoC integration test booting a minimal GP32 homebrew `.gxb` binary that initializes clocks, configures 16bpp LCD, polls buttons, starts Timer0 IRQ, and streams audio via DMA2→IIS. |

---

## 9. Hardware Parity, Known Gaps & Deviations from Real GP32 / S3C2400X

This baseline documents every intentional simplification and missing peripheral relative to real Game Park GP32 (Samsung S3C2400X01) hardware. **Update this section and `PROGRESS.md` as each milestone is completed or as gaps are closed.**

### 9.1 CPU & Memory Subsystem Differences
| Area | Real GP32 (S3C2400X01) | Current Core Architecture | Impact & Future Upgrade Path |
|---|---|---|---|
| **CPU Pipeline & Microarchitecture** | ARM920T (5-stage Harvard pipeline, 16 KB I-cache + 16 KB D-cache, write buffer) | `GBA_MiSTer` ARM7TDMI (3-stage von Neumann pipeline, uncached) | Same **ARMv4T ISA**; CPI differs from ARM920T (uncached SDRAM fetches are slower per instruction). Future: add small M10K I-cache/D-cache in `s3c2400_bus`. |
| **MMU / Virtual Addressing** | Full ARM920T 2-level page-table MMU + 64-entry I/D TLB + FCSE | `cp15_stub.sv` flat 1:1 physical map | Official BIOS, SDK games, and homebrew using identity MMU maps work. Software requiring non-identity virtual remapping (e.g., Linux/MMU-based emulators) will fail until a real TLB/walker is added. |
| **Peak CPU Clock (`MPLLCON`)** | 40 / 66 / 133 MHz (homebrew overclocking up to 166 MHz) | Capped at **66.67 MHz** `clk_sys` (PCLK/Timers/Audio/LCD remain real-time) | 40 MHz & 66 MHz games run full speed; 133 MHz emulators/3D demos run at ~50% CPU speed. Future: dual-clock 133.33 MHz SDRAM + higher `clk_sys` or I-cache to narrow IPC gap. |
| **Memory Controller Timing** | `BWSCON`/`BANKCON0–7`/`REFRESH` program exact external wait states | Registers backed as RW; fixed SDRAM timing | No impact on functional execution; only cycle-exact wait-state timing differs. |

### 9.2 Video & Display Differences
| Area | Real GP32 Hardware | Current Core Architecture | Impact & Future Upgrade Path |
|---|---|---|---|
| **LCD Refresh & `VCLK` Timing** | Software-programmable `CLKVAL`/porches (typically ~60–120 Hz on Samsung/Taiwan BLU+ panels) | Fixed 60.0 Hz HDMI raster out of M10K rotation buffer | Prevents HDMI mode drops on MiSTer; software using non-60 Hz refresh rates will sync to 60 Hz. |
| **STN / Grayscale Modes & Hardware Dithering** | STN 1/2/4bpp + `REDLUT`/`GREENLUT`/`BLUELUT` + `DITHMODE` + `TPAL` | TFT 1/2/4/8/16bpp (`5:5:5:1` & `5:6:5`); STN/dithering/`TPAL` stubbed | GP32 only uses a TFT panel; `TPAL` (temporary solid-color palette override) can be added easily later if any game uses it for screen fades. |
| **FLU / BLU Frontlight/Backlight** | Physical switch (FLU) or GPIO-controlled backlight (BLU/BLU+) | Always full brightness | Purely physical; no functional impact. |

### 9.3 Storage, Audio & Missing SoC Peripherals
| Peripheral | Real GP32 (S3C2400X01) | Current Core Status | Impact & Future Upgrade Path |
|---|---|---|---|
| **SmartMedia Write/Erase Persistence** | Full NAND Page Program (`0x80`/`0x10`) and Block Erase (`0x60`/`0xD0`) | **Read-only (`sd_rd`)** in Milestone 5 baseline (`sd_wr` deferred) | Games/BIOS boot and load cleanly; **in-game saves to `.smc` will not persist** until Milestone 5b / Milestone 7 adds `sd_wr` write-back. |
| **SmartMedia Raw 528-Byte Images & Bad Blocks** | Real NAND supports raw OOB + bad-block tables | Supports standard 512 B/page `.smc` with synthesized OOB/ECC | Covers >95% of GP32 `.smc` images; raw 528 B/page dumps can be auto-detected by `img_size % 528 == 0` in Milestone 7. |
| **ADC (`0x1580_0000`)** | 10-bit ADC measuring AA battery voltage | Stubbed to return `0x3FF` (full battery) | Prevents false BIOS "Low Battery" warnings. |
| **UART0 / UART1 (`0x1500_0000`)** | Two serial ports (EXT port debug console / Chatboard) | TX-ready stub (no external serial I/O) | Prevents debug-print hangs; future: wire EXT keyboard/Chatboard or UART debug log. |
| **RTC (`0x1570_0040`)** | Real-Time Clock with BCD registers & tick IRQ | Stubbed in M1–M6 | Future: wire MiSTer `RTC[64:0]` from `hps_io` into S3C2400X BCD registers. |
| **Watchdog Timer (`0x1530_0000`)** | Hardware reset/IRQ watchdog | RW register stub (does not reset CPU) | Future: implement counter/reset if any BIOS soft-reboot relies on WDT reset! *(Monitor during M5 BIOS testing.)* |
| **USB Device / Host (`0x1520` / `0x1420`)** | USB 1.1 PC-Link file transfer | Stubbed (always disconnected) | Replaced by MiSTer `.smc` SD mounting & `.gxb` `ioctl` loading. |
| **I2C / SPI / MMC / RF Link (`0x1540`/`1590`/`15A0`)** | Expansion bus peripherals / GP32 RF multiplayer | Stubbed | Not required for single-player GP32 boot or gameplay. |
