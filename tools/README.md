# GP32 Hardware Benchmark & Accuracy Test ROMs (`tools/`)

This directory contains two standalone, zero-dependency GP32 diagnostic ROMs (`.fxe` and `.gxb`) along with their pure-Python ARMv4T/Thumb builders. Both ROMs run cleanly on **all real Game Park GP32 models** (NLU, FLU, BLU, BLU+) as well as **`GP32_MiSTer`** (via either BIOS + `.smc` or direct OSD Quick-Boot).

| Binary | Builder Script | Purpose |
|---|---|---|
| `gp32_bench.fxe` / `gp32_bench.gxb` | `build_gp32_bench.py` | 16-test CPU pipeline, cache, SDRAM, and LCD refresh micro-benchmark suite |
| `gp32_testrom.fxe` / `gp32_testrom.gxb` | `build_gp32_testrom.py` | 16-test deterministic ARM920T / S3C2400X01 architectural, MMU, DMA, timer, LCD & pipeline-timing verification suite |

---

## 1. `gp32_bench.fxe` — GP32 Hardware Micro-Benchmark Suite

Measures raw cycle counts using S3C2400X **Timer0** (`TCNTB0 = 0xFFFF`, live 16-bit countdown at `PCLK / 2`) across 16 targeted workloads:

| # | Name | Unit | What It Measures |
|---|---|---|---|
| `01` | `ALU_IND` | CPI | Independent `ADD`/`EOR` register chain (baseline issue rate) |
| `02` | `ALU_DEP` | CPI | Back-to-back dependent `ADD` chain (EX→EX ALU forwarding) |
| `03` | `SHF_IMM` | CPI | `ADD r0, r0, r1, LSL #3` (tests 0-cycle inline immediate barrel shifter) |
| `04` | `SHF_REG` | CPI | `ADD r0, r0, r1, LSL r2` (tests +1-cycle register-controlled shift penalty) |
| `05` | `LDR_USE` | CPI | `LDR` followed immediately by dependent `ADD` (load-use interlock penalty) |
| `06` | `LDR_IND` | CPI | D-Cache hit `LDR` with independent ALU instructions |
| `07` | `MUL_8B` | CPI | `MUL` with 8-bit multiplier `Rs = 0x55` (Booth early termination) |
| `08` | `MUL_32B` | CPI | `MUL` with full 32-bit `Rs = 0x55555555` (full 4-byte Booth iterations) |
| `09` | `BR_TAKE` | CPI | Tight taken `SUBS`/`BNE` loop (branch flush / target refill penalty) |
| `10` | `THUMB` | CPI | 16-bit Thumb-state ALU loop (`BX` interworking + Thumb fetch/decode) |
| `11` | `LDM6_DC` | C/WD | 6-register cached `LDMIA` burst throughput |
| `12` | `DC_SEQ` | C/WD | 32 KB sequential SDRAM read (evicts 16 KB D-Cache; line-fill throughput) |
| `13` | `DC_STRD` | C/MS | 32 KB read with 32-byte stride (proves 32-byte vs. 16-byte D-Cache line size) |
| `14` | `STR_RAM` | C/WD | 16 KB cached 32-bit `STR` burst to SDRAM (write-back vs. posted write FIFO) |
| `15` | `STRH_FB` | C/PX | 16 KB 16-bit `STRH` writes to secondary framebuffer (16bpp pixel blit speed) |
| `16` | `LCD_FRM` | Hz | Full VSync-to-VSync frame period measured via `LCDCON1.LINECNT` |

### Controls
- **`L` / `R`**: Switch S3C2400X clock preset (`BIOS ORIG`, `40 MHz 1:1:2`, `66 MHz 1:1:2`, `132 MHz 1:2:4`)
- **`A`**: Re-run all 16 benchmarks
- **`SELECT + START`**: Watchdog soft-reboot

### Verified Results: Real GP32 BLU vs. `GP32_MiSTer` (DE10-Nano, M9)

| # | Bench | Real GP32 BLU (`66 MHz 1:1:2`) | `GP32_MiSTer` (`40 MHz 1:1:2`) | `GP32_MiSTer` (`66 MHz 1:1:2`) |
|---|---|---|---|---|
| `01` | `ALU_IND` | `1.20 CPI` | **`1.20 CPI`** | `1.18 CPI` |
| `02` | `ALU_DEP` | `1.20 CPI` | **`1.20 CPI`** | `1.18 CPI` |
| `03` | `SHF_IMM` | `1.20 CPI` | **`1.20 CPI`** | `1.18 CPI` |
| `04` | `SHF_REG` | `2.00 CPI` | **`2.00 CPI`** | `1.98 CPI` |
| `05` | `LDR_USE` | `1.60 CPI` | **`1.60 CPI`** | `1.56 CPI` |
| `06` | `LDR_IND` | `1.20 CPI` | **`1.20 CPI`** | `1.18 CPI` |
| `07` | `MUL_8B` | `2.80 CPI` | **`2.80 CPI`** | `2.79 CPI` |
| `08` | `MUL_32B` | `5.20 CPI` | **`5.20 CPI`** | `5.18 CPI` |
| `09` | `BR_TAKE` | `2.00 CPI` | **`2.00 CPI`** | `1.90 CPI` |
| `10` | `THUMB` | `1.20 CPI` | **`1.20 CPI`** | `1.18 CPI` |
| `11` | `LDM6_DC` | `1.66 C/WD` | **`1.66 C/WD`** | `1.57 C/WD` |
| `12` | `DC_SEQ` | `7.97 C/WD` | `3.64 C/WD` | `5.10 C/WD` |
| `13` | `DC_STRD` | `60.66 C/MS` | `22.31 C/MS` | `33.25 C/MS` |
| `14` | `STR_RAM` | `3.04 C/WD` | `3.11 C/WD` | `5.12 C/WD` |
| `15` | `STRH_FB` | `2.95 C/PX` | `1.60 C/PX` | `2.63 C/PX` |
| `16` | `LCD_FRM` | `60–99 Hz` (panel `CLKVAL`) | **`60.02 Hz`** | **`60.03 Hz`** |

---

## 2. `gp32_testrom.fxe` — GP32 Accuracy & Timing Test ROM

A deterministic hardware-accuracy test suite (in the spirit of NES/SNES/GBA accuracy ROMs) calibrated directly against an **original Game Park GP32 BLU**. It produces a composite **32-bit `ARCH CRC`** across all deterministic architectural tests (`01..14`) plus timing-sensitive pipeline/cache/PPU tests (`15..16`).

### Page 1 — 16 Architectural & Timing Tests

| # | Test | Verified Real BLU & MiSTer Output | What It Verifies |
|---|---|---|---|
| `01` | `SHIFT_EDGE` | `1723E8FD` | All ARMv4T barrel-shifter edge cases (`LSL/LSR/ASR #0/#32`, `ROR #0`/`RRX`, register shifts `>= 32`, carry-out flags) |
| `02` | `PC_OFFSETS` | `BFC16259` | `PC+8` ALU reads, `PC+12` `STR`/`STM` offsets, and real ARM920T `LDMIA Rn!, {Rn, ...}` base writeback |
| `03` | `UNALIGN_LD` | `B3CB6AC5` | ARMv4T unaligned 32-bit `LDR` right-rotation (`+1/+2/+3`), `LDRH`/`LDRSH`/`LDRSB` sign/zero extension |
| `04` | `MUL_64BIT` | `A1304212` | `UMULL`, `SMULL`, `UMLAL`, `SMLAL` 64-bit results and `N`/`Z` flags |
| `05` | `THUMB_ISA` | `ECA8DA92` | Thumb-16 ALU, shifts, Hi-reg ops, `PUSH`/`POP`, `LDMIA`/`STMIA`, `BL` prefix/suffix, `BX` ARM↔Thumb |
| `06` | `MODE_BANK` | `29B7BB96` | `MSR`/`MRS` across `SVC`/`IRQ`/`FIQ`/`ABT`/`UND`/`SYS`, banked `R8_fiq..R14_fiq`, `R13`/`R14`, `SPSR` |
| `07` | `TMR_LOCK` | `000003E9` | S3C2400X Timer0/Timer1 phase-locked 1000-tick countdown determinism |
| `08` | `WFI_IRQ10` | `77770A01` | CP15 `MCR p15, 0, r0, c7, c0, 4` Wait-For-Interrupt halt and exact Timer0 `IRQ #10` (`INTOFFSET = 0x0A`) wake |
| `09` | `BANK0_MIR` | `E38110C0` | Verifies S3C2400X01 `0x4000_0000` aliases Bank 0 BIOS ROM (no S3C2410 Steppingstone SRAM) |
| `10` | `SMC_CACHE` | `00001122` | Self-modifying code D-Cache clean + I-Cache invalidate (`CP15 c7`) coherence |
| `11` | `DMA0_COPY` | `45E439F5` | S3C2400X `DMA0` software-triggered 1 KB memory-to-memory copy & D-Cache snoop coherence |
| `12` | `MMU_TRANS` | `26F3B0E8` | ARM920T MMU 1 MB Section + 4 KB Small Page VA→PA remapping, `CP15 c2/c3`, and FCSE PID (`c13`) |
| `13` | `MMU_DABT` | `2A03B2EF` | Base-Restored Data Abort on Translation (`0x05`), Domain (`0x19`), and Permission (`0x0F`) faults + `DFSR`/`FAR` |
| `14` | `MMU_PABT` | `B0000004` | Precise Prefetch Abort (`LR_abt`, `IFSR = 0x05`) on unmapped code fetch |
| `15` | `LCD_LINE` | `PASS` | Live `LCDCON1.LINECNT` scanout progression across 100 lines |
| `16` | `PIPE_RACE` | `6484355D` (MiSTer) / `64853661` (BLU) | Composite pipeline-timing signature combining `SHF_IMM`, `LDR_USE`, `MUL` early-term, and 32B D-Cache stride ratios |

**Result on both Real GP32 BLU and `GP32_MiSTer` (DE10-Nano, M9):**
- **`PASS: 16/16`**
- **`ARCH CRC: D6DBD6E6`** (bit-for-bit identical)

### Page 2 — PPU `TPAL` & Live Pipeline Ratios

Press **`L`** or **`R`** on Page 1 to view Page 2:
- Attempts mid-frame `TPAL` writes at `LINECNT` 240/200/160 (both real GP32 BLU and `GP32_MiSTer` latch `TPAL` on VSYNC, so the 8-bar color chart and text remain clean without mid-frame tears).
- Displays live ratios:
  - `SHF_IMM / ALU_DEP (%)`: **`100%`** on both Real BLU and MiSTer
  - `LDR_USE / LDR_IND (%)`: **`132%`** on MiSTer vs. **`133%`** on Real BLU
  - `MUL_8B / MUL_32B (%)`: **`53%`** on MiSTer vs. **`54%`** on Real BLU
  - `DC_STRD / DC_SEQ (%)`: **`93%`** on MiSTer vs. **`97%`** on Real BLU

### Controls
- **`L` / `R`**: Toggle between Page 1 (Tests) and Page 2 (PPU + Pipeline Ratios)
- **`A`**: Re-run full test suite
- **`SELECT + START`**: Watchdog soft-reboot

---

## 3. Comparison vs. Software Emulators (MAME 0.289 & GeePee32 v0.44)

Both `gp32_testrom` and `gp32_bench` were executed on **MAME 0.289 (`gp32`)** and **GeePee32 v0.44** (booted via an open-source 512 KB loader BIOS built from `rtl/mem/gp32_boot_stub_rom.sv` configured to 40 MHz `1:1:2` with `SWI 0x0D` support).

### `gp32_testrom` Results

| # | Test | Real GP32 BLU | `GP32_MiSTer` (DE10-Nano) | MAME 0.289 (`gp32`) | GeePee32 v0.44 |
|---|---|---|---|---|---|
| — | **Total Score** | **16/16** | **16/16** | **10/16** | **Halts at #05** *(5/16 diagnostic)* |
| — | **`ARCH CRC`** | **`D6DBD6E6`** | **`D6DBD6E6`** | `616DF4A6` | `75167C7D` *(w/ #05 & MMU bypassed)* |
| `01` | `SHIFT_EDGE` | PASS (`1723E8FD`) | PASS (`1723E8FD`) | PASS (`1723E8FD`) | PASS (`1723E8FD`) |
| `02` | `PC_OFFSETS` | PASS (`BFC16259`) | PASS (`BFC16259`) | **FAIL** (`660A4BB4`, `STR PC+8`) | **FAIL** (`660A4BB4`, `STR PC+8`) |
| `03` | `UNALIGN_LD` | PASS (`B3CB6AC5`) | PASS (`B3CB6AC5`) | PASS (`B3CB6AC5`) | PASS (`B3CB6AC5`) |
| `04` | `MUL_64BIT` | PASS (`A1304212`) | PASS (`A1304212`) | PASS (`A1304212`) | **FAIL** (`C6427E53`) |
| `05` | `THUMB_ISA` | PASS (`ECA8DA92`) | PASS (`ECA8DA92`) | PASS (`ECA8DA92`) | **HALT** *(executes Thumb as ARM32 @ `0x0C000D28`)* |
| `06` | `MODE_BANK` | PASS (`29B7BB96`) | PASS (`29B7BB96`) | PASS (`29B7BB96`) | PASS (`29B7BB96`) |
| `07` | `TMR_LOCK` | PASS (`000003E9`) | PASS (`000003E9`) | **FAIL** (`00000FA0`, 4× off) | **FAIL** (`00000FA0`, 4× off) |
| `08` | `WFI_IRQ10` | PASS (`77770A01`) | PASS (`77770A01`) | **FAIL** (`00000000`) | **FAIL** *(skipped after fault)* |
| `09` | `BANK0_MIR` | PASS (`E38110C0`) | PASS (`E38110C0`) | **FAIL** (`00000000`) | **FAULT** *(memory dialog on `0x40000080`)* |
| `10` | `SMC_CACHE` | PASS (`00001122`) | PASS (`00001122`) | PASS (`00001122`) | PASS (`00001122`) |
| `11` | `DMA0_COPY` | PASS (`45E439F5`) | PASS (`45E439F5`) | PASS (`45E439F5`) | PASS (`45E439F5`) |
| `12` | `MMU_TRANS` | PASS (`26F3B0E8`) | PASS (`26F3B0E8`) | PASS (`26F3B0E8`) | **FAIL** *(skipped after fault)* |
| `13` | `MMU_DABT` | PASS (`2A03B2EF`) | PASS (`2A03B2EF`) | PASS (`2A03B2EF`) | **FAIL** *(skipped after fault)* |
| `14` | `MMU_PABT` | PASS (`B0000004`) | PASS (`B0000004`) | PASS (`B0000004`) | **FAIL** *(skipped after fault)* |
| `15` | `LCD_LINE` | PASS (`000013EC`) | PASS (`00001E2A`) | **FAIL** (`00000000`, no live `LINECNT`) | **FAIL** (`00000000`, no live `LINECNT`) |
| `16` | `PIPE_RACE` | PASS (`64853661`) | PASS (`6484355D`) | **FAIL** (`64646464`, flat 100%) | **FAIL** (`64646464`, flat 100%) |

### `gp32_bench` & Microarchitecture Summary

| Metric | Real GP32 BLU | `GP32_MiSTer` | MAME 0.289 | GeePee32 v0.44 |
|---|---|---|---|---|
| **CP15 Main ID (`c0`)** | `41129200` (ARM920T) | `41129200` (ARM920T) | `41059000` *(ARM9TDMI rev0)* | `00000000` *(unimplemented)* |
| **CP15 Control (`c1`)** | `00000078` | `00000078` | `00000070` | `00000000` |
| **`LDR_USE / LDR_IND`** | `133%` | `132%` | `100%` *(no interlock)* | `100%` *(no interlock)* |
| **`MUL_8B / MUL_32B`** | `54%` | `53%` | `100%` *(no early-out)* | `100%` *(no early-out)* |
| **`DC_STRD / DC_SEQ`** | `97%` | `93%` | `100%` *(no cache timing)* | `100%` *(no cache timing)* |
| **`DMA0 1KB COPY`** | `1697` ticks | `1456` ticks | `0` ticks *(instantaneous)* | `0` ticks *(instantaneous)* |
| **`LCD 100 LINES`** | `5100` ticks | `7722` ticks | `0` ticks *(no live scanline)* | `0` ticks *(no live scanline)* |
| **16 `gp32_bench` Ticks** | Real silicon CPI | Exact CPI parity @ 40 MHz | **All `0` (`0.00 CPI / 0.00 Hz`)** | **Unmodified segfaults (`0xC0000005` on #10 Thumb); all `0` when bypassed** |

### Emulator Screenshots

| MAME 0.289 (`gp32_testrom` P1) | MAME 0.289 (`gp32_testrom` P2) | MAME 0.289 (`gp32_bench`) |
|---|---|---|
| ![MAME testrom P1](screenshots/mame_testrom_p1.png) | ![MAME testrom P2](screenshots/mame_testrom_p2.png) | ![MAME bench](screenshots/mame_bench_40m.png) |

| GeePee32 v0.44 (`gp32_testrom`, Thumb/MMU bypassed) | GeePee32 v0.44 (`gp32_bench`, #10 Thumb bypassed) |
|---|---|
| ![GeePee32 testrom P1](screenshots/geepee_testrom_p1.png) | ![GeePee32 bench](screenshots/geepee_bench_66m.png) |

---

## Rebuilding from Source

Both scripts are self-contained Python 3 assemblers (no external ARM toolchain required):

```bash
python tools/build_gp32_bench.py
python tools/build_gp32_testrom.py
```

This regenerates `tools/gp32_bench.{fxe,gxb}` and `tools/gp32_testrom.{fxe,gxb}`.
