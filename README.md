# GP32 for MiSTer FPGA

A cycle-synchronous FPGA core of the **Game Park GP32** handheld console (Samsung **S3C2400X01** ARM920T SoC) for the **MiSTer FPGA** platform (Terasic DE10-Nano, Intel Cyclone V `5CSEBA6U23I7`).

## Features

- **5-Stage Pipelined ARMv4T CPU (`gp32_arm9` @ 80.00 MHz):**
  - Clean-room Harvard `IF -> ID -> EX -> MEM -> WB` ARMv4T + Thumb core (`~42–43 MIPS` sustained full-SoC, lockstep-verified against `GBA_MiSTer`'s ARM7TDMI).
  - Dynamic on-the-fly clock scaling via `MPLLCON` / `CLKSLOW` / `CLKDIVN` (default `Auto (MPLLCON)` keeps 12/40/66 MHz software at native speed while clamping 100–166 MHz software to 80 MHz; `Full 80MHz (Turbo)` override available).
- **Full ARM920T Hardware MMU & CP15 (`gp32_arm9_mmu`, `cp15_stub`):**
  - Zero-cycle bypass when `CP15 c1.M == 0`, 1-entry Fast I-uTLB & 4-entry Fast D-uTLB with uniform-AP subpage bypass, 16-entry Section/Large/Tiny CAM + 128-entry 2-way M10K 4 KB Small-Page TLB, and 2-level hardware Page-Table Walker.
  - FCSE PID (`c13`), Domain Access Control (`c3`), subpage `AP`/`S`/`R`, High Exception Vectors (`CP15 c1.V` -> `0xFFFF_0000`), Base-Restored Data Abort & Precise Prefetch Abort (`DFSR`/`IFSR`/`FAR`), Wait-For-Interrupt (`c7, c0, 4`), and fast single-MVA / Set-Way `c7` cache maintenance.
- **Split 16 KB PIPT I-Cache & D-Cache (`gp32_icache`, `gp32_dcache`):**
  - 1-cycle hit throughput, 8-entry coalescing posted write FIFO, hardware DMA/CPU snoop invalidation, and `BL=8` 80 MHz SDRAM controller (`sdram.sv`) supporting **8 MB (Stock)** and **32 MB (Mod)** RAM configurations.
- **S3C2400X TFT LCD Controller (`s3c2400_lcd`):**
  - 1 / 2 / 4 / 8 / 16 bpp TFT modes, 256-entry RGB5551 palette, `TPAL` 24-bit solid-color override, panning (`OFFSIZE` / `PAGEWIDTH`), exact 320-line virtual `LINECNT`, and hardware 90° CCW landscape / portrait / 270° framebuffer rotation (`320x240` @ 60.0 Hz).
- **Stereo Audio (`s3c2400_dma`, `s3c2400_iis`):**
  - 4-channel S3C2400X DMA (`CH2 -> IIS` stereo PCM) and `UDA1330ATS` L3 volume DAC receiver with exact 1 dB logarithmic attenuation LUT (`0..60 dB` + mute).
- **Full SmartMedia NAND Controller (`gp32_smc`):**
  - Full read, `0x80`/`0x10` Page Program, and `0x60`/`0xD0` Block Erase write-back persistence via MiSTer `hps_io` (respecting read-only write protect).
  - Automatic 3-format detection across **4 / 8 / 16 / 32 / 64 / 128 MB** `.smc` images:
    1. **MAME / GeePee32 Format-2** (`pages x 528 + 1,024` B header, with automatic 3-byte `0x90` ID and `0x30` -> `0x65` 16-byte SmartMedia Unique ID / SMID support for retail cards),
    2. **Raw 528 B/page** NAND dumps with raw OOB pass-through and single-sector `0x50` OOB fast path,
    3. **Flat 512 B/page** FAT `.smc` images with automatic SSFDC CIS detection / Virtual Block 0 CIS synthesis and streaming SSFDC Hamming ECC.
- **System Peripherals:**
  - 5-channel PWM Timers + 32-source `INTC` (`IRQ`/`FIQ`), Watchdog Timer countdown + `IRQ #9` + synchronous soft-reset (`GpAppExit`), and live BCD Calendar RTC synced to MiSTer `hps_io` + 128 Hz `TICINT`.
- **Direct `.gxb` / `.fxe` Quick-Boot & Hardware Diagnostics HUD:**
  - Sideload raw `.gxb` or standard XOR-encrypted / `b2fxec` `.fxe` homebrew directly from OSD (`gp32_ioctl_loader` + built-in Quick-Boot SWI/IRQ stub ROM).
  - Optional on-screen Compact Bar or Full Diagnostics Console (`Debug Overlay` OSD option) plus CPU Pause / Single-Step controls.

---

## Installation & Usage on MiSTer

1. Copy the compiled core bitstream from [`releases/`](releases/) (e.g., `releases/GP32_20261205.rbf`) or GitHub Releases to `/media/fat/_Console/` on your MiSTer SD card.
2. *(Optional, required for full BIOS boot and `.smc` cards)* Place a 512 KB GP32 BIOS dump (e.g., official European `1.5.7`, `1.6.6`, EuroFW, Slubman, or PacRom) at:
   ```text
   /media/fat/games/GP32/boot0.rom
   ```
   You can also load a BIOS manually at any time via **OSD -> Load BIOS ROM**.
3. Place `.fxe`, `.gxb`, and `.smc` images in `/media/fat/games/GP32/`:
   - **To run a `.smc` SmartMedia card through BIOS:** Mount it via **OSD -> Mount SmartMedia**, ensure **Boot Mode** is `Force BIOS` (or no `.gxb`/`.fxe` has been sideloaded), and **Reset**.
   - **To Quick-Boot a standalone `.fxe` or `.gxb`:** Select **OSD -> Load & Run GXB/FXE**.
     - *Note:* If a `b2fxec`/`libmirko` `.fxe` reboots under an official Korean BIOS, switch **FXE SWI Handler** to `Built-in Stub`.

### Controls

| GP32 Button | Default MiSTer Mapping |
|---|---|
| D-Pad | D-Pad / Left Stick |
| A / B | A / B |
| L / R | L / R |
| Select / Start | Select / Start |

Additional button swaps (`A/B`, `L/R`, `Select/Start`) and `Select` combos (`L+R`, `Start+B`, `Start+A`, `L -> Select`, `R -> Select`) are available under **OSD -> Controls**.

### Encryption Notes

- **Homebrew `.fxe`:** Self-contained XOR encryption—supported directly via both Quick-Boot and BIOS + `.smc`.
- **SmartMedia-locked retail `.smc` (`SMID`):** Supported on MAME / GeePee32 Format-2 `.smc` dumps (`pages x 528 + 1,024` B header) via NAND command `0x30` -> `0x65`.
- **Console-locked `.gxe`/`.gxc` (`PDUID`):** Official BIOSes read the console PDUID embedded in the loaded 512 KB `boot0.rom` image. (S3C2400X I²C EEPROM and in-core NOR Flash writes are currently stubbed.)

---

## Known Limitations / Stubbed Peripherals

- **Stubbed:** UART0/1 (Chatboard), USB Host/Device (PC-Link), I²C (`0x1540_0000`), SPI, MMC, RF Link multiplayer, and STN LCD modes.
- **Audio:** Playback (TX) only; microphone/line-in recording is not implemented.
- **CPU Speed Ceiling (> 80 MHz Overclocking):** Dynamic on-the-fly CPU scaling via `MPLLCON`/`CLKSLOW`/`CLKDIVN` is active by default (`Auto (MPLLCON)`): any speed up to **80.00 MHz** (12, 40, 66 MHz, etc.) runs at its exact requested clock, while software requesting **> 80 MHz** (100, 133, 166 MHz) is capped at the **80.00 MHz** master clock ceiling (`HCLK`/`PCLK`/timers/audio still run at exact real-time). Thanks to the 1-cycle split 16 KB caches and 8-entry coalescing write FIFO, 80 MHz delivers ~42–43 MIPS full-SoC (comparable to ~100–120+ MHz real hardware on typical workloads).

---

## Building from Source

### FPGA Bitstream (Quartus Prime 17.0.x Lite)
Requires Intel Quartus Prime Lite **17.0.x** with Cyclone V device support (standard MiSTer build toolchain):

```bash
quartus_sh --flow compile GP32
```

The generated bitstream is written to `output_files/GP32.rbf`.

- **Target Device:** `5CSEBA6U23I7` (DE10-Nano)
- **Timing:** `clk_sys = 80.000 MHz` (`TNS = 0.000` across all clocks, `Fmax ~83.8 MHz`)
- **Resources:** ~61% ALMs (`25.7k / 41.9k`), ~50% M10K (`274 / 553`), ~35% DSP (`39 / 112`)

### Self-Checking Simulation Suite (`sim/`)
Requires Icarus Verilog (`iverilog` / `vvp`) and GHDL (for synthesizing the legacy `gba_cpu.vhd` oracle to `sim/build/gba_cpu_sim.v`):

```bash
make -C sim all
```

Included testbenches:
- `tb_bus_sdram.sv` — SDRAM controller, bus arbitration, IRAM, and ioctl loader
- `tb_cpu_cp15.sv` — Legacy ARM7TDMI + CP15 + PWM Timers + INTC (`IRQ`/`FIQ`)
- `tb_lcd.sv` — TFT 1/2/4/8/16 bpp, palette, `TPAL`, rotation, and VSync/`LINECNT`
- `tb_dma_iis_gpio.sv` — GPIO buttons, DMA2 -> IIS stereo audio, and L3 1 dB DAC
- `tb_smc.sv` — 13 SmartMedia tests (Format-2 header/UID/`+2` bias, 528B/512B R/W/Erase, Virtual CIS, Hamming ECC)
- `tb_m7b_wdt_rtc.sv` — Watchdog countdown/IRQ/soft-reset and MiSTer BCD RTC + leap years
- `tb_arm9_diff.sv` — Lockstep differential verification (`gp32_arm9` vs. `gba_cpu.vhd`)
- `tb_mmu.sv` — 30 ARM920T MMU checks (1 MB/4 KB translation, 128-entry M10K 4 KB TLB, High-Vec, Data/Prefetch Aborts, FCSE, WFI, NCNB posted writes)
- `tb_gp32_boot.sv` — Full-SoC integration test (BIOS autoload, encrypted `.fxe` sideload, LCD, audio, SmartMedia, debug HUD)

See [`ARCHITECTURE.md`](ARCHITECTURE.md) and [`PROGRESS.md`](PROGRESS.md) for detailed register maps, memory maps, and implementation history.

---

## Credits & Third-Party Code

- **MiSTer Framework (`sys/` & `GP32.sv` scaffolding):** Based on [`MiSTer-devel/Template_MiSTer`](https://github.com/MiSTer-devel/Template_MiSTer) by **Alexey Melnikov (Sorgelig)** and MiSTer FPGA contributors (GPL-2.0).
- **ARM7TDMI Fallback & Lockstep Verification Oracle (`rtl/cpu/gba_cpu.vhd`):** Derived from [`MiSTer-devel/GBA_MiSTer`](https://github.com/MiSTer-devel/GBA_MiSTer) by **Robert Peip (FPGAzumSpass)** (GPL-2.0), patched with 32-bit physical addressing, FIQ, CP15 sideband, and Quick-Boot reset vector override.
- **Hardware Reference & Cross-Verification:** **MAME Development Team** (`gp32.cpp`, `smartmed.cpp`, `nandflash.cpp`, `hash/gp32.xml`), Samsung **S3C2400X01** & **ARM920T** Technical Reference Manuals, and the **Game Park GP32 homebrew community** (Mr. Mirko / `libmirko`, Mr. Spiv, DarkFader, and GP32 SDK documentation).
- **GP32 SoC, Pipelined ARM9v4T Core, ARM920T MMU, Caches, Peripherals & SmartMedia RTL (`rtl/` excluding `gba_cpu.vhd`, `sim/`):** Clean-room implementation for `GP32_MiSTer`.

---

## License

This project is licensed under the **GNU General Public License v2.0 (GPL-2.0)** — see [`LICENSE`](LICENSE) for the full verbatim license text. GPL-2.0 is chosen for full compatibility with `MiSTer-devel/Template_MiSTer` (`sys/`) and `MiSTer-devel/GBA_MiSTer` (`rtl/cpu/gba_cpu.vhd`).
