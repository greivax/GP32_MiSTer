#!/usr/bin/env python3
"""
build_gp32_testrom.py — Deterministic GP32 Hardware Accuracy & Timing Test ROM
(Blargg / gba-suite style self-checking test suite for real GP32 & GP32_MiSTer).

Runs on ALL GP32 models (NLU, FLU, BLU, BLU+, 8MB/32MB) and GP32_MiSTer FPGA.
  - Page 1: 16 deterministic PASS/FAIL tests (CPU ISA edge cases, PC offsets,
            unaligned loads, 64-bit MUL, Thumb-16, mode banking, Timer lockstep,
            WFI + IRQ10 High-Vector, 4KB IRAM exec, SMC cache coherence, DMA0,
            ARM920T MMU remap/FCSE/Base-Restored DABT/Precise PABT, LCD LINECNT
            monotonicity, and ARM920T pipeline/cache timing ratios) + Master CRC.
  - Page 2: Live LINECNT-synced mid-frame TPAL raster split test + RGB5551 bars,
            1px checkerboard, corner alignment crosshairs, and timing ratios.

Outputs:
  tools/gp32_testrom.gxb
  tools/gp32_testrom.fxe
"""

import os
import struct
import sys

# Reuse our verified ARMv4T/Thumb assembler, font, and FXE packager from build_gp32_bench.py
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_gp32_bench import (
    ArmAsm, FONT_5X7, make_fxe, encode_imm12,
    COND_EQ, COND_NE, COND_CS, COND_CC, COND_MI, COND_PL, COND_HI, COND_LS, COND_GE, COND_LT, COND_GT, COND_LE, COND_AL,
    DP_AND, DP_EOR, DP_SUB, DP_RSB, DP_ADD, DP_ADC, DP_SBC, DP_TST, DP_CMP, DP_ORR, DP_MOV, DP_BIC, DP_MVN,
    SH_LSL, SH_LSR, SH_ASR, SH_ROR,
    FB_ADDR, CLK_BASE, LCD_BASE, TMR_BASE, WDT_BASE, GPIO_BASE,
    COL_BG, COL_HDR_BG, COL_ROW_B, COL_WHITE, COL_CYAN, COL_YELLOW, COL_GREEN, COL_ORANGE, COL_GRAY,
)

COL_RED   = 0xF800  # RGB5551 bright red
COL_BLUE  = 0x003E  # RGB5551 bright blue
COL_PASS  = 0x07C0  # Bright green
COL_FAIL  = 0xF800  # Bright red
COL_ROW_B = 0x0888  # Subtle dark-blue alternating row (RGB5551 R=1,G=2,B=4)

# Additional S3C2400X SFRs
INTC_BASE = 0x14400000  # +00 SRCPND, +04 INTMOD, +08 INTMSK, +10 INTPND, +14 INTOFFSET
DMA0_BASE = 0x14600000  # +00 DISRC, +04 DIDST, +08 DCON, +0C DSTAT, +18 DMASKTRIG
IRAM_BASE = 0x40000000  # 4 KB internal SRAM

# Scratch & Page-Table Memory Layout (all safely within stock 8 MB SDRAM)
DMA_SRC    = 0x0C200000  # 1 KB DMA source
DMA_DST    = 0x0C220000  # 1 KB DMA destination
SMC_CODE   = 0x0C240000  # Self-modifying code target
EVICT_BUF  = 0x0C260000  # 32 KB D-Cache eviction scratch
STATE_BASE = 0x0C280000  # Runtime state & results:
#   +0x00: orig_lcdcon1
#   +0x04: orig_c1, +0x08: orig_ttbr, +0x0C: orig_dacr, +0x10: orig_fcse
#   +0x14: cur_page (0=tests, 1=ppu/raster), +0x18: prev_btns
#   +0x1C: pass_cnt, +0x20: master_crc
#   +0x24..+0x3B: timing metrics (6 words: shf_pct, ldu_pct, mul_pct, strd_pct, dma_tks, ln100_tks)
#   +0x40..+0x7F: got[0..15] (16 words)
#   +0x80..+0xBF: exp[0..15] (16 words)
#   +0xC0..+0xFF: pass[0..15] (16 words: 1=PASS, 0=FAIL)

# Temporary ARM920T MMU Page Tables (16 KB aligned L1 + Coarse L2 tables + High Vector page)
PT_L1_BASE = 0x0C300000  # 16 KB L1 table (4096 x 4B)
PT_L2_900  = 0x0C308000  # 1 KB Coarse L2 for VA 0x9000_0000
PT_L2_FFF  = 0x0C308400  # 1 KB Coarse L2 for VA 0xFFFF_0000 (High Vectors!)
PT_L2_020  = 0x0C308800  # 1 KB Coarse L2 for MVA 0x0200_0000 (FCSE PID=1!)
HVEC_PA    = 0x0C310000  # Physical 4 KB page mapped at VA 0xFFFF_0000
MMU_SEC1   = 0x0C340000  # 1 MB Section remap target 1 (actually 0x0C40_0000 1MB aligned!)
MMU_SEC_A  = 0x0C400000  # 1 MB aligned physical section A
MMU_SEC_B  = 0x0C500000  # 1 MB aligned physical section B
MMU_PG_NC  = 0x0C350000  # 4 KB Small Page (C=0)
MMU_PG_RO  = 0x0C351000  # 4 KB Small Page (Priv-RO)
MMU_PG_FC  = 0x0C352000  # 4 KB Small Page (FCSE PID=1)
MMU_MB     = 0x0C360000  # Exception handler mailbox (identity-mapped):
#   +0x00: irq_flag, +0x04: irq_offset, +0x08: dabt_idx
#   +0x10..+0x2C: dabt0(dfsr,far,lr), dabt1(dfsr,far), dabt2(dfsr)
#   +0x30: pabt_lr, +0x34: pabt_ifsr


# Extend ArmAsm with a few extra ARMv4T instructions (UMULL/SMULL/UMLAL/SMLAL, SWP, LDRSB/SH, MCR)
class ArmAsmEx(ArmAsm):
    def mcr_p15(self, op1, rd, crn, crm, op2, cond=COND_AL):
        self.w32((cond << 28) | (0xE << 24) | (op1 << 21) | (0 << 20) | (crn << 16) | (rd << 12)
                 | (15 << 8) | (op2 << 5) | (1 << 4) | crm)

    def mrs_spsr(self, rd, cond=COND_AL):
        self.w32((cond << 28) | 0x014F0000 | (rd << 12))

    def msr_spsr_cxsf(self, rm, cond=COND_AL):
        self.w32((cond << 28) | 0x0169F000 | rm)

    def msr_cpsr_c_imm(self, imm, cond=COND_AL):
        self.w32((cond << 28) | 0x0321F000 | encode_imm12(imm))

    def mla(self, rd, rm, rs, rn, S=0, cond=COND_AL):
        self.w32((cond << 28) | (1 << 21) | (S << 20) | (rd << 16) | (rn << 12) | (rs << 8) | 0x90 | rm)

    def mull(self, rdhi, rdlo, rm, rs, signed=0, accum=0, S=0, cond=COND_AL):
        self.w32((cond << 28) | (1 << 23) | (signed << 22) | (accum << 21) | (S << 20)
                 | (rdhi << 16) | (rdlo << 12) | (rs << 8) | 0x90 | rm)

    def swp(self, rd, rm, rn, B=0, cond=COND_AL):
        self.w32((cond << 28) | (1 << 24) | (B << 22) | (rn << 16) | (rd << 12) | 0x90 | rm)

    def ldrsb_i(self, rd, rn, off=0, P=1, W=0, cond=COND_AL):
        U = 1 if off >= 0 else 0
        a = abs(off) & 0xFF
        self.w32((cond << 28) | (P << 24) | (U << 23) | (1 << 22) | (W << 21) | (1 << 20)
                 | (rn << 16) | (rd << 12) | ((a & 0xF0) << 4) | 0xD0 | (a & 0x0F))

    def ldrsh_i(self, rd, rn, off=0, P=1, W=0, cond=COND_AL):
        U = 1 if off >= 0 else 0
        a = abs(off) & 0xFF
        self.w32((cond << 28) | (P << 24) | (U << 23) | (1 << 22) | (W << 21) | (1 << 20)
                 | (rn << 16) | (rd << 12) | ((a & 0xF0) << 4) | 0xF0 | (a & 0x0F))

    def stmia(self, rn, rlist, W=0, cond=COND_AL):
        self.w32((cond << 28) | (0x88 << 20) | (W << 21) | (rn << 16) | (rlist & 0xFFFF))


# Helper: deterministic 32-bit FNV-like mixing hash matching our ARM mix_hash(r0=h, r1=v)
# h = (h ^ v); h = ROR(h, 7) + 0x9E3779B9  (simple, 3-instruction exact ARM mix!)
def py_mix(h, v):
    h = (h ^ (v & 0xFFFFFFFF)) & 0xFFFFFFFF
    h = ((h >> 7) | ((h << 25) & 0xFFFFFFFF)) & 0xFFFFFFFF
    h = (h + 0x9E3779B9) & 0xFFFFFFFF
    return h


def compute_expected_hashes():
    """Pre-compute mathematically exact ARMv4T expected signatures for tests 01..06."""
    # Test 01: SHIFT_EDGE
    # Sequence of (res, c_flag) pairs from ARMv4T barrel shifter edge cases:
    h1 = 0x811C9DC5
    # 1) MOVS r1, r2, LSR #32 (enc sh_amt=0) on 0x80000001 -> res=0, C=1
    h1 = py_mix(h1, 0x00000000); h1 = py_mix(h1, 1)
    # 2) MOVS r1, r2, ASR #32 (enc sh_amt=0) on 0x80000001 -> res=0xFFFFFFFF, C=1
    h1 = py_mix(h1, 0xFFFFFFFF); h1 = py_mix(h1, 1)
    # 3) MOVS r1, r2, RRX (ROR #0) with C=1 on 0x00000003 -> res=0x80000001, C=1
    h1 = py_mix(h1, 0x80000001); h1 = py_mix(h1, 1)
    # 4) MOVS r1, r2, LSL r3 (r3=32) on 0x00000001 -> res=0, C=1
    h1 = py_mix(h1, 0x00000000); h1 = py_mix(h1, 1)
    # 5) MOVS r1, r2, LSL r3 (r3=33) on 0xFFFFFFFF -> res=0, C=0
    h1 = py_mix(h1, 0x00000000); h1 = py_mix(h1, 0)
    # 6) MOVS r1, r2, ROR r3 (r3=32) on 0x80000005 -> res=0x80000005, C=1
    h1 = py_mix(h1, 0x80000005); h1 = py_mix(h1, 1)
    # 7) MOVS r1, r2, LSL r3 (r3=0) with C=1 on 0x12345678 -> res=0x12345678, C=1 (preserved!)
    h1 = py_mix(h1, 0x12345678); h1 = py_mix(h1, 1)

    # Test 02: PC_OFFSETS
    # 1) (ADD r1, pc, #0) - insn_addr == 8
    # 2) (STR pc, [sp]) - insn_addr == 12 (ARM7TDMI & ARM920T TRM!)
    # 3) (STMFD sp!, {pc}) - insn_addr == 12
    # 4) LDMIA r6!, {r6, r7} -> Real GP32 ARM920T silicon verified (0xBFC16259):
    #    base writeback wins (r6 == DMA_SRC + 8 = 0x0C200008), r7 == 0x11223344!
    h2 = 0x811C9DC5
    h2 = py_mix(h2, 8)
    h2 = py_mix(h2, 12)
    h2 = py_mix(h2, 12)
    h2 = py_mix(h2, DMA_SRC + 8)
    h2 = py_mix(h2, 0x11223344)

    # Test 03: UNALIGN_LD (word at buf = 0x11223344)
    # LDR +1 -> ROR8(0x11223344)  = 0x44112233
    # LDR +2 -> ROR16(0x11223344) = 0x33441122
    # LDR +3 -> ROR24(0x11223344) = 0x22334411
    # LDRSB byte 0x85 -> 0xFFFFFF85
    # LDRSH hw 0x8001 -> 0xFFFF8001
    # SWP word (old=0x11223344, new=0xAABBCCDD) -> got old, mem has new
    # SWPB byte +1 (old=0xCC, new=0x77) -> got 0x000000CC, mem word = 0xAABB77DD
    h3 = 0x811C9DC5
    for v in (0x44112233, 0x33441122, 0x22334411, 0xFFFFFF85, 0xFFFF8001, 0x11223344, 0xAABBCCDD, 0x000000CC, 0xAABB77DD):
        h3 = py_mix(h3, v)

    # Test 04: MUL_64BIT
    # 1) UMULLS 0x80000003 * 0x00000004 = 0x00000002_0000000C (N=0, Z=0)
    # 2) SMULLS (-3 = 0xFFFFFFFD) * (-5 = 0xFFFFFFFB) = 0x00000000_0000000F (N=0, Z=0)
    # 3) SMULLS (-3 = 0xFFFFFFFD) * (+5 = 0x00000005) = 0xFFFFFFFF_FFFFFFF1 (N=1, Z=0)
    # 4) UMLALS acc=0x00000001_FFFFFFFF + 0x00000002 * 0x00000003 = 0x00000002_00000005
    # 5) MLAS 7 * 9 + (-63 = 0xFFFFFFC1) = 0 (Z=1, N=0)
    h4 = 0x811C9DC5
    for v in (0x0000000C, 0x00000002, 0,
              0x0000000F, 0x00000000, 0,
              0xFFFFFFF1, 0xFFFFFFFF, 2,  # N=1 -> bit 1
              0x00000005, 0x00000002,
              0x00000000, 1):             # Z=1 -> bit 0
        h4 = py_mix(h4, v)

    # Test 05: THUMB_ISA
    # Thumb routine computes:
    #   r0 = LDR [pc, #lit] (0x13572468) from unaligned-by-2 PC!
    #   r1 = NEG(5) = 0xFFFFFFFB
    #   r2 = ASR(0x80000000, 31) = 0xFFFFFFFF
    #   BL sub -> adds 0x100 to r0 -> 0x13572568
    #   Returns (r0 ^ r1) + r2 = (0x13572568 ^ 0xFFFFFFFB) + 0xFFFFFFFF = 0xECA8DA92
    v5 = (((0x13572568 ^ 0xFFFFFFFB) + 0xFFFFFFFF) & 0xFFFFFFFF)

    # Test 06: MODE_BANK
    # Write magic to IRQ r14 (0x1111AAAA), FIQ r8 (0xF1000008), FIQ r14 (0xF1000014),
    # ABT r14 (0xAB000014), verify SVC r8/r14 untouched, read back all banked regs!
    h6 = 0x811C9DC5
    for v in (0x55558888, 0x1111AAAA, 0xF1000008, 0xF1000014, 0xAB000014):
        h6 = py_mix(h6, v)

    # Test 11: DMA0_COPY expected hash over 256 words: w[i] = 0xA0000001 + i*0x01010101
    h11 = 0x811C9DC5
    for i in range(256):
        h11 = py_mix(h11, (0xA0000001 + i * 0x01010101) & 0xFFFFFFFF)

    return {
        "h1": h1, "h2": h2, "h3": h3, "h4": h4, "v5": v5, "h6": h6, "h11": h11,
    }


def build_testrom_gxb():
    exp = compute_expected_hashes()
    a = ArmAsmEx(0x0C000000)

    # -------------------------------------------------------------------------
    # Standard GP32 GXB Header (0x00..0x3F)
    # -------------------------------------------------------------------------
    a.b("entry")
    a.w32(0x0C000000)
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)
    a.w32(0x44450011)
    a.w32(0x44450011)
    for _ in range(7):
        a.w32(0)

    # -------------------------------------------------------------------------
    # Entry Point (matches proven-working gp32_bench.fxe until after SWI 0x0D!)
    # -------------------------------------------------------------------------
    a.label("entry")
    # Mask IRQ/FIQ while preserving BIOS launch mode (SYS/SVC) & BIOS stack for SWI 0x0D!
    a.mrs_cpsr(0)
    a.orr_i(0, 0, 0xC0)
    a.msr_cpsr_c(0)

    # Disable Watchdog Timer
    a.ldr_lit(0, WDT_BASE); a.mov_i(1, 0); a.str_i(1, 0, 0)

    # Save BIOS LCDCON1 & init state
    a.ldr_lit(9, STATE_BASE)
    a.ldr_lit(0, LCD_BASE); a.ldr_i(1, 0, 0); a.str_i(1, 9, 0x00)
    a.mov_i(1, 0)
    a.str_i(1, 9, 0x14)         # cur_page = 0
    a.str_i(1, 9, 0x18)         # prev_btns = 0

    # Universal NLU/FLU/BLU/BLU+/MiSTer LCD init (runs with BIOS stack & mode)
    a.bl("init_lcd_universal")

    # Set deterministic 66.00 MHz via SWI 0x0D (MUST run in BIOS's launch mode/stack!)
    a.bl("set_66mhz")

    # Paint a quick 320x24 dark progress strip so live test checkpoints are visible
    a.mov_i(0, 0); a.mov_i(1, 108); a.ldr_lit(2, 320); a.mov_i(3, 24); a.ldr_lit(4, COL_BG)
    a.bl("fill_rect")

    # NOW (no more SWI calls!) switch cleanly to SVC/IRQ/ABT with private stacks
    # safely below 0x0C30_0000 (never touches BIOS L1 table at 0x0C7F_C000..FFFF!)
    a.msr_cpsr_c_imm(0xD2)      # IRQ mode
    a.ldr_lit(13, 0x0C2FD000)
    a.msr_cpsr_c_imm(0xD7)      # ABT mode
    a.ldr_lit(13, 0x0C2FC000)
    a.msr_cpsr_c_imm(0xD3)      # SVC mode
    a.ldr_lit(13, 0x0C2FF000)

    # Save post-SWI CP15 state (real GP32 BLU has C1=0xC000107F: iA=1,nF=1,I=1,C=1,A=1,M=1)
    a.ldr_lit(9, STATE_BASE)
    a.mrc_p15(0, 1, 1, 0, 0);  a.str_i(1, 9, 0x04)  # orig_c1
    a.mrc_p15(0, 1, 2, 0, 0);  a.str_i(1, 9, 0x08)  # orig_ttbr
    a.mrc_p15(0, 1, 3, 0, 0);  a.str_i(1, 9, 0x0C)  # orig_dacr
    a.mrc_p15(0, 1, 13, 0, 0); a.str_i(1, 9, 0x10)  # orig_fcse
    # Clear ONLY bit 1 (A=0: disable Alignment Faults so Test 03 tests ARMv4T
    # unaligned LDR rotation cleanly without aborting into BIOS!), preserving
    # iA/nF (bits 31:30), I, C, and M!
    a.ldr_i(1, 9, 0x04)
    a.bic_i(1, 1, 0x02)
    a.mcr_p15(0, 1, 1, 0, 0)
    a.nop(); a.nop()

    # -------------------------------------------------------------------------
    # Run All 16 Deterministic Tests -> Draw Active Page -> Interactive Loop
    # -------------------------------------------------------------------------
    a.label("run_and_show")
    a.bl("run_all_tests")

    a.label("redraw_page")
    a.ldr_lit(9, STATE_BASE)
    a.ldr_i(0, 9, 0x14)         # cur_page
    a.cmp_i(0, 0)
    a.b("show_p2", COND_NE)
    a.bl("draw_page1")
    a.b("ui_poll")

    a.label("show_p2")
    a.bl("draw_page2")

    # Interactive loop: on Page 2, run live LINECNT-synced TPAL raster bars each frame!
    a.label("ui_poll")
    a.ldr_lit(9, STATE_BASE)
    a.ldr_i(0, 9, 0x14)
    a.cmp_i(0, 1)
    a.b("p1_wait", COND_NE)

    # Page 2 live mid-frame TPAL raster split test (runs 1 frame per loop!)
    a.bl("do_tpal_raster_frame")
    a.b("chk_btns")

    a.label("p1_wait")
    # Small debounce wait on Page 1
    a.mov_i(0, 0x8000)
    a.label("p1_deb")
    a.sub_i(0, 0, 1, S=1)
    a.b("p1_deb", COND_NE)

    a.label("chk_btns")
    a.bl("read_buttons")
    a.ldr_lit(9, STATE_BASE)
    a.ldr_i(1, 9, 0x18)         # prev_btns
    a.str_i(0, 9, 0x18)
    a.dp_reg(DP_BIC, 2, 0, 1)   # rising edge

    # START + SELECT -> Watchdog reboot
    a.and_i(3, 0, 0xC0)
    a.cmp_i(3, 0xC0)
    a.b("do_reboot", COND_EQ)

    # Left/Right/L/R (0x0F) -> toggle Page 0 <-> Page 1 (and clear TPAL!)
    a.tst_i(2, 0x0F)
    a.b("chk_btn_a", COND_EQ)
    a.ldr_lit(0, LCD_BASE); a.mov_i(1, 0); a.str_i(1, 0, 0x50)  # TPAL=0
    a.ldr_i(3, 9, 0x14)
    a.dp_imm(DP_EOR, 3, 3, 1)
    a.str_i(3, 9, 0x14)
    a.b("redraw_page")

    a.label("chk_btn_a")
    # A/B (0x30) -> re-run entire test suite
    a.tst_i(2, 0x30)
    a.b("ui_poll", COND_EQ)
    a.ldr_lit(0, LCD_BASE); a.mov_i(1, 0); a.str_i(1, 0, 0x50)  # TPAL=0
    a.b("run_and_show")

    a.label("do_reboot")
    a.ldr_lit(0, WDT_BASE); a.mov_i(1, 4); a.str_i(1, 0, 0x08)
    a.mov_i(1, 0x21); a.str_i(1, 0, 0x00)
    a.label("do_reboot_wait")
    a.b("do_reboot_wait")

    a.emit_pool_with_thumb()

    # =========================================================================
    # Low-Level Utilities: mix_hash, set_66mhz, init_lcd_universal, read_buttons, t0_start
    # =========================================================================
    # mix_hash(r0=h, r1=v) -> r0 = ROR(h ^ v, 7) + 0x9E3779B9
    a.label("mix_hash")
    a.eor_r(0, 0, 1)
    a.mov_r(0, 0, SH_ROR, 7)
    a.ldr_lit(2, 0x9E3779B9)
    a.add_r(0, 0, 2)
    a.bx(14)

    # record_result(r0=idx, r1=got, r2=exp, r3=pass_flag)
    # Also paints a live 10x10 green/red checkpoint square at (16 + idx*18, 115)
    a.label("record_result")
    a.ldr_lit(12, STATE_BASE)
    a.add_r(12, 12, 0, SH_LSL, 2)
    a.str_i(1, 12, 0x40)        # got[idx]
    a.str_i(2, 12, 0x80)        # exp[idx]
    a.str_i(3, 12, 0xC0)        # pass[idx]
    a.stmfd(13, (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 4) | (1 << 14))
    a.cmp_i(3, 0)
    a.ldr_lit(4, COL_PASS, cond=COND_NE)
    a.ldr_lit(4, COL_FAIL, cond=COND_EQ)
    a.mov_i(1, 18); a.mul(2, 0, 1); a.add_i(0, 2, 16)
    a.mov_i(1, 115); a.mov_i(2, 10); a.mov_i(3, 10)
    a.bl("fill_rect")
    a.ldmfd(13, (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 4) | (1 << 15))

    # clean_inv_caches(): Authentic ARM920T TRM §2.3.7 8-segment x 64-way Clean+Inv D-Cache
    #   (ARM920T does NOT implement ARM926EJ-S MRC c7,c14,3 — must use MCR c7,c14,2!)
    a.label("clean_inv_caches")
    a.stmfd(13, (1 << 0) | (1 << 1) | (1 << 2))
    a.mov_i(1, 0)               # segment = 0..7 in bits [7:5]
    a.label("cic_seg")
    a.mov_i(2, 0)               # index = 0..63 in bits [31:26]
    a.label("cic_idx")
    a.orr_r(0, 1, 2)
    a.mcr_p15(0, 0, 7, 14, 2)   # MCR p15, 0, r0, c7, c14, 2 (Clean & Inv D-Cache line)
    a.add_i(2, 2, 0x04000000, S=1)  # index += (1 << 26); wraps to 0 after 64 ways!
    a.b("cic_idx", COND_NE)
    a.add_i(1, 1, 0x20)         # segment += (1 << 5)
    a.cmp_i(1, 0x100)           # 8 segments (8 << 5 = 0x100)
    a.b("cic_seg", COND_NE)
    a.mov_i(0, 0)
    a.mcr_p15(0, 0, 7, 10, 4)   # Drain Write Buffer
    a.mcr_p15(0, 0, 7, 5, 0)    # Invalidate I-Cache
    a.ldmfd(13, (1 << 0) | (1 << 1) | (1 << 2))
    a.bx(14)

    a.label("set_66mhz")
    a.stmfd(13, (1 << 4) | (1 << 14))
    a.ldr_lit(0, 66000000)
    a.ldr_lit(1, 0x0003A012)    # 66.000 MHz
    a.mov_i(2, 1)               # 1:1:2 (66/66/33)
    a.stmfd(13, (1 << 0) | (1 << 1) | (1 << 2))
    a.mov_r(0, 13)
    a.swi(0x0D)
    a.add_i(13, 13, 12)
    # Set CLKVAL=5 (5.5 MHz ~60Hz for both BLU & BLU+)
    a.ldr_lit(0, LCD_BASE)
    a.ldr_i(1, 0, 0x00)
    a.ldr_lit(2, 0x0003FF00)
    a.dp_reg(DP_BIC, 1, 1, 2)
    a.orr_i(1, 1, 5 << 8)
    a.str_i(1, 0, 0x00)
    a.mov_i(0, 0x4000)
    a.label("s66_wait")
    a.sub_i(0, 0, 1, S=1)
    a.b("s66_wait", COND_NE)
    a.ldmfd(13, (1 << 4) | (1 << 15))

    a.label("init_lcd_universal")
    a.ldr_lit(0, LCD_BASE)
    a.ldr_i(1, 0, 0x00)
    a.tst_i(1, 1)
    a.b("lcd_bios_ok", COND_NE)
    a.ldr_lit(2, 0x014FC081); a.str_i(2, 0, 0x04)
    a.ldr_lit(2, 0x0030EF0E); a.str_i(2, 0, 0x08)
    a.mov_i(2, 13);           a.str_i(2, 0, 0x0C)
    a.ldr_lit(2, 0x00000309); a.str_i(2, 0, 0x10)
    a.ldr_lit(1, 0x00000579)
    a.b("lcd_saddr")
    a.label("lcd_bios_ok")
    a.ldr_i(2, 0, 0x10)
    a.bic_i(2, 2, 0x02)
    a.bic_i(2, 2, 0x0800)
    a.orr_i(2, 2, 0x01)
    a.str_i(2, 0, 0x10)
    a.bic_i(1, 1, 0x1F)
    a.orr_i(1, 1, 0x19)
    a.label("lcd_saddr")
    a.ldr_lit(2, (FB_ADDR >> 1) & 0x3FFFFFFF); a.str_i(2, 0, 0x14)
    a.ldr_lit(2, ((FB_ADDR + 320 * 240 * 2) >> 1) & 0x1FFFFF); a.str_i(2, 0, 0x18)
    a.mov_i(2, 240); a.str_i(2, 0, 0x1C)
    a.mov_i(2, 0);   a.str_i(2, 0, 0x50)
    a.str_i(1, 0, 0x00)
    a.bx(14)

    a.label("read_buttons")
    a.ldr_lit(3, GPIO_BASE)
    a.ldr_i(1, 3, 0x0C); a.ldr_i(2, 3, 0x30)
    a.mov_i(0, 0)
    a.tst_i(1, 0x0100); a.orr_i(0, 0, 0x01, cond=COND_EQ)
    a.tst_i(1, 0x0400); a.orr_i(0, 0, 0x02, cond=COND_EQ)
    a.tst_i(1, 0x1000); a.orr_i(0, 0, 0x04, cond=COND_EQ)
    a.tst_i(1, 0x8000); a.orr_i(0, 0, 0x08, cond=COND_EQ)
    a.tst_i(1, 0x4000); a.orr_i(0, 0, 0x10, cond=COND_EQ)
    a.tst_i(1, 0x2000); a.orr_i(0, 0, 0x20, cond=COND_EQ)
    a.tst_i(2, 0x0040); a.orr_i(0, 0, 0x40, cond=COND_EQ)
    a.tst_i(2, 0x0080); a.orr_i(0, 0, 0x80, cond=COND_EQ)
    a.bx(14)

    a.label("t0_start")
    a.ldr_lit(1, TMR_BASE)
    a.str_i(0, 1, 0x00)         # TCFG0 = r0
    a.mov_i(2, 0); a.str_i(2, 1, 0x04)  # TCFG1 = 0
    a.ldr_lit(2, 0xFFFF); a.str_i(2, 1, 0x0C)
    a.mov_i(2, 0x02); a.str_i(2, 1, 0x08)
    a.mov_i(2, 0x01); a.str_i(2, 1, 0x08)
    a.bx(14)

    a.emit_pool_with_thumb()

    # =========================================================================
    # Run All 16 Deterministic Hardware Accuracy Tests
    # =========================================================================
    a.label("run_all_tests")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 14))

    # -------------------------------------------------------------------------
    # TEST 01: SHIFT_EDGE — ARMv4T Barrel Shifter Corner Cases
    # -------------------------------------------------------------------------
    a.ldr_lit(4, 0x811C9DC5)    # r4 = running hash

    def mix_res_c():
        # Mix r1 (result), then C flag (0 or 1) into r4
        a.mov_i(5, 0)
        a.mov_i(5, 1, cond=COND_CS)
        a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
        a.mov_r(0, 4); a.mov_r(1, 5); a.bl("mix_hash"); a.mov_r(4, 0)

    # 1) LSR #32 (enc 0) on 0x80000001
    a.ldr_lit(6, 0x80000001)
    a.mov_r(1, 6, SH_LSR, 0, S=1); mix_res_c()
    # 2) ASR #32 (enc 0) on 0x80000001
    a.mov_r(1, 6, SH_ASR, 0, S=1); mix_res_c()
    # 3) RRX (ROR #0) with C=1 on 0x00000003
    a.mov_i(6, 3); a.cmp_i(6, 1)  # sets C=1
    a.mov_r(1, 6, SH_ROR, 0, S=1); mix_res_c()
    # 4) LSL r7 (32) on 1
    a.mov_i(6, 1); a.mov_i(7, 32)
    a.dp_rs(DP_MOV, 1, 0, 6, 7, SH_LSL, S=1); mix_res_c()
    # 5) LSL r7 (33) on 0xFFFFFFFF
    a.mvn_i(6, 0); a.mov_i(7, 33)
    a.dp_rs(DP_MOV, 1, 0, 6, 7, SH_LSL, S=1); mix_res_c()
    # 6) ROR r7 (32) on 0x80000005
    a.ldr_lit(6, 0x80000005); a.mov_i(7, 32)
    a.dp_rs(DP_MOV, 1, 0, 6, 7, SH_ROR, S=1); mix_res_c()
    # 7) LSL r7 (0) with C=1 on 0x12345678
    a.ldr_lit(6, 0x12345678); a.mov_i(7, 0); a.cmp_i(6, 1)  # sets C=1
    a.dp_rs(DP_MOV, 1, 0, 6, 7, SH_LSL, S=1); mix_res_c()

    a.mov_i(0, 0); a.mov_r(1, 4); a.ldr_lit(2, exp["h1"])
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 02: PC_OFFSETS — ARM920T PC+8/PC+12 & LDM Base-in-Rlist
    # -------------------------------------------------------------------------
    a.ldr_lit(4, 0x811C9DC5)
    # 1) ADD r1, pc, #0
    a.label("t02_add")
    a.add_i(1, 15, 0)
    a.ldr_lit(6, "t02_add"); a.sub_r(1, 1, 6)
    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    # 2) STR pc, [sp, #-4]!
    a.label("t02_str")
    a.str_i(15, 13, -4, P=1, W=1)
    a.ldr_i(1, 13, 4, P=0)
    a.ldr_lit(6, "t02_str"); a.sub_r(1, 1, 6)
    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    # 3) STMFD sp!, {pc}
    a.label("t02_stm")
    a.stmfd(13, (1 << 15))
    a.ldmfd(13, (1 << 1))
    a.ldr_lit(6, "t02_stm"); a.sub_r(1, 1, 6)
    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    # 4) LDMIA r6!, {r6, r7} (writeback suppressed when Rn in rlist!)
    a.ldr_lit(6, DMA_SRC)
    a.ldr_lit(1, 0xCAFEBABE); a.str_i(1, 6, 0)
    a.ldr_lit(1, 0x11223344); a.str_i(1, 6, 4)
    a.ldmia(6, (1 << 6) | (1 << 7), W=1)
    a.mov_r(0, 4); a.mov_r(1, 6); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 7); a.bl("mix_hash"); a.mov_r(4, 0)

    a.mov_i(0, 1); a.mov_r(1, 4); a.ldr_lit(2, exp["h2"])
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 03: UNALIGN_LD — Unaligned LDR Rotate, LDRSB/SH, SWP/SWPB
    # -------------------------------------------------------------------------
    a.ldr_lit(4, 0x811C9DC5)
    a.ldr_lit(6, DMA_SRC)
    a.ldr_lit(1, 0x11223344); a.str_i(1, 6, 0)
    a.ldr_lit(1, 0x80010085); a.str_i(1, 6, 4)
    for off in (1, 2, 3):
        a.ldr_i(1, 6, off)
        a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldrsb_i(1, 6, 4); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldrsh_i(1, 6, 6); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_lit(7, 0xAABBCCDD)
    a.swp(1, 7, 6, B=0); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_i(1, 6, 0);    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.add_i(8, 6, 1); a.mov_i(7, 0x77)
    a.swp(1, 7, 8, B=1); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_i(1, 6, 0);    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)

    a.mov_i(0, 2); a.mov_r(1, 4); a.ldr_lit(2, exp["h3"])
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 04: MUL_64BIT — UMULLS/SMULLS/UMLALS/MLAS + N/Z Flags
    # -------------------------------------------------------------------------
    a.ldr_lit(4, 0x811C9DC5)

    def mix_nz():
        a.mov_i(1, 0)
        a.orr_i(1, 1, 1, cond=COND_EQ)  # Z -> bit 0
        a.orr_i(1, 1, 2, cond=COND_MI)  # N -> bit 1
        a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)

    # 1) UMULLS 0x80000003 * 4
    a.ldr_lit(6, 0x80000003); a.mov_i(7, 4)
    a.mull(9, 8, 6, 7, signed=0, accum=0, S=1)
    a.mov_i(5, 0); a.orr_i(5, 5, 1, cond=COND_EQ); a.orr_i(5, 5, 2, cond=COND_MI)
    a.mov_r(0, 4); a.mov_r(1, 8); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 9); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 5); a.bl("mix_hash"); a.mov_r(4, 0)

    # 2) SMULLS (-3) * (-5)
    a.mvn_i(6, 2); a.mvn_i(7, 4)
    a.mull(9, 8, 6, 7, signed=1, accum=0, S=1)
    a.mov_i(5, 0); a.orr_i(5, 5, 1, cond=COND_EQ); a.orr_i(5, 5, 2, cond=COND_MI)
    a.mov_r(0, 4); a.mov_r(1, 8); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 9); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 5); a.bl("mix_hash"); a.mov_r(4, 0)

    # 3) SMULLS (-3) * (+5)
    a.mvn_i(6, 2); a.mov_i(7, 5)
    a.mull(9, 8, 6, 7, signed=1, accum=0, S=1)
    a.mov_i(5, 0); a.orr_i(5, 5, 1, cond=COND_EQ); a.orr_i(5, 5, 2, cond=COND_MI)
    a.mov_r(0, 4); a.mov_r(1, 8); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 9); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 5); a.bl("mix_hash"); a.mov_r(4, 0)

    # 4) UMLALS acc=0x1_FFFFFFFF + 2*3
    a.mvn_i(8, 0); a.mov_i(9, 1); a.mov_i(6, 2); a.mov_i(7, 3)
    a.mull(9, 8, 6, 7, signed=0, accum=1, S=0)
    a.mov_r(0, 4); a.mov_r(1, 8); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 9); a.bl("mix_hash"); a.mov_r(4, 0)

    # 5) MLAS 7*9 + (-63) == 0 (Z=1)
    a.mov_i(6, 7); a.mov_i(7, 9); a.mvn_i(8, 62)
    a.mla(9, 6, 7, 8, S=1)
    a.mov_i(5, 0); a.orr_i(5, 5, 1, cond=COND_EQ); a.orr_i(5, 5, 2, cond=COND_MI)
    a.mov_r(0, 4); a.mov_r(1, 9); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 5); a.bl("mix_hash"); a.mov_r(4, 0)

    a.mov_i(0, 3); a.mov_r(1, 4); a.ldr_lit(2, exp["h4"])
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 05: THUMB_ISA — Thumb-16 PC-rel Align, BL, NEG, ASR, PUSH/POP
    # -------------------------------------------------------------------------
    a.lit_thumb_label(3, "t05_thumb_fn")
    a.mov_r(14, 15)
    a.bx(3)
    a.mov_r(1, 0); a.mov_i(0, 4); a.ldr_lit(2, exp["v5"])
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 06: MODE_BANK — Banked R13/R14/R8..R12 Across SVC/IRQ/FIQ/ABT
    # -------------------------------------------------------------------------
    a.ldr_lit(8, 0x55558888)    # SVC R8
    a.msr_cpsr_c_imm(0xD2); a.ldr_lit(14, 0x1111AAAA)          # IRQ LR
    a.msr_cpsr_c_imm(0xD1); a.ldr_lit(8, 0xF1000008); a.ldr_lit(14, 0xF1000014)  # FIQ R8, LR
    a.msr_cpsr_c_imm(0xD7); a.ldr_lit(14, 0xAB000014)          # ABT LR
    a.msr_cpsr_c_imm(0xD3)      # Back to SVC!

    a.ldr_lit(4, 0x811C9DC5)
    a.mov_r(0, 4); a.mov_r(1, 8); a.bl("mix_hash"); a.mov_r(4, 0)  # SVC R8 untouched!
    a.msr_cpsr_c_imm(0xD2); a.mov_r(5, 14)
    a.msr_cpsr_c_imm(0xD1); a.mov_r(6, 8); a.mov_r(7, 14)
    a.msr_cpsr_c_imm(0xD7); a.mov_r(9, 14)
    a.msr_cpsr_c_imm(0xD3)
    for reg in (5, 6, 7, 9):
        a.mov_r(0, 4); a.mov_r(1, reg); a.bl("mix_hash"); a.mov_r(4, 0)

    a.mov_i(0, 5); a.mov_r(1, 4); a.ldr_lit(2, exp["h6"])
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 07: TMR_LOCK — Timer0 (/2) vs Timer1 (/8) 4:1 Lockstep + SRCPND[10]
    # -------------------------------------------------------------------------
    a.ldr_lit(6, TMR_BASE)
    a.ldr_lit(7, INTC_BASE)
    a.mov_i(0, 0); a.str_i(0, 6, 0x00)       # TCFG0 = 0
    a.mov_i(0, 0x20); a.str_i(0, 6, 0x04)    # TCFG1: MUX0=/2 (0), MUX1=/8 (2 << 4)
    a.ldr_lit(0, 4000); a.str_i(0, 6, 0x0C)  # TCNTB0 = 4000
    a.ldr_lit(0, 4000); a.str_i(0, 6, 0x18)  # TCNTB1 = 4000
    a.mov_i(0, 0x0400); a.str_i(0, 7, 0x00)  # Clear SRCPND[10]
    a.str_i(0, 7, 0x10)                      # Clear INTPND[10]
    a.ldr_lit(0, 0x00000202); a.str_i(0, 6, 0x08)  # Manual update T0 & T1
    a.ldr_lit(0, 0x00000109); a.str_i(0, 6, 0x08)  # Start T0 (auto=1) + T1 (one-shot)
    # Wait until T0 wraps once (SRCPND[10] == 1) with timeout
    a.ldr_lit(5, 0x40000)
    a.label("t07_wait")
    a.ldr_i(0, 7, 0x00)
    a.tst_i(0, 0x0400)
    a.b("t07_wrapped", COND_NE)
    a.sub_i(5, 5, 1, S=1)
    a.b("t07_wait", COND_NE)
    a.label("t07_wrapped")
    a.ldr_i(4, 6, 0x20)         # r4 = TCNTO1 (should be ~3000 -> elapsed ~1000!)
    a.mov_i(0, 0); a.str_i(0, 6, 0x08)       # Stop T0 & T1
    a.mov_i(0, 0x0400); a.str_i(0, 7, 0x00); a.str_i(0, 7, 0x10)
    # Elapsed T1 = 4000 - r4; must be in [980, 1020] AND timeout != 0!
    a.ldr_lit(1, 4000); a.sub_r(1, 1, 4)
    a.mov_i(3, 0)
    a.cmp_i(5, 0); a.b("t07_rec", COND_EQ)
    a.ldr_lit(2, 980);  a.cmp_r(1, 2); a.b("t07_rec", COND_CC)
    a.ldr_lit(2, 1020); a.cmp_r(1, 2); a.b("t07_rec", COND_HI)
    a.mov_i(3, 1)
    a.label("t07_rec")
    a.mov_i(0, 6); a.ldr_lit(2, 1000)
    a.bl("record_result")

    a.b("after_t07_pool")
    a.emit_pool_with_thumb()
    a.label("after_t07_pool")

    # (Note: TEST 09 IRAM_EXEC is executed inside run_mmu_and_wfi_suite where
    #  0x4000_0000 is explicitly mapped — real GP32 BIOS MMU does not map 0x4000_0000!)

    # -------------------------------------------------------------------------
    # TEST 10: SMC_CACHE — Self-Modifying Code + ARM920T Cache Coherence
    # -------------------------------------------------------------------------
    a.ldr_lit(6, SMC_CODE)
    # Write v1: MOV r0, #0x11; BX lr
    a.ldr_lit(1, 0xE3A00011); a.str_i(1, 6, 0)
    a.ldr_lit(1, 0xE12FFF1E); a.str_i(1, 6, 4)
    a.bl("clean_inv_caches")
    a.mov_r(14, 15); a.bx(6)
    a.mov_r(4, 0)               # r4 = 0x11
    # Overwrite SAME address with v2: MOV r0, #0x22; BX lr
    a.ldr_lit(1, 0xE3A00022); a.str_i(1, 6, 0)
    a.bl("clean_inv_caches")
    a.mov_r(14, 15); a.bx(6)
    a.orr_r(1, 0, 4, SH_LSL, 8) # expected 0x00001122
    a.mov_i(0, 9); a.ldr_lit(2, 0x00001122)
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 11: DMA0_COPY — S3C2400X DMA0 1KB Whole-Service Mem-to-Mem + Timing
    # -------------------------------------------------------------------------
    a.ldr_lit(6, DMA_SRC); a.ldr_lit(7, DMA_DST)
    a.ldr_lit(1, 0xA0000001); a.ldr_lit(2, 0x01010101); a.mov_i(5, 256)
    a.mov_i(3, 0)
    a.label("t11_fill")
    a.str_i(1, 6, 4, P=0)
    a.str_i(3, 7, 4, P=0)
    a.add_r(1, 1, 2)
    a.sub_i(5, 5, 1, S=1)
    a.b("t11_fill", COND_NE)
    # Clean D-Cache so real GP32 write-back commits DMA_SRC to SDRAM!
    a.bl("clean_inv_caches")

    # Configure DMA0 (0x1460_0000): Whole-Service, SW trigger, 32-bit, TC=256
    a.ldr_lit(8, DMA0_BASE)
    a.ldr_lit(0, DMA_SRC); a.str_i(0, 8, 0x00)
    a.ldr_lit(0, DMA_DST); a.str_i(0, 8, 0x04)
    a.ldr_lit(0, 0x04600100); a.str_i(0, 8, 0x08)  # SERVMODE=1, RELOAD=1, DSZ=10, TC=256
    a.mov_i(0, 0); a.bl("t0_start")
    a.ldr_lit(9, TMR_BASE)
    a.ldr_i(10, 9, 0x14)        # t_start
    a.mov_i(0, 3); a.str_i(0, 8, 0x18)             # DMASKTRIG = ON_OFF | SW_TRIG
    a.ldr_lit(5, 0x40000)
    a.label("t11_wait")
    a.ldr_i(0, 8, 0x0C)         # DSTAT0
    a.ldr_lit(1, 0x000FFFFF)
    a.dp_reg(DP_TST, 0, 0, 1, S=1)
    a.b("t11_done", COND_EQ)
    a.sub_i(5, 5, 1, S=1)
    a.b("t11_wait", COND_NE)
    a.label("t11_done")
    a.ldr_i(11, 9, 0x14)        # t_end
    a.sub_r(10, 10, 11); a.ldr_lit(0, 0xFFFF); a.dp_reg(DP_AND, 10, 10, 0)
    a.ldr_lit(0, STATE_BASE); a.str_i(10, 0, 0x34) # save dma_tks
    # Invalidate D-Cache so real GP32 reads DMA-written SDRAM!
    a.bl("clean_inv_caches")
    # Hash DMA_DST[0..255]
    a.ldr_lit(4, 0x811C9DC5); a.ldr_lit(6, DMA_DST); a.mov_i(5, 256)
    a.label("t11_hash")
    a.ldr_i(1, 6, 4, P=0)
    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.sub_i(5, 5, 1, S=1)
    a.b("t11_hash", COND_NE)
    a.mov_i(0, 10); a.mov_r(1, 4); a.ldr_lit(2, exp["h11"])
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TESTS 08, 12, 13, 14: Isolated ARM920T MMU + High-Vector 0xFFFF_0000 Suite!
    #   (Saves & restores original BIOS TTBR/DACR/FCSE/c1 cleanly!)
    # -------------------------------------------------------------------------
    a.bl("run_mmu_and_wfi_suite")

    # -------------------------------------------------------------------------
    # TEST 15: LCD_LINE — LINECNT Monotonic Downward Scan + 100-Scanline Ticks
    # -------------------------------------------------------------------------
    a.ldr_lit(6, LCD_BASE)
    a.ldr_lit(9, TMR_BASE)
    a.mov_i(4, 0)               # max_line observed
    a.mov_i(5, 0)               # saw_zero flag
    a.mov_i(7, 0)               # non-monotonic errors
    a.ldr_lit(8, 0x00180000)    # timeout
    # Wait for LINECNT == 0 first
    a.label("t15_w0")
    a.ldr_i(0, 6, 0); a.mov_r(0, 0, SH_LSR, 18)
    a.cmp_i(0, 0); a.b("t15_w1", COND_EQ)
    a.sub_i(8, 8, 1, S=1); a.b("t15_w0", COND_NE)
    a.b("t15_fail")
    a.label("t15_w1")
    a.mov_i(5, 1)               # saw_zero = 1
    # Wait for LINECNT > 250 (start of active frame)
    a.label("t15_w2")
    a.ldr_i(0, 6, 0); a.mov_r(0, 0, SH_LSR, 18)
    a.cmp_i(0, 250); a.b("t15_scan", COND_HI)
    a.sub_i(8, 8, 1, S=1); a.b("t15_w2", COND_NE)
    a.b("t15_fail")
    a.label("t15_scan")
    a.mov_r(4, 0)               # r4 = prev_line (>250)
    a.mov_i(10, 0)              # t_250
    a.mov_i(11, 0)              # t_150
    a.mov_i(0, 9); a.bl("t0_start")  # T0 presc=9 (1.65 MHz -> 100 lines ~8600 tks!)
    a.label("t15_lp")
    a.ldr_i(0, 6, 0); a.mov_r(0, 0, SH_LSR, 18)
    a.cmp_i(0, 0); a.b("t15_done", COND_EQ)
    # Check monotonic: cur <= prev
    a.cmp_r(0, 4)
    a.add_i(7, 7, 1, cond=COND_HI)
    a.mov_r(4, 0)
    # Capture t_250 first time line <= 250
    a.cmp_i(10, 0); a.b("t15_c150", COND_NE)
    a.cmp_i(0, 250); a.ldr_i(10, 9, 0x14, cond=COND_LS)
    a.label("t15_c150")
    a.cmp_i(11, 0); a.b("t15_next", COND_NE)
    a.cmp_i(0, 150); a.ldr_i(11, 9, 0x14, cond=COND_LS)
    a.label("t15_next")
    a.sub_i(8, 8, 1, S=1); a.b("t15_lp", COND_NE)
    a.b("t15_fail")

    a.label("t15_done")
    a.sub_r(1, 10, 11); a.ldr_lit(0, 0xFFFF); a.dp_reg(DP_AND, 1, 1, 0)
    a.ldr_lit(0, STATE_BASE); a.str_i(1, 0, 0x38)  # save ln100_tks
    # PASS if saw_zero==1, non_mono==0, and 100-line ticks in [2000, 30000]
    a.mov_i(3, 0)
    a.cmp_i(7, 0); a.b("t15_rec", COND_NE)
    a.ldr_lit(2, 2000);  a.cmp_r(1, 2); a.b("t15_rec", COND_CC)
    a.ldr_lit(2, 30000); a.cmp_r(1, 2); a.b("t15_rec", COND_HI)
    a.mov_i(3, 1)
    a.b("t15_rec")

    a.label("t15_fail")
    a.mov_i(1, 0); a.mov_i(3, 0)
    a.label("t15_rec")
    a.mov_i(0, 14); a.ldr_lit(2, 8600)
    a.bl("record_result")

    # -------------------------------------------------------------------------
    # TEST 16: PIPE_RACE — Timing-Sensitive ARM920T Pipeline Ratio Check!
    #   Measures exact ratios at 66 MHz:
    #     shf_pct  = SHF_IMM * 100 / ALU_DEP  (real ARM920T ~100%, FPGA ~148%)
    #     ldu_pct  = LDR_USE * 100 / LDR_IND  (real ARM920T ~130-165%, FPGA ~155%)
    #     mul_pct  = MUL_8B  * 100 / MUL_32B  (real ARM920T ~50-65%, FPGA ~100%)
    #     strd_pct = DC_STRD * 100 / DC_SEQ   (exposes 32B vs 16B cache line!)
    #   Packs {shf_pct[7:0], ldu_pct[7:0], mul_pct[7:0], strd_pct[7:0]} as GOT!
    #   Passes strict ARM920T check ONLY when shf_pct<=110 AND mul_pct<=75!
    # -------------------------------------------------------------------------
    a.bl("run_pipe_ratios")

    # -------------------------------------------------------------------------
    # Compute Pass Count & Master Combined Hash over got[0..14] (exact arch tests)
    # -------------------------------------------------------------------------
    a.ldr_lit(10, STATE_BASE)
    a.ldr_lit(4, 0x811C9DC5)
    a.mov_i(5, 0)               # pass_cnt
    a.mov_i(6, 0)               # i = 0..15
    a.label("sum_lp")
    a.add_r(7, 10, 6, SH_LSL, 2)
    a.ldr_i(1, 7, 0x40)         # got[i]
    a.ldr_i(2, 7, 0xC0)         # pass[i]
    a.add_r(5, 5, 2)
    a.cmp_i(6, 14)              # hash architectural tests 0..13 into Master CRC (deterministic!)
    a.b("sum_skip_h", COND_CS)
    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.label("sum_skip_h")
    a.add_i(6, 6, 1)
    a.cmp_i(6, 16)
    a.b("sum_lp", COND_NE)
    a.str_i(5, 10, 0x1C)        # pass_cnt
    a.str_i(4, 10, 0x20)        # master_crc

    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 15))
    a.emit_pool_with_thumb()

    # =========================================================================
    # Thumb-16 Test Subroutine (Test 05: PC-rel align, BL, NEG, ASR, PUSH/POP)
    # =========================================================================
    a.align(4)
    a.label("t05_thumb_fn")
    a.w16(0xB510)               # +00: PUSH {r4, lr}
    # Place LDR r0, [pc, #imm] at +02 (halfword-aligned, NOT word-aligned!)
    # PC reads as (+02 + 4) & ~3 = +04 -> imm8 = 4 -> target = +04 + 16 = +0x14!
    a.w16(0x4804)               # +02: LDR r0, [pc, #16] -> +0x14 (0x13572468)
    a.w16(0x2105)               # +04: MOV r1, #5
    a.w16(0x4249)               # +06: NEG r1, r1          -> 0xFFFFFFFB
    a.w16(0x2201)               # +08: MOV r2, #1
    a.w16(0x07D2)               # +0A: LSL r2, r2, #31     -> 0x80000000
    a.w16(0x17D2)               # +0C: ASR r2, r2, #31     -> 0xFFFFFFFF
    # BL t05_thumb_sub (at +0x18: pc=+0E+4=+12, diff=+06 -> +3 halfwords -> F000 F803)
    a.w16(0xF000)               # +0E: BL high
    a.w16(0xF803)               # +10: BL low (+0x18)
    a.w16(0xBD10)               # +12: POP {r4, pc} (returns to ARM caller via BX on ARMv5, wait — ARMv4T!)
    # WAIT: On ARMv4T, Thumb POP {pc} does NOT switch back to ARM! Must POP {r4}; POP {r3}; BX r3!
    # Let's patch +12 cleanly right below — rewrite exact Thumb sequence!
    # Rewind 20 bytes and emit exact ARMv4T-compliant Thumb sequence:
    del a.buf[-20:]
    a.w16(0xB500)               # +00: PUSH {lr}
    a.w16(0x4805)               # +02: LDR r0, [pc, #20] -> (+04 + 20 = +0x18)
    a.w16(0x2105)               # +04: MOV r1, #5
    a.w16(0x4249)               # +06: NEG r1, r1          -> 0xFFFFFFFB
    a.w16(0x2201)               # +08: MOV r2, #1
    a.w16(0x07D2)               # +0A: LSL r2, r2, #31     -> 0x80000000
    a.w16(0x17D2)               # +0C: ASR r2, r2, #31     -> 0xFFFFFFFF
    a.w16(0xF000)               # +0E: BL high -> target +0x1C (pc=+12, diff=+0x0A -> +5 halfwords)
    a.w16(0xF805)               # +10: BL low (+0x1C)
    a.w16(0xBC08)               # +12: POP {r3}
    a.w16(0x4718)               # +14: BX r3 (ARMv4T safe Thumb->ARM return!)
    a.w16(0x46C0)               # +16: NOP (align to +0x18)
    a.w32(0x13572468)           # +18: literal pool word
    # +1C: t05_thumb_sub: r0 += 0x100; r0 = (r0 ^ r1) + r2; BX lr
    a.w16(0x2380)               # +1C: MOV r3, #0x80
    a.w16(0x005B)               # +1E: LSL r3, r3, #1      -> 0x100
    a.w16(0x18C0)               # +20: ADD r0, r0, r3      -> 0x13572568
    a.w16(0x4048)               # +22: EOR r0, r1
    a.w16(0x1880)               # +24: ADD r0, r0, r2
    a.w16(0x4770)               # +26: BX lr
    a.align(4)

    # =========================================================================
    # Isolated ARM920T MMU + High-Vector 0xFFFF_0000 + WFI/IRQ10 Test Suite
    #   Runs Tests 08 (WFI_IRQ10), 12 (MMU_TRANS), 13 (MMU_DABT), 14 (MMU_PABT)
    # =========================================================================
    a.label("run_mmu_and_wfi_suite")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 14))

    # 1. Clear L1 (16 KB) & L2 tables (3 KB) & mailbox
    a.ldr_lit(0, PT_L1_BASE); a.mov_i(1, 0); a.mov_i(2, 0x1000)  # 4096 words
    a.label("m_clr_l1"); a.str_i(1, 0, 4, P=0); a.sub_i(2, 2, 1, S=1); a.b("m_clr_l1", COND_NE)
    a.ldr_lit(0, PT_L2_900);  a.mov_i(2, 0x0400)                 # 4 KB (covers L2_900/FFF/020)
    a.label("m_clr_l2"); a.str_i(1, 0, 4, P=0); a.sub_i(2, 2, 1, S=1); a.b("m_clr_l2", COND_NE)
    a.ldr_lit(0, MMU_MB);     a.mov_i(2, 32)
    a.label("m_clr_mb"); a.str_i(1, 0, 4, P=0); a.sub_i(2, 2, 1, S=1); a.b("m_clr_mb", COND_NE)

    # 2. Populate Identity-Mapped 1 MB Sections (ARM920T SBO bit 4 = 1):
    #    0x000 (BIOS), 0x0C0..0x0C7 (8 MB SDRAM, C=1,B=1), 0x140..0x15F (SFRs, C=0,B=0), 0x400 (IRAM, C=0,B=0)
    a.ldr_lit(6, PT_L1_BASE)
    a.ldr_lit(0, 0x00000C1E); a.str_i(0, 6, 0x000 * 4)
    # 0x0C0..0x0C6: SDRAM (C=1,B=1); 0x0C7: Framebuffer region (C=0,B=0 NCNB like GP32 BIOS!)
    a.mov_i(2, 0x0C0)
    a.label("m_id_ram")
    a.mov_r(0, 2, SH_LSL, 20); a.ldr_lit(1, 0x00000C1E); a.orr_r(0, 0, 1)
    a.add_r(3, 6, 2, SH_LSL, 2); a.str_i(0, 3, 0)
    a.add_i(2, 2, 1); a.cmp_i(2, 0x0C7); a.b("m_id_ram", COND_NE)
    a.ldr_lit(0, 0x0C700C12); a.ldr_lit(3, PT_L1_BASE + 0x0C7 * 4); a.str_i(0, 3, 0)
    # 0x140..0x15F: SFRs (C=0, B=0)
    a.mov_i(2, 0x140)
    a.label("m_id_sfr")
    a.mov_r(0, 2, SH_LSL, 20); a.ldr_lit(1, 0x00000C12); a.orr_r(0, 0, 1)
    a.add_r(3, 6, 2, SH_LSL, 2); a.str_i(0, 3, 0)
    a.add_i(2, 2, 1); a.cmp_i(2, 0x160); a.b("m_id_sfr", COND_NE)
    # 0x400: IRAM
    a.ldr_lit(0, 0x40000C12); a.ldr_lit(3, PT_L1_BASE + 0x400 * 4); a.str_i(0, 3, 0)

    # 3. Special Test Virtual Mappings:
    #    L1[0x800] -> PA MMU_SEC_A (0x0C40_0000), Dom0, AP=11, C=1, B=1
    a.ldr_lit(0, MMU_SEC_A | 0xC1E); a.ldr_lit(3, PT_L1_BASE + 0x800 * 4); a.str_i(0, 3, 0)
    #    L1[0xD00] -> PA MMU_SEC_A, Domain 1 (No Access! 0xC3E)
    a.ldr_lit(0, MMU_SEC_A | 0xC3E); a.ldr_lit(3, PT_L1_BASE + 0xD00 * 4); a.str_i(0, 3, 0)
    #    L1[0x900] -> Coarse L2 PT_L2_900
    a.ldr_lit(0, PT_L2_900 | 0x011); a.ldr_lit(3, PT_L1_BASE + 0x900 * 4); a.str_i(0, 3, 0)
    a.ldr_lit(0, MMU_PG_NC | 0xFF2); a.ldr_lit(3, PT_L2_900 + 2 * 4);      a.str_i(0, 3, 0)  # VA 0x9000_2000 C=0
    a.ldr_lit(0, MMU_PG_RO | 0x00E); a.ldr_lit(3, PT_L2_900 + 4 * 4);      a.str_i(0, 3, 0)  # VA 0x9000_4000 AP=00 (Priv RO w/ S=1)
    #    L1[0x020] -> Coarse L2 PT_L2_020 (FCSE PID=1: VA 0x0000_0100 -> MVA 0x0200_0100 -> PA MMU_PG_FC)
    a.ldr_lit(0, PT_L2_020 | 0x011); a.ldr_lit(3, PT_L1_BASE + 0x020 * 4); a.str_i(0, 3, 0)
    a.ldr_lit(0, MMU_PG_FC | 0xFFE); a.ldr_lit(3, PT_L2_020 + 0 * 4);      a.str_i(0, 3, 0)
    #    L1[0xFFF] -> Coarse L2 PT_L2_FFF -> L2[0xF0] = HVEC_PA (VA 0xFFFF_0000 High Vectors!)
    a.ldr_lit(0, PT_L2_FFF | 0x011); a.ldr_lit(3, PT_L1_BASE + 0xFFF * 4); a.str_i(0, 3, 0)
    a.ldr_lit(0, HVEC_PA   | 0xFFE); a.ldr_lit(3, PT_L2_FFF + 0xF0 * 4);   a.str_i(0, 3, 0)

    # Seed physical targets
    a.ldr_lit(0, MMU_SEC_A); a.ldr_lit(1, 0x1111AAAA); a.str_i(1, 0, 0)
    a.ldr_lit(0, MMU_SEC_B); a.ldr_lit(1, 0x2222BBBB); a.str_i(1, 0, 0)
    a.ldr_lit(0, MMU_PG_NC); a.ldr_lit(1, 0x55667788); a.str_i(1, 0, 0)
    a.ldr_lit(0, MMU_PG_RO); a.ldr_lit(1, 0x44332211); a.str_i(1, 0, 0)
    a.ldr_lit(0, MMU_PG_FC); a.ldr_lit(1, 0xFC5EBEEF); a.str_i(1, 0, 0x100)

    # 4. Copy High-Vector Exception Stubs into HVEC_PA (mapped at 0xFFFF_0000!)
    a.ldr_lit(0, "hvec_code_start")
    a.ldr_lit(1, "hvec_code_end")
    a.ldr_lit(2, HVEC_PA)
    a.label("m_cp_hv")
    a.ldr_i(3, 0, 4, P=0); a.str_i(3, 2, 4, P=0)
    a.cmp_r(0, 1); a.b("m_cp_hv", COND_CC)

    # 5. Clean/inv caches, load new TTBR/DACR/FCSE=0, enable MMU + S=1 + I + C + High Vectors (V=1)!
    #    CRITICAL for real S3C2400X: ALWAYS preserve orig_c1[31:30] (iA/nF Async Bus Mode)!
    a.bl("clean_inv_caches")
    a.ldr_lit(9, STATE_BASE)
    a.ldr_i(11, 9, 0x04)
    a.and_i(11, 11, 0xC0000000) # r11 = orig iA/nF bus clock bits
    a.mov_i(0, 0)
    a.mcr_p15(0, 0, 13, 0, 0)   # FCSE PID = 0
    a.ldr_lit(0, PT_L1_BASE); a.mcr_p15(0, 0, 2, 0, 0)   # TTBR = PT_L1_BASE
    a.mov_i(0, 1);            a.mcr_p15(0, 0, 3, 0, 0)   # DACR: Dom0=Client(01), Dom1..15=NoAccess(00)
    a.mov_i(0, 0);            a.mcr_p15(0, 0, 8, 7, 0)   # Invalidate TLBs
    a.ldr_lit(0, 0x0000317D)    # V=1(13), I=1(12), S=1(8), C=1(2), A=0(1), M=1(0)
    a.orr_r(0, 0, 11)           # Preserve iA/nF!
    a.mcr_p15(0, 0, 1, 0, 0)
    a.nop(); a.nop(); a.nop()

    # --- TEST 08: WFI_IRQ10 (Real Timer0 IRQ -> High Vector 0xFFFF_0018 + WFI!) ---
    # Save INTMSK & INTMOD, route all to IRQ, unmask ONLY IRQ #10, clear stale pending, WFI!
    a.ldr_lit(6, INTC_BASE)
    a.ldr_i(10, 6, 0x08)        # save orig INTMSK
    a.ldr_i(5,  6, 0x04)        # save orig INTMOD
    a.mov_i(0, 0); a.str_i(0, 6, 0x04)             # INTMOD = 0 (all IRQ, no FIQ)
    a.ldr_lit(0, 0xFFFFFFFF); a.str_i(0, 6, 0x08)  # mask all first
    a.str_i(0, 6, 0x00); a.str_i(0, 6, 0x10)       # clear ALL stale SRCPND & INTPND
    a.ldr_lit(0, 0xFFFFFBFF); a.str_i(0, 6, 0x08)  # unmask bit 10 only
    a.ldr_lit(7, TMR_BASE)
    a.mov_i(0, 0); a.str_i(0, 7, 0x00); a.str_i(0, 7, 0x04)
    a.ldr_lit(0, 2000); a.str_i(0, 7, 0x0C)        # TCNTB0 = 2000 (~120 us, zero early-fire race!)
    a.mov_i(0, 0x02); a.str_i(0, 7, 0x08)
    a.mov_i(0, 0x01); a.str_i(0, 7, 0x08)          # Start T0!
    a.msr_cpsr_c_imm(0x53)      # SVC, IRQ enabled!
    a.mov_i(0, 0)
    a.mcr_p15(0, 0, 7, 0, 4)    # WFI! Halts until Timer0 fires IRQ #10!
    a.msr_cpsr_c_imm(0xD3)      # Re-mask IRQ!
    a.str_i(5,  6, 0x04)        # Restore orig INTMOD
    a.str_i(10, 6, 0x08)        # Restore orig INTMSK
    a.mov_i(0, 0); a.str_i(0, 7, 0x08)
    # Check MMU_MB: +00 == 0x77770001 && +04 == 10 (INTOFFSET)
    a.ldr_lit(8, MMU_MB)
    a.ldr_i(1, 8, 0x00)
    a.ldr_i(2, 8, 0x04)
    a.orr_r(1, 1, 2, SH_LSL, 8) # 0x77770A01
    a.mov_i(0, 7); a.ldr_lit(2, 0x77770A01)
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # --- TEST 09: BANK0_MIR (Real S3C2400X01: 0x4000_0000 aliases read-only Bank 0 BIOS ROM!) ---
    # Verified on real GP32 BLU: S3C2400X01 has NO S3C2410 SRAM at 0x4000_0000; reads at
    # 0x4000_0080 mirror 0x0000_0080 and writes to 0x4000_0080 are ignored (ROM)!
    a.ldr_lit(6, IRAM_BASE)
    a.ldr_lit(1, 0x11223344); a.str_i(1, 6, 0x80)     # Attempt write to ROM alias (must not stick!)
    a.ldr_i(4, 6, 0x80)                               # Read 0x4000_0080
    a.mov_i(7, 0); a.ldr_i(5, 7, 0x80)                # Read 0x0000_0080
    # PASS if (r4 == r5) && (r4 != 0x11223344)
    a.mov_i(3, 0)
    a.cmp_r(4, 5); a.b("t09_rec", COND_NE)
    a.ldr_lit(1, 0x11223344); a.cmp_r(4, 1); a.b("t09_rec", COND_EQ)
    a.mov_i(3, 1)
    a.label("t09_rec")
    a.mov_i(0, 8); a.mov_r(1, 4); a.mov_r(2, 5)
    a.bl("record_result")

    # --- TEST 12: MMU_TRANS (1MB Section + 4KB Small Page + FCSE PID=1 + Runtime Remap) ---
    a.ldr_lit(4, 0x811C9DC5)
    a.ldr_lit(6, 0x80000000); a.ldr_i(1, 6, 0); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_lit(6, 0x90002000); a.ldr_i(1, 6, 0); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    # FCSE PID = 1 (0x0200_0000) -> VA 0x0000_0100 reads PA MMU_PG_FC + 0x100 (0xFC5EBEEF)
    a.mov_i(0, 0x02000000); a.mcr_p15(0, 0, 13, 0, 0); a.nop(); a.nop()
    a.mov_i(6, 0); a.ldr_i(1, 6, 0x100)
    a.mov_i(0, 0); a.mcr_p15(0, 0, 13, 0, 0); a.nop(); a.nop()
    a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    # Runtime L1[0x800] remap to MMU_SEC_B + TLB inv + Cache flush
    a.ldr_lit(6, PT_L1_BASE + 0x800 * 4)
    a.ldr_lit(0, MMU_SEC_B | 0xC1E); a.str_i(0, 6, 0)
    a.bl("clean_inv_caches")
    a.mov_i(0, 0); a.mcr_p15(0, 0, 8, 7, 0); a.nop(); a.nop()
    a.ldr_lit(6, 0x80000000); a.ldr_i(1, 6, 0); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)

    h12 = 0x811C9DC5
    for v in (0x1111AAAA, 0x55667788, 0xFC5EBEEF, 0x2222BBBB):
        h12 = py_mix(h12, v)
    a.mov_i(0, 11); a.mov_r(1, 4); a.ldr_lit(2, h12)
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # --- TEST 13: MMU_DABT (Base-Restored Section Trans 0x05 + Domain 0x19 + Page Perm 0x0F) ---
    # 13a: Post-indexed LDR r0, [r5], #4 on unmapped 0xA000_1234 -> Base-Restored r5 MUST remain 0xA000_1234!
    a.ldr_lit(5, 0xA0001234)
    a.ldr_i(0, 5, 4, P=0)       # Faults -> HighVec DABT slot 0 skips & returns!
    a.mov_r(6, 5)               # Capture restored r5!
    # 13b: Domain 1 fault on 0xD000_0000
    a.ldr_lit(5, 0xD0000000); a.ldr_i(0, 5, 0)
    # 13c: Priv-RO 4KB page (0x9000_4000): read succeeds, write faults (DFSR=0x0F)!
    a.ldr_lit(5, 0x90004000); a.ldr_i(7, 5, 0)  # r7 = 0x44332211
    a.str_i(7, 5, 0)                            # Faults -> DABT slot 2!
    # Hash results: restored_r5, d0_dfsr&0xFF, d0_far, d1_dfsr&0xFF, d2_dfsr&0xFF, ro_read
    a.ldr_lit(8, MMU_MB)
    a.ldr_lit(4, 0x811C9DC5)
    a.mov_r(0, 4); a.mov_r(1, 6); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_i(1, 8, 0x10); a.and_i(1, 1, 0xFF); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_i(1, 8, 0x14); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_i(1, 8, 0x1C); a.and_i(1, 1, 0xFF); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.ldr_i(1, 8, 0x24); a.and_i(1, 1, 0xFF); a.mov_r(0, 4); a.bl("mix_hash"); a.mov_r(4, 0)
    a.mov_r(0, 4); a.mov_r(1, 7); a.bl("mix_hash"); a.mov_r(4, 0)
    h13 = 0x811C9DC5
    for v in (0xA0001234, 0x05, 0xA0001234, 0x19, 0x0F, 0x44332211):
        h13 = py_mix(h13, v)
    a.mov_i(0, 12); a.mov_r(1, 4); a.ldr_lit(2, h13)
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # --- TEST 14: MMU_PABT (Precise Prefetch Abort at 0xB000_0000 -> LR_abt=0xB000_0004) ---
    # Note: ARM920T has NO architectural IFSR (c5,c0,1 is ARMv5+); check LR_abt == 0xB000_0004!
    a.ldr_lit(12, "t14_resume")
    a.ldr_lit(1, 0xB0000000)
    a.bx(1)
    a.label("t14_resume")
    a.ldr_lit(8, MMU_MB)
    a.ldr_i(1, 8, 0x30)         # LR_abt == 0xB000_0004
    a.mov_i(0, 13); a.ldr_lit(2, 0xB0000004)
    a.cmp_r(1, 2); a.mov_i(3, 1, cond=COND_EQ); a.mov_i(3, 0, cond=COND_NE)
    a.bl("record_result")

    # 6. Cleanly Restore Original BIOS MMU / CP15 State (preserving iA/nF, keeping A=0)!
    a.bl("clean_inv_caches")
    a.ldr_lit(9, STATE_BASE)
    a.ldr_i(11, 9, 0x04); a.and_i(11, 11, 0xC0000000)
    a.ldr_lit(0, 0x00000078); a.orr_r(0, 0, 11)
    a.mcr_p15(0, 0, 1, 0, 0)    # MMU/Caches/V=0 briefly, keeping iA/nF intact!
    a.nop(); a.nop()
    a.ldr_i(0, 9, 0x08); a.mcr_p15(0, 0, 2, 0, 0)   # orig_ttbr
    a.ldr_i(0, 9, 0x0C); a.mcr_p15(0, 0, 3, 0, 0)   # orig_dacr
    a.ldr_i(0, 9, 0x10); a.mcr_p15(0, 0, 13, 0, 0)  # orig_fcse
    a.mov_i(0, 0); a.mcr_p15(0, 0, 8, 7, 0)         # Invalidate TLBs
    a.mcr_p15(0, 0, 7, 7, 0)                        # Invalidate Caches
    a.ldr_i(0, 9, 0x04); a.bic_i(0, 0, 0x02)        # restore orig_c1 (with A=0 for re-runs)
    a.mcr_p15(0, 0, 1, 0, 0)
    a.nop(); a.nop()

    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 15))
    a.emit_pool_with_thumb()

    # =========================================================================
    # Relocatable High-Vector Exception Handlers (copied to HVEC_PA = 0xFFFF_0000)
    # =========================================================================
    a.align(4)
    a.label("hvec_code_start")
    # Vector table at 0xFFFF_0000..0xFFFF_001C (all PC-relative branches!)
    a.w32(0xEAFFFFFE)           # +00 Reset
    a.w32(0xEAFFFFFE)           # +04 Undef
    a.w32(0xE1B0F00E)           # +08 SWI -> MOVS pc, lr
    a.b("hv_pabt")              # +0C PABT
    a.b("hv_dabt")              # +10 DABT
    a.nop()                     # +14 Reserved
    a.b("hv_irq")               # +18 IRQ
    a.w32(0xE25EF004)           # +1C FIQ -> SUBS pc, lr, #4

    # PABT Handler: record LR_abt -> MMU_MB+0x30, return to r12 via MOVS pc, r12
    a.label("hv_pabt")
    a.stmfd(13, 0x0F)           # save r0..r3 on sp_abt
    a.ldr_lit(0, MMU_MB)
    a.str_i(14, 0, 0x30)
    a.ldmfd(13, 0x0F)
    a.w32(0xE1B0F00C)           # MOVS pc, r12

    # DABT Handler: record DFSR/FAR into slot 0/1/2 of MMU_MB, advance slot, SUBS pc, lr, #4
    a.label("hv_dabt")
    a.stmfd(13, 0x0F)           # save r0..r3 on sp_abt
    a.ldr_lit(0, MMU_MB)
    a.mrc_p15(0, 1, 5, 0, 0)    # r1 = DFSR
    a.mrc_p15(0, 2, 6, 0, 0)    # r2 = FAR
    a.ldr_i(3, 0, 0x08)         # slot index
    a.cmp_i(3, 0)
    a.str_i(1, 0, 0x10, cond=COND_EQ)
    a.str_i(2, 0, 0x14, cond=COND_EQ)
    a.cmp_i(3, 1)
    a.str_i(1, 0, 0x1C, cond=COND_EQ)
    a.cmp_i(3, 2)
    a.str_i(1, 0, 0x24, cond=COND_EQ)
    a.add_i(3, 3, 1)
    a.str_i(3, 0, 0x08)
    a.ldmfd(13, 0x0F)
    a.w32(0xE25EF004)           # SUBS pc, lr, #4

    # IRQ Handler: read INTOFFSET, clear Timer0 SRCPND/INTPND, stop T0, store marker, SUBS pc, lr, #4
    a.label("hv_irq")
    a.stmfd(13, 0x0F)           # save r0..r3 on sp_irq
    a.ldr_lit(0, INTC_BASE)
    a.ldr_i(1, 0, 0x14)         # INTOFFSET
    a.mov_i(2, 0x0400)
    a.str_i(2, 0, 0x00)         # clear SRCPND[10]
    a.str_i(2, 0, 0x10)         # clear INTPND[10]
    a.ldr_lit(0, TMR_BASE); a.mov_i(2, 0); a.str_i(2, 0, 0x08)
    a.ldr_lit(0, MMU_MB)
    a.ldr_lit(2, 0x77770001); a.str_i(2, 0, 0x00)
    a.str_i(1, 0, 0x04)
    a.ldmfd(13, 0x0F)
    a.w32(0xE25EF004)           # SUBS pc, lr, #4

    a.emit_pool_with_thumb()
    a.label("hvec_code_end")

    # =========================================================================
    # TEST 16: run_pipe_ratios() — Sensitive ARM920T Pipeline & Cache Ratios!
    # =========================================================================
    a.label("run_pipe_ratios")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 14))
    a.ldr_lit(11, TMR_BASE)

    def time_mini(reg_out, body_fn):
        a.mov_i(0, 0); a.bl("t0_start")
        a.ldr_i(8, 11, 0x14)
        body_fn()
        a.ldr_i(9, 11, 0x14)
        a.sub_r(reg_out, 8, 9)
        a.ldr_lit(0, 0xFFFF); a.dp_reg(DP_AND, reg_out, reg_out, 0)
        a.cmp_i(reg_out, 0); a.mov_i(reg_out, 1, cond=COND_EQ)

    # 1) ALU_DEP (500 x 8 ADD) -> r4
    def f_alu():
        a.mov_i(0, 1); a.ldr_lit(7, 500)
        a.label("pr_alu")
        for _ in range(8): a.add_i(0, 0, 1)
        a.sub_i(7, 7, 1, S=1); a.b("pr_alu", COND_NE)
    time_mini(4, f_alu)

    # 2) SHF_IMM (500 x 8 ADD LSL #3) -> r5
    def f_shf():
        a.mov_i(0, 1); a.mov_i(1, 3); a.ldr_lit(7, 500)
        a.label("pr_shf")
        for _ in range(8): a.add_r(0, 0, 1, SH_LSL, 3)
        a.sub_i(7, 7, 1, S=1); a.b("pr_shf", COND_NE)
    time_mini(5, f_shf)

    # shf_pct = r5 * 100 / r4 -> STATE+0x24
    a.mov_i(1, 100); a.mul(0, 5, 1); a.mov_r(1, 4); a.bl("udiv_u32")
    a.ldr_lit(10, STATE_BASE); a.str_i(0, 10, 0x24)

    # 3) LDR_IND -> r4, LDR_USE -> r5
    a.ldr_lit(6, DMA_SRC); a.ldr_i(0, 6, 0)
    def f_ldi():
        a.mov_i(1, 0); a.mov_i(2, 0); a.ldr_lit(7, 500)
        a.label("pr_ldi")
        a.ldr_i(0, 6, 0); a.add_i(2, 2, 1); a.ldr_i(3, 6, 4); a.add_r(1, 1, 0)
        a.ldr_i(0, 6, 8); a.add_r(1, 1, 3); a.ldr_i(3, 6, 12); a.add_r(1, 1, 0)
        a.sub_i(7, 7, 1, S=1); a.b("pr_ldi", COND_NE)
    time_mini(4, f_ldi)

    def f_ldu():
        a.mov_i(1, 0); a.ldr_lit(7, 500)
        a.label("pr_ldu")
        for off in (0, 4, 8, 12): a.ldr_i(0, 6, off); a.add_r(1, 1, 0)
        a.sub_i(7, 7, 1, S=1); a.b("pr_ldu", COND_NE)
    time_mini(5, f_ldu)

    a.mov_i(1, 100); a.mul(0, 5, 1); a.mov_r(1, 4); a.bl("udiv_u32")
    a.ldr_lit(10, STATE_BASE); a.str_i(0, 10, 0x28)  # ldu_pct

    # 4) MUL_8B -> r4, MUL_32B -> r5
    def f_m8():
        a.ldr_lit(1, 0x12345678); a.mov_i(2, 0x55); a.ldr_lit(7, 500)
        a.label("pr_m8")
        for _ in range(8): a.mul(0, 1, 2)
        a.sub_i(7, 7, 1, S=1); a.b("pr_m8", COND_NE)
    time_mini(4, f_m8)

    def f_m32():
        a.ldr_lit(1, 0x12345678); a.ldr_lit(2, 0x55AA33CC); a.ldr_lit(7, 500)
        a.label("pr_m32")
        for _ in range(8): a.mul(0, 1, 2)
        a.sub_i(7, 7, 1, S=1); a.b("pr_m32", COND_NE)
    time_mini(5, f_m32)

    a.mov_i(1, 100); a.mul(0, 4, 1); a.mov_r(1, 5); a.bl("udiv_u32")
    a.ldr_lit(10, STATE_BASE); a.str_i(0, 10, 0x2C)  # mul_pct

    # 5) DC_SEQ (16KB) -> r4, DC_STRD (16KB stride 32B) -> r5
    a.bl("clean_inv_caches")
    def f_seq():
        a.ldr_lit(6, DMA_SRC); a.mov_i(7, 512)
        a.label("pr_seq")
        for _ in range(8): a.ldr_i(0, 6, 4, P=0)
        a.sub_i(7, 7, 1, S=1); a.b("pr_seq", COND_NE)
    time_mini(4, f_seq)

    a.bl("clean_inv_caches")
    def f_strd():
        a.ldr_lit(6, DMA_SRC); a.mov_i(7, 512)
        a.label("pr_strd")
        a.ldr_i(0, 6, 32, P=0)
        a.sub_i(7, 7, 1, S=1); a.b("pr_strd", COND_NE)
    time_mini(5, f_strd)

    a.mov_i(1, 100); a.mul(0, 5, 1); a.mov_r(1, 4); a.bl("udiv_u32")
    a.ldr_lit(10, STATE_BASE); a.str_i(0, 10, 0x30)  # strd_pct

    # Pack GOT = {shf_pct[7:0], ldu_pct[7:0], mul_pct[7:0], strd_pct[7:0]}
    a.ldr_i(4, 10, 0x24); a.and_i(4, 4, 0xFF)
    a.ldr_i(5, 10, 0x28); a.and_i(5, 5, 0xFF)
    a.ldr_i(6, 10, 0x2C); a.and_i(6, 6, 0xFF)
    a.ldr_i(7, 10, 0x30); a.and_i(7, 7, 0xFF)
    a.mov_r(1, 4, SH_LSL, 24)
    a.orr_r(1, 1, 5, SH_LSL, 16)
    a.orr_r(1, 1, 6, SH_LSL, 8)
    a.orr_r(1, 1, 7)

    # Strict ARM920T silicon timing match: shf_pct <= 112 (0-cyc imm shift) AND mul_pct <= 78 (early-term MUL)!
    a.mov_i(3, 0)
    a.cmp_i(4, 112); a.b("pr_rec", COND_HI)
    a.cmp_i(6, 78);  a.b("pr_rec", COND_HI)
    a.mov_i(3, 1)
    a.label("pr_rec")
    a.mov_i(0, 15); a.ldr_lit(2, 0x64853661)  # Real GP32 BLU verified (100%, 133%, 54%, 97%)!
    a.bl("record_result")

    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 15))
    a.emit_pool_with_thumb()

    # =========================================================================
    # Live Mid-Frame TPAL Raster Split Routine (Page 2!)
    #   Splits TPAL at LINECNT 240..220 (Red), 200..180 (Green), 160..140 (Blue)
    # =========================================================================
    a.label("do_tpal_raster_frame")
    a.ldr_lit(0, LCD_BASE)
    a.mov_i(1, 0); a.str_i(1, 0, 0x50)
    a.ldr_lit(3, 0x00100000)
    # Wait for LINECNT == 0 (VBlank)
    a.label("rp_w0")
    a.ldr_i(2, 0, 0); a.mov_r(2, 2, SH_LSR, 18); a.cmp_i(2, 0); a.b("rp_w1", COND_EQ)
    a.sub_i(3, 3, 1, S=1); a.b("rp_w0", COND_NE); a.bx(14)
    # Wait for LINECNT > 0 (active scan)
    a.label("rp_w1")
    a.ldr_i(2, 0, 0); a.mov_r(2, 2, SH_LSR, 18); a.cmp_i(2, 0); a.b("rp_scan", COND_NE)
    a.sub_i(3, 3, 1, S=1); a.b("rp_w1", COND_NE); a.bx(14)
    a.label("rp_scan")
    a.ldr_i(2, 0, 0); a.mov_r(2, 2, SH_LSR, 18)
    a.cmp_i(2, 0); a.b("rp_end", COND_EQ)
    # Default TPAL = 0
    a.mov_i(1, 0)
    # 240..220 -> Red (0x01FF0000)
    a.cmp_i(2, 240); a.b("rp_g", COND_HI)
    a.cmp_i(2, 220); a.ldr_lit(1, 0x01FF0000, cond=COND_CS)
    a.label("rp_g")
    # 200..180 -> Green (0x0100FF00)
    a.cmp_i(2, 200); a.b("rp_b", COND_HI)
    a.cmp_i(2, 180); a.ldr_lit(1, 0x0100FF00, cond=COND_CS)
    a.label("rp_b")
    # 160..140 -> Blue (0x010000FF)
    a.cmp_i(2, 160); a.b("rp_wr", COND_HI)
    a.cmp_i(2, 140); a.ldr_lit(1, 0x010000FF, cond=COND_CS)
    a.label("rp_wr")
    a.str_i(1, 0, 0x50)
    a.sub_i(3, 3, 1, S=1); a.b("rp_scan", COND_NE)
    a.label("rp_end")
    a.mov_i(1, 0); a.str_i(1, 0, 0x50)
    a.bx(14)
    a.emit_pool_with_thumb()

    # =========================================================================
    # Graphics & Text Helpers (Identical verified 16bpp 320x240 engine)
    # =========================================================================
    a.label("fill_rect")
    a.stmfd(13, (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 14))
    a.ldr_lit(5, FB_ADDR)
    a.mov_i(6, 239); a.sub_r(6, 6, 1)
    a.mov_i(7, 240); a.mul(8, 0, 7); a.add_r(8, 8, 6)
    a.add_r(5, 5, 8, SH_LSL, 1)
    a.label("fr_x"); a.cmp_i(2, 0); a.b("fr_done", COND_EQ)
    a.mov_r(6, 5); a.mov_r(7, 3)
    a.label("fr_y"); a.cmp_i(7, 0); a.b("fr_nx", COND_EQ)
    a.strh_i(4, 6, -2, P=0); a.sub_i(7, 7, 1); a.b("fr_y")
    a.label("fr_nx"); a.add_i(5, 5, 0x1E0); a.sub_i(2, 2, 1); a.b("fr_x")
    a.label("fr_done")
    a.ldmfd(13, (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 15))

    a.label("draw_char")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 14))
    a.sub_i(2, 2, 0x20); a.cmp_i(2, 64); a.mov_i(2, 0, cond=COND_CS)
    a.ldr_lit(4, "font_data"); a.add_r(4, 4, 2, SH_LSL, 3); a.sub_r(4, 4, 2)
    a.mov_i(5, 240); a.mul(6, 0, 5); a.mov_i(5, 239); a.sub_r(5, 5, 1); a.add_r(6, 6, 5)
    a.ldr_lit(5, FB_ADDR); a.add_r(5, 5, 6, SH_LSL, 1)
    a.mov_i(6, 7)
    a.label("dc_r"); a.ldr_i(7, 4, 1, B=1, P=0); a.mov_r(8, 5); a.mov_i(9, 0x10)
    a.label("dc_c"); a.dp_reg(DP_TST, 0, 7, 9, S=1); a.strh_i(3, 8, 0, cond=COND_NE)
    a.add_i(8, 8, 0x1E0); a.mov_r(9, 9, SH_LSR, 1, S=1); a.b("dc_c", COND_NE)
    a.sub_i(5, 5, 2); a.sub_i(6, 6, 1, S=1); a.b("dc_r", COND_NE)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 15))

    a.label("draw_str")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 14))
    a.mov_r(4, 0); a.mov_r(5, 1); a.mov_r(6, 2); a.mov_r(7, 3)
    a.label("ds_lp"); a.ldr_i(2, 6, 1, B=1, P=0); a.cmp_i(2, 0); a.b("ds_done", COND_EQ)
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6); a.b("ds_lp")
    a.label("ds_done"); a.mov_r(0, 4)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 15))

    a.label("draw_hex8")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 14))
    a.mov_r(4, 0); a.mov_r(5, 1); a.mov_r(6, 2); a.mov_r(7, 3); a.mov_i(8, 8)
    a.label("dh_lp")
    a.mov_r(2, 6, SH_LSR, 28); a.mov_r(6, 6, SH_LSL, 4)
    a.cmp_i(2, 10); a.add_i(2, 2, ord('0'), cond=COND_CC); a.add_i(2, 2, ord('A') - 10, cond=COND_CS)
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6)
    a.sub_i(8, 8, 1, S=1); a.b("dh_lp", COND_NE)
    a.mov_r(0, 4)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 15))

    a.label("udiv_u32")
    a.cmp_i(1, 0); a.mov_i(0, 0, cond=COND_EQ); a.bx(14, cond=COND_EQ)
    a.mov_i(2, 0); a.mov_i(3, 0); a.mov_i(12, 32)
    a.label("ud_lp")
    a.mov_r(0, 0, SH_LSL, 1, S=1); a.dp_reg(DP_ADC, 3, 3, 3)
    a.cmp_r(3, 1); a.sub_r(3, 3, 1, cond=COND_CS); a.dp_reg(DP_ADC, 2, 2, 2)
    a.sub_i(12, 12, 1, S=1); a.b("ud_lp", COND_NE)
    a.mov_r(0, 2); a.mov_r(1, 3); a.bx(14)

    a.label("draw_dec5")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 14))
    a.mov_r(4, 0); a.mov_r(5, 1); a.mov_r(6, 2); a.mov_r(7, 3)
    a.ldr_lit(8, "dec_divs"); a.mov_i(9, 0)
    a.label("dd_lp"); a.ldr_i(1, 8, 4, P=0); a.cmp_i(1, 0); a.b("dd_done", COND_EQ)
    a.mov_r(0, 6); a.bl("udiv_u32"); a.mov_r(6, 1)
    a.cmp_i(0, 0); a.orr_i(9, 9, 1, cond=COND_NE)
    a.ldr_i(1, 8, 0); a.cmp_i(1, 0); a.orr_i(9, 9, 1, cond=COND_EQ)
    a.cmp_i(9, 0); a.mov_i(2, ord(' '), cond=COND_EQ); a.add_i(2, 0, ord('0'), cond=COND_NE)
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6); a.b("dd_lp")
    a.label("dd_done"); a.mov_r(0, 4)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 15))

    a.emit_pool_with_thumb()

    # =========================================================================
    # Page 1 Renderer: 16 Deterministic PASS/FAIL Rows + Master CRC
    # =========================================================================
    a.label("draw_page1")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 14))
    a.ldr_lit(10, STATE_BASE)

    a.mov_i(0, 0); a.mov_i(1, 0); a.ldr_lit(2, 320); a.mov_i(3, 240); a.ldr_lit(4, COL_BG); a.bl("fill_rect")
    a.mov_i(0, 0); a.mov_i(1, 0); a.ldr_lit(2, 320); a.mov_i(3, 28);  a.ldr_lit(4, COL_HDR_BG); a.bl("fill_rect")

    a.mov_i(0, 4); a.mov_i(1, 3); a.ldr_lit(2, "str_p1_title"); a.ldr_lit(3, COL_CYAN); a.bl("draw_str")
    # Row 1: "PASS:XX/16  CRC:XXXXXXXX  66MHZ"
    a.mov_i(0, 4); a.mov_i(1, 15); a.ldr_lit(2, "str_pass_hdr"); a.ldr_lit(3, COL_GRAY); a.bl("draw_str")
    a.ldr_i(2, 10, 0x1C); a.mov_i(1, 15); a.ldr_lit(3, COL_GREEN); a.bl("draw_dec5")
    a.mov_i(1, 15); a.ldr_lit(2, "str_of16"); a.ldr_lit(3, COL_GRAY); a.bl("draw_str")
    a.ldr_i(2, 10, 0x20); a.mov_i(1, 15); a.ldr_lit(3, COL_YELLOW); a.bl("draw_hex8")

    # Column header
    a.mov_i(0, 4); a.mov_i(1, 32); a.ldr_lit(2, "str_p1_col"); a.ldr_lit(3, COL_YELLOW); a.bl("draw_str")

    a.mov_i(8, 0); a.mov_i(9, 44)
    a.label("p1_row")
    a.tst_i(8, 1); a.b("p1_nbg", COND_EQ)
    a.mov_i(0, 0); a.sub_i(1, 9, 1); a.ldr_lit(2, 320); a.mov_i(3, 10); a.ldr_lit(4, COL_ROW_B); a.bl("fill_rect")
    a.label("p1_nbg")
    # Name
    a.ldr_lit(6, "tname_tbl"); a.ldr_r(2, 6, 8, SH_LSL, 2)
    a.mov_i(0, 4); a.mov_r(1, 9); a.ldr_lit(3, COL_WHITE); a.bl("draw_str")
    # PASS / FAIL
    a.add_r(6, 10, 8, SH_LSL, 2)
    a.ldr_i(7, 6, 0xC0)
    a.cmp_i(7, 0)
    a.ldr_lit(2, "str_pass", cond=COND_NE); a.ldr_lit(3, COL_PASS, cond=COND_NE)
    a.ldr_lit(2, "str_fail", cond=COND_EQ); a.ldr_lit(3, COL_FAIL, cond=COND_EQ)
    a.mov_i(0, 96); a.mov_r(1, 9); a.bl("draw_str")
    # GOT hex
    a.ldr_i(2, 6, 0x40); a.mov_i(0, 130); a.mov_r(1, 9); a.ldr_lit(3, COL_CYAN); a.bl("draw_hex8")
    # EXP hex
    a.ldr_i(2, 6, 0x80); a.mov_i(0, 190); a.mov_r(1, 9); a.ldr_lit(3, COL_GRAY); a.bl("draw_hex8")

    a.add_i(9, 9, 11); a.add_i(8, 8, 1); a.cmp_i(8, 16); a.b("p1_row", COND_NE)

    a.mov_i(0, 0); a.mov_i(1, 223); a.ldr_lit(2, 320); a.mov_i(3, 17); a.ldr_lit(4, COL_HDR_BG); a.bl("fill_rect")
    a.mov_i(0, 4); a.mov_i(1, 228); a.ldr_lit(2, "str_p1_ftr"); a.ldr_lit(3, COL_YELLOW); a.bl("draw_str")

    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 15))
    a.emit_pool_with_thumb()

    # =========================================================================
    # Page 2 Renderer: PPU RGB5551 Bars, 1px Crosshairs, TPAL Split Info & Timing Ratios
    # =========================================================================
    a.label("draw_page2")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 14))
    a.ldr_lit(10, STATE_BASE)

    a.mov_i(0, 0); a.mov_i(1, 0); a.ldr_lit(2, 320); a.mov_i(3, 240); a.ldr_lit(4, COL_BG); a.bl("fill_rect")
    # 1px white border around full 320x240 active screen (checks BLU/BLU+ porch alignment!)
    a.mov_i(0, 0);   a.mov_i(1, 0);   a.ldr_lit(2, 320); a.mov_i(3, 1);   a.ldr_lit(4, COL_WHITE); a.bl("fill_rect")
    a.mov_i(0, 0);   a.mov_i(1, 239); a.ldr_lit(2, 320); a.mov_i(3, 1);   a.ldr_lit(4, COL_WHITE); a.bl("fill_rect")
    a.mov_i(0, 0);   a.mov_i(1, 0);   a.mov_i(2, 1);     a.mov_i(3, 240); a.ldr_lit(4, COL_WHITE); a.bl("fill_rect")
    a.ldr_lit(0, 319); a.mov_i(1, 0); a.mov_i(2, 1);     a.mov_i(3, 240); a.ldr_lit(4, COL_WHITE); a.bl("fill_rect")

    a.mov_i(0, 8); a.mov_i(1, 6); a.ldr_lit(2, "str_p2_title"); a.ldr_lit(3, COL_CYAN); a.bl("draw_str")
    a.mov_i(0, 8); a.mov_i(1, 18); a.ldr_lit(2, "str_p2_tpal"); a.ldr_lit(3, COL_YELLOW); a.bl("draw_str")

    # 8 RGB5551 Color Bars (y=36..75)
    bar_cols = [0xF800, 0x07C0, 0x003E, 0xFFE0, 0x07FF, 0xF83E, 0xFFFF, 0x0000]
    for bi, col in enumerate(bar_cols):
        a.ldr_lit(0, 8 + bi * 38); a.mov_i(1, 36); a.mov_i(2, 36); a.mov_i(3, 36); a.ldr_lit(4, col)
        a.bl("fill_rect")

    # Timing Ratios & Peripheral Metrics (y=86..196)
    ratio_labels = [
        ("r_l0", "SHF_IMM / ALU_DEP (%) :", 0x24),
        ("r_l1", "LDR_USE / LDR_IND (%) :", 0x28),
        ("r_l2", "MUL_8B  / MUL_32B (%) :", 0x2C),
        ("r_l3", "DC_STRD / DC_SEQ  (%) :", 0x30),
        ("r_l4", "DMA0 1KB COPY (TICKS) :", 0x34),
        ("r_l5", "LCD 100 LINES (TICKS) :", 0x38),
    ]
    for ri, (lbl, _, off) in enumerate(ratio_labels):
        y = 88 + ri * 16
        a.mov_i(0, 8); a.mov_i(1, y); a.ldr_lit(2, lbl); a.ldr_lit(3, COL_WHITE); a.bl("draw_str")
        a.ldr_i(2, 10, off); a.mov_i(0, 160); a.mov_i(1, y); a.ldr_lit(3, COL_GREEN); a.bl("draw_dec5")

    a.mov_i(0, 8); a.mov_i(1, 200); a.ldr_lit(2, "str_p2_ref"); a.ldr_lit(3, COL_GRAY); a.bl("draw_str")
    a.mov_i(0, 8); a.mov_i(1, 224); a.ldr_lit(2, "str_p2_ftr"); a.ldr_lit(3, COL_YELLOW); a.bl("draw_str")

    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 15))
    a.emit_pool_with_thumb()

    # =========================================================================
    # Data Tables & Font
    # =========================================================================
    a.align(4)
    a.label("dec_divs")
    for d in (10000, 1000, 100, 10, 1, 0):
        a.w32(d)

    def add_cstr(lbl, s):
        a.label(lbl)
        a.raw_bytes(s.upper().encode("ascii") + b"\x00")
        a.align(4)

    add_cstr("str_p1_title", "GP32 ACCURACY TEST ROM V1.0  (PAGE 1/2)")
    add_cstr("str_pass_hdr", "PASS:")
    add_cstr("str_of16",     "/16  ARCH CRC:")
    add_cstr("str_p1_col",   "#  TEST          RES  GOT       EXP")
    add_cstr("str_pass",     "PASS")
    add_cstr("str_fail",     "FAIL")
    add_cstr("str_p1_ftr",   "[L/R] PPU+RATIOS   [A] RERUN   [SEL+STA] RST")
    add_cstr("str_p2_title", "PPU RASTER SPLIT & PIPELINE RATIOS (PG 2/2)")
    add_cstr("str_p2_tpal",  "LIVE TPAL: RED(240-220) GRN(200) BLU(160)")
    add_cstr("str_p2_ref",   "REAL ARM920T: SHF~100% MUL~60% (FPGA 148/100)")
    add_cstr("str_p2_ftr",   "[L/R] TESTS PAGE   [A] RERUN   [SEL+STA] RST")

    for lbl, txt, _ in ratio_labels:
        add_cstr(lbl, txt)

    tnames = [
        "01 SHIFT_EDGE", "02 PC_OFFSETS", "03 UNALIGN_LD", "04 MUL_64BIT ",
        "05 THUMB_ISA ", "06 MODE_BANK ", "07 TMR_LOCK  ", "08 WFI_IRQ10 ",
        "09 BANK0_MIR ", "10 SMC_CACHE ", "11 DMA0_COPY ", "12 MMU_TRANS ",
        "13 MMU_DABT  ", "14 MMU_PABT  ", "15 LCD_LINE  ", "16 PIPE_RACE ",
    ]
    for i, nm in enumerate(tnames):
        add_cstr(f"tn_{i}", nm)
    a.label("tname_tbl")
    for i in range(16):
        a.fixups.append((len(a.buf), "word_label", f"tn_{i}", 0)); a.w32(0)

    a.align(4)
    a.label("font_data")
    for code in range(0x20, 0x60):
        a.raw_bytes(bytes(FONT_5X7.get(chr(code), [0] * 7)))

    a.align(16)
    a.label("img_end")
    return a.resolve()


def main():
    out_dir = os.path.dirname(os.path.abspath(__file__))
    gxb = build_testrom_gxb()
    fxe = make_fxe(gxb, title="GP32 Accuracy Test", author="GP32_MiSTer")

    gxb_path = os.path.join(out_dir, "gp32_testrom.gxb")
    fxe_path = os.path.join(out_dir, "gp32_testrom.fxe")
    with open(gxb_path, "wb") as f:
        f.write(gxb)
    with open(fxe_path, "wb") as f:
        f.write(fxe)

    print(f"Built {gxb_path} ({len(gxb)} bytes)")
    print(f"Built {fxe_path} ({len(fxe)} bytes)")


if __name__ == "__main__":
    main()
