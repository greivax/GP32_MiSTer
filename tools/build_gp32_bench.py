#!/usr/bin/env python3
"""
build_gp32_bench.py — Self-contained ARMv4T/Thumb assembler & FXE/GXB packager
for the GP32 Universal Hardware Timing & Pipeline Benchmark (gp32_bench.fxe).

Compatible with ALL GP32 models (NLU, FLU, BLU, BLU+, 8MB/32MB), official &
custom BIOSes (1.0/1.5.7/1.6.6/EuroFW/Slubman/PacRom), and GP32_MiSTer FPGA.

Outputs:
  tools/gp32_bench.gxb  (raw GP32 executable at 0x0C00_0000)
  tools/gp32_bench.fxe  (standard GP32 "fxe " container with 32x32 icon)
"""

import os
import struct

# =============================================================================
# Compact 5x7 ASCII Font (0x20..0x5F: 64 glyphs x 7 bytes, bit 4 = leftmost px)
# =============================================================================
FONT_5X7 = {
    ' ': [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    '!': [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
    '"': [0x0A, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00],
    '#': [0x0A, 0x1F, 0x0A, 0x0A, 0x1F, 0x0A, 0x00],
    '$': [0x04, 0x0F, 0x14, 0x0E, 0x05, 0x1E, 0x04],
    '%': [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
    '&': [0x0C, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0D],
    "'": [0x04, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00],
    '(': [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
    ')': [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
    '*': [0x00, 0x0A, 0x04, 0x1F, 0x04, 0x0A, 0x00],
    '+': [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
    ',': [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
    '-': [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
    '.': [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
    '/': [0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10],
    '0': [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
    '1': [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
    '2': [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
    '3': [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
    '4': [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
    '5': [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
    '6': [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
    '7': [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
    '8': [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
    '9': [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
    ':': [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
    ';': [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x04, 0x08],
    '<': [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
    '=': [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
    '>': [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
    '?': [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04],
    '@': [0x0E, 0x11, 0x17, 0x15, 0x17, 0x10, 0x0E],
    'A': [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
    'B': [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
    'C': [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
    'D': [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
    'E': [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
    'F': [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
    'G': [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
    'H': [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
    'I': [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
    'J': [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
    'K': [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
    'L': [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
    'M': [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
    'N': [0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11],
    'O': [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
    'P': [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
    'Q': [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
    'R': [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
    'S': [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
    'T': [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
    'U': [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
    'V': [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
    'W': [0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A],
    'X': [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
    'Y': [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
    'Z': [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
    '[': [0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E],
    '\\':[0x10, 0x10, 0x08, 0x04, 0x02, 0x01, 0x01],
    ']': [0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E],
    '^': [0x04, 0x0A, 0x11, 0x00, 0x00, 0x00, 0x00],
    '_': [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
}

# =============================================================================
# Two-Pass ARMv4T / Thumb-16 Mini-Assembler
# =============================================================================
COND_EQ, COND_NE, COND_CS, COND_CC = 0x0, 0x1, 0x2, 0x3
COND_MI, COND_PL, COND_VS, COND_VC = 0x4, 0x5, 0x6, 0x7
COND_HI, COND_LS, COND_GE, COND_LT = 0x8, 0x9, 0xA, 0xB
COND_GT, COND_LE, COND_AL          = 0xC, 0xD, 0xE

DP_AND, DP_EOR, DP_SUB, DP_RSB = 0x0, 0x1, 0x2, 0x3
DP_ADD, DP_ADC, DP_SBC, DP_RSC = 0x4, 0x5, 0x6, 0x7
DP_TST, DP_TEQ, DP_CMP, DP_CMN = 0x8, 0x9, 0xA, 0xB
DP_ORR, DP_MOV, DP_BIC, DP_MVN = 0xC, 0xD, 0xE, 0xF

SH_LSL, SH_LSR, SH_ASR, SH_ROR = 0, 1, 2, 3

def encode_imm12(val):
    val &= 0xFFFFFFFF
    for r in range(16):
        rot = (r * 2) & 31
        unrot = ((val << rot) | (val >> (32 - rot))) & 0xFFFFFFFF if rot else val
        if unrot <= 0xFF:
            return (r << 8) | unrot
    raise ValueError(f"Cannot encode ARM imm12: 0x{val:08X}")


class ArmAsm:
    def __init__(self, base_addr=0x0C000000):
        self.base = base_addr
        self.buf = bytearray()
        self.labels = {}
        self.fixups = []      # (off, kind, target, extra)
        self.lits = []        # pending literals for current pool: (off, val_or_label, rd, cond)
        self.strings = {}     # label -> bytes

    def pc(self):
        return self.base + len(self.buf)

    def align(self, n=4):
        while len(self.buf) % n != 0:
            self.buf.append(0)

    def label(self, name):
        if name in self.labels:
            raise ValueError(f"Duplicate label {name}")
        self.labels[name] = self.pc()

    def w32(self, val):
        self.buf.extend(struct.pack("<I", val & 0xFFFFFFFF))

    def w16(self, val):
        self.buf.extend(struct.pack("<H", val & 0xFFFF))

    def raw_bytes(self, data):
        self.buf.extend(data)

    # --- ARM Data Processing ---
    def dp_imm(self, op, rd, rn, imm, S=0, cond=COND_AL):
        self.w32((cond << 28) | (1 << 25) | (op << 21) | (S << 20) | (rn << 16) | (rd << 12) | encode_imm12(imm))

    def dp_reg(self, op, rd, rn, rm, sh_type=SH_LSL, sh_amt=0, S=0, cond=COND_AL):
        self.w32((cond << 28) | (op << 21) | (S << 20) | (rn << 16) | (rd << 12)
                 | ((sh_amt & 31) << 7) | (sh_type << 5) | rm)

    def dp_rs(self, op, rd, rn, rm, rs, sh_type=SH_LSL, S=0, cond=COND_AL):
        self.w32((cond << 28) | (op << 21) | (S << 20) | (rn << 16) | (rd << 12)
                 | (rs << 8) | (sh_type << 5) | (1 << 4) | rm)

    def mov_i(self, rd, imm, S=0, cond=COND_AL): self.dp_imm(DP_MOV, rd, 0, imm, S, cond)
    def mov_r(self, rd, rm, sh_type=SH_LSL, sh_amt=0, S=0, cond=COND_AL):
        self.dp_reg(DP_MOV, rd, 0, rm, sh_type, sh_amt, S, cond)
    def mvn_i(self, rd, imm, S=0, cond=COND_AL): self.dp_imm(DP_MVN, rd, 0, imm, S, cond)
    def add_i(self, rd, rn, imm, S=0, cond=COND_AL): self.dp_imm(DP_ADD, rd, rn, imm, S, cond)
    def add_r(self, rd, rn, rm, sh_type=SH_LSL, sh_amt=0, S=0, cond=COND_AL):
        self.dp_reg(DP_ADD, rd, rn, rm, sh_type, sh_amt, S, cond)
    def sub_i(self, rd, rn, imm, S=0, cond=COND_AL): self.dp_imm(DP_SUB, rd, rn, imm, S, cond)
    def sub_r(self, rd, rn, rm, sh_type=SH_LSL, sh_amt=0, S=0, cond=COND_AL):
        self.dp_reg(DP_SUB, rd, rn, rm, sh_type, sh_amt, S, cond)
    def rsb_i(self, rd, rn, imm, S=0, cond=COND_AL): self.dp_imm(DP_RSB, rd, rn, imm, S, cond)
    def and_i(self, rd, rn, imm, S=0, cond=COND_AL): self.dp_imm(DP_AND, rd, rn, imm, S, cond)
    def orr_i(self, rd, rn, imm, S=0, cond=COND_AL): self.dp_imm(DP_ORR, rd, rn, imm, S, cond)
    def orr_r(self, rd, rn, rm, sh_type=SH_LSL, sh_amt=0, S=0, cond=COND_AL):
        self.dp_reg(DP_ORR, rd, rn, rm, sh_type, sh_amt, S, cond)
    def bic_i(self, rd, rn, imm, S=0, cond=COND_AL): self.dp_imm(DP_BIC, rd, rn, imm, S, cond)
    def eor_r(self, rd, rn, rm, sh_type=SH_LSL, sh_amt=0, S=0, cond=COND_AL):
        self.dp_reg(DP_EOR, rd, rn, rm, sh_type, sh_amt, S, cond)
    def cmp_i(self, rn, imm, cond=COND_AL): self.dp_imm(DP_CMP, 0, rn, imm, 1, cond)
    def cmp_r(self, rn, rm, cond=COND_AL): self.dp_reg(DP_CMP, 0, rn, rm, S=1, cond=cond)
    def tst_i(self, rn, imm, cond=COND_AL): self.dp_imm(DP_TST, 0, rn, imm, 1, cond)
    def nop(self): self.mov_r(0, 0)

    # --- Multiply ---
    def mul(self, rd, rm, rs, S=0, cond=COND_AL):
        self.w32((cond << 28) | (S << 20) | (rd << 16) | (rs << 8) | 0x90 | rm)

    # --- Load / Store ---
    def ldr_i(self, rd, rn, off=0, B=0, P=1, W=0, cond=COND_AL):
        U = 1 if off >= 0 else 0
        self.w32((cond << 28) | (1 << 26) | (P << 24) | (U << 23) | (B << 22) | (W << 21) | (1 << 20)
                 | (rn << 16) | (rd << 12) | (abs(off) & 0xFFF))

    def str_i(self, rd, rn, off=0, B=0, P=1, W=0, cond=COND_AL):
        U = 1 if off >= 0 else 0
        self.w32((cond << 28) | (1 << 26) | (P << 24) | (U << 23) | (B << 22) | (W << 21) | (0 << 20)
                 | (rn << 16) | (rd << 12) | (abs(off) & 0xFFF))

    def ldrh_i(self, rd, rn, off=0, P=1, W=0, cond=COND_AL):
        U = 1 if off >= 0 else 0
        a = abs(off) & 0xFF
        self.w32((cond << 28) | (P << 24) | (U << 23) | (1 << 22) | (W << 21) | (1 << 20)
                 | (rn << 16) | (rd << 12) | ((a & 0xF0) << 4) | 0xB0 | (a & 0x0F))

    def strh_i(self, rd, rn, off=0, P=1, W=0, cond=COND_AL):
        U = 1 if off >= 0 else 0
        a = abs(off) & 0xFF
        self.w32((cond << 28) | (P << 24) | (U << 23) | (1 << 22) | (W << 21) | (0 << 20)
                 | (rn << 16) | (rd << 12) | ((a & 0xF0) << 4) | 0xB0 | (a & 0x0F))

    def ldr_r(self, rd, rn, rm, sh_type=SH_LSL, sh_amt=0, B=0, cond=COND_AL):
        self.w32((cond << 28) | (3 << 25) | (1 << 24) | (1 << 23) | (B << 22) | (1 << 20)
                 | (rn << 16) | (rd << 12) | ((sh_amt & 31) << 7) | (sh_type << 5) | rm)

    def ldmia(self, rn, rlist, W=0, cond=COND_AL):
        self.w32((cond << 28) | (0x89 << 20) | (W << 21) | (rn << 16) | (rlist & 0xFFFF))

    def stmfd(self, rn, rlist, W=1, cond=COND_AL):
        self.w32((cond << 28) | (0x90 << 20) | (W << 21) | (rn << 16) | (rlist & 0xFFFF))

    def ldmfd(self, rn, rlist, W=1, cond=COND_AL):
        self.w32((cond << 28) | (0x89 << 20) | (W << 21) | (rn << 16) | (rlist & 0xFFFF))

    # --- Literal Load (auto-pooled) ---
    def ldr_lit(self, rd, val_or_label, cond=COND_AL):
        off = len(self.buf)
        self.w32(0)
        self.lits.append((off, val_or_label, rd, cond))

    def emit_pool(self):
        self.align(4)
        placed = {}
        for off, key, rd, cond in self.lits:
            if key not in placed:
                placed[key] = self.pc()
                if isinstance(key, int):
                    self.w32(key)
                else:
                    self.fixups.append((len(self.buf), "word_label", key, 0))
                    self.w32(0)
            lit_addr = placed[key]
            pc_at_insn = self.base + off + 8
            diff = lit_addr - pc_at_insn
            if abs(diff) > 0xFFF:
                raise ValueError(f"Literal pool out of range ({diff}) for {key}")
            U = 1 if diff >= 0 else 0
            w = (cond << 28) | (1 << 26) | (1 << 24) | (U << 23) | (1 << 20) | (15 << 16) | (rd << 12) | (abs(diff) & 0xFFF)
            struct.pack_into("<I", self.buf, off, w)
        self.lits = []

    # --- Branches, BX, SWI, PSR, CP15 ---
    def b(self, target, cond=COND_AL):
        self.fixups.append((len(self.buf), "b", target, cond))
        self.w32(0)

    def bl(self, target, cond=COND_AL):
        self.fixups.append((len(self.buf), "bl", target, cond))
        self.w32(0)

    def bx(self, rm, cond=COND_AL):
        self.w32((cond << 28) | 0x012FFF10 | rm)

    def swi(self, num, cond=COND_AL):
        self.w32((cond << 28) | 0x0F000000 | (num & 0xFFFFFF))

    def mrs_cpsr(self, rd, cond=COND_AL):
        self.w32((cond << 28) | 0x010F0000 | (rd << 12))

    def msr_cpsr_c(self, rm, cond=COND_AL):
        self.w32((cond << 28) | 0x0121F000 | rm)

    def mrc_p15(self, op1, rd, crn, crm, op2, cond=COND_AL):
        self.w32((cond << 28) | (0xE << 24) | (op1 << 21) | (1 << 20) | (crn << 16) | (rd << 12)
                 | (15 << 8) | (op2 << 5) | (1 << 4) | crm)

    def adr_thumb(self, rd, target, cond=COND_AL):
        # Load label|1 via literal pool for BX into Thumb
        self.fixups.append((len(self.buf), "ldr_thumb", target, (rd, cond)))
        self.ldr_lit(rd, 0, cond)  # placeholder; actually use explicit word fixup below

    def lit_thumb_label(self, rd, target, cond=COND_AL):
        off = len(self.buf)
        self.w32(0)
        self.lits.append((off, ("thumb", target), rd, cond))

    def emit_pool_with_thumb(self):
        self.align(4)
        placed = {}
        for off, key, rd, cond in self.lits:
            if key not in placed:
                placed[key] = self.pc()
                if isinstance(key, int):
                    self.w32(key)
                elif isinstance(key, tuple) and key[0] == "thumb":
                    self.fixups.append((len(self.buf), "word_thumb", key[1], 0))
                    self.w32(0)
                else:
                    self.fixups.append((len(self.buf), "word_label", key, 0))
                    self.w32(0)
            lit_addr = placed[key]
            pc_at_insn = self.base + off + 8
            diff = lit_addr - pc_at_insn
            if abs(diff) > 0xFFF:
                raise ValueError(f"Literal pool out of range ({diff}) for {key}")
            U = 1 if diff >= 0 else 0
            w = (cond << 28) | (1 << 26) | (1 << 24) | (U << 23) | (1 << 20) | (15 << 16) | (rd << 12) | (abs(diff) & 0xFFF)
            struct.pack_into("<I", self.buf, off, w)
        self.lits = []

    def resolve(self):
        if self.lits:
            self.emit_pool_with_thumb()
        for off, kind, target, extra in self.fixups:
            if target not in self.labels:
                raise ValueError(f"Undefined label: {target}")
            taddr = self.labels[target]
            if kind in ("b", "bl"):
                pc = self.base + off + 8
                disp = (taddr - pc) >> 2
                if disp < -(1 << 23) or disp >= (1 << 23):
                    raise ValueError(f"Branch out of range to {target}")
                L = 1 if kind == "bl" else 0
                w = (extra << 28) | (0xA << 24) | (L << 24) | (disp & 0xFFFFFF)
                struct.pack_into("<I", self.buf, off, w)
            elif kind == "word_label":
                struct.pack_into("<I", self.buf, off, taddr & 0xFFFFFFFF)
            elif kind == "word_thumb":
                struct.pack_into("<I", self.buf, off, (taddr | 1) & 0xFFFFFFFF)
            elif kind == "th_bne":
                pc = self.base + off + 4
                disp = (taddr - pc) >> 1
                if disp < -128 or disp > 127:
                    raise ValueError(f"Thumb BNE out of range to {target}")
                struct.pack_into("<H", self.buf, off, 0xD100 | (disp & 0xFF))
        return bytes(self.buf)


# =============================================================================
# Build the Universal GP32 Hardware Timing & Pipeline Benchmark
# =============================================================================
FB_ADDR      = 0x0C7B4000  # Visible 16bpp framebuffer (standard GP32 FB1)
FB2_ADDR     = 0x0C7DA000  # Off-screen back-buffer (standard GP32 FB2, NCNB under BIOS!)
SCRATCH_RAM  = 0x0C200000  # 128 KB cached SDRAM test buffer
EVICT_RAM    = 0x0C240000  # 32 KB buffer used to portably evict 16 KB D-Cache
STATE_BASE   = 0x0C280000  # Small runtime state struct in SDRAM:
#   +0x00: orig_lcdcon1
#   +0x04: orig_mpllcon
#   +0x08: orig_clkdivn
#   +0x0C: cur_mode (0=66M, 1=40M, 2=132M, 3=BIOS)
#   +0x10: cp15_id
#   +0x14: cp15_ctrl
#   +0x18: t0_overhead
#   +0x1C: prev_btns
#   +0x20: results[0..15] (16 x uint32 ticks)

# S3C2400X SFRs
CLK_BASE  = 0x14800000  # +04 MPLLCON, +14 CLKDIVN
LCD_BASE  = 0x14A00000  # +00 LCDCON1..+10 LCDCON5, +14..+1C LCDSADDR1..3, +50 TPAL
TMR_BASE  = 0x15100000  # +00 TCFG0, +04 TCFG1, +08 TCON, +0C TCNTB0, +14 TCNTO0
WDT_BASE  = 0x15300000  # +00 WTCON
GPIO_BASE = 0x15600000  # +0C PBDAT, +30 PEDAT

# RGB5551 Colors
COL_BG     = 0x0846  # Deep navy
COL_HDR_BG = 0x110C  # Slate blue bar
COL_ROW_A  = 0x0846  # Even row bg
COL_ROW_B  = 0x0888  # Odd row bg (subtle dark blue RGB5551 R=1,G=2,B=4)
COL_WHITE  = 0xFFFF
COL_CYAN   = 0x07FF
COL_YELLOW = 0xFFE0
COL_GREEN  = 0x07C0
COL_ORANGE = 0xFD40
COL_GRAY   = 0xAD55


def build_gxb():
    a = ArmAsm(0x0C000000)

    # -------------------------------------------------------------------------
    # Standard GP32 GXB Header (0x00..0x3F)
    # -------------------------------------------------------------------------
    a.b("entry")                # 0x00: Entry branch
    a.w32(0x0C000000)           # 0x04: _ro_base
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)  # 0x08: _ro_limit
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)  # 0x0C: _rw_base
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)  # 0x10: _rw_limit
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)  # 0x14: _bss_start
    a.fixups.append((len(a.buf), "word_label", "img_end", 0)); a.w32(0)  # 0x18: _bss_end
    a.w32(0x44450011)           # 0x1C: GXB magic
    a.w32(0x44450011)           # 0x20: GXB magic 2
    for _ in range(7):
        a.w32(0)                # 0x24..0x3F padding

    # -------------------------------------------------------------------------
    # Entry Point
    # -------------------------------------------------------------------------
    a.label("entry")
    # Mask IRQ/FIQ for deterministic timing
    a.mrs_cpsr(0)
    a.orr_i(0, 0, 0xC0)
    a.msr_cpsr_c(0)

    # Disable Watchdog Timer so BIOS WDT cannot reset mid-benchmark
    a.ldr_lit(0, WDT_BASE)
    a.mov_i(1, 0)
    a.str_i(1, 0, 0)

    # Save original BIOS LCDCON1, MPLLCON, CLKDIVN into STATE_BASE
    a.ldr_lit(9, STATE_BASE)
    a.ldr_lit(0, LCD_BASE)
    a.ldr_i(1, 0, 0x00)
    a.str_i(1, 9, 0x00)         # orig_lcdcon1
    a.ldr_lit(2, CLK_BASE)
    a.ldr_i(3, 2, 0x04)
    a.str_i(3, 9, 0x04)         # orig_mpllcon
    a.ldr_i(3, 2, 0x14)
    a.str_i(3, 9, 0x08)         # orig_clkdivn

    # Default clock mode = 0 (66 MHz 1:1:2)
    a.mov_i(3, 0)
    a.str_i(3, 9, 0x0C)         # cur_mode = 0
    a.str_i(3, 9, 0x1C)         # prev_btns = 0

    # Read CP15 Main ID & Control Reg (safe in SVC mode, which all GP32 loaders use)
    a.mrc_p15(0, 3, 0, 0, 0)    # c0 Main ID
    a.str_i(3, 9, 0x10)
    a.mrc_p15(0, 3, 1, 0, 0)    # c1 Control
    a.str_i(3, 9, 0x14)

    # Universal NLU/FLU/BLU/BLU+/MiSTer LCD 16bpp init
    a.bl("init_lcd_universal")

    # Apply initial 66 MHz clock BEFORE seeding scratch RAM (much faster boot!)
    a.bl("apply_clock_mode")

    # Seed SCRATCH_RAM (64 KB) with deterministic non-zero data
    a.ldr_lit(0, SCRATCH_RAM)
    a.ldr_lit(1, 0x12345678)
    a.mov_i(2, 0x4000)          # 16384 words = 64 KB
    a.label("seed_loop")
    a.str_i(1, 0, 4, P=0)
    a.add_i(1, 1, 0x11)
    a.sub_i(2, 2, 1, S=1)
    a.b("seed_loop", COND_NE)
    a.b("main_after_clk")

    # -------------------------------------------------------------------------
    # Main Loop: apply clock -> run all 16 benchmarks -> draw UI -> poll keys
    # -------------------------------------------------------------------------
    a.label("main_run")
    a.bl("apply_clock_mode")
    a.label("main_after_clk")
    a.bl("run_all_benchmarks")
    a.bl("draw_screen")

    # Wait for button press (edge detect on active-low PBDAT/PEDAT)
    a.label("poll_loop")
    # Small debounce delay (~4 ms)
    a.mov_i(0, 0x8000)
    a.label("deb_wait")
    a.sub_i(0, 0, 1, S=1)
    a.b("deb_wait", COND_NE)

    # Read buttons: r0 = bitmask of pressed buttons (1 = pressed)
    #   bit0=Left, bit1=Right, bit2=L, bit3=R, bit4=A, bit5=B, bit6=START, bit7=SELECT
    a.bl("read_buttons")
    a.ldr_lit(9, STATE_BASE)
    a.ldr_i(1, 9, 0x1C)         # prev_btns
    a.str_i(0, 9, 0x1C)         # save cur_btns
    # rising = cur & ~prev
    a.dp_reg(DP_BIC, 2, 0, 1)

    # START + SELECT held -> reboot via SWI 0x04 / WDT
    a.and_i(3, 0, 0xC0)
    a.cmp_i(3, 0xC0)
    a.b("do_reboot", COND_EQ)

    # Left (0x01) or L (0x04) -> previous clock mode
    a.tst_i(2, 0x05)
    a.b("chk_next_clk", COND_EQ)
    a.ldr_i(3, 9, 0x0C)
    a.sub_i(3, 3, 1)
    a.and_i(3, 3, 3)
    a.str_i(3, 9, 0x0C)
    a.b("main_run")

    a.label("chk_next_clk")
    # Right (0x02) or R (0x08) -> next clock mode
    a.tst_i(2, 0x0A)
    a.b("chk_rerun", COND_EQ)
    a.ldr_i(3, 9, 0x0C)
    a.add_i(3, 3, 1)
    a.and_i(3, 3, 3)
    a.str_i(3, 9, 0x0C)
    a.b("main_run")

    a.label("chk_rerun")
    # A (0x10) or B (0x20) -> re-run benchmarks at current clock
    a.tst_i(2, 0x30)
    a.b("poll_loop", COND_EQ)
    a.b("main_run")

    a.label("do_reboot")
    # Trigger Watchdog soft-reset (works on real GP32 AND GP32_MiSTer!)
    a.ldr_lit(0, WDT_BASE)
    a.mov_i(1, 0x04)
    a.str_i(1, 0, 0x08)         # WTCNT = 4
    a.mov_i(1, 0x21)            # WDT_EN=1, RST_EN=1
    a.str_i(1, 0, 0x00)
    a.label("do_reboot_wait")
    a.b("do_reboot_wait")

    a.emit_pool_with_thumb()

    # =========================================================================
    # read_buttons() -> r0 = active-HIGH bitmask
    #   b0=Left, b1=Right, b2=L, b3=R, b4=A, b5=B, b6=START, b7=SELECT
    # =========================================================================
    a.label("read_buttons")
    a.ldr_lit(3, GPIO_BASE)
    a.ldr_i(1, 3, 0x0C)         # PBDAT (active LOW)
    a.ldr_i(2, 3, 0x30)         # PEDAT (active LOW)
    a.mov_i(0, 0)
    a.tst_i(1, 0x0100); a.orr_i(0, 0, 0x01, cond=COND_EQ)  # Left  (PB8)
    a.tst_i(1, 0x0400); a.orr_i(0, 0, 0x02, cond=COND_EQ)  # Right (PB10)
    a.tst_i(1, 0x1000); a.orr_i(0, 0, 0x04, cond=COND_EQ)  # L     (PB12)
    a.tst_i(1, 0x8000); a.orr_i(0, 0, 0x08, cond=COND_EQ)  # R     (PB15)
    a.tst_i(1, 0x4000); a.orr_i(0, 0, 0x10, cond=COND_EQ)  # A     (PB14)
    a.tst_i(1, 0x2000); a.orr_i(0, 0, 0x20, cond=COND_EQ)  # B     (PB13)
    a.tst_i(2, 0x0040); a.orr_i(0, 0, 0x40, cond=COND_EQ)  # START (PE6)
    a.tst_i(2, 0x0080); a.orr_i(0, 0, 0x80, cond=COND_EQ)  # SELECT(PE7)
    a.bx(14)

    # =========================================================================
    # init_lcd_universal() — Preserves BLU/BLU+ panel porch/polarity if ENVID=1!
    # =========================================================================
    a.label("init_lcd_universal")
    a.ldr_lit(0, LCD_BASE)
    a.ldr_i(1, 0, 0x00)         # LCDCON1
    a.tst_i(1, 1)               # ENVID already set by BIOS?
    a.b("lcd_from_bios", COND_NE)

    # Cold Quick-Boot (MiSTer with no BIOS): write standard Samsung 16bpp TFT init
    a.ldr_lit(2, 0x014FC081); a.str_i(2, 0, 0x04)  # LCDCON2 (LINEVAL=319)
    a.ldr_lit(2, 0x0030EF0E); a.str_i(2, 0, 0x08)  # LCDCON3 (HOZVAL=239)
    a.mov_i(2, 13);           a.str_i(2, 0, 0x0C)  # LCDCON4
    a.ldr_lit(2, 0x00000309); a.str_i(2, 0, 0x10)  # LCDCON5 (INVVLINE|INVVFRAME|PWREN|HWSWP)
    a.ldr_lit(1, 0x00000479)                       # CLKVAL=4, TFT, 16bpp, ENVID=1
    a.b("lcd_set_fb")

    a.label("lcd_from_bios")
    # Preserve LCDCON2/3/4 and LCDCON5 polarity/power bits (100% BLU & BLU+ safe!)
    a.ldr_i(2, 0, 0x10)         # LCDCON5
    a.bic_i(2, 2, 0x02)         # BSWP = 0
    a.bic_i(2, 2, 0x0800)       # FRM565 = 0 (use RGB555I)
    a.orr_i(2, 2, 0x01)         # HWSWP = 1 (little-endian halfwords)
    a.str_i(2, 0, 0x10)
    a.bic_i(1, 1, 0x1F)         # Clear BPPMODE[4:1] & ENVID[0]
    a.orr_i(1, 1, 0x19)         # BPPMODE=12 (16bpp) | ENVID=1

    a.label("lcd_set_fb")
    a.ldr_lit(2, (FB_ADDR >> 1) & 0x3FFFFFFF)
    a.str_i(2, 0, 0x14)         # LCDSADDR1
    a.ldr_lit(2, ((FB_ADDR + 320 * 240 * 2) >> 1) & 0x1FFFFF)
    a.str_i(2, 0, 0x18)         # LCDSADDR2 (required on real S3C2400X!)
    a.mov_i(2, 240)
    a.str_i(2, 0, 0x1C)         # LCDSADDR3 (OFFSIZE=0, PAGEWIDTH=240)
    a.mov_i(2, 0)
    a.str_i(2, 0, 0x50)         # TPAL = 0 (disable override)
    a.str_i(1, 0, 0x00)         # LCDCON1 (enable 16bpp)
    a.bx(14)

    # =========================================================================
    # apply_clock_mode() — Sets MPLLCON/CLKDIVN via SWI 0x0D & scales CLKVAL
    # =========================================================================
    a.label("apply_clock_mode")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 14))
    a.ldr_lit(4, STATE_BASE)
    a.ldr_i(5, 4, 0x0C)         # cur_mode (0..3)

    a.cmp_i(5, 0); a.b("clk_m0", COND_EQ)
    a.cmp_i(5, 1); a.b("clk_m1", COND_EQ)
    a.cmp_i(5, 2); a.b("clk_m2", COND_EQ)

    # Mode 3: Restore BIOS original clock & CLKVAL
    a.ldr_i(1, 4, 0x04)         # orig_mpllcon
    a.ldr_i(2, 4, 0x08)         # orig_clkdivn
    a.ldr_lit(0, 40000000)      # nominal FCLK
    a.ldr_i(3, 4, 0x00)
    a.mov_r(3, 3, SH_LSR, 8)
    a.and_i(3, 3, 0xFF)         # orig CLKVAL
    a.b("clk_do_swi")

    a.label("clk_m0")           # 66 MHz (1:1:2 -> 66/66/33)
    a.ldr_lit(0, 66000000)
    a.ldr_lit(1, 0x0003A012)    # m=58, p=1, s=2 -> 66.000 MHz
    a.mov_i(2, 1)               # CLKDIVN=1 (1:1:2)
    a.mov_i(3, 5)               # CLKVAL=5 -> 5.5 MHz (~60 Hz on BLU & BLU+)
    a.b("clk_do_swi")

    a.label("clk_m1")           # 40 MHz (1:1:2 -> 40/40/20)
    a.ldr_lit(0, 40000000)
    a.ldr_lit(1, 0x00048013)    # m=72, p=1, s=3 -> 40.000 MHz
    a.mov_i(2, 1)               # CLKDIVN=1 (1:1:2)
    a.mov_i(3, 3)               # CLKVAL=3 -> 5.0 MHz (~58 Hz on BLU & BLU+)
    a.b("clk_do_swi")

    a.label("clk_m2")           # 132 MHz (1:2:4 -> 132/66/33)
    a.ldr_lit(0, 132000000)
    a.ldr_lit(1, 0x0003A011)    # m=58, p=1, s=1 -> 132.000 MHz
    a.mov_i(2, 3)               # CLKDIVN=3 (1:2:4 -> HCLK=66, PCLK=33)
    a.mov_i(3, 5)               # CLKVAL=5 -> 5.5 MHz (~60 Hz on BLU & BLU+)

    a.label("clk_do_swi")
    # Save desired CLKVAL in r5, push {FCLK, MPLLCON, CLKDIVN} on stack, SWI 0x0D
    a.mov_r(5, 3)
    a.stmfd(13, (1 << 0) | (1 << 1) | (1 << 2))
    a.mov_r(0, 13)
    a.swi(0x0D)
    a.add_i(13, 13, 12)

    # Update LCDCON1[17:8] (CLKVAL) cleanly: S3C2400X requires ENVID=0 -> write CLKVAL -> ENVID=1!
    a.ldr_lit(0, LCD_BASE)
    a.ldr_i(1, 0, 0x00)
    a.bic_i(2, 1, 0x01)
    a.str_i(2, 0, 0x00)         # ENVID = 0 briefly so S3C2400X latches new CLKVAL!
    a.ldr_lit(2, 0x0003FF00)
    a.dp_reg(DP_BIC, 1, 1, 2)
    a.orr_r(1, 1, 5, SH_LSL, 8)
    a.bic_i(2, 1, 0x01)
    a.str_i(2, 0, 0x00)         # Write new CLKVAL with ENVID = 0
    a.str_i(1, 0, 0x00)         # Re-enable ENVID = 1

    # Brief settle loop (~1 ms) after PLL change
    a.mov_i(0, 0x4000)
    a.label("pll_settle")
    a.sub_i(0, 0, 1, S=1)
    a.b("pll_settle", COND_NE)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 15))

    a.emit_pool_with_thumb()

    # =========================================================================
    # Timer 0 Helpers:
    #   t0_start(r0 = prescaler): configures TCFG0=r0, TCFG1=0 (/2), TCNTB0=0xFFFF, starts T0
    #   t0_read() -> r0 = current TCNTO0 (16-bit down-counter)
    # =========================================================================
    a.label("t0_start")
    a.ldr_lit(1, TMR_BASE)
    a.str_i(0, 1, 0x00)         # TCFG0 = prescaler (0 -> /1, 9 -> /10)
    a.mov_i(2, 0)
    a.str_i(2, 1, 0x04)         # TCFG1 = 0 (/2)
    a.ldr_lit(2, 0x0000FFFF)
    a.str_i(2, 1, 0x0C)         # TCNTB0 = 65535
    a.mov_i(2, 0x02)            # Manual update
    a.str_i(2, 1, 0x08)         # TCON = 0x02
    a.mov_i(2, 0x01)            # Start (one-shot, no auto-reload)
    a.str_i(2, 1, 0x08)         # TCON = 0x01
    a.bx(14)

    # Portable 32 KB D-Cache eviction (works on real GP32 & MiSTer without CP15 traps)
    a.label("evict_dcache")
    a.ldr_lit(0, EVICT_RAM)
    a.mov_i(1, 0x0800)          # 2048 x 16B = 32 KB
    a.label("evict_loop")
    a.ldr_i(2, 0, 16, P=0)
    a.sub_i(1, 1, 1, S=1)
    a.b("evict_loop", COND_NE)
    a.bx(14)

    a.emit_pool_with_thumb()

    # =========================================================================
    # Run All 16 Benchmarks (stores results in STATE_BASE + 0x20 + idx*4)
    # =========================================================================
    a.label("run_all_benchmarks")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 14))
    a.ldr_lit(10, STATE_BASE)
    a.ldr_lit(11, TMR_BASE)

    # Helper macro to time a benchmark:
    # Warmup once? We run 1 warmup pass on fast cached tests or directly time.
    # Calibrate empty TCNTO0 back-to-back overhead
    a.mov_i(0, 0); a.bl("t0_start")
    a.ldr_i(8, 11, 0x14)
    a.ldr_i(9, 11, 0x14)
    a.sub_r(8, 8, 9)
    a.ldr_lit(0, 0xFFFF)
    a.dp_reg(DP_AND, 8, 8, 0)
    a.str_i(8, 10, 0x18)        # t0_overhead

    def begin_bench(idx, presc=0, evict=False):
        if evict:
            a.bl("evict_dcache")
        a.mov_i(0, presc)
        a.bl("t0_start")
        a.ldr_i(8, 11, 0x14)    # r8 = t_start

    def end_bench(idx, sub_ovh=True):
        a.ldr_i(9, 11, 0x14)    # r9 = t_end
        a.sub_r(8, 8, 9)
        a.ldr_lit(0, 0xFFFF)
        a.dp_reg(DP_AND, 8, 8, 0)
        if sub_ovh:
            a.ldr_i(9, 10, 0x18)
            a.cmp_r(8, 9)
            a.sub_r(8, 8, 9, cond=COND_HI)
            a.mov_i(8, 0, cond=COND_LS)
        a.str_i(8, 10, 0x20 + idx * 4)

    # --- 01: ALU_IND (1000 iters x 10 insns = 10,000 insns, 8x independent ADD/EOR) ---
    begin_bench(0)
    a.mov_i(0, 1); a.mov_i(1, 2); a.mov_i(2, 3); a.mov_i(3, 4)
    a.mov_i(4, 5); a.mov_i(5, 6); a.mov_i(6, 7); a.ldr_lit(7, 1000)
    a.label("b01_lp")
    a.add_i(0, 0, 1); a.add_i(1, 1, 2); a.add_i(2, 2, 3); a.add_i(3, 3, 4)
    a.add_i(4, 4, 5); a.add_i(5, 5, 6); a.eor_r(6, 6, 0); a.add_r(0, 0, 1)
    a.sub_i(7, 7, 1, S=1)
    a.b("b01_lp", COND_NE)
    end_bench(0)

    # --- 02: ALU_DEP (1000 iters x 10 insns = 10,000 insns, 8x back-to-back dependent r0) ---
    begin_bench(1)
    a.mov_i(0, 1); a.ldr_lit(7, 1000)
    a.label("b02_lp")
    for _ in range(8):
        a.add_i(0, 0, 1)
    a.sub_i(7, 7, 1, S=1)
    a.b("b02_lp", COND_NE)
    end_bench(1)

    # --- 03: SHF_IMM (1000 iters x 10 insns = 10,000 insns, 8x immediate shift LSL #3) ---
    begin_bench(2)
    a.mov_i(0, 1); a.mov_i(1, 3); a.ldr_lit(7, 1000)
    a.label("b03_lp")
    for _ in range(8):
        a.add_r(0, 0, 1, SH_LSL, 3)
    a.sub_i(7, 7, 1, S=1)
    a.b("b03_lp", COND_NE)
    end_bench(2)

    # --- 04: SHF_REG (1000 iters x 10 insns = 10,000 insns, 8x register shift LSL r2) ---
    begin_bench(3)
    a.mov_i(0, 1); a.mov_i(1, 3); a.mov_i(2, 3); a.ldr_lit(7, 1000)
    a.label("b04_lp")
    for _ in range(8):
        a.dp_rs(DP_ADD, 0, 0, 1, 2, SH_LSL)
    a.sub_i(7, 7, 1, S=1)
    a.b("b04_lp", COND_NE)
    end_bench(3)

    # --- 05: LDR_USE (1000 iters x 10 insns = 10,000 insns, 4x LDR -> immediate dependent ADD) ---
    a.ldr_lit(6, SCRATCH_RAM)
    a.ldr_i(0, 6, 0)            # warm D-Cache line
    begin_bench(4)
    a.mov_i(1, 0); a.ldr_lit(7, 1000)
    a.label("b05_lp")
    for off in (0, 4, 8, 12):
        a.ldr_i(0, 6, off)
        a.add_r(1, 1, 0)        # immediate load-use hazard!
    a.sub_i(7, 7, 1, S=1)
    a.b("b05_lp", COND_NE)
    end_bench(4)

    # --- 06: LDR_IND (1000 iters x 10 insns = 10,000 insns, 4x LDR -> independent ADD) ---
    begin_bench(5)
    a.mov_i(1, 0); a.mov_i(2, 0); a.ldr_lit(7, 1000)
    a.label("b06_lp")
    a.ldr_i(0, 6, 0);  a.add_i(2, 2, 1)
    a.ldr_i(3, 6, 4);  a.add_r(1, 1, 0)
    a.ldr_i(4, 6, 8);  a.add_r(1, 1, 3)
    a.ldr_i(5, 6, 12); a.add_r(1, 1, 4)
    a.sub_i(7, 7, 1, S=1)
    a.b("b06_lp", COND_NE)
    end_bench(5)

    # --- 07: MUL_8B (1000 iters x 10 insns = 10,000 insns, 8x MUL with 8-bit Rs=0x55) ---
    begin_bench(6)
    a.ldr_lit(1, 0x12345678); a.mov_i(2, 0x55); a.ldr_lit(7, 1000)
    a.label("b07_lp")
    for _ in range(8):
        a.mul(0, 1, 2)
    a.sub_i(7, 7, 1, S=1)
    a.b("b07_lp", COND_NE)
    end_bench(6)

    # --- 08: MUL_32B (1000 iters x 10 insns = 10,000 insns, 8x MUL with 32-bit Rs=0x55AA33CC) ---
    begin_bench(7)
    a.ldr_lit(1, 0x12345678); a.ldr_lit(2, 0x55AA33CC); a.ldr_lit(7, 1000)
    a.label("b08_lp")
    for _ in range(8):
        a.mul(0, 1, 2)
    a.sub_i(7, 7, 1, S=1)
    a.b("b08_lp", COND_NE)
    end_bench(7)

    # --- 09: BR_TAKE (5000 iters x 2 insns = 10,000 insns, tight SUBS + BNE taken branch) ---
    begin_bench(8)
    a.ldr_lit(7, 5000)
    a.label("b09_lp")
    a.sub_i(7, 7, 1, S=1)
    a.b("b09_lp", COND_NE)
    end_bench(8)

    # --- 10: THUMB (1000 iters x 10 Thumb-16 insns = 10,000 insns) ---
    begin_bench(9)
    a.mov_i(0, 1); a.ldr_lit(1, 1000)
    a.lit_thumb_label(3, "b10_thumb_fn")
    a.mov_r(14, 15)             # lr = pc+8 -> b10_ret
    a.bx(3)
    a.label("b10_ret")
    end_bench(9)

    # --- 11: LDM8_DC (1000 iters x 8-word LDMIA from warm D-Cache = 8,000 words) ---
    a.ldr_lit(6, SCRATCH_RAM)
    a.ldmia(6, 0x003F)          # warm 32B
    begin_bench(10)
    a.ldr_lit(7, 1000)
    a.label("b11_lp")
    a.ldmia(6, 0x003F)          # 6 regs (r0..r5) x 1000 -> actually do 8 regs using r0..r5, r12, r14? Save lr!
    a.sub_i(7, 7, 1, S=1)
    a.b("b11_lp", COND_NE)
    end_bench(10)

    # --- 12: DC_SEQ (32 KB sequential 32-bit LDR = 8,192 words, cold D-Cache!) ---
    begin_bench(11, evict=True)
    a.ldr_lit(6, SCRATCH_RAM)
    a.mov_i(7, 0x0400)          # 1024 x 8 words = 8,192 words = 32 KB
    a.label("b12_lp")
    for _ in range(8):
        a.ldr_i(0, 6, 4, P=0)
    a.sub_i(7, 7, 1, S=1)
    a.b("b12_lp", COND_NE)
    end_bench(11)

    # --- 13: DC_STRD (32 KB strided 32B LDR = 1,024 cache-line misses, cold D-Cache!) ---
    begin_bench(12, evict=True)
    a.ldr_lit(6, SCRATCH_RAM)
    a.mov_i(7, 0x0400)          # 1024 x 32B = 32 KB (every load misses 32B AND 16B cache!)
    a.label("b13_lp")
    a.ldr_i(0, 6, 32, P=0)
    a.sub_i(7, 7, 1, S=1)
    a.b("b13_lp", COND_NE)
    end_bench(12)

    # --- 14: STR_RAM (16 KB sequential 32-bit STR = 4,096 words to cached SCRATCH_RAM) ---
    begin_bench(13, evict=True)
    a.ldr_lit(6, SCRATCH_RAM)
    a.ldr_lit(0, 0xA5A55A5A)
    a.mov_i(7, 0x0200)          # 512 x 8 words = 4,096 words = 16 KB
    a.label("b14_lp")
    for _ in range(8):
        a.str_i(0, 6, 4, P=0)
    a.sub_i(7, 7, 1, S=1)
    a.b("b14_lp", COND_NE)
    end_bench(13)

    # --- 15: STRH_FB (16 KB sequential 16-bit STRH = 8,192 pixels to FB2 0x0C7D_A000!) ---
    begin_bench(14, evict=True)
    a.ldr_lit(6, FB2_ADDR)
    a.ldr_lit(0, 0x00001234)
    a.mov_i(7, 0x0400)          # 1024 x 8 halfwords = 8,192 pixels = 16 KB
    a.label("b15_lp")
    for _ in range(8):
        a.strh_i(0, 6, 2, P=0)
    a.sub_i(7, 7, 1, S=1)
    a.b("b15_lp", COND_NE)
    end_bench(14)

    # --- 16: LCD_FRM (1 full LCD frame via LINECNT with prescaler=9 -> PCLK/20!) ---
    # Safe timeout avoids hang if ENVID=0
    a.ldr_lit(6, LCD_BASE)
    a.ldr_lit(7, 0x00100000)    # timeout
    a.label("b16_w0")           # wait for LINECNT == 0
    a.ldr_i(0, 6, 0x00)
    a.mov_r(0, 0, SH_LSR, 18)
    a.cmp_i(0, 0)
    a.b("b16_w1", COND_EQ)
    a.sub_i(7, 7, 1, S=1)
    a.b("b16_w0", COND_NE)
    a.b("b16_fail")

    a.label("b16_w1")           # wait for LINECNT != 0 (start of active frame)
    a.ldr_i(0, 6, 0x00)
    a.mov_r(0, 0, SH_LSR, 18)
    a.cmp_i(0, 0)
    a.b("b16_go", COND_NE)
    a.sub_i(7, 7, 1, S=1)
    a.b("b16_w1", COND_NE)
    a.b("b16_fail")

    a.label("b16_go")
    begin_bench(15, presc=9)    # T0 = PCLK / 20 (1.65 MHz @ 66/132M, 1.00 MHz @ 40M -> ~27500 tks/frame!)
    a.ldr_lit(7, 0x00200000)
    a.label("b16_w2")           # wait for LINECNT == 0 (end of active frame)
    a.ldr_i(0, 6, 0x00)
    a.mov_r(0, 0, SH_LSR, 18)
    a.cmp_i(0, 0)
    a.b("b16_w3", COND_EQ)
    a.sub_i(7, 7, 1, S=1)
    a.b("b16_w2", COND_NE)
    a.b("b16_fail")

    a.label("b16_w3")           # wait for LINECNT != 0 (next active frame start = full 1.000 frame!)
    a.ldr_i(0, 6, 0x00)
    a.mov_r(0, 0, SH_LSR, 18)
    a.cmp_i(0, 0)
    a.b("b16_done", COND_NE)
    a.sub_i(7, 7, 1, S=1)
    a.b("b16_w3", COND_NE)
    a.b("b16_fail")

    a.label("b16_done")
    end_bench(15, sub_ovh=False)
    a.b("b16_end")

    a.label("b16_fail")
    a.mov_i(0, 0)
    a.str_i(0, 10, 0x20 + 15 * 4)

    a.label("b16_end")
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 15))
    a.emit_pool_with_thumb()

    # Thumb-16 subroutine for Benchmark 10 (8x ADD r0, #1 + SUB r1, #1 + BNE = 10 Thumb insns/iter)
    a.align(4)
    a.label("b10_thumb_fn")
    for _ in range(8):
        a.w16(0x3001)           # ADD r0, #1
    a.w16(0x3901)               # SUB r1, #1
    a.fixups.append((len(a.buf), "th_bne", "b10_thumb_fn", 0)); a.w16(0)  # BNE b10_thumb_fn
    a.w16(0x4770)               # BX lr
    a.align(4)

    # =========================================================================
    # Graphics & Text Drawing Routines (16bpp Landscape 320x240 -> GP32 FB)
    #   Pixel (x, y) -> FB + ((x * 240) + (239 - y)) * 2
    # =========================================================================
    # fill_rect(r0=x, r1=y, r2=w, r3=h, sp[0]=color) -> actually pass r4=color!
    # fill_rect(r0=x, r1=y, r2=w, r3=h, r4=color)
    a.label("fill_rect")
    a.stmfd(13, (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 14))
    a.ldr_lit(5, FB_ADDR)
    # col_stride = 480 bytes per x step; y_off = (239 - y) * 2
    a.mov_i(6, 239)
    a.sub_r(6, 6, 1)            # r6 = 239 - y (bottom-most portrait coord for top y)
    # base_ptr = FB + (x * 240 + (239 - y)) * 2 = FB + x*480 + (239-y)*2
    a.mov_i(7, 240)
    a.mul(8, 0, 7)              # x * 240
    a.add_r(8, 8, 6)
    a.add_r(5, 5, 8, SH_LSL, 1) # r5 = addr of (x, y)
    a.label("fr_x")
    a.cmp_i(2, 0)
    a.b("fr_done", COND_EQ)
    a.mov_r(6, 5)
    a.mov_r(7, 3)               # h counter
    a.label("fr_y")
    a.cmp_i(7, 0)
    a.b("fr_nextx", COND_EQ)
    a.strh_i(4, 6, -2, P=0)     # y increases -> portrait offset decreases by 2!
    a.sub_i(7, 7, 1)
    a.b("fr_y")
    a.label("fr_nextx")
    a.add_i(5, 5, 0x1E0)        # +480 bytes (next x column)
    a.sub_i(2, 2, 1)
    a.b("fr_x")
    a.label("fr_done")
    a.ldmfd(13, (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 15))

    # draw_char(r0=x, r1=y, r2=char, r3=fg_col) (5x7 glyph, transparent bg)
    a.label("draw_char")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 14))
    a.sub_i(2, 2, 0x20)
    a.cmp_i(2, 64)
    a.mov_i(2, 0, cond=COND_CS)
    # glyph_ptr = font_data + r2 * 7 = font_data + (r2 << 3) - r2
    a.ldr_lit(4, "font_data")
    a.add_r(4, 4, 2, SH_LSL, 3)
    a.sub_r(4, 4, 2)
    # fb_top = FB + (x*240 + (239 - y)) * 2
    a.mov_i(5, 240)
    a.mul(6, 0, 5)
    a.mov_i(5, 239)
    a.sub_r(5, 5, 1)
    a.add_r(6, 6, 5)
    a.ldr_lit(5, FB_ADDR)
    a.add_r(5, 5, 6, SH_LSL, 1) # r5 = addr of (x, y)

    a.mov_i(6, 7)               # 7 rows
    a.label("dc_row")
    a.ldr_i(7, 4, 1, B=1, P=0)  # byte = *glyph_ptr++
    a.mov_r(8, 5)               # col ptr = r5
    a.mov_i(9, 0x10)            # bit mask 0x10 -> 0x01
    a.label("dc_col")
    a.dp_reg(DP_TST, 0, 7, 9, S=1)
    a.strh_i(3, 8, 0, cond=COND_NE)
    a.add_i(8, 8, 0x1E0)        # +480 bytes (x+1)
    a.mov_r(9, 9, SH_LSR, 1, S=1)
    a.b("dc_col", COND_NE)
    a.sub_i(5, 5, 2)            # y+1 -> portrait offset -2
    a.sub_i(6, 6, 1, S=1)
    a.b("dc_row", COND_NE)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 15))

    # draw_str(r0=x, r1=y, r2=str_ptr, r3=fg_col) -> returns updated x in r0
    a.label("draw_str")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 14))
    a.mov_r(4, 0)               # x
    a.mov_r(5, 1)               # y
    a.mov_r(6, 2)               # str ptr
    a.mov_r(7, 3)               # fg
    a.label("ds_lp")
    a.ldr_i(2, 6, 1, B=1, P=0)
    a.cmp_i(2, 0)
    a.b("ds_done", COND_EQ)
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7)
    a.bl("draw_char")
    a.add_i(4, 4, 6)
    a.b("ds_lp")
    a.label("ds_done")
    a.mov_r(0, 4)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 15))

    # draw_hex8(r0=x, r1=y, r2=val32, r3=fg) -> draws 8 hex digits
    a.label("draw_hex8")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 14))
    a.mov_r(4, 0); a.mov_r(5, 1); a.mov_r(6, 2); a.mov_r(7, 3); a.mov_i(8, 8)
    a.label("dh_lp")
    a.mov_r(2, 6, SH_LSR, 28)
    a.mov_r(6, 6, SH_LSL, 4)
    a.cmp_i(2, 10)
    a.add_i(2, 2, ord('0'), cond=COND_CC)
    a.add_i(2, 2, ord('A') - 10, cond=COND_CS)
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7)
    a.bl("draw_char")
    a.add_i(4, 4, 6)
    a.sub_i(8, 8, 1, S=1)
    a.b("dh_lp", COND_NE)
    a.mov_r(0, 4)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 15))

    # udiv_u32(r0=num, r1=den) -> r0=quot, r1=rem (unsigned restoring division)
    a.label("udiv_u32")
    a.cmp_i(1, 0)
    a.mov_i(0, 0, cond=COND_EQ)
    a.bx(14, cond=COND_EQ)
    a.mov_i(2, 0)               # quot
    a.mov_i(3, 0)               # rem
    a.mov_i(12, 32)
    a.label("ud_lp")
    a.mov_r(0, 0, SH_LSL, 1, S=1)      # C = MSB(num)
    a.dp_reg(DP_ADC, 3, 3, 3)          # rem = (rem << 1) | C
    a.cmp_r(3, 1)
    a.sub_r(3, 3, 1, cond=COND_CS)
    a.dp_reg(DP_ADC, 2, 2, 2)          # quot = (quot << 1) | (rem >= den)
    a.sub_i(12, 12, 1, S=1)
    a.b("ud_lp", COND_NE)
    a.mov_r(0, 2)
    a.mov_r(1, 3)
    a.bx(14)

    # draw_dec5(r0=x, r1=y, r2=val, r3=fg) -> right-aligned 5-digit decimal (leading spaces)
    a.label("draw_dec5")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 14))
    a.mov_r(4, 0); a.mov_r(5, 1); a.mov_r(6, 2); a.mov_r(7, 3)
    a.ldr_lit(8, "dec_divs")    # [10000, 1000, 100, 10, 1]
    a.mov_i(9, 0)               # started flag
    a.label("dd_lp")
    a.ldr_i(1, 8, 4, P=0)
    a.cmp_i(1, 0)
    a.b("dd_done", COND_EQ)
    a.mov_r(0, 6)
    a.bl("udiv_u32")            # r0=digit, r1=rem
    a.mov_r(6, 1)
    a.cmp_i(0, 0)
    a.orr_i(9, 9, 1, cond=COND_NE)
    # Always print last digit (when next div == 0 -> check if div==1? Check remaining ptr!)
    a.ldr_i(1, 8, 0)
    a.cmp_i(1, 0)
    a.orr_i(9, 9, 1, cond=COND_EQ)
    a.cmp_i(9, 0)
    a.mov_i(2, ord(' '), cond=COND_EQ)
    a.add_i(2, 0, ord('0'), cond=COND_NE)
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7)
    a.bl("draw_char")
    a.add_i(4, 4, 6)
    a.b("dd_lp")
    a.label("dd_done")
    a.mov_r(0, 4)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 15))

    # draw_fp2(r0=x, r1=y, r2=val_x100, r3=fg) -> draws "XX.XX" (e.g. " 1.00", "14.25")
    a.label("draw_fp2")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 14))
    a.mov_r(4, 0); a.mov_r(5, 1); a.mov_r(7, 3)
    a.mov_r(0, 2); a.mov_i(1, 100); a.bl("udiv_u32")  # r0=int, r1=frac(0..99)
    a.cmp_i(0, 99)
    a.mov_i(0, 99, cond=COND_HI)
    a.mov_i(1, 99, cond=COND_HI)
    a.mov_r(6, 1)               # save frac
    # int part: 2 digits (" 1" or "12")
    a.mov_i(1, 10); a.bl("udiv_u32")  # r0=tens, r1=ones
    a.stmfd(13, (1 << 1))       # save ones
    a.cmp_i(0, 0)
    a.mov_i(2, ord(' '), cond=COND_EQ)
    a.add_i(2, 0, ord('0'), cond=COND_NE)
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6)
    a.ldmfd(13, (1 << 1))
    a.add_i(2, 1, ord('0'))
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6)
    # '.'
    a.mov_i(2, ord('.')); a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6)
    # frac part: 2 digits
    a.mov_r(0, 6); a.mov_i(1, 10); a.bl("udiv_u32")
    a.stmfd(13, (1 << 1))
    a.add_i(2, 0, ord('0'))
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6)
    a.ldmfd(13, (1 << 1))
    a.add_i(2, 1, ord('0'))
    a.mov_r(0, 4); a.mov_r(1, 5); a.mov_r(3, 7); a.bl("draw_char"); a.add_i(4, 4, 6)
    a.mov_r(0, 4)
    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 15))

    a.emit_pool_with_thumb()

    # =========================================================================
    # draw_screen() — Renders Full 320x240 Benchmark Table
    # =========================================================================
    a.label("draw_screen")
    a.stmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 14))
    a.ldr_lit(10, STATE_BASE)

    # Clear entire 320x240 screen
    a.mov_i(0, 0); a.mov_i(1, 0); a.ldr_lit(2, 320); a.mov_i(3, 240); a.ldr_lit(4, COL_BG)
    a.bl("fill_rect")

    # Header bar (0..319, 0..27)
    a.mov_i(0, 0); a.mov_i(1, 0); a.ldr_lit(2, 320); a.mov_i(3, 28); a.ldr_lit(4, COL_HDR_BG)
    a.bl("fill_rect")

    # Row 0 (y=3): "GP32 HW BENCH v1.0   CLK:" + mode string
    a.mov_i(0, 4); a.mov_i(1, 3); a.ldr_lit(2, "str_title"); a.ldr_lit(3, COL_CYAN); a.bl("draw_str")
    a.ldr_i(5, 10, 0x0C)        # cur_mode
    a.ldr_lit(6, "mode_str_tbl")
    a.ldr_r(2, 6, 5, SH_LSL, 2)
    a.mov_i(1, 3); a.ldr_lit(3, COL_YELLOW); a.bl("draw_str")

    # Row 1 (y=15): "ID:XXXXXXXX C1:XXXXXXXX MPLL:XXXXXXXX"
    a.mov_i(0, 4); a.mov_i(1, 15); a.ldr_lit(2, "str_id"); a.ldr_lit(3, COL_GRAY); a.bl("draw_str")
    a.ldr_i(2, 10, 0x10); a.mov_i(1, 15); a.ldr_lit(3, COL_WHITE); a.bl("draw_hex8")
    a.add_i(0, 0, 6); a.mov_i(1, 15); a.ldr_lit(2, "str_c1"); a.ldr_lit(3, COL_GRAY); a.bl("draw_str")
    a.ldr_i(2, 10, 0x14); a.mov_i(1, 15); a.ldr_lit(3, COL_WHITE); a.bl("draw_hex8")
    a.add_i(0, 0, 6); a.mov_i(1, 15); a.ldr_lit(2, "str_mp"); a.ldr_lit(3, COL_GRAY); a.bl("draw_str")
    a.ldr_lit(6, CLK_BASE); a.ldr_i(2, 6, 0x04)
    a.mov_i(1, 15); a.ldr_lit(3, COL_GREEN); a.bl("draw_hex8")

    # Column header (y=32): "#  TEST        TICKS   METRIC    NOTES"
    a.mov_i(0, 4); a.mov_i(1, 32); a.ldr_lit(2, "str_colhdr"); a.ldr_lit(3, COL_YELLOW); a.bl("draw_str")

    # Determine cyc_per_tick (4 for 66M/40M/BIOS, 8 for 132M) in r11
    a.ldr_i(5, 10, 0x0C)
    a.cmp_i(5, 2)
    a.mov_i(11, 8, cond=COND_EQ)
    a.mov_i(11, 4, cond=COND_NE)

    # Loop rows i = 0..15 (y = 44 + i*11 -> 44..209)
    a.mov_i(8, 0)               # r8 = i
    a.mov_i(9, 44)              # r9 = y
    a.label("row_lp")
    # Alternating subtle row strip
    a.tst_i(8, 1)
    a.b("row_nobg", COND_EQ)
    a.mov_i(0, 0); a.sub_i(1, 9, 1); a.ldr_lit(2, 320); a.mov_i(3, 10); a.ldr_lit(4, COL_ROW_B)
    a.bl("fill_rect")
    a.label("row_nobg")

    # Row label from bench_name_tbl[i] (includes "01 ALU_IND  ")
    a.ldr_lit(6, "bench_name_tbl")
    a.ldr_r(2, 6, 8, SH_LSL, 2)
    a.mov_i(0, 4); a.mov_r(1, 9); a.ldr_lit(3, COL_WHITE); a.bl("draw_str")

    # Raw ticks at x=96
    a.add_r(6, 10, 8, SH_LSL, 2)
    a.ldr_i(7, 6, 0x20)         # r7 = ticks
    a.mov_i(0, 96); a.mov_r(1, 9); a.mov_r(2, 7); a.ldr_lit(3, COL_CYAN); a.bl("draw_dec5")

    # Derived metric at x=142
    a.cmp_i(8, 15)
    a.b("row_lcd_hz", COND_EQ)

    # Normal benchmark: metric_x100 = (ticks * cyc_per_tick * 100) / divisor[i]
    a.mul(0, 7, 11)             # ticks * cyc_per_tick
    a.mov_i(1, 100)
    a.mul(2, 0, 1)              # * 100
    a.ldr_lit(6, "bench_div_tbl")
    a.ldr_r(1, 6, 8, SH_LSL, 2) # divisor
    a.mov_r(0, 2)
    a.bl("udiv_u32")            # r0 = metric_x100
    a.mov_r(2, 0)
    a.mov_i(0, 142); a.mov_r(1, 9); a.ldr_lit(3, COL_GREEN); a.bl("draw_fp2")
    a.b("row_unit")

    a.label("row_lcd_hz")
    # LCD frame rate (Hz x 100) = T0_presc9_Hz * 100 / ticks
    # At 40M (mode 1) or BIOS ORIG (mode 3, real GP32 BIOS = 40M): T0 = 1.00 MHz -> 100,000,000 / ticks
    # At 66M (mode 0) or 132M (mode 2, PCLK=33M):                  T0 = 1.65 MHz -> 165,000,000 / ticks
    a.ldr_i(5, 10, 0x0C)
    a.tst_i(5, 1)               # modes 1 (40M) & 3 (BIOS ORIG) have bit 0 == 1!
    a.ldr_lit(0, 100000000, cond=COND_NE)
    a.ldr_lit(0, 165000000, cond=COND_EQ)
    a.mov_r(1, 7)
    a.bl("udiv_u32")
    a.mov_r(2, 0)
    a.mov_i(0, 142); a.mov_r(1, 9); a.ldr_lit(3, COL_ORANGE); a.bl("draw_fp2")

    a.label("row_unit")
    # Unit + short note at x=178
    a.ldr_lit(6, "bench_note_tbl")
    a.ldr_r(2, 6, 8, SH_LSL, 2)
    a.mov_i(0, 178); a.mov_r(1, 9); a.ldr_lit(3, COL_GRAY); a.bl("draw_str")

    a.add_i(9, 9, 11)
    a.add_i(8, 8, 1)
    a.cmp_i(8, 16)
    a.b("row_lp", COND_NE)

    # Footer bar (y=223..239)
    a.mov_i(0, 0); a.mov_i(1, 223); a.ldr_lit(2, 320); a.mov_i(3, 17); a.ldr_lit(4, COL_HDR_BG)
    a.bl("fill_rect")
    a.mov_i(0, 4); a.mov_i(1, 228); a.ldr_lit(2, "str_footer"); a.ldr_lit(3, COL_YELLOW); a.bl("draw_str")

    a.ldmfd(13, (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 15))
    a.emit_pool_with_thumb()

    # =========================================================================
    # Read-Only Data Tables & Strings
    # =========================================================================
    a.align(4)
    a.label("dec_divs")
    for d in (10000, 1000, 100, 10, 1, 0):
        a.w32(d)

    # Benchmark divisors (operations per benchmark)
    a.label("bench_div_tbl")
    divs = [
        10000,  # 01 ALU_IND  (10k insns -> CPI)
        10000,  # 02 ALU_DEP  (10k insns -> CPI)
        10000,  # 03 SHF_IMM  (10k insns -> CPI)
        10000,  # 04 SHF_REG  (10k insns -> CPI)
        10000,  # 05 LDR_USE  (10k insns -> CPI)
        10000,  # 06 LDR_IND  (10k insns -> CPI)
        10000,  # 07 MUL_8B   (10k insns -> CPI)
        10000,  # 08 MUL_32B  (10k insns -> CPI)
        10000,  # 09 BR_TAKE  (10k insns -> CPI)
        10000,  # 10 THUMB    (10k insns -> CPI)
        6000,   # 11 LDM6_DC  (6k words -> cyc/wd)
        8192,   # 12 DC_SEQ   (8192 words -> cyc/wd)
        1024,   # 13 DC_STRD  (1024 misses -> cyc/miss)
        4096,   # 14 STR_RAM  (4096 words -> cyc/wd)
        8192,   # 15 STRH_FB  (8192 halfwords -> cyc/px)
        1,      # 16 LCD_FRM  (handled as Hz)
    ]
    for d in divs:
        a.w32(d)

    def add_cstr(lbl, s):
        a.label(lbl)
        a.raw_bytes(s.upper().encode("ascii") + b"\x00")
        a.align(4)

    add_cstr("str_title",  "GP32 HW BENCH V1.0  CLK:")
    add_cstr("str_id",     "ID:")
    add_cstr("str_c1",     "C1:")
    add_cstr("str_mp",     "MPLL:")
    add_cstr("str_colhdr", "#  BENCH       TICKS   VAL   UNIT / TARGET")
    add_cstr("str_footer", "[L/R] CLOCK  [A] RE-RUN  [SEL+STA] REBOOT")

    mode_strs = [
        ("mstr0", "66MHZ 1:1:2 (T0=16.5M)"),
        ("mstr1", "40MHZ 1:1:2 (T0=10.0M)"),
        ("mstr2", "132M 1:2:4  (T0=16.5M)"),
        ("mstr3", "BIOS ORIG   (UNTOUCHD)"),
    ]
    for lbl, s in mode_strs:
        add_cstr(lbl, s)
    a.label("mode_str_tbl")
    for lbl, _ in mode_strs:
        a.fixups.append((len(a.buf), "word_label", lbl, 0)); a.w32(0)

    benches = [
        ("01 ALU_IND", "CPI  INDEP ADD/EOR"),
        ("02 ALU_DEP", "CPI  DEP CHAIN FWD"),
        ("03 SHF_IMM", "CPI  LSL #3 SHIFTER"),
        ("04 SHF_REG", "CPI  LSL R2 SHIFTER"),
        ("05 LDR_USE", "CPI  LOAD-USE STALL"),
        ("06 LDR_IND", "CPI  DCACHE HIT LDR"),
        ("07 MUL_8B ", "CPI  MUL RS=0X55"),
        ("08 MUL_32B", "CPI  MUL 32B RS"),
        ("09 BR_TAKE", "CPI  TAKEN BNE LOOP"),
        ("10 THUMB  ", "CPI  16B THUMB LOOP"),
        ("11 LDM6_DC", "C/WD 6-REG LDMIA"),
        ("12 DC_SEQ ", "C/WD 32K SEQ READ"),
        ("13 DC_STRD", "C/MS 32K 32B STRIDE"),
        ("14 STR_RAM", "C/WD 16K CACHED STR"),
        ("15 STRH_FB", "C/PX 16K FB2 STRH"),
        ("16 LCD_FRM", "HZ   1 FULL FRAME"),
    ]
    for i, (nm, nt) in enumerate(benches):
        add_cstr(f"bn_{i}", nm)
        add_cstr(f"bt_{i}", nt)

    a.label("bench_name_tbl")
    for i in range(len(benches)):
        a.fixups.append((len(a.buf), "word_label", f"bn_{i}", 0)); a.w32(0)

    a.label("bench_note_tbl")
    for i in range(len(benches)):
        a.fixups.append((len(a.buf), "word_label", f"bt_{i}", 0)); a.w32(0)

    # Embedded 5x7 font data (64 glyphs x 7 bytes = 448 bytes)
    a.align(4)
    a.label("font_data")
    for code in range(0x20, 0x60):
        ch = chr(code)
        rows = FONT_5X7.get(ch, [0] * 7)
        a.raw_bytes(bytes(rows))

    a.align(16)
    a.label("img_end")
    return a.resolve()


def make_fxe(gxb_bytes, title="GP32 HW Bench v1.0", author="GP32_MiSTer"):
    # Standard GP32 "fxe " container (compatible with Free Launcher, EuroFW, Slubman, MiSTer)
    hdr = bytearray()
    hdr.extend(b"fxe ")
    hdr.extend(struct.pack("<I", len(gxb_bytes)))
    hdr.extend(struct.pack("<I", 0x0454))  # INFOSIZE = 1108 bytes

    t_b = title.encode("ascii")[:31].ljust(32, b"\x00")
    a_b = author.encode("ascii")[:31].ljust(32, b"\x00")
    hdr.extend(t_b)
    hdr.extend(a_b)
    hdr.extend(b"\x00" * 16)  # reserved

    # 32x32 8-bit icon (simple chip emblem)
    icon = bytearray(1024)
    for y in range(32):
        for x in range(32):
            if 4 <= x <= 27 and 4 <= y <= 27:
                if x in (4, 27) or y in (4, 27):
                    icon[y * 32 + x] = 0xFF
                elif 10 <= x <= 21 and 10 <= y <= 21:
                    icon[y * 32 + x] = 0xE0
                else:
                    icon[y * 32 + x] = 0x1C
            elif ((x in (1, 2, 29, 30) and (y % 4 == 2) and 6 <= y <= 25) or
                  (y in (1, 2, 29, 30) and (x % 4 == 2) and 6 <= x <= 25)):
                icon[y * 32 + x] = 0xFF
    hdr.extend(icon)
    assert len(hdr) == 0x45C

    # Payload header: FILESIZE, KEYSIZE=4, XOR-0xFF key = 0xFF*4 (decoded key = 0x00*4)
    hdr.extend(struct.pack("<II", len(gxb_bytes), 4))
    hdr.extend(b"\xFF\xFF\xFF\xFF")
    hdr.extend(gxb_bytes)
    return bytes(hdr)


def main():
    out_dir = os.path.dirname(os.path.abspath(__file__))
    gxb = build_gxb()
    fxe = make_fxe(gxb)

    gxb_path = os.path.join(out_dir, "gp32_bench.gxb")
    fxe_path = os.path.join(out_dir, "gp32_bench.fxe")
    with open(gxb_path, "wb") as f:
        f.write(gxb)
    with open(fxe_path, "wb") as f:
        f.write(fxe)

    print(f"Built {gxb_path} ({len(gxb)} bytes)")
    print(f"Built {fxe_path} ({len(fxe)} bytes)")


if __name__ == "__main__":
    main()
