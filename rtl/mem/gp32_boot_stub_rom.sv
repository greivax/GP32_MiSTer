// gp32_boot_stub_rom.sv — 1 KB ARMv4T Quick-Boot Exception Vector & SWI/IRQ Stub ROM (0x0000_0000)
// Supports b2fxec (FXP0/2/3) & libmirko/homebrew Quick-Boot without requiring official BIOS SWI 0x05:
//   SWI 0x02 (gp_setMMU), 0x04 (gp_Reset), 0x05 (GpAppExecute: copy+bss-zero+INTC-mask+jump),
//   SWI 0x09/0x0A (install/remove SWI IRQ + INTMSK unmask/mask), 0x0B (GpSysMemGet -> 0x0C78_0000),
//   SWI 0x0D (_cpu_speed -> exact FCLK/HCLK/PCLK + MPLLCON/CLKDIVN), 0x0F (GpAppPathGet),
//   plus real GP32 BIOS-compatible IRQ dispatch (clears SRCPND/INTPND & tail-jumps to naked ISR).
`timescale 1ns/1ps

module gp32_boot_stub_rom (
    input  logic        clk_sys,
    input  logic [7:0]  addr,     // Word address (256 x 32-bit = 1 KB)
    output logic [31:0] rdata
);

    always_ff @(posedge clk_sys) begin
        case (addr)
            8'h00: rdata <= 32'hEA000046; // 0x00 Reset -> exec_go (0x120: mask INTC, init IRQ/SVC SP, jump 0x0C00_0000)
            8'h01: rdata <= 32'hE1B0F00E; // 0x04 Undef -> MOVS pc, lr
            8'h02: rdata <= 32'hEA000016; // 0x08 SWI   -> swi_handler
            8'h03: rdata <= 32'hEAFFFFFE; // 0x0C Prefetch Abort -> spin
            8'h04: rdata <= 32'hEAFFFFFE; // 0x10 Data Abort -> spin
            8'h05: rdata <= 32'hE1A00000; // 0x14 Reserved -> NOP
            8'h06: rdata <= 32'hEA000001; // 0x18 IRQ   -> irq_handler
            8'h07: rdata <= 32'hE25EF004; // 0x1C FIQ   -> SUBS pc, lr, #4
            8'h08: rdata <= 32'h0C000000; // 0x20 RAM base 0x0C00_0000
            8'h09: rdata <= 32'hE92D0007; // STMFD sp!, {r0-r2}
            8'h0A: rdata <= 32'hE59F0210; // LDR r0, =0x14400000 (INTC base)
            8'h0B: rdata <= 32'hE5901014; // LDR r1, [r0, #0x14] (INTOFFSET)
            8'h0C: rdata <= 32'hE201101F; // AND r1, r1, #31
            8'h0D: rdata <= 32'hE3A02001; // MOV r2, #1
            8'h0E: rdata <= 32'hE1A02112; // MOV r2, r2, LSL r1  (1 << INTOFFSET)
            8'h0F: rdata <= 32'hE5802000; // STR r2, [r0, #0x00] (clear SRCPND)
            8'h10: rdata <= 32'hE5802010; // STR r2, [r0, #0x10] (clear INTPND)
            8'h11: rdata <= 32'hE59F01DC; // LDR r0, =0x0C7AC020
            8'h12: rdata <= 32'hE7900101; // LDR r0, [r0, r1, LSL #2]
            8'h13: rdata <= 32'hE3500000; // CMP r0, #0
            8'h14: rdata <= 32'h0A000002; // BEQ irq_null
            8'h15: rdata <= 32'hE50D0004; // STR r0, [sp, #-4]   (stash handler at old_sp-16)
            8'h16: rdata <= 32'hE8BD0007; // LDMFD sp!, {r0-r2}  (restore r0-r2 & old_sp)
            8'h17: rdata <= 32'hE51DF010; // LDR pc, [sp, #-16]  (direct tail-jump to ISR)
            8'h18: rdata <= 32'hE8BD0007; // LDMFD sp!, {r0-r2}
            8'h19: rdata <= 32'hE25EF004; // SUBS pc, lr, #4
            8'h1A: rdata <= 32'hE92D501E; // STMFD sp!, {r1-r4, r12, lr}
            8'h1B: rdata <= 32'hE51EC004; // LDR r12, [lr, #-4]
            8'h1C: rdata <= 32'hE20CC0FF; // AND r12, r12, #0xFF
            8'h1D: rdata <= 32'hE35C000B; // CMP r12, #0x0B
            8'h1E: rdata <= 32'h1A000003; // BNE chk_swi_0f
            8'h1F: rdata <= 32'hE3500005; // CMP r0, #5
            8'h20: rdata <= 32'h059F019C; // LDREQ r0, =0x0C780000
            8'h21: rdata <= 32'h159F01A8; // LDRNE r0, =0x0C7B0000
            8'h22: rdata <= 32'hEA000063; // B swi_ret
            8'h23: rdata <= 32'hE35C000F; // CMP r12, #0x0F
            8'h24: rdata <= 32'h1A000004; // BNE chk_swi_05
            8'h25: rdata <= 32'hE3A01009; // MOV r1, #9 (strlen("gp:\GPMM\"))
            8'h26: rdata <= 32'hE5801000; // STR r1, [r0]
            8'h27: rdata <= 32'hE59F0194; // LDR r0, =0x0000024C (ROM "gp:\GPMM\")
            8'h28: rdata <= 32'hEA00005D; // B swi_ret
            8'h29: rdata <= 32'hE1A00000; // NOP
            8'h2A: rdata <= 32'hE35C0005; // CMP r12, #0x05
            8'h2B: rdata <= 32'h1A00002F; // BNE chk_swi_0d
            8'h2C: rdata <= 32'hE4902004; // LDR r2, [r0], #4 (size)
            8'h2D: rdata <= 32'hE2822003; // ADD r2, r2, #3
            8'h2E: rdata <= 32'hE3C22003; // BIC r2, r2, #3
            8'h2F: rdata <= 32'hE51F30A4; // LDR r3, =0x0C000000
            8'h30: rdata <= 32'hE3520000; // CMP r2, #0
            8'h31: rdata <= 32'h0A000003; // BEQ copy_done
            8'h32: rdata <= 32'hE4904004; // LDR r4, [r0], #4
            8'h33: rdata <= 32'hE4834004; // STR r4, [r3], #4
            8'h34: rdata <= 32'hE2522004; // SUBS r2, r2, #4
            8'h35: rdata <= 32'h1AFFFFF9; // BNE copy_loop
            8'h36: rdata <= 32'hE51F00C0; // LDR r0, =0x0C000000
            8'h37: rdata <= 32'hE590401C; // LDR r4, [r0, #0x1C] (GXB magic)
            8'h38: rdata <= 32'hE59F1160; // LDR r1, =0x44450011
            8'h39: rdata <= 32'hE1540001; // CMP r4, r1
            8'h3A: rdata <= 32'h1A00000C; // BNE exec_go
            8'h3B: rdata <= 32'hE5902014; // LDR r2, [r0, #0x14] (_bss_start)
            8'h3C: rdata <= 32'hE5903018; // LDR r3, [r0, #0x18] (_bss_end)
            8'h3D: rdata <= 32'hE3C22003; // BIC r2, r2, #3
            8'h3E: rdata <= 32'hE1520000; // CMP r2, r0
            8'h3F: rdata <= 32'h3A000007; // BCC exec_go
            8'h40: rdata <= 32'hE59F111C; // LDR r1, =0x0C780000
            8'h41: rdata <= 32'hE1530001; // CMP r3, r1
            8'h42: rdata <= 32'hCA000004; // BGT exec_go
            8'h43: rdata <= 32'hE3A04000; // MOV r4, #0
            8'h44: rdata <= 32'hE1520003; // CMP r2, r3
            8'h45: rdata <= 32'h2A000001; // BCS exec_go
            8'h46: rdata <= 32'hE4824004; // STR r4, [r2], #4
            8'h47: rdata <= 32'hEAFFFFFB; // B bss_loop
            8'h48: rdata <= 32'hE59F1118; // LDR r1, =0x14400000 (INTC)
            8'h49: rdata <= 32'hE3E04000; // MVN r4, #0 (0xFFFFFFFF)
            8'h4A: rdata <= 32'hE5814008; // STR r4, [r1, #0x08] (mask all INTMSK)
            8'h4B: rdata <= 32'hE5814000; // STR r4, [r1, #0x00] (clear SRCPND)
            8'h4C: rdata <= 32'hE5814010; // STR r4, [r1, #0x10] (clear INTPND)
            8'h4D: rdata <= 32'hE59F10EC; // LDR r1, =0x0C7AC020
            8'h4E: rdata <= 32'hE3A02020; // MOV r2, #32
            8'h4F: rdata <= 32'hE3A04000; // MOV r4, #0
            8'h50: rdata <= 32'hE4814004; // STR r4, [r1], #4
            8'h51: rdata <= 32'hE2522001; // SUBS r2, r2, #1
            8'h52: rdata <= 32'h1AFFFFFC; // BNE irq_clr_loop
            8'h53: rdata <= 32'hE321F0D2; // MSR CPSR_c, #0xD2 (IRQ, I/F masked)
            8'h54: rdata <= 32'hE59FD0D4; // LDR sp, =0x0C7AE800
            8'h55: rdata <= 32'hE321F0D3; // MSR CPSR_c, #0xD3 (SVC, I/F masked)
            8'h56: rdata <= 32'hE59FD0D0; // LDR sp, =0x0C7AFF00
            8'h57: rdata <= 32'hE3A00000; // MOV r0, #0
            8'h58: rdata <= 32'hE3A01000; // MOV r1, #0
            8'h59: rdata <= 32'hE3A02000; // MOV r2, #0
            8'h5A: rdata <= 32'hE3A03000; // MOV r3, #0
            8'h5B: rdata <= 32'hE51FF154; // LDR pc, =0x0C000000
            8'h5C: rdata <= 32'hE35C000D; // CMP r12, #0x0D
            8'h5D: rdata <= 32'h1A00000F; // BNE chk_swi_09
            8'h5E: rdata <= 32'hE5901000; // LDR r1, [r0, #0] (FCLK Hz)
            8'h5F: rdata <= 32'hE5902004; // LDR r2, [r0, #4] (MPLLCON)
            8'h60: rdata <= 32'hE5903008; // LDR r3, [r0, #8] (CLKDIVN)
            8'h61: rdata <= 32'hE59F40A8; // LDR r4, =0x0C7B0000
            8'h62: rdata <= 32'hE5841000; // STR r1, [r4, #0] (FCLK)
            8'h63: rdata <= 32'hE3130002; // TST r3, #2 (HDIVN)
            8'h64: rdata <= 32'h11A010A1; // MOVNE r1, r1, LSR #1
            8'h65: rdata <= 32'hE5841004; // STR r1, [r4, #4] (HCLK)
            8'h66: rdata <= 32'hE3130001; // TST r3, #1 (PDIVN)
            8'h67: rdata <= 32'h11A010A1; // MOVNE r1, r1, LSR #1
            8'h68: rdata <= 32'hE5841008; // STR r1, [r4, #8] (PCLK)
            8'h69: rdata <= 32'hE59F4098; // LDR r4, =0x14800000
            8'h6A: rdata <= 32'hE3520000; // CMP r2, #0
            8'h6B: rdata <= 32'h15842004; // STRNE r2, [r4, #4] (MPLLCON)
            8'h6C: rdata <= 32'hE5843014; // STR r3, [r4, #0x14] (CLKDIVN)
            8'h6D: rdata <= 32'hEA000018; // B swi_ret
            8'h6E: rdata <= 32'hE35C0009; // CMP r12, #0x09
            8'h6F: rdata <= 32'h1A000008; // BNE chk_swi_0a
            8'h70: rdata <= 32'hE200201F; // AND r2, r0, #31
            8'h71: rdata <= 32'hE59F305C; // LDR r3, =0x0C7AC020
            8'h72: rdata <= 32'hE7831102; // STR r1, [r3, r2, LSL #2]
            8'h73: rdata <= 32'hE59F306C; // LDR r3, =0x14400000
            8'h74: rdata <= 32'hE5934008; // LDR r4, [r3, #8] (INTMSK)
            8'h75: rdata <= 32'hE3A01001; // MOV r1, #1
            8'h76: rdata <= 32'hE1C44211; // BIC r4, r4, r1, LSL r2 (unmask IRQ #num)
            8'h77: rdata <= 32'hE5834008; // STR r4, [r3, #8] (INTMSK)
            8'h78: rdata <= 32'hEA00000D; // B swi_ret
            8'h79: rdata <= 32'hE35C000A; // CMP r12, #0x0A
            8'h7A: rdata <= 32'h1A000009; // BNE chk_swi_04
            8'h7B: rdata <= 32'hE200201F; // AND r2, r0, #31
            8'h7C: rdata <= 32'hE59F3030; // LDR r3, =0x0C7AC020
            8'h7D: rdata <= 32'hE3A04000; // MOV r4, #0
            8'h7E: rdata <= 32'hE7834102; // STR r4, [r3, r2, LSL #2]
            8'h7F: rdata <= 32'hE59F303C; // LDR r3, =0x14400000
            8'h80: rdata <= 32'hE5934008; // LDR r4, [r3, #8] (INTMSK)
            8'h81: rdata <= 32'hE3A01001; // MOV r1, #1
            8'h82: rdata <= 32'hE1844211; // ORR r4, r4, r1, LSL r2 (mask IRQ #num)
            8'h83: rdata <= 32'hE5834008; // STR r4, [r3, #8] (INTMSK)
            8'h84: rdata <= 32'hEA000001; // B swi_ret
            8'h85: rdata <= 32'hE35C0004; // CMP r12, #0x04
            8'h86: rdata <= 32'h0AFFFFC0; // BEQ exec_go
            8'h87: rdata <= 32'hE8BD501E; // LDMFD sp!, {r1-r4, r12, lr}
            8'h88: rdata <= 32'hE1B0F00E; // MOVS pc, lr
            8'h89: rdata <= 32'h0C780000; // lit_sysmem5
            8'h8A: rdata <= 32'h0C7AC020; // lit_irq_tbl
            8'h8B: rdata <= 32'h0C7AE800; // lit_sp_irq
            8'h8C: rdata <= 32'h0C7AFF00; // lit_sp_svc
            8'h8D: rdata <= 32'h0C7B0000; // lit_sysmem_def
            8'h8E: rdata <= 32'h0000024C; // lit_path_str (ROM "gp:\GPMM\")
            8'h8F: rdata <= 32'h00000009; // lit_path_len (unused)
            8'h90: rdata <= 32'h14400000; // lit_intc
            8'h91: rdata <= 32'h14800000; // lit_clkcon
            8'h92: rdata <= 32'h44450011; // lit_gxb_magic
            8'h93: rdata <= 32'h5C3A7067; // 0x24C: "gp:\"
            8'h94: rdata <= 32'h4D4D5047; // 0x250: "GPMM"
            8'h95: rdata <= 32'h0000005C; // 0x254: "\\0\0\0"
            default: rdata <= 32'hE1A0_0000; // NOP
        endcase
    end

endmodule
