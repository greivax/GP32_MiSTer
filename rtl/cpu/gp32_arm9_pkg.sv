// gp32_arm9_pkg.sv — Shared types, opcodes, and ARMv4T constants for gp32_arm9
`timescale 1ns/1ps

/* verilator lint_off UNUSEDPARAM */
package gp32_arm9_pkg;

    // ARMv4T Processor Modes (CPSR[4:0])
    localparam logic [4:0] MODE_USR = 5'b10000;
    localparam logic [4:0] MODE_FIQ = 5'b10001;
    localparam logic [4:0] MODE_IRQ = 5'b10010;
    localparam logic [4:0] MODE_SVC = 5'b10011;
    localparam logic [4:0] MODE_ABT = 5'b10111;
    localparam logic [4:0] MODE_UND = 5'b11011;
    localparam logic [4:0] MODE_SYS = 5'b11111;

    // Exception Vector Addresses (Low Vector Offsets; OR with 0xFFFF_0000 when CP15 V=1)
    localparam logic [31:0] VEC_RESET = 32'h0000_0000;
    localparam logic [31:0] VEC_UND   = 32'h0000_0004;
    localparam logic [31:0] VEC_SWI   = 32'h0000_0008;
    localparam logic [31:0] VEC_PABT  = 32'h0000_000C;
    localparam logic [31:0] VEC_DABT  = 32'h0000_0010;
    localparam logic [31:0] VEC_IRQ   = 32'h0000_0018;
    localparam logic [31:0] VEC_FIQ   = 32'h0000_001C;

    // ARMv4T Data-Processing ALU Opcodes
    typedef enum logic [3:0] {
        ALU_AND = 4'h0,
        ALU_EOR = 4'h1,
        ALU_SUB = 4'h2,
        ALU_RSB = 4'h3,
        ALU_ADD = 4'h4,
        ALU_ADC = 4'h5,
        ALU_SBC = 4'h6,
        ALU_RSC = 4'h7,
        ALU_TST = 4'h8,
        ALU_TEQ = 4'h9,
        ALU_CMP = 4'hA,
        ALU_CMN = 4'hB,
        ALU_ORR = 4'hC,
        ALU_MOV = 4'hD,
        ALU_BIC = 4'hE,
        ALU_MVN = 4'hF
    } alu_op_t;

    // Barrel Shifter Types
    typedef enum logic [1:0] {
        SH_LSL = 2'b00,
        SH_LSR = 2'b01,
        SH_ASR = 2'b10,
        SH_ROR = 2'b11
    } shift_t;

    // Memory Access Sizes (matches s3c2400_bus cpu_size encoding)
    typedef enum logic [1:0] {
        MEM_BYTE = 2'b00,
        MEM_HALF = 2'b01,
        MEM_WORD = 2'b10
    } mem_size_t;

    // Decoded Instruction Classes
    typedef enum logic [4:0] {
        CLS_NOP     = 5'd0,
        CLS_ALU     = 5'd1,
        CLS_MUL     = 5'd2,
        CLS_LDR     = 5'd3,
        CLS_STR     = 5'd4,
        CLS_BRANCH  = 5'd5,
        CLS_BX      = 5'd6,
        CLS_MRS     = 5'd7,
        CLS_MSR     = 5'd8,
        CLS_SWI     = 5'd9,
        CLS_UND     = 5'd10,
        CLS_CP15    = 5'd11,
        CLS_TBLH    = 5'd12, // Thumb BL second halfword (H=1)
        CLS_MUL_HI  = 5'd13, // UMLAL/SMLAL step 0: capture forwarded RdHi in EX
        CLS_IRQ_ENT = 5'd14, // Precise IRQ entry injected at ID boundary
        CLS_FIQ_ENT = 5'd15, // Precise FIQ entry injected at ID boundary
        CLS_PABT    = 5'd16  // Precise Prefetch Abort propagated from IF
    } insn_cls_t;

    // Evaluate ARMv4T 4-bit condition code against {N, Z, C, V}
    function automatic logic eval_cond(input logic [3:0] cond, input logic [3:0] nzcv);
        logic n, z, c, v;
        n = nzcv[3];
        z = nzcv[2];
        c = nzcv[1];
        v = nzcv[0];
        case (cond)
            4'h0: eval_cond = z;                      // EQ
            4'h1: eval_cond = ~z;                     // NE
            4'h2: eval_cond = c;                      // CS/HS
            4'h3: eval_cond = ~c;                     // CC/LO
            4'h4: eval_cond = n;                      // MI
            4'h5: eval_cond = ~n;                     // PL
            4'h6: eval_cond = v;                      // VS
            4'h7: eval_cond = ~v;                     // VC
            4'h8: eval_cond = c & ~z;                 // HI
            4'h9: eval_cond = ~c | z;                 // LS
            4'hA: eval_cond = (n == v);               // GE
            4'hB: eval_cond = (n != v);               // LT
            4'hC: eval_cond = ~z & (n == v);          // GT
            4'hD: eval_cond = z | (n != v);           // LE
            4'hE: eval_cond = 1'b1;                   // AL
            4'hF: eval_cond = 1'b0;                   // NV (never execute in ARMv4T)
        endcase
    endfunction

endpackage
/* verilator lint_on UNUSEDPARAM */
