// gp32_arm9_thumb.sv — Pure Combinational ARMv4T Thumb-16 to ARM-32 Expander
// Translates all 19 ARMv4T Thumb instruction formats into canonical 32-bit ARM instructions
// plus tiny sideband flags for Thumb PC-alignment (Format 6/12) and 2-halfword BL (Format 19).
`timescale 1ns/1ps

module gp32_arm9_thumb (
    input  logic [15:0] th_instr,
    output logic [31:0] arm_instr,
    output logic        th_pc_align4,  // 1 = Format 6/12: align PC+4 down to 4-byte boundary (bit 1 = 0)
    output logic        th_bl_prefix,  // 1 = Format 19 H=0: LR = (PC+4) + (sext(imm11) << 12)
    output logic        th_bl_suffix,  // 1 = Format 19 H=1: PC = LR + (imm11 << 1), LR = (PC+2) | 1
    output logic        th_is_undef    // 1 = Undefined Thumb opcode -> trap to 0x0000_0004
);

    logic [3:0] rd3, rs3, rn3, rm3;
    logic [3:0] rhd, rhs;
    logic [3:0] rb3;
    logic [31:0] bl_pre_imm;

    always_comb begin
        // Defaults (zero latches)
        arm_instr    = 32'hE7F0_00F0; // Canonical ARM Undefined opcode
        th_pc_align4 = 1'b0;
        th_bl_prefix = 1'b0;
        th_bl_suffix = 1'b0;
        th_is_undef  = 1'b0;

        rd3 = {1'b0, th_instr[2:0]};
        rs3 = {1'b0, th_instr[5:3]};
        rn3 = {1'b0, th_instr[8:6]};
        rm3 = {1'b0, th_instr[8:6]};
        rb3 = {1'b0, th_instr[10:8]};
        rhd = {th_instr[7], th_instr[2:0]};
        rhs = {th_instr[6], th_instr[5:3]};
        bl_pre_imm = {{9{th_instr[10]}}, th_instr[10:0], 12'd0};

        casez (th_instr[15:8])
            // -----------------------------------------------------------------
            // Format 1: Move shifted register (LSL/LSR/ASR Rd, Rs, #Offset5)
            // Format 2: Add/Subtract (ADD/SUB Rd, Rs, Rn / #Offset3)
            // -----------------------------------------------------------------
            8'b0001_1???: begin
                // Format 2: [10]=I, [9]=Op(0=ADD, 1=SUB), [8:6]=Rn/imm3, [5:3]=Rs, [2:0]=Rd
                if (th_instr[10]) begin
                    // Immediate 3-bit
                    arm_instr = {4'hE, 3'b001, (th_instr[9] ? 4'h2 : 4'h4), 1'b1,
                                 rs3, rd3, 9'd0, th_instr[8:6]};
                end else begin
                    // Register
                    arm_instr = {4'hE, 3'b000, (th_instr[9] ? 4'h2 : 4'h4), 1'b1,
                                 rs3, rd3, 8'd0, rn3};
                end
            end

            8'b0000_????,
            8'b0001_0???: begin
                // Format 1: [12:11]=Op(00=LSL, 01=LSR, 10=ASR), [10:6]=Offset5, [5:3]=Rs, [2:0]=Rd
                // Expands to MOVS Rd, Rs, <shift> #Offset5
                arm_instr = {4'hE, 3'b000, 4'hD, 1'b1, 4'h0, rd3,
                             th_instr[10:6], th_instr[12:11], 1'b0, rs3};
            end

            // -----------------------------------------------------------------
            // Format 3: Move/Compare/Add/Subtract immediate (8-bit)
            // [12:11]=Op(00=MOV, 01=CMP, 10=ADD, 11=SUB), [10:8]=Rd, [7:0]=Imm8
            // -----------------------------------------------------------------
            8'b001?_????: begin
                case (th_instr[12:11])
                    2'b00: arm_instr = {4'hE, 3'b001, 4'hD, 1'b1, 4'h0, rb3, 4'h0, th_instr[7:0]}; // MOVS
                    2'b01: arm_instr = {4'hE, 3'b001, 4'hA, 1'b1, rb3,  4'h0, 4'h0, th_instr[7:0]}; // CMP
                    2'b10: arm_instr = {4'hE, 3'b001, 4'h4, 1'b1, rb3,  rb3,  4'h0, th_instr[7:0]}; // ADDS
                    2'b11: arm_instr = {4'hE, 3'b001, 4'h2, 1'b1, rb3,  rb3,  4'h0, th_instr[7:0]}; // SUBS
                endcase
            end

            // -----------------------------------------------------------------
            // Format 4: ALU operations (010000_op4_Rs_Rd)
            // -----------------------------------------------------------------
            8'b0100_00??: begin
                case (th_instr[9:6])
                    4'h0: arm_instr = {4'hE, 3'b000, 4'h0, 1'b1, rd3, rd3, 8'd0, rs3};             // ANDS Rd, Rd, Rs
                    4'h1: arm_instr = {4'hE, 3'b000, 4'h1, 1'b1, rd3, rd3, 8'd0, rs3};             // EORS Rd, Rd, Rs
                    4'h2: arm_instr = {4'hE, 3'b000, 4'hD, 1'b1, 4'h0, rd3, rs3, 4'b0001, rd3};    // MOVS Rd, Rd, LSL Rs
                    4'h3: arm_instr = {4'hE, 3'b000, 4'hD, 1'b1, 4'h0, rd3, rs3, 4'b0011, rd3};    // MOVS Rd, Rd, LSR Rs
                    4'h4: arm_instr = {4'hE, 3'b000, 4'hD, 1'b1, 4'h0, rd3, rs3, 4'b0101, rd3};    // MOVS Rd, Rd, ASR Rs
                    4'h5: arm_instr = {4'hE, 3'b000, 4'h5, 1'b1, rd3, rd3, 8'd0, rs3};             // ADCS Rd, Rd, Rs
                    4'h6: arm_instr = {4'hE, 3'b000, 4'h6, 1'b1, rd3, rd3, 8'd0, rs3};             // SBCS Rd, Rd, Rs
                    4'h7: arm_instr = {4'hE, 3'b000, 4'hD, 1'b1, 4'h0, rd3, rs3, 4'b0111, rd3};    // MOVS Rd, Rd, ROR Rs
                    4'h8: arm_instr = {4'hE, 3'b000, 4'h8, 1'b1, rd3, 4'h0, 8'd0, rs3};            // TST  Rd, Rs
                    4'h9: arm_instr = {4'hE, 3'b001, 4'h3, 1'b1, rs3, rd3, 12'd0};                 // RSBS Rd, Rs, #0 (NEG)
                    4'hA: arm_instr = {4'hE, 3'b000, 4'hA, 1'b1, rd3, 4'h0, 8'd0, rs3};            // CMP  Rd, Rs
                    4'hB: arm_instr = {4'hE, 3'b000, 4'hB, 1'b1, rd3, 4'h0, 8'd0, rs3};            // CMN  Rd, Rs
                    4'hC: arm_instr = {4'hE, 3'b000, 4'hC, 1'b1, rd3, rd3, 8'd0, rs3};             // ORRS Rd, Rd, Rs
                    4'hD: arm_instr = {4'hE, 4'b0000, 3'b000, 1'b1, rd3, 4'h0, rd3, 4'b1001, rs3}; // MULS Rd, Rs, Rd
                    4'hE: arm_instr = {4'hE, 3'b000, 4'hE, 1'b1, rd3, rd3, 8'd0, rs3};             // BICS Rd, Rd, Rs
                    4'hF: arm_instr = {4'hE, 3'b000, 4'hF, 1'b1, 4'h0, rd3, 8'd0, rs3};            // MVNS Rd, Rs
                endcase
            end

            // -----------------------------------------------------------------
            // Format 5: Hi-register operations / Branch Exchange (010001_op2_H1_H2_Rs_Rd)
            // -----------------------------------------------------------------
            8'b0100_01??: begin
                case (th_instr[9:8])
                    2'b00: arm_instr = {4'hE, 3'b000, 4'h4, 1'b0, rhd, rhd, 8'd0, rhs};      // ADD Rd, Rs (no flags)
                    2'b01: arm_instr = {4'hE, 3'b000, 4'hA, 1'b1, rhd, 4'h0, 8'd0, rhs};     // CMP Rd, Rs (sets flags)
                    2'b10: arm_instr = {4'hE, 3'b000, 4'hD, 1'b0, 4'h0, rhd, 8'd0, rhs};     // MOV Rd, Rs (no flags)
                    2'b11: begin
                        if (th_instr[7] == 1'b0) begin
                            // BX Rs (ARMv4T)
                            arm_instr = {4'hE, 24'h12FFF1, rhs};
                        end else begin
                            // BLX Rs is ARMv5T -> Undefined on ARMv4T!
                            th_is_undef = 1'b1;
                        end
                    end
                endcase
            end

            // -----------------------------------------------------------------
            // Format 6: PC-relative load (LDR Rd, [PC, #Word8*4])
            // -----------------------------------------------------------------
            8'b0100_1???: begin
                th_pc_align4 = 1'b1;
                arm_instr    = {4'hE, 3'b010, 1'b1, 1'b1, 1'b0, 1'b0, 1'b1,
                                4'hF, rb3, 2'b00, th_instr[7:0], 2'b00};
            end

            // -----------------------------------------------------------------
            // Format 7 & 8: Load/Store with register offset (0101_op2_flag_Ro_Rb_Rd)
            // -----------------------------------------------------------------
            8'b0101_????: begin
                if (th_instr[9] == 1'b0) begin
                    // Format 7: [11]=L, [10]=B
                    arm_instr = {4'hE, 3'b011, 1'b1, 1'b1, th_instr[10], 1'b0, th_instr[11],
                                 rs3, rd3, 8'd0, rm3};
                end else begin
                    // Format 8: [11]=S, [10]=H
                    // 00: STRH, 01: LDRH, 10: LDRSB, 11: LDRSH
                    case (th_instr[11:10])
                        2'b00: arm_instr = {4'hE, 3'b000, 1'b1, 1'b1, 1'b0, 1'b0, 1'b0, rs3, rd3, 4'h0, 4'b1011, rm3}; // STRH
                        2'b01: arm_instr = {4'hE, 3'b000, 1'b1, 1'b1, 1'b0, 1'b0, 1'b1, rs3, rd3, 4'h0, 4'b1011, rm3}; // LDRH
                        2'b10: arm_instr = {4'hE, 3'b000, 1'b1, 1'b1, 1'b0, 1'b0, 1'b1, rs3, rd3, 4'h0, 4'b1101, rm3}; // LDRSB
                        2'b11: arm_instr = {4'hE, 3'b000, 1'b1, 1'b1, 1'b0, 1'b0, 1'b1, rs3, rd3, 4'h0, 4'b1111, rm3}; // LDRSH
                    endcase
                end
            end

            // -----------------------------------------------------------------
            // Format 9: Load/Store with immediate offset (011_B_L_Offset5_Rb_Rd)
            // -----------------------------------------------------------------
            8'b011?_????: begin
                if (th_instr[12]) begin
                    // Byte (offset * 1)
                    arm_instr = {4'hE, 3'b010, 1'b1, 1'b1, 1'b1, 1'b0, th_instr[11],
                                 rs3, rd3, 7'd0, th_instr[10:6]};
                end else begin
                    // Word (offset * 4)
                    arm_instr = {4'hE, 3'b010, 1'b1, 1'b1, 1'b0, 1'b0, th_instr[11],
                                 rs3, rd3, 5'd0, th_instr[10:6], 2'b00};
                end
            end

            // -----------------------------------------------------------------
            // Format 10: Load/Store halfword immediate (1000_L_Offset5_Rb_Rd)
            // imm8 = {2'b00, Offset5, 1'b0}
            // -----------------------------------------------------------------
            8'b1000_????: begin
                arm_instr = {4'hE, 3'b000, 1'b1, 1'b1, 1'b1, 1'b0, th_instr[11],
                             rs3, rd3, {2'b00, th_instr[10:9]}, 4'b1011, {th_instr[8:6], 1'b0}};
            end

            // -----------------------------------------------------------------
            // Format 11: SP-relative Load/Store (1001_L_Rd_Word8)
            // -----------------------------------------------------------------
            8'b1001_????: begin
                arm_instr = {4'hE, 3'b010, 1'b1, 1'b1, 1'b0, 1'b0, th_instr[11],
                             4'hD, rb3, 2'b00, th_instr[7:0], 2'b00};
            end

            // -----------------------------------------------------------------
            // Format 12: Load address (1010_SP_Rd_Word8 -> ADD Rd, PC/SP, #Word8*4)
            // Uses rotated imm8: rot=15 (ROR by 30 == LSL by 2!)
            // -----------------------------------------------------------------
            8'b1010_????: begin
                th_pc_align4 = ~th_instr[11];
                arm_instr    = {4'hE, 3'b001, 4'h4, 1'b0,
                                (th_instr[11] ? 4'hD : 4'hF), rb3, 4'hF, th_instr[7:0]};
            end

            // -----------------------------------------------------------------
            // Format 13: Add offset to SP (1011_0000_S_SWord7)
            // Format 14: PUSH / POP (1011_L_10_R_Rlist8)
            // -----------------------------------------------------------------
            8'b1011_0000: begin
                // ADD/SUB SP, SP, #imm7*4 (rot=15 -> LSL #2)
                arm_instr = {4'hE, 3'b001, (th_instr[7] ? 4'h2 : 4'h4), 1'b0,
                             4'hD, 4'hD, 4'hF, 1'b0, th_instr[6:0]};
            end

            8'b1011_010?: begin
                // PUSH {Rlist, LR}: STMDB SP!, {Rlist, LR}
                arm_instr = {4'hE, 3'b100, 1'b1, 1'b0, 1'b0, 1'b1, 1'b0,
                             4'hD, 1'b0, th_instr[8], 6'd0, th_instr[7:0]};
            end

            8'b1011_110?: begin
                // POP {Rlist, PC}: LDMIA SP!, {Rlist, PC}
                arm_instr = {4'hE, 3'b100, 1'b0, 1'b1, 1'b0, 1'b1, 1'b1,
                             4'hD, th_instr[8], 7'd0, th_instr[7:0]};
            end

            8'b1011_0001, 8'b1011_001?, 8'b1011_011?,
            8'b1011_10??, 8'b1011_111?: begin
                th_is_undef = 1'b1;
            end

            // -----------------------------------------------------------------
            // Format 15: Multiple Load/Store (1100_L_Rb_Rlist8 -> LDMIA/STMIA Rb!, {Rlist})
            // -----------------------------------------------------------------
            8'b1100_????: begin
                arm_instr = {4'hE, 3'b100, 1'b0, 1'b1, 1'b0, 1'b1, th_instr[11],
                             rb3, 8'd0, th_instr[7:0]};
            end

            // -----------------------------------------------------------------
            // Format 16: Conditional Branch (1101_cond_SOffset8)
            // Format 17: SWI (1101_1111_Value8)
            // -----------------------------------------------------------------
            8'b1101_1111: begin
                arm_instr = {4'hE, 4'hF, 16'd0, th_instr[7:0]}; // SWI #imm8
            end

            8'b1101_1110: begin
                th_is_undef = 1'b1; // Undefined Thumb opcode 0xDExx
            end

            8'b1101_0???, 8'b1101_10??, 8'b1101_110?: begin
                // B<cond> (store signed 8-bit halfword offset in [23:0]; EX shifts << 1 in Thumb)
                arm_instr = {th_instr[11:8], 4'b1010, {16{th_instr[7]}}, th_instr[7:0]};
            end

            // -----------------------------------------------------------------
            // Format 18: Unconditional Branch (11100_Offset11)
            // -----------------------------------------------------------------
            8'b1110_0???: begin
                arm_instr = {4'hE, 4'b1010, {13{th_instr[10]}}, th_instr[10:0]};
            end

            // -----------------------------------------------------------------
            // Format 19: Long Branch with Link (1111_H_Offset11)
            // -----------------------------------------------------------------
            8'b1111_0???: begin
                // H=0: LR <= (PC+4) + (sext(imm11) << 12)
                th_bl_prefix = 1'b1;
                arm_instr    = bl_pre_imm; // Carry exact 32-bit signed offset directly
            end

            8'b1111_1???: begin
                // H=1: target = LR + (imm11 << 1), LR <= (PC+2) | 1
                th_bl_suffix = 1'b1;
                arm_instr    = {20'd0, th_instr[10:0], 1'b0};
            end

            default: begin
                th_is_undef = 1'b1;
            end
        endcase
    end

endmodule
