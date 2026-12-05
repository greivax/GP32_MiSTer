// gp32_arm9_alu.sv — Decoupled ARMv4T Barrel Shifter + Single-Adder 32-bit ALU
// Timing-optimized for 100+ MHz Cyclone V:
//   - Barrel shifter (sh_out, sh_carry_out) is combinational and completely decoupled from the ALU input.
//     gp32_arm9 latches (sh_out, sh_carry_out) in 1 cycle when a non-zero shift is needed (sh_busy),
//     and bypasses the shifter directly for unshifted / immediate instructions (85%+ of instructions).
//   - ALU uses ONE shared 34-bit carry-in adder for ADD/ADC/SUB/SBC/RSB/RSC/CMP/CMN (zero chained adders!).
`timescale 1ns/1ps

module gp32_arm9_alu (
    // Barrel Shifter Inputs (decoupled from ALU!)
    input  logic [31:0] sh_in,         // Rm
    input  logic [1:0]  sh_type,       // 00=LSL, 01=LSR, 10=ASR, 11=ROR
    input  logic        sh_by_reg,     // 1 = register-controlled shift (amount in sh_amt_reg[7:0])
    input  logic [4:0]  sh_amt_imm,    // 5-bit immediate shift amount
    input  logic [7:0]  sh_amt_reg,    // Rs[7:0] shift amount
    input  logic        sh_c_in,       // Live CPSR.C (for RRX and shift-by-0 carry preservation)

    output logic [31:0] sh_out,        // Shifted operand B (latched by gp32_arm9 when sh_needed)
    output logic        sh_carry_out,  // Shifter carry-out

    // Single-Adder 32-bit ALU Inputs (driven directly from imm / unshifted Rm / registered sh_out_r)
    input  logic [31:0] op_a,          // Rn (or PC+4/8 for Branch)
    input  logic [31:0] op_b,          // Pre-selected B operand (zero shifter in path!)
    input  logic        op_b_carry,    // Carry-out from imm rotation or registered sh_carry_r or live C
    input  logic [3:0]  alu_op,        // alu_op_t
    input  logic        c_in,          // Live CPSR.C
    input  logic        v_in,          // Live CPSR.V

    output logic [31:0] alu_res,
    output logic [3:0]  nzcv_out
);

    import gp32_arm9_pkg::*;

    // =========================================================================
    // 1. ARMv4T Barrel Shifter (Standalone — never chained directly into ALU!)
    // =========================================================================
    logic [4:0]  amt5;
    logic [31:0] lsl_val, lsr_val, asr_val, ror_val;

    always_comb begin
        amt5         = sh_by_reg ? sh_amt_reg[4:0] : sh_amt_imm;
        lsl_val      = sh_in << amt5;
        lsr_val      = sh_in >> amt5;
        asr_val      = $signed(sh_in) >>> amt5;
        ror_val      = (sh_in >> amt5) | (sh_in << (5'd0 - amt5));

        sh_out       = sh_in;
        sh_carry_out = sh_c_in;

        if (!sh_by_reg) begin
            // Immediate shift (5-bit sh_amt_imm)
            case (sh_type)
                2'b00: begin // LSL #imm
                    if (sh_amt_imm == 5'd0) begin
                        sh_out       = sh_in;
                        sh_carry_out = sh_c_in;
                    end else begin
                        sh_out       = lsl_val;
                        sh_carry_out = sh_in[5'd0 - sh_amt_imm];
                    end
                end
                2'b01: begin // LSR #imm (#0 -> LSR #32)
                    if (sh_amt_imm == 5'd0) begin
                        sh_out       = 32'd0;
                        sh_carry_out = sh_in[31];
                    end else begin
                        sh_out       = lsr_val;
                        sh_carry_out = sh_in[sh_amt_imm - 5'd1];
                    end
                end
                2'b10: begin // ASR #imm (#0 -> ASR #32)
                    if (sh_amt_imm == 5'd0) begin
                        sh_out       = {32{sh_in[31]}};
                        sh_carry_out = sh_in[31];
                    end else begin
                        sh_out       = asr_val;
                        sh_carry_out = sh_in[sh_amt_imm - 5'd1];
                    end
                end
                2'b11: begin // ROR #imm (#0 -> RRX)
                    if (sh_amt_imm == 5'd0) begin
                        sh_out       = {sh_c_in, sh_in[31:1]};
                        sh_carry_out = sh_in[0];
                    end else begin
                        sh_out       = ror_val;
                        sh_carry_out = sh_in[sh_amt_imm - 5'd1];
                    end
                end
            endcase
        end else begin
            // Register-controlled shift (8-bit sh_amt_reg = Rs[7:0])
            if (sh_amt_reg == 8'd0) begin
                sh_out       = sh_in;
                sh_carry_out = sh_c_in;
            end else begin
                case (sh_type)
                    2'b00: begin // LSL Rs
                        if (sh_amt_reg[7:5] == 3'd0) begin
                            sh_out       = lsl_val;
                            sh_carry_out = sh_in[5'd0 - amt5];
                        end else if (sh_amt_reg == 8'd32) begin
                            sh_out       = 32'd0;
                            sh_carry_out = sh_in[0];
                        end else begin
                            sh_out       = 32'd0;
                            sh_carry_out = 1'b0;
                        end
                    end
                    2'b01: begin // LSR Rs
                        if (sh_amt_reg[7:5] == 3'd0) begin
                            sh_out       = lsr_val;
                            sh_carry_out = sh_in[amt5 - 5'd1];
                        end else if (sh_amt_reg == 8'd32) begin
                            sh_out       = 32'd0;
                            sh_carry_out = sh_in[31];
                        end else begin
                            sh_out       = 32'd0;
                            sh_carry_out = 1'b0;
                        end
                    end
                    2'b10: begin // ASR Rs
                        if (sh_amt_reg[7:5] == 3'd0) begin
                            sh_out       = asr_val;
                            sh_carry_out = sh_in[amt5 - 5'd1];
                        end else begin
                            sh_out       = {32{sh_in[31]}};
                            sh_carry_out = sh_in[31];
                        end
                    end
                    2'b11: begin // ROR Rs
                        if (amt5 == 5'd0) begin
                            sh_out       = sh_in;
                            sh_carry_out = sh_in[31];
                        end else begin
                            sh_out       = ror_val;
                            sh_carry_out = sh_in[amt5 - 5'd1];
                        end
                    end
                endcase
            end
        end
    end

    // =========================================================================
    // 2. Single-Adder 32-bit ARMv4T ALU & Flags (1 carry chain for all 8 arith ops!)
    // =========================================================================
    logic [31:0] add_a, add_b;
    logic        add_cin;
    logic [33:0] add_full;
    logic [31:0] add_sum;
    logic        add_cout;
    logic        add_vout;
    logic        is_arith;
    logic        c_out;
    logic        v_out;

    always_comb begin
        // Select unified adder operands:
        //   ADD/CMN: op_a +  op_b + 0
        //   ADC:     op_a +  op_b + c_in
        //   SUB/CMP: op_a + ~op_b + 1
        //   SBC:     op_a + ~op_b + c_in
        //   RSB:     op_b + ~op_a + 1
        //   RSC:     op_b + ~op_a + c_in
        add_a    = op_a;
        add_b    = op_b;
        add_cin  = 1'b0;
        is_arith = 1'b0;

        case (alu_op)
            ALU_SUB, ALU_CMP: begin add_a = op_a;  add_b = ~op_b; add_cin = 1'b1; is_arith = 1'b1; end
            ALU_RSB:          begin add_a = op_b;  add_b = ~op_a; add_cin = 1'b1; is_arith = 1'b1; end
            ALU_ADD, ALU_CMN: begin add_a = op_a;  add_b =  op_b; add_cin = 1'b0; is_arith = 1'b1; end
            ALU_ADC:          begin add_a = op_a;  add_b =  op_b; add_cin = c_in; is_arith = 1'b1; end
            ALU_SBC:          begin add_a = op_a;  add_b = ~op_b; add_cin = c_in; is_arith = 1'b1; end
            ALU_RSC:          begin add_a = op_b;  add_b = ~op_a; add_cin = c_in; is_arith = 1'b1; end
            default:          begin add_a = op_a;  add_b =  op_b; add_cin = 1'b0; is_arith = 1'b0; end
        endcase

        // Single 33-bit hardware carry chain (bit 0 injects add_cin cleanly!)
        add_full = {1'b0, add_a, 1'b1} + {1'b0, add_b, add_cin};
        add_sum  = add_full[32:1];
        add_cout = add_full[33];
        // Signed overflow: same sign of (add_a, add_b) != sign of add_sum
        add_vout = (add_a[31] == add_b[31]) && (add_sum[31] != add_a[31]);

        alu_res = add_sum;
        case (alu_op)
            ALU_AND, ALU_TST: alu_res = op_a & op_b;
            ALU_EOR, ALU_TEQ: alu_res = op_a ^ op_b;
            ALU_ORR:          alu_res = op_a | op_b;
            ALU_MOV:          alu_res = op_b;
            ALU_BIC:          alu_res = op_a & ~op_b;
            ALU_MVN:          alu_res = ~op_b;
            default:          alu_res = add_sum;
        endcase

        c_out = is_arith ? add_cout : op_b_carry;
        v_out = is_arith ? add_vout : v_in;

        nzcv_out = {alu_res[31], (alu_res == 32'd0), c_out, v_out};
    end

    logic unused_add0;
    assign unused_add0 = add_full[0];

endmodule
