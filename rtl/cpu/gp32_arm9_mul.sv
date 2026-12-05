// gp32_arm9_mul.sv — 3-Cycle Pipelined Cyclone V DSP Multiplier for ARMv4T
// Stage 0: Register forwarded inputs (cuts EX forwarding mux completely off DSP inputs -> 150+ MHz!)
// Stage 1: 4 x 17x17 signed DSP partial products (pure FF -> DSP -> FF)
// Stage 2: 64-bit partial-product sum + accumulate + N/Z flags
`timescale 1ns/1ps

module gp32_arm9_mul (
    input  logic        clk_sys,
    input  logic        rst_cpu,

    input  logic        start,         // 1-cycle start pulse
    input  logic        is_long,       // 1 = 64-bit (UMULL/UMLAL/SMULL/SMLAL), 0 = 32-bit (MUL/MLA)
    input  logic        is_signed,     // 1 = signed (SMULL/SMLAL)
    input  logic        is_accum,      // 1 = accumulate (MLA/UMLAL/SMLAL)
    input  logic [31:0] op_rm,
    input  logic [31:0] op_rs,
    input  logic [31:0] acc_lo,        // Rn (MLA) or RdLo (UMLAL/SMLAL)
    input  logic [31:0] acc_hi,        // RdHi (UMLAL/SMLAL)

    output logic        done,          // 1-cycle pulse 3 clocks after start
    output logic [31:0] res_lo,        // Rd (32-bit) or RdLo (64-bit)
    output logic [31:0] res_hi,        // RdHi (64-bit)
    output logic        flag_n,
    output logic        flag_z
);

    // Stage 0: Input Operand Registers (breaks EX forwarding -> DSP timing path)
    logic               s0_valid;
    logic               s0_long;
    logic               s0_accum;
    logic [63:0]        s0_acc;
    logic signed [16:0] s0_a_lo, s0_a_hi, s0_b_lo, s0_b_hi;

    // Stage 1: 17x17 DSP Partial Products
    logic               s1_valid;
    logic               s1_long;
    logic               s1_accum;
    logic [63:0]        s1_acc;
    logic signed [33:0] p_ll, p_lh, p_hl, p_hh;

    logic [63:0] prod_sum;

    always_comb begin
        prod_sum = {{30{p_ll[33]}}, p_ll}
                 + ({{30{p_lh[33]}}, p_lh} << 16)
                 + ({{30{p_hl[33]}}, p_hl} << 16)
                 + ({{30{p_hh[33]}}, p_hh} << 32)
                 + (s1_accum ? s1_acc : 64'd0);
    end

    always_ff @(posedge clk_sys) begin
        if (rst_cpu) begin
            s0_valid <= 1'b0;
            s0_long  <= 1'b0;
            s0_accum <= 1'b0;
            s0_acc   <= 64'd0;
            s0_a_lo  <= 17'sd0;
            s0_a_hi  <= 17'sd0;
            s0_b_lo  <= 17'sd0;
            s0_b_hi  <= 17'sd0;
            s1_valid <= 1'b0;
            s1_long  <= 1'b0;
            s1_accum <= 1'b0;
            s1_acc   <= 64'd0;
            p_ll     <= 34'sd0;
            p_lh     <= 34'sd0;
            p_hl     <= 34'sd0;
            p_hh     <= 34'sd0;
            done     <= 1'b0;
            res_lo   <= 32'd0;
            res_hi   <= 32'd0;
            flag_n   <= 1'b0;
            flag_z   <= 1'b0;
        end else begin
            // Stage 0: Register operands directly after EX forwarding mux
            s0_valid <= start;
            if (start) begin
                s0_long  <= is_long;
                s0_accum <= is_accum;
                s0_acc   <= is_long ? {acc_hi, acc_lo} : {32'd0, acc_lo};
                s0_a_lo  <= {1'b0, op_rm[15:0]};
                s0_b_lo  <= {1'b0, op_rs[15:0]};
                s0_a_hi  <= {is_signed ? op_rm[31] : 1'b0, op_rm[31:16]};
                s0_b_hi  <= {is_signed ? op_rs[31] : 1'b0, op_rs[31:16]};
            end

            // Stage 1: Pure FF -> DSP -> FF partial products
            s1_valid <= s0_valid;
            if (s0_valid) begin
                s1_long  <= s0_long;
                s1_accum <= s0_accum;
                s1_acc   <= s0_acc;
                p_ll     <= s0_a_lo * s0_b_lo;
                p_lh     <= s0_a_lo * s0_b_hi;
                p_hl     <= s0_a_hi * s0_b_lo;
                p_hh     <= s0_a_hi * s0_b_hi;
            end

            // Stage 2: Sum partial products + accumulate + compute N/Z flags
            done <= s1_valid;
            if (s1_valid) begin
                res_lo <= prod_sum[31:0];
                res_hi <= prod_sum[63:32];
                flag_n <= s1_long ? prod_sum[63] : prod_sum[31];
                flag_z <= s1_long ? (prod_sum == 64'd0) : (prod_sum[31:0] == 32'd0);
            end
        end
    end

endmodule
