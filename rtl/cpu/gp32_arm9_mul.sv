// gp32_arm9_mul.sv — Exact ARM920T Booth-Paced Cyclone V DSP Multiplier for ARMv4T
// Hardware compute: 2-stage FF -> 4x 17x17 DSP -> FF + 64-bit sum (150+ MHz)
// Architectural timing (verified against real GP32 BLU ARM920T silicon):
//   - MUL/MLA:           2 + m ce_cpu cycles (3/4/5/6 cyc for 8/16/24/32-bit Rs)
//   - UMULL/SMULL:       3 + m ce_cpu cycles (4/5/6/7 cyc)
//   - UMLAL/SMLAL:       3 + m ce_cpu cycles total (1 cyc CLS_MUL_HI + 2 + m cyc here)
`timescale 1ns/1ps

module gp32_arm9_mul (
    input  logic        clk_sys,
    input  logic        rst_cpu,
    input  logic        ce_cpu,        // Synchronous CPU clock enable for exact Booth cycle pacing
    input  logic        stall_wb,      // Hold done/result while WB is stalled
    input  logic        flush,         // Clear in-flight multiply on WB abort/branch

    input  logic        start,         // 1-cycle start pulse
    input  logic        is_long,       // 1 = 64-bit (UMULL/UMLAL/SMULL/SMLAL), 0 = 32-bit (MUL/MLA)
    input  logic        is_signed,     // 1 = signed (SMULL/SMLAL)
    input  logic        is_accum,      // 1 = accumulate (MLA/UMLAL/SMLAL)
    input  logic [31:0] op_rm,
    input  logic [31:0] op_rs,
    input  logic [31:0] acc_lo,        // Rn (MLA) or RdLo (UMLAL/SMLAL)
    input  logic [31:0] acc_hi,        // RdHi (UMLAL/SMLAL)

    output logic        done,          // High on exact retirement cycle when Booth cycles & DSP complete
    output logic [31:0] res_lo,        // Rd (32-bit) or RdLo (64-bit)
    output logic [31:0] res_hi,        // RdHi (64-bit)
    output logic        flag_n,
    output logic        flag_z
);

    // Stage 0: Input Operand Registers (breaks EX forwarding -> DSP & Booth comparator timing path!)
    logic               s0_valid;
    logic               s0_long;
    logic               s0_signed;
    logic               s0_accum;
    logic               s0_ce_seen;
    logic [63:0]        s0_acc;
    logic signed [16:0] s0_a_lo, s0_a_hi, s0_b_lo, s0_b_hi;

    // Stage 1: 17x17 DSP Partial Products
    logic               s1_valid;
    logic               s1_long;
    logic               s1_accum;
    logic [63:0]        s1_acc;
    logic signed [33:0] p_ll, p_lh, p_hl, p_hh;

    // Stage 2: Latched 64-bit product + Booth ce_cpu pacing counter + pure-FF done_r
    logic               dsp_latched;
    logic [31:0]        res_lo_r, res_hi_r;
    logic               flag_n_r, flag_z_r;
    logic               mul_active;
    logic               done_r;
    logic [2:0]         ce_rem;

    logic [63:0] prod_sum;
    logic [23:0] s0_rs_hi24;
    logic [2:0]  rs_bytes;
    logic [2:0]  target_stalls;
    logic [2:0]  ce_used_s01;
    logic [2:0]  s1_ce_rem_init;
    logic        rs_signed_early;

    always_comb begin
        prod_sum = {{30{p_ll[33]}}, p_ll}
                 + ({{30{p_lh[33]}}, p_lh} << 16)
                 + ({{30{p_hl[33]}}, p_hl} << 16)
                 + ({{30{p_hh[33]}}, p_hh} << 32)
                 + (s1_accum ? s1_acc : 64'd0);

        // ARM920T Booth early termination evaluated on REGISTERED s0_b_hi/lo (zero EX-fwd path!)
        s0_rs_hi24      = {s0_b_hi[15:0], s0_b_lo[15:8]};
        rs_signed_early = (!s0_long) || s0_signed;
        if ((s0_rs_hi24 == 24'h000000) || (rs_signed_early && (s0_rs_hi24 == 24'hFFFFFF))) begin
            rs_bytes = 3'd1;
        end else if ((s0_rs_hi24[23:8] == 16'h0000) || (rs_signed_early && (s0_rs_hi24[23:8] == 16'hFFFF))) begin
            rs_bytes = 3'd2;
        end else if ((s0_rs_hi24[23:16] == 8'h00) || (rs_signed_early && (s0_rs_hi24[23:16] == 8'hFF))) begin
            rs_bytes = 3'd3;
        end else begin
            rs_bytes = 3'd4;
        end

        // Extra ce_cpu stall cycles after EX entry:
        //   MUL/MLA:     2+m total -> 1+m stalls (m=1 -> 2 stalls = 3 cyc, m=4 -> 5 stalls = 6 cyc)
        //   UMULL/SMULL: 3+m total -> 2+m stalls (4..7 cyc)
        //   UMLAL/SMLAL: already spent 1 cyc in CLS_MUL_HI -> 1+m stalls here (4..7 cyc total)
        target_stalls  = (s0_long && !s0_accum) ? (3'd2 + rs_bytes) : (3'd1 + rs_bytes);
        ce_used_s01    = {2'd0, s0_ce_seen} + {2'd0, ce_cpu};
        s1_ce_rem_init = (target_stalls > ce_used_s01) ? (target_stalls - ce_used_s01) : 3'd0;

        // Pure flip-flop done output (breaks u_mul -> ex_stall -> id_ex timing path!)
        done   = done_r;
        res_lo = dsp_latched ? res_lo_r : prod_sum[31:0];
        res_hi = dsp_latched ? res_hi_r : prod_sum[63:32];
        flag_n = dsp_latched ? flag_n_r : (s1_long ? prod_sum[63] : prod_sum[31]);
        flag_z = dsp_latched ? flag_z_r : (s1_long ? (prod_sum == 64'd0) : (prod_sum[31:0] == 32'd0));
    end

    always_ff @(posedge clk_sys) begin
        if (rst_cpu || flush) begin
            s0_valid    <= 1'b0;
            s0_long     <= 1'b0;
            s0_signed   <= 1'b0;
            s0_accum    <= 1'b0;
            s0_ce_seen  <= 1'b0;
            s0_acc      <= 64'd0;
            s0_a_lo     <= 17'sd0;
            s0_a_hi     <= 17'sd0;
            s0_b_lo     <= 17'sd0;
            s0_b_hi     <= 17'sd0;
            s1_valid    <= 1'b0;
            s1_long     <= 1'b0;
            s1_accum    <= 1'b0;
            s1_acc      <= 64'd0;
            p_ll        <= 34'sd0;
            p_lh        <= 34'sd0;
            p_hl        <= 34'sd0;
            p_hh        <= 34'sd0;
            dsp_latched <= 1'b0;
            res_lo_r    <= 32'd0;
            res_hi_r    <= 32'd0;
            flag_n_r    <= 1'b0;
            flag_z_r    <= 1'b0;
            mul_active  <= 1'b0;
            done_r      <= 1'b0;
            ce_rem      <= 3'd0;
        end else begin
            // Stage 0: Register operands directly after EX forwarding mux
            s0_valid <= start;
            if (start) begin
                s0_long     <= is_long;
                s0_signed   <= is_signed;
                s0_accum    <= is_accum;
                s0_ce_seen  <= ce_cpu;
                s0_acc      <= is_long ? {acc_hi, acc_lo} : {32'd0, acc_lo};
                s0_a_lo     <= {1'b0, op_rm[15:0]};
                s0_b_lo     <= {1'b0, op_rs[15:0]};
                s0_a_hi     <= {is_signed ? op_rm[31] : 1'b0, op_rm[31:16]};
                s0_b_hi     <= {is_signed ? op_rs[31] : 1'b0, op_rs[31:16]};
                dsp_latched <= 1'b0;
                mul_active  <= 1'b1;
                done_r      <= 1'b0;
                ce_rem      <= 3'd0;
            end else if (done_r && !stall_wb) begin
                mul_active  <= 1'b0;
                done_r      <= 1'b0;
                dsp_latched <= 1'b0;
                ce_rem      <= 3'd0;
            end else if (s0_valid) begin
                if (s1_ce_rem_init == 3'd0) begin
                    done_r <= 1'b1;
                    ce_rem <= 3'd0;
                end else begin
                    done_r <= 1'b0;
                    ce_rem <= s1_ce_rem_init;
                end
            end else if (mul_active && !done_r && ce_cpu) begin
                if (ce_rem <= 3'd1) begin
                    done_r <= 1'b1;
                    ce_rem <= 3'd0;
                end else begin
                    ce_rem <= ce_rem - 3'd1;
                end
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

            // Stage 2: Latch 64-bit result so it holds steady while Booth counter finishes or WB stalls
            if (s1_valid && !(done_r && !stall_wb)) begin
                dsp_latched <= 1'b1;
                res_lo_r    <= prod_sum[31:0];
                res_hi_r    <= prod_sum[63:32];
                flag_n_r    <= s1_long ? prod_sum[63] : prod_sum[31];
                flag_z_r    <= s1_long ? (prod_sum == 64'd0) : (prod_sum[31:0] == 32'd0);
            end
        end
    end

endmodule
