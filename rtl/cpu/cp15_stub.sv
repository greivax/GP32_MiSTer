// cp15_stub.sv — ARM920T CP15 System Control Coprocessor (Full MMU/TLB/FCSE/Cache/WFI/High-Vec Control)
`timescale 1ns/1ps

module cp15_stub (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_cpu,

    // Synchronous sideband from gp32_arm9 or legacy gba_cpu.vhd
    input  logic        cp15_req,         // 1-cycle strobe when MRC/MCR p15 executes
    input  logic        cp15_wr,          // 1 = MCR (write to CP15), 0 = MRC (read from CP15)
    input  logic [3:0]  cp15_crn,         // instr[19:16]
    input  logic [3:0]  cp15_crm,         // instr[3:0]
    input  logic [2:0]  cp15_op1,         // instr[23:21]
    input  logic [2:0]  cp15_op2,         // instr[7:5]
    input  logic [31:0] cp15_wdata,       // ARM Rd value (for MCR)
    output logic [31:0] cp15_rdata,       // Combinational/same-cycle read data (for MRC)

    // Hardware Fault Updates from MMU / CPU (Data Abort & Prefetch Abort)
    input  logic        fault_dfsr_we,
    input  logic [7:0]  fault_dfsr_val,
    input  logic        fault_ifsr_we,
    input  logic [7:0]  fault_ifsr_val,
    input  logic        fault_far_we,
    input  logic [31:0] fault_far_val,

    // Architectural Status & MMU/Cache Maintenance Outputs
    output logic        cp15_mmu_en,      // Control Reg bit 0 (M: MMU enable)
    output logic        cp15_high_vec,    // Control Reg bit 13 (V: 0xFFFF_0000 vectors)
    output logic        cp15_sys_prot,    // Control Reg bit 8 (S: System protection)
    output logic        cp15_rom_prot,    // Control Reg bit 9 (R: ROM protection)
    output logic [31:14] cp15_ttbr,       // c2 Translation Table Base Register
    output logic [31:0] cp15_dacr,        // c3 Domain Access Control Register
    output logic [6:0]  cp15_fcse_pid,    // c13 FCSE PID ([31:25])
    output logic        cp15_tlb_inv,        // 1-cycle pulse: invalidate TLB + uTLBs
    output logic        cp15_icache_inv,     // 1-cycle pulse: full invalidate I-Cache
    output logic        cp15_dcache_inv,     // 1-cycle pulse: full invalidate D-Cache
    output logic        cp15_icache_mva_inv, // 1-cycle pulse: 4-cycle MVA invalidate I-Cache
    output logic        cp15_dcache_mva_inv, // 1-cycle pulse: 4-cycle MVA invalidate D-Cache
    output logic [7:0]  cp15_mva_lo,         // MVA[11:4] for fast single-MVA invalidation
    output logic        cp15_wfi_req,        // Combinational: MCR p15,0,Rd,c7,c0,4 (Wait-For-Interrupt)
    output logic        cp15_unhandled       // 1-cycle debug pulse for sim logging
);

    // Architectural CP15 backing registers
    logic [31:0]  reg_ctrl;     // c1, c0, 0, 0: Control Register (reset 0x0000_0078)
    logic [31:14] reg_ttbr;     // c2, c0, 0, 0: Translation Table Base ([31:14])
    logic [31:0]  reg_dacr;     // c3, c0, 0, 0: Domain Access Control
    logic [31:0]  reg_dfsr;     // c5, c0, 0, 0: Data Fault Status
    logic [31:0]  reg_ifsr;     // c5, c0, 0, 1: Instruction Fault Status
    logic [31:0]  reg_far;      // c6, c0, 0, 0: Fault Address
    logic [31:0]  reg_c9_dlock; // c9, c0, 0, 0: D-Cache Lockdown
    logic [31:0]  reg_c9_ilock; // c9, c0, 0, 1: I-Cache Lockdown
    logic [31:0]  reg_c10_dtlb; // c10, c0, 0, 0: D-TLB Lockdown
    logic [31:0]  reg_c10_itlb; // c10, c0, 0, 1: I-TLB Lockdown
    logic [31:0]  reg_fcse_pid; // c13, c0, 0, 0: FCSE PID

    logic        handled;
    logic [31:0] rdata_dec;

    assign cp15_mmu_en   = reg_ctrl[0];
    assign cp15_sys_prot = reg_ctrl[8];
    assign cp15_rom_prot = reg_ctrl[9];
    assign cp15_high_vec = reg_ctrl[13];
    assign cp15_ttbr     = reg_ttbr;
    assign cp15_dacr     = reg_dacr;
    assign cp15_fcse_pid = reg_fcse_pid[31:25];

    // Combinational WFI detect (MCR p15, 0, Rd, c7, c0, 4)
    assign cp15_wfi_req = cp15_req && cp15_wr && (cp15_op1 == 3'd0)
                       && (cp15_crn == 4'd7) && (cp15_crm == 4'd0) && (cp15_op2 == 3'd4);

    // Combinational read decode & handled check (zero-stall same-cycle MRC read)
    always_comb begin
        handled   = 1'b0;
        rdata_dec = 32'h0000_0000;

        if (cp15_op1 == 3'd0) begin
            case (cp15_crn)
                4'd0: begin
                    if (!cp15_wr && (cp15_crm == 4'd0)) begin
                        if (cp15_op2 == 3'd0) begin
                            handled   = 1'b1;
                            rdata_dec = 32'h4112_9200; // ARM920T rev 0 Main ID
                        end else if (cp15_op2 == 3'd1) begin
                            handled   = 1'b1;
                            rdata_dec = 32'h0D17_2172; // Cache Type Register
                        end
                    end
                end

                4'd1: begin
                    if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                        handled   = 1'b1;
                        rdata_dec = reg_ctrl;
                    end
                end

                4'd2: begin
                    if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                        handled   = 1'b1;
                        rdata_dec = {reg_ttbr, 14'd0};
                    end
                end

                4'd3: begin
                    if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                        handled   = 1'b1;
                        rdata_dec = reg_dacr;
                    end
                end

                4'd5: begin
                    if (cp15_crm == 4'd0) begin
                        if (cp15_op2 == 3'd0) begin
                            handled   = 1'b1;
                            rdata_dec = reg_dfsr;
                        end else if (cp15_op2 == 3'd1) begin
                            handled   = 1'b1;
                            rdata_dec = reg_ifsr;
                        end
                    end
                end

                4'd6: begin
                    if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                        handled   = 1'b1;
                        rdata_dec = reg_far;
                    end
                end

                4'd7: begin
                    if (cp15_wr) begin
                        handled = 1'b1;
                    end else if (((cp15_crm == 4'd10) || (cp15_crm == 4'd14)) && (cp15_op2 == 3'd3)) begin
                        // Test & Clean (and Invalidate) D-Cache: return Z=1 (bit 30)
                        handled   = 1'b1;
                        rdata_dec = 32'h4000_0000;
                    end
                end

                4'd8: begin
                    if (cp15_wr) begin
                        handled = 1'b1;
                    end
                end

                4'd9: begin
                    if (cp15_crm == 4'd0) begin
                        if (cp15_op2 == 3'd0) begin
                            handled   = 1'b1;
                            rdata_dec = reg_c9_dlock;
                        end else if (cp15_op2 == 3'd1) begin
                            handled   = 1'b1;
                            rdata_dec = reg_c9_ilock;
                        end
                    end
                end

                4'd10: begin
                    if (cp15_crm == 4'd0) begin
                        if (cp15_op2 == 3'd0) begin
                            handled   = 1'b1;
                            rdata_dec = reg_c10_dtlb;
                        end else if (cp15_op2 == 3'd1) begin
                            handled   = 1'b1;
                            rdata_dec = reg_c10_itlb;
                        end
                    end
                end

                4'd13: begin
                    if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                        handled   = 1'b1;
                        rdata_dec = reg_fcse_pid;
                    end
                end

                default: ;
            endcase
        end

        cp15_rdata = (cp15_req && !cp15_wr) ? rdata_dec : 32'h0000_0000;
    end

    // Synchronous MCR state updates, maintenance pulses & hardware fault capture
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            reg_ctrl        <= 32'h0000_0078;
            reg_ttbr        <= 18'd0;
            reg_dacr        <= 32'h0000_0000;
            reg_dfsr        <= 32'h0000_0000;
            reg_ifsr        <= 32'h0000_0000;
            reg_far         <= 32'h0000_0000;
            reg_c9_dlock    <= 32'h0000_0000;
            reg_c9_ilock    <= 32'h0000_0000;
            reg_c10_dtlb    <= 32'h0000_0000;
            reg_c10_itlb    <= 32'h0000_0000;
            reg_fcse_pid    <= 32'h0000_0000;
            cp15_tlb_inv        <= 1'b0;
            cp15_icache_inv     <= 1'b0;
            cp15_dcache_inv     <= 1'b0;
            cp15_icache_mva_inv <= 1'b0;
            cp15_dcache_mva_inv <= 1'b0;
            cp15_mva_lo         <= 8'd0;
            cp15_unhandled      <= 1'b0;
        end else begin
            cp15_tlb_inv        <= 1'b0;
            cp15_icache_inv     <= 1'b0;
            cp15_dcache_inv     <= 1'b0;
            cp15_icache_mva_inv <= 1'b0;
            cp15_dcache_mva_inv <= 1'b0;
            cp15_unhandled      <= 1'b0;

            // Hardware MMU / Abort fault register updates
            if (fault_dfsr_we) reg_dfsr <= {24'd0, fault_dfsr_val};
            if (fault_ifsr_we) reg_ifsr <= {24'd0, fault_ifsr_val};
            if (fault_far_we)  reg_far  <= fault_far_val;

            if (ce_cpu && cp15_req) begin
                if (!handled) begin
                    cp15_unhandled <= 1'b1;
                end

                if (cp15_wr && (cp15_op1 == 3'd0)) begin
                    case (cp15_crn)
                        4'd1: begin
                            if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                                // Force bit 7 (B endianness) = 0 (little-endian)
                                reg_ctrl     <= {cp15_wdata[31:8], 1'b0, cp15_wdata[6:0]};
                                cp15_tlb_inv <= 1'b1; // Refresh uTLBs on MMU/S/R change
                            end
                        end
                        4'd2: begin
                            if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                                reg_ttbr     <= cp15_wdata[31:14];
                                cp15_tlb_inv <= 1'b1;
                            end
                        end
                        4'd3: begin
                            if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                                reg_dacr     <= cp15_wdata;
                                cp15_tlb_inv <= 1'b1; // Re-evaluate domain permissions cleanly
                            end
                        end
                        4'd5: begin
                            if (cp15_crm == 4'd0) begin
                                if (cp15_op2 == 3'd0) begin
                                    reg_dfsr <= cp15_wdata;
                                end else if (cp15_op2 == 3'd1) begin
                                    reg_ifsr <= cp15_wdata;
                                end
                            end
                        end
                        4'd6: begin
                            if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                                reg_far <= cp15_wdata;
                            end
                        end
                        4'd7: begin
                            // Real ARM920T Cache Maintenance Ops (fast 4-cycle MVA & single-pass Set/Way)
                            case (cp15_crm)
                                4'd5: begin
                                    if (cp15_op2 == 3'd1) begin
                                        cp15_icache_mva_inv <= 1'b1;
                                        cp15_mva_lo         <= cp15_wdata[11:4];
                                    end else begin
                                        cp15_icache_inv     <= 1'b1;
                                    end
                                end
                                4'd6: begin
                                    if (cp15_op2 == 3'd1) begin
                                        cp15_dcache_mva_inv <= 1'b1;
                                        cp15_mva_lo         <= cp15_wdata[11:4];
                                    end else if ((cp15_op2 != 3'd2) || ((cp15_wdata[31:26] == 6'd0) && (cp15_wdata[10:5] == 6'd0))) begin
                                        cp15_dcache_inv     <= 1'b1;
                                    end
                                end
                                4'd7: begin
                                    cp15_icache_inv <= 1'b1;   // Invalidate I+D Caches
                                    cp15_dcache_inv <= 1'b1;
                                end
                                4'd14: begin
                                    if (cp15_op2 == 3'd1) begin
                                        cp15_dcache_mva_inv <= 1'b1;
                                        cp15_mva_lo         <= cp15_wdata[11:4];
                                    end else if ((cp15_op2 != 3'd2) || ((cp15_wdata[31:26] == 6'd0) && (cp15_wdata[10:5] == 6'd0))) begin
                                        cp15_dcache_inv     <= 1'b1;
                                    end
                                end
                                default: ;
                            endcase
                        end
                        4'd8: begin
                            // Invalidate Unified / I / D TLB (all or single MVA)
                            cp15_tlb_inv <= 1'b1;
                        end
                        4'd9: begin
                            if (cp15_crm == 4'd0) begin
                                if (cp15_op2 == 3'd0) begin
                                    reg_c9_dlock <= cp15_wdata;
                                end else if (cp15_op2 == 3'd1) begin
                                    reg_c9_ilock <= cp15_wdata;
                                end
                            end
                        end
                        4'd10: begin
                            if (cp15_crm == 4'd0) begin
                                if (cp15_op2 == 3'd0) begin
                                    reg_c10_dtlb <= cp15_wdata;
                                end else if (cp15_op2 == 3'd1) begin
                                    reg_c10_itlb <= cp15_wdata;
                                end
                            end
                        end
                        4'd13: begin
                            if ((cp15_crm == 4'd0) && (cp15_op2 == 3'd0)) begin
                                reg_fcse_pid <= cp15_wdata;
                                cp15_tlb_inv <= 1'b1;
                            end
                        end
                        default: ;
                    endcase
                end
            end
        end
    end

endmodule
