// gp32_arm9_mmu.sv — ARM920T Hardware MMU, 16-Entry Unified TLB, Zero-Cycle I/D uTLBs & 2-Level Page-Table Walker
// Features:
//   - Zero-cycle transparent bypass when CP15 c1.M == 0 (zero performance/timing overhead on flat-mapped code)
//   - Zero-cycle 1-entry Fast I-uTLB & D-uTLB on hits (preserves full 1-cycle PIPT M10K I/D cache speed!)
//   - 16-entry Unified Main TLB supporting 1 MB Sections, 64 KB Large Pages, 4 KB Small Pages, and 1 KB Tiny Pages
//   - Hardware 2-level ARMv4 Page-Table Walker (L1 + Coarse/Fine L2) synchronized with D-Cache posted write FIFO
//   - Full FCSE PID (CP15 c13), Domain Access Control (DACR c3), Access Permission (AP/S/R), and Per-Page C bit
//   - Precise Prefetch Abort & Data Abort generation with exact ARM920T DFSR/IFSR/FAR encodings
`timescale 1ns/1ps

module gp32_arm9_mmu (
    input  logic         clk_sys,
    input  logic         rst_sys,

    // CP15 Configuration & Maintenance Inputs (from cp15_stub)
    input  logic         cp15_mmu_en,
    input  logic         cp15_sys_prot,
    input  logic         cp15_rom_prot,
    input  logic [31:14] cp15_ttbr,
    input  logic [31:0]  cp15_dacr,
    input  logic [6:0]   cp15_fcse_pid,
    input  logic         cp15_tlb_inv,

    // CPU Privilege & IF State (registered FFs from gp32_arm9 -> zero combinational loop)
    input  logic         cpu_is_priv,      // 1 = Privileged mode (CPSR != MODE_USR)
    input  logic         if_fetched_in,    // gp32_arm9 if_fetched
    input  logic [31:0]  if_pc_in,         // gp32_arm9 word-aligned if_pc
    input  logic         if_skid_valid_in, // gp32_arm9 if_skid_valid

    // CPU Instruction Port (Virtual Address from gp32_arm9)
    input  logic         i_req,
    input  logic [31:0]  i_vaddr,
    output logic [31:0]  i_rdata,
    output logic         i_ready,
    output logic         i_abort,
    output logic [7:0]   i_abort_fsr,

    // Physical Instruction Port (to gp32_icache)
    output logic         ic_req,
    output logic         ic_lookup_en,     // Early BRAM read-addr enable (decoupled from 20-bit uTLB compare!)
    output logic [31:0]  ic_paddr,
    input  logic [31:0]  ic_rdata,
    input  logic         ic_ready,
    input  logic         ic_bus_busy,      // 1 = gp32_icache currently owns M_ICACHE bus port

    // CPU Data Port (Virtual Address from gp32_arm9 MEM stage)
    input  logic         d_req,
    input  logic         d_we,
    input  logic [1:0]   d_size,
    input  logic [31:0]  d_vaddr,
    input  logic [31:0]  d_wdata,
    input  logic         d_adv,
    output logic [31:0]  d_rdata,
    output logic         d_ready,
    output logic         d_abort,

    // Physical Data Port (to gp32_dcache)
    output logic         dc_req,
    output logic         dc_we,
    output logic [1:0]   dc_size,
    output logic [31:0]  dc_paddr,
    output logic [31:0]  dc_wdata,
    output logic         dc_force_nc,      // 1 = MMU page C=0 (bypass D-Cache)
    output logic         dc_allow_buf,     // 1 = MMU page B=1 or MMU off (allow posted write FIFO)
    output logic         dc_adv,
    input  logic [31:0]  dc_rdata,
    input  logic         dc_ready,
    input  logic         dcache_wfifo_empty,

    // Hardware Page-Table Walker Bus Port (muxed onto s3c2400_bus M_ICACHE when ic_bus_busy==0)
    output logic         walk_bus_req,
    output logic [31:0]  walk_bus_addr,
    input  logic [31:0]  walk_bus_rdata,
    input  logic         walk_bus_ready,

    // Fault Register Writebacks to cp15_stub (Data Abort updates DFSR + FAR directly)
    output logic         fault_dfsr_we,
    output logic [7:0]   fault_dfsr_val,
    output logic         fault_far_we,
    output logic [31:0]  fault_far_val
);

    // =========================================================================
    // Page Size Encodings & ARM920T FSR Status Codes
    // =========================================================================
    localparam logic [1:0] SZ_SEC_1M   = 2'b00; // 1 MB Section  ([31:20])
    localparam logic [1:0] SZ_LARGE_64 = 2'b01; // 64 KB Large   ([31:16])
    localparam logic [1:0] SZ_SMALL_4K = 2'b10; // 4 KB Small    ([31:12])
    localparam logic [1:0] SZ_TINY_1K  = 2'b11; // 1 KB Tiny     ([31:10])

    localparam logic [3:0] FSR_SEC_TRANS = 4'h5; // 0101 Section Translation Fault
    localparam logic [3:0] FSR_PG_TRANS  = 4'h7; // 0111 Page Translation Fault
    localparam logic [3:0] FSR_SEC_DOM   = 4'h9; // 1001 Section Domain Fault
    localparam logic [3:0] FSR_PG_DOM    = 4'hB; // 1011 Page Domain Fault
    localparam logic [3:0] FSR_SEC_PERM  = 4'hD; // 1101 Section Permission Fault
    localparam logic [3:0] FSR_PG_PERM   = 4'hF; // 1111 Page Permission Fault

    // =========================================================================
    // Helper Functions: Tag Match, PA Assembly & ARMv4 Permission Evaluation
    // =========================================================================
    function automatic logic tag_match(
        input logic [31:10] mva_hi,
        input logic [31:10] ent_mva,
        input logic [1:0]   sz
    );
        logic m_top, m_19_16, m_15_12, m_11_10;
        m_top   = (mva_hi[31:20] == ent_mva[31:20]);
        m_19_16 = (mva_hi[19:16] == ent_mva[19:16]);
        m_15_12 = (mva_hi[15:12] == ent_mva[15:12]);
        m_11_10 = (mva_hi[11:10] == ent_mva[11:10]);
        case (sz)
            SZ_SEC_1M:   tag_match = m_top;
            SZ_LARGE_64: tag_match = m_top && m_19_16;
            SZ_SMALL_4K: tag_match = m_top && m_19_16 && m_15_12;
            SZ_TINY_1K:  tag_match = m_top && m_19_16 && m_15_12 && m_11_10;
        endcase
    endfunction

    function automatic logic [31:0] build_pa(
        input logic [19:0]  mva_lo,
        input logic [31:10] pa_base,
        input logic [1:0]   sz
    );
        case (sz)
            SZ_SEC_1M:   build_pa = {pa_base[31:20], mva_lo[19:0]};
            SZ_LARGE_64: build_pa = {pa_base[31:16], mva_lo[15:0]};
            SZ_SMALL_4K: build_pa = {pa_base[31:12], mva_lo[11:0]};
            SZ_TINY_1K:  build_pa = {pa_base[31:10], mva_lo[9:0]};
        endcase
    endfunction

    function automatic logic [1:0] select_subpage_ap(
        input logic [7:0]  ap8,
        input logic [1:0]  sub_lg,
        input logic [1:0]  sub_sm,
        input logic [1:0]  sz
    );
        logic [1:0] sub;
        case (sz)
            SZ_LARGE_64: sub = sub_lg;
            SZ_SMALL_4K: sub = sub_sm;
            default:     sub = 2'b00;
        endcase
        case (sub)
            2'b00: select_subpage_ap = ap8[1:0];
            2'b01: select_subpage_ap = ap8[3:2];
            2'b10: select_subpage_ap = ap8[5:4];
            2'b11: select_subpage_ap = ap8[7:6];
        endcase
    endfunction

    // Returns {perm_ok, is_dom_fault} for a given access
    function automatic logic [1:0] check_perms(
        input logic [3:0]  dom,
        input logic [1:0]  ap,
        input logic [31:0] dacr,
        input logic        is_priv,
        input logic        is_wr,
        input logic        s_bit,
        input logic        r_bit
    );
        logic [1:0] dctl;
        logic       ok;
        dctl = dacr[{dom, 1'b0} +: 2];
        ok   = 1'b0;
        if (dctl == 2'b11) begin
            // Manager domain: always allowed
            check_perms = 2'b10;
        end else if (dctl == 2'b01) begin
            // Client domain: check AP + Priv/User + S/R
            case (ap)
                2'b00: begin
                    if (!is_wr) begin
                        if (s_bit && !r_bit)      ok = is_priv;
                        else if (!s_bit && r_bit) ok = 1'b1;
                        else if (s_bit && r_bit)  ok = is_priv;
                        else                      ok = 1'b0;
                    end
                end
                2'b01: ok = is_priv;
                2'b10: ok = is_priv || !is_wr;
                2'b11: ok = 1'b1;
            endcase
            check_perms = {ok, 1'b0};
        end else begin
            // 2'b00 (No Access) or 2'b10 (Reserved): Domain Fault
            check_perms = 2'b01;
        end
    endfunction

    function automatic logic ap8_uniform(input logic [7:0] ap8);
        ap8_uniform = (ap8[7:6] == ap8[1:0]) && (ap8[5:4] == ap8[1:0]) && (ap8[3:2] == ap8[1:0]);
    endfunction

    // =========================================================================
    // 16-Entry Section/Large/Tiny CAM + 128-Entry 2-Way M10K 4KB Small-Page TLB
    // + Zero-Cycle Fast I-uTLB & 4-Entry Fast D-uTLB
    // =========================================================================
    localparam int TLB_N = 16;
    localparam int DU_N  = 4;   // 4-entry Fast D-uTLB (sprites/data + framebuffer/stack + heap + SFRs!)

    logic         tlb_valid [0:TLB_N-1];
    logic [31:10] tlb_mva   [0:TLB_N-1];
    logic [31:10] tlb_pa    [0:TLB_N-1];
    logic [1:0]   tlb_sz    [0:TLB_N-1];
    logic [3:0]   tlb_dom   [0:TLB_N-1];
    logic [7:0]   tlb_ap8   [0:TLB_N-1];
    logic         tlb_c     [0:TLB_N-1];
    logic         tlb_b     [0:TLB_N-1];
    logic [3:0]   tlb_repl;

    // 128-Entry 2-Way Set-Associative M10K 4KB Small-Page TLB (64 sets x 2 ways = 512 KB coverage!)
    // Entry [47:0]: {mva[31:18] (14b), pa[31:12] (20b), dom[3:0] (4b), ap8[7:0] (8b), c (1b), b (1b)}
    (* ramstyle = "M10K" *) logic [47:0] sp_tlb_w0 [0:63];
    (* ramstyle = "M10K" *) logic [47:0] sp_tlb_w1 [0:63];
    logic [63:0]  sp_valid_w0;
    logic [63:0]  sp_valid_w1;
    logic [63:0]  sp_repl_way;

    logic [5:0]   sp_rd_idx;
    logic [47:0]  sp_w0_q, sp_w1_q;
    logic         sp_v0_r, sp_v1_r;
    logic         sp_install;
    logic         sp_wr_w0, sp_wr_w1;
    logic [5:0]   sp_wr_idx;
    logic [47:0]  sp_wr_din;

    always_ff @(posedge clk_sys) begin
        if (sp_wr_w0) sp_tlb_w0[sp_wr_idx] <= sp_wr_din;
        if (sp_wr_w1) sp_tlb_w1[sp_wr_idx] <= sp_wr_din;
        sp_w0_q <= sp_tlb_w0[sp_rd_idx];
        sp_w1_q <= sp_tlb_w1[sp_rd_idx];
    end

    // Zero-Cycle 1-Entry Fast I-uTLB (minimum depth on ic_tag -> i_addr -> ic_data 80 MHz path)
    logic         iu_valid;
    logic [31:10] iu_mva;
    logic [31:10] iu_pa;
    logic [1:0]   iu_sz;
    logic [1:0]   iu_sub;
    logic         iu_all_sub;
    logic         iu_priv;

    // Zero-Cycle 4-Entry Fast D-uTLB (read/write permissions + C/B pre-verified on install)
    logic         du_valid   [0:DU_N-1];
    logic [31:10] du_mva     [0:DU_N-1];
    logic [31:10] du_pa      [0:DU_N-1];
    logic [1:0]   du_sz      [0:DU_N-1];
    logic [1:0]   du_sub     [0:DU_N-1];
    logic         du_all_sub [0:DU_N-1];
    logic         du_c       [0:DU_N-1];
    logic         du_b       [0:DU_N-1];
    logic         du_priv    [0:DU_N-1];
    logic         du_rd_ok   [0:DU_N-1];
    logic         du_wr_ok   [0:DU_N-1];
    logic [1:0]   du_repl;

    // =========================================================================
    // MMU FSM State & Latched Miss / Walk Context
    // =========================================================================
    typedef enum logic [3:0] {
        MMU_IDLE       = 4'd0,
        MMU_D_SCAN     = 4'd1,
        MMU_I_SCAN     = 4'd2,
        MMU_WALK_WAIT  = 4'd3,
        MMU_WALK_L1    = 4'd4,
        MMU_WALK_L2    = 4'd5,
        MMU_D_LAUNCH   = 4'd6,
        MMU_D_WAIT     = 4'd7,
        MMU_D_FAULT    = 4'd8,
        MMU_I_RELAUNCH = 4'd9,
        MMU_I_FAULT    = 4'd10,
        MMU_I_RESYNC   = 4'd11,
        MMU_D_CHECK    = 4'd12,
        MMU_I_CHECK    = 4'd13
    } mmu_state_t;

    mmu_state_t  state;

    // Pending / latched D-side miss request (preempts I-walks cleanly with zero dropped D-ops)
    logic        d_pend_valid;
    logic [31:0] dlat_mva;
    logic        dlat_we;
    logic [1:0]  dlat_size;
    logic [31:0] dlat_wdata;
    logic        dlat_priv;
    logic [31:0] dlat_pa;
    logic        dlat_c;
    logic        dlat_b;

    // Latched I-side miss request
    logic [31:0] ilat_mva;
    logic        ilat_priv;
    logic [31:0] ilat_pa;

    // Walk context
    logic        walk_is_d;
    logic [31:0] walk_mva;
    logic        walk_we;
    logic        walk_priv;
    logic [31:10] walk_l1_base;
    logic [3:0]  walk_l1_dom;
    logic        walk_is_fine;
    logic [7:0]  lat_fault_fsr;
    logic        i_fault_ready_r;
    logic        i_fault_abort_r;

    // =========================================================================
    // Fast-Path FCSE + uTLB Lookup & Main TLB Scan (Combinational)
    // =========================================================================
    logic [31:0] i_mva_live;
    logic [31:0] i_mva_pc;
    logic [31:0] d_mva_live;
    logic        iu_sub_ok;
    logic        iu_pc_sub_ok;
    logic [DU_N-1:0] du_sub_ok_v;
    logic [DU_N-1:0] du_hit_v;
    logic        iu_hit;
    logic        iu_pc_hit;
    logic        du_hit;
    logic [31:10] du_pa_sel;
    logic [1:0]   du_sz_sel;
    logic         du_c_sel;
    logic         du_b_sel;
    logic         du_rd_sel;
    logic         du_wr_sel;
    logic        du_perm_ok;
    logic [31:0] iu_pa_comb;
    logic [31:0] iu_pc_pa_comb;
    logic [31:0] du_pa_comb;

    logic        d_miss_now;
    logic        i_fast_miss;
    logic        i_fault_same_pc;

    // Main TLB scan Stage-1 comb + Stage-2 registered pipeline outputs (breaks 16-way CAM->DACR path!)
    logic [31:0]  scan_mva;
    logic [31:0]  chk_mva;
    logic [TLB_N-1:0] tlb_hit_vec;
    logic         scan_hit;
    logic [31:10] scan_pa;
    logic [1:0]   scan_sz;
    logic [3:0]   scan_dom;
    logic [7:0]   scan_ap8;
    logic         scan_c;
    logic         scan_b;

    logic         scan_hit_r;
    logic [31:10] scan_pa_r;
    logic [1:0]   scan_sz_r;
    logic [3:0]   scan_dom_r;
    logic [7:0]   scan_ap8_r;
    logic         scan_c_r;
    logic         scan_b_r;

    logic         sp_hit0, sp_hit1;
    logic         chk_hit;
    logic [31:10] chk_pa;
    logic [1:0]   chk_sz;
    logic [3:0]   chk_dom;
    logic [7:0]   chk_ap8;
    logic         chk_c;
    logic         chk_b;

    logic [1:0]   scan_ap_sel;
    logic [1:0]   scan_perm_res;
    logic [7:0]   scan_fault_fsr;

    // Walk descriptor decode helpers (used in MMU_WALK_L1 / MMU_WALK_L2)
    logic [1:0]   w_ap_sel;
    logic [1:0]   w_perm_res;
    logic [1:0]   w_rd_res;
    logic [1:0]   w_wr_res;
    logic [1:0]   w_l2_sz;
    logic [31:10] w_l2_pa;
    logic [7:0]   w_l2_ap8;

    integer di, ti;

    // =========================================================================
    // 1a. D-Side Response (d_ready / d_abort / d_rdata) — STRICTLY ZERO d_adv reads!
    // =========================================================================
    always_comb begin
        d_rdata = dc_rdata;
        d_abort = 1'b0;
        if (state == MMU_D_FAULT) begin
            d_ready = 1'b1;
            d_abort = 1'b1;
        end else if (state == MMU_D_LAUNCH) begin
            d_ready = 1'b0;
        end else if (!cp15_mmu_en || !d_pend_valid) begin
            d_ready = dc_ready;
        end else begin
            d_ready = 1'b0;
        end
    end

    // =========================================================================
    // 1b. D-Side Request Translation (4-Entry Fast D-uTLB -> dc_* & d_miss_now)
    // =========================================================================
    always_comb begin
        d_mva_live = (cp15_mmu_en && (d_vaddr[31:25] == 7'd0)) ? {cp15_fcse_pid, d_vaddr[24:0]} : d_vaddr;
        du_sub_ok_v = 4'd0;
        du_hit_v    = 4'd0;
        for (di = 0; di < DU_N; di = di + 1) begin
            du_sub_ok_v[di] = du_all_sub[di] ? 1'b1 :
                              (du_sz[di] == SZ_LARGE_64) ? (d_mva_live[15:14] == du_sub[di]) :
                              (du_sz[di] == SZ_SMALL_4K) ? (d_mva_live[11:10] == du_sub[di]) : 1'b1;
            du_hit_v[di]    = du_valid[di] && (du_priv[di] == cpu_is_priv) && du_sub_ok_v[di]
                           && tag_match(d_mva_live[31:10], du_mva[di], du_sz[di]);
        end

        du_hit    = |du_hit_v;
        du_pa_sel = 22'd0;
        du_sz_sel = SZ_SEC_1M;
        du_c_sel  = 1'b0;
        du_b_sel  = 1'b0;
        du_rd_sel = 1'b0;
        du_wr_sel = 1'b0;
        for (di = 0; di < DU_N; di = di + 1) begin
            if (du_hit_v[di]) begin
                du_pa_sel = du_pa_sel | du_pa[di];
                du_sz_sel = du_sz_sel | du_sz[di];
                du_c_sel  = du_c_sel  | du_c[di];
                du_b_sel  = du_b_sel  | du_b[di];
                du_rd_sel = du_rd_sel | du_rd_ok[di];
                du_wr_sel = du_wr_sel | du_wr_ok[di];
            end
        end

        du_perm_ok = d_we ? du_wr_sel : du_rd_sel;
        du_pa_comb = build_pa(d_mva_live[19:0], du_pa_sel, du_sz_sel);

        d_miss_now = cp15_mmu_en && !d_pend_valid && d_adv && d_req && dc_ready && !(du_hit && du_perm_ok);

        if (!cp15_mmu_en) begin
            dc_req       = d_req;
            dc_we        = d_we;
            dc_size      = d_size;
            dc_paddr     = d_vaddr;
            dc_wdata     = d_wdata;
            dc_force_nc  = 1'b0;
            dc_allow_buf = 1'b1;
            dc_adv       = d_adv;
        end else if (!d_pend_valid) begin
            dc_req       = d_req && du_hit && du_perm_ok;
            dc_we        = d_we;
            dc_size      = d_size;
            dc_paddr     = du_pa_comb;
            dc_wdata     = d_wdata;
            dc_force_nc  = !du_c_sel;
            dc_allow_buf = du_b_sel;
            dc_adv       = d_adv;
        end else begin
            dc_req       = 1'b0;
            dc_we        = dlat_we;
            dc_size      = dlat_size;
            dc_paddr     = dlat_pa;
            dc_wdata     = dlat_wdata;
            dc_force_nc  = !dlat_c;
            dc_allow_buf = dlat_b;
            dc_adv       = 1'b0;
        end

        if (state == MMU_D_LAUNCH) begin
            dc_req       = 1'b1;
            dc_we        = dlat_we;
            dc_size      = dlat_size;
            dc_paddr     = dlat_pa;
            dc_wdata     = dlat_wdata;
            dc_force_nc  = !dlat_c;
            dc_allow_buf = dlat_b;
            dc_adv       = 1'b1;
        end else if (state == MMU_D_FAULT) begin
            dc_req       = 1'b0;
            dc_adv       = 1'b0;
        end
    end

    // =========================================================================
    // 2. I-Side Response (i_ready / i_abort / i_rdata) — STRICTLY ZERO i_vaddr OR d_miss_now reads!
    // =========================================================================
    always_comb begin
        i_mva_pc        = (cp15_mmu_en && (if_pc_in[31:25] == 7'd0)) ? {cp15_fcse_pid, if_pc_in[24:0]} : if_pc_in;
        iu_pc_sub_ok    = iu_all_sub ? 1'b1 :
                          (iu_sz == SZ_LARGE_64) ? (i_mva_pc[15:14] == iu_sub) :
                          (iu_sz == SZ_SMALL_4K) ? (i_mva_pc[11:10] == iu_sub) : 1'b1;
        iu_pc_hit       = iu_valid && (iu_priv == cpu_is_priv) && iu_pc_sub_ok && tag_match(i_mva_pc[31:10], iu_mva, iu_sz);
        iu_pc_pa_comb   = build_pa(i_mva_pc[19:0], iu_pa, iu_sz);
        i_fault_same_pc = (i_mva_pc == ilat_mva);

        i_rdata         = (state == MMU_I_FAULT) ? 32'hE1A0_0000 : ic_rdata;
        i_ready         = (state == MMU_IDLE) ? ic_ready : i_fault_ready_r;
        i_abort         = i_fault_abort_r;
        i_abort_fsr     = lat_fault_fsr;
    end

    // =========================================================================
    // 3. I-Side Request Translation (1-Entry Fast I-uTLB -> ic_req / ic_paddr / i_fast_miss)
    //    Fully decoupled from d_miss_now for 80+ MHz M10K I-Cache timing!
    // =========================================================================
    always_comb begin
        i_mva_live  = (cp15_mmu_en && (i_vaddr[31:25] == 7'd0)) ? {cp15_fcse_pid, i_vaddr[24:0]} : i_vaddr;
        iu_sub_ok   = iu_all_sub ? 1'b1 :
                      (iu_sz == SZ_LARGE_64) ? (i_mva_live[15:14] == iu_sub) :
                      (iu_sz == SZ_SMALL_4K) ? (i_mva_live[11:10] == iu_sub) : 1'b1;
        iu_hit      = iu_valid && (iu_priv == cpu_is_priv) && iu_sub_ok && tag_match(i_mva_live[31:10], iu_mva, iu_sz);
        iu_pa_comb  = build_pa(i_mva_live[19:0], iu_pa, iu_sz);
        i_fast_miss = (state == MMU_IDLE) && cp15_mmu_en && i_req && !iu_hit;

        ic_req       = 1'b0;
        ic_lookup_en = 1'b0;
        ic_paddr     = i_vaddr;

        case (state)
            MMU_IDLE: begin
                ic_lookup_en = i_req;
                if (!cp15_mmu_en) begin
                    ic_req   = i_req;
                    ic_paddr = i_vaddr;
                end else begin
                    ic_req   = i_req && iu_hit;
                    ic_paddr = iu_pa_comb;
                end
            end
            MMU_I_RELAUNCH: begin
                ic_req       = !d_pend_valid;
                ic_lookup_en = !d_pend_valid;
                ic_paddr     = ilat_pa;
            end
            MMU_I_RESYNC: begin
                ic_req       = !d_pend_valid && if_fetched_in && iu_pc_hit;
                ic_lookup_en = !d_pend_valid && if_fetched_in;
                ic_paddr     = iu_pc_pa_comb;
            end
            default: begin
                ic_req       = 1'b0;
                ic_lookup_en = 1'b0;
                ic_paddr     = i_vaddr;
            end
        endcase
    end

    // =========================================================================
    // 4a. 16-Entry Section/Large CAM + 128-Entry M10K 4KB Small-Page TLB Stage-1
    // =========================================================================
    always_comb begin
        scan_mva    = (state == MMU_D_SCAN) ? dlat_mva : ilat_mva;
        sp_rd_idx   = scan_mva[17:12];
        tlb_hit_vec = 16'd0;
        for (ti = 0; ti < TLB_N; ti = ti + 1) begin
            tlb_hit_vec[ti] = tlb_valid[ti] && tag_match(scan_mva[31:10], tlb_mva[ti], tlb_sz[ti]);
        end

        scan_hit = |tlb_hit_vec;
        scan_pa  = 22'd0;
        scan_sz  = SZ_SEC_1M;
        scan_dom = 4'd0;
        scan_ap8 = 8'd0;
        scan_c   = 1'b0;
        scan_b   = 1'b0;

        // Flat OR-reduction across disjoint TLB entries (shallow balanced LUT tree!)
        for (ti = 0; ti < TLB_N; ti = ti + 1) begin
            if (tlb_hit_vec[ti]) begin
                scan_pa  = scan_pa  | tlb_pa[ti];
                scan_sz  = scan_sz  | tlb_sz[ti];
                scan_dom = scan_dom | tlb_dom[ti];
                scan_ap8 = scan_ap8 | tlb_ap8[ti];
                scan_c   = scan_c   | tlb_c[ti];
                scan_b   = scan_b   | tlb_b[ti];
            end
        end
    end

    // =========================================================================
    // 4b. Main TLB Stage-2 Merge (CAM + 2-Way M10K 4KB TLB) & Page-Table Walker
    // =========================================================================
    always_comb begin
        chk_mva = (state == MMU_D_CHECK) ? dlat_mva : ilat_mva;
        sp_hit0 = sp_v0_r && (sp_w0_q[47:34] == chk_mva[31:18]);
        sp_hit1 = sp_v1_r && (sp_w1_q[47:34] == chk_mva[31:18]);
        chk_hit = scan_hit_r || sp_hit0 || sp_hit1;

        if (scan_hit_r) begin
            chk_pa  = scan_pa_r;
            chk_sz  = scan_sz_r;
            chk_dom = scan_dom_r;
            chk_ap8 = scan_ap8_r;
            chk_c   = scan_c_r;
            chk_b   = scan_b_r;
        end else if (sp_hit0) begin
            chk_pa  = {sp_w0_q[33:14], 2'b00};
            chk_sz  = SZ_SMALL_4K;
            chk_dom = sp_w0_q[13:10];
            chk_ap8 = sp_w0_q[9:2];
            chk_c   = sp_w0_q[1];
            chk_b   = sp_w0_q[0];
        end else begin
            chk_pa  = {sp_w1_q[33:14], 2'b00};
            chk_sz  = SZ_SMALL_4K;
            chk_dom = sp_w1_q[13:10];
            chk_ap8 = sp_w1_q[9:2];
            chk_c   = sp_w1_q[1];
            chk_b   = sp_w1_q[0];
        end

        scan_ap_sel   = select_subpage_ap(chk_ap8, chk_mva[15:14], chk_mva[11:10], chk_sz);
        scan_perm_res = check_perms(chk_dom, scan_ap_sel, cp15_dacr,
                                    (state == MMU_D_CHECK) ? dlat_priv : ilat_priv,
                                    (state == MMU_D_CHECK) ? dlat_we   : 1'b0,
                                    cp15_sys_prot, cp15_rom_prot);
        if (scan_perm_res[0]) begin
            scan_fault_fsr = {chk_dom, (chk_sz == SZ_SEC_1M) ? FSR_SEC_DOM : FSR_PG_DOM};
        end else begin
            scan_fault_fsr = {chk_dom, (chk_sz == SZ_SEC_1M) ? FSR_SEC_PERM : FSR_PG_PERM};
        end

        // Walk L1/L2 permission & descriptor decode
        w_l2_sz  = SZ_SMALL_4K;
        w_l2_pa  = 22'd0;
        w_l2_ap8 = 8'd0;
        if (state == MMU_WALK_L1) begin
            w_l2_sz  = SZ_SEC_1M;
            w_l2_pa  = {walk_bus_rdata[31:20], 10'd0};
            w_l2_ap8 = {4{walk_bus_rdata[11:10]}};
        end else begin
            case (walk_bus_rdata[1:0])
                2'b01: begin // 64 KB Large Page
                    w_l2_sz  = SZ_LARGE_64;
                    w_l2_pa  = {walk_bus_rdata[31:16], 6'd0};
                    w_l2_ap8 = walk_bus_rdata[11:4];
                end
                2'b10: begin // 4 KB Small Page
                    w_l2_sz  = SZ_SMALL_4K;
                    w_l2_pa  = {walk_bus_rdata[31:12], 2'd0};
                    w_l2_ap8 = walk_bus_rdata[11:4];
                end
                default: begin // 2'b11 = 1 KB Tiny Page (Fine PT)
                    w_l2_sz  = SZ_TINY_1K;
                    w_l2_pa  = walk_bus_rdata[31:10];
                    w_l2_ap8 = {4{walk_bus_rdata[5:4]}};
                end
            endcase
        end

        w_ap_sel   = select_subpage_ap(w_l2_ap8, walk_mva[15:14], walk_mva[11:10], w_l2_sz);
        w_perm_res = check_perms((state == MMU_WALK_L1) ? walk_bus_rdata[8:5] : walk_l1_dom,
                                 w_ap_sel, cp15_dacr, walk_priv, walk_we, cp15_sys_prot, cp15_rom_prot);
        w_rd_res   = check_perms((state == MMU_WALK_L1) ? walk_bus_rdata[8:5] : walk_l1_dom,
                                 w_ap_sel, cp15_dacr, walk_priv, 1'b0, cp15_sys_prot, cp15_rom_prot);
        w_wr_res   = check_perms((state == MMU_WALK_L1) ? walk_bus_rdata[8:5] : walk_l1_dom,
                                 w_ap_sel, cp15_dacr, walk_priv, 1'b1, cp15_sys_prot, cp15_rom_prot);

        walk_bus_req  = 1'b0;
        walk_bus_addr = 32'd0;
        if (state == MMU_WALK_L1) begin
            walk_bus_req  = 1'b1;
            walk_bus_addr = {cp15_ttbr, walk_mva[31:20], 2'b00};
        end else if (state == MMU_WALK_L2) begin
            walk_bus_req  = 1'b1;
            walk_bus_addr = walk_is_fine
                          ? {walk_l1_base[31:12], walk_mva[19:10], 2'b00}
                          : {walk_l1_base[31:10], walk_mva[19:12], 2'b00};
        end

        // 128-entry M10K 4KB Small-Page TLB write strobe (fires on valid L2 4KB walk completion)
        sp_install = (state == MMU_WALK_L2) && walk_bus_ready
                  && !((walk_bus_rdata[1:0] == 2'b00) || (!walk_is_fine && (walk_bus_rdata[1:0] == 2'b11)))
                  && (w_l2_sz == SZ_SMALL_4K) && !cp15_tlb_inv;
        sp_wr_idx  = walk_mva[17:12];
        sp_wr_din  = {walk_mva[31:18], w_l2_pa[31:12], walk_l1_dom, w_l2_ap8, walk_bus_rdata[3], walk_bus_rdata[2]};
        sp_wr_w0   = sp_install && !sp_repl_way[sp_wr_idx];
        sp_wr_w1   = sp_install &&  sp_repl_way[sp_wr_idx];
    end

    // =========================================================================
    // Sequential MMU FSM, TLB Maintenance & Fault Register Updates
    // =========================================================================
    integer tj;
    logic [1:0] scan_rd_res, scan_wr_res;
    logic       unused_mmu_bits;

    always_comb begin
        scan_rd_res = check_perms(chk_dom, scan_ap_sel, cp15_dacr, dlat_priv, 1'b0, cp15_sys_prot, cp15_rom_prot);
        scan_wr_res = check_perms(chk_dom, scan_ap_sel, cp15_dacr, dlat_priv, 1'b1, cp15_sys_prot, cp15_rom_prot);
    end

    assign unused_mmu_bits = &{1'b0, w_rd_res[0], w_wr_res[0], scan_rd_res[0], scan_wr_res[0],
                               scan_mva[9:0], chk_mva[17:16], chk_mva[13:12], chk_mva[9:0]};

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            state          <= MMU_IDLE;
            d_pend_valid   <= 1'b0;
            tlb_repl       <= 4'd0;
            du_repl        <= 2'd0;
            for (tj = 0; tj < TLB_N; tj = tj + 1) begin
                tlb_valid[tj] <= 1'b0;
                tlb_mva[tj]   <= 22'd0;
                tlb_pa[tj]    <= 22'd0;
                tlb_sz[tj]    <= SZ_SEC_1M;
                tlb_dom[tj]   <= 4'd0;
                tlb_ap8[tj]   <= 8'd0;
                tlb_c[tj]     <= 1'b0;
                tlb_b[tj]     <= 1'b0;
            end
            sp_valid_w0    <= 64'd0;
            sp_valid_w1    <= 64'd0;
            sp_repl_way    <= 64'd0;
            sp_v0_r        <= 1'b0;
            sp_v1_r        <= 1'b0;
            iu_valid       <= 1'b0;
            iu_mva         <= 22'd0;
            iu_pa          <= 22'd0;
            iu_sz          <= SZ_SEC_1M;
            iu_sub         <= 2'd0;
            iu_all_sub     <= 1'b0;
            iu_priv        <= 1'b1;
            for (tj = 0; tj < DU_N; tj = tj + 1) begin
                du_valid[tj]   <= 1'b0;
                du_mva[tj]     <= 22'd0;
                du_pa[tj]      <= 22'd0;
                du_sz[tj]      <= SZ_SEC_1M;
                du_sub[tj]     <= 2'd0;
                du_all_sub[tj] <= 1'b0;
                du_c[tj]       <= 1'b0;
                du_b[tj]       <= 1'b0;
                du_priv[tj]    <= 1'b1;
                du_rd_ok[tj]   <= 1'b0;
                du_wr_ok[tj]   <= 1'b0;
            end
            dlat_mva       <= 32'd0;
            dlat_we        <= 1'b0;
            dlat_size      <= 2'd0;
            dlat_wdata     <= 32'd0;
            dlat_priv      <= 1'b1;
            dlat_pa        <= 32'd0;
            dlat_c         <= 1'b0;
            dlat_b         <= 1'b0;
            ilat_mva       <= 32'd0;
            ilat_priv      <= 1'b1;
            ilat_pa        <= 32'd0;
            walk_is_d      <= 1'b0;
            walk_mva       <= 32'd0;
            walk_we        <= 1'b0;
            walk_priv      <= 1'b1;
            walk_l1_base   <= 22'd0;
            walk_l1_dom    <= 4'd0;
            walk_is_fine   <= 1'b0;
            scan_hit_r     <= 1'b0;
            scan_pa_r      <= 22'd0;
            scan_sz_r      <= SZ_SEC_1M;
            scan_dom_r     <= 4'd0;
            scan_ap8_r     <= 8'd0;
            scan_c_r       <= 1'b0;
            scan_b_r       <= 1'b0;
            lat_fault_fsr   <= 8'd0;
            i_fault_ready_r <= 1'b0;
            i_fault_abort_r <= 1'b0;
            fault_dfsr_we   <= 1'b0;
            fault_dfsr_val <= 8'd0;
            fault_far_we   <= 1'b0;
            fault_far_val  <= 32'd0;
        end else begin
            fault_dfsr_we   <= 1'b0;
            fault_far_we    <= 1'b0;
            i_fault_ready_r <= 1'b0;
            i_fault_abort_r <= 1'b0;

            // Capture any incoming D-side miss immediately (even during an in-flight I-walk!)
            if (d_miss_now) begin
                d_pend_valid <= 1'b1;
                dlat_mva     <= d_mva_live;
                dlat_we      <= d_we;
                dlat_size    <= d_size;
                dlat_wdata   <= d_wdata;
                dlat_priv    <= cpu_is_priv;
            end

            case (state)
                MMU_IDLE: begin
                    if (d_miss_now) begin
                        state <= MMU_D_SCAN;
                    end else if (i_fast_miss) begin
                        ilat_mva  <= i_mva_live;
                        ilat_priv <= cpu_is_priv;
                        state     <= MMU_I_SCAN;
                    end
                end

                MMU_D_SCAN: begin
                    // Stage 1: register 16-entry CAM match + M10K 4KB valid flags (M10K data latches in parallel)
                    scan_hit_r <= scan_hit;
                    scan_pa_r  <= scan_pa;
                    scan_sz_r  <= scan_sz;
                    scan_dom_r <= scan_dom;
                    scan_ap8_r <= scan_ap8;
                    scan_c_r   <= scan_c;
                    scan_b_r   <= scan_b;
                    sp_v0_r    <= sp_valid_w0[sp_rd_idx];
                    sp_v1_r    <= sp_valid_w1[sp_rd_idx];
                    state      <= MMU_D_CHECK;
                end

                MMU_D_CHECK: begin
                    // Stage 2: check domain/AP permissions on merged CAM / M10K 4KB TLB hit
                    if (chk_hit) begin
                        if (scan_perm_res[1]) begin
                            // Main TLB Hit + Permission OK -> install into 4-entry D-uTLB & launch D-Cache!
                            du_valid[du_repl]   <= 1'b1;
                            du_mva[du_repl]     <= dlat_mva[31:10];
                            du_pa[du_repl]      <= chk_pa;
                            du_sz[du_repl]      <= chk_sz;
                            du_sub[du_repl]     <= (chk_sz == SZ_LARGE_64) ? dlat_mva[15:14] : dlat_mva[11:10];
                            du_all_sub[du_repl] <= (chk_sz == SZ_SEC_1M) || (chk_sz == SZ_TINY_1K) || ap8_uniform(chk_ap8);
                            du_c[du_repl]       <= chk_c;
                            du_b[du_repl]       <= chk_b;
                            du_priv[du_repl]    <= dlat_priv;
                            du_rd_ok[du_repl]   <= scan_rd_res[1];
                            du_wr_ok[du_repl]   <= scan_wr_res[1];
                            du_repl             <= du_repl + 2'd1;
                            dlat_pa             <= build_pa(dlat_mva[19:0], chk_pa, chk_sz);
                            dlat_c              <= chk_c;
                            dlat_b              <= chk_b;
                            state               <= MMU_D_LAUNCH;
                        end else begin
                            // Domain or Permission Fault on D-side
                            lat_fault_fsr  <= scan_fault_fsr;
                            fault_dfsr_we  <= 1'b1;
                            fault_dfsr_val <= scan_fault_fsr;
                            fault_far_we   <= 1'b1;
                            fault_far_val  <= dlat_mva;
                            state          <= MMU_D_FAULT;
                        end
                    end else begin
                        // Main TLB Miss -> start Hardware Page-Table Walk
                        walk_is_d <= 1'b1;
                        walk_mva  <= dlat_mva;
                        walk_we   <= dlat_we;
                        walk_priv <= dlat_priv;
                        state     <= MMU_WALK_WAIT;
                    end
                end

                MMU_I_SCAN: begin
                    if (d_miss_now || d_pend_valid) begin
                        state <= MMU_D_SCAN;
                    end else if (!i_fault_same_pc) begin
                        state <= MMU_I_RESYNC;
                    end else begin
                        scan_hit_r <= scan_hit;
                        scan_pa_r  <= scan_pa;
                        scan_sz_r  <= scan_sz;
                        scan_dom_r <= scan_dom;
                        scan_ap8_r <= scan_ap8;
                        scan_c_r   <= scan_c;
                        scan_b_r   <= scan_b;
                        sp_v0_r    <= sp_valid_w0[sp_rd_idx];
                        sp_v1_r    <= sp_valid_w1[sp_rd_idx];
                        state      <= MMU_I_CHECK;
                    end
                end

                MMU_I_CHECK: begin
                    if (d_miss_now || d_pend_valid) begin
                        state <= MMU_D_SCAN;
                    end else if (!i_fault_same_pc) begin
                        state <= MMU_I_RESYNC;
                    end else if (chk_hit) begin
                        if (scan_perm_res[1]) begin
                            iu_valid   <= 1'b1;
                            iu_mva     <= ilat_mva[31:10];
                            iu_pa      <= chk_pa;
                            iu_sz      <= chk_sz;
                            iu_sub     <= (chk_sz == SZ_LARGE_64) ? ilat_mva[15:14] : ilat_mva[11:10];
                            iu_all_sub <= (chk_sz == SZ_SEC_1M) || (chk_sz == SZ_TINY_1K) || ap8_uniform(chk_ap8);
                            iu_priv    <= ilat_priv;
                            ilat_pa    <= build_pa(ilat_mva[19:0], chk_pa, chk_sz);
                            state      <= MMU_I_RELAUNCH;
                        end else begin
                            lat_fault_fsr <= scan_fault_fsr;
                            state         <= MMU_I_FAULT;
                        end
                    end else begin
                        walk_is_d <= 1'b0;
                        walk_mva  <= ilat_mva;
                        walk_we   <= 1'b0;
                        walk_priv <= ilat_priv;
                        state     <= MMU_WALK_WAIT;
                    end
                end

                MMU_WALK_WAIT: begin
                    if (!walk_is_d && (d_miss_now || d_pend_valid)) begin
                        state <= MMU_D_SCAN;
                    end else if (!walk_is_d && !i_fault_same_pc) begin
                        state <= MMU_I_RESYNC;
                    end else if (dcache_wfifo_empty && !ic_bus_busy) begin
                        state <= MMU_WALK_L1;
                    end
                end

                MMU_WALK_L1: begin
                    if (walk_bus_ready) begin
                        walk_l1_base <= walk_bus_rdata[31:10];
                        walk_l1_dom  <= walk_bus_rdata[8:5];
                        case (walk_bus_rdata[1:0])
                            2'b00: begin
                                // Section Translation Fault (FSR = {4'h0, 4'h5})
                                lat_fault_fsr <= {4'h0, FSR_SEC_TRANS};
                                if (walk_is_d) begin
                                    fault_dfsr_we  <= 1'b1;
                                    fault_dfsr_val <= {4'h0, FSR_SEC_TRANS};
                                    fault_far_we   <= 1'b1;
                                    fault_far_val  <= walk_mva;
                                    state          <= MMU_D_FAULT;
                                end else if (d_miss_now || d_pend_valid) begin
                                    state <= MMU_D_SCAN;
                                end else if (!i_fault_same_pc) begin
                                    state <= MMU_I_RESYNC;
                                end else begin
                                    state <= MMU_I_FAULT;
                                end
                            end
                            2'b10: begin
                                // 1 MB Section Descriptor -> install into Main TLB
                                tlb_valid[tlb_repl] <= 1'b1;
                                tlb_mva[tlb_repl]   <= walk_mva[31:10];
                                tlb_pa[tlb_repl]    <= {walk_bus_rdata[31:20], 10'd0};
                                tlb_sz[tlb_repl]    <= SZ_SEC_1M;
                                tlb_dom[tlb_repl]   <= walk_bus_rdata[8:5];
                                tlb_ap8[tlb_repl]   <= {4{walk_bus_rdata[11:10]}};
                                tlb_c[tlb_repl]     <= walk_bus_rdata[3];
                                tlb_b[tlb_repl]     <= walk_bus_rdata[2];
                                tlb_repl            <= tlb_repl + 4'd1;

                                if (w_perm_res[1]) begin
                                    if (walk_is_d) begin
                                        du_valid[du_repl]   <= 1'b1;
                                        du_mva[du_repl]     <= walk_mva[31:10];
                                        du_pa[du_repl]      <= {walk_bus_rdata[31:20], 10'd0};
                                        du_sz[du_repl]      <= SZ_SEC_1M;
                                        du_sub[du_repl]     <= 2'd0;
                                        du_all_sub[du_repl] <= 1'b1;
                                        du_c[du_repl]       <= walk_bus_rdata[3];
                                        du_b[du_repl]       <= walk_bus_rdata[2];
                                        du_priv[du_repl]    <= walk_priv;
                                        du_rd_ok[du_repl]   <= w_rd_res[1];
                                        du_wr_ok[du_repl]   <= w_wr_res[1];
                                        du_repl             <= du_repl + 2'd1;
                                        dlat_pa             <= {walk_bus_rdata[31:20], walk_mva[19:0]};
                                        dlat_c              <= walk_bus_rdata[3];
                                        dlat_b              <= walk_bus_rdata[2];
                                        state               <= MMU_D_LAUNCH;
                                    end else begin
                                        iu_valid   <= 1'b1;
                                        iu_mva     <= walk_mva[31:10];
                                        iu_pa      <= {walk_bus_rdata[31:20], 10'd0};
                                        iu_sz      <= SZ_SEC_1M;
                                        iu_sub     <= 2'd0;
                                        iu_all_sub <= 1'b1;
                                        iu_priv    <= walk_priv;
                                        ilat_pa    <= {walk_bus_rdata[31:20], walk_mva[19:0]};
                                        if (d_miss_now || d_pend_valid)  state <= MMU_D_SCAN;
                                        else if (!i_fault_same_pc)       state <= MMU_I_RESYNC;
                                        else                             state <= MMU_I_RELAUNCH;
                                    end
                                end else begin
                                    lat_fault_fsr <= {walk_bus_rdata[8:5], w_perm_res[0] ? FSR_SEC_DOM : FSR_SEC_PERM};
                                    if (walk_is_d) begin
                                        fault_dfsr_we  <= 1'b1;
                                        fault_dfsr_val <= {walk_bus_rdata[8:5], w_perm_res[0] ? FSR_SEC_DOM : FSR_SEC_PERM};
                                        fault_far_we   <= 1'b1;
                                        fault_far_val  <= walk_mva;
                                        state          <= MMU_D_FAULT;
                                    end else if (d_miss_now || d_pend_valid) begin
                                        state <= MMU_D_SCAN;
                                    end else if (!i_fault_same_pc) begin
                                        state <= MMU_I_RESYNC;
                                    end else begin
                                        state <= MMU_I_FAULT;
                                    end
                                end
                            end
                            2'b01: begin
                                // Coarse L2 Page Table
                                walk_is_fine <= 1'b0;
                                if (!walk_is_d && (d_miss_now || d_pend_valid)) state <= MMU_D_SCAN;
                                else if (!walk_is_d && !i_fault_same_pc)        state <= MMU_I_RESYNC;
                                else                                            state <= MMU_WALK_L2;
                            end
                            2'b11: begin
                                // Fine L2 Page Table
                                walk_is_fine <= 1'b1;
                                if (!walk_is_d && (d_miss_now || d_pend_valid)) state <= MMU_D_SCAN;
                                else if (!walk_is_d && !i_fault_same_pc)        state <= MMU_I_RESYNC;
                                else                                            state <= MMU_WALK_L2;
                            end
                        endcase
                    end
                end

                MMU_WALK_L2: begin
                    if (walk_bus_ready) begin
                        if ((walk_bus_rdata[1:0] == 2'b00) || (!walk_is_fine && (walk_bus_rdata[1:0] == 2'b11))) begin
                            // Page Translation Fault
                            lat_fault_fsr <= {walk_l1_dom, FSR_PG_TRANS};
                            if (walk_is_d) begin
                                fault_dfsr_we  <= 1'b1;
                                fault_dfsr_val <= {walk_l1_dom, FSR_PG_TRANS};
                                fault_far_we   <= 1'b1;
                                fault_far_val  <= walk_mva;
                                state          <= MMU_D_FAULT;
                            end else if (d_miss_now || d_pend_valid) begin
                                state <= MMU_D_SCAN;
                            end else if (!i_fault_same_pc) begin
                                state <= MMU_I_RESYNC;
                            end else begin
                                state <= MMU_I_FAULT;
                            end
                        end else begin
                            // Valid L2 Large / Small / Tiny Page -> install into M10K 4KB TLB or 16-entry CAM
                            if (w_l2_sz == SZ_SMALL_4K) begin
                                if (!sp_repl_way[walk_mva[17:12]]) sp_valid_w0[walk_mva[17:12]] <= 1'b1;
                                else                               sp_valid_w1[walk_mva[17:12]] <= 1'b1;
                                sp_repl_way[walk_mva[17:12]] <= ~sp_repl_way[walk_mva[17:12]];
                            end else begin
                                tlb_valid[tlb_repl] <= 1'b1;
                                tlb_mva[tlb_repl]   <= walk_mva[31:10];
                                tlb_pa[tlb_repl]    <= w_l2_pa;
                                tlb_sz[tlb_repl]    <= w_l2_sz;
                                tlb_dom[tlb_repl]   <= walk_l1_dom;
                                tlb_ap8[tlb_repl]   <= w_l2_ap8;
                                tlb_c[tlb_repl]     <= walk_bus_rdata[3];
                                tlb_b[tlb_repl]     <= walk_bus_rdata[2];
                                tlb_repl            <= tlb_repl + 4'd1;
                            end

                            if (w_perm_res[1]) begin
                                if (walk_is_d) begin
                                    du_valid[du_repl]   <= 1'b1;
                                    du_mva[du_repl]     <= walk_mva[31:10];
                                    du_pa[du_repl]      <= w_l2_pa;
                                    du_sz[du_repl]      <= w_l2_sz;
                                    du_sub[du_repl]     <= (w_l2_sz == SZ_LARGE_64) ? walk_mva[15:14] : walk_mva[11:10];
                                    du_all_sub[du_repl] <= (w_l2_sz == SZ_TINY_1K) || ap8_uniform(w_l2_ap8);
                                    du_c[du_repl]       <= walk_bus_rdata[3];
                                    du_b[du_repl]       <= walk_bus_rdata[2];
                                    du_priv[du_repl]    <= walk_priv;
                                    du_rd_ok[du_repl]   <= w_rd_res[1];
                                    du_wr_ok[du_repl]   <= w_wr_res[1];
                                    du_repl             <= du_repl + 2'd1;
                                    dlat_pa             <= build_pa(walk_mva[19:0], w_l2_pa, w_l2_sz);
                                    dlat_c              <= walk_bus_rdata[3];
                                    dlat_b              <= walk_bus_rdata[2];
                                    state               <= MMU_D_LAUNCH;
                                end else begin
                                    iu_valid   <= 1'b1;
                                    iu_mva     <= walk_mva[31:10];
                                    iu_pa      <= w_l2_pa;
                                    iu_sz      <= w_l2_sz;
                                    iu_sub     <= (w_l2_sz == SZ_LARGE_64) ? walk_mva[15:14] : walk_mva[11:10];
                                    iu_all_sub <= (w_l2_sz == SZ_TINY_1K) || ap8_uniform(w_l2_ap8);
                                    iu_priv    <= walk_priv;
                                    ilat_pa    <= build_pa(walk_mva[19:0], w_l2_pa, w_l2_sz);
                                    if (d_miss_now || d_pend_valid)  state <= MMU_D_SCAN;
                                    else if (!i_fault_same_pc)       state <= MMU_I_RESYNC;
                                    else                             state <= MMU_I_RELAUNCH;
                                end
                            end else begin
                                lat_fault_fsr <= {walk_l1_dom, w_perm_res[0] ? FSR_PG_DOM : FSR_PG_PERM};
                                if (walk_is_d) begin
                                    fault_dfsr_we  <= 1'b1;
                                    fault_dfsr_val <= {walk_l1_dom, w_perm_res[0] ? FSR_PG_DOM : FSR_PG_PERM};
                                    fault_far_we   <= 1'b1;
                                    fault_far_val  <= walk_mva;
                                    state          <= MMU_D_FAULT;
                                end else if (d_miss_now || d_pend_valid) begin
                                    state <= MMU_D_SCAN;
                                end else if (!i_fault_same_pc) begin
                                    state <= MMU_I_RESYNC;
                                end else begin
                                    state <= MMU_I_FAULT;
                                end
                            end
                        end
                    end
                end

                MMU_D_LAUNCH: begin
                    if (dc_ready) begin
                        d_pend_valid <= 1'b0;
                        state        <= MMU_D_WAIT;
                    end
                end

                MMU_D_WAIT: begin
                    if (dc_ready) begin
                        if (d_miss_now) begin
                            state <= MMU_D_SCAN;
                        end else begin
                            state <= MMU_I_RESYNC;
                        end
                    end
                end

                MMU_D_FAULT: begin
                    d_pend_valid <= 1'b0;
                    state        <= MMU_IDLE;
                end

                MMU_I_RELAUNCH: begin
                    if (d_miss_now || d_pend_valid) begin
                        state <= MMU_D_SCAN;
                    end else if (ic_ready) begin
                        state <= MMU_IDLE;
                    end
                end

                MMU_I_RESYNC: begin
                    if (d_miss_now || d_pend_valid) begin
                        state <= MMU_D_SCAN;
                    end else if (!cp15_mmu_en || !if_fetched_in) begin
                        state <= MMU_IDLE;
                    end else if (iu_pc_hit) begin
                        if (ic_ready) state <= MMU_IDLE;
                    end else begin
                        ilat_mva  <= i_mva_pc;
                        ilat_priv <= cpu_is_priv;
                        state     <= MMU_I_SCAN;
                    end
                end

                MMU_I_FAULT: begin
                    if (i_fault_ready_r) begin
                        if (i_fault_abort_r) begin
                            state <= MMU_IDLE;
                        end
                    end else if (d_miss_now || d_pend_valid) begin
                        state <= MMU_D_SCAN;
                    end else if (!i_fault_same_pc) begin
                        state <= MMU_I_RESYNC;
                    end else if (!if_fetched_in) begin
                        i_fault_ready_r <= 1'b1;
                        i_fault_abort_r <= 1'b0;
                    end else if (!if_skid_valid_in) begin
                        i_fault_ready_r <= 1'b1;
                        i_fault_abort_r <= 1'b1;
                    end
                end

                default: state <= MMU_IDLE;
            endcase

            // CP15 TLB / Control / TTBR / DACR / FCSE Invalidation (highest priority)
            if (cp15_tlb_inv) begin
                for (tj = 0; tj < TLB_N; tj = tj + 1) tlb_valid[tj] <= 1'b0;
                sp_valid_w0 <= 64'd0;
                sp_valid_w1 <= 64'd0;
                iu_valid <= 1'b0;
                for (tj = 0; tj < DU_N;  tj = tj + 1) du_valid[tj]  <= 1'b0;
                du_repl <= 2'd0;
            end
        end
    end

endmodule
