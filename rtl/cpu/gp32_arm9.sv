// gp32_arm9.sv — 5-Stage Pipelined Harvard ARMv4T Soft-CPU Core (ARM920T-Class)
// Stages: IF (1-cyc M10K I-Cache) -> ID (Thumb->ARM + RegFile + uOp Seq)
//         -> EX (Fwd + Shifter + ALU + 2-cyc DSP Mul + Branch + CP15)
//         -> MEM (Registered Addr to 1-cyc M10K D-Cache / MMIO)
//         -> WB (Load Rotate/SignExt + 2-Port Reg Writeback + Precise Commit)
`timescale 1ns/1ps

module gp32_arm9 (
    input  logic        clk_sys,
    input  logic        rst_cpu,

    input  logic        ce_cpu,           // Synchronous CPU clock enable (MPLLCON / pause / step)
    input  logic        boot_vec_override,// 1 = start at boot_vec_addr on reset release
    input  logic [31:0] boot_vec_addr,

    // Interrupt Inputs (Active HIGH levels from s3c2400_timers_intc)
    input  logic        cpu_irq,
    input  logic        cpu_fiq,

    // Harvard Instruction Port (to gp32_arm9_mmu / 1-cycle gp32_icache)
    output logic        i_req,
    output logic [31:0] i_addr,           // Word-aligned fetch address (drives M10K next-edge)
    input  logic [31:0] i_rdata,
    input  logic        i_ready,          // 1 = i_rdata valid for current if_pc
    input  logic        i_abort,          // 1 = Prefetch Abort on returned instruction
    input  logic [7:0]  i_abort_fsr,      // IFSR value for Prefetch Abort

    // Harvard Data Port (to gp32_arm9_mmu / 1-cycle gp32_dcache / s3c2400_bus)
    output logic        d_req,            // Registered from ex_mem (zero ALU->M10K path)
    output logic        d_we,
    output logic [1:0]  d_size,           // 00=8b, 01=16b, 10=32b
    output logic [31:0] d_addr,
    output logic [31:0] d_wdata,
    output logic        d_adv,            // 1 = MEM->WB advancing this cycle (accept d_req)
    input  logic [31:0] d_rdata,          // Valid in WB when d_ready == 1
    input  logic        d_ready,          // 1 = WB memory op complete
    input  logic        d_abort,          // 1 = Data Abort on WB memory op

    // Synchronous CP15 Coprocessor Sideband (cp15_stub.sv contract)
    output logic        cp15_req,
    output logic        cp15_wr,
    output logic [3:0]  cp15_crn,
    output logic [3:0]  cp15_crm,
    output logic [2:0]  cp15_op1,
    output logic [2:0]  cp15_op2,
    output logic [31:0] cp15_wdata,
    input  logic [31:0] cp15_rdata,
    input  logic        cp15_high_vec,    // CP15 c1[13]: 1 = 0xFFFF_0000 exception vectors
    input  logic        cp15_wfi_req,     // 1 = MCR p15,0,Rd,c7,c0,4 (Wait-For-Interrupt)

    // MMU Status & Prefetch Abort Fault Output
    output logic        cpu_is_priv,      // 1 = Privileged mode (CPSR != MODE_USR)
    output logic        if_fetched_out,   // Exported if_fetched for MMU PABT handshake
    output logic [31:0] if_pc_out,        // Exported word-aligned if_pc (FF) for MMU stale-walk check
    output logic        if_skid_valid_out,// Exported if_skid_valid (FF) for MMU PABT handshake
    output logic        pabt_take,        // 1-cycle pulse when Prefetch Abort traps in EX
    output logic [7:0]  pabt_fsr_out,     // IFSR written to cp15_stub when pabt_take == 1

    // Debug & Diagnostics Telemetry (matches arm7tdmi_wrap.sv + pipeline dispatch strobe)
    output logic        cpu_done,
    output logic        cpu_dispatch,
    output logic [31:0] debug_cpu_pc,
    output logic [31:0] debug_cpu_mixed,
    output logic [31:0] debug_cpu_opcode
);

    import gp32_arm9_pkg::*;

    // =========================================================================
    // Helper Functions
    // =========================================================================
    function automatic logic [4:0] calc_pid(
        input logic [3:0] idx,
        input logic [4:0] mode,
        input logic       force_user
    );
        logic [4:0] em;
        em = force_user ? MODE_USR : mode;
        if (idx == 4'd15) begin
            calc_pid = 5'd31;
        end else if (idx < 4'd8) begin
            calc_pid = {1'b0, idx};
        end else if (idx < 4'd13) begin
            calc_pid = (em == MODE_FIQ) ? (5'd15 + {1'b0, idx} - 5'd8) : {1'b0, idx};
        end else begin
            case (em)
                MODE_FIQ: calc_pid = (idx == 4'd13) ? 5'd20 : 5'd21;
                MODE_IRQ: calc_pid = (idx == 4'd13) ? 5'd22 : 5'd23;
                MODE_SVC: calc_pid = (idx == 4'd13) ? 5'd24 : 5'd25;
                MODE_ABT: calc_pid = (idx == 4'd13) ? 5'd26 : 5'd27;
                MODE_UND: calc_pid = (idx == 4'd13) ? 5'd28 : 5'd29;
                default:  calc_pid = {1'b0, idx};
            endcase
        end
    endfunction

    function automatic logic [4:0] popcount16(input logic [15:0] v);
        popcount16 = {4'd0, v[0]}  + {4'd0, v[1]}  + {4'd0, v[2]}  + {4'd0, v[3]}
                   + {4'd0, v[4]}  + {4'd0, v[5]}  + {4'd0, v[6]}  + {4'd0, v[7]}
                   + {4'd0, v[8]}  + {4'd0, v[9]}  + {4'd0, v[10]} + {4'd0, v[11]}
                   + {4'd0, v[12]} + {4'd0, v[13]} + {4'd0, v[14]} + {4'd0, v[15]};
    endfunction

    function automatic logic [3:0] lowest_set16(input logic [15:0] v);
        lowest_set16 = 4'd0;
        if      (v[0])  lowest_set16 = 4'd0;
        else if (v[1])  lowest_set16 = 4'd1;
        else if (v[2])  lowest_set16 = 4'd2;
        else if (v[3])  lowest_set16 = 4'd3;
        else if (v[4])  lowest_set16 = 4'd4;
        else if (v[5])  lowest_set16 = 4'd5;
        else if (v[6])  lowest_set16 = 4'd6;
        else if (v[7])  lowest_set16 = 4'd7;
        else if (v[8])  lowest_set16 = 4'd8;
        else if (v[9])  lowest_set16 = 4'd9;
        else if (v[10]) lowest_set16 = 4'd10;
        else if (v[11]) lowest_set16 = 4'd11;
        else if (v[12]) lowest_set16 = 4'd12;
        else if (v[13]) lowest_set16 = 4'd13;
        else if (v[14]) lowest_set16 = 4'd14;
        else if (v[15]) lowest_set16 = 4'd15;
    endfunction

    // Extract & rotate/sign-extend loaded data in WB per ARMv4T spec
    function automatic logic [31:0] format_load_data(
        input logic [31:0] raw32,
        input logic [1:0]  sz,
        input logic        is_signed,
        input logic [1:0]  alo
    );
        logic [7:0]  b8;
        logic [15:0] h16;
        format_load_data = raw32;
        b8  = 8'd0;
        h16 = 16'd0;
        case (alo)
            2'b00: b8 = raw32[7:0];
            2'b01: b8 = raw32[15:8];
            2'b10: b8 = raw32[23:16];
            2'b11: b8 = raw32[31:24];
        endcase
        h16 = alo[1] ? raw32[31:16] : raw32[15:0];

        case (sz)
            MEM_BYTE: begin
                format_load_data = is_signed ? {{24{b8[7]}}, b8} : {24'd0, b8};
            end
            MEM_HALF: begin
                if (is_signed) begin
                    // ARMv4T unaligned LDRSH (alo[0]==1) sign-extends the addressed byte
                    format_load_data = alo[0] ? {{24{b8[7]}}, b8} : {{16{h16[15]}}, h16};
                end else begin
                    // ARMv4T unaligned LDRH (alo[0]==1) rotates halfword right by 8 into 32-bit result
                    format_load_data = alo[0] ? {h16[7:0], 16'd0, h16[15:8]} : {16'd0, h16};
                end
            end
            default: begin
                // ARMv4T 32-bit LDR right-rotates by alo * 8
                case (alo)
                    2'b00: format_load_data = raw32;
                    2'b01: format_load_data = {raw32[7:0],  raw32[31:8]};
                    2'b10: format_load_data = {raw32[15:0], raw32[31:16]};
                    2'b11: format_load_data = {raw32[23:0], raw32[31:24]};
                endcase
            end
        endcase
    endfunction

    // =========================================================================
    // Architectural State (CPSR + Pipeline Stage Registers)
    // =========================================================================
    logic [31:0] cpsr; // [31:28]=NZCV, [7]=I, [6]=F, [5]=T, [4:0]=mode

    // IF stage state + 1-entry prefetch skid buffer (decouples i_addr M10K port from ID stalls!)
    logic [31:0] if_pc;
    logic        if_thumb;
    logic        if_fetched; // 1 = i_rdata corresponds to if_pc (M10K already read it)
    logic        if_skid_valid;
    logic [31:0] if_skid_pc;
    logic        if_skid_thumb;
    logic [31:0] if_skid_word;
    logic        if_skid_pabt;
    logic [7:0]  if_skid_pabt_fsr;

    // IF/ID pipeline register (Thumb-16 already expanded in IF -> cuts 5 ns from ID critical path!)
    logic        if_id_valid;
    logic [31:0] if_id_pc;
    logic        if_id_thumb;
    logic [31:0] if_id_instr;        // Canonical 32-bit ARM instruction (or BL offset for Thumb BL)
    logic [31:0] if_id_raw_op;       // Raw opcode for debug HUD / diff trace
    logic        if_id_th_pc_align4;
    logic        if_id_th_bl_prefix;
    logic        if_id_th_bl_suffix;
    logic        if_id_th_is_undef;
    logic [3:0]  if_id_ldm_first;    // Precomputed lowest_set16(arm_instr[15:0]) in IF -> cuts 4 ns off ID!
    logic        if_id_pabt;
    logic [7:0]  if_id_pabt_fsr;

    // ID multi-cycle micro-op sequencer state (LDM, STM, SWP, UMLAL/SMLAL)
    logic        uop_active;
    logic [1:0]  uop_kind;     // 0=LDM/STM, 1=SWP, 2=MUL64_ACC
    logic [15:0] uop_rlist;
    logic [3:0]  uop_cur_reg;  // Precomputed lowest_set16(uop_rlist) -> 0 ns mux in ID!
    logic [31:0] uop_cur_off;
    logic [31:0] uop_wb_off;
    logic        uop_is_load;
    logic        uop_do_wb;
    logic        uop_user_bank;
    logic        uop_spsr_pc;
    logic        uop_swp_byte;
    logic [3:0]  uop_rn;
    logic [3:0]  uop_rd;
    logic [3:0]  uop_rm;
    logic [3:0]  uop_cond;

    // ID/EX pipeline register
    logic        id_ex_valid;
    logic [31:0] id_ex_pc;
    logic        id_ex_thumb;
    logic [31:0] id_ex_raw_op;
    insn_cls_t   id_ex_cls;
    logic [3:0]  id_ex_cond;
    alu_op_t     id_ex_alu_op;
    logic        id_ex_set_flags;
    logic        id_ex_spsr_restore;
    logic        id_ex_use_imm;
    logic [31:0] id_ex_imm32;
    logic        id_ex_imm_rot_zero;
    logic [1:0]  id_ex_sh_type;
    logic        id_ex_sh_by_reg;
    logic [4:0]  id_ex_sh_amt;

    logic [31:0] id_ex_rn_val;
    logic [31:0] id_ex_rm_val;
    logic [31:0] id_ex_rs_val;
    logic [4:0]  id_ex_rn_pid;
    logic [4:0]  id_ex_rm_pid;
    logic [4:0]  id_ex_rs_pid;
    logic        id_ex_rn_is_pc;
    logic        id_ex_rm_is_pc;
    logic        id_ex_rs_is_pc;
    logic        id_ex_use_uop_base; // Use uop_base_r captured on uop 0 (LDM/STM/SWP)
    logic        id_ex_use_uop_aux;  // Use uop_aux_r captured on uop 0 (SWP Rm)

    logic        id_ex_rd_we;
    logic [3:0]  id_ex_rd_idx;
    logic [4:0]  id_ex_rd_pid;
    logic        id_ex_rd_user;
    logic        id_ex_wb_base_en;
    logic [3:0]  id_ex_wb_base_idx;
    logic [4:0]  id_ex_wb_base_pid;
    logic [31:0] id_ex_wb_base_off; // For LDM/STM final base writeback
    logic        id_ex_use_wb_off;

    logic [1:0]  id_ex_mem_size;
    logic        id_ex_mem_signed;
    logic        id_ex_mem_pre;
    logic        id_ex_mem_up;

    logic        id_ex_mul_long;
    logic        id_ex_mul_signed;
    logic        id_ex_mul_accum;
    logic [3:0]  id_ex_mul_rdhi_idx;
    logic [4:0]  id_ex_mul_rdhi_pid;

    // Captured in EX on micro-op 0 (fully forwarded) for continuation micro-ops
    logic [31:0] uop_base_r;        // Original Rn for LDM/STM/SWP
    logic [31:0] uop_aux_r;         // Original Rm for SWP, or RdHi for UMLAL/SMLAL

    logic        id_ex_psr_spsr;
    logic [3:0]  id_ex_psr_mask;
    logic        id_ex_br_link;
    logic        id_ex_th_bl_pre;

    logic        id_ex_cp15_wr;
    logic [3:0]  id_ex_cp15_crn;
    logic [3:0]  id_ex_cp15_crm;
    logic [2:0]  id_ex_cp15_op1;
    logic [2:0]  id_ex_cp15_op2;

    logic        id_ex_uop_first;
    logic        id_ex_uop_last;
    logic        id_ex_loads_pc;
    logic [7:0]  id_ex_pabt_fsr;

    // EX/MEM pipeline register
    logic        ex_mem_valid;
    logic [31:0] ex_mem_pc;
    logic [31:0] ex_mem_raw_op;
    logic [4:0]  ex_mem_mode;
    logic        ex_mem_mem_req;
    logic        ex_mem_mem_we;
    logic [1:0]  ex_mem_mem_size;
    logic        ex_mem_mem_signed;
    logic [31:0] ex_mem_mem_addr;
    logic [31:0] ex_mem_mem_wdata;
    logic        ex_mem_rd_we;
    logic [3:0]  ex_mem_rd_idx;
    logic [4:0]  ex_mem_rd_pid;
    logic        ex_mem_rd_user;
    logic [31:0] ex_mem_rd_val;
    logic        ex_mem_w1_en;
    logic [3:0]  ex_mem_w1_idx;
    logic [4:0]  ex_mem_w1_pid;
    logic [31:0] ex_mem_w1_val;
    logic        ex_mem_loads_pc;
    logic        ex_mem_spsr_restore;
    logic        ex_mem_uop_last;
    logic        ex_mem_is_swi;
    logic        ex_mem_is_und;

    // MEM/WB pipeline register
    logic        mem_wb_valid;
    logic [31:0] mem_wb_pc;
    logic [31:0] mem_wb_raw_op;
    logic [4:0]  mem_wb_mode;
    logic        mem_wb_mem_req;
    logic        mem_wb_mem_we;
    logic [1:0]  mem_wb_mem_size;
    logic        mem_wb_mem_signed;
    logic [1:0]  mem_wb_addr_lo;
    logic        mem_wb_rd_we;
    logic [3:0]  mem_wb_rd_idx;
    logic [4:0]  mem_wb_rd_pid;
    logic        mem_wb_rd_user;
    logic [31:0] mem_wb_rd_val;
    logic        mem_wb_w1_en;
    logic [3:0]  mem_wb_w1_idx;
    logic [4:0]  mem_wb_w1_pid;
    logic [31:0] mem_wb_w1_val;
    logic        mem_wb_loads_pc;
    logic        mem_wb_spsr_restore;
    logic        mem_wb_uop_last;
    logic        mem_wb_is_swi;
    logic        mem_wb_is_und;

    // =========================================================================
    // Pipeline Control & Stall / Flush Wires
    // =========================================================================
    (* maxfan = 48 *) logic stall_wb; // WB waiting on D-Cache miss / MMIO (replicated for 80 MHz routing)
    logic        mul_busy;          // EX waiting 2 cycles on gp32_arm9_mul
    logic        mul_started;
    logic        mul_done;
    logic [31:0] mul_res_lo, mul_res_hi;
    logic        mul_flag_n, mul_flag_z;

    logic        ex_needs_shift;    // 1 = EX instruction requires non-zero barrel shift
    logic        sh_done;           // 1 = sh_out_r/sh_carry_r latched on previous cycle
    logic        sh_busy;           // 1 = EX stalling 1 cycle to register barrel shifter output
    logic [31:0] sh_out_r;
    logic        sh_carry_r;
    logic        ex_stall;          // mul_busy || sh_busy

    logic        load_use_hazard;   // ID source depends on LDR in EX or MEM
    logic        pc_load_wait;      // LDR pc / POP {pc} in EX, MEM, or WB
    logic        ex_flush;          // Branch / MSR-mode / SWI / UND / BX / MOV pc in EX
    logic [31:0] ex_flush_pc;
    logic        ex_flush_thumb;
    logic        ex_uop_abort;      // Conditional LDM/STM/SWP failed cond on uop 0
    logic        wb_branch_en;      // LDR pc / LDM {pc} completed in WB
    logic [31:0] wb_branch_pc;
    logic        wb_branch_thumb;
    logic        wb_dabt;           // Precise Data Abort in WB (base-restored)
    logic        wb_flush;          // wb_branch_en || wb_dabt
    logic        wfi_halted;        // Halted by MCR p15,0,Rd,c7,c0,4 until cpu_irq || cpu_fiq
    logic [31:0] vec_base;

    logic        irq_take;          // Precise IRQ/FIQ taken at ID boundary
    logic        fiq_take;

    assign vec_base          = cp15_high_vec ? 32'hFFFF_0000 : 32'h0000_0000;
    assign cpu_is_priv       = (cpsr[4:0] != MODE_USR);
    assign if_fetched_out    = if_fetched;
    assign if_pc_out         = {if_pc[31:2], 2'b00};
    assign if_skid_valid_out = if_skid_valid;

    // =========================================================================
    // Register File Instance
    // =========================================================================
    logic [3:0]  rf_ra_idx, rf_rb_idx, rf_rc_idx;
    logic        rf_ra_user, rf_rb_user, rf_rc_user;
    logic [31:0] rf_ra_data, rf_rb_data, rf_rc_data;
    logic [31:0] rf_spsr_rdata;

    logic        wb_w0_en;
    logic [3:0]  wb_w0_idx;
    logic [4:0]  wb_w0_mode;
    logic        wb_w0_user;
    logic [31:0] wb_w0_data;

    logic        wb_w1_en;
    logic [3:0]  wb_w1_idx;
    logic [4:0]  wb_w1_mode;
    logic [31:0] wb_w1_data;

    logic        spsr_we_comb;
    logic [4:0]  spsr_wmode_comb;
    logic [31:0] spsr_wdata_comb;
    logic        spsr_we_eff;
    logic [4:0]  spsr_wmode_eff;
    logic [31:0] spsr_wdata_eff;

    assign spsr_we_eff    = wb_dabt ? 1'b1     : spsr_we_comb;
    assign spsr_wmode_eff = wb_dabt ? MODE_ABT : spsr_wmode_comb;
    assign spsr_wdata_eff = wb_dabt ? cpsr     : spsr_wdata_comb;

    gp32_arm9_regfile u_regfile (
        .clk_sys           (clk_sys),
        .rst_cpu           (rst_cpu),
        .boot_vec_override (boot_vec_override),
        .cur_mode          (cpsr[4:0]),
        .cpsr_in    (cpsr),
        .ra_idx     (rf_ra_idx),
        .ra_user    (rf_ra_user),
        .ra_data    (rf_ra_data),
        .rb_idx     (rf_rb_idx),
        .rb_user    (rf_rb_user),
        .rb_data    (rf_rb_data),
        .rc_idx     (rf_rc_idx),
        .rc_user    (rf_rc_user),
        .rc_data    (rf_rc_data),
        .spsr_rdata (rf_spsr_rdata),
        .w0_en      (wb_w0_en),
        .w0_idx     (wb_w0_idx),
        .w0_mode    (wb_w0_mode),
        .w0_user    (wb_w0_user),
        .w0_data    (wb_w0_data),
        .w1_en      (wb_w1_en),
        .w1_idx     (wb_w1_idx),
        .w1_mode    (wb_w1_mode),
        .w1_user    (1'b0),
        .w1_data    (wb_w1_data),
        .spsr_we    (spsr_we_eff),
        .spsr_wmode (spsr_wmode_eff),
        .spsr_wdata (spsr_wdata_eff)
    );

    // =========================================================================
    // Thumb-16 -> ARM-32 Expander Instance (in IF stage -> zero delay in ID!)
    // =========================================================================
    logic [31:0] if_src_word;
    logic [31:0] if_src_pc;
    logic        if_src_thumb;
    logic        if_src_pabt;
    logic [7:0]  if_src_pabt_fsr;
    logic [15:0] if_th_half;
    logic [31:0] if_th_arm;
    logic        if_th_pc_align4;
    logic        if_th_bl_prefix;
    logic        if_th_bl_suffix;
    logic        if_th_is_undef;

    assign if_src_word     = if_skid_valid ? if_skid_word     : i_rdata;
    assign if_src_pc       = if_skid_valid ? if_skid_pc       : if_pc;
    assign if_src_thumb    = if_skid_valid ? if_skid_thumb    : if_thumb;
    assign if_src_pabt     = if_skid_valid ? if_skid_pabt     : i_abort;
    assign if_src_pabt_fsr = if_skid_valid ? if_skid_pabt_fsr : i_abort_fsr;
    assign if_th_half   = if_src_pc[1]  ? if_src_word[31:16] : if_src_word[15:0];

    gp32_arm9_thumb u_thumb_exp (
        .th_instr     (if_th_half),
        .arm_instr    (if_th_arm),
        .th_pc_align4 (if_th_pc_align4),
        .th_bl_prefix (if_th_bl_prefix),
        .th_bl_suffix (if_th_bl_suffix),
        .th_is_undef  (if_th_is_undef)
    );

    // =========================================================================
    // ID Stage Combinational Decode & Micro-Op Generator
    // =========================================================================
    logic [31:0] dec_instr;
    insn_cls_t   dec_cls;
    logic [3:0]  dec_cond;
    alu_op_t     dec_alu_op;
    logic        dec_set_flags;
    logic        dec_spsr_restore;
    logic        dec_use_imm;
    logic [31:0] dec_imm32;
    logic        dec_imm_rot_zero;
    logic [1:0]  dec_sh_type;
    logic        dec_sh_by_reg;
    logic [4:0]  dec_sh_amt;

    logic [3:0]  dec_rn, dec_rm, dec_rs, dec_rd;
    logic        dec_rn_used, dec_rm_used, dec_rs_used;
    logic        dec_rd_we, dec_rd_user;
    logic        dec_wb_base_en;
    logic [31:0] dec_wb_base_off;
    logic        dec_use_wb_off;
    logic [1:0]  dec_mem_size;
    logic        dec_mem_signed, dec_mem_pre, dec_mem_up;

    logic        dec_mul_long, dec_mul_signed, dec_mul_accum;
    logic [3:0]  dec_mul_rdhi;
    logic        dec_psr_spsr;
    logic [3:0]  dec_psr_mask;
    logic        dec_br_link;
    logic        dec_th_bl_pre;
    logic        dec_cp15_wr;
    logic [3:0]  dec_cp15_crn, dec_cp15_crm;
    logic [2:0]  dec_cp15_op1, dec_cp15_op2;
    logic        dec_use_uop_base;
    logic        dec_use_uop_aux;
    logic        dec_loads_pc;

    logic        dec_starts_uop;
    logic [1:0]  dec_uop_kind;
    logic [15:0] dec_uop_rlist_next;
    logic [31:0] dec_uop_off_next;
    logic [31:0] dec_uop_wb_off;
    logic        dec_uop_first;
    logic        dec_uop_last;

    logic [31:0] id_pc_plus_val;
    logic [31:0] id_pc_str_val;
    logic [31:0] rot_imm32;
    logic [4:0]  rot_amt5;
    logic [4:0]  ldm_cnt5;
    logic [15:0] ldm_rlist_eff;
    logic [3:0]  ldm_cur_reg;
    logic [15:0] ldm_rem_after;
    logic [31:0] ldm_start_off;
    logic [31:0] ldm_total_bytes;
    logic        ldm_l, ldm_s, ldm_w, ldm_u_bank;

    always_comb begin
        // Defaults (zero latches)
        ldm_start_off      = 32'd0;
        ldm_total_bytes    = 32'd0;
        ldm_l              = 1'b0;
        ldm_s              = 1'b0;
        ldm_w              = 1'b0;
        ldm_u_bank         = 1'b0;
        rf_ra_idx          = 4'd0;
        rf_rb_idx          = 4'd0;
        rf_rc_idx          = 4'd0;
        id_pc_plus_val     = 32'd0;
        id_pc_str_val      = 32'd0;
        dec_instr          = if_id_instr;
        dec_cls            = CLS_NOP;
        dec_cond           = dec_instr[31:28];
        dec_alu_op         = ALU_MOV;
        dec_set_flags      = 1'b0;
        dec_spsr_restore   = 1'b0;
        dec_use_imm        = 1'b0;
        dec_imm32          = 32'd0;
        dec_imm_rot_zero   = 1'b0;
        dec_sh_type        = 2'b00;
        dec_sh_by_reg      = 1'b0;
        dec_sh_amt         = 5'd0;
        dec_rn             = dec_instr[19:16];
        dec_rm             = dec_instr[3:0];
        dec_rs             = dec_instr[11:8];
        dec_rd             = dec_instr[15:12];
        dec_rn_used        = 1'b0;
        dec_rm_used        = 1'b0;
        dec_rs_used        = 1'b0;
        dec_rd_we          = 1'b0;
        dec_rd_user        = 1'b0;
        dec_wb_base_en     = 1'b0;
        dec_wb_base_off    = 32'd0;
        dec_use_wb_off     = 1'b0;
        dec_mem_size       = MEM_WORD;
        dec_mem_signed     = 1'b0;
        dec_mem_pre        = 1'b1;
        dec_mem_up         = 1'b1;
        dec_mul_long       = 1'b0;
        dec_mul_signed     = 1'b0;
        dec_mul_accum      = 1'b0;
        dec_mul_rdhi       = dec_instr[19:16];
        dec_psr_spsr       = 1'b0;
        dec_psr_mask       = 4'd0;
        dec_br_link        = 1'b0;
        dec_th_bl_pre      = 1'b0;
        dec_cp15_wr        = 1'b0;
        dec_cp15_crn       = dec_instr[19:16];
        dec_cp15_crm       = dec_instr[3:0];
        dec_cp15_op1       = dec_instr[23:21];
        dec_cp15_op2       = dec_instr[7:5];
        dec_use_uop_base   = 1'b0;
        dec_use_uop_aux    = 1'b0;
        dec_loads_pc       = 1'b0;

        dec_starts_uop     = 1'b0;
        dec_uop_kind       = 2'd0;
        dec_uop_rlist_next = 16'd0;
        dec_uop_off_next   = 32'd0;
        dec_uop_wb_off     = 32'd0;
        dec_uop_first      = 1'b1;
        dec_uop_last       = 1'b1;

        rf_ra_user         = 1'b0;
        rf_rb_user         = 1'b0;
        rf_rc_user         = 1'b0;

        // Precompute ARM rotated 8-bit immediate
        rot_amt5  = {dec_instr[11:8], 1'b0};
        if (rot_amt5 == 5'd0) begin
            rot_imm32 = {24'd0, dec_instr[7:0]};
        end else begin
            rot_imm32 = ({24'd0, dec_instr[7:0]} >> rot_amt5) | ({24'd0, dec_instr[7:0]} << (5'd0 - rot_amt5));
        end

        ldm_rlist_eff = uop_active ? uop_rlist : dec_instr[15:0];
        ldm_cnt5      = popcount16(dec_instr[15:0]);
        // Registered lowest_set16 removes 16-bit priority encoder from rf_rc_idx -> u_regfile critical path!
        ldm_cur_reg   = uop_active ? uop_cur_reg : if_id_ldm_first;
        ldm_rem_after = ldm_rlist_eff & ~(16'd1 << ldm_cur_reg);

        if (uop_active) begin
            // -----------------------------------------------------------------
            // Active Multi-Cycle Micro-Op Continuation
            // -----------------------------------------------------------------
            dec_uop_first = 1'b0;
            dec_cond      = uop_cond;

            if (uop_kind == 2'd0) begin
                // LDM / STM continuation (uses uop_base_r latched on uop 0 -> safe even when Rn is in LDM reglist!)
                dec_cls          = insn_cls_t'(uop_is_load ? CLS_LDR : CLS_STR);
                dec_rn           = uop_rn;
                dec_rn_used      = 1'b0;
                dec_use_uop_base = 1'b1;
                dec_rd           = ldm_cur_reg;
                dec_rs           = ldm_cur_reg; // Store data read on RC port
                dec_rs_used      = ~uop_is_load;
                rf_rc_user       = (~uop_is_load) && uop_user_bank;
                dec_rd_we        = uop_is_load && (ldm_cur_reg != 4'd15);
                dec_rd_user      = uop_is_load && uop_user_bank;
                dec_loads_pc     = uop_is_load && (ldm_cur_reg == 4'd15);
                dec_spsr_restore = uop_is_load && (ldm_cur_reg == 4'd15) && uop_spsr_pc;
                dec_use_imm      = 1'b1;
                dec_imm32        = uop_cur_off;
                dec_mem_size     = MEM_WORD;
                dec_mem_pre      = 1'b1;
                dec_mem_up       = 1'b1;
                dec_uop_rlist_next = ldm_rem_after;
                dec_uop_off_next   = uop_cur_off + 32'd4;
                dec_uop_last       = (ldm_rem_after == 16'd0);
                if (dec_uop_last && uop_do_wb) begin
                    dec_wb_base_en  = 1'b1;
                    dec_wb_base_off = uop_wb_off;
                    dec_use_wb_off  = 1'b1;
                end
            end else if (uop_kind == 2'd1) begin
                // SWP / SWPB micro-op 1: Store original Rm (uop_aux_r) to original [Rn] (uop_base_r)
                dec_cls          = CLS_STR;
                dec_rn           = uop_rn;
                dec_rn_used      = 1'b0;
                dec_rs_used      = 1'b0;
                dec_use_uop_base = 1'b1;
                dec_use_uop_aux  = 1'b1;
                dec_use_imm      = 1'b1;
                dec_imm32        = 32'd0;
                dec_mem_size     = uop_swp_byte ? MEM_BYTE : MEM_WORD;
                dec_mem_pre      = 1'b1;
                dec_mem_up       = 1'b1;
                dec_uop_last     = 1'b1;
            end else begin
                // UMLAL / SMLAL micro-op 1: execute 64-bit multiply-accumulate (RdHi already in uop_aux_r)
                dec_cls        = CLS_MUL;
                dec_cond       = dec_instr[31:28];
                dec_mul_long   = 1'b1;
                dec_mul_signed = dec_instr[22];
                dec_mul_accum  = 1'b1;
                dec_set_flags  = dec_instr[20];
                dec_rm         = dec_instr[3:0];
                dec_rs         = dec_instr[11:8];
                dec_rn         = dec_instr[15:12]; // RdLo on RA
                dec_rd         = dec_instr[15:12]; // Writeback RdLo on W0
                dec_mul_rdhi   = dec_instr[19:16]; // Writeback RdHi on W1
                dec_rm_used    = 1'b1;
                dec_rs_used    = 1'b1;
                dec_rn_used    = 1'b1;
                dec_rd_we      = 1'b1;
                dec_uop_last   = 1'b1;
            end
        end else if (if_id_pabt) begin
            dec_cls  = CLS_PABT;
            dec_cond = 4'hE;
        end else if (if_id_thumb && if_id_th_is_undef) begin
            dec_cls  = CLS_UND;
            dec_cond = 4'hE;
        end else if (if_id_thumb && if_id_th_bl_prefix) begin
            // Thumb BL H=0: LR = (PC+4) + (sext(imm11) << 12)
            dec_cls       = CLS_ALU;
            dec_cond      = 4'hE;
            dec_alu_op    = ALU_ADD;
            dec_rn        = 4'd15;
            dec_rn_used   = 1'b1;
            dec_rd        = 4'd14;
            dec_rd_we     = 1'b1;
            dec_use_imm   = 1'b1;
            dec_imm32     = if_id_instr;
            dec_th_bl_pre = 1'b1;
        end else if (if_id_thumb && if_id_th_bl_suffix) begin
            // Thumb BL H=1: target = LR + (imm11 << 1), LR = (PC+2) | 1
            dec_cls     = CLS_TBLH;
            dec_cond    = 4'hE;
            dec_rn      = 4'd14;
            dec_rn_used = 1'b1;
            dec_rd      = 4'd14;
            dec_rd_we   = 1'b1;
            dec_use_imm = 1'b1;
            dec_imm32   = if_id_instr;
        end else begin
            // -----------------------------------------------------------------
            // Canonical 32-bit ARMv4T Decode
            // -----------------------------------------------------------------
            case (dec_instr[27:25])
                3'b000: begin
                    if (dec_instr[27:4] == 24'h12FFF1) begin
                        // BX Rm
                        dec_cls     = CLS_BX;
                        dec_rm      = dec_instr[3:0];
                        dec_rm_used = 1'b1;
                    end else if ((dec_instr[7:4] == 4'b1001) && (dec_instr[24] == 1'b0)) begin
                        // Multiply / Multiply Long
                        dec_mul_long   = dec_instr[23];
                        dec_mul_signed = dec_instr[22];
                        dec_mul_accum  = dec_instr[21];
                        dec_set_flags  = dec_instr[20];
                        if (dec_instr[23] && dec_instr[21]) begin
                            // UMLAL / SMLAL: step 0 captures forwarded RdHi into uop_aux_r in EX
                            dec_cls        = CLS_MUL_HI;
                            dec_rn         = dec_instr[19:16]; // Read RdHi on RA
                            dec_rn_used    = 1'b1;
                            dec_starts_uop = 1'b1;
                            dec_uop_kind   = 2'd2;
                            dec_uop_last   = 1'b0;
                        end else begin
                            dec_cls      = CLS_MUL;
                            dec_rm       = dec_instr[3:0];
                            dec_rs       = dec_instr[11:8];
                            dec_rn       = dec_instr[15:12]; // Rn (MLA) / RdLo
                            dec_rd       = dec_instr[23] ? dec_instr[15:12] : dec_instr[19:16];
                            dec_mul_rdhi = dec_instr[19:16];
                            dec_rm_used  = 1'b1;
                            dec_rs_used  = 1'b1;
                            dec_rn_used  = (~dec_instr[23]) && dec_instr[21]; // MLA reads Rn
                            dec_rd_we    = 1'b1;
                        end
                    end else if ((dec_instr[7:4] == 4'b1001) && (dec_instr[24] == 1'b1) && (dec_instr[23] == 1'b0) && (dec_instr[21:20] == 2'b00)) begin
                        // SWP / SWPB: Micro-op 0 = LDR[B] Rd, [Rn] (also captures forwarded Rn & Rm into uop_base_r/uop_aux_r)
                        dec_cls        = CLS_LDR;
                        dec_rn         = dec_instr[19:16];
                        dec_rn_used    = 1'b1;
                        dec_rs         = dec_instr[3:0];   // Capture original Rm on RC port before Rd load!
                        dec_rs_used    = 1'b1;
                        dec_rd         = dec_instr[15:12];
                        dec_rd_we      = (dec_instr[15:12] != 4'd15);
                        dec_loads_pc   = (dec_instr[15:12] == 4'd15);
                        dec_use_imm    = 1'b1;
                        dec_imm32      = 32'd0;
                        dec_mem_size   = dec_instr[22] ? MEM_BYTE : MEM_WORD;
                        dec_mem_pre    = 1'b1;
                        dec_mem_up     = 1'b1;
                        dec_starts_uop = 1'b1;
                        dec_uop_kind   = 2'd1;
                        dec_uop_last   = 1'b0;
                    end else if (dec_instr[7] && dec_instr[4] && (dec_instr[6:5] != 2'b00)) begin
                        // Halfword / Signed Byte Data Transfer (LDRH/STRH/LDRSB/LDRSH)
                        dec_cls        = insn_cls_t'(dec_instr[20] ? CLS_LDR : CLS_STR);
                        dec_rn         = dec_instr[19:16];
                        dec_rn_used    = 1'b1;
                        dec_rd         = dec_instr[15:12];
                        // Put store data on RS port (rc) for all CLS_STR instructions
                        dec_rs         = dec_instr[15:12];
                        dec_rs_used    = ~dec_instr[20];
                        dec_rm         = dec_instr[3:0];
                        dec_rm_used    = ~dec_instr[22];
                        dec_use_imm    = dec_instr[22];
                        dec_imm32      = {24'd0, dec_instr[11:8], dec_instr[3:0]};
                        dec_mem_pre    = dec_instr[24];
                        dec_mem_up     = dec_instr[23];
                        dec_wb_base_en = (~dec_instr[24]) || dec_instr[21];
                        dec_rd_we      = dec_instr[20] && (dec_instr[15:12] != 4'd15);
                        dec_loads_pc   = dec_instr[20] && (dec_instr[15:12] == 4'd15);
                        dec_mem_size   = (dec_instr[6:5] == 2'b10) ? MEM_BYTE : MEM_HALF;
                        dec_mem_signed = dec_instr[6];
                    end else if ((dec_instr[24:23] == 2'b10) && (dec_instr[20] == 1'b0)) begin
                        // MRS / MSR (register)
                        if (dec_instr[21] == 1'b0) begin
                            // MRS Rd, CPSR/SPSR
                            dec_cls      = CLS_MRS;
                            dec_psr_spsr = dec_instr[22];
                            dec_rd       = dec_instr[15:12];
                            dec_rd_we    = (dec_instr[15:12] != 4'd15);
                        end else begin
                            // MSR CPSR/SPSR_mask, Rm
                            dec_cls      = CLS_MSR;
                            dec_psr_spsr = dec_instr[22];
                            dec_psr_mask = dec_instr[19:16];
                            dec_rm       = dec_instr[3:0];
                            dec_rm_used  = 1'b1;
                            dec_use_imm  = 1'b0;
                        end
                    end else begin
                        // Data Processing (Register / Shifted Register)
                        dec_cls          = CLS_ALU;
                        dec_alu_op       = alu_op_t'(dec_instr[24:21]);
                        dec_set_flags    = dec_instr[20];
                        dec_rn           = dec_instr[19:16];
                        dec_rd           = dec_instr[15:12];
                        dec_rm           = dec_instr[3:0];
                        dec_rs           = dec_instr[11:8];
                        dec_sh_type      = dec_instr[6:5];
                        dec_sh_by_reg    = dec_instr[4];
                        dec_sh_amt       = dec_instr[11:7];
                        dec_rn_used      = (dec_instr[24:21] != 4'hD) && (dec_instr[24:21] != 4'hF);
                        dec_rm_used      = 1'b1;
                        dec_rs_used      = dec_instr[4];
                        dec_rd_we        = (dec_instr[24:23] != 2'b10) && (dec_instr[15:12] != 4'd15);
                        dec_spsr_restore = (dec_instr[24:23] != 2'b10) && (dec_instr[15:12] == 4'd15) && dec_instr[20];
                    end
                end

                3'b001: begin
                    if ((dec_instr[24:23] == 2'b10) && (dec_instr[20] == 1'b0)) begin
                        if (dec_instr[21]) begin
                            // MSR CPSR/SPSR_mask, #imm
                            dec_cls       = CLS_MSR;
                            dec_psr_spsr  = dec_instr[22];
                            dec_psr_mask  = dec_instr[19:16];
                            dec_use_imm   = 1'b1;
                            dec_imm32     = rot_imm32;
                        end else begin
                            dec_cls = CLS_UND;
                        end
                    end else begin
                        // Data Processing (Immediate)
                        dec_cls          = CLS_ALU;
                        dec_alu_op       = alu_op_t'(dec_instr[24:21]);
                        dec_set_flags    = dec_instr[20];
                        dec_rn           = dec_instr[19:16];
                        dec_rd           = dec_instr[15:12];
                        dec_use_imm      = 1'b1;
                        dec_imm32        = rot_imm32;
                        dec_imm_rot_zero = (rot_amt5 == 5'd0);
                        dec_rn_used      = (dec_instr[24:21] != 4'hD) && (dec_instr[24:21] != 4'hF);
                        dec_rd_we        = (dec_instr[24:23] != 2'b10) && (dec_instr[15:12] != 4'd15);
                        dec_spsr_restore = (dec_instr[24:23] != 2'b10) && (dec_instr[15:12] == 4'd15) && dec_instr[20];
                    end
                end

                3'b010, 3'b011: begin
                    if (dec_instr[25] && dec_instr[4]) begin
                        // ARM Undefined instruction space
                        dec_cls = CLS_UND;
                    end else begin
                        // Single Data Transfer (LDR / STR / LDRB / STRB)
                        dec_cls        = insn_cls_t'(dec_instr[20] ? CLS_LDR : CLS_STR);
                        dec_rn         = dec_instr[19:16];
                        dec_rn_used    = 1'b1;
                        dec_rd         = dec_instr[15:12];
                        dec_rs         = dec_instr[15:12]; // Store data on RC port
                        dec_rs_used    = ~dec_instr[20];
                        dec_rm         = dec_instr[3:0];
                        dec_rm_used    = dec_instr[25];
                        dec_use_imm    = ~dec_instr[25];
                        dec_imm32      = {20'd0, dec_instr[11:0]};
                        dec_sh_type    = dec_instr[6:5];
                        dec_sh_amt     = dec_instr[11:7];
                        dec_mem_size   = dec_instr[22] ? MEM_BYTE : MEM_WORD;
                        dec_mem_pre    = dec_instr[24];
                        dec_mem_up     = dec_instr[23];
                        dec_wb_base_en = (~dec_instr[24]) || dec_instr[21];
                        dec_rd_we      = dec_instr[20] && (dec_instr[15:12] != 4'd15);
                        dec_loads_pc   = dec_instr[20] && (dec_instr[15:12] == 4'd15);
                    end
                end

                3'b100: begin
                    // Block Data Transfer (LDM / STM) — Micro-op 0
                    // Keep dec_rn/dec_rs/dec_rd independent of (reglist == 0) to cut 4 LUT levels from ID!
                    ldm_total_bytes = {25'd0, ldm_cnt5, 2'b00};
                    case ({dec_instr[24], dec_instr[23]})
                        2'b01: begin ldm_start_off = 32'd0;                     dec_uop_wb_off = ldm_total_bytes;  end // IA
                        2'b11: begin ldm_start_off = 32'd4;                     dec_uop_wb_off = ldm_total_bytes;  end // IB
                        2'b00: begin ldm_start_off = 32'd4 - ldm_total_bytes;   dec_uop_wb_off = -ldm_total_bytes; end // DA
                        2'b10: begin ldm_start_off = -ldm_total_bytes;          dec_uop_wb_off = -ldm_total_bytes; end // DB
                    endcase

                    ldm_l      = dec_instr[20];
                    ldm_s      = dec_instr[22];
                    ldm_w      = dec_instr[21];
                    ldm_u_bank = ldm_s && !(ldm_l && dec_instr[15]);

                    dec_rn      = dec_instr[19:16];
                    dec_rn_used = 1'b1;
                    dec_rd      = ldm_cur_reg;
                    dec_rs      = ldm_cur_reg; // Store data on RC port (independent of empty reglist!)
                    rf_rc_user  = (~ldm_l) && ldm_u_bank;

                    if (dec_instr[15:0] == 16'd0) begin
                        // Empty reglist edge case: NOP (+ optional base +/- 64 writeback)
                        dec_cls         = CLS_NOP;
                        dec_wb_base_en  = ldm_w;
                        dec_wb_base_off = dec_instr[23] ? 32'd64 : -32'd64;
                        dec_use_wb_off  = 1'b1;
                    end else begin
                        dec_cls          = insn_cls_t'(ldm_l ? CLS_LDR : CLS_STR);
                        dec_rs_used      = ~ldm_l;
                        dec_rd_we        = ldm_l && (ldm_cur_reg != 4'd15);
                        dec_rd_user      = ldm_l && ldm_u_bank;
                        dec_loads_pc     = ldm_l && (ldm_cur_reg == 4'd15);
                        dec_spsr_restore = ldm_l && (ldm_cur_reg == 4'd15) && ldm_s;
                        dec_use_imm      = 1'b1;
                        dec_imm32        = ldm_start_off;
                        dec_mem_size     = MEM_WORD;
                        dec_mem_pre      = 1'b1;
                        dec_mem_up       = 1'b1;

                        dec_uop_rlist_next = ldm_rem_after;
                        dec_uop_off_next   = ldm_start_off + 32'd4;
                        dec_uop_kind       = 2'd0;
                        dec_uop_last       = (ldm_rem_after == 16'd0);
                        dec_starts_uop     = ~dec_uop_last;

                        if (dec_uop_last && ldm_w && !(ldm_l && ldm_rlist_eff[dec_instr[19:16]])) begin
                            dec_wb_base_en  = 1'b1;
                            dec_wb_base_off = dec_uop_wb_off;
                            dec_use_wb_off  = 1'b1;
                        end
                    end
                end

                3'b101: begin
                    // Branch / Branch with Link (B / BL)
                    dec_cls     = CLS_BRANCH;
                    dec_br_link = dec_instr[24];
                    dec_use_imm = 1'b1;
                    if (if_id_thumb) begin
                        dec_imm32 = {{7{dec_instr[23]}}, dec_instr[23:0], 1'b0};
                    end else begin
                        dec_imm32 = {{6{dec_instr[23]}}, dec_instr[23:0], 2'b00};
                    end
                    dec_rd      = 4'd14;
                    dec_rd_we   = dec_instr[24];
                end

                3'b110: begin
                    // LDC / STC -> Undefined on ARM920T GP32 (no external LDC/STC coprocessor)
                    dec_cls = CLS_UND;
                end

                3'b111: begin
                    if (dec_instr[24]) begin
                        // SWI
                        dec_cls = CLS_SWI;
                    end else if (dec_instr[4] && (dec_instr[11:8] == 4'd15)) begin
                        // MCR / MRC p15
                        dec_cls      = CLS_CP15;
                        dec_cp15_wr  = ~dec_instr[20];
                        dec_cp15_crn = dec_instr[19:16];
                        dec_cp15_crm = dec_instr[3:0];
                        dec_cp15_op1 = dec_instr[23:21];
                        dec_cp15_op2 = dec_instr[7:5];
                        dec_rd       = dec_instr[15:12];
                        dec_rs       = dec_instr[15:12]; // MCR reads Rd on RC port
                        dec_rs_used  = ~dec_instr[20];
                        dec_rd_we    = dec_instr[20] && (dec_instr[15:12] != 4'd15);
                    end else begin
                        // Non-p15 coprocessor or CDP -> Undefined trap (0x0000_0004)
                        dec_cls = CLS_UND;
                    end
                end
            endcase
        end

        // Drive Register File read port indices
        rf_ra_idx = dec_rn;
        rf_rb_idx = dec_rm;
        rf_rc_idx = dec_rs;

        // Compute architectural PC value visible when reading R15 in this instruction
        // ARM: PC + 8 (PC + 12 for reg-controlled shift); Thumb: PC + 4 (aligned down for Format 6/12)
        if (if_id_thumb) begin
            id_pc_plus_val = if_id_th_pc_align4 ? {(if_id_pc[31:2] + 30'd1), 2'b00} : (if_id_pc + 32'd4);
            id_pc_str_val  = if_id_pc + 32'd4;
        end else begin
            id_pc_plus_val = dec_sh_by_reg ? (if_id_pc + 32'd12) : (if_id_pc + 32'd8);
            id_pc_str_val  = if_id_pc + 32'd12; // ARM7TDMI/GBA match for STR pc (diff-verified)
        end
    end

    // Physical IDs of ID stage sources & destinations
    logic [4:0] dec_rn_pid, dec_rm_pid, dec_rs_pid, dec_rd_pid, dec_wb_base_pid, dec_mul_rdhi_pid;
    always_comb begin
        dec_rn_pid       = calc_pid(dec_rn,       cpsr[4:0], rf_ra_user);
        dec_rm_pid       = calc_pid(dec_rm,       cpsr[4:0], rf_rb_user);
        dec_rs_pid       = calc_pid(dec_rs,       cpsr[4:0], rf_rc_user);
        dec_rd_pid       = calc_pid(dec_rd,       cpsr[4:0], dec_rd_user);
        dec_wb_base_pid  = calc_pid(dec_rn,       cpsr[4:0], 1'b0);
        dec_mul_rdhi_pid = calc_pid(dec_mul_rdhi, cpsr[4:0], 1'b0);
    end

    // =========================================================================
    // Hazard Detection (Fast 4-bit Arch Reg Compare — removes calc_pid from critical path!)
    // =========================================================================
    always_comb begin
        load_use_hazard = 1'b0;

        // Check if EX holds a LDR whose target matches any source needed by ID
        if (id_ex_valid && (id_ex_cls == CLS_LDR) && id_ex_rd_we) begin
            if ((dec_rn_used && (dec_rn == id_ex_rd_idx)) ||
                (dec_rm_used && (dec_rm == id_ex_rd_idx)) ||
                (dec_rs_used && (dec_rs == id_ex_rd_idx))) begin
                load_use_hazard = 1'b1;
            end
        end

        // Check if MEM holds a LDR whose target matches any source needed by ID
        if (ex_mem_valid && ex_mem_mem_req && !ex_mem_mem_we && ex_mem_rd_we) begin
            if ((dec_rn_used && (dec_rn == ex_mem_rd_idx)) ||
                (dec_rm_used && (dec_rm == ex_mem_rd_idx)) ||
                (dec_rs_used && (dec_rs == ex_mem_rd_idx))) begin
                load_use_hazard = 1'b1;
            end
        end

        // Stall ID whenever an in-flight load to R15 (LDR pc / POP {pc}) is still resolving
        pc_load_wait = (id_ex_valid  && id_ex_loads_pc)
                    || (ex_mem_valid && ex_mem_loads_pc)
                    || (mem_wb_valid && mem_wb_loads_pc);
    end

    // =========================================================================
    // EX Stage: Forwarding, Condition Check, Barrel Shifter + ALU, DSP Mul, CP15
    // =========================================================================
    logic [31:0] wb_load_fmt;
    logic [31:0] wb_final_w0_val;

    always_comb begin
        wb_load_fmt     = format_load_data(d_rdata, mem_wb_mem_size, mem_wb_mem_signed, mem_wb_addr_lo);
        wb_final_w0_val = (mem_wb_mem_req && !mem_wb_mem_we) ? wb_load_fmt : mem_wb_rd_val;
    end

    logic [31:0] ex_rn_fwd, ex_rm_fwd, ex_rs_fwd;
    logic [31:0] ex_base_val, ex_store_val;
    always_comb begin
        // Forward Rn (newest producer wins: EX/MEM > MEM/WB > ID/EX)
        // Note: load_use_hazard guarantees a LDR in WB is never needed by EX (always read via regfile WB bypass in ID),
        // keeping M10K d_rdata completely off the EX ALU critical path!
        ex_rn_fwd = id_ex_rn_val;
        if (!id_ex_rn_is_pc) begin
            if (mem_wb_valid && mem_wb_w1_en && (mem_wb_w1_pid == id_ex_rn_pid)) ex_rn_fwd = mem_wb_w1_val;
            if (mem_wb_valid && mem_wb_rd_we && !(mem_wb_mem_req && !mem_wb_mem_we) && (mem_wb_rd_pid == id_ex_rn_pid)) ex_rn_fwd = mem_wb_rd_val;
            if (ex_mem_valid && ex_mem_w1_en && (ex_mem_w1_pid == id_ex_rn_pid)) ex_rn_fwd = ex_mem_w1_val;
            if (ex_mem_valid && ex_mem_rd_we && !(ex_mem_mem_req && !ex_mem_mem_we) && (ex_mem_rd_pid == id_ex_rn_pid)) ex_rn_fwd = ex_mem_rd_val;
        end

        // Forward Rm
        ex_rm_fwd = id_ex_rm_val;
        if (!id_ex_rm_is_pc) begin
            if (mem_wb_valid && mem_wb_w1_en && (mem_wb_w1_pid == id_ex_rm_pid)) ex_rm_fwd = mem_wb_w1_val;
            if (mem_wb_valid && mem_wb_rd_we && !(mem_wb_mem_req && !mem_wb_mem_we) && (mem_wb_rd_pid == id_ex_rm_pid)) ex_rm_fwd = mem_wb_rd_val;
            if (ex_mem_valid && ex_mem_w1_en && (ex_mem_w1_pid == id_ex_rm_pid)) ex_rm_fwd = ex_mem_w1_val;
            if (ex_mem_valid && ex_mem_rd_we && !(ex_mem_mem_req && !ex_mem_mem_we) && (ex_mem_rd_pid == id_ex_rm_pid)) ex_rm_fwd = ex_mem_rd_val;
        end

        // Forward Rs / Store Rd
        ex_rs_fwd = id_ex_rs_val;
        if (!id_ex_rs_is_pc) begin
            if (mem_wb_valid && mem_wb_w1_en && (mem_wb_w1_pid == id_ex_rs_pid)) ex_rs_fwd = mem_wb_w1_val;
            if (mem_wb_valid && mem_wb_rd_we && !(mem_wb_mem_req && !mem_wb_mem_we) && (mem_wb_rd_pid == id_ex_rs_pid)) ex_rs_fwd = mem_wb_rd_val;
            if (ex_mem_valid && ex_mem_w1_en && (ex_mem_w1_pid == id_ex_rs_pid)) ex_rs_fwd = ex_mem_w1_val;
            if (ex_mem_valid && ex_mem_rd_we && !(ex_mem_mem_req && !ex_mem_mem_we) && (ex_mem_rd_pid == id_ex_rs_pid)) ex_rs_fwd = ex_mem_rd_val;
        end

        ex_base_val  = id_ex_use_uop_base ? uop_base_r : ex_rn_fwd;
        ex_store_val = id_ex_use_uop_aux  ? uop_aux_r  : ex_rs_fwd;
    end

    logic        ex_cond_pass;
    logic [31:0] alu_res_comb, alu_sh_out;
    logic        alu_sh_carry;
    logic [3:0]  alu_nzcv_comb;
    logic        ex_alu_op_is_mem;
    alu_op_t     ex_eff_alu_op;
    logic [31:0] alu_op_b_sel;
    logic        alu_op_b_carry_sel;

    always_comb begin
        ex_cond_pass     = eval_cond(id_ex_cond, cpsr[31:28]);
        ex_alu_op_is_mem = (id_ex_cls == CLS_LDR) || (id_ex_cls == CLS_STR);
        if (ex_alu_op_is_mem) begin
            ex_eff_alu_op = alu_op_t'(id_ex_mem_up ? ALU_ADD : ALU_SUB);
        end else if ((id_ex_cls == CLS_BRANCH) || (id_ex_cls == CLS_TBLH)) begin
            ex_eff_alu_op = ALU_ADD;
        end else begin
            ex_eff_alu_op = id_ex_alu_op;
        end

        // Decouple barrel shifter from ALU for 100+ MHz Cyclone V timing:
        // Unshifted / immediate ops (85%+) bypass shifter in 1 cycle; non-zero shifts register sh_out_r in 1 cycle!
        ex_needs_shift = id_ex_valid && ex_cond_pass
                      && ((id_ex_cls == CLS_ALU) || (id_ex_cls == CLS_LDR) || (id_ex_cls == CLS_STR))
                      && !id_ex_use_imm
                      && (id_ex_sh_by_reg || (id_ex_sh_amt != 5'd0) || (id_ex_sh_type != 2'b00));
        sh_busy        = ex_needs_shift && !sh_done;

        if (sh_done) begin
            alu_op_b_sel       = sh_out_r;
            alu_op_b_carry_sel = sh_carry_r;
        end else if (id_ex_use_imm) begin
            alu_op_b_sel       = id_ex_imm32;
            alu_op_b_carry_sel = id_ex_imm_rot_zero ? cpsr[29] : id_ex_imm32[31];
        end else begin
            alu_op_b_sel       = ex_rm_fwd;
            alu_op_b_carry_sel = cpsr[29];
        end
    end

    gp32_arm9_alu u_alu (
        .sh_in        (ex_rm_fwd),
        .sh_type      (id_ex_sh_type),
        .sh_by_reg    (id_ex_sh_by_reg),
        .sh_amt_imm   (id_ex_sh_amt),
        .sh_amt_reg   (ex_rs_fwd[7:0]),
        .sh_c_in      (cpsr[29]),
        .sh_out       (alu_sh_out),
        .sh_carry_out (alu_sh_carry),

        .op_a         ((id_ex_cls == CLS_BRANCH) ? (id_ex_pc + (id_ex_thumb ? 32'd4 : 32'd8)) : ex_base_val),
        .op_b         (alu_op_b_sel),
        .op_b_carry   (alu_op_b_carry_sel),
        .alu_op       (ex_eff_alu_op),
        .c_in         (cpsr[29]),
        .v_in         (cpsr[28]),
        .alu_res      (alu_res_comb),
        .nzcv_out     (alu_nzcv_comb)
    );

    // 2-Cycle Pipelined DSP Multiplier
    logic mul_start_comb;
    assign mul_start_comb = id_ex_valid && (id_ex_cls == CLS_MUL) && ex_cond_pass && !mul_started && !mul_done && !stall_wb;
    assign mul_busy       = id_ex_valid && (id_ex_cls == CLS_MUL) && ex_cond_pass && !mul_done;
    assign ex_stall       = mul_busy || sh_busy;

    gp32_arm9_mul u_mul (
        .clk_sys   (clk_sys),
        .rst_cpu   (rst_cpu),
        .start     (mul_start_comb),
        .is_long   (id_ex_mul_long),
        .is_signed (id_ex_mul_signed),
        .is_accum  (id_ex_mul_accum),
        .op_rm     (ex_rm_fwd),
        .op_rs     (ex_rs_fwd),
        .acc_lo    (ex_rn_fwd),
        .acc_hi    (uop_aux_r),
        .done      (mul_done),
        .res_lo    (mul_res_lo),
        .res_hi    (mul_res_hi),
        .flag_n    (mul_flag_n),
        .flag_z    (mul_flag_z)
    );

    // CP15 Synchronous Sideband (1-cycle in EX; suppressed if WB aborts/branches)
    always_comb begin
        cp15_req   = id_ex_valid && (id_ex_cls == CLS_CP15) && ex_cond_pass && !stall_wb && !wb_flush;
        cp15_wr    = id_ex_cp15_wr;
        cp15_crn   = id_ex_cp15_crn;
        cp15_crm   = id_ex_cp15_crm;
        cp15_op1   = id_ex_cp15_op1;
        cp15_op2   = id_ex_cp15_op2;
        cp15_wdata = ex_rs_fwd;
    end

    // EX Branch / Exception / MSR / CPSR Update Logic
    logic [31:0] ex_msr_val;
    logic [31:0] ex_new_cpsr;
    logic        ex_cpsr_we;
    logic        ex_is_priv;
    logic        ex_mode_changed;
    logic [31:0] ex_mem_addr_comb;
    logic [31:0] ex_wb_base_val_comb;
    logic        ex_writes_pc;

    always_comb begin
        ex_flush            = 1'b0;
        ex_flush_pc         = 32'd0;
        ex_flush_thumb      = cpsr[5];
        ex_uop_abort        = 1'b0;
        pabt_take           = 1'b0;
        pabt_fsr_out        = id_ex_pabt_fsr;
        ex_cpsr_we          = 1'b0;
        ex_new_cpsr         = cpsr;
        spsr_we_comb        = 1'b0;
        spsr_wmode_comb     = cpsr[4:0];
        spsr_wdata_comb     = cpsr;
        ex_is_priv          = (cpsr[4:0] != MODE_USR);
        ex_mode_changed     = 1'b0;
        ex_msr_val          = id_ex_use_imm ? id_ex_imm32 : ex_rm_fwd;
        ex_mem_addr_comb    = id_ex_mem_pre ? alu_res_comb : ex_base_val;
        ex_wb_base_val_comb = id_ex_use_wb_off ? (ex_base_val + id_ex_wb_base_off) : alu_res_comb;
        ex_writes_pc        = (id_ex_cls == CLS_ALU) && (id_ex_alu_op[3:2] != 2'b10) && (id_ex_rd_idx == 4'd15);

        if (id_ex_valid && !stall_wb && !ex_stall) begin
            if (!ex_cond_pass) begin
                // If conditional LDM/STM/SWP fails condition on uop 0, cancel remaining micro-ops!
                if (id_ex_uop_first && !id_ex_uop_last) begin
                    ex_uop_abort = 1'b1;
                end
            end else begin
                case (id_ex_cls)
                    CLS_ALU: begin
                        if (ex_writes_pc) begin
                            ex_flush = 1'b1;
                            if (id_ex_spsr_restore) begin
                                ex_cpsr_we     = 1'b1;
                                ex_new_cpsr    = rf_spsr_rdata;
                                ex_flush_thumb = rf_spsr_rdata[5];
                                ex_flush_pc    = rf_spsr_rdata[5] ? {alu_res_comb[31:1], 1'b0} : {alu_res_comb[31:2], 2'b00};
                            end else begin
                                ex_flush_thumb = cpsr[5];
                                ex_flush_pc    = cpsr[5] ? {alu_res_comb[31:1], 1'b0} : {alu_res_comb[31:2], 2'b00};
                            end
                        end else if (id_ex_set_flags) begin
                            ex_cpsr_we        = 1'b1;
                            ex_new_cpsr[31:28]= alu_nzcv_comb;
                        end
                    end

                    CLS_MUL: begin
                        if (id_ex_set_flags) begin
                            ex_cpsr_we        = 1'b1;
                            ex_new_cpsr[31:30]= {mul_flag_n, mul_flag_z};
                        end
                    end

                    CLS_BRANCH: begin
                        ex_flush       = 1'b1;
                        ex_flush_thumb = cpsr[5];
                        ex_flush_pc    = cpsr[5] ? {alu_res_comb[31:1], 1'b0} : {alu_res_comb[31:2], 2'b00};
                    end

                    CLS_TBLH: begin
                        ex_flush       = 1'b1;
                        ex_flush_thumb = 1'b1;
                        ex_flush_pc    = {alu_res_comb[31:1], 1'b0};
                    end

                    CLS_BX: begin
                        ex_flush       = 1'b1;
                        ex_flush_thumb = ex_rm_fwd[0];
                        ex_cpsr_we     = 1'b1;
                        ex_new_cpsr[5] = ex_rm_fwd[0];
                        ex_flush_pc    = ex_rm_fwd[0] ? {ex_rm_fwd[31:1], 1'b0} : {ex_rm_fwd[31:2], 2'b00};
                    end

                    CLS_MSR: begin
                        if (id_ex_psr_spsr) begin
                            if (ex_is_priv && (cpsr[4:0] != MODE_SYS)) begin
                                spsr_we_comb    = 1'b1;
                                spsr_wmode_comb = cpsr[4:0];
                                spsr_wdata_comb = rf_spsr_rdata;
                                if (id_ex_psr_mask[3]) spsr_wdata_comb[31:24] = ex_msr_val[31:24];
                                if (id_ex_psr_mask[2]) spsr_wdata_comb[23:16] = ex_msr_val[23:16];
                                if (id_ex_psr_mask[1]) spsr_wdata_comb[15:8]  = ex_msr_val[15:8];
                                if (id_ex_psr_mask[0]) spsr_wdata_comb[7:0]   = ex_msr_val[7:0];
                            end
                        end else begin
                            ex_cpsr_we = 1'b1;
                            if (id_ex_psr_mask[3]) ex_new_cpsr[31:24] = ex_msr_val[31:24];
                            if (ex_is_priv && id_ex_psr_mask[0]) begin
                                // Preserve T bit [5] on MSR CPSR_c per ARMv4T
                                ex_new_cpsr[7:6] = ex_msr_val[7:6];
                                ex_new_cpsr[4:0] = ex_msr_val[4:0];
                                if (ex_msr_val[4:0] != cpsr[4:0]) ex_mode_changed = 1'b1;
                            end
                            // Flush IF/ID on mode switch so next insn decodes in the new register bank!
                            if (ex_mode_changed) begin
                                ex_flush       = 1'b1;
                                ex_flush_thumb = cpsr[5];
                                ex_flush_pc    = id_ex_pc + (id_ex_thumb ? 32'd2 : 32'd4);
                            end
                        end
                    end

                    CLS_SWI: begin
                        ex_flush        = 1'b1;
                        ex_flush_pc     = vec_base | VEC_SWI;
                        ex_flush_thumb  = 1'b0;
                        spsr_we_comb    = 1'b1;
                        spsr_wmode_comb = MODE_SVC;
                        spsr_wdata_comb = cpsr;
                        ex_cpsr_we      = 1'b1;
                        ex_new_cpsr     = {cpsr[31:8], 1'b1, cpsr[6], 1'b0, MODE_SVC};
                    end

                    CLS_UND: begin
                        ex_flush        = 1'b1;
                        ex_flush_pc     = vec_base | VEC_UND;
                        ex_flush_thumb  = 1'b0;
                        spsr_we_comb    = 1'b1;
                        spsr_wmode_comb = MODE_UND;
                        spsr_wdata_comb = cpsr;
                        ex_cpsr_we      = 1'b1;
                        ex_new_cpsr     = {cpsr[31:8], 1'b1, cpsr[6], 1'b0, MODE_UND};
                    end

                    CLS_PABT: begin
                        ex_flush        = 1'b1;
                        ex_flush_pc     = vec_base | VEC_PABT;
                        ex_flush_thumb  = 1'b0;
                        spsr_we_comb    = 1'b1;
                        spsr_wmode_comb = MODE_ABT;
                        spsr_wdata_comb = cpsr;
                        ex_cpsr_we      = 1'b1;
                        ex_new_cpsr     = {cpsr[31:8], 1'b1, cpsr[6], 1'b0, MODE_ABT};
                        pabt_take       = !wb_flush;
                    end

                    CLS_IRQ_ENT: begin
                        ex_flush        = 1'b1;
                        ex_flush_pc     = vec_base | VEC_IRQ;
                        ex_flush_thumb  = 1'b0;
                        spsr_we_comb    = 1'b1;
                        spsr_wmode_comb = MODE_IRQ;
                        spsr_wdata_comb = cpsr;
                        ex_cpsr_we      = 1'b1;
                        ex_new_cpsr     = {cpsr[31:8], 1'b1, cpsr[6], 1'b0, MODE_IRQ};
                    end

                    CLS_FIQ_ENT: begin
                        ex_flush        = 1'b1;
                        ex_flush_pc     = vec_base | VEC_FIQ;
                        ex_flush_thumb  = 1'b0;
                        spsr_we_comb    = 1'b1;
                        spsr_wmode_comb = MODE_FIQ;
                        spsr_wdata_comb = cpsr;
                        ex_cpsr_we      = 1'b1;
                        ex_new_cpsr     = {cpsr[31:8], 1'b1, 1'b1, 1'b0, MODE_FIQ};
                    end

                    CLS_CP15: begin
                        if (!id_ex_cp15_wr && (id_ex_rd_idx == 4'd15)) begin
                            // MRC p15, 0, r15, ... updates CPSR[31:28] (used by ARM920T cache-clean loops!)
                            ex_cpsr_we         = 1'b1;
                            ex_new_cpsr[31:28] = cp15_rdata[31:28];
                        end else if (id_ex_cp15_wr && (id_ex_cp15_op1 == 3'd0)
                                  && ((id_ex_cp15_crn == 4'd1) || (id_ex_cp15_crn == 4'd2)
                                   || (id_ex_cp15_crn == 4'd3) || (id_ex_cp15_crn == 4'd7)
                                   || (id_ex_cp15_crn == 4'd8) || (id_ex_cp15_crn == 4'd13))) begin
                            // Sync pipeline after MMU/TTBR/DACR/Cache/TLB/FCSE/WFI MCR so IF re-fetches cleanly!
                            ex_flush       = 1'b1;
                            ex_flush_thumb = cpsr[5];
                            ex_flush_pc    = id_ex_pc + (id_ex_thumb ? 32'd2 : 32'd4);
                        end
                    end

                    default: ;
                endcase
            end
        end
    end

    // =========================================================================
    // WB Stage Outputs, Precise Data Abort (Base-Restored) & Load-PC Branch
    // =========================================================================
    always_comb begin
        stall_wb        = mem_wb_valid && mem_wb_mem_req && !d_ready;
        wb_dabt         = mem_wb_valid && mem_wb_mem_req && d_ready && d_abort;
        wb_branch_en    = mem_wb_valid && mem_wb_loads_pc && !stall_wb && !wb_dabt;
        wb_flush        = wb_branch_en || wb_dabt;
        wb_branch_thumb = mem_wb_spsr_restore ? rf_spsr_rdata[5] : cpsr[5];
        wb_branch_pc    = wb_branch_thumb ? {wb_final_w0_val[31:1], 1'b0} : {wb_final_w0_val[31:2], 2'b00};

        if (wb_dabt) begin
            // Base-Restored Data Abort: write LR_abt = PC + 8, suppress Rd & base Rn writeback!
            wb_w0_en   = 1'b1;
            wb_w0_idx  = 4'd14;
            wb_w0_mode = MODE_ABT;
            wb_w0_user = 1'b0;
            wb_w0_data = mem_wb_pc + 32'd8;
            wb_w1_en   = 1'b0;
        end else begin
            wb_w0_en   = mem_wb_valid && mem_wb_rd_we && !stall_wb;
            wb_w0_idx  = mem_wb_rd_idx;
            wb_w0_mode = mem_wb_mode;
            wb_w0_user = mem_wb_rd_user;
            wb_w0_data = wb_final_w0_val;
            wb_w1_en   = mem_wb_valid && mem_wb_w1_en && !stall_wb;
        end
        wb_w1_idx  = mem_wb_w1_idx;
        wb_w1_mode = mem_wb_mode;
        wb_w1_data = mem_wb_w1_val;

        // Harvard Data Port (strictly registered from ex_mem -> zero ALU->M10K path!)
        d_req   = ex_mem_valid && ex_mem_mem_req && !wb_flush;
        d_we    = ex_mem_mem_we;
        d_size  = ex_mem_mem_size;
        d_addr  = ex_mem_mem_addr;
        d_wdata = ex_mem_mem_wdata;
        d_adv   = !stall_wb;
    end

    // =========================================================================
    // Precise IRQ / FIQ Entry Gate (Taken cleanly at ID boundary)
    // =========================================================================
    logic irq_boundary_ok;
    always_comb begin
        irq_boundary_ok = if_id_valid && ce_cpu && !uop_active && !stall_wb && !ex_stall
                       && !ex_flush && !wb_flush && !pc_load_wait
                       && !(id_ex_valid && ((id_ex_cls == CLS_MSR) || (id_ex_cls == CLS_SWI) || (id_ex_cls == CLS_UND)
                                         || (id_ex_cls == CLS_PABT) || (id_ex_cls == CLS_BRANCH) || (id_ex_cls == CLS_BX)
                                         || (id_ex_cls == CLS_TBLH) || (id_ex_cls == CLS_IRQ_ENT) || (id_ex_cls == CLS_FIQ_ENT)
                                         || (id_ex_cls == CLS_MUL_HI) || ex_writes_pc || !id_ex_uop_last))
                       && !(ex_mem_valid && ex_mem_spsr_restore)
                       && !(mem_wb_valid && mem_wb_spsr_restore);
        // Check effective CPSR I/F bits (accounting for EX-stage MSR update)
        fiq_take = irq_boundary_ok && cpu_fiq && !(ex_cpsr_we ? ex_new_cpsr[6] : cpsr[6]);
        irq_take = irq_boundary_ok && !fiq_take && cpu_irq && !(ex_cpsr_we ? ex_new_cpsr[7] : cpsr[7]);
    end

    // =========================================================================
    // Harvard Instruction Port Drive (1-Cycle M10K I-Cache + Skid Buffer!)
    // ZERO ID/EX stall signals on i_addr -> cuts 11 ns off gp32_icache M10K path!
    // =========================================================================
    logic stall_id;
    logic id_hold;
    logic any_flush;
    logic [31:0] flush_target_pc;
    logic        flush_target_thumb;
    logic [31:0] if_seq_pc;
    logic        if_accept_icache;

    always_comb begin
        any_flush          = wb_flush || ex_flush;
        flush_target_pc    = wb_dabt ? (vec_base | VEC_DABT) : (wb_branch_en ? wb_branch_pc : ex_flush_pc);
        flush_target_thumb = wb_dabt ? 1'b0 : (wb_branch_en ? wb_branch_thumb : ex_flush_thumb);

        stall_id  = stall_wb || ex_stall || load_use_hazard || pc_load_wait || !ce_cpu || wfi_halted || (uop_active && !dec_uop_last);
        id_hold   = stall_id || (if_id_valid && dec_starts_uop);
        if_seq_pc = if_pc + (if_thumb ? 32'd2 : 32'd4);

        // Accept from M10K I-Cache whenever skid buffer is empty and M10K word for if_pc is ready
        if_accept_icache = if_fetched && i_ready && !if_skid_valid;

        i_req = !rst_cpu;
        if (if_accept_icache) begin
            i_addr = {if_seq_pc[31:2], 2'b00};
        end else begin
            i_addr = {if_pc[31:2], 2'b00};
        end
    end

    // =========================================================================
    // Sequential Pipeline Advance
    // =========================================================================
    logic [31:0] dbg_pc_r;
    logic [31:0] dbg_op_r;
    logic        dbg_swi_r;
    logic        dbg_und_r;

    always_ff @(posedge clk_sys) begin
        if (rst_cpu) begin
            cpsr           <= {4'b0000, 20'd0, 1'b1, 1'b1, 1'b0, MODE_SVC};
            if_pc              <= boot_vec_override ? boot_vec_addr : VEC_RESET;
            if_thumb           <= 1'b0;
            if_fetched         <= 1'b0;
            if_skid_valid      <= 1'b0;
            if_skid_pc         <= 32'd0;
            if_skid_thumb      <= 1'b0;
            if_skid_word       <= 32'd0;
            if_skid_pabt       <= 1'b0;
            if_skid_pabt_fsr   <= 8'd0;
            if_id_valid        <= 1'b0;
            if_id_pc           <= 32'd0;
            if_id_thumb        <= 1'b0;
            if_id_instr        <= 32'd0;
            if_id_raw_op       <= 32'd0;
            if_id_th_pc_align4 <= 1'b0;
            if_id_th_bl_prefix <= 1'b0;
            if_id_th_bl_suffix <= 1'b0;
            if_id_th_is_undef  <= 1'b0;
            if_id_ldm_first    <= 4'd0;
            if_id_pabt         <= 1'b0;
            if_id_pabt_fsr     <= 8'd0;
            id_ex_pabt_fsr     <= 8'd0;
            wfi_halted         <= 1'b0;
            uop_active     <= 1'b0;
            uop_kind       <= 2'd0;
            uop_rlist      <= 16'd0;
            uop_cur_reg    <= 4'd0;
            uop_cur_off    <= 32'd0;
            uop_wb_off     <= 32'd0;
            uop_is_load    <= 1'b0;
            uop_do_wb      <= 1'b0;
            uop_user_bank  <= 1'b0;
            uop_spsr_pc    <= 1'b0;
            uop_swp_byte   <= 1'b0;
            uop_rn         <= 4'd0;
            uop_rd         <= 4'd0;
            uop_rm         <= 4'd0;
            uop_cond       <= 4'hE;
            uop_base_r     <= 32'd0;
            uop_aux_r      <= 32'd0;
            id_ex_valid    <= 1'b0;
            id_ex_loads_pc <= 1'b0;
            mul_started    <= 1'b0;
            sh_done        <= 1'b0;
            sh_out_r       <= 32'd0;
            sh_carry_r     <= 1'b0;
            ex_mem_valid   <= 1'b0;
            ex_mem_mem_req <= 1'b0;
            ex_mem_loads_pc<= 1'b0;
            ex_mem_spsr_restore <= 1'b0;
            mem_wb_valid   <= 1'b0;
            mem_wb_mem_req <= 1'b0;
            mem_wb_loads_pc<= 1'b0;
            mem_wb_spsr_restore <= 1'b0;
            cpu_done       <= 1'b0;
            dbg_pc_r       <= boot_vec_override ? boot_vec_addr : VEC_RESET;
            dbg_op_r       <= 32'd0;
            dbg_swi_r      <= 1'b0;
            dbg_und_r      <= 1'b0;
        end else begin
            cpu_done  <= 1'b0;
            dbg_swi_r <= 1'b0;
            dbg_und_r <= 1'b0;

            // Multiplier & 1-cycle registered barrel shifter trackers
            if (mul_start_comb)  mul_started <= 1'b1;
            else if (mul_done || wb_flush) mul_started <= 1'b0;

            if (wb_flush) begin
                sh_done <= 1'b0;
            end else if (!stall_wb) begin
                if (sh_busy) begin
                    sh_done    <= 1'b1;
                    sh_out_r   <= alu_sh_out;
                    sh_carry_r <= alu_sh_carry;
                    // Refresh forwarded Rn/Rs into id_ex so a MEM/WB producer retiring on Cycle 1 is preserved!
                    id_ex_rn_val <= ex_rn_fwd;
                    id_ex_rs_val <= ex_rs_fwd;
                end else begin
                    sh_done <= 1'b0;
                end
            end

            // Wait-For-Interrupt (MCR p15, 0, Rd, c7, c0, 4) halt/wake tracker
            if (wfi_halted) begin
                if (cpu_irq || cpu_fiq) wfi_halted <= 1'b0;
            end else if (id_ex_valid && (id_ex_cls == CLS_CP15) && ex_cond_pass && !stall_wb && !ex_stall && !wb_flush && cp15_wfi_req) begin
                if (!(cpu_irq || cpu_fiq)) wfi_halted <= 1'b1;
            end

            // -----------------------------------------------------------------
            // 1. WB Retirement & CPSR Updates
            // -----------------------------------------------------------------
            if (mem_wb_valid && !stall_wb && !wb_dabt) begin
                if (mem_wb_uop_last) begin
                    cpu_done  <= 1'b1;
                    dbg_pc_r  <= mem_wb_pc;
                    dbg_op_r  <= mem_wb_raw_op;
                    dbg_swi_r <= mem_wb_is_swi;
                    dbg_und_r <= mem_wb_is_und;
                end
            end

            if (wb_dabt) begin
                cpsr <= {cpsr[31:8], 1'b1, cpsr[6], 1'b0, MODE_ABT};
            end else if (wb_branch_en) begin
                if (mem_wb_spsr_restore) begin
                    cpsr <= rf_spsr_rdata;
                end
            end else if (ex_cpsr_we) begin
                cpsr <= ex_new_cpsr;
            end

            // -----------------------------------------------------------------
            // 2. MEM -> WB Pipeline Advance
            // -----------------------------------------------------------------
            if (!stall_wb) begin
                if (wb_flush) begin
                    mem_wb_valid        <= 1'b0;
                    mem_wb_mem_req      <= 1'b0;
                    mem_wb_loads_pc     <= 1'b0;
                    mem_wb_spsr_restore <= 1'b0;
                end else begin
                    mem_wb_valid        <= ex_mem_valid;
                    mem_wb_pc           <= ex_mem_pc;
                    mem_wb_raw_op       <= ex_mem_raw_op;
                    mem_wb_mode         <= ex_mem_mode;
                    mem_wb_mem_req      <= ex_mem_mem_req;
                    mem_wb_mem_we       <= ex_mem_mem_we;
                    mem_wb_mem_size     <= ex_mem_mem_size;
                    mem_wb_mem_signed   <= ex_mem_mem_signed;
                    mem_wb_addr_lo      <= ex_mem_mem_addr[1:0];
                    mem_wb_rd_we        <= ex_mem_rd_we;
                    mem_wb_rd_idx       <= ex_mem_rd_idx;
                    mem_wb_rd_pid       <= ex_mem_rd_pid;
                    mem_wb_rd_user      <= ex_mem_rd_user;
                    mem_wb_rd_val       <= ex_mem_rd_val;
                    mem_wb_w1_en        <= ex_mem_w1_en;
                    mem_wb_w1_idx       <= ex_mem_w1_idx;
                    mem_wb_w1_pid       <= ex_mem_w1_pid;
                    mem_wb_w1_val       <= ex_mem_w1_val;
                    mem_wb_loads_pc     <= ex_mem_loads_pc;
                    mem_wb_spsr_restore <= ex_mem_spsr_restore;
                    mem_wb_uop_last     <= ex_mem_uop_last;
                    mem_wb_is_swi       <= ex_mem_is_swi;
                    mem_wb_is_und       <= ex_mem_is_und;
                end

                // -------------------------------------------------------------
                // 3. EX -> MEM Pipeline Advance
                // -------------------------------------------------------------
                if (wb_flush || ex_stall) begin
                    ex_mem_valid        <= 1'b0;
                    ex_mem_mem_req      <= 1'b0;
                    ex_mem_loads_pc     <= 1'b0;
                    ex_mem_spsr_restore <= 1'b0;
                end else if (id_ex_valid) begin
                    ex_mem_valid        <= 1'b1;
                    ex_mem_pc           <= id_ex_pc;
                    ex_mem_raw_op       <= id_ex_raw_op;
                    ex_mem_mode         <= cpsr[4:0];
                    ex_mem_mem_req      <= 1'b0;
                    ex_mem_mem_we       <= 1'b0;
                    ex_mem_mem_size     <= id_ex_mem_size;
                    ex_mem_mem_signed   <= id_ex_mem_signed;
                    ex_mem_mem_addr     <= ex_mem_addr_comb;
                    ex_mem_mem_wdata    <= ex_store_val;
                    ex_mem_rd_we        <= 1'b0;
                    ex_mem_rd_idx       <= id_ex_rd_idx;
                    ex_mem_rd_pid       <= id_ex_rd_pid;
                    ex_mem_rd_user      <= id_ex_rd_user;
                    ex_mem_rd_val       <= alu_res_comb;
                    ex_mem_w1_en        <= 1'b0;
                    ex_mem_w1_idx       <= id_ex_wb_base_idx;
                    ex_mem_w1_pid       <= id_ex_wb_base_pid;
                    ex_mem_w1_val       <= ex_wb_base_val_comb;
                    ex_mem_loads_pc     <= 1'b0;
                    ex_mem_spsr_restore <= 1'b0;
                    ex_mem_uop_last     <= id_ex_uop_last || ex_uop_abort;
                    ex_mem_is_swi       <= 1'b0;
                    ex_mem_is_und       <= 1'b0;

                    if (ex_cond_pass) begin
                        case (id_ex_cls)
                            CLS_ALU: begin
                                ex_mem_rd_we  <= id_ex_rd_we;
                                ex_mem_rd_val <= alu_res_comb;
                            end
                            CLS_MUL: begin
                                ex_mem_rd_we  <= id_ex_rd_we;
                                ex_mem_rd_val <= mul_res_lo;
                                if (id_ex_mul_long) begin
                                    ex_mem_w1_en  <= 1'b1;
                                    ex_mem_w1_idx <= id_ex_mul_rdhi_idx;
                                    ex_mem_w1_pid <= id_ex_mul_rdhi_pid;
                                    ex_mem_w1_val <= mul_res_hi;
                                end
                            end
                            CLS_LDR: begin
                                ex_mem_mem_req      <= 1'b1;
                                ex_mem_mem_we       <= 1'b0;
                                ex_mem_rd_we        <= id_ex_rd_we;
                                ex_mem_w1_en        <= id_ex_wb_base_en;
                                ex_mem_loads_pc     <= id_ex_loads_pc;
                                ex_mem_spsr_restore <= id_ex_spsr_restore;
                            end
                            CLS_STR: begin
                                ex_mem_mem_req <= 1'b1;
                                ex_mem_mem_we  <= 1'b1;
                                ex_mem_w1_en   <= id_ex_wb_base_en;
                            end
                            CLS_BRANCH: begin
                                if (id_ex_br_link) begin
                                    ex_mem_rd_we  <= 1'b1;
                                    ex_mem_rd_idx <= 4'd14;
                                    ex_mem_rd_pid <= calc_pid(4'd14, cpsr[4:0], 1'b0);
                                    ex_mem_rd_val <= id_ex_pc + 32'd4;
                                end
                            end
                            CLS_TBLH: begin
                                ex_mem_rd_we  <= 1'b1;
                                ex_mem_rd_idx <= 4'd14;
                                ex_mem_rd_pid <= calc_pid(4'd14, cpsr[4:0], 1'b0);
                                ex_mem_rd_val <= (id_ex_pc + 32'd2) | 32'd1;
                            end
                            CLS_MRS: begin
                                ex_mem_rd_we  <= id_ex_rd_we;
                                ex_mem_rd_val <= id_ex_psr_spsr ? rf_spsr_rdata : cpsr;
                            end
                            CLS_CP15: begin
                                ex_mem_rd_we  <= id_ex_rd_we;
                                ex_mem_rd_val <= cp15_rdata;
                            end
                            CLS_SWI: begin
                                ex_mem_mode   <= MODE_SVC;
                                ex_mem_rd_we  <= 1'b1;
                                ex_mem_rd_idx <= 4'd14;
                                ex_mem_rd_pid <= calc_pid(4'd14, MODE_SVC, 1'b0);
                                ex_mem_rd_val <= id_ex_pc + (id_ex_thumb ? 32'd2 : 32'd4);
                                ex_mem_is_swi <= 1'b1;
                            end
                            CLS_UND: begin
                                ex_mem_mode   <= MODE_UND;
                                ex_mem_rd_we  <= 1'b1;
                                ex_mem_rd_idx <= 4'd14;
                                ex_mem_rd_pid <= calc_pid(4'd14, MODE_UND, 1'b0);
                                ex_mem_rd_val <= id_ex_pc + (id_ex_thumb ? 32'd2 : 32'd4);
                                ex_mem_is_und <= 1'b1;
                            end
                            CLS_PABT: begin
                                ex_mem_mode     <= MODE_ABT;
                                ex_mem_rd_we    <= 1'b1;
                                ex_mem_rd_idx   <= 4'd14;
                                ex_mem_rd_pid   <= calc_pid(4'd14, MODE_ABT, 1'b0);
                                ex_mem_rd_val   <= id_ex_pc + 32'd4;
                                ex_mem_uop_last <= 1'b0;
                            end
                            CLS_IRQ_ENT: begin
                                ex_mem_mode     <= MODE_IRQ;
                                ex_mem_rd_we    <= 1'b1;
                                ex_mem_rd_idx   <= 4'd14;
                                ex_mem_rd_pid   <= calc_pid(4'd14, MODE_IRQ, 1'b0);
                                ex_mem_rd_val   <= id_ex_pc + 32'd4;
                                ex_mem_uop_last <= 1'b0;
                            end
                            CLS_FIQ_ENT: begin
                                ex_mem_mode     <= MODE_FIQ;
                                ex_mem_rd_we    <= 1'b1;
                                ex_mem_rd_idx   <= 4'd14;
                                ex_mem_rd_pid   <= calc_pid(4'd14, MODE_FIQ, 1'b0);
                                ex_mem_rd_val   <= id_ex_pc + 32'd4;
                                ex_mem_uop_last <= 1'b0;
                            end
                            CLS_MUL_HI: begin
                                // Step 0 of UMLAL/SMLAL: no register writeback (uop_aux_r captured below)
                            end
                            CLS_NOP: begin
                                // Empty LDM/STM optional base writeback
                                ex_mem_w1_en <= id_ex_wb_base_en;
                            end
                            default: ;
                        endcase

                        // Capture fully-forwarded original Rn & Rm/RdHi on micro-op 0 for continuation uops
                        if (id_ex_uop_first && !id_ex_uop_last) begin
                            uop_base_r <= ex_rn_fwd;
                            uop_aux_r  <= (id_ex_cls == CLS_MUL_HI) ? ex_rn_fwd : ex_rs_fwd;
                        end
                    end
                end else begin
                    ex_mem_valid        <= 1'b0;
                    ex_mem_mem_req      <= 1'b0;
                    ex_mem_loads_pc     <= 1'b0;
                    ex_mem_spsr_restore <= 1'b0;
                end

                // -------------------------------------------------------------
                // 4. ID -> EX Pipeline Advance (and Micro-Op Sequencer)
                // -------------------------------------------------------------
                if (wb_flush || ex_flush) begin
                    id_ex_valid    <= 1'b0;
                    id_ex_loads_pc <= 1'b0;
                    uop_active     <= 1'b0;
                end else if (fiq_take || irq_take) begin
                    // Inject 1-cycle IRQ/FIQ entry pseudo-op into EX (preserves any older insn in EX!)
                    id_ex_valid        <= 1'b1;
                    id_ex_pc           <= if_id_pc;
                    id_ex_thumb        <= if_id_thumb;
                    id_ex_raw_op       <= if_id_instr;
                    id_ex_cls          <= insn_cls_t'(fiq_take ? CLS_FIQ_ENT : CLS_IRQ_ENT);
                    id_ex_cond         <= 4'hE;
                    id_ex_rd_we        <= 1'b0;
                    id_ex_wb_base_en   <= 1'b0;
                    id_ex_uop_first    <= 1'b1;
                    id_ex_uop_last     <= 1'b1;
                    id_ex_loads_pc     <= 1'b0;
                    id_ex_spsr_restore <= 1'b0;
                    uop_active         <= 1'b0;
                end else if (ex_uop_abort) begin
                    id_ex_valid    <= 1'b0;
                    id_ex_loads_pc <= 1'b0;
                    uop_active     <= 1'b0;
                end else if (!ex_stall) begin
                    // Decouple id_ex data/control payload FFs from load_use_hazard/pc_load_wait/wfi_halted fanout!
                    // When id_ex_valid <= 1'b0, EX ignores payload FFs completely -> cuts ~2.5 ns off ID->EX timing.
                    id_ex_pc           <= if_id_pc;
                    id_ex_thumb        <= if_id_thumb;
                    id_ex_raw_op       <= if_id_raw_op;
                    id_ex_pabt_fsr     <= if_id_pabt_fsr;
                    id_ex_cls          <= dec_cls;
                    id_ex_cond         <= dec_cond;
                    id_ex_alu_op       <= dec_alu_op;
                    id_ex_set_flags    <= dec_set_flags;
                    id_ex_spsr_restore <= dec_spsr_restore;
                    id_ex_use_imm      <= dec_use_imm;
                    id_ex_imm32        <= dec_imm32;
                    id_ex_imm_rot_zero <= dec_imm_rot_zero;
                    id_ex_sh_type      <= dec_sh_type;
                    id_ex_sh_by_reg    <= dec_sh_by_reg;
                    id_ex_sh_amt       <= dec_sh_amt;

                    id_ex_rn_is_pc     <= (dec_rn == 4'd15);
                    id_ex_rm_is_pc     <= (dec_rm == 4'd15);
                    id_ex_rs_is_pc     <= (dec_rs == 4'd15);
                    id_ex_rn_val       <= (dec_rn == 4'd15) ? id_pc_plus_val : rf_ra_data;
                    id_ex_rm_val       <= (dec_rm == 4'd15) ? id_pc_plus_val : rf_rb_data;
                    id_ex_rs_val       <= (dec_rs == 4'd15) ? ((dec_cls == CLS_STR) ? id_pc_str_val : id_pc_plus_val) : rf_rc_data;
                    id_ex_rn_pid       <= dec_rn_pid;
                    id_ex_rm_pid       <= dec_rm_pid;
                    id_ex_rs_pid       <= dec_rs_pid;
                    id_ex_use_uop_base <= dec_use_uop_base;
                    id_ex_use_uop_aux  <= dec_use_uop_aux;

                    id_ex_rd_we        <= dec_rd_we;
                    id_ex_rd_idx       <= dec_rd;
                    id_ex_rd_pid       <= dec_rd_pid;
                    id_ex_rd_user      <= dec_rd_user;
                    id_ex_wb_base_en   <= dec_wb_base_en;
                    id_ex_wb_base_idx  <= dec_rn;
                    id_ex_wb_base_pid  <= dec_wb_base_pid;
                    id_ex_wb_base_off  <= dec_wb_base_off;
                    id_ex_use_wb_off   <= dec_use_wb_off;

                    id_ex_mem_size     <= dec_mem_size;
                    id_ex_mem_signed   <= dec_mem_signed;
                    id_ex_mem_pre      <= dec_mem_pre;
                    id_ex_mem_up       <= dec_mem_up;

                    id_ex_mul_long     <= dec_mul_long;
                    id_ex_mul_signed   <= dec_mul_signed;
                    id_ex_mul_accum    <= dec_mul_accum;
                    id_ex_mul_rdhi_idx <= dec_mul_rdhi;
                    id_ex_mul_rdhi_pid <= dec_mul_rdhi_pid;

                    id_ex_psr_spsr     <= dec_psr_spsr;
                    id_ex_psr_mask     <= dec_psr_mask;
                    id_ex_br_link      <= dec_br_link;
                    id_ex_th_bl_pre    <= dec_th_bl_pre;
                    id_ex_cp15_wr      <= dec_cp15_wr;
                    id_ex_cp15_crn     <= dec_cp15_crn;
                    id_ex_cp15_crm     <= dec_cp15_crm;
                    id_ex_cp15_op1     <= dec_cp15_op1;
                    id_ex_cp15_op2     <= dec_cp15_op2;
                    id_ex_uop_first    <= dec_uop_first;
                    id_ex_uop_last     <= dec_uop_last;

                    if (!if_id_valid || load_use_hazard || pc_load_wait || !ce_cpu || wfi_halted) begin
                        id_ex_valid    <= 1'b0;
                        id_ex_loads_pc <= 1'b0;
                    end else begin
                        id_ex_valid        <= 1'b1;
                        id_ex_loads_pc     <= dec_loads_pc;

                        // Update micro-op sequencer
                        if (!uop_active) begin
                            if (dec_starts_uop) begin
                                uop_active    <= 1'b1;
                                uop_kind      <= dec_uop_kind;
                                uop_rlist     <= dec_uop_rlist_next;
                                uop_cur_reg   <= lowest_set16(dec_uop_rlist_next);
                                uop_cur_off   <= dec_uop_off_next;
                                uop_wb_off    <= dec_uop_wb_off;
                                uop_is_load   <= dec_instr[20];
                                uop_do_wb     <= dec_instr[21] && !(dec_instr[20] && ldm_rlist_eff[dec_instr[19:16]]);
                                uop_user_bank <= dec_instr[22] && !(dec_instr[20] && dec_instr[15]);
                                uop_spsr_pc   <= dec_instr[22] && dec_instr[20] && dec_instr[15];
                                uop_swp_byte  <= dec_instr[22];
                                uop_rn        <= dec_instr[19:16];
                                uop_rd        <= dec_instr[15:12];
                                uop_rm        <= dec_instr[3:0];
                                uop_cond      <= dec_instr[31:28];
                            end
                        end else begin
                            if (dec_uop_last) begin
                                uop_active <= 1'b0;
                            end else begin
                                uop_rlist   <= dec_uop_rlist_next;
                                uop_cur_reg <= lowest_set16(dec_uop_rlist_next);
                                uop_cur_off <= dec_uop_off_next;
                            end
                        end
                    end
                end
            end

            // -----------------------------------------------------------------
            // 5. IF -> ID Pipeline Advance (with 1-Entry Skid Buffer + IF Thumb Expander)
            // -----------------------------------------------------------------
            if (any_flush) begin
                if_pc         <= flush_target_pc;
                if_thumb      <= flush_target_thumb;
                if_fetched    <= 1'b0; // M10K will latch flush_target_pc on next edge
                if_skid_valid <= 1'b0;
                if_id_valid   <= 1'b0;
            end else begin
                // 5a. I-Cache interface: latch initial fetch or advance sequential fetch
                if (!if_fetched) begin
                    if (i_ready) if_fetched <= 1'b1;
                end else if (if_accept_icache) begin
                    if_pc <= if_seq_pc;
                end

                // 5b. Skid buffer & IF/ID register update (decoupled from i_addr!)
                if (ex_uop_abort || fiq_take || irq_take) begin
                    // Discard aborted multi-uop insn or hold IF while IRQ/FIQ flushes next cycle
                    if_id_valid <= 1'b0;
                    if (if_accept_icache) begin
                        if_skid_valid    <= 1'b1;
                        if_skid_pc       <= if_pc;
                        if_skid_thumb    <= if_thumb;
                        if_skid_word     <= i_rdata;
                        if_skid_pabt     <= i_abort;
                        if_skid_pabt_fsr <= i_abort_fsr;
                    end
                end else if (!id_hold) begin
                    if (if_skid_valid || if_accept_icache) begin
                        if_id_valid        <= 1'b1;
                        if_id_pc           <= if_src_pc;
                        if_id_thumb        <= if_src_thumb;
                        if_id_instr        <= if_src_thumb ? if_th_arm : if_src_word;
                        if_id_raw_op       <= if_src_thumb ? {16'd0, if_th_half} : if_src_word;
                        if_id_th_pc_align4 <= if_th_pc_align4;
                        if_id_th_bl_prefix <= if_th_bl_prefix;
                        if_id_th_bl_suffix <= if_th_bl_suffix;
                        if_id_th_is_undef  <= if_th_is_undef;
                        if_id_ldm_first    <= lowest_set16(if_src_thumb ? if_th_arm[15:0] : if_src_word[15:0]);
                        if_id_pabt         <= if_src_pabt;
                        if_id_pabt_fsr     <= if_src_pabt_fsr;
                        if_skid_valid      <= 1'b0;
                    end else if (if_fetched && !i_ready) begin
                        // I-Cache miss bubble into ID while IF holds if_pc
                        if_id_valid <= 1'b0;
                    end
                end else begin
                    // ID is held (stall_id or starting multi-uop): park incoming I-Cache word in skid buffer!
                    if (if_accept_icache) begin
                        if_skid_valid    <= 1'b1;
                        if_skid_pc       <= if_pc;
                        if_skid_thumb    <= if_thumb;
                        if_skid_word     <= i_rdata;
                        if_skid_pabt     <= i_abort;
                        if_skid_pabt_fsr <= i_abort_fsr;
                    end
                end
            end
        end
    end

    // Debug outputs (exact gp32_top / gp32_debug_osd format)
    logic unused_misc;
    assign unused_misc      = &{1'b0, id_ex_th_bl_pre, uop_rd, uop_rm};
    assign cpu_dispatch     = if_id_valid && !stall_wb && !ex_stall && !load_use_hazard
                           && !pc_load_wait && !ex_flush && !wb_flush && !ex_uop_abort
                           && !wfi_halted && !fiq_take && !irq_take && dec_uop_last;
    assign debug_cpu_pc     = dbg_pc_r;
    assign debug_cpu_opcode = dbg_op_r;
    assign debug_cpu_mixed  = {18'd0, dbg_swi_r, dbg_und_r, cpsr[6], cpsr[7], cpsr[3:0], cpsr[5], 5'd0};

endmodule
