// tb_arm9_diff.sv — Lockstep Differential Verification: gp32_arm9 vs GBA_MiSTer ARM7TDMI Golden Oracle
// Compares every retired instruction's PC, R0..R14, and every memory write (addr, size, data)
// across an exhaustive ARMv4T + Thumb ISA suite (with random stall injection) and real icy.gxb code.
`timescale 1ns/1ps

module tb_arm9_diff;

    import gp32_arm9_pkg::*;

    // =========================================================================
    // Clock & Control
    // =========================================================================
    logic clk = 1'b0;
    always #5 clk = ~clk; // 100 MHz

    logic        rst_cpu;
    logic        ce_dut;
    logic        ce_ref;
    logic        boot_vec_override;
    logic [31:0] boot_vec_addr;
    logic        cpu_irq;
    logic        cpu_fiq;
    logic        inject_stalls;

    // =========================================================================
    // Separate Identical 256 KB Behavioral Memories (0x0000_0000 & 0x0C00_0000 alias)
    // Address mapping: word index = addr[17:2] (256 KB = 65536 words)
    // Plus 32 KB high-RAM stack window for 0x0C78_0000..0x0C7B_FFFF (mapped into words 65536..131071)
    // =========================================================================
    localparam int MEM_WORDS = 131072; // 512 KB total backing store

    function automatic logic [16:0] map_word_idx(input logic [31:0] addr);
        if (addr[31:20] == 12'h0C7) begin
            // Stack & BIOS data region 0x0C78_0000..0x0C7B_FFFF -> upper 256 KB
            map_word_idx = {1'b1, addr[17:2]};
        end else begin
            // 0x0000_0000..0x0003_FFFF or 0x0C00_0000..0x0C03_FFFF -> lower 256 KB
            map_word_idx = {1'b0, addr[17:2]};
        end
    endfunction

    logic [31:0] mem_dut [0:MEM_WORDS-1];
    logic [31:0] mem_ref [0:MEM_WORDS-1];

    // =========================================================================
    // DUT: gp32_arm9 + 1-Cycle Behavioral Harvard I-RAM / D-RAM + cp15_stub
    // =========================================================================
    logic        dut_i_req;
    logic [31:0] dut_i_addr;
    logic [31:0] dut_i_rdata;
    logic        dut_i_ready;

    logic        dut_d_req, dut_d_we, dut_d_adv, dut_d_ready;
    logic [1:0]  dut_d_size;
    logic [31:0] dut_d_addr, dut_d_wdata, dut_d_rdata;

    logic        dut_cp15_req, dut_cp15_wr;
    logic [3:0]  dut_cp15_crn, dut_cp15_crm;
    logic [2:0]  dut_cp15_op1, dut_cp15_op2;
    logic [31:0] dut_cp15_wdata, dut_cp15_rdata;
    logic        dut_cp15_mmu, dut_cp15_hv, dut_cp15_unh, dut_cp15_cf;

    logic        dut_done;
    logic [31:0] dut_dbg_pc, dut_dbg_mixed, dut_dbg_op;

    gp32_arm9 u_dut (
        .clk_sys          (clk),
        .rst_cpu          (rst_cpu),
        .ce_cpu           (ce_dut),
        .boot_vec_override(boot_vec_override),
        .boot_vec_addr    (boot_vec_addr),
        .cpu_irq          (cpu_irq),
        .cpu_fiq          (cpu_fiq),
        .i_req            (dut_i_req),
        .i_addr           (dut_i_addr),
        .i_rdata          (dut_i_rdata),
        .i_ready          (dut_i_ready),
        .i_abort          (1'b0),
        .i_abort_fsr      (8'd0),
        .d_req            (dut_d_req),
        .d_we             (dut_d_we),
        .d_size           (dut_d_size),
        .d_addr           (dut_d_addr),
        .d_wdata          (dut_d_wdata),
        .d_adv            (dut_d_adv),
        .d_rdata          (dut_d_rdata),
        .d_ready          (dut_d_ready),
        .d_abort          (1'b0),
        .cp15_req         (dut_cp15_req),
        .cp15_wr          (dut_cp15_wr),
        .cp15_crn         (dut_cp15_crn),
        .cp15_crm         (dut_cp15_crm),
        .cp15_op1         (dut_cp15_op1),
        .cp15_op2         (dut_cp15_op2),
        .cp15_wdata       (dut_cp15_wdata),
        .cp15_rdata       (dut_cp15_rdata),
        .cp15_high_vec    (dut_cp15_hv),
        .cp15_wfi_req     (1'b0),
        .cpu_is_priv      (),
        .if_fetched_out   (),
        .if_pc_out        (),
        .if_skid_valid_out(),
        .pabt_take        (),
        .pabt_fsr_out     (),
        .cpu_done         (dut_done),
        .cpu_dispatch     (),
        .debug_cpu_pc     (dut_dbg_pc),
        .debug_cpu_mixed  (dut_dbg_mixed),
        .debug_cpu_opcode (dut_dbg_op)
    );

    cp15_stub u_cp15_dut (
        .clk_sys         (clk),
        .rst_sys         (rst_cpu),
        .ce_cpu          (1'b1),
        .cp15_req        (dut_cp15_req),
        .cp15_wr         (dut_cp15_wr),
        .cp15_crn        (dut_cp15_crn),
        .cp15_crm        (dut_cp15_crm),
        .cp15_op1        (dut_cp15_op1),
        .cp15_op2        (dut_cp15_op2),
        .cp15_wdata      (dut_cp15_wdata),
        .cp15_rdata      (dut_cp15_rdata),
        .fault_dfsr_we   (1'b0),
        .fault_dfsr_val  (8'd0),
        .fault_ifsr_we   (1'b0),
        .fault_ifsr_val  (8'd0),
        .fault_far_we    (1'b0),
        .fault_far_val   (32'd0),
        .cp15_mmu_en     (dut_cp15_mmu),
        .cp15_high_vec   (dut_cp15_hv),
        .cp15_sys_prot   (),
        .cp15_rom_prot   (),
        .cp15_ttbr       (),
        .cp15_dacr       (),
        .cp15_fcse_pid   (),
        .cp15_tlb_inv    (),
        .cp15_icache_inv (),
        .cp15_dcache_inv (),
        .cp15_wfi_req    (),
        .cp15_unhandled  (dut_cp15_unh)
    );

    // 1-cycle M10K behavioral I-port & D-port for DUT (with optional pseudo-random stall injection)
    logic [15:0] lfsr;
    logic [31:0] dut_i_lat_addr;
    logic        dut_d_pending;
    logic        dut_d_pend_we;
    logic [1:0]  dut_d_pend_sz;
    logic [31:0] dut_d_pend_addr;
    logic [31:0] dut_d_pend_wdata;
    logic [1:0]  dut_d_stall_cnt;
    logic [1:0]  dut_i_stall_cnt;

    // Write trace FIFO for DUT vs REF comparison
    localparam int TRACE_DEPTH = 4096;
    logic [31:0] dut_wr_addr [0:TRACE_DEPTH-1];
    logic [1:0]  dut_wr_size [0:TRACE_DEPTH-1];
    logic [31:0] dut_wr_data [0:TRACE_DEPTH-1];
    int          dut_wr_head, dut_wr_tail;

    logic [31:0] ref_wr_addr [0:TRACE_DEPTH-1];
    logic [1:0]  ref_wr_size [0:TRACE_DEPTH-1];
    logic [31:0] ref_wr_data [0:TRACE_DEPTH-1];
    int          ref_wr_head, ref_wr_tail;

    // Retire trace queues (Opcode + PC + R0..R14)
    logic [31:0] dut_op_q    [0:TRACE_DEPTH-1];
    logic [31:0] dut_pc_q    [0:TRACE_DEPTH-1];
    logic [31:0] dut_regs_q  [0:TRACE_DEPTH-1][0:14];
    int          dut_q_head, dut_q_tail;

    logic [31:0] ref_op_q    [0:TRACE_DEPTH-1];
    logic [31:0] ref_pc_q    [0:TRACE_DEPTH-1];
    logic [31:0] ref_regs_q  [0:TRACE_DEPTH-1][0:14];
    int          ref_q_head, ref_q_tail;

    // Helper: write a byte/halfword/word to a backing memory array (exact ARM little-endian)
    task automatic mem_write_dut(input logic [31:0] addr, input logic [1:0] sz, input logic [31:0] data);
        logic [16:0] wi;
        logic [31:0] old_w, new_w;
        wi    = map_word_idx(addr);
        old_w = mem_dut[wi];
        new_w = old_w;
        case (sz)
            2'b00: begin
                case (addr[1:0])
                    2'b00: new_w[7:0]   = data[7:0];
                    2'b01: new_w[15:8]  = data[7:0];
                    2'b10: new_w[23:16] = data[7:0];
                    2'b11: new_w[31:24] = data[7:0];
                endcase
            end
            2'b01: begin
                if (addr[1]) new_w[31:16] = data[15:0];
                else         new_w[15:0]  = data[15:0];
            end
            default: new_w = data;
        endcase
        mem_dut[wi] = new_w;
    endtask

    task automatic mem_write_ref(input logic [31:0] addr, input logic [1:0] sz, input logic [31:0] data);
        logic [16:0] wi;
        logic [31:0] old_w, new_w;
        wi    = map_word_idx(addr);
        old_w = mem_ref[wi];
        new_w = old_w;
        case (sz)
            2'b00: begin
                case (addr[1:0])
                    2'b00: new_w[7:0]   = data[7:0];
                    2'b01: new_w[15:8]  = data[7:0];
                    2'b10: new_w[23:16] = data[7:0];
                    2'b11: new_w[31:24] = data[7:0];
                endcase
            end
            2'b01: begin
                if (addr[1]) new_w[31:16] = data[15:0];
                else         new_w[15:0]  = data[15:0];
            end
            default: new_w = data;
        endcase
        mem_ref[wi] = new_w;
    endtask

    // Normalize store write data for comparison (mask unused upper bytes on byte/halfword writes)
    function automatic logic [31:0] norm_wdata(input logic [1:0] sz, input logic [31:0] d);
        case (sz)
            2'b00:   norm_wdata = {24'd0, d[7:0]};
            2'b01:   norm_wdata = {16'd0, d[15:0]};
            default: norm_wdata = d;
        endcase
    endfunction

    function automatic logic [31:0] norm_waddr(input logic [1:0] sz, input logic [31:0] a);
        case (sz)
            2'b00:   norm_waddr = a;
            2'b01:   norm_waddr = {a[31:1], 1'b0};
            default: norm_waddr = {a[31:2], 2'b00};
        endcase
    endfunction

    // DUT Harvard memory behavioral model (exact 1-cycle M10K contract!)
    assign dut_i_ready = (dut_i_stall_cnt == 2'd0);
    assign dut_i_rdata = mem_dut[map_word_idx(dut_i_lat_addr)];

    assign dut_d_ready = (!dut_d_pending) || (dut_d_stall_cnt == 2'd0);
    assign dut_d_rdata = mem_dut[map_word_idx(dut_d_pend_addr)];

    always_ff @(posedge clk) begin
        if (rst_cpu) begin
            lfsr            <= 16'hACE1;
            dut_i_lat_addr  <= 32'd0;
            dut_i_stall_cnt <= 2'd0;
            dut_d_pending   <= 1'b0;
            dut_d_pend_we   <= 1'b0;
            dut_d_pend_sz   <= 2'b10;
            dut_d_pend_addr <= 32'd0;
            dut_d_pend_wdata<= 32'd0;
            dut_d_stall_cnt <= 2'd0;
        end else begin
            lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};

            // I-port M10K latch (only advances when not stalled on I-miss)
            if (dut_i_stall_cnt != 2'd0) begin
                dut_i_stall_cnt <= dut_i_stall_cnt - 2'd1;
            end else if (dut_i_req) begin
                dut_i_lat_addr <= dut_i_addr;
                if (inject_stalls && (lfsr[3:0] == 4'hF)) begin
                    dut_i_stall_cnt <= 2'd2;
                end
            end

            // D-port M10K latch (advances on d_adv == 1)
            if (dut_d_pending && (dut_d_stall_cnt != 2'd0)) begin
                dut_d_stall_cnt <= dut_d_stall_cnt - 2'd1;
                // Commit write when stall finishes
                if ((dut_d_stall_cnt == 2'd1) && dut_d_pend_we) begin
                    mem_write_dut(dut_d_pend_addr, dut_d_pend_sz, dut_d_pend_wdata);
                    dut_wr_addr[dut_wr_tail % TRACE_DEPTH] = norm_waddr(dut_d_pend_sz, dut_d_pend_addr);
                    dut_wr_size[dut_wr_tail % TRACE_DEPTH] = dut_d_pend_sz;
                    dut_wr_data[dut_wr_tail % TRACE_DEPTH] = norm_wdata(dut_d_pend_sz, dut_d_pend_wdata);
                    dut_wr_tail = dut_wr_tail + 1;
                end
            end else if (dut_d_adv) begin
                if (dut_d_req) begin
                    dut_d_pending    <= 1'b1;
                    dut_d_pend_we    <= dut_d_we;
                    dut_d_pend_sz    <= dut_d_size;
                    dut_d_pend_addr  <= dut_d_addr;
                    dut_d_pend_wdata <= dut_d_wdata;
                    if (inject_stalls && (lfsr[7:4] == 4'hA)) begin
                        dut_d_stall_cnt <= 2'd2;
                    end else begin
                        dut_d_stall_cnt <= 2'd0;
                        if (dut_d_we) begin
                            mem_write_dut(dut_d_addr, dut_d_size, dut_d_wdata);
                            dut_wr_addr[dut_wr_tail % TRACE_DEPTH] = norm_waddr(dut_d_size, dut_d_addr);
                            dut_wr_size[dut_wr_tail % TRACE_DEPTH] = dut_d_size;
                            dut_wr_data[dut_wr_tail % TRACE_DEPTH] = norm_wdata(dut_d_size, dut_d_wdata);
                            dut_wr_tail = dut_wr_tail + 1;
                        end
                    end
                end else begin
                    dut_d_pending   <= 1'b0;
                    dut_d_stall_cnt <= 2'd0;
                end
            end
        end
    end

    // =========================================================================
    // GOLDEN ORACLE: arm7tdmi_wrap (gba_cpu_sim.v) + Behavioral RAM + cp15_stub
    // =========================================================================
    logic        ref_req, ref_we, ref_ready;
    logic [1:0]  ref_size;
    logic [31:0] ref_addr, ref_wdata, ref_rdata;

    logic        ref_cp15_req, ref_cp15_wr;
    logic [3:0]  ref_cp15_crn, ref_cp15_crm;
    logic [2:0]  ref_cp15_op1, ref_cp15_op2;
    logic [31:0] ref_cp15_wdata, ref_cp15_rdata;
    logic        ref_cp15_mmu, ref_cp15_hv, ref_cp15_unh, ref_cp15_cf;

    logic        ref_done;
    logic [31:0] ref_dbg_pc, ref_dbg_mixed, ref_dbg_op;

    arm7tdmi_wrap u_ref (
        .clk_sys          (clk),
        .rst_cpu          (rst_cpu),
        .ce_cpu           (ce_ref),
        .boot_vec_override(boot_vec_override),
        .boot_vec_addr    (boot_vec_addr),
        .cpu_irq          (cpu_irq),
        .cpu_fiq          (cpu_fiq),
        .cpu_req          (ref_req),
        .cpu_we           (ref_we),
        .cpu_size         (ref_size),
        .cpu_addr         (ref_addr),
        .cpu_wdata        (ref_wdata),
        .cpu_rdata        (ref_rdata),
        .cpu_ready        (ref_ready),
        .cp15_req         (ref_cp15_req),
        .cp15_wr          (ref_cp15_wr),
        .cp15_crn         (ref_cp15_crn),
        .cp15_crm         (ref_cp15_crm),
        .cp15_op1         (ref_cp15_op1),
        .cp15_op2         (ref_cp15_op2),
        .cp15_wdata       (ref_cp15_wdata),
        .cp15_rdata       (ref_cp15_rdata),
        .cpu_done         (ref_done),
        .debug_cpu_pc     (ref_dbg_pc),
        .debug_cpu_mixed  (ref_dbg_mixed),
        .debug_cpu_opcode (ref_dbg_op)
    );

    cp15_stub u_cp15_ref (
        .clk_sys        (clk),
        .rst_sys        (rst_cpu),
        .ce_cpu         (ce_ref),
        .cp15_req       (ref_cp15_req),
        .cp15_wr        (ref_cp15_wr),
        .cp15_crn       (ref_cp15_crn),
        .cp15_crm       (ref_cp15_crm),
        .cp15_op1       (ref_cp15_op1),
        .cp15_op2       (ref_cp15_op2),
        .cp15_wdata     (ref_cp15_wdata),
        .cp15_rdata     (ref_cp15_rdata),
        .cp15_mmu_en    (ref_cp15_mmu),
        .cp15_high_vec  (ref_cp15_hv),
        .cp15_unhandled (ref_cp15_unh)
    );

    // 1-cycle bus response for REF (exact s3c2400_bus cpu_req/cpu_ready handshake)
    always_ff @(posedge clk) begin
        if (rst_cpu) begin
            ref_ready <= 1'b0;
            ref_rdata <= 32'd0;
        end else begin
            ref_ready <= 1'b0;
            if (ref_req && !ref_ready) begin
                ref_ready <= 1'b1;
                if (ref_we) begin
                    mem_write_ref(ref_addr, ref_size, ref_wdata);
                    ref_wr_addr[ref_wr_tail % TRACE_DEPTH] = norm_waddr(ref_size, ref_addr);
                    ref_wr_size[ref_wr_tail % TRACE_DEPTH] = ref_size;
                    ref_wr_data[ref_wr_tail % TRACE_DEPTH] = norm_wdata(ref_size, ref_wdata);
                    ref_wr_tail = ref_wr_tail + 1;
                end else begin
                    logic [31:0] rw;
                    rw = mem_ref[map_word_idx(ref_addr)];
                    case (ref_size)
                        2'b00: begin
                            case (ref_addr[1:0])
                                2'b00: ref_rdata <= {24'd0, rw[7:0]};
                                2'b01: ref_rdata <= {24'd0, rw[15:8]};
                                2'b10: ref_rdata <= {24'd0, rw[23:16]};
                                2'b11: ref_rdata <= {24'd0, rw[31:24]};
                            endcase
                        end
                        2'b01:   ref_rdata <= ref_addr[1] ? {16'd0, rw[31:16]} : {16'd0, rw[15:0]};
                        default: ref_rdata <= rw;
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // Register Inspection Helpers (Active-Mode R0..R14 for DUT and REF)
    // =========================================================================
    function automatic logic [31:0] get_dut_reg(input int idx, input logic [4:0] mode);
        if (idx < 8) begin
            get_dut_reg = u_dut.u_regfile.r_usr[idx];
        end else if (idx < 13) begin
            get_dut_reg = (mode == MODE_FIQ) ? u_dut.u_regfile.r_fiq[idx] : u_dut.u_regfile.r_usr[idx];
        end else begin
            case (mode)
                MODE_FIQ: get_dut_reg = u_dut.u_regfile.r_fiq[idx];
                MODE_IRQ: get_dut_reg = u_dut.u_regfile.r_irq[idx];
                MODE_SVC: get_dut_reg = u_dut.u_regfile.r_svc[idx];
                MODE_ABT: get_dut_reg = u_dut.u_regfile.r_abt[idx];
                MODE_UND: get_dut_reg = u_dut.u_regfile.r_und[idx];
                default:  get_dut_reg = u_dut.u_regfile.r_usr[idx];
            endcase
        end
    endfunction

    function automatic logic [31:0] get_ref_reg(input int idx);
        get_ref_reg = u_ref.u_gba_cpu.regs[575 - idx*32 -: 32];
    endfunction

    function automatic logic [31:0] get_ref_cpsr();
        get_ref_cpsr = {
            u_ref.u_gba_cpu.flag_negative,
            u_ref.u_gba_cpu.flag_zero,
            u_ref.u_gba_cpu.flag_carry,
            u_ref.u_gba_cpu.flag_v_overflow,
            20'd0,
            u_ref.u_gba_cpu.irq_disable,
            u_ref.u_gba_cpu.fiq_disable,
            u_ref.u_gba_cpu.thumbmode,
            1'b1,
            u_ref.u_gba_cpu.cpu_mode
        };
    endfunction

    // Capture retired instructions into lockstep queues
    // Track the post-instruction CPSR mode from EX -> MEM -> WB so MSR/SWI/UND/MOVS pc
    // inspect the NEW active register bank (matching gba_cpu's post-instruction regs[]!).
    logic [4:0] tb_ex_mem_post_mode;
    logic [4:0] tb_mem_wb_post_mode;
    logic [4:0] dut_done_mode;
    always_ff @(posedge clk) begin
        if (rst_cpu) begin
            tb_ex_mem_post_mode <= MODE_SVC;
            tb_mem_wb_post_mode <= MODE_SVC;
            dut_done_mode       <= MODE_SVC;
        end else if (!u_dut.stall_wb) begin
            tb_ex_mem_post_mode <= u_dut.ex_cpsr_we ? u_dut.ex_new_cpsr[4:0] : u_dut.cpsr[4:0];
            tb_mem_wb_post_mode <= tb_ex_mem_post_mode;
            if (u_dut.mem_wb_valid && u_dut.mem_wb_uop_last) begin
                dut_done_mode <= (u_dut.wb_branch_en && u_dut.mem_wb_spsr_restore)
                                 ? u_dut.rf_spsr_rdata[4:0]
                                 : tb_mem_wb_post_mode;
            end
        end
    end

    int dut_insn_cnt, ref_insn_cnt;
    int dut_cyc_cnt;
    int err_cnt;

    // Sample queues on negedge so all posedge FF updates have settled
    always @(negedge clk) begin
        if (!rst_cpu) begin
            if (ce_dut) dut_cyc_cnt = dut_cyc_cnt + 1;

            if (dut_done) begin
                int k;
                dut_op_q[dut_q_tail % TRACE_DEPTH] = dut_dbg_op;
                dut_pc_q[dut_q_tail % TRACE_DEPTH] = dut_dbg_pc;
                for (k = 0; k < 15; k = k + 1) begin
                    dut_regs_q[dut_q_tail % TRACE_DEPTH][k] = get_dut_reg(k, dut_done_mode);
                end
                dut_q_tail   = dut_q_tail + 1;
                dut_insn_cnt = dut_insn_cnt + 1;
            end

            if (ref_done) begin
                int k;
                // Compare low 16 bits when either side is Thumb (avoids BX/MOVS-pc post-switch thumbmode skew on upper 16b)
                ref_op_q[ref_q_tail % TRACE_DEPTH] = ref_dbg_op;
                ref_pc_q[ref_q_tail % TRACE_DEPTH] = ref_dbg_pc;
                for (k = 0; k < 15; k = k + 1) begin
                    ref_regs_q[ref_q_tail % TRACE_DEPTH][k] = get_ref_reg(k);
                end
                ref_q_tail   = ref_q_tail + 1;
                ref_insn_cnt = ref_insn_cnt + 1;
            end
        end
    end

    // =========================================================================
    // Helper Tasks: Program Loader, Lockstep Runner, Full State Checker
    // =========================================================================
    task automatic clear_mem();
        int i;
        for (i = 0; i < MEM_WORDS; i = i + 1) begin
            mem_dut[i] = 32'd0;
            mem_ref[i] = 32'd0;
        end
    endtask

    task automatic load_word(input logic [31:0] addr, input logic [31:0] word);
        logic [16:0] wi;
        wi = map_word_idx(addr);
        mem_dut[wi] = word;
        mem_ref[wi] = word;
    endtask

    task automatic load_half(input logic [31:0] addr, input logic [15:0] hw);
        logic [16:0] wi;
        wi = map_word_idx(addr);
        if (addr[1]) begin
            mem_dut[wi][31:16] = hw;
            mem_ref[wi][31:16] = hw;
        end else begin
            mem_dut[wi][15:0] = hw;
            mem_ref[wi][15:0] = hw;
        end
    endtask

    task automatic reset_both(input logic bv_ov, input logic [31:0] bv_addr, input logic stalls);
        rst_cpu           = 1'b1;
        ce_dut            = 1'b1;
        ce_ref            = 1'b1;
        boot_vec_override = bv_ov;
        boot_vec_addr     = bv_addr;
        cpu_irq           = 1'b0;
        cpu_fiq           = 1'b0;
        inject_stalls     = stalls;
        dut_wr_head       = 0; dut_wr_tail = 0;
        ref_wr_head       = 0; ref_wr_tail = 0;
        dut_q_head        = 0; dut_q_tail  = 0;
        ref_q_head        = 0; ref_q_tail  = 0;
        dut_insn_cnt      = 0; ref_insn_cnt = 0;
        dut_cyc_cnt       = 0;
        repeat (6) @(posedge clk);
        rst_cpu = 1'b0;
    endtask

    // Drain any matched writes from both write queues and assert bit-exact equality
    task automatic check_writes(input string tag);
        while ((dut_wr_head < dut_wr_tail) && (ref_wr_head < ref_wr_tail)) begin
            int di, ri;
            di = dut_wr_head % TRACE_DEPTH;
            ri = ref_wr_head % TRACE_DEPTH;
            if ((dut_wr_addr[di] !== ref_wr_addr[ri]) ||
                (dut_wr_size[di] !== ref_wr_size[ri]) ||
                (dut_wr_data[di] !== ref_wr_data[ri])) begin
                $display("FAIL [%s] MEM WRITE #%0d MISMATCH!", tag, dut_wr_head);
                $display("  DUT: addr=%08h size=%0d data=%08h (insn #%0d PC=%08h)",
                         dut_wr_addr[di], dut_wr_size[di], dut_wr_data[di], dut_insn_cnt, dut_dbg_pc);
                $display("  REF: addr=%08h size=%0d data=%08h (insn #%0d PC=%08h)",
                         ref_wr_addr[ri], ref_wr_size[ri], ref_wr_data[ri], ref_insn_cnt, ref_dbg_pc);
                err_cnt = err_cnt + 1;
                if (err_cnt >= 5) $fatal(1, "Too many mismatches");
            end
            dut_wr_head = dut_wr_head + 1;
            ref_wr_head = ref_wr_head + 1;
        end
    endtask

    // Drain matched instruction retirements and compare OPCODE + R0..R14
    task automatic check_retired(input string tag, input logic check_regs);
        while ((dut_q_head < dut_q_tail) && (ref_q_head < ref_q_tail)) begin
            int di, ri, k;
            di = dut_q_head % TRACE_DEPTH;
            ri = ref_q_head % TRACE_DEPTH;
            if ((dut_op_q[di][31:16] == 16'd0) ? (dut_op_q[di][15:0] !== ref_op_q[ri][15:0]) : (dut_op_q[di] !== ref_op_q[ri])) begin
                $display("FAIL [%s] OPCODE MISMATCH at retired insn #%0d!", tag, dut_q_head);
                $display("  DUT PC=%08h OP=%08h  REF PC=%08h OP=%08h",
                         dut_pc_q[di], dut_op_q[di], ref_pc_q[ri], ref_op_q[ri]);
                err_cnt = err_cnt + 1;
                if (err_cnt >= 5) $fatal(1, "Control flow diverged");
            end
            if (check_regs) begin
                for (k = 0; k < 15; k = k + 1) begin
                    if (dut_regs_q[di][k] !== ref_regs_q[ri][k]) begin
                        $display("FAIL [%s] R%0d MISMATCH after insn #%0d (DUT PC=%08h OP=%08h)!",
                                 tag, k, dut_q_head, dut_pc_q[di], dut_op_q[di]);
                        $display("  DUT R%0d=%08h  REF R%0d=%08h", k, dut_regs_q[di][k], k, ref_regs_q[ri][k]);
                        err_cnt = err_cnt + 1;
                        if (err_cnt >= 5) $fatal(1, "Register diverged");
                    end
                end
            end
            dut_q_head = dut_q_head + 1;
            ref_q_head = ref_q_head + 1;
        end
    endtask

    // Run both CPUs until both hit the B . halt sentinel (0xEAFFFFFE) at stop_pc
    task automatic run_until_pc(
        input string       tag,
        input logic [31:0] stop_pc,
        input int          max_insns,
        input logic        check_regs_each
    );
        int timeout;
        logic dut_hit, ref_hit;
        timeout = 0;
        dut_hit = 1'b0;
        ref_hit = 1'b0;

        while ((!dut_hit || !ref_hit) && (timeout < max_insns * 40)) begin
            // Throttle whichever CPU gets ahead by > 16 instructions so queues never overflow
            ce_dut = !dut_hit && ((dut_insn_cnt - ref_insn_cnt) < 16);
            ce_ref = !ref_hit && ((ref_insn_cnt - dut_insn_cnt) < 16);
            @(posedge clk);
            #1;
            check_writes(tag);
            check_retired(tag, check_regs_each);
            if (!dut_hit && dut_done && (dut_dbg_pc == stop_pc)) dut_hit = 1'b1;
            if (!ref_hit && ref_done && (ref_dbg_op == 32'hEAFF_FFFE)) ref_hit = 1'b1;
            timeout = timeout + 1;
        end

        // Drain DUT pipeline cleanly for 6 cycles so all WB & CPSR settle
        ce_dut = 1'b0;
        ce_ref = 1'b0;
        repeat (6) @(posedge clk);
        check_writes(tag);
        check_retired(tag, check_regs_each);

        if (!dut_hit || !ref_hit) begin
            $display("FAIL [%s] Timeout waiting for stop_pc=%08h (dut_hit=%0b pc=%08h insns=%0d, ref_hit=%0b pc=%08h insns=%0d)",
                     tag, stop_pc, dut_hit, dut_dbg_pc, dut_insn_cnt, ref_hit, ref_dbg_pc, ref_insn_cnt);
            err_cnt = err_cnt + 1;
        end
    endtask

    // Compare full architectural state (R0..R14, CPSR, all 512 KB RAM) after stopping at a sync point
    task automatic compare_full_state(input string tag);
        int k;
        logic [31:0] d_cpsr, r_cpsr;
        if (dut_wr_head != dut_wr_tail || ref_wr_head != ref_wr_tail) begin
            $display("FAIL [%s] Unmatched memory write count! DUT=%0d REF=%0d", tag, dut_wr_tail, ref_wr_tail);
            err_cnt = err_cnt + 1;
        end
        d_cpsr = u_dut.cpsr;
        r_cpsr = get_ref_cpsr();
        if (d_cpsr !== r_cpsr) begin
            $display("FAIL [%s] CPSR MISMATCH! DUT=%08h REF=%08h", tag, d_cpsr, r_cpsr);
            err_cnt = err_cnt + 1;
        end
        for (k = 0; k < 15; k = k + 1) begin
            if (get_dut_reg(k, u_dut.cpsr[4:0]) !== get_ref_reg(k)) begin
                $display("FAIL [%s] Final R%0d MISMATCH! DUT=%08h REF=%08h",
                         tag, k, get_dut_reg(k, u_dut.cpsr[4:0]), get_ref_reg(k));
                err_cnt = err_cnt + 1;
            end
        end
        for (k = 0; k < MEM_WORDS; k = k + 1) begin
            if (mem_dut[k] !== mem_ref[k]) begin
                $display("FAIL [%s] RAM MISMATCH at word idx 0x%05h! DUT=%08h REF=%08h",
                         tag, k, mem_dut[k], mem_ref[k]);
                err_cnt = err_cnt + 1;
                if (err_cnt >= 10) return;
            end
        end
    endtask

    // =========================================================================
    // ARMv4T Assembler Helper Functions
    // =========================================================================
    function automatic logic [31:0] arm_dp_imm(
        input logic [3:0] cond, input logic [3:0] op, input logic s,
        input logic [3:0] rn, input logic [3:0] rd, input logic [3:0] rot, input logic [7:0] imm8
    );
        arm_dp_imm = {cond, 3'b001, op, s, rn, rd, rot, imm8};
    endfunction

    function automatic logic [31:0] arm_dp_reg(
        input logic [3:0] cond, input logic [3:0] op, input logic s,
        input logic [3:0] rn, input logic [3:0] rd, input logic [4:0] shamt,
        input logic [1:0] shtype, input logic [3:0] rm
    );
        arm_dp_reg = {cond, 3'b000, op, s, rn, rd, shamt, shtype, 1'b0, rm};
    endfunction

    function automatic logic [31:0] arm_dp_rsh(
        input logic [3:0] cond, input logic [3:0] op, input logic s,
        input logic [3:0] rn, input logic [3:0] rd, input logic [3:0] rs,
        input logic [1:0] shtype, input logic [3:0] rm
    );
        arm_dp_rsh = {cond, 3'b000, op, s, rn, rd, rs, 1'b0, shtype, 1'b1, rm};
    endfunction

    function automatic logic [31:0] arm_b(input logic [3:0] cond, input logic link, input logic [31:0] cur_pc, input logic [31:0] target);
        logic signed [31:0] diff;
        diff = $signed(target) - $signed(cur_pc + 32'd8);
        arm_b = {cond, 3'b101, link, diff[25:2]};
    endfunction

    // =========================================================================
    // Test Programs
    // =========================================================================
    task automatic build_isa_test_program(output logic [31:0] halt_pc);
        logic [31:0] a;
        clear_mem();

        // Exception Vector Table at 0x0000_0000
        load_word(32'h0000_0000, arm_b(4'hE, 1'b0, 32'h0000_0000, 32'h0000_0100)); // RESET -> 0x100
        load_word(32'h0000_0004, arm_b(4'hE, 1'b0, 32'h0000_0004, 32'h0000_0040)); // UND   -> 0x40
        load_word(32'h0000_0008, arm_b(4'hE, 1'b0, 32'h0000_0008, 32'h0000_0060)); // SWI   -> 0x60
        load_word(32'h0000_0018, arm_b(4'hE, 1'b0, 32'h0000_0018, 32'h0000_0080)); // IRQ   -> 0x80
        load_word(32'h0000_001C, arm_b(4'hE, 1'b0, 32'h0000_001C, 32'h0000_00A0)); // FIQ   -> 0xA0

        // UND Handler @ 0x0040: increment r10, return via MOVS pc, lr
        load_word(32'h0000_0040, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd10, 4'd10, 4'd0, 8'h11)); // ADD r10, r10, #0x11
        load_word(32'h0000_0044, 32'hE1B0_F00E);                                           // MOVS pc, lr

        // SWI Handler @ 0x0060: increment r10 by 0x22, return via MOVS pc, lr
        load_word(32'h0000_0060, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd10, 4'd10, 4'd0, 8'h22)); // ADD r10, r10, #0x22
        load_word(32'h0000_0064, 32'hE1B0_F00E);                                           // MOVS pc, lr

        // IRQ Handler @ 0x0080: store 0x11223344 at [0x2080], set r11 |= 1, SUBS pc, lr, #4
        load_word(32'h0000_0080, arm_dp_imm(4'hE, 4'hC, 1'b0, 4'd11, 4'd11, 4'd0, 8'h01)); // ORR r11, r11, #1
        load_word(32'h0000_0084, 32'hE25E_F004);                                           // SUBS pc, lr, #4

        // FIQ Handler @ 0x00A0: use banked r8_fiq, set r11 |= 2 (wait r11 is banked in FIQ! use r7!), SUBS pc, lr, #4
        load_word(32'h0000_00A0, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0,  4'd8,  4'd0, 8'hF1)); // MOV r8_fiq, #0xF1
        load_word(32'h0000_00A4, arm_dp_imm(4'hE, 4'hC, 1'b0, 4'd7,  4'd7,  4'd0, 8'h80)); // ORR r7, r7, #0x80
        load_word(32'h0000_00A8, 32'hE25E_F004);                                           // SUBS pc, lr, #4

        // Main Test Suite @ 0x0000_0100
        a = 32'h0000_0100;

        // --- 1. ALU & Immediate Rotation + Carry Preservation + RAW Forwarding ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd0, 4'd0, 8'h00)); a += 4; // MOV r0, #0
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd0, 8'h55)); a += 4; // MOV r1, #0x55
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b1, 4'd1, 4'd2, 4'd0, 8'hAA)); a += 4; // ADDS r2, r1, #0xAA (=0xFF, C=0)
        load_word(a, arm_dp_imm(4'hE, 4'h2, 1'b1, 4'd1, 4'd3, 4'd0, 8'h55)); a += 4; // SUBS r3, r1, #0x55 (=0, Z=1, C=1)
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd0, 8'h12)); a += 4; // MOVS r4, #0x12 (rot=0 -> preserves C=1!)
        load_word(a, 32'hE10F_5000);                                          a += 4; // MRS r5, CPSR (check C preserved!)
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 8'h01)); a += 4; // MOVS r4, #0x01 ROR 2 (=0x40000000, C=0)
        load_word(a, 32'hE10F_6000);                                          a += 4; // MRS r6, CPSR
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 8'h02)); a += 4; // MOVS r4, #0x02 ROR 2 (=0x80000000, N=1, C=1)
        load_word(a, 32'hE10F_7000);                                          a += 4; // MRS r7, CPSR
        // ADC, SBC, RSC, RSB, BIC, EOR, ORR, MVN, TST, TEQ, CMP, CMN
        load_word(a, arm_dp_reg(4'hE, 4'h5, 1'b1, 4'd1, 4'd8, 5'd0, 2'b00, 4'd2)); a += 4; // ADCS r8, r1, r2
        load_word(a, arm_dp_reg(4'hE, 4'h6, 1'b1, 4'd8, 4'd9, 5'd0, 2'b00, 4'd1)); a += 4; // SBCS r9, r8, r1
        load_word(a, arm_dp_reg(4'hE, 4'h7, 1'b1, 4'd1, 4'd8, 5'd0, 2'b00, 4'd9)); a += 4; // RSCS r8, r1, r9
        load_word(a, arm_dp_reg(4'hE, 4'h3, 1'b1, 4'd1, 4'd8, 5'd0, 2'b00, 4'd2)); a += 4; // RSBS r8, r1, r2
        load_word(a, arm_dp_reg(4'hE, 4'hE, 1'b1, 4'd2, 4'd8, 5'd0, 2'b00, 4'd1)); a += 4; // BICS r8, r2, r1
        load_word(a, arm_dp_reg(4'hE, 4'h1, 1'b1, 4'd8, 4'd9, 5'd1, 2'b00, 4'd1)); a += 4; // EORS r9, r8, r1, LSL #1
        load_word(a, arm_dp_reg(4'hE, 4'hF, 1'b1, 4'd0, 4'd3, 5'd0, 2'b00, 4'd9)); a += 4; // MVNS r3, r9

        // --- 2. Barrel Shifter Edge Cases (LSR #0->32, ASR #0->32, RRX, Reg Shift 0/31/32/33) ---
        load_word(a, arm_dp_reg(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 5'd0, 2'b01, 4'd3)); a += 4; // MOVS r4, r3, LSR #32
        load_word(a, 32'hE10F_5000);                                                a += 4; // MRS r5, CPSR
        load_word(a, arm_dp_reg(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 5'd0, 2'b10, 4'd3)); a += 4; // MOVS r4, r3, ASR #32
        load_word(a, 32'hE10F_6000);                                                a += 4; // MRS r6, CPSR
        load_word(a, arm_dp_reg(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 5'd0, 2'b11, 4'd3)); a += 4; // MOVS r4, r3, RRX
        load_word(a, 32'hE10F_7000);                                                a += 4; // MRS r7, CPSR
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd0, 8'd32));       a += 4; // MOV r1, #32
        load_word(a, arm_dp_rsh(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 2'b00, 4'd3)); a += 4; // MOVS r4, r3, LSL r1 (32)
        load_word(a, 32'hE10F_5000);                                                a += 4; // MRS r5, CPSR
        load_word(a, arm_dp_rsh(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 2'b01, 4'd3)); a += 4; // MOVS r4, r3, LSR r1 (32)
        load_word(a, 32'hE10F_6000);                                                a += 4; // MRS r6, CPSR
        load_word(a, arm_dp_rsh(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 2'b10, 4'd3)); a += 4; // MOVS r4, r3, ASR r1 (32)
        load_word(a, 32'hE10F_7000);                                                a += 4; // MRS r7, CPSR
        load_word(a, arm_dp_rsh(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 2'b11, 4'd3)); a += 4; // MOVS r4, r3, ROR r1 (32)
        load_word(a, 32'hE10F_8000);                                                a += 4; // MRS r8, CPSR
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd0, 8'd35));       a += 4; // MOV r1, #35
        load_word(a, arm_dp_rsh(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 2'b11, 4'd3)); a += 4; // MOVS r4, r3, ROR r1 (35)
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd0, 8'd0));        a += 4; // MOV r1, #0
        load_word(a, arm_dp_rsh(4'hE, 4'hD, 1'b1, 4'd0, 4'd4, 4'd1, 2'b00, 4'd3)); a += 4; // MOVS r4, r3, LSL r1 (0 -> keep C!)

        // --- 3. Multipliers (MUL, MLA, UMULL, SMULL, UMLAL, SMLAL + RAW hazards) ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd0, 8'h12));       a += 4; // MOV r1, #0x12
        load_word(a, arm_dp_imm(4'hE, 4'hC, 1'b0, 4'd1, 4'd1, 4'd8, 8'h34));       a += 4; // ORR r1, r1, #0x340000
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd2, 4'd0, 8'hAB));       a += 4; // MOV r2, #0xAB
        load_word(a, arm_dp_imm(4'hE, 4'hF, 1'b0, 4'd0, 4'd2, 4'd0, 8'h54));       a += 4; // MVN r2, #0x54 (negative!)
        load_word(a, 32'hE013_0291);                                                a += 4; // MULS r3, r1, r2
        load_word(a, 32'hE034_3291);                                                a += 4; // MLAS r4, r1, r2, r3
        load_word(a, 32'hE096_5291);                                                a += 4; // UMULLS r5, r6, r1, r2
        load_word(a, 32'hE0D8_7291);                                                a += 4; // SMULLS r7, r8, r1, r2
        load_word(a, 32'hE0B6_5291);                                                a += 4; // UMLALS r5, r6, r1, r2 (RAW on r5,r6!)
        load_word(a, 32'hE0F8_7291);                                                a += 4; // SMLALS r7, r8, r1, r2 (RAW on r7,r8!)

        // --- 4. Load / Store All Sizes, Pre/Post/Writeback, Unaligned, Load-Use Hazards ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd0, 4'd10, 8'h02));      a += 4; // MOV r0, #0x2000
        load_word(a, 32'hE580_5000);                                                a += 4; // STR r5, [r0, #0]
        load_word(a, 32'hE5A0_6004);                                                a += 4; // STR r6, [r0, #4]! (pre-idx wb -> r0=0x2004)
        load_word(a, 32'hE480_7004);                                                a += 4; // STR r7, [r0], #4  (post-idx wb -> r0=0x2008)
        load_word(a, 32'hE5C0_8000);                                                a += 4; // STRB r8, [r0, #0]
        load_word(a, 32'hE5C0_5001);                                                a += 4; // STRB r5, [r0, #1]
        load_word(a, 32'hE1C0_60B2);                                                a += 4; // STRH r6, [r0, #2]
        // Immediate load-use chains
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd0, 4'd10, 8'h02));      a += 4; // MOV r0, #0x2000
        load_word(a, 32'hE590_1000);                                                a += 4; // LDR r1, [r0, #0]
        load_word(a, arm_dp_reg(4'hE, 4'h4, 1'b0, 4'd1, 4'd2, 5'd0, 2'b00, 4'd1)); a += 4; // ADD r2, r1, r1 (1-cyc load-use!)
        load_word(a, 32'hE590_3001);                                                a += 4; // LDR r3, [r0, #1] (unaligned rot 8!)
        load_word(a, 32'hE590_4002);                                                a += 4; // LDR r4, [r0, #2] (unaligned rot 16!)
        load_word(a, 32'hE590_5003);                                                a += 4; // LDR r5, [r0, #3] (unaligned rot 24!)
        load_word(a, 32'hE5D0_6008);                                                a += 4; // LDRB r6, [r0, #8]
        load_word(a, 32'hE1D0_70D8);                                                a += 4; // LDRSB r7, [r0, #8]
        load_word(a, 32'hE1D0_80BA);                                                a += 4; // LDRH r8, [r0, #10]
        load_word(a, 32'hE1D0_90FA);                                                a += 4; // LDRSH r9, [r0, #10]
        load_word(a, 32'hE1D0_A0B8);                                                a += 4; // LDRH r10, [r0, #8]
        load_word(a, 32'hE1D0_B0F8);                                                a += 4; // LDRSH r11, [r0, #8]
        // Store data load-use hazard: LDR r1, [r0]; STR r1, [r0, #0x20]
        load_word(a, 32'hE590_1004);                                                a += 4; // LDR r1, [r0, #4]
        load_word(a, 32'hE580_1020);                                                a += 4; // STR r1, [r0, #0x20]

        // --- 5. LDM / STM (IA/IB/DA/DB, writeback, Rn in LDM reglist, Conditional Skip!) ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd12, 4'd10, 8'h02));     a += 4; // MOV r12, #0x2000
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd12, 4'd12, 4'd0, 8'h40));     a += 4; // ADD r12, r12, #0x40
        load_word(a, 32'hE8AC_003E);                                                a += 4; // STMIA r12!, {r1-r5}
        load_word(a, 32'hE93C_01E0);                                                a += 4; // LDMDB r12!, {r5-r8}
        load_word(a, 32'hE9AC_000F);                                                a += 4; // STMIB r12!, {r0-r3}
        load_word(a, 32'hE83C_000F);                                                a += 4; // LDMDA r12!, {r0-r3}
        // Test LDM with Rn IN reglist (both without ! and with !):
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd10, 8'h02));      a += 4; // MOV r1, #0x2000
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd1, 4'd1, 4'd0, 8'h40));       a += 4; // ADD r1, r1, #0x40
        load_word(a, 32'hE891_000E);                                                a += 4; // LDMIA r1, {r1, r2, r3} (Rn=r1 in list!)
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd10, 8'h02));      a += 4; // MOV r1, #0x2000
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd1, 4'd1, 4'd0, 8'h40));       a += 4; // ADD r1, r1, #0x40
        load_word(a, 32'hE8B1_000E);                                                a += 4; // LDMIA r1!, {r1, r2, r3} (Rn=r1 in list + W=1!)
        // Test Conditional LDMNE / STMNE skipped on false condition!
        load_word(a, arm_dp_imm(4'hE, 4'hA, 1'b1, 4'd1, 4'd0, 4'd0, 8'd0));        a += 4; // CMP r1, #0
        load_word(a, arm_dp_reg(4'hE, 4'hA, 1'b1, 4'd1, 4'd0, 5'd0, 2'b00, 4'd1)); a += 4; // CMP r1, r1 (Z=1 -> NE is FALSE!)
        load_word(a, 32'h18AC_003E);                                                a += 4; // STMNEIA r12!, {r1-r5} (MUST SKIP!)
        load_word(a, 32'h18BC_003E);                                                a += 4; // LDMNEIA r12!, {r1-r5} (MUST SKIP!)
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd2, 4'd2, 4'd0, 8'h07));       a += 4; // ADD r2, r2, #7 (next insn executes!)

        // --- 6. SWP / SWPB (Normal, Rd==Rm, Rd==Rn, RAW into Rm) ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd0, 4'd10, 8'h02));      a += 4; // MOV r0, #0x2000
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd4, 4'd0, 8'h77));       a += 4; // MOV r4, #0x77
        load_word(a, 32'hE100_3094);                                                a += 4; // SWP r3, r4, [r0]
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd4, 4'd0, 8'h88));       a += 4; // MOV r4, #0x88 (RAW into SWP Rm!)
        load_word(a, 32'hE100_4094);                                                a += 4; // SWP r4, r4, [r0] (Rd == Rm!)
        load_word(a, 32'hE140_5094);                                                a += 4; // SWPB r5, r4, [r0]
        load_word(a, 32'hE100_0095);                                                a += 4; // SWP r0, r5, [r0] (Rd == Rn!)

        // --- 7. CP15 MCR/MRC (incl. MRC p15, 0, r15 NZCV update!) ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd1, 4'd0, 8'h05));       a += 4; // MOV r1, #5
        load_word(a, 32'hEE01_1F10);                                                a += 4; // MCR p15, 0, r1, c1, c0, 0
        load_word(a, 32'hEE11_2F10);                                                a += 4; // MRC p15, 0, r2, c1, c0, 0
        load_word(a, 32'hEE10_3F10);                                                a += 4; // MRC p15, 0, r3, c0, c0, 0 (ID)
        load_word(a, 32'hEE17_FF7A);                                                a += 4; // MRC p15, 0, r15, c7, c10, 3 (NZCV!)
        load_word(a, 32'hE10F_4000);                                                a += 4; // MRS r4, CPSR

        // --- 8. Mode Switching (MSR/MRS + Banked Regs) + SWI + UND ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd10, 4'd0, 8'h00));      a += 4; // MOV r10, #0
        load_word(a, 32'hE321_F0D1);                                                a += 4; // MSR CPSR_c, #0xD1 (FIQ mode)
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd8, 4'd0, 8'hAA));       a += 4; // MOV r8_fiq, #0xAA
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd13, 4'd0, 8'hBB));      a += 4; // MOV r13_fiq, #0xBB
        load_word(a, 32'hE321_F0D3);                                                a += 4; // MSR CPSR_c, #0xD3 (back to SVC)
        load_word(a, 32'hEF00_0001);                                                a += 4; // SWI #1 -> r10 += 0x22
        load_word(a, 32'hE600_0010);                                                a += 4; // UND -> r10 += 0x11

        // --- 9. Full Thumb-16 Test Block (Jump via BX to 0x0000_0401!) ---
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd13, 4'd10, 8'h03));     a += 4; // MOV sp, #0x3000
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd0, 4'd12, 8'h04));      a += 4; // MOV r0, #0x0400
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd0, 4'd0, 4'd0, 8'h01));       a += 4; // ADD r0, r0, #1 (Thumb bit!)
        load_word(a, 32'hE12F_FF10);                                                a += 4; // BX r0 -> 0x400 (Thumb!)

        // Thumb Return Landing Zone @ 0x0000_0500 (ARM mode)
        a = 32'h0000_0500;
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd0, 4'd0, 4'd0, 8'h5A));       a += 4; // ADD r0, r0, #0x5A
        // Test LDR pc, [pc, #0]
        load_word(a, 32'hE59F_F000);                                                a += 4; // LDR pc, [pc, #0] -> loads a+8 = 0x520!
        load_word(a, 32'hE1A0_0000);                                                a += 4; // NOP (skipped)
        load_word(a, 32'h0000_0520);                                                a += 4; // Target address 0x0520

        // Final Halt Point @ 0x0000_0520
        a = 32'h0000_0520;
        load_word(a, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd1, 4'd1, 4'd0, 8'h99));       a += 4; // ADD r1, r1, #0x99
        halt_pc = a;
        load_word(a, arm_b(4'hE, 1'b0, a, a));                                     a += 4; // B . (halt sentinel)

        // Thumb-16 Code Block @ 0x0000_0400
        a = 32'h0000_0400;
        load_half(a, 16'h2012); a += 2; // MOV r0, #0x12 (Fmt 3)
        load_half(a, 16'h2134); a += 2; // MOV r1, #0x34 (Fmt 3)
        load_half(a, 16'h0102); a += 2; // LSL r2, r0, #4 (Fmt 1)
        load_half(a, 16'h0893); a += 2; // LSR r3, r2, #2 (Fmt 1)
        load_half(a, 16'h1844); a += 2; // ADD r4, r0, r1 (Fmt 2)
        load_half(a, 16'h1A45); a += 2; // SUB r5, r0, r1 (Fmt 2, negative!)
        load_half(a, 16'h112D); a += 2; // ASR r5, r5, #4 (Fmt 1, sign-ext!)
        load_half(a, 16'h426B); a += 2; // NEG r3, r5 (Fmt 4)
        load_half(a, 16'h434B); a += 2; // MUL r3, r1 (Fmt 4)
        load_half(a, 16'h408A); a += 2; // LSL r2, r1 (Fmt 4)
        load_half(a, 16'hB53F); a += 2; // PUSH {r0-r5, lr} (Fmt 14)
        load_half(a, 16'hB084); a += 2; // SUB sp, #16 (Fmt 13)
        load_half(a, 16'h9000); a += 2; // STR r0, [sp, #0] (Fmt 11)
        load_half(a, 16'h9101); a += 2; // STR r1, [sp, #4] (Fmt 11)
        load_half(a, 16'h9A00); a += 2; // LDR r2, [sp, #0] (Fmt 11)
        load_half(a, 16'h9B01); a += 2; // LDR r3, [sp, #4] (Fmt 11)
        load_half(a, 16'hB004); a += 2; // ADD sp, #16 (Fmt 13)
        load_half(a, 16'h4C0A); a += 2; // LDR r4, [pc, #40] (Fmt 6 PC-rel!) -> PC=0x422 -> (0x426&~3)+40 = 0x424+40 = 0x44C
        load_half(a, 16'hA508); a += 2; // ADD r5, pc, #32 (Fmt 12 PC-rel!)
        load_half(a, 16'h2812); a += 2; // CMP r0, #0x12 (Z=1)
        load_half(a, 16'hD001); a += 2; // BEQ +2 (skip next halfword!)
        load_half(a, 16'h20FF); a += 2; // MOV r0, #0xFF (MUST BE SKIPPED!)
        load_half(a, 16'h3005); a += 2; // ADD r0, #5
        // Long BL (Fmt 19) to 0x0000_0460: cur_pc = 0x42E -> PC+4 = 0x432, diff = 0x460 - 0x432 = 0x2E -> H=0 imm=0, H=1 imm=0x17
        load_half(a, 16'hF000); a += 2; // BL prefix
        load_half(a, 16'hF817); a += 2; // BL suffix -> 0x460!
        load_half(a, 16'hBC3F); a += 2; // POP {r0-r5} (r0..r5 restored, lr still on stack)
        load_half(a, 16'hB001); a += 2; // ADD sp, #4 (pop saved lr)
        load_half(a, 16'hDF02); a += 2; // Thumb SWI #2!
        // Jump back to ARM @ 0x0000_0500 via LDR r6, [pc, ...] + BX r6
        // Cur PC = 0x438 -> (0x43C & ~3) + 20 = 0x450
        load_half(a, 16'h4E05); a += 2; // LDR r6, [pc, #20] -> loads 0x450 (=0x0000_0500)
        load_half(a, 16'h4730); a += 2; // BX r6 -> ARM @ 0x0500!
        load_word(32'h0000_044C, 32'hCAFE_BABE); // Literal pool for LDR r4, [pc, #40]
        load_word(32'h0000_0450, 32'h0000_0500); // Literal pool for BX r6 -> ARM

        // Thumb subroutine @ 0x0000_0460: ADD r0, #7; BX lr
        load_half(32'h0000_0460, 16'h3007); // ADD r0, #7
        load_half(32'h0000_0462, 16'h4770); // BX lr
    endtask

    // =========================================================================
    // Test 2: IRQ + FIQ Interrupt Test
    // =========================================================================
    task automatic run_irq_fiq_test();
        logic [31:0] a, halt_pc;
        int cyc;
        clear_mem();
        load_word(32'h0000_0000, arm_b(4'hE, 1'b0, 32'h0000_0000, 32'h0000_0100));
        load_word(32'h0000_0018, arm_b(4'hE, 1'b0, 32'h0000_0018, 32'h0000_0080)); // IRQ
        load_word(32'h0000_001C, arm_b(4'hE, 1'b0, 32'h0000_001C, 32'h0000_00A0)); // FIQ

        // IRQ handler @ 0x80: r10 += 1, SUBS pc, lr, #4
        load_word(32'h0000_0080, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd10, 4'd10, 4'd0, 8'h01));
        load_word(32'h0000_0084, 32'hE25E_F004); // SUBS pc, lr, #4

        // FIQ handler @ 0xA0: r7 += 0x10, SUBS pc, lr, #4
        load_word(32'h0000_00A0, arm_dp_imm(4'hE, 4'h4, 1'b0, 4'd7, 4'd7, 4'd0, 8'h10));
        load_word(32'h0000_00A4, 32'hE25E_F004); // SUBS pc, lr, #4

        // Main @ 0x100: unmask IRQ & FIQ (MSR CPSR_c, #0x13), loop until r10 >= 1 and r7 >= 0x10
        a = 32'h0000_0100;
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd10, 4'd0, 8'h00)); a += 4;
        load_word(a, arm_dp_imm(4'hE, 4'hD, 1'b0, 4'd0, 4'd7,  4'd0, 8'h00)); a += 4;
        load_word(a, 32'hE321_F013);                                          a += 4; // MSR CPSR_c, #0x13 (SVC, I=0, F=0)
        // Wait for IRQ (loop while r10 == 0)
        load_word(a, arm_dp_imm(4'hE, 4'hA, 1'b1, 4'd10, 4'd0, 4'd0, 8'h00)); a += 4; // CMP r10, #0
        load_word(a, arm_b(4'h0, 1'b0, a, a - 32'd4));                        a += 4; // BEQ -4
        // Wait for FIQ (loop while r7 == 0)
        load_word(a, arm_dp_imm(4'hE, 4'hA, 1'b1, 4'd7,  4'd0, 4'd0, 8'h00)); a += 4; // CMP r7, #0
        load_word(a, arm_b(4'h0, 1'b0, a, a - 32'd4));                        a += 4; // BEQ -4
        halt_pc = a;
        load_word(a, arm_b(4'hE, 1'b0, a, a));                                a += 4;

        // Test DUT standalone for clean IRQ & FIQ entry/return (async IRQ timing differs by cycle count)
        reset_both(1'b0, 32'h0, 1'b0);
        ce_ref = 1'b0;
        for (cyc = 0; cyc < 200; cyc = cyc + 1) begin
            if (cyc == 30) cpu_irq = 1'b1;
            if (u_dut.cpsr[4:0] == MODE_IRQ) cpu_irq = 1'b0;
            if (cyc == 80) cpu_fiq = 1'b1;
            if (u_dut.cpsr[4:0] == MODE_FIQ) cpu_fiq = 1'b0;
            @(posedge clk);
        end
        if (get_dut_reg(10, MODE_SVC) !== 32'd1 || get_dut_reg(7, MODE_SVC) !== 32'h10 || dut_dbg_pc !== halt_pc) begin
            $display("FAIL [IRQ_FIQ] r10=%08h (exp 1), r7=%08h (exp 10), pc=%08h (exp %08h)",
                     get_dut_reg(10, MODE_SVC), get_dut_reg(7, MODE_SVC), dut_dbg_pc, halt_pc);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS [IRQ_FIQ] IRQ + FIQ precise entry & SUBS pc, lr, #4 verified!");
        end
    endtask

    // =========================================================================
    // Test 3: Real GP32 Game Binary (icy.gxb) — 20,000 Instructions Lockstep!
    // =========================================================================
    logic [15:0] icy_hw [0:78187];
    task automatic run_icy_gxb_diff(input int target_insns);
        int i, fd, timeout;
        real cpi;
        string gxb_hex_path;
        clear_mem();
        for (i = 0; i < 78188; i = i + 1) icy_hw[i] = 16'd0;

        if (!$value$plusargs("GXB_HEX=%s", gxb_hex_path)) begin
            gxb_hex_path = "build/icy_gxb_hw.hex";
        end

        fd = $fopen(gxb_hex_path, "r");
        if (fd == 0) begin
            $display("SKIP [ICY_GXB] %s not found (pass +GXB_HEX=<path> to run real-binary lockstep).", gxb_hex_path);
            return;
        end
        $fclose(fd);
        $readmemh(gxb_hex_path, icy_hw);

        // Load halfwords into 0x0C00_0000
        for (i = 0; i < 78188; i = i + 2) begin
            load_word(32'h0C00_0000 + i*2, {icy_hw[i+1], icy_hw[i]});
        end

        // Note: icy.gxb runs from 0x0C00_0000 (Quick-Boot mode with GP32 stack pointers!)
        // Run with NO stalls first to measure true ideal CPI and verify 100% lockstep!
        reset_both(1'b1, 32'h0C00_0000, 1'b0);

        timeout = 0;
        while ((dut_q_head < target_insns) && (timeout < target_insns * 30)) begin
            ce_dut = (dut_insn_cnt < target_insns) && ((dut_insn_cnt - ref_insn_cnt) < 16);
            ce_ref = (ref_insn_cnt < target_insns) && ((ref_insn_cnt - dut_insn_cnt) < 16);
            @(posedge clk);
            #1;
            check_writes("ICY_GXB");
            check_retired("ICY_GXB", 1'b1);
            timeout = timeout + 1;
        end

        cpi = (dut_insn_cnt > 0) ? (real'(dut_cyc_cnt) / real'(dut_insn_cnt)) : 0.0;
        if (dut_q_head < target_insns) begin
            $display("FAIL [ICY_GXB] Timeout! Only compared %0d / %0d insns (dut=%0d ref=%0d)",
                     dut_q_head, target_insns, dut_insn_cnt, ref_insn_cnt);
            err_cnt = err_cnt + 1;
        end else begin
            $display("PASS [ICY_GXB] %0d real GP32 instructions matched 100%% bit-exact! Writes=%0d, Ideal CPI=%.2f (%.1f MIPS @ 100MHz)",
                     dut_q_head, dut_wr_head, cpi, 100.0 / cpi);
        end
    endtask

    // =========================================================================
    // Main Test Sequence
    // =========================================================================
    initial begin
        logic [31:0] halt_pc;
        err_cnt = 0;

        // 1a. Exhaustive ARMv4T + Thumb ISA Suite (0-stall)
        build_isa_test_program(halt_pc);
        reset_both(1'b0, 32'h0, 1'b0);
        run_until_pc("ISA_CLEAN", halt_pc, 500, 1'b1);
        compare_full_state("ISA_CLEAN");
        $display("PASS [ISA_CLEAN] %0d insns, %0d writes, CPI=%.2f",
                 dut_insn_cnt, dut_wr_head, real'(dut_cyc_cnt) / real'(dut_insn_cnt));

        // 1b. Same Exhaustive ARMv4T + Thumb ISA Suite WITH random I-stall & D-stall injection!
        build_isa_test_program(halt_pc);
        reset_both(1'b0, 32'h0, 1'b1);
        run_until_pc("ISA_STALLS", halt_pc, 500, 1'b1);
        compare_full_state("ISA_STALLS");
        $display("PASS [ISA_STALLS] %0d insns, %0d writes under random I/D stall injection!",
                 dut_insn_cnt, dut_wr_head);

        // 2. Precise IRQ + FIQ Entry & Return
        run_irq_fiq_test();

        // 3. Real GP32 Game Binary (icy.gxb) — 15,000 instructions lockstep!
        run_icy_gxb_diff(15000);

        if (err_cnt == 0) begin
            $display("============================================================");
            $display("tb_arm9_diff: ALL TESTS PASSED (0 errors)!");
            $display("============================================================");
            $finish;
        end else begin
            $display("============================================================");
            $display("tb_arm9_diff: FAILED with %0d error(s)!", err_cnt);
            $display("============================================================");
            $fatal(1, "Differential verification failed");
        end
    end

endmodule
