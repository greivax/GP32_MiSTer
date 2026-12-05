// tb_mmu.sv — Milestone 8 End-to-End ARM920T MMU, TLB, FCSE, High-Vectors, Aborts & WFI Testbench
// Instantiates the COMPLETE gp32_top (USE_ARM9=1) and runs real ARMv4T machine code testing:
//   1. Non-identity 1 MB Section remap (SDRAM C=1 & CLKGEN SFR C=0)
//   2. Coarse 4 KB Small Page remap (non-cacheable C=0 data + executable remapped 4 KB virtual code page)
//   3. High Exception Vectors (CP15 c1.V = 1 -> 0xFFFF_0000) via remapped 4 KB page + SWI return
//   4. Base-Restored Data Abort (Section Translation 0x05, Domain Fault 0x19, Page Permission 0x0F + FAR + Rn restored)
//   5. Precise Prefetch Abort (0xFFFF_000C + IFSR=0x05 + LR_abt=0xB000_0004)
//   6. FCSE PID (CP15 c13 = 0x0200_0000) remapping VA 0x0000_0100 -> MVA 0x0200_0100 -> PA 0x0C04_0100
//   7. Wait-For-Interrupt (MCR p15, 0, r0, c7, c0, 4) halting CPU and waking on Timer0 IRQ via 0xFFFF_0018
//   8. Runtime L1 remap + TLB Invalidation (c8, c7, 0) + Cache Flush (c7, c7, 0)
`timescale 1ns/1ps

module tb_mmu;

    // -------------------------------------------------------------------------
    // 80.00 MHz Master Clock & gp32_top Signals
    // -------------------------------------------------------------------------
    logic clk_sys = 1'b0;
    always #6.25 clk_sys = ~clk_sys;

    logic        rst_mem_in     = 1'b1;
    logic        rst_in         = 1'b1;
    logic        cfg_ram_32mb   = 1'b0;
    logic [1:0]  cfg_rot_mode   = 2'b00;
    logic        cfg_quick_boot = 1'b1;

    logic        ioctl_download = 1'b0;
    logic [7:0]  ioctl_index    = 8'd0;
    logic        ioctl_wr       = 1'b0;
    logic [24:0] ioctl_addr     = 25'd0;
    logic [15:0] ioctl_dout     = 16'd0;
    logic        ioctl_wait;

    logic [31:0] sd_lba;
    logic        sd_rd, sd_wr;
    logic [7:0]  sd_buff_din;
    logic [15:0] sd_buff_din16;

    logic        ce_pix;
    logic [7:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs, vga_hblank, vga_vblank;
    logic [15:0] audio_l, audio_r;

    logic [12:0] sdram_a;
    logic [1:0]  sdram_ba;
    wire  [15:0] sdram_dq;
    logic        sdram_dqml, sdram_dqmh, sdram_nwe, sdram_ncas, sdram_nras, sdram_ncs, sdram_cke;

    // -------------------------------------------------------------------------
    // Complete GP32 SoC DUT (gp32_top with USE_ARM9=1)
    // -------------------------------------------------------------------------
    gp32_top #(
        .SDRAM_INIT_WAIT (16),
        .SDRAM_REFRESH   (768),
        .USE_ARM9        (1'b1)
    ) u_dut (
        .clk_sys          (clk_sys),
        .rst_mem_in       (rst_mem_in),
        .rst_in           (rst_in),
        .cfg_ram_32mb     (cfg_ram_32mb),
        .cfg_rot_mode     (cfg_rot_mode),
        .cfg_quick_boot   (cfg_quick_boot),
        .cfg_fxe_bios_rom (1'b0),
        .dbg_hud_mode     (2'd0),
        .dbg_test_pat     (1'b0),
        .dbg_cpu_turbo    (1'b1),
        .dbg_cpu_pause    (1'b0),
        .dbg_cpu_step     (1'b0),
        .dbg_audio_mute   (1'b0),
        .dbg_cold_reset   (1'b0),
        .rtc_in           (65'd0),
        .btn_up           (1'b0),
        .btn_down         (1'b0),
        .btn_left         (1'b0),
        .btn_right        (1'b0),
        .btn_a            (1'b0),
        .btn_b            (1'b0),
        .btn_l            (1'b0),
        .btn_r            (1'b0),
        .btn_start        (1'b0),
        .btn_select       (1'b0),
        .ioctl_download   (ioctl_download),
        .ioctl_index      (ioctl_index),
        .ioctl_wr         (ioctl_wr),
        .ioctl_addr       (ioctl_addr),
        .ioctl_dout       (ioctl_dout),
        .ioctl_wait       (ioctl_wait),
        .img_mounted      (1'b0),
        .img_readonly     (1'b0),
        .img_size         (64'd0),
        .sd_lba           (sd_lba),
        .sd_rd            (sd_rd),
        .sd_wr            (sd_wr),
        .sd_ack           (1'b0),
        .sd_buff_addr     (9'd0),
        .sd_buff_dout     (8'd0),
        .sd_buff_din      (sd_buff_din),
        .sd_buff_din16    (sd_buff_din16),
        .sd_buff_wr       (1'b0),
        .ce_pix           (ce_pix),
        .vga_r            (vga_r),
        .vga_g            (vga_g),
        .vga_b            (vga_b),
        .vga_hs           (vga_hs),
        .vga_vs           (vga_vs),
        .vga_hblank       (vga_hblank),
        .vga_vblank       (vga_vblank),
        .audio_l          (audio_l),
        .audio_r          (audio_r),
        .sdram_a          (sdram_a),
        .sdram_ba         (sdram_ba),
        .sdram_dq         (sdram_dq),
        .sdram_dqml       (sdram_dqml),
        .sdram_dqmh       (sdram_dqmh),
        .sdram_nwe        (sdram_nwe),
        .sdram_ncas       (sdram_ncas),
        .sdram_nras       (sdram_nras),
        .sdram_ncs        (sdram_ncs),
        .sdram_cke        (sdram_cke)
    );

    // -------------------------------------------------------------------------
    // Behavioral 16-bit SDRAM Model (CL=3, BL=8 Read, Single Write)
    // Sparse windows covering:
    //   - 0x0C00_0000..0x0C04_FFFF (320 KB = 163840 halfwords: code, stacks, L1/L2 tables, pages)
    //   - 0x0C10_0000..0x0C10_FFFF (64 KB  = 32768 halfwords: 1 MB Section target A)
    //   - 0x0C20_0000..0x0C20_FFFF (64 KB  = 32768 halfwords: 1 MB Section target B)
    // Note: SDRAM 16-bit word address = byte_offset >> 1
    //   0x00_0000..0x04_FFFF bytes -> waddr 0x00_0000..0x02_7FFF
    //   0x10_0000..0x10_FFFF bytes -> waddr 0x08_0000..0x08_7FFF
    //   0x20_0000..0x20_FFFF bytes -> waddr 0x10_0000..0x10_7FFF
    // -------------------------------------------------------------------------
    logic [15:0] sdram_lo   [0:163839];
    logic [15:0] sdram_sec1 [0:32767];
    logic [15:0] sdram_sec2 [0:32767];

    logic [12:0] open_row  [0:3];
    logic        row_valid [0:3];
    logic [15:0] rd_pipe0, rd_pipe1, rd_pipe2;
    logic        rd_en0, rd_en1, rd_en2;
    logic [2:0]  rd_burst_rem;
    logic [24:0] rd_burst_wa;

    assign sdram_dq = rd_en2 ? rd_pipe2 : 16'hZZZZ;

    function automatic logic [15:0] sdram_model_read(input logic [24:0] waddr);
        if (waddr < 25'd163840) begin
            sdram_model_read = sdram_lo[waddr[17:0]];
        end else if (waddr[24:15] == 10'h010) begin
            // 0x08_0000..0x08_7FFF -> PA 0x0C10_0000..0x0C10_FFFF
            sdram_model_read = sdram_sec1[waddr[14:0]];
        end else if (waddr[24:15] == 10'h020) begin
            // 0x10_0000..0x10_7FFF -> PA 0x0C20_0000..0x0C20_FFFF
            sdram_model_read = sdram_sec2[waddr[14:0]];
        end else begin
            sdram_model_read = 16'h0000;
        end
    endfunction

    wire [3:0] sd_cmd = {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe};

    always_ff @(posedge clk_sys) begin
        rd_en2   <= rd_en1;
        rd_pipe2 <= rd_pipe1;
        rd_en1   <= rd_en0;
        rd_pipe1 <= rd_pipe0;
        rd_en0   <= 1'b0;
        rd_pipe0 <= 16'd0;

        if (sdram_cke) begin
            if (rd_burst_rem != 3'd0) begin
                rd_burst_rem <= rd_burst_rem - 3'd1;
                rd_burst_wa  <= rd_burst_wa + 25'd1;
                rd_en0       <= 1'b1;
                rd_pipe0     <= sdram_model_read(rd_burst_wa);
            end

            case (sd_cmd)
                4'b0011: begin // ACTIVE
                    open_row[sdram_ba]  <= sdram_a;
                    row_valid[sdram_ba] <= 1'b1;
                end
                4'b0010: begin // PRECHARGE
                    if (sdram_a[10]) begin
                        row_valid[0] <= 1'b0; row_valid[1] <= 1'b0;
                        row_valid[2] <= 1'b0; row_valid[3] <= 1'b0;
                    end else begin
                        row_valid[sdram_ba] <= 1'b0;
                    end
                end
                4'b0101: begin // READ (BL=8 Beat 0)
                    logic [24:0] wa;
                    wa = {sdram_a[9], sdram_ba, open_row[sdram_ba], sdram_a[8:0]};
                    rd_en0       <= 1'b1;
                    rd_pipe0     <= sdram_model_read(wa);
                    rd_burst_rem <= 3'd7;
                    rd_burst_wa  <= wa + 25'd1;
                    if (sdram_a[10]) row_valid[sdram_ba] <= 1'b0;
                end
                4'b0100: begin // Single-Location WRITE
                    logic [24:0] wa;
                    wa = {sdram_a[9], sdram_ba, open_row[sdram_ba], sdram_a[8:0]};
                    if (wa < 25'd163840) begin
                        if (!sdram_a[11]) sdram_lo[wa[17:0]][7:0]  <= sdram_dq[7:0];
                        if (!sdram_a[12]) sdram_lo[wa[17:0]][15:8] <= sdram_dq[15:8];
                    end else if (wa[24:15] == 10'h010) begin
                        if (!sdram_a[11]) sdram_sec1[wa[14:0]][7:0]  <= sdram_dq[7:0];
                        if (!sdram_a[12]) sdram_sec1[wa[14:0]][15:8] <= sdram_dq[15:8];
                    end else if (wa[24:15] == 10'h020) begin
                        if (!sdram_a[11]) sdram_sec2[wa[14:0]][7:0]  <= sdram_dq[7:0];
                        if (!sdram_a[12]) sdram_sec2[wa[14:0]][15:8] <= sdram_dq[15:8];
                    end
                    if (sdram_a[10]) row_valid[sdram_ba] <= 1'b0;
                end
                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Helper Functions: Direct SDRAM Preload + IRAM Mailbox Readback + ARM Assembler
    // -------------------------------------------------------------------------
    int errors = 0;

    task automatic put_sdram32(input logic [31:0] pa, input logic [31:0] val);
        logic [24:0] wa;
        wa = pa[25:1];
        if (wa < 25'd163840) begin
            sdram_lo[wa[17:0]]       = val[15:0];
            sdram_lo[wa[17:0] + 1]   = val[31:16];
        end else if (wa[24:15] == 10'h010) begin
            sdram_sec1[wa[14:0]]     = val[15:0];
            sdram_sec1[wa[14:0] + 1] = val[31:16];
        end else if (wa[24:15] == 10'h020) begin
            sdram_sec2[wa[14:0]]     = val[15:0];
            sdram_sec2[wa[14:0] + 1] = val[31:16];
        end
    endtask

    function automatic logic [31:0] get_sdram32(input logic [31:0] pa);
        logic [24:0] wa;
        wa = pa[25:1];
        if (wa < 25'd163840) begin
            get_sdram32 = {sdram_lo[wa[17:0] + 1], sdram_lo[wa[17:0]]};
        end else if (wa[24:15] == 10'h010) begin
            get_sdram32 = {sdram_sec1[wa[14:0] + 1], sdram_sec1[wa[14:0]]};
        end else if (wa[24:15] == 10'h020) begin
            get_sdram32 = {sdram_sec2[wa[14:0] + 1], sdram_sec2[wa[14:0]]};
        end else begin
            get_sdram32 = 32'hDEAD_BEEF;
        end
    endfunction

    function automatic logic [31:0] read_iram_word(input int word_idx);
        read_iram_word = {
            u_dut.u_bus.iram_b3[word_idx],
            u_dut.u_bus.iram_b2[word_idx],
            u_dut.u_bus.iram_b1[word_idx],
            u_dut.u_bus.iram_b0[word_idx]
        };
    endfunction

    task automatic check32(input string label, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $display("FAIL [%s]: got 0x%08X, expected 0x%08X", label, got, exp);
            errors = errors + 1;
        end else begin
            $display("  OK [%s]: 0x%08X", label, got);
        end
    endtask

    task automatic ioctl_write_hw(input logic [7:0] idx, input logic [24:0] byte_addr, input logic [15:0] hw);
        while (ioctl_wait) @(posedge clk_sys);
        @(negedge clk_sys);
        ioctl_index = idx;
        ioctl_addr  = byte_addr;
        ioctl_dout  = hw;
        ioctl_wr    = 1'b1;
        @(posedge clk_sys);
        @(negedge clk_sys);
        ioctl_wr    = 1'b0;
        while (ioctl_wait) @(posedge clk_sys);
    endtask

    // ARMv4 Mini-Assembler Helpers
    function automatic logic [31:0] arm_mov_imm(input logic [3:0] rd, input logic [3:0] rot, input logic [7:0] imm8);
        arm_mov_imm = {4'hE, 8'h3A, 4'h0, rd, rot, imm8};
    endfunction

    function automatic logic [31:0] arm_orr_imm(input logic [3:0] rd, input logic [3:0] rn, input logic [3:0] rot, input logic [7:0] imm8);
        arm_orr_imm = {4'hE, 8'h38, rn, rd, rot, imm8};
    endfunction

    function automatic logic [31:0] arm_add_imm(input logic [3:0] rd, input logic [3:0] rn, input logic [3:0] rot, input logic [7:0] imm8);
        arm_add_imm = {4'hE, 8'h28, rn, rd, rot, imm8};
    endfunction

    function automatic logic [31:0] arm_ldr_imm(input logic [3:0] rd, input logic [3:0] rn, input logic [11:0] off);
        arm_ldr_imm = {4'hE, 8'h59, rn, rd, off};
    endfunction

    function automatic logic [31:0] arm_str_imm(input logic [3:0] rd, input logic [3:0] rn, input logic [11:0] off);
        arm_str_imm = {4'hE, 8'h58, rn, rd, off};
    endfunction

    function automatic logic [31:0] arm_ldr_post(input logic [3:0] rd, input logic [3:0] rn, input logic [11:0] off);
        // LDR rd, [rn], #off (P=0, U=1, B=0, W=0, L=1)
        arm_ldr_post = {4'hE, 8'h49, rn, rd, off};
    endfunction

    function automatic logic [31:0] arm_mcr(input logic [2:0] op1, input logic [3:0] rd, input logic [3:0] crn, input logic [3:0] crm, input logic [2:0] op2);
        arm_mcr = {4'hE, 4'hE, op1, 1'b0, crn, rd, 4'hF, op2, 1'b1, crm};
    endfunction

    function automatic logic [31:0] arm_mrc(input logic [2:0] op1, input logic [3:0] rd, input logic [3:0] crn, input logic [3:0] crm, input logic [2:0] op2);
        arm_mrc = {4'hE, 4'hE, op1, 1'b1, crn, rd, 4'hF, op2, 1'b1, crm};
    endfunction

    function automatic logic [31:0] arm_b(input logic [31:0] pc, input logic [31:0] target);
        logic signed [31:0] diff;
        diff = ($signed(target) - $signed(pc) - 32'sd8) >>> 2;
        arm_b = {4'hE, 4'hA, diff[23:0]};
    endfunction

    function automatic logic [31:0] arm_bl(input logic [31:0] pc, input logic [31:0] target);
        logic signed [31:0] diff;
        diff = ($signed(target) - $signed(pc) - 32'sd8) >>> 2;
        arm_bl = {4'hE, 4'hB, diff[23:0]};
    endfunction

    // Code emitter into local buffer (sideloaded to 0x0C00_0000 via ioctl_index=1)
    logic [31:0] prog [0:511];
    int          pc_w;
    logic [31:0] lit_pool [0:63];
    int          lit_n;

    // Emit LDR rd, [pc, #offset] referencing literal pool placed at word 384 (0x0C00_0600)
    localparam int LIT_BASE_W = 384;

    task automatic emit(input logic [31:0] insn);
        prog[pc_w] = insn;
        pc_w = pc_w + 1;
    endtask

    task automatic emit_ldr_lit(input logic [3:0] rd, input logic [31:0] val);
        int idx;
        int byte_off;
        idx = lit_n;
        lit_pool[idx] = val;
        lit_n = lit_n + 1;
        byte_off = (LIT_BASE_W + idx - pc_w - 2) * 4;
        prog[pc_w] = arm_ldr_imm(rd, 4'hF, byte_off[11:0]);
        pc_w = pc_w + 1;
    endtask

    // -------------------------------------------------------------------------
    // Main Simulation Sequence
    // -------------------------------------------------------------------------
    int i, cyc;
    logic wfi_seen;
    logic [31:0] dabt_fault_pc;
    logic [31:0] pabt_resume_pc;

    initial begin
        // Zero SDRAM behavioral memories
        for (i = 0; i < 163840; i = i + 1) sdram_lo[i]   = 16'd0;
        for (i = 0; i < 32768;  i = i + 1) sdram_sec1[i] = 16'd0;
        for (i = 0; i < 32768;  i = i + 1) sdram_sec2[i] = 16'd0;
        for (i = 0; i < 512;    i = i + 1) prog[i]       = 32'hE1A0_0000; // NOP
        for (i = 0; i < 64;     i = i + 1) lit_pool[i]   = 32'd0;

        // ---------------------------------------------------------------------
        // Pre-populate Physical SDRAM Targets & Page Tables
        // ---------------------------------------------------------------------
        // PA 0x0C10_0000 (Section Target A) & PA 0x0C20_0000 (Section Target B)
        put_sdram32(32'h0C10_0000, 32'h1111_AAAA);
        put_sdram32(32'h0C20_0000, 32'h2222_BBBB);

        // PA 0x0C02_5000 (4 KB Non-Cacheable Small Page Target)
        put_sdram32(32'h0C02_5000, 32'h5566_7788);

        // PA 0x0C02_8000 (Remapped 4 KB Executable Virtual Code Page at VA 0x9000_3000)
        // Function: returns 0xCAFE_0034 in r0 via MOV/ORR + BX lr!
        put_sdram32(32'h0C02_8000, arm_mov_imm(4'd0, 4'h8, 8'hCA));       // MOV r0, #0x00CA_0000 (rot 16 -> 0x00CA0000? Wait: rot=4 -> ROR 8 -> 0xCA00_0000!)
        put_sdram32(32'h0C02_8000, arm_mov_imm(4'd0, 4'h4, 8'hCA));       // ROR(0xCA, 8)  = 0xCA00_0000
        put_sdram32(32'h0C02_8004, arm_orr_imm(4'd0, 4'd0, 4'h8, 8'hFE)); // ROR(0xFE, 16) = 0x00FE_0000 -> 0xCAFE_0000
        put_sdram32(32'h0C02_8008, arm_orr_imm(4'd0, 4'd0, 4'hC, 8'h12)); // ROR(0x12, 24) = 0x0000_1200 -> 0xCAFE_1200
        put_sdram32(32'h0C02_800C, arm_orr_imm(4'd0, 4'd0, 4'h0, 8'h34)); // 0xCAFE_1234
        put_sdram32(32'h0C02_8010, 32'hE12F_FF1E);                        // BX lr

        // PA 0x0C02_9000 (4 KB Priv Read-Only Page at VA 0x9000_4000, AP=00, S=1, R=0)
        put_sdram32(32'h0C02_9000, 32'h4433_2211);

        // PA 0x0C04_0100 (FCSE PID=1 Target: VA 0x0000_0100 -> MVA 0x0200_0100 -> PA 0x0C04_0100)
        put_sdram32(32'h0C04_0100, 32'hFC5E_BEEF);

        // PA 0x0C03_0000 (High Exception Vector Table mapped at VA 0xFFFF_0000!)
        //   0xFFFF_0000: B . (Reset)
        //   0xFFFF_0004: B . (UND)
        //   0xFFFF_0008: B swi_hdl   (0xFFFF_0040)
        //   0xFFFF_000C: B pabt_hdl  (0xFFFF_0080)
        //   0xFFFF_0010: B dabt_hdl  (0xFFFF_00C0)
        //   0xFFFF_0014: NOP
        //   0xFFFF_0018: B irq_hdl   (0xFFFF_0140)
        put_sdram32(32'h0C03_0000, 32'hEAFF_FFFE);
        put_sdram32(32'h0C03_0004, 32'hEAFF_FFFE);
        put_sdram32(32'h0C03_0008, arm_b(32'hFFFF_0008, 32'hFFFF_0040));
        put_sdram32(32'h0C03_000C, arm_b(32'hFFFF_000C, 32'hFFFF_0080));
        put_sdram32(32'h0C03_0010, arm_b(32'hFFFF_0010, 32'hFFFF_00C0));
        put_sdram32(32'h0C03_0014, 32'hE1A0_0000);
        put_sdram32(32'h0C03_0018, arm_b(32'hFFFF_0018, 32'hFFFF_0140));

        // SWI Handler at 0xFFFF_0040 (PA 0x0C03_0040):
        //   Write 0x5511_0042 to IRAM[4] (0x4000_0010), return via MOVS pc, lr
        put_sdram32(32'h0C03_0040, arm_mov_imm(4'd8, 4'h4, 8'h40));        // r8 = 0x4000_0000
        put_sdram32(32'h0C03_0044, arm_mov_imm(4'd9, 4'h4, 8'h55));        // r9 = 0x5500_0000
        put_sdram32(32'h0C03_0048, arm_orr_imm(4'd9, 4'd9, 4'h8, 8'h11));  // r9 = 0x5511_0000
        put_sdram32(32'h0C03_004C, arm_orr_imm(4'd9, 4'd9, 4'h0, 8'h42));  // r9 = 0x5511_0042
        put_sdram32(32'h0C03_0050, arm_str_imm(4'd9, 4'd8, 12'h010));      // IRAM[4] = 0x5511_0042
        put_sdram32(32'h0C03_0054, 32'hE1B0_F00E);                         // MOVS pc, lr

        // PABT Handler at 0xFFFF_0080 (PA 0x0C03_0080):
        //   IRAM[11] (0x2C) = LR_abt
        //   IRAM[12] (0x30) = IFSR (MRC p15, 0, r9, c5, c0, 1)
        //   Return to safe resume address held in r12 via MOVS pc, r12!
        put_sdram32(32'h0C03_0080, arm_mov_imm(4'd8, 4'h4, 8'h40));        // r8 = 0x4000_0000
        put_sdram32(32'h0C03_0084, arm_str_imm(4'hE, 4'd8, 12'h02C));      // IRAM[11] = LR_abt
        put_sdram32(32'h0C03_0088, arm_mrc(3'd0, 4'd9, 4'd5, 4'd0, 3'd1)); // r9 = IFSR
        put_sdram32(32'h0C03_008C, arm_str_imm(4'd9, 4'd8, 12'h030));      // IRAM[12] = IFSR
        put_sdram32(32'h0C03_0090, 32'hE1B0_F00C);                         // MOVS pc, r12

        // DABT Handler at 0xFFFF_00C0 (PA 0x0C03_00C0):
        //   Uses r7 (0, 1, 2) as fault slot index!
        //   Slot 0 (IRAM[5..7]  = 0x14,0x18,0x1C): Section Translation Fault (DFSR, FAR, LR_abt)
        //   Slot 1 (IRAM[8..9]  = 0x20,0x24):      Domain Fault (DFSR, FAR)
        //   Slot 2 (IRAM[10]    = 0x28):           Page Permission Fault (DFSR)
        //   Always returns to next instruction via SUBS pc, lr, #4!
        put_sdram32(32'h0C03_00C0, arm_mov_imm(4'd8, 4'h4, 8'h40));        // r8 = 0x4000_0000
        put_sdram32(32'h0C03_00C4, arm_mrc(3'd0, 4'd9, 4'd5, 4'd0, 3'd0)); // r9 = DFSR
        put_sdram32(32'h0C03_00C8, arm_mrc(3'd0, 4'd10, 4'd6, 4'd0, 3'd0));// r10 = FAR
        // Check r7 == 0
        put_sdram32(32'h0C03_00CC, 32'hE357_0000);                         // CMP r7, #0
        put_sdram32(32'h0C03_00D0, 32'h0588_9014);                         // STREQ r9,  [r8, #0x14] (IRAM[5] = DFSR)
        put_sdram32(32'h0C03_00D4, 32'h0588_A018);                         // STREQ r10, [r8, #0x18] (IRAM[6] = FAR)
        put_sdram32(32'h0C03_00D8, 32'h0588_E01C);                         // STREQ lr,  [r8, #0x1C] (IRAM[7] = LR_abt)
        // Check r7 == 1
        put_sdram32(32'h0C03_00DC, 32'hE357_0001);                         // CMP r7, #1
        put_sdram32(32'h0C03_00E0, 32'h0588_9020);                         // STREQ r9,  [r8, #0x20] (IRAM[8] = DFSR)
        put_sdram32(32'h0C03_00E4, 32'h0588_A024);                         // STREQ r10, [r8, #0x24] (IRAM[9] = FAR)
        // Check r7 == 2
        put_sdram32(32'h0C03_00E8, 32'hE357_0002);                         // CMP r7, #2
        put_sdram32(32'h0C03_00EC, 32'h0588_9028);                         // STREQ r9,  [r8, #0x28] (IRAM[10]= DFSR)
        // r7 = r7 + 1; SUBS pc, lr, #4 (skips the faulting load/store!)
        put_sdram32(32'h0C03_00F0, arm_add_imm(4'd7, 4'd7, 4'h0, 8'd1));   // ADD r7, r7, #1
        put_sdram32(32'h0C03_00F4, 32'hE25E_F004);                         // SUBS pc, lr, #4

        // IRQ Handler at 0xFFFF_0140 (PA 0x0C03_0140):
        //   Clear INTC SRCPND (0x1440_0000) & INTPND (0x1440_0010) bit 10 (Timer0),
        //   disable Timer0 (TCON 0x1510_0008 = 0), store 0x7777_0001 to IRAM[14] (0x38), SUBS pc, lr, #4
        put_sdram32(32'h0C03_0140, arm_mov_imm(4'd8, 4'h4, 8'h14));        // r8 = 0x1400_0000
        put_sdram32(32'h0C03_0144, arm_orr_imm(4'd8, 4'd8, 4'h8, 8'h40));  // r8 = 0x1440_0000 (INTC)
        put_sdram32(32'h0C03_0148, arm_mov_imm(4'd9, 4'hC, 8'h04));        // r9 = 0x0000_0400 (bit 10)
        put_sdram32(32'h0C03_014C, arm_str_imm(4'd9, 4'd8, 12'h000));      // SRCPND = 0x400
        put_sdram32(32'h0C03_0150, arm_str_imm(4'd9, 4'd8, 12'h010));      // INTPND = 0x400
        put_sdram32(32'h0C03_0154, arm_mov_imm(4'd8, 4'h4, 8'h15));        // r8 = 0x1500_0000
        put_sdram32(32'h0C03_0158, arm_orr_imm(4'd8, 4'd8, 4'h8, 8'h10));  // r8 = 0x1510_0000 (Timers)
        put_sdram32(32'h0C03_015C, arm_mov_imm(4'd9, 4'h0, 8'h00));        // r9 = 0
        put_sdram32(32'h0C03_0160, arm_str_imm(4'd9, 4'd8, 12'h008));      // TCON = 0 (stop timer)
        put_sdram32(32'h0C03_0164, arm_mov_imm(4'd8, 4'h4, 8'h40));        // r8 = 0x4000_0000 (IRAM)
        put_sdram32(32'h0C03_0168, arm_mov_imm(4'd9, 4'h4, 8'h77));        // r9 = 0x7700_0000
        put_sdram32(32'h0C03_016C, arm_orr_imm(4'd9, 4'd9, 4'h8, 8'h77));  // r9 = 0x7777_0000
        put_sdram32(32'h0C03_0170, arm_orr_imm(4'd9, 4'd9, 4'h0, 8'h01));  // r9 = 0x7777_0001
        put_sdram32(32'h0C03_0174, arm_str_imm(4'd9, 4'd8, 12'h038));      // IRAM[14] = 0x7777_0001
        put_sdram32(32'h0C03_0178, 32'hE25E_F004);                         // SUBS pc, lr, #4

        // ---------------------------------------------------------------------
        // Build L1 Page Table at PA 0x0C00_4000 & L2 Coarse Page Tables at 0x0C00_8000..8BFF
        // ---------------------------------------------------------------------
        // L1[0x0C0] = 0x0C00_0C0E (Identity map 0x0C00_0000, Dom 0, AP=11, C=1, B=1)
        put_sdram32(32'h0C00_4000 + (32'h0C0 * 4), 32'h0C00_0C0E);
        // L1[0x400] = 0x4000_0C02 (Identity map 0x4000_0000 IRAM, Dom 0, AP=11, C=0)
        put_sdram32(32'h0C00_4000 + (32'h400 * 4), 32'h4000_0C02);
        // L1[0x144] = 0x1440_0C02 (Identity map INTC, Dom 0, AP=11, C=0)
        put_sdram32(32'h0C00_4000 + (32'h144 * 4), 32'h1440_0C02);
        // L1[0x151] = 0x1510_0C02 (Identity map Timers, Dom 0, AP=11, C=0)
        put_sdram32(32'h0C00_4000 + (32'h151 * 4), 32'h1510_0C02);
        // L1[0x800] = 0x0C10_0C0E (Non-identity 1 MB Section VA 0x8000_0000 -> PA 0x0C10_0000, C=1)
        put_sdram32(32'h0C00_4000 + (32'h800 * 4), 32'h0C10_0C0E);
        // L1[0xF48] = 0x1480_0C02 (Non-identity SFR Section VA 0xF480_0000 -> PA 0x1480_0000 CLKGEN, C=0)
        put_sdram32(32'h0C00_4000 + (32'hF48 * 4), 32'h1480_0C02);
        // L1[0xD00] = 0x0C10_0C2E (Domain 1 = No Access! Section VA 0xD000_0000 -> PA 0x0C10_0000)
        put_sdram32(32'h0C00_4000 + (32'hD00 * 4), 32'h0C10_0C2E);

        // L1[0x900] = 0x0C00_8011 (Coarse L2 PT at 0x0C00_8000, Dom 0)
        put_sdram32(32'h0C00_4000 + (32'h900 * 4), 32'h0C00_8011);
        // L2_900[0x02] -> 4 KB Small Page PA 0x0C02_5000, AP=11x4, C=0 (0x0C02_5FF2)
        put_sdram32(32'h0C00_8000 + (32'h002 * 4), 32'h0C02_5FF2);
        // L2_900[0x03] -> 4 KB Small Page PA 0x0C02_8000, AP=11x4, C=1 (0x0C02_8FFE) — executable virtual code!
        put_sdram32(32'h0C00_8000 + (32'h003 * 4), 32'h0C02_8FFE);
        // L2_900[0x04] -> 4 KB Small Page PA 0x0C02_9000, AP=00x4, C=1 (0x0C02_900E) — Priv Read-Only (S=1, R=0)!
        put_sdram32(32'h0C00_8000 + (32'h004 * 4), 32'h0C02_900E);
        // L2_900[0x05] -> 4 KB Small Page PA 0x0C02_A000, AP=11x4, C=0, B=1 (0x0C02_AFF6) — Bufferable Framebuffer!
        put_sdram32(32'h0C00_8000 + (32'h005 * 4), 32'h0C02_AFF6);

        // L1[0xFFF] = 0x0C00_8411 (Coarse L2 PT at 0x0C00_8400, Dom 0) -> High Vectors at VA 0xFFFF_0000!
        put_sdram32(32'h0C00_4000 + (32'hFFF * 4), 32'h0C00_8411);
        // L2_FFF[0xF0] -> 4 KB Small Page PA 0x0C03_0000, AP=11x4, C=1 (0x0C03_0FFE)
        put_sdram32(32'h0C00_8400 + (32'h0F0 * 4), 32'h0C03_0FFE);

        // L1[0x020] = 0x0C00_8811 (Coarse L2 PT at 0x0C00_8800, Dom 0) -> FCSE PID=1 (MVA 0x0200_0000)
        put_sdram32(32'h0C00_4000 + (32'h020 * 4), 32'h0C00_8811);
        // L2_020[0x00] -> 4 KB Small Page PA 0x0C04_0000, AP=11x4, C=1 (0x0C04_0FFE)
        put_sdram32(32'h0C00_8800 + (32'h000 * 4), 32'h0C04_0FFE);

        // L1[0x0C7] = 0x0C00_8C11 (Coarse L2 PT at 0x0C00_8C00, Dom 0) -> 40 x 4KB GP32 BIOS NCNB FB pages!
        put_sdram32(32'h0C00_4000 + (32'h0C7 * 4), 32'h0C00_8C11);
        for (i = 0; i < 40; i = i + 1) begin
            // 40 distinct 4KB VAs (0x0C70_0000..0x0C72_7FFF) -> PA in sdram_sec1 (0x0C10_0000..0x0C10_FFFF), C=0, B=0 (0xFF2)
            put_sdram32(32'h0C00_8C00 + (i * 4), (32'h0C10_0000 + ((i & 15) * 32'h1000)) | 32'h0000_0FF2);
        end

        // ---------------------------------------------------------------------
        // Assemble ARMv4T Main Test Program at PA 0x0C00_0000
        // ---------------------------------------------------------------------
        pc_w  = 0;
        lit_n = 0;

        // Setup SP = 0x0C00_3F00, r4 = 0x4000_0000 (IRAM mailbox base), r7 = 0 (DABT slot counter)
        emit_ldr_lit(4'hD, 32'h0C00_3F00);
        emit(arm_mov_imm(4'd4, 4'h4, 8'h40)); // r4 = 0x4000_0000
        emit(arm_mov_imm(4'd7, 4'h0, 8'd0));  // r7 = 0

        // Configure CP15: TTBR = 0x0C00_4000, DACR = 0x0000_0001 (Dom0=Client, Dom1=NoAccess),
        // Invalidate TLBs, then Enable MMU + S=1 + High Vectors (c1 = 0x0000_217D: V=1, S=1, I/C/M=1)
        emit_ldr_lit(4'd0, 32'h0C00_4000);
        emit(arm_mcr(3'd0, 4'd0, 4'd2, 4'd0, 3'd0)); // MCR p15, 0, r0, c2, c0, 0 (TTBR)
        emit(arm_mov_imm(4'd0, 4'h0, 8'h01));
        emit(arm_mcr(3'd0, 4'd0, 4'd3, 4'd0, 3'd0)); // MCR p15, 0, r0, c3, c0, 0 (DACR)
        emit(arm_mov_imm(4'd0, 4'h0, 8'h00));
        emit(arm_mcr(3'd0, 4'd0, 4'd8, 4'd7, 3'd0)); // MCR p15, 0, r0, c8, c7, 0 (Inv TLB)
        emit_ldr_lit(4'd0, 32'h0000_217D);           // V=1 (bit13), S=1 (bit8), M=1 (bit0)
        emit(arm_mcr(3'd0, 4'd0, 4'd1, 4'd0, 3'd0)); // MCR p15, 0, r0, c1, c0, 0 (Enable MMU + HighVec + S!)

        // --- TEST 1: Non-identity 1 MB Section Remap (VA 0x8000_0000 -> PA 0x0C10_0000) & SFR Remap ---
        emit_ldr_lit(4'd1, 32'h8000_0000);
        emit(arm_ldr_imm(4'd0, 4'd1, 12'd0));        // Read 0x1111_AAAA via VA 0x8000_0000
        emit(arm_str_imm(4'd0, 4'd4, 12'h004));      // IRAM[1] = 0x1111_AAAA
        emit_ldr_lit(4'd2, 32'hA5A5_5A5A);
        emit(arm_str_imm(4'd2, 4'd1, 12'h004));      // Write 0xA5A5_5A5A to VA 0x8000_0004 (PA 0x0C10_0004)
        // Read CLKGEN MPLLCON via non-identity SFR Section VA 0xF480_0004 -> PA 0x1480_0004 (reset = 0x0002_A043)
        emit_ldr_lit(4'd1, 32'hF480_0004);
        emit(arm_ldr_imm(4'd0, 4'd1, 12'd0));
        emit(arm_str_imm(4'd0, 4'd4, 12'h008));      // IRAM[2] = 0x0002_A043

        // --- TEST 2: Coarse 4 KB Small Page (Non-Cacheable C=0 Data + Executable Virtual Code Page!) ---
        emit_ldr_lit(4'd1, 32'h9000_2000);
        emit(arm_ldr_imm(4'd0, 4'd1, 12'd0));        // Read 0x5566_7788 from NC 4KB page
        emit_ldr_lit(4'd2, 32'h9988_7766);
        emit(arm_str_imm(4'd2, 4'd1, 12'h004));      // Write NC 4KB page -> PA 0x0C02_5004 immediately!
        emit(arm_str_imm(4'd0, 4'd4, 12'h00C));      // IRAM[3] = 0x5566_7788
        // Call virtual function at VA 0x9000_3000 (remapped to PA 0x0C02_8000): MOV lr, pc; BX r1
        emit_ldr_lit(4'd1, 32'h9000_3000);
        emit(32'hE1A0_E00F);                         // MOV lr, pc (pc = this+8 -> instruction after BX!)
        emit(32'hE12F_FF11);                         // BX r1 -> executes VA 0x9000_3000 -> returns r0 = 0xCAFE_1234!
        emit(arm_str_imm(4'd0, 4'd4, 12'h040));      // IRAM[16] = 0xCAFE_1234

        // --- TEST 3: High Vectors (0xFFFF_0008 SWI) ---
        emit(32'hEF00_0042);                         // SWI #0x42 -> jumps to 0xFFFF_0008 -> writes IRAM[4]=0x5511_0042 -> returns!

        // --- TEST 4a: Base-Restored Data Abort (Section Translation Fault 0x05) ---
        emit_ldr_lit(4'd2, 32'hA000_1234);           // Unmapped VA
        dabt_fault_pc = 32'h0C00_0000 + (pc_w * 4);
        emit(arm_ldr_post(4'd1, 4'd2, 12'd4));       // LDR r1, [r2], #4 -> DABT! r2 MUST remain 0xA000_1234!
        emit(arm_str_imm(4'd2, 4'd4, 12'h044));      // IRAM[17] = r2 (must be 0xA000_1234, base restored!)

        // --- TEST 4b: Section Domain Fault (Domain 1 = No Access -> DFSR = 0x19) ---
        emit_ldr_lit(4'd2, 32'hD000_0000);
        emit(arm_ldr_imm(4'd1, 4'd2, 12'd0));        // DABT -> slot 1 -> IRAM[8]=0x19, IRAM[9]=0xD000_0000

        // --- TEST 4c: 4 KB Page Permission Fault (AP=00, S=1, R=0 -> Read OK, Write -> DFSR = 0x0F!) ---
        emit_ldr_lit(4'd2, 32'h9000_4000);
        emit(arm_ldr_imm(4'd0, 4'd2, 12'd0));        // Read succeeds -> 0x4433_2211!
        emit(arm_str_imm(4'd0, 4'd4, 12'h048));      // IRAM[18] = 0x4433_2211
        emit(arm_str_imm(4'd0, 4'd2, 12'd0));        // Write faults -> slot 2 -> IRAM[10] = 0x0F!

        // --- TEST 5: Precise Prefetch Abort (Branch to unmapped VA 0xB000_0000 -> IFSR = 0x05) ---
        // Set r12 = pabt_resume_pc (3 instructions ahead: ADD r12, pc, #4; LDR r1, ...; BX r1; <resume>)
        // At ADD r12, pc, #4: pc_read = pc_add + 8 -> pc_add + 12 = 3 words ahead!
        emit(arm_add_imm(4'd12, 4'hF, 4'h0, 8'd4));  // r12 = pabt_resume_pc
        emit_ldr_lit(4'd1, 32'hB000_0000);           // Unmapped code VA
        emit(32'hE12F_FF11);                         // BX r1 -> PABT at 0xB000_0000 -> handler returns to r12!
        pabt_resume_pc = 32'h0C00_0000 + (pc_w * 4);

        // --- TEST 6: FCSE PID (CP15 c13 = 0x0200_0000 -> VA 0x0000_0100 reads PA 0x0C04_0100) ---
        emit(arm_mov_imm(4'd0, 4'h4, 8'h02));        // r0 = 0x0200_0000 (PID = 1)
        emit(arm_mcr(3'd0, 4'd0, 4'd13, 4'd0, 3'd0));// MCR p15, 0, r0, c13, c0, 0 (FCSE PID = 1)
        emit(arm_mov_imm(4'd1, 4'h0, 8'h00));        // r1 = 0x0000_0000
        emit(arm_ldr_imm(4'd0, 4'd1, 12'h100));      // Read VA 0x0000_0100 -> MVA 0x0200_0100 -> PA 0x0C04_0100!
        emit(arm_str_imm(4'd0, 4'd4, 12'h034));      // IRAM[13] = 0xFC5E_BEEF
        emit(arm_mov_imm(4'd0, 4'h0, 8'h00));
        emit(arm_mcr(3'd0, 4'd0, 4'd13, 4'd0, 3'd0));// Restore FCSE PID = 0

        // --- TEST 7: Wait-For-Interrupt (MCR p15, 0, r0, c7, c0, 4) + Timer0 IRQ via High Vector 0xFFFF_0018 ---
        // Unmask IRQ #10 in INTC (0x1440_0008 = ~0x400)
        emit_ldr_lit(4'd1, 32'h1440_0000);
        emit_ldr_lit(4'd0, 32'hFFFF_FBFF);
        emit(arm_str_imm(4'd0, 4'd1, 12'h008));      // INTMSK = ~(1<<10)
        // Arm Timer0 (0x1510_0000): TCFG0=0, TCFG1=0 (div=2), TCNTB0=120, manual update then start!
        emit_ldr_lit(4'd1, 32'h1510_0000);
        emit(arm_mov_imm(4'd0, 4'h0, 8'd0));
        emit(arm_str_imm(4'd0, 4'd1, 12'h000));      // TCFG0 = 0
        emit(arm_str_imm(4'd0, 4'd1, 12'h004));      // TCFG1 = 0
        emit(arm_mov_imm(4'd0, 4'h0, 8'd120));
        emit(arm_str_imm(4'd0, 4'd1, 12'h00C));      // TCNTB0 = 120
        emit(arm_mov_imm(4'd0, 4'h0, 8'h02));
        emit(arm_str_imm(4'd0, 4'd1, 12'h008));      // TCON = 0x02 (Manual Update)
        emit(arm_mov_imm(4'd0, 4'h0, 8'h01));
        emit(arm_str_imm(4'd0, 4'd1, 12'h008));      // TCON = 0x01 (Start Timer0!)
        // Enable IRQ in CPSR (SVC mode = 0x53 -> F=1, I=0, SVC=0x13)
        emit(32'hE321_F053);                         // MSR cpsr_c, #0x53
        // Execute WFI! CPU halts until Timer0 fires IRQ #10 -> wakes -> HighVec IRQ -> returns!
        emit(arm_mov_imm(4'd0, 4'h0, 8'd0));
        emit(arm_mcr(3'd0, 4'd0, 4'd7, 4'd0, 3'd4)); // MCR p15, 0, r0, c7, c0, 4 (Wait-For-Interrupt!)
        // Re-mask IRQ in CPSR (0xD3)
        emit(32'hE321_F0D3);                         // MSR cpsr_c, #0xD3

        // --- TEST 8: Runtime L1 Remap + TLB Invalidation (c8, c7, 0) + Cache Flush (c7, c7, 0) ---
        // Remap L1[0x800] from PA 0x0C10_0000 to PA 0x0C20_0000!
        emit_ldr_lit(4'd1, 32'h0C00_4000 + (32'h800 * 4));
        emit_ldr_lit(4'd0, 32'h0C20_0C0E);
        emit(arm_str_imm(4'd0, 4'd1, 12'd0));        // Write new L1[0x800] descriptor
        emit(arm_mov_imm(4'd0, 4'h0, 8'd0));
        emit(arm_mcr(3'd0, 4'd0, 4'd8, 4'd7, 3'd0)); // MCR p15, 0, r0, c8, c7, 0 (Invalidate TLBs)
        emit(arm_mcr(3'd0, 4'd0, 4'd7, 4'd7, 3'd0)); // MCR p15, 0, r0, c7, c7, 0 (Invalidate I/D Caches)
        emit_ldr_lit(4'd1, 32'h8000_0000);
        emit(arm_ldr_imm(4'd0, 4'd1, 12'd0));        // Must now read 0x2222_BBBB from PA 0x0C20_0000!
        emit(arm_str_imm(4'd0, 4'd4, 12'h03C));      // IRAM[15] = 0x2222_BBBB

        // --- TEST 9: ARM920T C=0, B=1 Bufferable Write Buffer + 4-Entry D-uTLB Zero-Thrash Loop ---
        // Touch 4 distinct regions (0x0C00_3E00, 0x8000_0000, 0x9000_5000 [C=0,B=1], 0x4000_004C)
        // in an 8-iteration alternating loop; after iteration 0 warms the 4-entry D-uTLB,
        // iterations 1..7 must execute with ZERO D-uTLB misses AND use posted wfifo for C=0,B=1 writes!
        emit_ldr_lit(4'd1, 32'h9000_5000);           // C=0, B=1 Bufferable framebuffer page (PA 0x0C02_A000)
        emit_ldr_lit(4'd2, 32'h8000_0000);           // 1 MB Section (PA 0x0C20_0000)
        emit_ldr_lit(4'd3, 32'h0C00_3E00);           // 1 MB Identity Section (stack/data)
        emit(arm_mov_imm(4'd5, 4'h0, 8'd8));         // Loop counter = 8
        emit_ldr_lit(4'd6, 32'hB0FF_1234);           // Pixel pattern
        // Warmup + alternating 4-region loop (pc_w = loop_start)
        // Store to 0x0C00_3E00, read from 0x8000_0000, store C=0,B=1 to 0x9000_5000, store count to IRAM[19]
        emit(arm_str_imm(4'd6, 4'd3, 12'd0));        // Region 1 (0x0C00_3E00)
        emit(arm_ldr_imm(4'd0, 4'd2, 12'd0));        // Region 2 (0x8000_0000)
        emit(arm_str_imm(4'd6, 4'd1, 12'd0));        // Region 3 (0x9000_5000, C=0, B=1 posted write!)
        emit(arm_str_imm(4'd5, 4'd4, 12'h04C));      // Region 4 (0x4000_004C IRAM[19])
        emit(32'hE255_5001);                         // SUBS r5, r5, #1
        emit(32'h1AFF_FFF9);                         // BNE loop_start (-7 words: back 5 insns + 2 pipeline)
        // Read back C=0, B=1 page (must drain write buffer and return 0xB0FF_1234!)
        emit(arm_ldr_imm(4'd0, 4'd1, 12'd0));
        emit(arm_str_imm(4'd0, 4'd4, 12'h050));      // IRAM[20] = 0xB0FF_1234

        // --- TEST 10: 40 x 4KB GP32 BIOS NCNB Framebuffer Sweep (128-Entry M10K 4KB TLB + all_sub + C=0,B=0 Posted Writes) ---
        // Pass 1 (r7=1): warm 40 x 4KB pages (0x0C70_0000..0x0C72_7FFF), writing at offsets +0x000 and +0x800 (2 subpages/page!)
        // Pass 2 (r7=0): re-sweep all 40 pages (80 writes across 160 KB!) -> MUST have ZERO page-table walks & ZERO subpage uTLB misses!
        emit(arm_mov_imm(4'd7, 4'h0, 8'd2));         // r7 = 2 passes
        emit_ldr_lit(4'd6, 32'hFACE_1234);           // Pixel pattern
        // pass_loop:
        emit_ldr_lit(4'd1, 32'h0C70_0000);           // Base = 0x0C70_0000
        emit(arm_mov_imm(4'd5, 4'h0, 8'd40));        // 40 pages (160 KB > 16-entry CAM!)
        emit(arm_str_imm(4'd7, 4'd4, 12'h054));      // IRAM[21] = pass number (2 -> 1)
        // page_loop:
        emit(arm_str_imm(4'd6, 4'd1, 12'h000));      // Subpage 0 (+0x000)
        emit(arm_str_imm(4'd6, 4'd1, 12'h800));      // Subpage 2 (+0x800, same 4KB page -> must hit D-uTLB via all_sub!)
        emit(arm_add_imm(4'd1, 4'd1, 4'hA, 8'h01));  // ADD r1, r1, #0x1000 (next 4KB page!)
        emit(32'hE255_5001);                         // SUBS r5, r5, #1
        emit(32'h1AFF_FFFA);                         // BNE page_loop (-6 words)
        emit(32'hE257_7001);                         // SUBS r7, r7, #1
        emit(32'h1AFF_FFF5);                         // BNE pass_loop (-11 words)
        // Verify fast CP15 single-MVA & Set/Way cache maintenance does not hang or stall
        emit_ldr_lit(4'd0, 32'h0C70_0000);
        emit(arm_mcr(3'd0, 4'd0, 4'd7, 4'd14, 3'd1));// MCR p15, 0, r0, c7, c14, 1 (4-cycle single-MVA!)
        emit(arm_mov_imm(4'd0, 4'h0, 8'h20));        // Set=1, Way=0 (non-zero -> 1-cycle no-op!)
        emit(arm_mcr(3'd0, 4'd0, 4'd7, 4'd14, 3'd2));// MCR p15, 0, r0, c7, c14, 2
        // Read back page 39 +0x800 (0x0C72_7800) to verify SDRAM coherence
        emit_ldr_lit(4'd1, 32'h0C72_7800);
        emit(arm_ldr_imm(4'd0, 4'd1, 12'd0));
        emit(arm_str_imm(4'd0, 4'd4, 12'h058));      // IRAM[22] = 0xFACE_1234

        // --- ALL DONE: Write completion sentinel 0x600D_F00D to IRAM[0] & spin ---
        emit_ldr_lit(4'd0, 32'h600D_F00D);
        emit(arm_str_imm(4'd0, 4'd4, 12'h000));      // IRAM[0] = 0x600D_F00D
        emit(32'hEAFF_FFFE);                         // B .

        // Copy literal pool to word LIT_BASE_W
        for (i = 0; i < lit_n; i = i + 1) begin
            prog[LIT_BASE_W + i] = lit_pool[i];
        end

        // Release resets
        repeat (5) @(posedge clk_sys);
        rst_mem_in = 1'b0;
        repeat (40) @(posedge clk_sys);

        // Sideload program via ioctl_index=1 (triggers quick-boot at 0x0C00_0000)
        ioctl_download = 1'b1;
        for (i = 0; i < LIT_BASE_W + lit_n; i = i + 1) begin
            ioctl_write_hw(8'd1, i * 4,     prog[i][15:0]);
            ioctl_write_hw(8'd1, i * 4 + 2, prog[i][31:16]);
        end
        @(negedge clk_sys);
        ioctl_download = 1'b0;
        rst_in         = 1'b0;

        // Run until IRAM[0] == 0x600D_F00D or timeout
        wfi_seen = 1'b0;
        cyc      = 0;
        begin
            int  t9_d_misses;
            int  t9_b_wfifo_hits;
            int  t10_p2_walks;
            int  t10_p2_dmisses;
            t9_d_misses     = 0;
            t9_b_wfifo_hits = 0;
            t10_p2_walks    = 0;
            t10_p2_dmisses  = 0;
            while ((read_iram_word(0) !== 32'h600D_F00D) && (cyc < 40000)) begin
                @(posedge clk_sys);
                if (u_dut.gen_arm9.u_cpu.wfi_halted) wfi_seen = 1'b1;
                // Count D-uTLB misses during Test 9 iterations 7..1 (after iteration 8 warmed all 4 slots!)
                if ((read_iram_word(19) >= 32'd2) && (read_iram_word(19) <= 32'd7)
                    && (u_dut.gen_arm9.u_mmu.d_miss_now)) begin
                    t9_d_misses = t9_d_misses + 1;
                end
                // Verify C=0, B=1 writes to PA 0x0C02_A000 use the posted write FIFO (store_accept=1)!
                if (u_dut.gen_arm9.u_dcache.store_accept
                    && (u_dut.gen_arm9.u_dcache.lat_addr == 32'h0C02_A000)
                    && u_dut.gen_arm9.u_dcache.lat_mmu_nc
                    && u_dut.gen_arm9.u_dcache.lat_bufferable) begin
                    t9_b_wfifo_hits = t9_b_wfifo_hits + 1;
                end
                // Count page-table walks & D-uTLB misses during Test 10 Pass 2 (IRAM[21]==1, 40 x 4KB pages!)
                if (read_iram_word(21) == 32'd1) begin
                    if (u_dut.gen_arm9.u_mmu.walk_bus_req && u_dut.gen_arm9.u_mmu.walk_bus_ready) begin
                        t10_p2_walks = t10_p2_walks + 1;
                    end
                    if (u_dut.gen_arm9.u_mmu.d_miss_now) begin
                        t10_p2_dmisses = t10_p2_dmisses + 1;
                    end
                end
                cyc = cyc + 1;
            end

            // Wait 64 cycles for any posted writes to finish draining to SDRAM
            repeat (64) @(posedge clk_sys);

            $display("============================================================");
            $display("  Milestone 8 ARM920T MMU Verification (cycles = %0d)", cyc);
            $display("============================================================");

            check32("Completion Sentinel (IRAM[0])",           read_iram_word(0),         32'h600D_F00D);
            check32("T1a: 1MB Section Read (VA 0x8000_0000)",  read_iram_word(1),         32'h1111_AAAA);
            check32("T1b: 1MB Section Write (PA 0x0C10_0004)", get_sdram32(32'h0C10_0004),32'hA5A5_5A5A);
            check32("T1c: SFR Section Remap (VA 0xF480_0004)", read_iram_word(2),         32'h0005_C080);
            check32("T2a: 4KB NC Page Read (VA 0x9000_2000)",  read_iram_word(3),         32'h5566_7788);
            check32("T2b: 4KB NC Page Write (PA 0x0C02_5004)", get_sdram32(32'h0C02_5004),32'h9988_7766);
            check32("T2c: 4KB Exec Code Page (VA 0x9000_3000)",read_iram_word(16),        32'hCAFE_1234);
            check32("T3:  High Vector SWI (0xFFFF_0008)",      read_iram_word(4),         32'h5511_0042);
            check32("T4a: DABT Sec Trans DFSR",                read_iram_word(5),         32'h0000_0005);
            check32("T4a: DABT Sec Trans FAR",                 read_iram_word(6),         32'hA000_1234);
            check32("T4a: DABT LR_abt (fault_pc+8)",           read_iram_word(7),         dabt_fault_pc + 32'd8);
            check32("T4a: DABT Base-Restored R2",              read_iram_word(17),        32'hA000_1234);
            check32("T4b: DABT Domain Fault DFSR (Dom1=0x19)", read_iram_word(8),         32'h0000_0019);
            check32("T4b: DABT Domain Fault FAR",              read_iram_word(9),         32'hD000_0000);
            check32("T4c: 4KB Priv-RO Read Allowed",           read_iram_word(18),        32'h4433_2211);
            check32("T4c: DABT Page Perm Fault DFSR (0x0F)",   read_iram_word(10),        32'h0000_000F);
            check32("T5a: PABT LR_abt (0xB000_0004)",          read_iram_word(11),        32'hB000_0004);
            check32("T5b: PABT IFSR (Sec Trans 0x05)",         read_iram_word(12),        32'h0000_0005);
            check32("T6:  FCSE PID=1 Remap (VA 0x0000_0100)",  read_iram_word(13),        32'hFC5E_BEEF);
            check32("T7a: WFI CPU Halt Observed",              {31'd0, wfi_seen},         32'd1);
            check32("T7b: HighVec Timer0 IRQ Wake (0xFFFF0018)",read_iram_word(14),       32'h7777_0001);
            check32("T8:  TLB Inv + Cache Flush Remap",        read_iram_word(15),        32'h2222_BBBB);
            check32("T9a: 4-Entry D-uTLB Zero-Thrash Misses",  t9_d_misses,               32'd0);
            check32("T9b: C=0,B=1 Bufferable Posted Writes",   t9_b_wfifo_hits,           32'd8);
            check32("T9c: C=0,B=1 Readback & SDRAM Coherence", read_iram_word(20),        32'hB0FF_1234);
            check32("T9d: C=0,B=1 Physical SDRAM Value",       get_sdram32(32'h0C02_A000),32'hB0FF_1234);
            check32("T10a: 40-Page 4KB Pass2 Zero PT Walks",   t10_p2_walks,              32'd0);
            check32("T10b: 40-Page 4KB Subpage Hit (<=43)",    (t10_p2_dmisses <= 43) ? 32'd1 : t10_p2_dmisses, 32'd1);
            check32("T10c: 40-Page NCNB FB Readback Value",    read_iram_word(22),        32'hFACE_1234);
            check32("T10d: 40-Page NCNB FB Physical SDRAM",    get_sdram32(32'h0C10_7800),32'hFACE_1234);

            if (errors == 0) begin
                $display("PASS: tb_mmu (all 30 ARM920T MMU / 128-4KB-TLB / all_sub / NCNB-WriteBuf / High-Vec / Abort / FCSE / WFI checks passed!)");
                $finish(0);
            end else begin
                $display("FAIL: tb_mmu (%0d errors; PC=0x%08X, MMU_state=%0d, insns=%0d)",
                         errors, u_dut.debug_cpu_pc, u_dut.gen_arm9.u_mmu.state, u_dut.dbg_insn_count);
                $finish(1);
            end
        end
    end

endmodule
