// tb_cpu_cp15.sv — Milestone 2 Self-Checking CPU + CP15 + Timers + INTC + Bus Integration Testbench
// Executes real ARMv4T + Thumb machine code on GHDL-synthesized patched GBA_MiSTer ARM7TDMI core.
`timescale 1ns/1ps

module tb_cpu_cp15;

    // -------------------------------------------------------------------------
    // Clock & Reset
    // -------------------------------------------------------------------------
    logic clk_sys = 1'b0;
    always #7.5 clk_sys = ~clk_sys; // ~66.67 MHz

    logic rst_in = 1'b1;
    logic rst_sys;
    logic rst_cpu;
    logic ce_cpu, ce_hclk, ce_pclk, ce_pix;
    logic sdram_init_done;

    // -------------------------------------------------------------------------
    // ioctl Sideloader Signals
    // -------------------------------------------------------------------------
    logic        ioctl_download = 1'b0;
    logic [7:0]  ioctl_index    = 8'd0;
    logic        ioctl_wr       = 1'b0;
    logic [24:0] ioctl_addr     = 25'd0;
    logic [15:0] ioctl_dout     = 16'd0;
    logic        ioctl_wait;

    logic        dl_req, dl_is_bios, dl_ready;
    logic [24:0] dl_addr;
    logic [15:0] dl_wdata;
    logic        bios_loaded, gxb_loaded, dl_active;

    // -------------------------------------------------------------------------
    // CPU + CP15 + Bus + Peripheral Signals
    // -------------------------------------------------------------------------
    logic        boot_vec_override = 1'b1;
    logic [31:0] boot_vec_addr     = 32'h0C00_0000;

    logic        cpu_req, cpu_we, cpu_ready;
    logic [1:0]  cpu_size;
    logic [31:0] cpu_addr, cpu_wdata, cpu_rdata;
    logic        cpu_irq, cpu_fiq;
    logic        cpu_done;
    logic [31:0] debug_cpu_pc, debug_cpu_mixed;

    logic        cp15_req, cp15_wr;
    logic [3:0]  cp15_crn, cp15_crm;
    logic [2:0]  cp15_op1, cp15_op2;
    logic [31:0] cp15_wdata, cp15_rdata;
    logic        cp15_mmu_en, cp15_high_vec, cp15_unhandled;

    logic [15:0] mmio_addr;
    logic        mmio_we;
    logic [3:0]  mmio_be;
    logic [31:0] mmio_wdata;

    logic        sel_clkgen, sel_intc, sel_timers, sel_dma, sel_lcd, sel_iis, sel_gpio, sel_misc;
    logic [31:0] rdata_clkgen, rdata_intc, rdata_timers, rdata_misc;

    logic        smc_req, smc_we;
    logic [7:0]  smc_wdata;

    logic        sdram_req, sdram_we, sdram_rvalid, sdram_ready;
    logic [1:0]  sdram_rword_idx;
    logic [25:0] sdram_addr;
    logic [3:0]  sdram_be;
    logic [31:0] sdram_wdata, sdram_rdata;

    logic [12:0] sdram_a;
    logic [1:0]  sdram_ba;
    wire  [15:0] sdram_dq;
    logic        sdram_dqml, sdram_dqmh, sdram_nwe, sdram_ncas, sdram_nras, sdram_ncs, sdram_cke;

    logic [7:0]  irq_eint = 8'd0;

    // -------------------------------------------------------------------------
    // DUT Instantiations
    // -------------------------------------------------------------------------
    gp32_clkgen u_clkgen (
        .clk_sys         (clk_sys),
        .rst_in          (rst_in),
        .sdram_init_done (sdram_init_done),
        .ioctl_download  (dl_active),
        .rst_sys         (rst_sys),
        .rst_cpu         (rst_cpu),
        .ce_cpu          (ce_cpu),
        .ce_hclk         (ce_hclk),
        .ce_pclk         (ce_pclk),
        .ce_pix          (ce_pix),
        .mmio_sel        (sel_clkgen),
        .mmio_we         (mmio_we),
        .mmio_addr       (mmio_addr[4:0]),
        .mmio_be         (mmio_be),
        .mmio_wdata      (mmio_wdata),
        .mmio_rdata      (rdata_clkgen)
    );

    sdram #(
        .INIT_WAIT_CYCLES (16),
        .REFRESH_CYCLES   (768)
    ) u_sdram (
        .clk_sys         (clk_sys),
        .rst_sys         (rst_sys),
        .sdram_req       (sdram_req),
        .sdram_we        (sdram_we),
        .sdram_addr      (sdram_addr),
        .sdram_be        (sdram_be),
        .sdram_wdata     (sdram_wdata),
        .sdram_rdata     (sdram_rdata),
        .sdram_rvalid    (sdram_rvalid),
        .sdram_rword_idx (sdram_rword_idx),
        .sdram_ready     (sdram_ready),
        .init_done       (sdram_init_done),
        .sdram_a     (sdram_a),
        .sdram_ba    (sdram_ba),
        .sdram_dq    (sdram_dq),
        .sdram_dqml  (sdram_dqml),
        .sdram_dqmh  (sdram_dqmh),
        .sdram_nwe   (sdram_nwe),
        .sdram_ncas  (sdram_ncas),
        .sdram_nras  (sdram_nras),
        .sdram_ncs   (sdram_ncs),
        .sdram_cke   (sdram_cke)
    );

    gp32_ioctl_loader u_ioctl (
        .clk_sys        (clk_sys),
        .rst_sys        (rst_sys),
        .ioctl_download (ioctl_download),
        .ioctl_index    (ioctl_index),
        .ioctl_wr       (ioctl_wr),
        .ioctl_addr     (ioctl_addr),
        .ioctl_dout     (ioctl_dout),
        .ioctl_wait     (ioctl_wait),
        .dl_req         (dl_req),
        .dl_is_bios     (dl_is_bios),
        .dl_addr        (dl_addr),
        .dl_wdata       (dl_wdata),
        .dl_ready       (dl_ready),
        .bios_loaded    (bios_loaded),
        .gxb_loaded     (gxb_loaded),
        .dl_active      (dl_active)
    );

    s3c2400_misc_stubs u_misc (
        .clk_sys       (clk_sys),
        .rst_sys       (rst_sys),
        .ce_pclk       (ce_pclk),
        .rtc_in        (65'd0),
        .mmio_sel      (sel_misc),
        .mmio_we       (mmio_we),
        .mmio_addr     (mmio_addr),
        .mmio_be       (mmio_be),
        .mmio_wdata    (mmio_wdata),
        .mmio_rdata    (rdata_misc),
        .irq_rtc_tick  (),
        .irq_wdt       (),
        .wdt_reset_req ()
    );

    s3c2400_timers_intc u_timers_intc (
        .clk_sys       (clk_sys),
        .rst_sys       (rst_sys),
        .ce_pclk       (ce_pclk),
        .intc_sel      (sel_intc),
        .intc_we       (mmio_we),
        .intc_addr     (mmio_addr[4:0]),
        .intc_wdata    (mmio_wdata),
        .intc_rdata    (rdata_intc),
        .tmr_sel       (sel_timers),
        .tmr_we        (mmio_we),
        .tmr_addr      (mmio_addr[6:0]),
        .tmr_wdata     (mmio_wdata),
        .tmr_rdata     (rdata_timers),
        .irq_eint      (irq_eint),
        .irq_lcd       (1'b0),
        .irq_dma       (4'd0),
        .irq_misc_mask (32'd0),
        .cpu_irq       (cpu_irq),
        .cpu_fiq       (cpu_fiq)
    );

    // Optional debug readback port via DMA master 2 (idle during CPU run, used after halt to check SRAM!)
    logic        dbg_req   = 1'b0;
    logic [31:0] dbg_addr  = 32'd0;
    logic [31:0] dbg_rdata;
    logic        dbg_ready;

    s3c2400_bus u_bus (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .cfg_ram_32mb (1'b0),
        .bios_loaded  (bios_loaded),
        .cache_flush  (1'b0),

        .dl_req       (dl_req),
        .dl_is_bios   (dl_is_bios),
        .dl_addr      (dl_addr),
        .dl_wdata     (dl_wdata),
        .dl_ready     (dl_ready),

        .lcd_req      (1'b0),
        .lcd_addr     (32'd0),
        .lcd_rdata    (),
        .lcd_ready    (),

        .dma_req      (dbg_req),
        .dma_we       (1'b0),
        .dma_size     (2'b10),
        .dma_addr     (dbg_addr),
        .dma_wdata    (32'd0),
        .dma_rdata    (dbg_rdata),
        .dma_ready    (dbg_ready),

        .cpu_req      (cpu_req),
        .cpu_burst_req(1'b0),
        .cpu_we       (cpu_we),
        .cpu_size     (cpu_size),
        .cpu_be_ov    (4'b0000),
        .cpu_addr     (cpu_addr),
        .cpu_wdata    (cpu_wdata),
        .cpu_fill_valid    (),
        .cpu_fill_word_idx (),
        .cpu_fill_data     (),
        .cpu_rdata    (cpu_rdata),
        .cpu_ready    (cpu_ready),
        .ic_req            (1'b0),
        .ic_burst_req      (1'b0),
        .ic_addr           (32'd0),
        .ic_fill_valid     (),
        .ic_fill_word_idx  (),
        .ic_fill_data      (),
        .ic_rdata          (),
        .ic_ready          (),
        .bus_snoop_valid   (),
        .bus_snoop_line    (),

        .mmio_addr    (mmio_addr),
        .mmio_we      (mmio_we),
        .mmio_be      (mmio_be),
        .mmio_wdata   (mmio_wdata),

        .sel_clkgen   (sel_clkgen),  .rdata_clkgen (rdata_clkgen),
        .sel_intc     (sel_intc),    .rdata_intc   (rdata_intc),
        .sel_timers   (sel_timers),  .rdata_timers (rdata_timers),
        .sel_dma      (sel_dma),     .rdata_dma    (32'd0),
        .sel_lcd      (sel_lcd),     .rdata_lcd    (32'd0),
        .sel_iis      (sel_iis),     .rdata_iis    (32'd0),
        .sel_gpio     (sel_gpio),    .rdata_gpio   (32'd0),
        .sel_misc     (sel_misc),    .rdata_misc   (rdata_misc),

        .smc_req      (smc_req),
        .smc_we       (smc_we),
        .smc_wdata    (smc_wdata),
        .smc_rdata    (8'hFF),
        .smc_ready    (1'b1),
        .smc_busy     (1'b0),

        .sdram_req    (sdram_req),
        .sdram_we     (sdram_we),
        .sdram_addr   (sdram_addr),
        .sdram_be     (sdram_be),
        .sdram_wdata     (sdram_wdata),
        .sdram_rdata     (sdram_rdata),
        .sdram_rvalid    (sdram_rvalid),
        .sdram_rword_idx (sdram_rword_idx),
        .sdram_ready     (sdram_ready)
    );

    cp15_stub u_cp15 (
        .clk_sys         (clk_sys),
        .rst_sys         (rst_sys),
        .ce_cpu          (ce_cpu),
        .cp15_req        (cp15_req),
        .cp15_wr         (cp15_wr),
        .cp15_crn        (cp15_crn),
        .cp15_crm        (cp15_crm),
        .cp15_op1        (cp15_op1),
        .cp15_op2        (cp15_op2),
        .cp15_wdata      (cp15_wdata),
        .cp15_rdata      (cp15_rdata),
        .fault_dfsr_we   (1'b0),
        .fault_dfsr_val  (8'd0),
        .fault_ifsr_we   (1'b0),
        .fault_ifsr_val  (8'd0),
        .fault_far_we    (1'b0),
        .fault_far_val   (32'd0),
        .cp15_mmu_en     (cp15_mmu_en),
        .cp15_high_vec   (cp15_high_vec),
        .cp15_sys_prot   (),
        .cp15_rom_prot   (),
        .cp15_ttbr       (),
        .cp15_dacr       (),
        .cp15_fcse_pid   (),
        .cp15_tlb_inv    (),
        .cp15_icache_inv (),
        .cp15_dcache_inv (),
        .cp15_wfi_req    (),
        .cp15_unhandled  (cp15_unhandled)
    );

    arm7tdmi_wrap u_cpu (
        .clk_sys           (clk_sys),
        .rst_cpu           (rst_cpu),
        .ce_cpu            (ce_cpu),
        .boot_vec_override (boot_vec_override),
        .boot_vec_addr     (boot_vec_addr),
        .cpu_irq           (cpu_irq),
        .cpu_fiq           (cpu_fiq),
        .cpu_req           (cpu_req),
        .cpu_we            (cpu_we),
        .cpu_size          (cpu_size),
        .cpu_addr          (cpu_addr),
        .cpu_wdata         (cpu_wdata),
        .cpu_rdata         (cpu_rdata),
        .cpu_ready         (cpu_ready),
        .cp15_req          (cp15_req),
        .cp15_wr           (cp15_wr),
        .cp15_crn          (cp15_crn),
        .cp15_crm          (cp15_crm),
        .cp15_op1          (cp15_op1),
        .cp15_op2          (cp15_op2),
        .cp15_wdata        (cp15_wdata),
        .cp15_rdata        (cp15_rdata),
        .cpu_done          (cpu_done),
        .debug_cpu_pc      (debug_cpu_pc),
        .debug_cpu_mixed   (debug_cpu_mixed)
    );

    // -------------------------------------------------------------------------
    // Compact Behavioral 16-bit SDRAM Device Model (CL=3, BL=8 Read, Single Write)
    // Stores low 16 KB of System RAM (0x000000..0x003FFF) & low 4 KB of BIOS (0x800000..0x800FFF)
    // -------------------------------------------------------------------------
    logic [15:0] sdram_ram_mem  [0:8191];
    logic [15:0] sdram_bios_mem [0:2047];

    logic [12:0] open_row [0:3];
    logic        row_valid[0:3];
    logic [15:0] rd_pipe0, rd_pipe1, rd_pipe2;
    logic        rd_en0, rd_en1, rd_en2;
    logic [2:0]  rd_burst_rem;
    logic [24:0] rd_burst_wa;

    assign sdram_dq = rd_en2 ? rd_pipe2 : 16'hZZZZ;

    function automatic logic [15:0] sdram_model_read(input logic [24:0] waddr);
        if (waddr[24:11] == 14'h0800) begin
            // BIOS at byte 0x0080_0000 -> word 0x0040_0000 (bit 22=1)
            sdram_model_read = sdram_bios_mem[waddr[10:0]];
        end else if (waddr[24:13] == 12'd0) begin
            sdram_model_read = sdram_ram_mem[waddr[12:0]];
        end else begin
            sdram_model_read = 16'hDEAD;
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
                4'b0100: begin // Single-Location WRITE (WriteBurst=1)
                    logic [24:0] wa;
                    wa = {sdram_a[9], sdram_ba, open_row[sdram_ba], sdram_a[8:0]};
                    if (wa[24:11] == 14'h0800) begin
                        if (!sdram_a[11]) sdram_bios_mem[wa[10:0]][7:0]  <= sdram_dq[7:0];
                        if (!sdram_a[12]) sdram_bios_mem[wa[10:0]][15:8] <= sdram_dq[15:8];
                    end else if (wa[24:13] == 12'd0) begin
                        if (!sdram_a[11]) sdram_ram_mem[wa[12:0]][7:0]  <= sdram_dq[7:0];
                        if (!sdram_a[12]) sdram_ram_mem[wa[12:0]][15:8] <= sdram_dq[15:8];
                    end
                    if (sdram_a[10]) row_valid[sdram_ba] <= 1'b0;
                end
                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Helper Tasks
    // -------------------------------------------------------------------------
    int errors = 0;

    task automatic check32(input string label, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $display("FAIL [%s]: got 0x%08X, expected 0x%08X", label, got, exp);
            errors = errors + 1;
        end else begin
            $display("  OK [%s]: 0x%08X", label, got);
        end
    endtask

    task automatic ioctl_write_word(input logic [7:0] idx, input logic [24:0] byte_addr, input logic [31:0] word32);
        // Low halfword
        while (ioctl_wait) @(posedge clk_sys);
        @(negedge clk_sys);
        ioctl_index = idx;
        ioctl_addr  = byte_addr;
        ioctl_dout  = word32[15:0];
        ioctl_wr    = 1'b1;
        @(posedge clk_sys);
        @(negedge clk_sys);
        ioctl_wr    = 1'b0;
        while (ioctl_wait) @(posedge clk_sys);

        // High halfword
        @(negedge clk_sys);
        ioctl_index = idx;
        ioctl_addr  = byte_addr + 25'd2;
        ioctl_dout  = word32[31:16];
        ioctl_wr    = 1'b1;
        @(posedge clk_sys);
        @(negedge clk_sys);
        ioctl_wr    = 1'b0;
        while (ioctl_wait) @(posedge clk_sys);
    endtask

    task automatic dbg_read32(input logic [31:0] addr, output logic [31:0] data);
        @(negedge clk_sys);
        dbg_req  = 1'b1;
        dbg_addr = addr;
        @(posedge clk_sys);
        while (!dbg_ready) @(posedge clk_sys);
        data = dbg_rdata;
        @(negedge clk_sys);
        dbg_req  = 1'b0;
    endtask

    // -------------------------------------------------------------------------
    // Test ROM Images (BIOS Vector Table + ARMv4T/Thumb GXB Binary)
    // -------------------------------------------------------------------------
    logic [31:0] bios_words [0:15];
    logic [31:0] gxb_words  [0:175];

    initial begin
        integer i;
        logic [31:0] val;
        int cycles;
        logic fiq_sent;
        logic [31:0] irq_cnt;

        // Zero RAM/BIOS models
        for (i = 0; i < 8192; i = i + 1) sdram_ram_mem[i]  = 16'h0000;
        for (i = 0; i < 2048; i = i + 1) sdram_bios_mem[i] = 16'h0000;
        for (i = 0; i < 16;   i = i + 1) bios_words[i]     = 32'hE1A00000;
        for (i = 0; i < 176;  i = i + 1) gxb_words[i]      = 32'hE1A00000;

        // BIOS Exception Vector Table at 0x0000_0000
        bios_words[ 0] = 32'hEAFFFFFE; // 0x00 Reset: B . (bypassed by boot_vec_override=1)
        bios_words[ 1] = 32'hE59FF018; // 0x04 Undef: LDR PC, [PC, #0x18] -> 0x24
        bios_words[ 2] = 32'hE59FF018; // 0x08 SWI:   LDR PC, [PC, #0x18] -> 0x28
        bios_words[ 3] = 32'hEAFFFFFE; // 0x0C PAbt
        bios_words[ 4] = 32'hEAFFFFFE; // 0x10 DAbt
        bios_words[ 5] = 32'hE1A00000; // 0x14 Rsvd
        bios_words[ 6] = 32'hE59FF018; // 0x18 IRQ:   LDR PC, [PC, #0x18] -> 0x38
        bios_words[ 7] = 32'hE59FF018; // 0x1C FIQ:   LDR PC, [PC, #0x18] -> 0x3C
        bios_words[ 9] = 32'h0C000200; // 0x24 Undef handler
        bios_words[10] = 32'h0C000220; // 0x28 SWI handler
        bios_words[14] = 32'h0C000240; // 0x38 IRQ handler
        bios_words[15] = 32'h0C000280; // 0x3C FIQ handler

        // Quick-Boot ARMv4T + Thumb GXB Binary at 0x0C00_0000
        gxb_words[  0] = 32'hE59FD108; // 0xc000000: LDR SP, =0x40000F00
        gxb_words[  1] = 32'hE59FA110; // 0xc000004: LDR R10, =0x40000000 (mailbox)
        gxb_words[  2] = 32'hE59F0118; // 0xc000008: LDR R0, =0x11110001
        gxb_words[  3] = 32'hE59F1118; // 0xc00000c: LDR R1, =0x22220002
        gxb_words[  4] = 32'hE92D0003; // 0xc000010: STMFD SP!, {R0, R1}
        gxb_words[  5] = 32'hE8BD000C; // 0xc000014: LDMFD SP!, {R2, R3}
        gxb_words[  6] = 32'hE58A2000; // 0xc000018: STR R2, [R10, #0x00] (MB_SRAM_OK = 0x11110001)
        gxb_words[  7] = 32'hE58A3030; // 0xc00001c: STR R3, [R10, #0x30] (MB_SRAM_P1 = 0x22220002)
        gxb_words[  8] = 32'hEE100F10; // 0xc000020: MRC p15, 0, R0, c0, c0, 0 (Main ID)
        gxb_words[  9] = 32'hE58A0004; // 0xc000024: STR R0, [R10, #0x04] (MB_CP15_ID)
        gxb_words[ 10] = 32'hEE111F10; // 0xc000028: MRC p15, 0, R1, c1, c0, 0 (Ctrl)
        gxb_words[ 11] = 32'hE59F20FC; // 0xc00002c: LDR R2, =0x1005
        gxb_words[ 12] = 32'hE1811002; // 0xc000030: ORR R1, R1, R2
        gxb_words[ 13] = 32'hEE011F10; // 0xc000034: MCR p15, 0, R1, c1, c0, 0 (Write Ctrl)
        gxb_words[ 14] = 32'hEE112F10; // 0xc000038: MRC p15, 0, R2, c1, c0, 0 (Readback Ctrl)
        gxb_words[ 15] = 32'hE58A2008; // 0xc00003c: STR R2, [R10, #0x08] (MB_CP15_CTRL)
        gxb_words[ 16] = 32'hEE070F17; // 0xc000040: MCR p15, 0, R0, c7, c7, 0 (Inv cache NOP)
        gxb_words[ 17] = 32'hE3B00001; // 0xc000044: MOVS R0, #1 (clear Z)
        gxb_words[ 18] = 32'hEE17FF7A; // 0xc000048: MRC p15, 0, R15, c7, c10, 3 (Z<=1)
        gxb_words[ 19] = 32'h1AFFFFFD; // 0xc00004c: BNE cache_loop
        gxb_words[ 20] = 32'hE59F00DC; // 0xc000050: LDR R0, =0xCAFEC710
        gxb_words[ 21] = 32'hE58A000C; // 0xc000054: STR R0, [R10, #0x0C] (MB_CACHE_LOOP)
        gxb_words[ 22] = 32'hE59F40D8; // 0xc000058: LDR R4, =0x0C000181
        gxb_words[ 23] = 32'hE28FE000; // 0xc00005c: ADD LR, PC, #0
        gxb_words[ 24] = 32'hE12FFF14; // 0xc000060: BX R4 (enter Thumb)
        gxb_words[ 25] = 32'hE58A0010; // 0xc000064: STR R0, [R10, #0x10] (MB_THUMB_OK = 0x55AA)
        gxb_words[ 26] = 32'hEF000000; // 0xc000068: SWI #0
        gxb_words[ 27] = 32'hE58A0014; // 0xc00006c: STR R0, [R10, #0x14] (MB_SWI_OK)
        gxb_words[ 28] = 32'hEE100210; // 0xc000070: MRC p2, 0, R0, c0, c0, 0 (Undef trap)
        gxb_words[ 29] = 32'hE58A0018; // 0xc000074: STR R0, [R10, #0x18] (MB_UNDEF_OK)
        gxb_words[ 30] = 32'hE3A00000; // 0xc000078: MOV R0, #0
        gxb_words[ 31] = 32'hE58A0020; // 0xc00007c: STR R0, [R10, #0x20] (MB_IRQ_COUNT = 0)
        gxb_words[ 32] = 32'hE58A0024; // 0xc000080: STR R0, [R10, #0x24] (MB_FIQ_OK = 0)
        gxb_words[ 33] = 32'hE321F0D2; // 0xc000084: MSR CPSR_c, #0xD2 (IRQ mode)
        gxb_words[ 34] = 32'hE59FD084; // 0xc000088: LDR SP_irq, =0x40000E00
        gxb_words[ 35] = 32'hE321F0D1; // 0xc00008c: MSR CPSR_c, #0xD1 (FIQ mode)
        gxb_words[ 36] = 32'hE59FD080; // 0xc000090: LDR SP_fiq, =0x40000D00
        gxb_words[ 37] = 32'hE59F80A0; // 0xc000094: LDR R8_fiq, =0xF1000000
        gxb_words[ 38] = 32'hE321F0D3; // 0xc000098: MSR CPSR_c, #0xD3 (SVC mode)
        gxb_words[ 39] = 32'hE59F809C; // 0xc00009c: LDR R8_svc, =0x55558888
        gxb_words[ 40] = 32'hE59F5078; // 0xc0000a0: LDR R5, =0x14400000 (INTC)
        gxb_words[ 41] = 32'hE3A00001; // 0xc0000a4: MOV R0, #1 (EINT0 = FIQ)
        gxb_words[ 42] = 32'hE5850004; // 0xc0000a8: STR R0, [R5, #0x04] (INTMOD)
        gxb_words[ 43] = 32'hE59F0090; // 0xc0000ac: LDR R0, =0xFFFFFBFE
        gxb_words[ 44] = 32'hE5850008; // 0xc0000b0: STR R0, [R5, #0x08] (INTMSK)
        gxb_words[ 45] = 32'hE59F6068; // 0xc0000b4: LDR R6, =0x15100000 (Timers)
        gxb_words[ 46] = 32'hE3A00001; // 0xc0000b8: MOV R0, #1 (presc0 = 1 -> /2)
        gxb_words[ 47] = 32'hE5860000; // 0xc0000bc: STR R0, [R6, #0x00] (TCFG0)
        gxb_words[ 48] = 32'hE3A00000; // 0xc0000c0: MOV R0, #0 (MUX0 = /2)
        gxb_words[ 49] = 32'hE5860004; // 0xc0000c4: STR R0, [R6, #0x04] (TCFG1)
        gxb_words[ 50] = 32'hE3A00010; // 0xc0000c8: MOV R0, #16
        gxb_words[ 51] = 32'hE586000C; // 0xc0000cc: STR R0, [R6, #0x0C] (TCNTB0)
        gxb_words[ 52] = 32'hE3A00002; // 0xc0000d0: MOV R0, #2 (Manual Update)
        gxb_words[ 53] = 32'hE5860008; // 0xc0000d4: STR R0, [R6, #0x08] (TCON)
        gxb_words[ 54] = 32'hE3A00009; // 0xc0000d8: MOV R0, #9 (Start + AutoReload)
        gxb_words[ 55] = 32'hE5860008; // 0xc0000dc: STR R0, [R6, #0x08] (TCON)
        gxb_words[ 56] = 32'hE321F013; // 0xc0000e0: MSR CPSR_c, #0x13 (Enable IRQ+FIQ)
        gxb_words[ 57] = 32'hE59A0020; // 0xc0000e4: LDR R0, [R10, #0x20]
        gxb_words[ 58] = 32'hE3500002; // 0xc0000e8: CMP R0, #2
        gxb_words[ 59] = 32'h3AFFFFFC; // 0xc0000ec: BCC wait_loop
        gxb_words[ 60] = 32'hE59A1024; // 0xc0000f0: LDR R1, [R10, #0x24]
        gxb_words[ 61] = 32'hE3510000; // 0xc0000f4: CMP R1, #0
        gxb_words[ 62] = 32'h0AFFFFF9; // 0xc0000f8: BEQ wait_loop
        gxb_words[ 63] = 32'hE321F0D3; // 0xc0000fc: MSR CPSR_c, #0xD3
        gxb_words[ 64] = 32'hE58A8028; // 0xc000100: STR R8, [R10, #0x28] (MB_SVC_R8)
        gxb_words[ 65] = 32'hE59F003C; // 0xc000104: LDR R0, =0x600DF00D
        gxb_words[ 66] = 32'hE58A002C; // 0xc000108: STR R0, [R10, #0x2C] (MB_ALL_DONE)
        gxb_words[ 67] = 32'hEAFFFFFE; // 0xc00010c: B .
        gxb_words[ 68] = 32'h40000F00; // 0xc000110: LIT SP_SVC
        gxb_words[ 69] = 32'h40000E00; // 0xc000114: LIT SP_IRQ
        gxb_words[ 70] = 32'h40000D00; // 0xc000118: LIT SP_FIQ
        gxb_words[ 71] = 32'h40000000; // 0xc00011c: LIT MB_BASE
        gxb_words[ 72] = 32'h14400000; // 0xc000120: LIT INTC
        gxb_words[ 73] = 32'h15100000; // 0xc000124: LIT TMR
        gxb_words[ 74] = 32'h11110001; // 0xc000128: LIT VAL_P0
        gxb_words[ 75] = 32'h22220002; // 0xc00012c: LIT VAL_P1
        gxb_words[ 76] = 32'h00001005; // 0xc000130: LIT CTRL_OR
        gxb_words[ 77] = 32'hCAFEC710; // 0xc000134: LIT CAFE
        gxb_words[ 78] = 32'h0C000181; // 0xc000138: LIT THUMB_EP
        gxb_words[ 79] = 32'hF1000000; // 0xc00013c: LIT FIQ_R8
        gxb_words[ 80] = 32'h55558888; // 0xc000140: LIT SVC_R8
        gxb_words[ 81] = 32'hFFFFFBFE; // 0xc000144: LIT INTMSK_V
        gxb_words[ 82] = 32'h600DF00D; // 0xc000148: LIT DONE_VAL
        gxb_words[ 96] = 32'h02002055; // 0xc000180: THUMB: MOV R0,#0x55; LSL R0,R0,#8
        gxb_words[ 97] = 32'h477030AA; // 0xc000184: THUMB: ADD R0,#0xAA; BX LR
        gxb_words[128] = 32'hE59F0004; // 0xc000200: UNDEF: LDR R0, [PC,#4]
        gxb_words[129] = 32'hE1B0F00E; // 0xc000204: UNDEF: MOVS PC, LR
        gxb_words[130] = 32'hE1A00000; // 0xc000208: NOP
        gxb_words[131] = 32'h00000BAD; // 0xc00020c: LIT 0x00000BAD
        gxb_words[136] = 32'hE59F0004; // 0xc000220: SWI: LDR R0, [PC,#4]
        gxb_words[137] = 32'hE1B0F00E; // 0xc000224: SWI: MOVS PC, LR
        gxb_words[138] = 32'hE1A00000; // 0xc000228: NOP
        gxb_words[139] = 32'h55115511; // 0xc00022c: LIT 0x55115511
        gxb_words[144] = 32'hE92D0007; // 0xc000240: IRQ: STMFD SP!, {R0-R2}
        gxb_words[145] = 32'hE59F0028; // 0xc000244: IRQ: LDR R0, =0x14400000
        gxb_words[146] = 32'hE5901014; // 0xc000248: IRQ: LDR R1, [R0, #0x14] (INTOFFSET)
        gxb_words[147] = 32'hE59F2024; // 0xc00024c: IRQ: LDR R2, =0x40000000
        gxb_words[148] = 32'hE582101C; // 0xc000250: IRQ: STR R1, [R2, #0x1C]
        gxb_words[149] = 32'hE5921020; // 0xc000254: IRQ: LDR R1, [R2, #0x20]
        gxb_words[150] = 32'hE2811001; // 0xc000258: IRQ: ADD R1, R1, #1
        gxb_words[151] = 32'hE5821020; // 0xc00025c: IRQ: STR R1, [R2, #0x20]
        gxb_words[152] = 32'hE3A01B01; // 0xc000260: IRQ: MOV R1, #0x400
        gxb_words[153] = 32'hE5801000; // 0xc000264: IRQ: STR R1, [R0, #0x00] (SRCPND)
        gxb_words[154] = 32'hE5801010; // 0xc000268: IRQ: STR R1, [R0, #0x10] (INTPND)
        gxb_words[155] = 32'hE8BD0007; // 0xc00026c: IRQ: LDMFD SP!, {R0-R2}
        gxb_words[156] = 32'hE25EF004; // 0xc000270: IRQ: SUBS PC, LR, #4
        gxb_words[157] = 32'h14400000; // 0xc000274: IRQ LIT INTC
        gxb_words[158] = 32'h40000000; // 0xc000278: IRQ LIT MB_BASE
        gxb_words[160] = 32'hE2888001; // 0xc000280: FIQ: ADD R8_fiq, R8_fiq, #1
        gxb_words[161] = 32'hE59F9010; // 0xc000284: FIQ: LDR R9_fiq, =0x14400000
        gxb_words[162] = 32'hE3A0A001; // 0xc000288: FIQ: MOV R10_fiq, #1
        gxb_words[163] = 32'hE589A000; // 0xc00028c: FIQ: STR R10_fiq, [R9_fiq, #0x00]
        gxb_words[164] = 32'hE59F9008; // 0xc000290: FIQ: LDR R9_fiq, =0x40000000
        gxb_words[165] = 32'hE5898024; // 0xc000294: FIQ: STR R8_fiq, [R9_fiq, #0x24]
        gxb_words[166] = 32'hE25EF004; // 0xc000298: FIQ: SUBS PC, LR, #4
        gxb_words[167] = 32'h14400000; // 0xc00029c: FIQ LIT INTC
        gxb_words[168] = 32'h40000000; // 0xc0002a0: FIQ LIT MB

        // Release system reset & wait for SDRAM init
        repeat (5) @(posedge clk_sys);
        rst_in = 1'b0;
        wait (sdram_init_done == 1'b1);
        repeat (4) @(posedge clk_sys);

        $display("--- Loading BIOS vector table via ioctl_index=0 ---");
        ioctl_download = 1'b1;
        for (i = 0; i < 16; i = i + 1) begin
            ioctl_write_word(8'd0, i * 4, bios_words[i]);
        end
        @(negedge clk_sys);
        ioctl_download = 1'b0;
        repeat (4) @(posedge clk_sys);

        $display("--- Loading ARMv4T/Thumb .gxb test binary via ioctl_index=1 ---");
        ioctl_download = 1'b1;
        for (i = 0; i < 176; i = i + 1) begin
            ioctl_write_word(8'd1, i * 4, gxb_words[i]);
        end
        @(negedge clk_sys);
        ioctl_download = 1'b0;

        $display("--- Releasing CPU at Quick-Boot 0x0C00_0000 (bios_loaded=%0b) ---", bios_loaded);
        wait (rst_cpu == 1'b0);

        // Run CPU until MB_ALL_DONE (0x4000_002C) == 0x600DF00D or timeout
        fiq_sent = 1'b0;
        cycles   = 0;
        val      = 32'd0;

        while ((val !== 32'h600D_F00D) && (cycles < 60000)) begin
            repeat (500) @(posedge clk_sys);
            cycles = cycles + 500;

            // Once first Timer0 IRQ has been serviced, pulse EINT0 to trigger FIQ!
            if (!fiq_sent) begin
                dbg_read32(32'h4000_0020, irq_cnt);
                if (irq_cnt >= 32'd1) begin
                    $display("  [t=%0d cyc] First Timer0 IRQ observed (count=%0d); pulsing EINT0 -> FIQ!", cycles, irq_cnt);
                    @(negedge clk_sys);
                    irq_eint[0] = 1'b1;
                    @(posedge clk_sys);
                    @(negedge clk_sys);
                    irq_eint[0] = 1'b0;
                    fiq_sent    = 1'b1;
                end
            end

            dbg_read32(32'h4000_002C, val);
        end

        $display("--- CPU Run Finished at %0d cycles (PC=0x%08X, mixed=0x%08X) ---", cycles, debug_cpu_pc, debug_cpu_mixed);

        // Verify every mailbox result written by the ARMv4T/Thumb program
        dbg_read32(32'h4000_0000, val); check32("MB_SRAM_OK (STMFD/LDMFD R2)",     val, 32'h1111_0001);
        dbg_read32(32'h4000_0030, val); check32("MB_SRAM_P1 (STMFD/LDMFD R3)",     val, 32'h2222_0002);
        dbg_read32(32'h4000_0004, val); check32("MB_CP15_ID (ARM920T c0)",         val, 32'h4112_9200);
        dbg_read32(32'h4000_0008, val); check32("MB_CP15_CTRL (c1 MCR/MRC)",       val, 32'h0000_107D);
        dbg_read32(32'h4000_000C, val); check32("MB_CACHE_LOOP (MRC c7,c10,3 r15)",val, 32'hCAFE_C710);
        dbg_read32(32'h4000_0010, val); check32("MB_THUMB_OK (BX Thumb->ARM)",     val, 32'h0000_55AA);
        dbg_read32(32'h4000_0014, val); check32("MB_SWI_OK (SWI #0 vector 0x08)",  val, 32'h5511_5511);
        dbg_read32(32'h4000_0018, val); check32("MB_UNDEF_OK (MRC p2 -> 0x04)",    val, 32'h0000_0BAD);
        dbg_read32(32'h4000_001C, val); check32("MB_IRQ_OFFSET (Timer0 == 10)",    val, 32'h0000_000A);
        dbg_read32(32'h4000_0020, val);
        if (val < 32'd2) begin
            $display("FAIL [MB_IRQ_COUNT]: got %0d, expected >= 2", val);
            errors = errors + 1;
        end else begin
            $display("  OK [MB_IRQ_COUNT]: %0d (>= 2 auto-reload Timer0 IRQs)", val);
        end
        dbg_read32(32'h4000_0024, val); check32("MB_FIQ_OK (FIQ banked R8_fiq+1)", val, 32'hF100_0001);
        dbg_read32(32'h4000_0028, val); check32("MB_SVC_R8 (SVC R8 preserved)",    val, 32'h5555_8888);
        dbg_read32(32'h4000_002C, val); check32("MB_ALL_DONE",                     val, 32'h600D_F00D);

        if (cp15_mmu_en !== 1'b1) begin
            $display("FAIL [cp15_mmu_en]: expected 1 after MCR c1");
            errors = errors + 1;
        end else begin
            $display("  OK [cp15_mmu_en]: 1");
        end

        if (errors == 0) begin
            $display("PASS: All Milestone 2 tb_cpu_cp15 checks passed (0 errors)!");
            $finish;
        end else begin
            $display("FAIL: tb_cpu_cp15 finished with %0d error(s)!", errors);
            $fatal(1, "tb_cpu_cp15 failed");
        end
    end

endmodule
