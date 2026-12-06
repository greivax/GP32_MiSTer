// gp32_top.sv — Top-Level GP32 / Samsung S3C2400X01 SoC Interconnect
`timescale 1ns/1ps

module gp32_top #(
    parameter int SDRAM_INIT_WAIT  = 16000, // 200.0 us at 80.00 MHz (13334 at 66.67 MHz; override in sim)
    parameter int SDRAM_REFRESH    = 624,   // 7.80 us at 80.00 MHz (520 at 66.67 MHz)
    parameter int RTC_TICK_DIV     = 625000,// 80.00 MHz / 128 Hz (520833 at 66.67 MHz)
    parameter bit USE_ARM9         = 1'b1,  // 1 = 5-stage pipelined gp32_arm9 + split 16KB I/D caches; 0 = legacy gba_cpu
    parameter bit ENABLE_IRAM_4000 = 1'b1,  // 0 = Real S3C2400X01 Bank 0 alias (GP32.sv); 1 = Legacy sim mailbox
    parameter bit CLK_SYS_66M         = 1'b0,  // 0 = 80.00 MHz (MiSTer); 1 = 66.6667 MHz (Analogue Pocket)
    parameter bit NO_ROT_FB           = 1'b0,  // 0 = 320x240 rotation FB (MiSTer); 1 = 2-line 240x320 streamer (Pocket)
    parameter bit ENABLE_DBG_OSD      = 1'b1,  // 1 = Include gp32_debug_osd overlay (MiSTer); 0 = Bypass (Pocket)
    parameter bit COLD_RST_KEEPS_BIOS = 1'b0   // 0 = dbg_cold_reset clears BIOS+GXB (MiSTer); 1 = clears GXB only to boot BIOS (Pocket)
) (
    input  logic        clk_sys,          // 80.00 MHz master system clock
    input  logic        rst_mem_in,       // Memory/ioctl reset (PLL unlock only — stays low during MiSTer RESET so boot0.rom autoloads!)
    input  logic        rst_in,           // System/CPU/peripheral reset (active high, from emu)

    // OSD Configuration
    input  logic        cfg_ram_32mb,     // 0 = 8 MB SDRAM, 1 = 32 MB SDRAM
    input  logic [1:0]  cfg_rot_mode,     // 00 = 90 deg CCW Landscape (GP32 default), 01 = 240x320, 10 = 270 deg
    input  logic        cfg_quick_boot,   // 1 = Jump to 0x0C00_0000 on reset if GXB loaded
    input  logic        cfg_fxe_bios_rom, // 0 = Built-in Quick-Boot SWI/IRQ Stub ROM on FXE boot, 1 = Loaded BIOS ROM

    // Debug & Bring-Up Controls
    input  logic [1:0]  dbg_hud_mode,     // 0 = Off, 1 = Compact Bar, 2 = Full Diagnostics Console
    input  logic        dbg_test_pat,     // 1 = RGB color bar video test pattern
    input  logic        dbg_cpu_turbo,    // 1 = force ce_cpu = 80.00 MHz (bypass MPLLCON)
    input  logic        dbg_cpu_pause,    // 1 = freeze CPU execution
    input  logic        dbg_cpu_step,     // rising edge = single-step 1 instruction when paused
    input  logic        dbg_audio_mute,   // 1 = mute audio output
    input  logic        dbg_cold_reset,   // 1 = cold reset clearing sticky BIOS/GXB flags

    // MiSTer hps_io Wall-Clock RTC [64:0]
    input  logic [64:0] rtc_in,

    // Controls (Active HIGH from MiSTer joystick)
    input  logic        btn_up,
    input  logic        btn_down,
    input  logic        btn_left,
    input  logic        btn_right,
    input  logic        btn_a,
    input  logic        btn_b,
    input  logic        btn_l,
    input  logic        btn_r,
    input  logic        btn_start,
    input  logic        btn_select,

    // hps_io Download (index 0 = BIOS, index 1 = GXB/uncompressed FXE)
    input  logic        ioctl_download,
    input  logic [7:0]  ioctl_index,
    input  logic        ioctl_wr,
    input  logic [24:0] ioctl_addr,
    input  logic [15:0] ioctl_dout,
    output logic        ioctl_wait,

    // hps_io SD Block Interface (SmartMedia .smc image)
    input  logic        img_mounted,      // 1-cycle pulse on mount/unmount
    input  logic        img_readonly,
    input  logic [63:0] img_size,         // Mounted .smc byte size (0 = unmounted)
    output logic [31:0] sd_lba,
    output logic        sd_rd,
    output logic        sd_wr,
    input  logic        sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din,
    output logic [15:0] sd_buff_din16,
    input  logic        sd_buff_wr,

    // Video Output (to MiSTer video_mixer)
    output logic        ce_pix,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_hblank,
    output logic        vga_vblank,

    // Stereo Audio Output (16-bit signed PCM)
    output logic [15:0] audio_l,
    output logic [15:0] audio_r,

    // External SDRAM Pins (sdram_pin domain, driven by sdram.sv)
    output logic [12:0] sdram_a,
    output logic [1:0]  sdram_ba,
    inout  wire  [15:0] sdram_dq,
    output logic        sdram_dqml,
    output logic        sdram_dqmh,
    output logic        sdram_nwe,
    output logic        sdram_ncas,
    output logic        sdram_nras,
    output logic        sdram_ncs,
    output logic        sdram_cke
);

    // -------------------------------------------------------------------------
    // Clocks & Resets
    // -------------------------------------------------------------------------
    logic rst_mem_s0, rst_mem_s1, rst_mem;
    logic rst_sys;
    logic rst_cpu;
    logic ce_cpu;
    logic ce_hclk;
    logic ce_pclk;
    logic sdram_init_done;
    logic irq_rtc_tick;
    logic irq_wdt;
    logic wdt_reset_req;
    logic [4:0] wdt_rst_cnt;
    logic wdt_soft_rst;
    logic periph_soft_rst;

    // Extend 1-cycle WDT reset pulse into a clean 16-cycle synchronous SoC soft-reset
    always_ff @(posedge clk_sys) begin
        if (rst_mem) begin
            wdt_rst_cnt <= 5'd0;
        end else if (wdt_reset_req) begin
            wdt_rst_cnt <= 5'd16;
        end else if (wdt_rst_cnt != 5'd0) begin
            wdt_rst_cnt <= wdt_rst_cnt - 5'd1;
        end
    end
    assign wdt_soft_rst = (wdt_rst_cnt != 5'd0);

    // 2-stage async-assert / sync-deassert reset for SDRAM, bus, ioctl_loader & SMC
    // (unaffected by MiSTer RESET so boot.rom / boot0.rom autoloads cleanly at core startup)
    always_ff @(posedge clk_sys or posedge rst_mem_in) begin
        if (rst_mem_in) begin
            rst_mem_s0 <= 1'b1;
            rst_mem_s1 <= 1'b1;
        end else begin
            rst_mem_s0 <= 1'b0;
            rst_mem_s1 <= rst_mem_s0;
        end
    end
    assign rst_mem = rst_mem_s1;

    // -------------------------------------------------------------------------
    // ioctl Sideloader & Soft-Reset Sticky Persistence (GAP-13)
    // -------------------------------------------------------------------------
    logic        dl_req;
    logic        dl_is_bios;
    logic [24:0] dl_addr;
    logic [15:0] dl_wdata;
    logic        dl_ready;
    logic        bios_loaded;
    logic        gxb_loaded;
    logic        dl_active;

    // Power-up initialized (not cleared by soft rst_sys so BIOS/GXB & loader telemetry persist across OSD resets;
    // cleared on dbg_cold_reset; loading a BIOS via index 0 or 2 clears stale gxb_loaded_persist so BIOS boots)
    /* verilator lint_off PROCASSINIT */
    logic        bios_loaded_persist = 1'b0;
    logic        gxb_loaded_persist  = 1'b0;
    logic        gxb_suppressed      = 1'b0; // Suppresses stale u_ioctl_loader.gxb_loaded after WDT/Cold-Reset BIOS reboot
    logic [23:0] dbg_bios_bytes_p    = 24'd0;
    logic [31:0] dbg_bios_word0_p    = 32'd0;
    logic [23:0] dbg_gxb_bytes_p     = 24'd0;
    logic [31:0] dbg_gxb_word0_p     = 32'd0;
    logic        dbg_fxe_det_p       = 1'b0;
    logic [15:0] dbg_fxe_key_p       = 16'd0;
    logic        dbg_fxe_err_p       = 1'b0;
    /* verilator lint_on PROCASSINIT */
    logic        bios_loaded_eff;
    logic        gxb_loaded_eff;
    logic        boot_vec_override;
    logic        use_bios_rom_eff;
    logic        is_bios_dl_now;
    logic        gxb_dl_rst;
    logic        dl_soft_rst;

    logic [23:0] ldr_bios_bytes;
    logic [31:0] ldr_bios_word0;
    logic [23:0] ldr_gxb_bytes;
    logic [31:0] ldr_gxb_word0;
    logic        ldr_fxe_detected;
    logic [15:0] ldr_fxe_keylen;
    logic        ldr_fxe_err;

    assign is_bios_dl_now  = ioctl_download && ((ioctl_index[5:0] == 6'd0) || (ioctl_index[5:0] == 6'd2));
    assign gxb_dl_rst      = ioctl_download && (ioctl_index[5:0] == 6'd1);
    assign dl_soft_rst     = gxb_dl_rst || is_bios_dl_now;
    assign periph_soft_rst = dl_soft_rst || wdt_soft_rst;

    always_ff @(posedge clk_sys) begin
        if (dbg_cold_reset) begin
            if (!COLD_RST_KEEPS_BIOS) begin
                bios_loaded_persist <= 1'b0;
                dbg_bios_bytes_p    <= 24'd0;
                dbg_bios_word0_p    <= 32'd0;
            end
            gxb_loaded_persist  <= 1'b0;
            gxb_suppressed      <= 1'b1;
            dbg_gxb_bytes_p     <= 24'd0;
            dbg_gxb_word0_p     <= 32'd0;
            dbg_fxe_det_p       <= 1'b0;
            dbg_fxe_key_p       <= 16'd0;
            dbg_fxe_err_p       <= 1'b0;
        end else begin
            if (bios_loaded) begin
                bios_loaded_persist <= 1'b1;
                dbg_bios_bytes_p    <= ldr_bios_bytes;
                dbg_bios_word0_p    <= ldr_bios_word0;
            end
            if (is_bios_dl_now || (wdt_reset_req && bios_loaded_persist)) begin
                gxb_loaded_persist <= 1'b0;
                gxb_suppressed     <= 1'b1;
                dbg_gxb_bytes_p    <= 24'd0;
                dbg_gxb_word0_p    <= 32'd0;
                dbg_fxe_det_p      <= 1'b0;
                dbg_fxe_key_p      <= 16'd0;
                dbg_fxe_err_p      <= 1'b0;
            end else if (gxb_dl_rst) begin
                gxb_suppressed <= 1'b0;
            end else if (!gxb_suppressed && (gxb_loaded || ldr_fxe_err)) begin
                if (gxb_loaded) gxb_loaded_persist <= 1'b1;
                dbg_gxb_bytes_p <= ldr_gxb_bytes;
                dbg_gxb_word0_p <= ldr_gxb_word0;
                dbg_fxe_det_p   <= ldr_fxe_detected;
                dbg_fxe_key_p   <= ldr_fxe_keylen;
                dbg_fxe_err_p   <= ldr_fxe_err;
            end
        end
    end

    assign bios_loaded_eff   = bios_loaded | bios_loaded_persist;
    assign gxb_loaded_eff    = ((gxb_loaded && !gxb_suppressed) | gxb_loaded_persist) && !is_bios_dl_now;
    assign boot_vec_override = cfg_quick_boot && gxb_loaded_eff;
    assign use_bios_rom_eff  = bios_loaded_eff && (!boot_vec_override || cfg_fxe_bios_rom);

    // -------------------------------------------------------------------------
    // Debug CPU Pause / Single-Step / Clock Override & Live Fault Monitors
    // -------------------------------------------------------------------------
    logic        cpu_done;
    logic [31:0] debug_cpu_pc;
    logic [31:0] debug_cpu_mixed;
    logic [31:0] debug_cpu_opcode;
    logic        dbg_step_prev;
    logic        dbg_step_pending;
    logic        dbg_step_clear;
    logic        ce_cpu_eff;

    logic [31:0] dbg_insn_count;
    logic        prev_trap_und;
    logic        prev_trap_swi;
    logic [7:0]  dbg_und_count;
    logic [31:0] dbg_und_pc;
    logic [31:0] dbg_und_opcode;
    logic [15:0] dbg_swi_count;
    logic [7:0]  dbg_swi_num;
    logic [31:0] dbg_swi_pc;
    logic        dbg_cp15_err;
    logic [15:0] dbg_cp15_info;
    logic        bus_unmapped_acc;
    logic        bus_unmapped_we;
    logic [31:0] bus_unmapped_addr;
    logic        dbg_unmap_hit;
    logic        dbg_unmap_we;
    logic [31:0] dbg_unmap_addr;
    logic        dbg_wdt_rst_req;

    logic        lcd_envid_mon;
    logic [3:0]  lcd_bpp_mon;
    logic [31:0] lcd_fb_mon;
    logic [31:0] clk_mpll_mon;
    logic        dbg_audio_act;

    // -------------------------------------------------------------------------
    // CPU & CP15 Sideband
    // -------------------------------------------------------------------------
    logic        cpu_irq;
    logic        cpu_fiq;
    logic        cpu_req;
    logic        cpu_burst_req;
    logic        cpu_we;
    logic [1:0]  cpu_size;
    logic [3:0]  cpu_be_ov;
    logic [31:0] cpu_addr;
    logic [31:0] cpu_wdata;
    logic        cpu_fill_valid;
    logic [1:0]  cpu_fill_word_idx;
    logic [31:0] cpu_fill_data;
    logic [31:0] cpu_rdata;
    logic        cpu_ready;

    logic        ic_req;
    logic        ic_burst_req;
    logic [31:0] ic_addr;
    logic        ic_fill_valid;
    logic [1:0]  ic_fill_word_idx;
    logic [31:0] ic_fill_data;
    logic [31:0] ic_rdata;
    logic        ic_ready;

    logic        bus_snoop_valid;
    logic [9:0]  bus_snoop_line;

    logic        cp15_req;
    logic        cp15_wr;
    logic [3:0]  cp15_crn;
    logic [3:0]  cp15_crm;
    logic [2:0]  cp15_op1;
    logic [2:0]  cp15_op2;
    logic [31:0] cp15_wdata;
    logic [31:0] cp15_rdata;

    logic        cp15_mmu_en;
    logic        cp15_high_vec;
    logic        cp15_sys_prot;
    logic        cp15_rom_prot;
    logic [31:14] cp15_ttbr;
    logic [31:0] cp15_dacr;
    logic [6:0]  cp15_fcse_pid;
    logic        cp15_tlb_inv;
    logic        cp15_icache_inv;
    logic        cp15_dcache_inv;
    logic        cp15_icache_mva_inv;
    logic        cp15_dcache_mva_inv;
    logic [7:0]  cp15_mva_lo;
    logic        cp15_wfi_req;
    logic        cp15_unhandled;

    logic        fault_dfsr_we;
    logic [7:0]  fault_dfsr_val;
    logic        fault_ifsr_we;
    logic [7:0]  fault_ifsr_val;
    logic        fault_far_we;
    logic [31:0] fault_far_val;

    // -------------------------------------------------------------------------
    // Bus Master & SDRAM Interconnect
    // -------------------------------------------------------------------------
    logic        lcd_req;
    logic [31:0] lcd_addr;
    logic [31:0] lcd_rdata;
    logic        lcd_ready;

    logic        dma_req;
    logic        dma_we;
    logic [1:0]  dma_size;
    logic [31:0] dma_addr;
    logic [31:0] dma_wdata;
    logic [31:0] dma_rdata;
    logic        dma_ready;

    logic        sdram_req;
    logic        sdram_we;
    logic [25:0] sdram_addr;
    logic [3:0]  sdram_be;
    logic [31:0] sdram_wdata;
    logic [31:0] sdram_rdata;
    logic        sdram_rvalid;
    logic [1:0]  sdram_rword_idx;
    logic        sdram_ready;

    // -------------------------------------------------------------------------
    // Unified SFR Peripheral MMIO Bus
    // -------------------------------------------------------------------------
    logic [15:0] mmio_addr;
    logic        mmio_we;
    logic [3:0]  mmio_be;
    logic [31:0] mmio_wdata;

    logic        sel_clkgen;  logic [31:0] rdata_clkgen;
    logic        sel_intc;    logic [31:0] rdata_intc;
    logic        sel_timers;  logic [31:0] rdata_timers;
    logic        sel_dma;     logic [31:0] rdata_dma;
    logic        sel_lcd;     logic [31:0] rdata_lcd;
    logic        sel_iis;     logic [31:0] rdata_iis;
    logic        sel_gpio;    logic [31:0] rdata_gpio;
    logic        sel_misc;    logic [31:0] rdata_misc;

    // -------------------------------------------------------------------------
    // Peripheral Interrupts, DMA Requests & Audio/SMC Sidebands
    // -------------------------------------------------------------------------
    logic        irq_lcd;
    logic [3:0]  irq_dma;
    logic        iis_dreq_tx;
    logic        dac_mute;
    logic [5:0]  dac_vol;

    logic        smc_req;
    logic        smc_we;
    logic [7:0]  smc_wdata;
    logic [7:0]  smc_rdata;
    logic        smc_ready;

    logic        smc_pb_read;
    logic [7:0]  smc_datatx;
    logic        smc_nre;
    logic        smc_nce;
    logic        smc_nwp;
    logic        smc_cle;
    logic        smc_ale;
    logic        smc_nwe;
    logic [7:0]  smc_datarx;
    logic        smc_rnb;
    logic        smc_busy;
    logic        smc_cd_n;
    logic        smc_wp_n;

    logic unused_debug_ok;
    assign unused_debug_ok = &{1'b0,
        debug_cpu_mixed[31:14]
    };

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            dbg_step_prev    <= 1'b0;
            dbg_step_pending <= 1'b0;
            dbg_insn_count   <= 32'd0;
            prev_trap_und    <= 1'b0;
            prev_trap_swi    <= 1'b0;
            dbg_und_count    <= 8'd0;
            dbg_und_pc       <= 32'd0;
            dbg_und_opcode   <= 32'd0;
            dbg_swi_count    <= 16'd0;
            dbg_swi_num      <= 8'd0;
            dbg_swi_pc       <= 32'd0;
            dbg_cp15_err     <= 1'b0;
            dbg_cp15_info    <= 16'd0;
            dbg_unmap_hit    <= 1'b0;
            dbg_unmap_we     <= 1'b0;
            dbg_unmap_addr   <= 32'd0;
            dbg_wdt_rst_req  <= 1'b0;
            lcd_envid_mon    <= 1'b0;
            lcd_bpp_mon      <= 4'd0;
            lcd_fb_mon       <= 32'd0;
            clk_mpll_mon     <= 32'h0002_A043; // Reset default MPLLCON
        end else begin
            dbg_step_prev <= dbg_cpu_step;
            if (!dbg_cpu_pause) begin
                dbg_step_pending <= 1'b0;
            end else if (dbg_cpu_step && !dbg_step_prev) begin
                dbg_step_pending <= 1'b1;
            end else if (dbg_step_pending && dbg_step_clear) begin
                dbg_step_pending <= 1'b0;
            end

            if (dl_soft_rst) begin
                dbg_insn_count   <= 32'd0;
                prev_trap_und    <= 1'b0;
                prev_trap_swi    <= 1'b0;
                dbg_und_count    <= 8'd0;
                dbg_und_pc       <= 32'd0;
                dbg_und_opcode   <= 32'd0;
                dbg_swi_count    <= 16'd0;
                dbg_swi_num      <= 8'd0;
                dbg_swi_pc       <= 32'd0;
                dbg_cp15_err     <= 1'b0;
                dbg_cp15_info    <= 16'd0;
                dbg_unmap_hit    <= 1'b0;
                dbg_unmap_we     <= 1'b0;
                dbg_unmap_addr   <= 32'd0;
                dbg_wdt_rst_req  <= 1'b0;
                lcd_envid_mon    <= 1'b0;
                lcd_bpp_mon      <= 4'd0;
                lcd_fb_mon       <= 32'd0;
            end else begin
                if (cpu_done) begin
                    dbg_insn_count <= dbg_insn_count + 32'd1;
                end

                // Capture Undefined / Unimplemented Instruction traps (sticky first/latest details)
                prev_trap_und <= debug_cpu_mixed[12];
                if (debug_cpu_mixed[12] && !prev_trap_und) begin
                    if (dbg_und_count != 8'hFF) dbg_und_count <= dbg_und_count + 8'd1;
                    dbg_und_pc     <= debug_cpu_pc;
                    dbg_und_opcode <= debug_cpu_opcode;
                end

                // Capture SWI calls (critical to detect homebrew calling BIOS SWI without a BIOS loaded)
                prev_trap_swi <= debug_cpu_mixed[13];
                if (debug_cpu_mixed[13] && !prev_trap_swi) begin
                    if (dbg_swi_count != 16'hFFFF) dbg_swi_count <= dbg_swi_count + 16'd1;
                    dbg_swi_num <= debug_cpu_opcode[7:0];
                    dbg_swi_pc  <= debug_cpu_pc;
                end

                // Capture Unhandled CP15 accesses
                if (cp15_unhandled) begin
                    dbg_cp15_err  <= 1'b1;
                    dbg_cp15_info <= {1'b0, cp15_wr, cp15_op1, cp15_crn, cp15_crm, cp15_op2};
                end

                // Capture Unmapped CPU bus accesses
                if (bus_unmapped_acc) begin
                    dbg_unmap_hit  <= 1'b1;
                    dbg_unmap_we   <= bus_unmapped_we;
                    dbg_unmap_addr <= bus_unmapped_addr;
                end

                // Capture Watchdog Timer reset enable or actual WDT reset pulse
                if (wdt_reset_req || (sel_misc && mmio_we && (mmio_addr == 16'h5000) && mmio_be[0] && mmio_wdata[5] && mmio_wdata[0])) begin
                    dbg_wdt_rst_req <= 1'b1;
                end
            end

            // Track LCDCON1 (ENVID + BPPMODE) and LCDSADDR1 (framebuffer byte address)
            if (sel_lcd && mmio_we && (mmio_addr[11:2] == 10'd0) && mmio_be[0]) begin
                lcd_envid_mon <= mmio_wdata[0];
                lcd_bpp_mon   <= mmio_wdata[4:1];
            end
            if (sel_lcd && mmio_we && (mmio_addr[11:2] == 10'd5)) begin
                lcd_fb_mon <= {1'b0, mmio_wdata[29:0], 1'b0};
            end

            // Track MPLLCON writes (0x1480_0004)
            if (sel_clkgen && mmio_we && (mmio_addr[4:2] == 3'd1)) begin
                clk_mpll_mon <= mmio_wdata;
            end
        end
    end

    assign ce_cpu_eff    = dbg_cpu_pause ? dbg_step_pending : (dbg_cpu_turbo ? 1'b1 : ce_cpu);
    assign dbg_audio_act = (audio_l != 16'd0) || (audio_r != 16'd0);

    // =========================================================================
    // 1. Clock & Reset Generator (0x1480_0000)
    // =========================================================================
    gp32_clkgen #(
        .CLK_SYS_66M (CLK_SYS_66M)
    ) u_clkgen (
        .clk_sys        (clk_sys),
        .rst_in         (rst_in | dbg_cold_reset),
        .sdram_init_done(sdram_init_done),
        .ioctl_download (dl_active | wdt_soft_rst),
        .rst_sys        (rst_sys),
        .rst_cpu        (rst_cpu),
        .ce_cpu         (ce_cpu),
        .ce_hclk        (ce_hclk),
        .ce_pclk        (ce_pclk),
        .ce_pix         (ce_pix),
        .mmio_sel       (sel_clkgen),
        .mmio_we        (mmio_we),
        .mmio_addr      (mmio_addr[4:0]),
        .mmio_be        (mmio_be),
        .mmio_wdata     (mmio_wdata),
        .mmio_rdata     (rdata_clkgen)
    );

    // =========================================================================
    // 2. External 16-bit SDRAM Controller
    // =========================================================================
    sdram #(
        .INIT_WAIT_CYCLES (SDRAM_INIT_WAIT),
        .REFRESH_CYCLES   (SDRAM_REFRESH)
    ) u_sdram (
        .clk_sys     (clk_sys),
        .rst_sys     (rst_mem),
        .sdram_req   (sdram_req),
        .sdram_we    (sdram_we),
        .sdram_addr  (sdram_addr),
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

    // =========================================================================
    // 3. hps_io BIOS / GXB / FXE Sideloader
    // =========================================================================
    gp32_ioctl_loader u_ioctl_loader (
        .clk_sys        (clk_sys),
        .rst_sys        (rst_mem | (!COLD_RST_KEEPS_BIOS && dbg_cold_reset)),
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
        .bios_loaded      (bios_loaded),
        .gxb_loaded       (gxb_loaded),
        .dl_active        (dl_active),
        .dbg_bios_bytes   (ldr_bios_bytes),
        .dbg_bios_word0   (ldr_bios_word0),
        .dbg_gxb_bytes    (ldr_gxb_bytes),
        .dbg_gxb_word0    (ldr_gxb_word0),
        .dbg_fxe_detected (ldr_fxe_detected),
        .dbg_fxe_keylen   (ldr_fxe_keylen),
        .dbg_fxe_err      (ldr_fxe_err)
    );

    // =========================================================================
    // 4. ARMv4T CPU Subsystem (5-Stage Pipelined gp32_arm9 + ARM920T MMU + Split 16KB I/D Caches)
    //    Compile-time parameter USE_ARM9=0 restores legacy arm7tdmi_wrap fallback.
    // =========================================================================
    generate
        if (USE_ARM9) begin : gen_arm9
            logic        arm_i_req, arm_i_ready, arm_i_abort;
            logic [7:0]  arm_i_abort_fsr;
            logic [31:0] arm_i_addr, arm_i_rdata;
            logic        arm_d_req, arm_d_we, arm_d_adv, arm_d_ready, arm_d_abort;
            logic [1:0]  arm_d_size;
            logic [31:0] arm_d_addr, arm_d_wdata, arm_d_rdata;
            logic        cpu_is_priv, if_fetched_out, if_skid_valid_out;
            logic [31:0] if_pc_out;

            logic        ic_mmu_req, ic_mmu_lookup_en, ic_mmu_ready;
            logic [31:0] ic_mmu_paddr, ic_mmu_rdata;
            logic        icache_bus_req, icache_bus_burst, icache_bus_ready;
            logic [31:0] icache_bus_addr;

            logic        dc_mmu_req, dc_mmu_we, dc_mmu_adv, dc_mmu_force_nc, dc_mmu_allow_buf, dc_mmu_ready;
            logic [1:0]  dc_mmu_size;
            logic [31:0] dc_mmu_paddr, dc_mmu_wdata, dc_mmu_rdata;
            logic        dcache_wfifo_empty;

            logic        walk_bus_req, walk_bus_ready;
            logic [31:0] walk_bus_addr;

            logic        d_snoop_valid;
            logic [9:0]  d_snoop_line;

            // 2:1 M_ICACHE bus mux (mutually exclusive: walker waits until ic_bus_busy == 0)
            assign ic_req           = walk_bus_req ? 1'b1          : icache_bus_req;
            assign ic_burst_req     = walk_bus_req ? 1'b0          : icache_bus_burst;
            assign ic_addr          = walk_bus_req ? walk_bus_addr : icache_bus_addr;
            assign icache_bus_ready = !walk_bus_req && ic_ready;
            assign walk_bus_ready   =  walk_bus_req && ic_ready;

            gp32_arm9 u_cpu (
                .clk_sys           (clk_sys),
                .rst_cpu           (rst_cpu),
                .ce_cpu            (ce_cpu_eff),
                .boot_vec_override (boot_vec_override),
                .boot_vec_addr     (32'h0C00_0000),
                .cpu_irq           (cpu_irq),
                .cpu_fiq           (cpu_fiq),
                .i_req             (arm_i_req),
                .i_addr            (arm_i_addr),
                .i_rdata           (arm_i_rdata),
                .i_ready           (arm_i_ready),
                .i_abort           (arm_i_abort),
                .i_abort_fsr       (arm_i_abort_fsr),
                .d_req             (arm_d_req),
                .d_we              (arm_d_we),
                .d_size            (arm_d_size),
                .d_addr            (arm_d_addr),
                .d_wdata           (arm_d_wdata),
                .d_adv             (arm_d_adv),
                .d_rdata           (arm_d_rdata),
                .d_ready           (arm_d_ready),
                .d_abort           (arm_d_abort),
                .cp15_req          (cp15_req),
                .cp15_wr           (cp15_wr),
                .cp15_crn          (cp15_crn),
                .cp15_crm          (cp15_crm),
                .cp15_op1          (cp15_op1),
                .cp15_op2          (cp15_op2),
                .cp15_wdata        (cp15_wdata),
                .cp15_rdata        (cp15_rdata),
                .cp15_high_vec     (cp15_high_vec),
                .cp15_wfi_req      (cp15_wfi_req),
                .cpu_is_priv       (cpu_is_priv),
                .if_fetched_out    (if_fetched_out),
                .if_pc_out         (if_pc_out),
                .if_skid_valid_out (if_skid_valid_out),
                .pabt_take         (fault_ifsr_we),
                .pabt_fsr_out      (fault_ifsr_val),
                .cpu_done          (cpu_done),
                .cpu_dispatch      (dbg_step_clear),
                .debug_cpu_pc      (debug_cpu_pc),
                .debug_cpu_mixed   (debug_cpu_mixed),
                .debug_cpu_opcode  (debug_cpu_opcode)
            );

            gp32_arm9_mmu u_mmu (
                .clk_sys            (clk_sys),
                .rst_sys            (rst_cpu),
                .cp15_mmu_en        (cp15_mmu_en),
                .cp15_sys_prot      (cp15_sys_prot),
                .cp15_rom_prot      (cp15_rom_prot),
                .cp15_ttbr          (cp15_ttbr),
                .cp15_dacr          (cp15_dacr),
                .cp15_fcse_pid      (cp15_fcse_pid),
                .cp15_tlb_inv       (cp15_tlb_inv),
                .cpu_is_priv        (cpu_is_priv),
                .if_fetched_in      (if_fetched_out),
                .if_pc_in           (if_pc_out),
                .if_skid_valid_in   (if_skid_valid_out),
                .i_req              (arm_i_req),
                .i_vaddr            (arm_i_addr),
                .i_rdata            (arm_i_rdata),
                .i_ready            (arm_i_ready),
                .i_abort            (arm_i_abort),
                .i_abort_fsr        (arm_i_abort_fsr),
                .ic_req             (ic_mmu_req),
                .ic_lookup_en       (ic_mmu_lookup_en),
                .ic_paddr           (ic_mmu_paddr),
                .ic_rdata           (ic_mmu_rdata),
                .ic_ready           (ic_mmu_ready),
                .ic_bus_busy        (!ic_mmu_ready || icache_bus_req),
                .d_req              (arm_d_req),
                .d_we               (arm_d_we),
                .d_size             (arm_d_size),
                .d_vaddr            (arm_d_addr),
                .d_wdata            (arm_d_wdata),
                .d_adv              (arm_d_adv),
                .d_rdata            (arm_d_rdata),
                .d_ready            (arm_d_ready),
                .d_abort            (arm_d_abort),
                .dc_req             (dc_mmu_req),
                .dc_we              (dc_mmu_we),
                .dc_size            (dc_mmu_size),
                .dc_paddr           (dc_mmu_paddr),
                .dc_wdata           (dc_mmu_wdata),
                .dc_force_nc        (dc_mmu_force_nc),
                .dc_allow_buf       (dc_mmu_allow_buf),
                .dc_adv             (dc_mmu_adv),
                .dc_rdata           (dc_mmu_rdata),
                .dc_ready           (dc_mmu_ready),
                .dcache_wfifo_empty (dcache_wfifo_empty),
                .walk_bus_req       (walk_bus_req),
                .walk_bus_addr      (walk_bus_addr),
                .walk_bus_rdata     (ic_rdata),
                .walk_bus_ready     (walk_bus_ready),
                .fault_dfsr_we      (fault_dfsr_we),
                .fault_dfsr_val     (fault_dfsr_val),
                .fault_far_we       (fault_far_we),
                .fault_far_val      (fault_far_val)
            );

            gp32_icache u_icache (
                .clk_sys            (clk_sys),
                .rst_sys            (rst_mem),
                .cfg_ram_32mb       (cfg_ram_32mb),
                .bios_loaded        (use_bios_rom_eff),
                .cache_flush        (rst_sys | periph_soft_rst | cp15_icache_inv),
                .cache_flush_mva    (cp15_icache_mva_inv),
                .cache_flush_mva_lo (cp15_mva_lo),
                .i_req            (ic_mmu_req),
                .i_lookup_en      (ic_mmu_lookup_en),
                .i_addr           (ic_mmu_paddr),
                .i_rdata          (ic_mmu_rdata),
                .i_ready          (ic_mmu_ready),
                .d_snoop_valid    (d_snoop_valid),
                .d_snoop_line     (d_snoop_line),
                .bus_snoop_valid  (bus_snoop_valid),
                .bus_snoop_line   (bus_snoop_line),
                .ic_bus_req       (icache_bus_req),
                .ic_bus_burst     (icache_bus_burst),
                .ic_bus_addr      (icache_bus_addr),
                .ic_fill_valid    (ic_fill_valid && !walk_bus_req),
                .ic_fill_word_idx (ic_fill_word_idx),
                .ic_fill_data     (ic_fill_data),
                .ic_bus_rdata     (ic_rdata),
                .ic_bus_ready     (icache_bus_ready)
            );

            gp32_dcache u_dcache (
                .clk_sys            (clk_sys),
                .rst_sys            (rst_mem),
                .cfg_ram_32mb       (cfg_ram_32mb),
                .bios_loaded        (use_bios_rom_eff),
                .cache_flush        (rst_sys | periph_soft_rst | cp15_dcache_inv),
                .cache_flush_mva    (cp15_dcache_mva_inv),
                .cache_flush_mva_lo (cp15_mva_lo),
                .d_req            (dc_mmu_req),
                .d_we             (dc_mmu_we),
                .d_size           (dc_mmu_size),
                .d_addr           (dc_mmu_paddr),
                .d_wdata          (dc_mmu_wdata),
                .d_force_nc       (dc_mmu_force_nc),
                .d_allow_buf      (dc_mmu_allow_buf),
                .d_adv            (dc_mmu_adv),
                .d_rdata          (dc_mmu_rdata),
                .d_ready          (dc_mmu_ready),
                .wfifo_empty_out  (dcache_wfifo_empty),
                .d_snoop_valid    (d_snoop_valid),
                .d_snoop_line     (d_snoop_line),
                .bus_snoop_valid  (bus_snoop_valid),
                .bus_snoop_line   (bus_snoop_line),
                .dc_bus_req       (cpu_req),
                .dc_bus_burst     (cpu_burst_req),
                .dc_bus_we        (cpu_we),
                .dc_bus_size      (cpu_size),
                .dc_bus_be_ov     (cpu_be_ov),
                .dc_bus_addr      (cpu_addr),
                .dc_bus_wdata     (cpu_wdata),
                .dc_fill_valid    (cpu_fill_valid),
                .dc_fill_word_idx (cpu_fill_word_idx),
                .dc_fill_data     (cpu_fill_data),
                .dc_bus_rdata     (cpu_rdata),
                .dc_bus_ready     (cpu_ready)
            );
        end else begin : gen_legacy_arm7
            assign cpu_burst_req  = 1'b0;
            assign cpu_be_ov      = 4'b0000;
            assign ic_req         = 1'b0;
            assign ic_burst_req   = 1'b0;
            assign ic_addr        = 32'd0;
            assign dbg_step_clear = cpu_done;
            assign fault_dfsr_we  = 1'b0;
            assign fault_dfsr_val = 8'd0;
            assign fault_ifsr_we  = 1'b0;
            assign fault_ifsr_val = 8'd0;
            assign fault_far_we   = 1'b0;
            assign fault_far_val  = 32'd0;

            logic unused_legacy_bus;
            assign unused_legacy_bus = &{1'b0, cpu_fill_valid, cpu_fill_word_idx, cpu_fill_data,
                                         ic_fill_valid, ic_fill_word_idx, ic_fill_data, ic_rdata, ic_ready,
                                         bus_snoop_valid, bus_snoop_line,
                                         cp15_sys_prot, cp15_rom_prot, cp15_ttbr, cp15_dacr,
                                         cp15_fcse_pid, cp15_tlb_inv, cp15_icache_inv,
                                         cp15_dcache_inv, cp15_wfi_req};

            arm7tdmi_wrap u_cpu (
                .clk_sys           (clk_sys),
                .rst_cpu           (rst_cpu),
                .ce_cpu            (ce_cpu_eff),
                .boot_vec_override (boot_vec_override),
                .boot_vec_addr     (32'h0C00_0000),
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
                .debug_cpu_mixed   (debug_cpu_mixed),
                .debug_cpu_opcode  (debug_cpu_opcode)
            );
        end
    endgenerate

    // =========================================================================
    // 5. ARM920T CP15 System Control Coprocessor
    // =========================================================================
    cp15_stub u_cp15 (
        .clk_sys         (clk_sys),
        .rst_sys         (rst_sys | periph_soft_rst),
        .ce_cpu          (USE_ARM9 ? 1'b1 : ce_cpu_eff),
        .cp15_req        (cp15_req),
        .cp15_wr         (cp15_wr),
        .cp15_crn        (cp15_crn),
        .cp15_crm        (cp15_crm),
        .cp15_op1        (cp15_op1),
        .cp15_op2        (cp15_op2),
        .cp15_wdata      (cp15_wdata),
        .cp15_rdata      (cp15_rdata),
        .fault_dfsr_we   (fault_dfsr_we),
        .fault_dfsr_val  (fault_dfsr_val),
        .fault_ifsr_we   (fault_ifsr_we),
        .fault_ifsr_val  (fault_ifsr_val),
        .fault_far_we    (fault_far_we),
        .fault_far_val   (fault_far_val),
        .cp15_mmu_en     (cp15_mmu_en),
        .cp15_high_vec   (cp15_high_vec),
        .cp15_sys_prot   (cp15_sys_prot),
        .cp15_rom_prot   (cp15_rom_prot),
        .cp15_ttbr       (cp15_ttbr),
        .cp15_dacr       (cp15_dacr),
        .cp15_fcse_pid   (cp15_fcse_pid),
        .cp15_tlb_inv        (cp15_tlb_inv),
        .cp15_icache_inv     (cp15_icache_inv),
        .cp15_dcache_inv     (cp15_dcache_inv),
        .cp15_icache_mva_inv (cp15_icache_mva_inv),
        .cp15_dcache_mva_inv (cp15_dcache_mva_inv),
        .cp15_mva_lo         (cp15_mva_lo),
        .cp15_wfi_req        (cp15_wfi_req),
        .cp15_unhandled      (cp15_unhandled)
    );

    // =========================================================================
    // 6. S3C2400X 5-Master Bus Arbiter & Memory Map
    // =========================================================================
    s3c2400_bus #(.ENABLE_IRAM_4000(ENABLE_IRAM_4000)) u_bus (
        .clk_sys           (clk_sys),
        .rst_sys           (rst_mem),
        .cfg_ram_32mb      (cfg_ram_32mb),
        .bios_loaded       (use_bios_rom_eff),
        .cache_flush       (rst_sys | periph_soft_rst),
        .dl_req            (dl_req),
        .dl_is_bios        (dl_is_bios),
        .dl_addr           (dl_addr),
        .dl_wdata          (dl_wdata),
        .dl_ready          (dl_ready),
        .lcd_req           (lcd_req),
        .lcd_addr          (lcd_addr),
        .lcd_rdata         (lcd_rdata),
        .lcd_ready         (lcd_ready),
        .dma_req           (dma_req),
        .dma_we            (dma_we),
        .dma_size          (dma_size),
        .dma_addr          (dma_addr),
        .dma_wdata         (dma_wdata),
        .dma_rdata         (dma_rdata),
        .dma_ready         (dma_ready),
        .cpu_req           (cpu_req),
        .cpu_burst_req     (cpu_burst_req),
        .cpu_we            (cpu_we),
        .cpu_size          (cpu_size),
        .cpu_be_ov         (cpu_be_ov),
        .cpu_addr          (cpu_addr),
        .cpu_wdata         (cpu_wdata),
        .cpu_fill_valid    (cpu_fill_valid),
        .cpu_fill_word_idx (cpu_fill_word_idx),
        .cpu_fill_data     (cpu_fill_data),
        .cpu_rdata         (cpu_rdata),
        .cpu_ready         (cpu_ready),
        .ic_req            (ic_req),
        .ic_burst_req      (ic_burst_req),
        .ic_addr           (ic_addr),
        .ic_fill_valid     (ic_fill_valid),
        .ic_fill_word_idx  (ic_fill_word_idx),
        .ic_fill_data      (ic_fill_data),
        .ic_rdata          (ic_rdata),
        .ic_ready          (ic_ready),
        .bus_snoop_valid   (bus_snoop_valid),
        .bus_snoop_line    (bus_snoop_line),
        .mmio_addr         (mmio_addr),
        .mmio_we           (mmio_we),
        .mmio_be           (mmio_be),
        .mmio_wdata        (mmio_wdata),
        .sel_clkgen        (sel_clkgen),
        .rdata_clkgen      (rdata_clkgen),
        .sel_intc          (sel_intc),
        .rdata_intc        (rdata_intc),
        .sel_timers   (sel_timers),
        .rdata_timers (rdata_timers),
        .sel_dma      (sel_dma),
        .rdata_dma    (rdata_dma),
        .sel_lcd      (sel_lcd),
        .rdata_lcd    (rdata_lcd),
        .sel_iis      (sel_iis),
        .rdata_iis    (rdata_iis),
        .sel_gpio     (sel_gpio),
        .rdata_gpio   (rdata_gpio),
        .sel_misc     (sel_misc),
        .rdata_misc   (rdata_misc),
        .smc_req      (smc_req),
        .smc_we       (smc_we),
        .smc_wdata    (smc_wdata),
        .smc_rdata    (smc_rdata),
        .smc_ready    (smc_ready),
        .smc_busy     (smc_busy),
        .sdram_req    (sdram_req),
        .sdram_we     (sdram_we),
        .sdram_addr   (sdram_addr),
        .sdram_be          (sdram_be),
        .sdram_wdata       (sdram_wdata),
        .sdram_rdata       (sdram_rdata),
        .sdram_rvalid      (sdram_rvalid),
        .sdram_rword_idx   (sdram_rword_idx),
        .sdram_ready       (sdram_ready),
        .dbg_unmapped_acc  (bus_unmapped_acc),
        .dbg_unmapped_we   (bus_unmapped_we),
        .dbg_unmapped_addr (bus_unmapped_addr)
    );

    // =========================================================================
    // 7. Interrupt Controller (0x1440_0000) & PWM Timers 0-4 (0x1510_0000)
    // =========================================================================
    s3c2400_timers_intc u_timers_intc (
        .clk_sys       (clk_sys),
        .rst_sys       (rst_sys | periph_soft_rst),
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
        .irq_eint      (8'd0),
        .irq_lcd       (irq_lcd),
        .irq_dma       (irq_dma),
        .irq_misc_mask ({22'd0, irq_wdt, irq_rtc_tick, 8'd0}),
        .cpu_irq       (cpu_irq),
        .cpu_fiq       (cpu_fiq)
    );

    // =========================================================================
    // 8. 4-Channel DMA Controller (0x1460_0000)
    // =========================================================================
    s3c2400_dma u_dma (
        .clk_sys     (clk_sys),
        .rst_sys     (rst_sys | periph_soft_rst),
        .ce_hclk     (ce_hclk),
        .mmio_sel    (sel_dma),
        .mmio_we     (mmio_we),
        .mmio_addr   (mmio_addr[6:0]),
        .mmio_be     (mmio_be),
        .mmio_wdata  (mmio_wdata),
        .mmio_rdata  (rdata_dma),
        .dreq_iis_tx (iis_dreq_tx),
        .dreq_iis_rx (1'b0),
        .dreq_ext    (4'd0),
        .bus_req     (dma_req),
        .bus_we      (dma_we),
        .bus_size    (dma_size),
        .bus_addr    (dma_addr),
        .bus_wdata   (dma_wdata),
        .bus_rdata   (dma_rdata),
        .bus_ready   (dma_ready),
        .irq_dma     (irq_dma)
    );

    // =========================================================================
    // 9. LCD Controller, Palette RAM, Rotator & Debug HUD Overlay (0x14A0_0000)
    // =========================================================================
    logic [7:0] lcd_vga_r, lcd_vga_g, lcd_vga_b;
    logic       lcd_vga_hs, lcd_vga_vs, lcd_vga_hblank, lcd_vga_vblank;

    s3c2400_lcd #(
        .NO_ROT_FB (NO_ROT_FB)
    ) u_lcd (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys | periph_soft_rst),
        .ce_pix       (ce_pix),
        .cfg_rot_mode (cfg_rot_mode),
        .mmio_sel     (sel_lcd),
        .mmio_we      (mmio_we),
        .mmio_addr    (mmio_addr[11:0]),
        .mmio_be      (mmio_be),
        .mmio_wdata   (mmio_wdata),
        .mmio_rdata   (rdata_lcd),
        .dma_req      (lcd_req),
        .dma_addr     (lcd_addr),
        .dma_rdata    (lcd_rdata),
        .dma_ready    (lcd_ready),
        .irq_lcd      (irq_lcd),
        .vga_r        (lcd_vga_r),
        .vga_g        (lcd_vga_g),
        .vga_b        (lcd_vga_b),
        .vga_hs       (lcd_vga_hs),
        .vga_vs       (lcd_vga_vs),
        .vga_hblank   (lcd_vga_hblank),
        .vga_vblank   (lcd_vga_vblank)
    );

    generate
        if (ENABLE_DBG_OSD) begin : gen_dbg_osd
            gp32_debug_osd u_dbg_osd (
                .clk_sys           (clk_sys),
                .rst_sys           (rst_sys),
                .ce_pix            (ce_pix),
                .dbg_hud_mode      (dbg_hud_mode),
                .dbg_test_pat      (dbg_test_pat),
                .dbg_cpu_pc        (debug_cpu_pc),
                .dbg_cpu_opcode    (debug_cpu_opcode),
                .dbg_cpu_mixed     (debug_cpu_mixed[11:0]),
                .dbg_insn_count    (dbg_insn_count),
                .dbg_bios_loaded   (bios_loaded_eff),
                .dbg_bios_bytes    (dbg_bios_bytes_p),
                .dbg_bios_word0    (dbg_bios_word0_p),
                .dbg_gxb_loaded    (gxb_loaded_eff),
                .dbg_gxb_bytes     (dbg_gxb_bytes_p),
                .dbg_gxb_word0     (dbg_gxb_word0_p),
                .dbg_fxe_detected  (dbg_fxe_det_p),
                .dbg_fxe_keylen    (dbg_fxe_key_p),
                .dbg_fxe_err       (dbg_fxe_err_p),
                .dbg_und_count     (dbg_und_count),
                .dbg_und_pc        (dbg_und_pc),
                .dbg_und_opcode    (dbg_und_opcode),
                .dbg_swi_count     (dbg_swi_count),
                .dbg_swi_num       (dbg_swi_num),
                .dbg_swi_pc        (dbg_swi_pc),
                .dbg_cp15_err      (dbg_cp15_err),
                .dbg_cp15_info     (dbg_cp15_info),
                .dbg_cp15_mmu_en   (cp15_mmu_en),
                .dbg_cp15_high_vec (cp15_high_vec),
                .dbg_unmap_hit     (dbg_unmap_hit),
                .dbg_unmap_we      (dbg_unmap_we),
                .dbg_unmap_addr    (dbg_unmap_addr),
                .dbg_wdt_rst_req   (dbg_wdt_rst_req),
                .dbg_lcd_envid     (lcd_envid_mon),
                .dbg_lcd_bpp       (lcd_bpp_mon),
                .dbg_lcd_fb        (lcd_fb_mon),
                .dbg_clk_mpll      (clk_mpll_mon),
                .dbg_smc_present   (~smc_cd_n),
                .dbg_smc_rnb       (smc_rnb),
                .dbg_irq           (cpu_irq),
                .dbg_fiq           (cpu_fiq),
                .dbg_audio_act     (dbg_audio_act),
                .dbg_btns          ({btn_start, btn_select, btn_r, btn_l, btn_b, btn_a, btn_right, btn_left, btn_down, btn_up}),
                .in_r              (lcd_vga_r),
                .in_g              (lcd_vga_g),
                .in_b              (lcd_vga_b),
                .in_hs             (lcd_vga_hs),
                .in_vs             (lcd_vga_vs),
                .in_hblank         (lcd_vga_hblank),
                .in_vblank         (lcd_vga_vblank),
                .out_r             (vga_r),
                .out_g             (vga_g),
                .out_b             (vga_b),
                .out_hs            (vga_hs),
                .out_vs            (vga_vs),
                .out_hblank        (vga_hblank),
                .out_vblank        (vga_vblank)
            );
        end else begin : gen_no_dbg_osd
            logic unused_dbg_osd;
            assign unused_dbg_osd = &{1'b0,
                dbg_hud_mode, dbg_test_pat, debug_cpu_pc, debug_cpu_opcode, debug_cpu_mixed[11:0],
                dbg_insn_count, dbg_bios_bytes_p, dbg_bios_word0_p, dbg_gxb_bytes_p, dbg_gxb_word0_p,
                dbg_fxe_det_p, dbg_fxe_key_p, dbg_fxe_err_p, dbg_und_count, dbg_und_pc, dbg_und_opcode,
                dbg_swi_count, dbg_swi_num, dbg_swi_pc, dbg_cp15_err, dbg_cp15_info, dbg_unmap_hit,
                dbg_unmap_we, dbg_unmap_addr, dbg_wdt_rst_req, lcd_envid_mon, lcd_bpp_mon, lcd_fb_mon,
                clk_mpll_mon, dbg_audio_act
            };
            assign vga_r      = lcd_vga_r;
            assign vga_g      = lcd_vga_g;
            assign vga_b      = lcd_vga_b;
            assign vga_hs     = lcd_vga_hs;
            assign vga_vs     = lcd_vga_vs;
            assign vga_hblank = lcd_vga_hblank;
            assign vga_vblank = lcd_vga_vblank;
        end
    endgenerate

    // =========================================================================
    // 10. IIS / I2S Stereo Audio Controller (0x1550_8000 / 0x1550_0000)
    // =========================================================================
    s3c2400_iis u_iis (
        .clk_sys    (clk_sys),
        .rst_sys    (rst_sys | periph_soft_rst),
        .ce_pclk    (ce_pclk),
        .mmio_sel   (sel_iis),
        .mmio_we    (mmio_we),
        .mmio_addr  (mmio_addr[4:0]),
        .mmio_be    (mmio_be),
        .mmio_wdata (mmio_wdata),
        .mmio_rdata (rdata_iis),
        .dac_mute   (dac_mute | dbg_audio_mute),
        .dac_vol    (dac_vol),
        .dreq_tx    (iis_dreq_tx),
        .audio_l    (audio_l),
        .audio_r    (audio_r)
    );

    // =========================================================================
    // 11. GPIO Ports A-G, GP32 Controls & UDA1330ATS L3 Decoder (0x1560_0000)
    // =========================================================================
    s3c2400_gpio u_gpio (
        .clk_sys     (clk_sys),
        .rst_sys     (rst_sys | periph_soft_rst),
        .mmio_sel    (sel_gpio),
        .mmio_we     (mmio_we),
        .mmio_addr   (mmio_addr[6:0]),
        .mmio_be     (mmio_be),
        .mmio_wdata  (mmio_wdata),
        .mmio_rdata  (rdata_gpio),
        .btn_up      (btn_up),
        .btn_down    (btn_down),
        .btn_left    (btn_left),
        .btn_right   (btn_right),
        .btn_a       (btn_a),
        .btn_b       (btn_b),
        .btn_l       (btn_l),
        .btn_r       (btn_r),
        .btn_start   (btn_start),
        .btn_select  (btn_select),
        .smc_pb_read (smc_pb_read),
        .smc_datatx  (smc_datatx),
        .smc_nre     (smc_nre),
        .smc_nce     (smc_nce),
        .smc_nwp     (smc_nwp),
        .smc_cle     (smc_cle),
        .smc_ale     (smc_ale),
        .smc_nwe     (smc_nwe),
        .smc_datarx  (smc_datarx),
        .smc_rnb     (smc_rnb),
        .smc_cd_n    (smc_cd_n),
        .smc_wp_n    (smc_wp_n),
        .dac_mute    (dac_mute),
        .dac_vol     (dac_vol)
    );

    // =========================================================================
    // 12. Miscellaneous Peripheral Stubs & Memory Controller (+ Real RTC Tick)
    // =========================================================================
    s3c2400_misc_stubs #(
        .RTC_TICK_DIV (RTC_TICK_DIV)
    ) u_misc_stubs (
        .clk_sys       (clk_sys),
        .rst_sys       (rst_sys | periph_soft_rst),
        .ce_pclk       (ce_pclk),
        .rtc_in        (rtc_in),
        .mmio_sel      (sel_misc),
        .mmio_we       (mmio_we),
        .mmio_addr     (mmio_addr[15:0]),
        .mmio_be       (mmio_be),
        .mmio_wdata    (mmio_wdata),
        .mmio_rdata    (rdata_misc),
        .irq_rtc_tick  (irq_rtc_tick),
        .irq_wdt       (irq_wdt),
        .wdt_reset_req (wdt_reset_req)
    );

    // =========================================================================
    // 13. SmartMedia NAND Flash Controller (.smc via hps_io SD Block)
    // =========================================================================
    gp32_smc u_smc (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_mem),
        .bus_req      (smc_req),
        .bus_we       (smc_we),
        .bus_wdata    (smc_wdata),
        .bus_rdata    (smc_rdata),
        .bus_ready    (smc_ready),
        .smc_pb_read  (smc_pb_read),
        .smc_datatx   (smc_datatx),
        .smc_nre      (smc_nre),
        .smc_nwe      (smc_nwe),
        .smc_cle      (smc_cle),
        .smc_ale      (smc_ale),
        .smc_nce      (smc_nce),
        .smc_nwp      (smc_nwp),
        .smc_datarx   (smc_datarx),
        .smc_rnb      (smc_rnb),
        .smc_busy     (smc_busy),
        .smc_cd_n     (smc_cd_n),
        .smc_wp_n     (smc_wp_n),
        .img_mounted  (img_mounted),
        .img_readonly (img_readonly),
        .img_size     (img_size),
        .sd_lba       (sd_lba),
        .sd_rd        (sd_rd),
        .sd_wr        (sd_wr),
        .sd_ack       (sd_ack),
        .sd_buff_addr (sd_buff_addr),
        .sd_buff_dout  (sd_buff_dout),
        .sd_buff_din   (sd_buff_din),
        .sd_buff_din16 (sd_buff_din16),
        .sd_buff_wr    (sd_buff_wr)
    );

endmodule
