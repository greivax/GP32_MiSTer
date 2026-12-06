// tb_gp32_boot.sv — Milestone 6 End-to-End Full-SoC GP32 Boot Integration Testbench
// Instantiates the COMPLETE gp32_top (exact ARCHITECTURE.md §6.1 interface) with:
//   - GHDL-synthesized patched GBA_MiSTer ARM7TDMI CPU + cp15_stub
//   - gp32_clkgen, sdram, gp32_ioctl_loader, s3c2400_bus, gp32_boot_stub_rom, s3c2400_misc_stubs
//   - s3c2400_timers_intc, s3c2400_dma, s3c2400_lcd, s3c2400_iis, s3c2400_gpio, gp32_smc
// Boots an uncompressed ".fxe " GP32 homebrew binary via ioctl_index=1 (with BIOS vectors via ioctl_index=0)
// and verifies CP15, MPLLCON clock ramp, GPIO buttons, SmartMedia Read ID, Timer0 IRQ,
// 16bpp LCD setup + live HDMI raster/sync, and DMA2 -> IIS stereo audio output!
`timescale 1ns/1ps

module tb_gp32_boot;

    // -------------------------------------------------------------------------
    // 100.00 MHz Master Clock & gp32_top Signals
    // -------------------------------------------------------------------------
    logic clk_sys = 1'b0;
    always #5.0 clk_sys = ~clk_sys;

    logic        rst_mem_in     = 1'b1;
    logic        rst_in         = 1'b1;
    logic        cfg_ram_32mb   = 1'b0;
    logic [1:0]  cfg_rot_mode   = 2'b00; // 90 deg CCW Landscape (GP32 default)
    logic        cfg_quick_boot = 1'b1;

    // Debug & Bring-Up Controls
    logic [1:0]  dbg_hud_mode   = 2'd0;
    logic        dbg_test_pat   = 1'b0;
    logic        dbg_cpu_turbo  = 1'b0;
    logic        dbg_cpu_pause  = 1'b0;
    logic        dbg_cpu_step   = 1'b0;
    logic        dbg_audio_mute = 1'b0;
    logic        dbg_cold_reset = 1'b0;

    // Hold Button A and START active-HIGH so ARM homebrew reads active-LOW PBDAT[14]=0, PEDAT[6]=0
    logic btn_up     = 1'b0;
    logic btn_down   = 1'b0;
    logic btn_left   = 1'b0;
    logic btn_right  = 1'b0;
    logic btn_a      = 1'b1;
    logic btn_b      = 1'b0;
    logic btn_l      = 1'b0;
    logic btn_r      = 1'b0;
    logic btn_start  = 1'b1;
    logic btn_select = 1'b0;

    // hps_io Download
    logic        ioctl_download = 1'b0;
    logic [7:0]  ioctl_index    = 8'd0;
    logic        ioctl_wr       = 1'b0;
    logic [24:0] ioctl_addr     = 25'd0;
    logic [15:0] ioctl_dout     = 16'd0;
    logic        ioctl_wait;

    // hps_io SmartMedia SD Interface
    logic        img_mounted  = 1'b0;
    logic        img_readonly = 1'b0;
    logic [63:0] img_size     = 64'd0;
    logic [31:0] sd_lba;
    logic        sd_rd;
    logic        sd_wr;
    logic        sd_ack       = 1'b0;
    logic [8:0]  sd_buff_addr = 9'd0;
    logic [7:0]  sd_buff_dout = 8'd0;
    logic [7:0]  sd_buff_din;
    logic        sd_buff_wr   = 1'b0;

    // Video & Audio Outputs
    logic        ce_pix;
    logic [7:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs, vga_hblank, vga_vblank;
    logic [15:0] audio_l, audio_r;

    // External 16-bit SDRAM Pins
    logic [12:0] sdram_a;
    logic [1:0]  sdram_ba;
    wire  [15:0] sdram_dq;
    logic        sdram_dqml, sdram_dqmh, sdram_nwe, sdram_ncas, sdram_nras, sdram_ncs, sdram_cke;

    // -------------------------------------------------------------------------
    // Complete GP32 SoC DUT (gp32_top)
    // -------------------------------------------------------------------------
    gp32_top #(
        .SDRAM_INIT_WAIT (16),
        .SDRAM_REFRESH   (768)
    ) u_dut (
        .clk_sys        (clk_sys),
        .rst_mem_in     (rst_mem_in),
        .rst_in         (rst_in),
        .cfg_ram_32mb     (cfg_ram_32mb),
        .cfg_rot_mode     (cfg_rot_mode),
        .cfg_quick_boot   (cfg_quick_boot),
        .cfg_fxe_bios_rom (1'b1),
        .dbg_hud_mode   (dbg_hud_mode),
        .dbg_test_pat   (dbg_test_pat),
        .dbg_cpu_turbo  (dbg_cpu_turbo),
        .dbg_cpu_pause  (dbg_cpu_pause),
        .dbg_cpu_step   (dbg_cpu_step),
        .dbg_audio_mute (dbg_audio_mute),
        .dbg_cold_reset (dbg_cold_reset),
        .rtc_in         (65'd0),
        .btn_up         (btn_up),
        .btn_down       (btn_down),
        .btn_left       (btn_left),
        .btn_right      (btn_right),
        .btn_a          (btn_a),
        .btn_b          (btn_b),
        .btn_l          (btn_l),
        .btn_r          (btn_r),
        .btn_start      (btn_start),
        .btn_select     (btn_select),
        .ioctl_download (ioctl_download),
        .ioctl_index    (ioctl_index),
        .ioctl_wr       (ioctl_wr),
        .ioctl_addr     (ioctl_addr),
        .ioctl_dout     (ioctl_dout),
        .ioctl_wait     (ioctl_wait),
        .img_mounted    (img_mounted),
        .img_readonly   (img_readonly),
        .img_size       (img_size),
        .sd_lba         (sd_lba),
        .sd_rd          (sd_rd),
        .sd_wr          (sd_wr),
        .sd_ack         (sd_ack),
        .sd_buff_addr   (sd_buff_addr),
        .sd_buff_dout   (sd_buff_dout),
        .sd_buff_din    (sd_buff_din),
        .sd_buff_din16  (),
        .sd_buff_wr     (sd_buff_wr),
        .ce_pix         (ce_pix),
        .vga_r          (vga_r),
        .vga_g          (vga_g),
        .vga_b          (vga_b),
        .vga_hs         (vga_hs),
        .vga_vs         (vga_vs),
        .vga_hblank     (vga_hblank),
        .vga_vblank     (vga_vblank),
        .audio_l        (audio_l),
        .audio_r        (audio_r),
        .sdram_a        (sdram_a),
        .sdram_ba       (sdram_ba),
        .sdram_dq       (sdram_dq),
        .sdram_dqml     (sdram_dqml),
        .sdram_dqmh     (sdram_dqmh),
        .sdram_nwe      (sdram_nwe),
        .sdram_ncas     (sdram_ncas),
        .sdram_nras     (sdram_nras),
        .sdram_ncs      (sdram_ncs),
        .sdram_cke      (sdram_cke)
    );

    // -------------------------------------------------------------------------
    // Behavioral 16-bit SDRAM Device Model (CL=3, BL=8 Read, Single Write)
    // Covers 32 KB System RAM (0x000000..0x007FFF) & 4 KB BIOS (0x800000..0x800FFF)
    // -------------------------------------------------------------------------
    logic [15:0] sdram_ram_mem  [0:16383];
    logic [15:0] sdram_bios_mem [0:2047];

    logic [12:0] open_row  [0:3];
    logic        row_valid [0:3];
    logic [15:0] rd_pipe0, rd_pipe1, rd_pipe2;
    logic        rd_en0, rd_en1, rd_en2;
    logic [2:0]  rd_burst_rem;
    logic [24:0] rd_burst_wa;

    assign sdram_dq = rd_en2 ? rd_pipe2 : 16'hZZZZ;

    function automatic logic [15:0] sdram_model_read(input logic [24:0] waddr);
        if (waddr[24:11] == 14'h0800) begin
            sdram_model_read = sdram_bios_mem[waddr[10:0]];
        end else if (waddr[24:14] == 11'd0) begin
            sdram_model_read = sdram_ram_mem[waddr[13:0]];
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
                4'b0100: begin // Single-Location WRITE (WriteBurst=1)
                    logic [24:0] wa;
                    wa = {sdram_a[9], sdram_ba, open_row[sdram_ba], sdram_a[8:0]};
                    if (wa[24:11] == 14'h0800) begin
                        if (!sdram_a[11]) sdram_bios_mem[wa[10:0]][7:0]  <= sdram_dq[7:0];
                        if (!sdram_a[12]) sdram_bios_mem[wa[10:0]][15:8] <= sdram_dq[15:8];
                    end else if (wa[24:14] == 11'd0) begin
                        if (!sdram_a[11]) sdram_ram_mem[wa[13:0]][7:0]  <= sdram_dq[7:0];
                        if (!sdram_a[12]) sdram_ram_mem[wa[13:0]][15:8] <= sdram_dq[15:8];
                    end
                    if (sdram_a[10]) row_valid[sdram_ba] <= 1'b0;
                end
                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Helper Functions & Tasks
    // -------------------------------------------------------------------------
    int errors = 0;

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

    task automatic ioctl_write_word(input logic [7:0] idx, input logic [24:0] byte_addr, input logic [31:0] w);
        ioctl_write_hw(idx, byte_addr,         w[15:0]);
        ioctl_write_hw(idx, byte_addr + 25'd2, w[31:16]);
    endtask

    // -------------------------------------------------------------------------
    // BIOS Vector Table & Full-SoC Uncompressed .fxe Homebrew Image
    // -------------------------------------------------------------------------
    logic [31:0] bios_words [0:15];
    logic [31:0] gxb_words  [0:191];

    // Live audio & video monitors
    logic        audio_seen = 1'b0;
    int          hsync_pulses = 0;
    logic        prev_hs = 1'b0;

    always_ff @(posedge clk_sys) begin
        if (!rst_in) begin
            if ((audio_l == 16'h1234) && (audio_r == 16'h5678)) begin
                audio_seen <= 1'b1;
            end
            if (ce_pix) begin
                if (vga_hs && !prev_hs) hsync_pulses <= hsync_pulses + 1;
                prev_hs <= vga_hs;
            end
        end
    end

    initial begin
        integer i;
        int cycles;
        logic [31:0] mb_done, val;

        for (i = 0; i < 16384; i = i + 1) sdram_ram_mem[i]  = 16'h0000;
        for (i = 0; i < 2048;  i = i + 1) sdram_bios_mem[i] = 16'h0000;
        for (i = 0; i < 16;    i = i + 1) bios_words[i]     = 32'hE1A00000;
        for (i = 0; i < 192;   i = i + 1) gxb_words[i]      = 32'hE1A00000;

        // BIOS Vector Table at 0x0000_0000 (IRQ vector -> 0x0C00_02C0)
        bios_words[ 0] = 32'hEAFFFFFE;
        bios_words[ 6] = 32'hE59FF018; // 0x18 IRQ: LDR PC, [PC, #0x18] -> 0x38
        bios_words[14] = 32'h0C0002C0; // 0x38 IRQ handler address

        // GP32 Homebrew Binary (exercises CP15, MPLLCON, GPIO, SMC, LCD, DMA2->IIS, Timer0 IRQ)
        gxb_words[  0] = 32'hE59FD1F8; // 0xc000000: LDR SP, =0x40000F00
        gxb_words[  1] = 32'hE59FA1FC; // 0xc000004: LDR R10, =0x40000000
        gxb_words[  2] = 32'hEE100F10; // 0xc000008: MRC p15, 0, R0, c0, c0, 0
        gxb_words[  3] = 32'hE58A0000; // 0xc00000c: STR R0, [R10, #0x00] (MB_CP15_ID)
        gxb_words[  4] = 32'hE3B00001; // 0xc000010: MOVS R0, #1
        gxb_words[  5] = 32'hEE17FF7A; // 0xc000014: MRC p15, 0, R15, c7, c10, 3
        gxb_words[  6] = 32'h1AFFFFFD; // 0xc000018: BNE cache_loop
        gxb_words[  7] = 32'hE59F41E8; // 0xc00001c: LDR R4, =0x14800000
        gxb_words[  8] = 32'hE3A00003; // 0xc000020: MOV R0, #3 (CLKDIVN 1:2:4)
        gxb_words[  9] = 32'hE5840014; // 0xc000024: STR R0, [R4, #0x14]
        gxb_words[ 10] = 32'hE59F01E0; // 0xc000028: LDR R0, =0x0003A011 (132 MHz)
        gxb_words[ 11] = 32'hE5840004; // 0xc00002c: STR R0, [R4, #0x04] (MPLLCON)
        gxb_words[ 12] = 32'hE59F51DC; // 0xc000030: LDR R5, =0x15600000 (GPIO)
        gxb_words[ 13] = 32'hE595000C; // 0xc000034: LDR R0, [R5, #0x0C] (PBDAT)
        gxb_words[ 14] = 32'hE58A0004; // 0xc000038: STR R0, [R10, #0x04] (MB_PBDAT)
        gxb_words[ 15] = 32'hE5950030; // 0xc00003c: LDR R0, [R5, #0x30] (PEDAT)
        gxb_words[ 16] = 32'hE58A0008; // 0xc000040: STR R0, [R10, #0x08] (MB_PEDAT)
        gxb_words[ 17] = 32'hE59F1230; // 0xc000044: LDR R1, =0x140 (SMC nCE=0)
        gxb_words[ 18] = 32'hE5851024; // 0xc000048: STR R1, [R5, #0x24]
        gxb_words[ 19] = 32'hE3A00001; // 0xc00004c: PBCON write
        gxb_words[ 20] = 32'hE5850008; // 0xc000050: STR PBCON
        gxb_words[ 21] = 32'hE3A00090; // 0xc000054: CMD 0x90 (Read ID)
        gxb_words[ 22] = 32'hE585000C; // 0xc000058: STR PBDAT
        gxb_words[ 23] = 32'hE59F0204; // 0xc00005c: CLE=1, nWE=1
        gxb_words[ 24] = 32'hE5850030; // 0xc000060: STR PEDAT
        gxb_words[ 25] = 32'hE59F0200; // 0xc000064: CLE=1, nWE=0
        gxb_words[ 26] = 32'hE5850030; // 0xc000068: STR PEDAT
        gxb_words[ 27] = 32'hE59F0204; // 0xc00006c: CLE=0, nWE=1
        gxb_words[ 28] = 32'hE5850030; // 0xc000070: STR PEDAT
        gxb_words[ 29] = 32'hE3A00000; // 0xc000074: ADDR 0x00
        gxb_words[ 30] = 32'hE585000C; // 0xc000078: STR PBDAT
        gxb_words[ 31] = 32'hE59F01EC; // 0xc00007c: ALE=1, nWE=1
        gxb_words[ 32] = 32'hE5850030; // 0xc000080: STR PEDAT
        gxb_words[ 33] = 32'hE59F01E8; // 0xc000084: ALE=1, nWE=0
        gxb_words[ 34] = 32'hE5850030; // 0xc000088: STR PEDAT
        gxb_words[ 35] = 32'hE59F01E4; // 0xc00008c: ALE=0, nWE=1
        gxb_words[ 36] = 32'hE5850030; // 0xc000090: STR PEDAT
        gxb_words[ 37] = 32'hE3A00000; // 0xc000094: PBCON read
        gxb_words[ 38] = 32'hE5850008; // 0xc000098: STR PBCON
        gxb_words[ 39] = 32'hE59F21DC; // 0xc00009c: LDR R2, =0x40 (nRE=0, nCE=0)
        gxb_words[ 40] = 32'hE5852024; // 0xc0000a0: STR PDDAT (nRE falling)
        gxb_words[ 41] = 32'hE595300C; // 0xc0000a4: LDR R3, PBDAT (Mfg=0xEC)
        gxb_words[ 42] = 32'hE20330FF; // 0xc0000a8: AND R3, #0xFF
        gxb_words[ 43] = 32'hE5851024; // 0xc0000ac: nRE=1
        gxb_words[ 44] = 32'hE5852024; // 0xc0000b0: nRE=0 (Dev=0x73)
        gxb_words[ 45] = 32'hE595000C; // 0xc0000b4: LDR R0, PBDAT
        gxb_words[ 46] = 32'hE20000FF; // 0xc0000b8: AND R0, #0xFF
        gxb_words[ 47] = 32'hE5851024; // 0xc0000bc: nRE=1
        gxb_words[ 48] = 32'hE1833400; // 0xc0000c0: ORR R3, R3, R0, LSL #8 -> 0x73EC
        gxb_words[ 49] = 32'hE58A300C; // 0xc0000c4: STR R3, [R10, #0x0C] (MB_SMC_ID)
        gxb_words[ 50] = 32'hE59F615C; // 0xc0000c8: LDR R6, =0x0C002000 (FB)
        gxb_words[ 51] = 32'hE59F0180; // 0xc0000cc: LDR R0, =0x07C0F801
        gxb_words[ 52] = 32'hE5860000; // 0xc0000d0: STR FB line 0
        gxb_words[ 53] = 32'hE5860004; // 0xc0000d4: STR FB line 0
        gxb_words[ 54] = 32'hE59F1178; // 0xc0000d8: LDR R1, =0x003E003F
        gxb_words[ 55] = 32'hE5861008; // 0xc0000dc: STR FB line 1
        gxb_words[ 56] = 32'hE586100C; // 0xc0000e0: STR FB line 1
        gxb_words[ 57] = 32'hE5860010; // 0xc0000e4: STR FB line 2
        gxb_words[ 58] = 32'hE5860014; // 0xc0000e8: STR FB line 2
        gxb_words[ 59] = 32'hE5861018; // 0xc0000ec: STR FB line 3
        gxb_words[ 60] = 32'hE586101C; // 0xc0000f0: STR FB line 3
        gxb_words[ 61] = 32'hE59F7124; // 0xc0000f4: LDR R7, =0x14A00000 (LCD)
        gxb_words[ 62] = 32'hE59F0144; // 0xc0000f8: LINEVAL=3
        gxb_words[ 63] = 32'hE5870004; // 0xc0000fc: STR LCDCON2
        gxb_words[ 64] = 32'hE59F0140; // 0xc000100: HOZVAL=3
        gxb_words[ 65] = 32'hE5870008; // 0xc000104: STR LCDCON3
        gxb_words[ 66] = 32'hE59F013C; // 0xc000108: HWSWP=1, FRM565=0
        gxb_words[ 67] = 32'hE5870010; // 0xc00010c: STR LCDCON5
        gxb_words[ 68] = 32'hE59F0128; // 0xc000110: LCDSADDR1
        gxb_words[ 69] = 32'hE5870014; // 0xc000114: STR LCDSADDR1
        gxb_words[ 70] = 32'hE3A00004; // 0xc000118: PAGEWIDTH=4
        gxb_words[ 71] = 32'hE587001C; // 0xc00011c: STR LCDSADDR3
        gxb_words[ 72] = 32'hE59F0128; // 0xc000120: BPPMODE=16bpp, ENVID=1
        gxb_words[ 73] = 32'hE5870000; // 0xc000124: STR LCDCON1
        gxb_words[ 74] = 32'hE59F6100; // 0xc000128: LDR R6, =0x0C001000 (Audio Buf)
        gxb_words[ 75] = 32'hE59F0108; // 0xc00012c: LDR R0, =0x56781234
        gxb_words[ 76] = 32'hE3A01010; // 0xc000130: MOV R1, #16
        gxb_words[ 77] = 32'hE4860004; // 0xc000134: STR R0, [R6], #4
        gxb_words[ 78] = 32'hE2511001; // 0xc000138: SUBS R1, R1, #1
        gxb_words[ 79] = 32'h1AFFFFFC; // 0xc00013c: BNE aud_fill
        gxb_words[ 80] = 32'hE59F70DC; // 0xc000140: LDR R7, =0x14600000 (DMA)
        gxb_words[ 81] = 32'hE59F00E4; // 0xc000144: DISRC2
        gxb_words[ 82] = 32'hE5870040; // 0xc000148: STR DISRC2
        gxb_words[ 83] = 32'hE59F00E0; // 0xc00014c: DIDST2 = 0x35508010
        gxb_words[ 84] = 32'hE5870044; // 0xc000150: STR DIDST2
        gxb_words[ 85] = 32'hE59F00DC; // 0xc000154: DCON2
        gxb_words[ 86] = 32'hE5870048; // 0xc000158: STR DCON2
        gxb_words[ 87] = 32'hE3A00002; // 0xc00015c: DMASKTRIG2 ON_OFF=1
        gxb_words[ 88] = 32'hE5870058; // 0xc000160: STR DMASKTRIG2
        gxb_words[ 89] = 32'hE59F70BC; // 0xc000164: LDR R7, =0x15508000 (IIS)
        gxb_words[ 90] = 32'hE3A00008; // 0xc000168: IISMOD
        gxb_words[ 91] = 32'hE5870004; // 0xc00016c: STR IISMOD
        gxb_words[ 92] = 32'hE3A00000; // 0xc000170: IISPSR
        gxb_words[ 93] = 32'hE5870008; // 0xc000174: STR IISPSR
        gxb_words[ 94] = 32'hE59F00E0; // 0xc000178: IISFCON
        gxb_words[ 95] = 32'hE587000C; // 0xc00017c: STR IISFCON
        gxb_words[ 96] = 32'hE3A00023; // 0xc000180: IISCON
        gxb_words[ 97] = 32'hE5870000; // 0xc000184: STR IISCON
        gxb_words[ 98] = 32'hE3A00000; // 0xc000188: MOV R0, #0
        gxb_words[ 99] = 32'hE58A0010; // 0xc00018c: MB_IRQ_COUNT = 0
        gxb_words[100] = 32'hE321F0D2; // 0xc000190: IRQ mode
        gxb_words[101] = 32'hE59FD068; // 0xc000194: SP_irq
        gxb_words[102] = 32'hE321F0D3; // 0xc000198: SVC mode
        gxb_words[103] = 32'hE59F7074; // 0xc00019c: INTC
        gxb_words[104] = 32'hE59F00B4; // 0xc0001a0: INTMSK unmask TIMER0
        gxb_words[105] = 32'hE5870008; // 0xc0001a4: STR INTMSK
        gxb_words[106] = 32'hE59F706C; // 0xc0001a8: Timers
        gxb_words[107] = 32'hE3A00001; // 0xc0001ac: TCFG0
        gxb_words[108] = 32'hE5870000; // 0xc0001b0: STR TCFG0
        gxb_words[109] = 32'hE3A00000; // 0xc0001b4: TCFG1
        gxb_words[110] = 32'hE5870004; // 0xc0001b8: STR TCFG1
        gxb_words[111] = 32'hE3A00010; // 0xc0001bc: TCNTB0=16
        gxb_words[112] = 32'hE587000C; // 0xc0001c0: STR TCNTB0
        gxb_words[113] = 32'hE3A00002; // 0xc0001c4: Manual Update
        gxb_words[114] = 32'hE5870008; // 0xc0001c8: STR TCON
        gxb_words[115] = 32'hE3A00009; // 0xc0001cc: Start + AutoReload
        gxb_words[116] = 32'hE5870008; // 0xc0001d0: STR TCON
        gxb_words[117] = 32'hE321F013; // 0xc0001d4: Enable IRQ
        gxb_words[118] = 32'hE59A0010; // 0xc0001d8: LDR MB_IRQ_COUNT
        gxb_words[119] = 32'hE3500001; // 0xc0001dc: CMP #1
        gxb_words[120] = 32'h3AFFFFFC; // 0xc0001e0: BCC wait_irq
        gxb_words[121] = 32'hE59F0078; // 0xc0001e4: DONE_MAGIC
        gxb_words[122] = 32'hE58A0018; // 0xc0001e8: STR MB_BOOT_DONE
        gxb_words[123] = 32'hEAFFFFFE; // 0xc0001ec: B .
        gxb_words[128] = 32'h40000F00; // LIT SP_SVC
        gxb_words[129] = 32'h40000E00; // LIT SP_IRQ
        gxb_words[130] = 32'h40000000; // LIT MB_BASE
        gxb_words[131] = 32'h14800000; // LIT CLK_BASE
        gxb_words[132] = 32'h0003A011; // LIT MPLL_132
        gxb_words[133] = 32'h15600000; // LIT GPIO_BASE
        gxb_words[134] = 32'h14400000; // LIT INTC_BASE
        gxb_words[135] = 32'h15100000; // LIT TMR_BASE
        gxb_words[136] = 32'h14A00000; // LIT LCD_BASE
        gxb_words[137] = 32'h14600000; // LIT DMA_BASE
        gxb_words[138] = 32'h15508000; // LIT IIS_BASE
        gxb_words[139] = 32'h0C002000; // LIT FB_BASE
        gxb_words[140] = 32'h0C001000; // LIT AUD_BASE
        gxb_words[141] = 32'h35508010; // LIT IIS_DIDST
        gxb_words[142] = 32'h00900020; // LIT DMA2_DCON
        gxb_words[143] = 32'h56781234; // LIT AUD_PAIR0
        gxb_words[144] = 32'h06001000; // LIT LCD_SADDR1
        gxb_words[145] = 32'h0000C000; // LIT LCD_CON2
        gxb_words[146] = 32'h00000300; // LIT LCD_CON3
        gxb_words[147] = 32'h00000001; // LIT LCD_CON5
        gxb_words[148] = 32'h00000019; // LIT LCD_CON1
        gxb_words[149] = 32'h07C0F801; // LIT PX_LINE0
        gxb_words[150] = 32'h003E003F; // LIT PX_LINE1
        gxb_words[151] = 32'hFFFFFBFF; // LIT INTMSK_T0
        gxb_words[152] = 32'h0000A000; // LIT IIS_FCON
        gxb_words[153] = 32'h6B32B007; // LIT DONE_MAGIC
        gxb_words[154] = 32'h00000628; // LIT PEDAT_CLE_H
        gxb_words[155] = 32'h00000620; // LIT PEDAT_CLE_L
        gxb_words[156] = 32'h00000618; // LIT PEDAT_ALE_H
        gxb_words[157] = 32'h00000610; // LIT PEDAT_ALE_L
        gxb_words[158] = 32'h00000608; // LIT PEDAT_IDLE
        gxb_words[159] = 32'h00000140; // LIT PDDAT_CE_H
        gxb_words[160] = 32'h00000040; // LIT PDDAT_CE_L
        gxb_words[176] = 32'hE92D0007; // IRQ handler at 0x0C00_02C0
        gxb_words[177] = 32'hE59F0028;
        gxb_words[178] = 32'hE5901014;
        gxb_words[179] = 32'hE59F2024;
        gxb_words[180] = 32'hE5821014;
        gxb_words[181] = 32'hE5921010;
        gxb_words[182] = 32'hE2811001;
        gxb_words[183] = 32'hE5821010;
        gxb_words[184] = 32'hE3A01B01;
        gxb_words[185] = 32'hE5801000;
        gxb_words[186] = 32'hE5801010;
        gxb_words[187] = 32'hE8BD0007;
        gxb_words[188] = 32'hE25EF004;
        gxb_words[189] = 32'h14400000;
        gxb_words[190] = 32'h40000000;

        // 1. Release memory/PLL reset ONLY (keep rst_in=1 to simulate MiSTer core startup RESET!)
        repeat (5) @(posedge clk_sys);
        rst_mem_in = 1'b0;
        wait (u_dut.sdram_init_done == 1'b1);
        repeat (4) @(posedge clk_sys);

        $display("--- [1] Mounting 16 MB SmartMedia card (while rst_in=1) ---");
        @(negedge clk_sys);
        img_size    = 64'd16_777_216;
        img_mounted = 1'b1;
        @(posedge clk_sys);
        @(negedge clk_sys);
        img_mounted = 1'b0;

        // 2. Autoload boot0.rom (ioctl_index=0x00) WHILE rst_in=1 (exact MiSTer startup sequence!)
        $display("--- [2] Autoloading boot0.rom (ioctl_index=0x00) WHILE rst_in=1 ---");
        ioctl_download = 1'b1;
        for (i = 0; i < 16; i = i + 1) begin
            ioctl_write_word(8'h00, i * 4, bios_words[i]);
        end
        @(negedge clk_sys);
        ioctl_download = 1'b0;
        repeat (4) @(posedge clk_sys);
        if (!u_dut.bios_loaded_persist) begin
            $display("FAIL [boot0.rom autoload]: bios_loaded_persist did not latch while rst_in=1!");
            $fatal(1);
        end
        $display("  OK [boot0.rom autoload]: BIOS loaded cleanly while rst_in=1!");
        rst_in = 1'b0;
        repeat (4) @(posedge clk_sys);

        // 3. Load REAL encrypted ".fxe " (full 0x464-byte GP32 FXE header + 4-byte XOR key + encrypted homebrew!)
        $display("--- [3] Loading REAL encrypted .fxe homebrew (ioctl_index=0x41, 0x464 header + XOR key) ---");
        begin
            logic [31:0] key_w;
            key_w = 32'h5A3C_96F1; // Real 4-byte encryption key
            ioctl_download = 1'b1;
            ioctl_write_word(8'h41, 25'h000, 32'h2065_7866);       // "fxe " magic
            ioctl_write_word(8'h41, 25'h004, 32'h0000_0768);       // TOTALFILESIZE
            ioctl_write_word(8'h41, 25'h008, 32'h0000_0454);       // INFOSIZE = 0x454 (1108 bytes)
            for (i = 3; i < 279; i = i + 1) begin
                ioctl_write_word(8'h41, i * 4, 32'hCAFE_BABE);     // Title + Author + Reserved + 1024B Icon (0x00C..0x45B)
            end
            ioctl_write_word(8'h41, 25'h45C, 32'd768);             // FILESIZE = 192 words * 4 = 768 bytes
            ioctl_write_word(8'h41, 25'h460, 32'd4);               // KEYSIZE = 4 bytes
            ioctl_write_word(8'h41, 25'h464, key_w ^ 32'hFFFF_FFFF); // Inverted key stored in FXE
            for (i = 0; i < 192; i = i + 1) begin
                ioctl_write_word(8'h41, 25'h468 + (i * 4), gxb_words[i] ^ key_w);
            end
            @(negedge clk_sys);
            ioctl_download = 1'b0;
        end

        $display("--- [4] Booting GP32 SoC at Quick-Boot 0x0C00_0000 ---");
        wait (u_dut.rst_cpu == 1'b0);

        // 4. Run until homebrew completes boot & audio streams & HSync pulses observed
        cycles  = 0;
        mb_done = 32'd0;
        while (((mb_done !== 32'h6B32_B007) || (!audio_seen) || (hsync_pulses < 2)) && (cycles < 60000)) begin
            repeat (500) @(posedge clk_sys);
            cycles  = cycles + 500;
            mb_done = read_iram_word(6); // 0x4000_0018
        end

        $display("--- [5] End-to-End Verification at %0d cycles (hsync=%0d, audio_seen=%0b) ---",
                 cycles, hsync_pulses, audio_seen);

        // Verify CPU + CP15 + Clock + GPIO + SMC + Timer0 IRQ + LCD + DMA2->IIS
        check32("CP15 ARM920T Main ID (c0)",         read_iram_word(0), 32'h4112_9200);
        val = read_iram_word(1) & 32'h0000_FF00;
        check32("GPIO PBDAT[15:8] (Btn A pressed)",  val,               32'h0000_BF00);
        val = read_iram_word(2) & 32'h0000_00C0;
        check32("GPIO PEDAT[7:6] (START pressed)",   val,               32'h0000_0080);
        check32("SmartMedia GPIO Read ID (16MB)",    read_iram_word(3), 32'h0000_73EC);
        check32("Timer0 IRQ INTOFFSET (== 10)",      read_iram_word(5), 32'h0000_000A);
        if (read_iram_word(4) < 32'd1) begin
            $display("FAIL [MB_IRQ_COUNT]: expected >= 1, got %0d", read_iram_word(4));
            errors = errors + 1;
        end else begin
            $display("  OK [MB_IRQ_COUNT]: %0d", read_iram_word(4));
        end
        check32("Homebrew Boot Done Marker",         read_iram_word(6), 32'h6B32_B007);

        // Verify LCD framebuffer in SDRAM & LCD enabled + live HSync raster
        check32("SDRAM Framebuffer Pixel Pair 0",    {sdram_ram_mem[14'h1001], sdram_ram_mem[14'h1000]}, 32'h07C0_F801);
        check32("SDRAM Framebuffer Pixel Pair 1",    {sdram_ram_mem[14'h1005], sdram_ram_mem[14'h1004]}, 32'h003E_003F);
        if (u_dut.u_lcd.reg_envid !== 1'b1) begin
            $display("FAIL [LCD ENVID]: expected 1");
            errors = errors + 1;
        end else begin
            $display("  OK [LCD ENVID]: 1 (hsync_pulses=%0d)", hsync_pulses);
        end
        if (hsync_pulses < 2) begin
            $display("FAIL [VGA HSync]: expected >= 2 pulses, got %0d", hsync_pulses);
            errors = errors + 1;
        end

        // Verify DMA2 -> IIS Stereo PCM output on gp32_top audio_l / audio_r pins!
        if (!audio_seen) begin
            $display("FAIL [DMA2->IIS Audio]: expected audio_l=0x1234, audio_r=0x5678 (last=%04X/%04X)", audio_l, audio_r);
            errors = errors + 1;
        end else begin
            $display("  OK [DMA2->IIS Stereo Audio]: audio_l=0x1234, audio_r=0x5678 observed on gp32_top pins!");
        end

        // Verify Soft-Reset Persistence (GAP-13): pulse rst_in, confirm bios_loaded_persist & gxb_loaded_persist stay 1!
        $display("--- [6] Verifying Soft-Reset Persistence (GAP-13) ---");
        @(negedge clk_sys);
        rst_in = 1'b1;
        repeat (5) @(posedge clk_sys);
        @(negedge clk_sys);
        rst_in = 1'b0;
        repeat (5) @(posedge clk_sys);
        if ((u_dut.bios_loaded_persist !== 1'b1) || (u_dut.gxb_loaded_persist !== 1'b1)) begin
            $display("FAIL [Soft-Reset Persistence]: bios=%b gxb=%b", u_dut.bios_loaded_persist, u_dut.gxb_loaded_persist);
            errors = errors + 1;
        end else begin
            $display("  OK [Soft-Reset Persistence]: bios_loaded_persist=1, gxb_loaded_persist=1 survived rst_in!");
        end

        // 7. Verify Debug Menu Controls: Audio Mute, Color Bars, Debug HUD, CPU Pause/Step, Cold Reset
        $display("--- [7] Verifying Debug Menu Controls (Mute, Color Bars, HUD, Pause/Step, Cold Reset) ---");
        wait (u_dut.rst_cpu == 1'b0);
        // Allow post-reset 1024-cycle I-Cache / 512-cycle D-Cache tag invalidation sweep to complete
        repeat (1100) @(posedge clk_sys);

        // 7a. Audio Mute forces audio_l/audio_r to 0
        @(negedge clk_sys);
        dbg_audio_mute = 1'b1;
        repeat (8) @(posedge clk_sys);
        if ((audio_l !== 16'd0) || (audio_r !== 16'd0)) begin
            $display("FAIL [Debug Audio Mute]: got %04X/%04X, expected 0000/0000", audio_l, audio_r);
            errors = errors + 1;
        end else begin
            $display("  OK [Debug Audio Mute]: audio_l=0x0000, audio_r=0x0000");
        end
        dbg_audio_mute = 1'b0;

        // 7b. CPU Pause freezes execution; CPU Single Step pulses cpu_done exactly once
        begin
            int done_while_paused;
            int done_on_step;
            @(negedge clk_sys);
            dbg_cpu_pause = 1'b1;
            repeat (16) @(posedge clk_sys);
            done_while_paused = 0;
            for (i = 0; i < 80; i = i + 1) begin
                @(posedge clk_sys);
                if (u_dut.cpu_done) done_while_paused = done_while_paused + 1;
            end
            if (done_while_paused != 0) begin
                $display("FAIL [Debug CPU Pause]: observed %0d cpu_done pulses while paused", done_while_paused);
                errors = errors + 1;
            end else begin
                $display("  OK [Debug CPU Pause]: 0 instructions retired while paused");
            end

            // Trigger 1 single-step rising edge
            @(negedge clk_sys);
            dbg_cpu_step = 1'b1;
            done_on_step = 0;
            for (i = 0; i < 120; i = i + 1) begin
                @(posedge clk_sys);
                if (u_dut.cpu_done) done_on_step = done_on_step + 1;
                if (i == 4) dbg_cpu_step = 1'b0;
            end
            if (done_on_step != 1) begin
                $display("FAIL [Debug CPU Single Step]: expected 1 cpu_done pulse, got %0d", done_on_step);
                errors = errors + 1;
            end else begin
                $display("  OK [Debug CPU Single Step]: retired exactly 1 instruction while paused");
            end
            @(negedge clk_sys);
            dbg_cpu_pause = 1'b0;
        end

        // 7c. LCD Color Bars Test Pattern + Debug HUD Overlay render visible active pixels
        begin
            int bar_pix_seen;
            int hud_pix_seen;
            @(negedge clk_sys);
            dbg_test_pat = 1'b1;
            dbg_hud_mode = 2'd0;
            bar_pix_seen = 0;
            // Wait through up to 1 active scanline (~416 pixels * 15 clk_sys = 6240 cycles)
            for (i = 0; i < 9000; i = i + 1) begin
                @(posedge clk_sys);
                if (ce_pix && !vga_hblank && !vga_vblank) begin
                    if ((vga_r == 8'hFF) && (vga_g == 8'hFF) && (vga_b == 8'hFF)) bar_pix_seen = bar_pix_seen + 1;
                end
            end
            if (bar_pix_seen < 10) begin
                $display("FAIL [Debug Color Bars]: expected white bar pixels, saw %0d", bar_pix_seen);
                errors = errors + 1;
            end else begin
                $display("  OK [Debug Color Bars]: rendered %0d white stripe active pixels", bar_pix_seen);
            end

            @(negedge clk_sys);
            dbg_test_pat = 1'b0;
            dbg_hud_mode = 2'd2; // Full 14-row Diagnostics Console
            hud_pix_seen = 0;
            // After soft reset in [6], raster is already inside lines 0..111 (Full Diagnostics panel)
            for (i = 0; i < 18000; i = i + 1) begin
                @(posedge clk_sys);
                if (ce_pix && !vga_hblank && !vga_vblank) begin
                    // Diagnostics renders Cyan header (40/F0/FF), Yellow-White text (FF/FF/E0), or Navy backdrop (00/00/20)
                    if (((vga_r == 8'h40) && (vga_g == 8'hF0) && (vga_b == 8'hFF)) ||
                        ((vga_r == 8'hFF) && (vga_g == 8'hFF) && (vga_b == 8'hE0)) ||
                        ((vga_r == 8'h00) && (vga_g == 8'h00) && (vga_b == 8'h20))) begin
                        hud_pix_seen = hud_pix_seen + 1;
                    end
                end
            end
            if (hud_pix_seen < 50) begin
                $display("FAIL [Debug Full Diagnostics HUD]: expected HUD pixels, saw %0d", hud_pix_seen);
                errors = errors + 1;
            end else begin
                $display("  OK [Debug Full Diagnostics HUD]: rendered %0d live telemetry pixels (BIOS_W0=%08X, GXB_W0=%08X, FXE=%0b, KEY=%0d, INS=%0d)",
                         hud_pix_seen, u_dut.dbg_bios_word0_p, u_dut.dbg_gxb_word0_p, u_dut.dbg_fxe_det_p, u_dut.dbg_fxe_key_p, u_dut.dbg_insn_count);
            end
            check32("Diagnostics BIOS Word0", u_dut.dbg_bios_word0_p, 32'hEAFFFFFE);
            check32("Diagnostics GXB  Word0", u_dut.dbg_gxb_word0_p,  32'hE59FD1F8);
            dbg_hud_mode = 2'd0;
        end

        // 7d. Cold Reset clears sticky BIOS/GXB persistence flags
        @(negedge clk_sys);
        dbg_cold_reset = 1'b1;
        repeat (5) @(posedge clk_sys);
        @(negedge clk_sys);
        dbg_cold_reset = 1'b0;
        repeat (5) @(posedge clk_sys);
        if ((u_dut.bios_loaded_persist !== 1'b0) || (u_dut.gxb_loaded_persist !== 1'b0)) begin
            $display("FAIL [Debug Cold Reset]: expected bios=0 gxb=0, got bios=%b gxb=%b",
                     u_dut.bios_loaded_persist, u_dut.gxb_loaded_persist);
            errors = errors + 1;
        end else begin
            $display("  OK [Debug Cold Reset]: cleared bios_loaded_persist=0 and gxb_loaded_persist=0!");
        end

        if (errors == 0) begin
            $display("============================================================");
            $display("PASS: All Milestone 6 tb_gp32_boot full-SoC checks passed (0 errors)!");
            $display("============================================================");
            $finish;
        end else begin
            $display("FAIL: tb_gp32_boot finished with %0d error(s)!", errors);
            $fatal(1, "tb_gp32_boot failed");
        end
    end

endmodule
