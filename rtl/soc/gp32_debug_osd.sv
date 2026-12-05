// gp32_debug_osd.sv — Zero-BRAM Hardware Diagnostics HUD & Color-Bar Test Pattern
// Modes (dbg_hud_mode):
//   2'b00 : Off
//   2'b01 : Compact 2-row live telemetry bar (top 16 px) + fault alert badge
//   2'b10 : Full 14-row Hardware Diagnostics Console (top 112 px, fits 240x320 & 320x240)
//           Shows live CPU PC/Opcode/Insns, BIOS/GXB/FXE loader words & sizes,
//           sticky fault traps (UND + PC + Opcode, SWI + PC, Unhandled CP15 + MMU/HV,
//           Unmapped bus address, WDT reset), and LCD/CLK/SMC/IRQ/Audio telemetry.
`timescale 1ns/1ps

module gp32_debug_osd (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pix,

    input  logic [1:0]  dbg_hud_mode,     // 0=Off, 1=Compact Bar, 2=Full Diagnostics
    input  logic        dbg_test_pat,     // 1 = replace video with RGB color bars

    // Live CPU & Execution Telemetry
    input  logic [31:0] dbg_cpu_pc,
    input  logic [31:0] dbg_cpu_opcode,
    input  logic [11:0] dbg_cpu_mixed,    // [11]=F_dis,[10]=I_dis,[9:6]=mode,[5]=T,[0]=halt
    input  logic [31:0] dbg_insn_count,

    // BIOS / GXB / FXE Loader Telemetry
    input  logic        dbg_bios_loaded,
    input  logic [23:0] dbg_bios_bytes,
    input  logic [31:0] dbg_bios_word0,
    input  logic        dbg_gxb_loaded,
    input  logic [23:0] dbg_gxb_bytes,
    input  logic [31:0] dbg_gxb_word0,
    input  logic        dbg_fxe_detected,
    input  logic [15:0] dbg_fxe_keylen,
    input  logic        dbg_fxe_err,

    // Sticky Fault & Trap Telemetry
    input  logic [7:0]  dbg_und_count,
    input  logic [31:0] dbg_und_pc,
    input  logic [31:0] dbg_und_opcode,
    input  logic [15:0] dbg_swi_count,
    input  logic [7:0]  dbg_swi_num,
    input  logic [31:0] dbg_swi_pc,
    input  logic        dbg_cp15_err,
    input  logic [15:0] dbg_cp15_info,    // {1'b0, wr, op1[2:0], crn[3:0], crm[3:0], op2[2:0]}
    input  logic        dbg_cp15_mmu_en,
    input  logic        dbg_cp15_high_vec,
    input  logic        dbg_unmap_hit,
    input  logic        dbg_unmap_we,
    input  logic [31:0] dbg_unmap_addr,
    input  logic        dbg_wdt_rst_req,

    // Peripheral Status Telemetry
    input  logic        dbg_lcd_envid,
    input  logic [3:0]  dbg_lcd_bpp,
    input  logic [31:0] dbg_lcd_fb,
    input  logic [31:0] dbg_clk_mpll,
    input  logic        dbg_smc_present,
    input  logic        dbg_smc_rnb,
    input  logic        dbg_irq,
    input  logic        dbg_fiq,
    input  logic        dbg_audio_act,
    input  logic [9:0]  dbg_btns,         // {start,select,r,l,b,a,right,left,down,up}

    // Video Input (from s3c2400_lcd)
    input  logic [7:0]  in_r,
    input  logic [7:0]  in_g,
    input  logic [7:0]  in_b,
    input  logic        in_hs,
    input  logic        in_vs,
    input  logic        in_hblank,
    input  logic        in_vblank,

    // Video Output (to MiSTer video_mixer)
    output logic [7:0]  out_r,
    output logic [7:0]  out_g,
    output logic [7:0]  out_b,
    output logic        out_hs,
    output logic        out_vs,
    output logic        out_hblank,
    output logic        out_vblank
);

    logic unused_mixed;
    assign unused_mixed = &{1'b0, dbg_cpu_mixed[4:1]};

    // Track active (x, y) pixel coordinates from hblank/vblank edges
    logic [9:0] px_x;
    logic [9:0] px_y;
    logic       prev_hb;
    logic       prev_vb;

    // Frame-latched telemetry snapshot (updated on VBlank start so values never tear mid-frame)
    logic [31:0] s_pc, s_op, s_ins;
    logic [3:0]  s_mode, s_flags;
    logic        s_bios, s_gxb, s_fxe, s_fxe_err;
    logic [23:0] s_bios_sz, s_gxb_sz;
    logic [31:0] s_bios_w0, s_gxb_w0;
    logic [15:0] s_fxe_key;
    logic [7:0]  s_und_cnt;
    logic [31:0] s_und_pc, s_und_op;
    logic [15:0] s_swi_cnt;
    logic [7:0]  s_swi_num;
    logic [31:0] s_swi_pc;
    logic        s_c15_err, s_mmu, s_hv;
    logic [15:0] s_c15_inf;
    logic        s_unm_hit, s_unm_we, s_wdt;
    logic [31:0] s_unm_addr;
    logic        s_lcd_en;
    logic [3:0]  s_lcd_bpp;
    logic [31:0] s_lcd_fb, s_clk_mpll;
    logic [3:0]  s_periph; // {smc_present, smc_rnb, irq, fiq}
    logic        s_aud;
    logic [9:0]  s_btns;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            px_x       <= 10'd0;
            px_y       <= 10'd0;
            prev_hb    <= 1'b1;
            prev_vb    <= 1'b1;
            s_pc       <= 32'd0;
            s_op       <= 32'd0;
            s_ins      <= 32'd0;
            s_mode     <= 4'd0;
            s_flags    <= 4'd0;
            s_bios     <= 1'b0;
            s_bios_sz  <= 24'd0;
            s_bios_w0  <= 32'd0;
            s_gxb      <= 1'b0;
            s_gxb_sz   <= 24'd0;
            s_gxb_w0   <= 32'd0;
            s_fxe      <= 1'b0;
            s_fxe_key  <= 16'd0;
            s_fxe_err  <= 1'b0;
            s_und_cnt  <= 8'd0;
            s_und_pc   <= 32'd0;
            s_und_op   <= 32'd0;
            s_swi_cnt  <= 16'd0;
            s_swi_num  <= 8'd0;
            s_swi_pc   <= 32'd0;
            s_c15_err  <= 1'b0;
            s_c15_inf  <= 16'd0;
            s_mmu      <= 1'b0;
            s_hv       <= 1'b0;
            s_unm_hit  <= 1'b0;
            s_unm_we   <= 1'b0;
            s_unm_addr <= 32'd0;
            s_wdt      <= 1'b0;
            s_lcd_en   <= 1'b0;
            s_lcd_bpp  <= 4'd0;
            s_lcd_fb   <= 32'd0;
            s_clk_mpll <= 32'd0;
            s_periph   <= 4'd0;
            s_aud      <= 1'b0;
            s_btns     <= 10'd0;
        end else if (ce_pix) begin
            prev_hb <= in_hblank;
            prev_vb <= in_vblank;

            if (in_vblank) begin
                px_y <= 10'd0;
                px_x <= 10'd0;
                if (!prev_vb) begin
                    s_pc       <= dbg_cpu_pc;
                    s_op       <= dbg_cpu_opcode;
                    s_ins      <= dbg_insn_count;
                    s_mode     <= dbg_cpu_mixed[9:6];
                    s_flags    <= {dbg_cpu_mixed[5], dbg_cpu_mixed[10], dbg_cpu_mixed[11], dbg_cpu_mixed[0]};
                    s_bios     <= dbg_bios_loaded;
                    s_bios_sz  <= dbg_bios_bytes;
                    s_bios_w0  <= dbg_bios_word0;
                    s_gxb      <= dbg_gxb_loaded;
                    s_gxb_sz   <= dbg_gxb_bytes;
                    s_gxb_w0   <= dbg_gxb_word0;
                    s_fxe      <= dbg_fxe_detected;
                    s_fxe_key  <= dbg_fxe_keylen;
                    s_fxe_err  <= dbg_fxe_err;
                    s_und_cnt  <= dbg_und_count;
                    s_und_pc   <= dbg_und_pc;
                    s_und_op   <= dbg_und_opcode;
                    s_swi_cnt  <= dbg_swi_count;
                    s_swi_num  <= dbg_swi_num;
                    s_swi_pc   <= dbg_swi_pc;
                    s_c15_err  <= dbg_cp15_err;
                    s_c15_inf  <= dbg_cp15_info;
                    s_mmu      <= dbg_cp15_mmu_en;
                    s_hv       <= dbg_cp15_high_vec;
                    s_unm_hit  <= dbg_unmap_hit;
                    s_unm_we   <= dbg_unmap_we;
                    s_unm_addr <= dbg_unmap_addr;
                    s_wdt      <= dbg_wdt_rst_req;
                    s_lcd_en   <= dbg_lcd_envid;
                    s_lcd_bpp  <= dbg_lcd_bpp;
                    s_lcd_fb   <= dbg_lcd_fb;
                    s_clk_mpll <= dbg_clk_mpll;
                    s_periph   <= {dbg_smc_present, dbg_smc_rnb, dbg_irq, dbg_fiq};
                    s_aud      <= dbg_audio_act;
                    s_btns     <= dbg_btns;
                end
            end else if (in_hblank) begin
                px_x <= 10'd0;
                if (!prev_hb) begin
                    px_y <= px_y + 10'd1;
                end
            end else begin
                px_x <= px_x + 10'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Compact 4x5 Glyph ROM (0-9, A-Z, ':', space -> zero BRAM)
    // -------------------------------------------------------------------------
    localparam logic [5:0] CH_SP  = 6'd36;
    localparam logic [5:0] CH_COL = 6'd37; // ':'
    // Letters: A=10..F=15 (hex), G=16..Z=35
    localparam logic [5:0] CH_A = 6'd10, CH_B = 6'd11, CH_C = 6'd12, CH_D = 6'd13, CH_E = 6'd14, CH_F = 6'd15;
    localparam logic [5:0] CH_G = 6'd16, CH_H = 6'd17, CH_I = 6'd18, CH_K = 6'd20, CH_L = 6'd21, CH_M = 6'd22;
    localparam logic [5:0] CH_N = 6'd23, CH_O = 6'd24, CH_P = 6'd25, CH_Q = 6'd26, CH_R = 6'd27, CH_S = 6'd28;
    localparam logic [5:0] CH_T = 6'd29, CH_U = 6'd30, CH_V = 6'd31, CH_W = 6'd32, CH_X = 6'd33, CH_Y = 6'd34, CH_Z = 6'd35;

    function automatic logic [3:0] glyph_row(input logic [5:0] ch, input logic [2:0] row);
        logic [19:0] bmp;
        bmp = 20'h00000;
        case (ch)
            6'd0:   bmp = 20'b0110_1001_1001_1001_0110; // 0
            6'd1:   bmp = 20'b0010_0110_0010_0010_0111; // 1
            6'd2:   bmp = 20'b0110_1001_0010_0100_1111; // 2
            6'd3:   bmp = 20'b1110_0001_0110_0001_1110; // 3
            6'd4:   bmp = 20'b1001_1001_1111_0001_0001; // 4
            6'd5:   bmp = 20'b1111_1000_1110_0001_1110; // 5
            6'd6:   bmp = 20'b0111_1000_1110_1001_0110; // 6
            6'd7:   bmp = 20'b1111_0001_0010_0100_0100; // 7
            6'd8:   bmp = 20'b0110_1001_0110_1001_0110; // 8
            6'd9:   bmp = 20'b0110_1001_0111_0001_1110; // 9
            CH_A:   bmp = 20'b0110_1001_1111_1001_1001;
            CH_B:   bmp = 20'b1110_1001_1110_1001_1110;
            CH_C:   bmp = 20'b0111_1000_1000_1000_0111;
            CH_D:   bmp = 20'b1110_1001_1001_1001_1110;
            CH_E:   bmp = 20'b1111_1000_1110_1000_1111;
            CH_F:   bmp = 20'b1111_1000_1110_1000_1000;
            CH_G:   bmp = 20'b0111_1000_1011_1001_0111;
            CH_H:   bmp = 20'b1001_1001_1111_1001_1001;
            CH_I:   bmp = 20'b1110_0100_0100_0100_1110;
            CH_K:   bmp = 20'b1001_1010_1100_1010_1001;
            CH_L:   bmp = 20'b1000_1000_1000_1000_1111;
            CH_M:   bmp = 20'b1001_1111_1111_1001_1001;
            CH_N:   bmp = 20'b1001_1101_1011_1001_1001;
            CH_O:   bmp = 20'b0110_1001_1001_1001_0110;
            CH_P:   bmp = 20'b1110_1001_1110_1000_1000;
            CH_Q:   bmp = 20'b0110_1001_1001_1011_0111;
            CH_R:   bmp = 20'b1110_1001_1110_1010_1001;
            CH_S:   bmp = 20'b0111_1000_0110_0001_1110;
            CH_T:   bmp = 20'b1110_0100_0100_0100_0100;
            CH_U:   bmp = 20'b1001_1001_1001_1001_0110;
            CH_V:   bmp = 20'b1001_1001_1001_0110_0110;
            CH_W:   bmp = 20'b1001_1001_1111_1111_1001;
            CH_X:   bmp = 20'b1001_0110_0110_0110_1001;
            CH_Y:   bmp = 20'b1001_1001_0110_0100_0100;
            CH_Z:   bmp = 20'b1111_0010_0100_1000_1111;
            CH_COL: bmp = 20'b0000_0100_0000_0100_0000;
            default: bmp = 20'h00000;
        endcase
        case (row)
            3'd0: glyph_row = bmp[19:16];
            3'd1: glyph_row = bmp[15:12];
            3'd2: glyph_row = bmp[11:8];
            3'd3: glyph_row = bmp[7:4];
            3'd4: glyph_row = bmp[3:0];
            default: glyph_row = 4'b0000;
        endcase
    endfunction

    logic        any_fault;
    assign any_fault = (s_und_cnt != 8'd0) || s_c15_err || s_unm_hit || s_fxe_err || s_wdt || ((s_swi_cnt != 16'd0) && !s_bios);

    logic        in_hud_bar;
    logic [3:0]  hud_row;
    logic [2:0]  hud_glyph_y;
    logic [5:0]  hud_col;
    logic [2:0]  hud_glyph_x;
    logic [5:0]  hud_char;
    logic        hud_row_vis;
    logic [7:0]  fg_r, fg_g, fg_b;
    logic [7:0]  bar_r, bar_g, bar_b;

    // 1-clk_sys pipeline stage between character select and glyph ROM (ce_pix is 1/15 clk_sys -> zero display shift!)
    logic        in_hud_bar_r;
    logic [5:0]  hud_char_r;
    logic [2:0]  hud_glyph_y_r;
    logic [2:0]  hud_glyph_x_r;
    logic        hud_row_vis_r;
    logic [7:0]  fg_r_r, fg_g_r, fg_b_r;
    logic [7:0]  bar_r_r, bar_g_r, bar_b_r;

    logic [3:0]  hud_bits;
    logic        hud_pixel_on;
    logic [7:0]  base_r, base_g, base_b;

    always_comb begin
        // 8-stripe RGB color bar test pattern
        bar_r = 8'h00; bar_g = 8'h00; bar_b = 8'h00;
        case (px_x[8:5])
            4'd0: begin bar_r = 8'hFF; bar_g = 8'hFF; bar_b = 8'hFF; end
            4'd1: begin bar_r = 8'hFF; bar_g = 8'hFF; bar_b = 8'h00; end
            4'd2: begin bar_r = 8'h00; bar_g = 8'hFF; bar_b = 8'hFF; end
            4'd3: begin bar_r = 8'h00; bar_g = 8'hFF; bar_b = 8'h00; end
            4'd4: begin bar_r = 8'hFF; bar_g = 8'h00; bar_b = 8'hFF; end
            4'd5: begin bar_r = 8'hFF; bar_g = 8'h00; bar_b = 8'h00; end
            4'd6: begin bar_r = 8'h00; bar_g = 8'h00; bar_b = 8'hFF; end
            4'd7: begin bar_r = 8'h40; bar_g = 8'h40; bar_b = 8'h40; end
            4'd8: begin bar_r = 8'hFF; bar_g = 8'h80; bar_b = 8'h00; end
            default: begin bar_r = 8'h10; bar_g = 8'h20; bar_b = 8'h40; end
        endcase

        // Active HUD region: Mode 1 = top 16 px (2 rows), Mode 2 = top 112 px (14 rows)
        in_hud_bar  = (!in_hblank) && (!in_vblank) && (
                          ((dbg_hud_mode == 2'd1) && (px_y < 10'd16)) ||
                          ((dbg_hud_mode == 2'd2) && (px_y < 10'd112))
                      );
        hud_row     = px_y[6:3];
        hud_glyph_y = px_y[2:0] - 3'd1; // Glyph occupies local y = 1..5 inside 8-px row
        hud_row_vis = (px_y[2:0] >= 3'd1) && (px_y[2:0] <= 3'd5);
        hud_col     = px_x[8:3];
        hud_glyph_x = px_x[2:0];
        hud_char    = CH_SP;

        // Default text color: crisp yellow-white
        fg_r = 8'hFF; fg_g = 8'hFF; fg_b = 8'hE0;

        if (dbg_hud_mode == 2'd1) begin
            // -----------------------------------------------------------------
            // Mode 1: Compact 2-Row Status Bar
            // -----------------------------------------------------------------
            if (hud_row == 4'd0) begin
                // "PC:XXXXXXXX M:X F:X E:X"
                if (any_fault && (hud_col >= 6'd21)) begin
                    fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40;
                end
                case (hud_col)
                    6'd1:  hud_char = CH_P;
                    6'd2:  hud_char = CH_C;
                    6'd3:  hud_char = CH_COL;
                    6'd4:  hud_char = {2'b00, s_pc[31:28]};
                    6'd5:  hud_char = {2'b00, s_pc[27:24]};
                    6'd6:  hud_char = {2'b00, s_pc[23:20]};
                    6'd7:  hud_char = {2'b00, s_pc[19:16]};
                    6'd8:  hud_char = {2'b00, s_pc[15:12]};
                    6'd9:  hud_char = {2'b00, s_pc[11:8]};
                    6'd10: hud_char = {2'b00, s_pc[7:4]};
                    6'd11: hud_char = {2'b00, s_pc[3:0]};
                    6'd13: hud_char = CH_M;
                    6'd14: hud_char = CH_COL;
                    6'd15: hud_char = {2'b00, s_mode};
                    6'd17: hud_char = CH_F;
                    6'd18: hud_char = CH_COL;
                    6'd19: hud_char = {2'b00, s_flags};
                    6'd21: hud_char = CH_E;
                    6'd22: hud_char = CH_COL;
                    6'd23: hud_char = {5'd0, any_fault};
                    default: hud_char = CH_SP;
                endcase
            end else if (hud_row == 4'd1) begin
                // "B:X G:X L:X S:X I:X A:X"
                case (hud_col)
                    6'd1:  hud_char = CH_B;
                    6'd2:  hud_char = CH_COL;
                    6'd3:  hud_char = {5'd0, s_bios};
                    6'd5:  hud_char = CH_G;
                    6'd6:  hud_char = CH_COL;
                    6'd7:  hud_char = {5'd0, s_gxb};
                    6'd9:  hud_char = CH_L;
                    6'd10: hud_char = CH_COL;
                    6'd11: hud_char = {5'd0, s_lcd_en};
                    6'd13: hud_char = CH_S;
                    6'd14: hud_char = CH_COL;
                    6'd15: hud_char = {4'd0, s_periph[3:2]};
                    6'd17: hud_char = CH_I;
                    6'd18: hud_char = CH_COL;
                    6'd19: hud_char = {4'd0, s_periph[1:0]};
                    6'd21: hud_char = CH_A;
                    6'd22: hud_char = CH_COL;
                    6'd23: hud_char = {5'd0, s_aud};
                    default: hud_char = CH_SP;
                endcase
            end
        end else if (dbg_hud_mode == 2'd2) begin
            // -----------------------------------------------------------------
            // Mode 2: Full 14-Row Hardware Diagnostics & Fault Console
            // -----------------------------------------------------------------
            case (hud_row)
                4'd0: begin
                    // "GP32 HW DIAGNOSTICS" (Cyan header)
                    fg_r = 8'h40; fg_g = 8'hF0; fg_b = 8'hFF;
                    case (hud_col)
                        6'd1:  hud_char = CH_G; 6'd2:  hud_char = CH_P; 6'd3:  hud_char = 6'd3; 6'd4:  hud_char = 6'd2;
                        6'd6:  hud_char = CH_H; 6'd7:  hud_char = CH_W;
                        6'd9:  hud_char = CH_D; 6'd10: hud_char = CH_I; 6'd11: hud_char = CH_A; 6'd12: hud_char = CH_G;
                        6'd13: hud_char = CH_N; 6'd14: hud_char = CH_O; 6'd15: hud_char = CH_S; 6'd16: hud_char = CH_T;
                        6'd17: hud_char = CH_I; 6'd18: hud_char = CH_C; 6'd19: hud_char = CH_S;
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd1: begin
                    // "PC:XXXXXXXX OP:XXXXXXXX"
                    case (hud_col)
                        6'd1:  hud_char = CH_P; 6'd2:  hud_char = CH_C; 6'd3:  hud_char = CH_COL;
                        6'd4:  hud_char = {2'b00, s_pc[31:28]}; 6'd5:  hud_char = {2'b00, s_pc[27:24]};
                        6'd6:  hud_char = {2'b00, s_pc[23:20]}; 6'd7:  hud_char = {2'b00, s_pc[19:16]};
                        6'd8:  hud_char = {2'b00, s_pc[15:12]}; 6'd9:  hud_char = {2'b00, s_pc[11:8]};
                        6'd10: hud_char = {2'b00, s_pc[7:4]};   6'd11: hud_char = {2'b00, s_pc[3:0]};
                        6'd13: hud_char = CH_O; 6'd14: hud_char = CH_P; 6'd15: hud_char = CH_COL;
                        6'd16: hud_char = {2'b00, s_op[31:28]}; 6'd17: hud_char = {2'b00, s_op[27:24]};
                        6'd18: hud_char = {2'b00, s_op[23:20]}; 6'd19: hud_char = {2'b00, s_op[19:16]};
                        6'd20: hud_char = {2'b00, s_op[15:12]}; 6'd21: hud_char = {2'b00, s_op[11:8]};
                        6'd22: hud_char = {2'b00, s_op[7:4]};   6'd23: hud_char = {2'b00, s_op[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd2: begin
                    // "IN:XXXXXXXX MD:X FL:X"
                    case (hud_col)
                        6'd1:  hud_char = CH_I; 6'd2:  hud_char = CH_N; 6'd3:  hud_char = CH_COL;
                        6'd4:  hud_char = {2'b00, s_ins[31:28]}; 6'd5:  hud_char = {2'b00, s_ins[27:24]};
                        6'd6:  hud_char = {2'b00, s_ins[23:20]}; 6'd7:  hud_char = {2'b00, s_ins[19:16]};
                        6'd8:  hud_char = {2'b00, s_ins[15:12]}; 6'd9:  hud_char = {2'b00, s_ins[11:8]};
                        6'd10: hud_char = {2'b00, s_ins[7:4]};   6'd11: hud_char = {2'b00, s_ins[3:0]};
                        6'd13: hud_char = CH_M; 6'd14: hud_char = CH_D; 6'd15: hud_char = CH_COL;
                        6'd16: hud_char = {2'b00, s_mode};
                        6'd18: hud_char = CH_F; 6'd19: hud_char = CH_L; 6'd20: hud_char = CH_COL;
                        6'd21: hud_char = {2'b00, s_flags};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd3: begin
                    // "BIOS:X SZ:XXXXXX W:XXXXXXXX"
                    if (s_bios) begin fg_r = 8'h60; fg_g = 8'hFF; fg_b = 8'h80; end
                    else        begin fg_r = 8'hFF; fg_g = 8'hD0; fg_b = 8'h40; end
                    case (hud_col)
                        6'd1:  hud_char = CH_B; 6'd2:  hud_char = CH_I; 6'd3:  hud_char = CH_O; 6'd4:  hud_char = CH_S;
                        6'd5:  hud_char = CH_COL; 6'd6: hud_char = {5'd0, s_bios};
                        6'd8:  hud_char = CH_S; 6'd9:  hud_char = CH_Z; 6'd10: hud_char = CH_COL;
                        6'd11: hud_char = {2'b00, s_bios_sz[23:20]}; 6'd12: hud_char = {2'b00, s_bios_sz[19:16]};
                        6'd13: hud_char = {2'b00, s_bios_sz[15:12]}; 6'd14: hud_char = {2'b00, s_bios_sz[11:8]};
                        6'd15: hud_char = {2'b00, s_bios_sz[7:4]};   6'd16: hud_char = {2'b00, s_bios_sz[3:0]};
                        6'd18: hud_char = CH_W; 6'd19: hud_char = CH_COL;
                        6'd20: hud_char = {2'b00, s_bios_w0[31:28]}; 6'd21: hud_char = {2'b00, s_bios_w0[27:24]};
                        6'd22: hud_char = {2'b00, s_bios_w0[23:20]}; 6'd23: hud_char = {2'b00, s_bios_w0[19:16]};
                        6'd24: hud_char = {2'b00, s_bios_w0[15:12]}; 6'd25: hud_char = {2'b00, s_bios_w0[11:8]};
                        6'd26: hud_char = {2'b00, s_bios_w0[7:4]};   6'd27: hud_char = {2'b00, s_bios_w0[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd4: begin
                    // "GXB :X SZ:XXXXXX W:XXXXXXXX"
                    if (s_gxb) begin fg_r = 8'h60; fg_g = 8'hFF; fg_b = 8'h80; end
                    else       begin fg_r = 8'hB0; fg_g = 8'hB0; fg_b = 8'hB0; end
                    case (hud_col)
                        6'd1:  hud_char = CH_G; 6'd2:  hud_char = CH_X; 6'd3:  hud_char = CH_B;
                        6'd5:  hud_char = CH_COL; 6'd6: hud_char = {5'd0, s_gxb};
                        6'd8:  hud_char = CH_S; 6'd9:  hud_char = CH_Z; 6'd10: hud_char = CH_COL;
                        6'd11: hud_char = {2'b00, s_gxb_sz[23:20]}; 6'd12: hud_char = {2'b00, s_gxb_sz[19:16]};
                        6'd13: hud_char = {2'b00, s_gxb_sz[15:12]}; 6'd14: hud_char = {2'b00, s_gxb_sz[11:8]};
                        6'd15: hud_char = {2'b00, s_gxb_sz[7:4]};   6'd16: hud_char = {2'b00, s_gxb_sz[3:0]};
                        6'd18: hud_char = CH_W; 6'd19: hud_char = CH_COL;
                        6'd20: hud_char = {2'b00, s_gxb_w0[31:28]}; 6'd21: hud_char = {2'b00, s_gxb_w0[27:24]};
                        6'd22: hud_char = {2'b00, s_gxb_w0[23:20]}; 6'd23: hud_char = {2'b00, s_gxb_w0[19:16]};
                        6'd24: hud_char = {2'b00, s_gxb_w0[15:12]}; 6'd25: hud_char = {2'b00, s_gxb_w0[11:8]};
                        6'd26: hud_char = {2'b00, s_gxb_w0[7:4]};   6'd27: hud_char = {2'b00, s_gxb_w0[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd5: begin
                    // "FXE :X KEY:XXXX ERR:X"
                    if (s_fxe_err) begin fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40; end
                    case (hud_col)
                        6'd1:  hud_char = CH_F; 6'd2:  hud_char = CH_X; 6'd3:  hud_char = CH_E;
                        6'd5:  hud_char = CH_COL; 6'd6: hud_char = {5'd0, s_fxe};
                        6'd8:  hud_char = CH_K; 6'd9:  hud_char = CH_E; 6'd10: hud_char = CH_Y; 6'd11: hud_char = CH_COL;
                        6'd12: hud_char = {2'b00, s_fxe_key[15:12]}; 6'd13: hud_char = {2'b00, s_fxe_key[11:8]};
                        6'd14: hud_char = {2'b00, s_fxe_key[7:4]};   6'd15: hud_char = {2'b00, s_fxe_key[3:0]};
                        6'd17: hud_char = CH_E; 6'd18: hud_char = CH_R; 6'd19: hud_char = CH_R; 6'd20: hud_char = CH_COL;
                        6'd21: hud_char = {5'd0, s_fxe_err};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd6: begin
                    // "UND :XX PC:XXXXXXXX" (Red alert if any unimplemented instruction trapped!)
                    if (s_und_cnt != 8'd0) begin fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40; end
                    else                   begin fg_r = 8'h60; fg_g = 8'hFF; fg_b = 8'h80; end
                    case (hud_col)
                        6'd1:  hud_char = CH_U; 6'd2:  hud_char = CH_N; 6'd3:  hud_char = CH_D;
                        6'd5:  hud_char = CH_COL;
                        6'd6:  hud_char = {2'b00, s_und_cnt[7:4]}; 6'd7: hud_char = {2'b00, s_und_cnt[3:0]};
                        6'd9:  hud_char = CH_P; 6'd10: hud_char = CH_C; 6'd11: hud_char = CH_COL;
                        6'd12: hud_char = {2'b00, s_und_pc[31:28]}; 6'd13: hud_char = {2'b00, s_und_pc[27:24]};
                        6'd14: hud_char = {2'b00, s_und_pc[23:20]}; 6'd15: hud_char = {2'b00, s_und_pc[19:16]};
                        6'd16: hud_char = {2'b00, s_und_pc[15:12]}; 6'd17: hud_char = {2'b00, s_und_pc[11:8]};
                        6'd18: hud_char = {2'b00, s_und_pc[7:4]};   6'd19: hud_char = {2'b00, s_und_pc[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd7: begin
                    // "UOP :XXXXXXXX" (Exact 32-bit opcode of trapped undefined instruction)
                    if (s_und_cnt != 8'd0) begin fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40; end
                    else                   begin fg_r = 8'h90; fg_g = 8'hA0; fg_b = 8'hB0; end
                    case (hud_col)
                        6'd1:  hud_char = CH_U; 6'd2:  hud_char = CH_O; 6'd3:  hud_char = CH_P;
                        6'd5:  hud_char = CH_COL;
                        6'd6:  hud_char = {2'b00, s_und_op[31:28]}; 6'd7:  hud_char = {2'b00, s_und_op[27:24]};
                        6'd8:  hud_char = {2'b00, s_und_op[23:20]}; 6'd9:  hud_char = {2'b00, s_und_op[19:16]};
                        6'd10: hud_char = {2'b00, s_und_op[15:12]}; 6'd11: hud_char = {2'b00, s_und_op[11:8]};
                        6'd12: hud_char = {2'b00, s_und_op[7:4]};   6'd13: hud_char = {2'b00, s_und_op[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd8: begin
                    // "SWI :XXXX PC:XXXXXXXX N:XX" (Red if SWI called with no BIOS loaded!)
                    if ((s_swi_cnt != 16'd0) && !s_bios) begin fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40; end
                    else if (s_swi_cnt != 16'd0)         begin fg_r = 8'hFF; fg_g = 8'hD0; fg_b = 8'h40; end
                    else                                 begin fg_r = 8'h60; fg_g = 8'hFF; fg_b = 8'h80; end
                    case (hud_col)
                        6'd1:  hud_char = CH_S; 6'd2:  hud_char = CH_W; 6'd3:  hud_char = CH_I;
                        6'd5:  hud_char = CH_COL;
                        6'd6:  hud_char = {2'b00, s_swi_cnt[15:12]}; 6'd7:  hud_char = {2'b00, s_swi_cnt[11:8]};
                        6'd8:  hud_char = {2'b00, s_swi_cnt[7:4]};   6'd9:  hud_char = {2'b00, s_swi_cnt[3:0]};
                        6'd11: hud_char = CH_P; 6'd12: hud_char = CH_C; 6'd13: hud_char = CH_COL;
                        6'd14: hud_char = {2'b00, s_swi_pc[31:28]}; 6'd15: hud_char = {2'b00, s_swi_pc[27:24]};
                        6'd16: hud_char = {2'b00, s_swi_pc[23:20]}; 6'd17: hud_char = {2'b00, s_swi_pc[19:16]};
                        6'd18: hud_char = {2'b00, s_swi_pc[15:12]}; 6'd19: hud_char = {2'b00, s_swi_pc[11:8]};
                        6'd20: hud_char = {2'b00, s_swi_pc[7:4]};   6'd21: hud_char = {2'b00, s_swi_pc[3:0]};
                        6'd23: hud_char = CH_N; 6'd24: hud_char = CH_COL;
                        6'd25: hud_char = {2'b00, s_swi_num[7:4]};   6'd26: hud_char = {2'b00, s_swi_num[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd9: begin
                    // "C15 :X INF:XXXX MMU:X HV:X"
                    if (s_c15_err) begin fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40; end
                    else           begin fg_r = 8'h60; fg_g = 8'hFF; fg_b = 8'h80; end
                    case (hud_col)
                        6'd1:  hud_char = CH_C; 6'd2:  hud_char = 6'd1; 6'd3:  hud_char = 6'd5;
                        6'd5:  hud_char = CH_COL; 6'd6: hud_char = {5'd0, s_c15_err};
                        6'd8:  hud_char = CH_I; 6'd9:  hud_char = CH_N; 6'd10: hud_char = CH_F; 6'd11: hud_char = CH_COL;
                        6'd12: hud_char = {2'b00, s_c15_inf[15:12]}; 6'd13: hud_char = {2'b00, s_c15_inf[11:8]};
                        6'd14: hud_char = {2'b00, s_c15_inf[7:4]};   6'd15: hud_char = {2'b00, s_c15_inf[3:0]};
                        6'd17: hud_char = CH_M; 6'd18: hud_char = CH_M; 6'd19: hud_char = CH_U; 6'd20: hud_char = CH_COL;
                        6'd21: hud_char = {5'd0, s_mmu};
                        6'd23: hud_char = CH_H; 6'd24: hud_char = CH_V; 6'd25: hud_char = CH_COL;
                        6'd26: hud_char = {5'd0, s_hv};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd10: begin
                    // "UNM :X AD:XXXXXXXX W:X" (Red if CPU accessed unmapped address!)
                    if (s_unm_hit) begin fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40; end
                    else           begin fg_r = 8'h60; fg_g = 8'hFF; fg_b = 8'h80; end
                    case (hud_col)
                        6'd1:  hud_char = CH_U; 6'd2:  hud_char = CH_N; 6'd3:  hud_char = CH_M;
                        6'd5:  hud_char = CH_COL; 6'd6: hud_char = {5'd0, s_unm_hit};
                        6'd8:  hud_char = CH_A; 6'd9:  hud_char = CH_D; 6'd10: hud_char = CH_COL;
                        6'd11: hud_char = {2'b00, s_unm_addr[31:28]}; 6'd12: hud_char = {2'b00, s_unm_addr[27:24]};
                        6'd13: hud_char = {2'b00, s_unm_addr[23:20]}; 6'd14: hud_char = {2'b00, s_unm_addr[19:16]};
                        6'd15: hud_char = {2'b00, s_unm_addr[15:12]}; 6'd16: hud_char = {2'b00, s_unm_addr[11:8]};
                        6'd17: hud_char = {2'b00, s_unm_addr[7:4]};   6'd18: hud_char = {2'b00, s_unm_addr[3:0]};
                        6'd20: hud_char = CH_W; 6'd21: hud_char = CH_COL; 6'd22: hud_char = {5'd0, s_unm_we};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd11: begin
                    // "LCD :X BP:X FB:XXXXXXXX"
                    case (hud_col)
                        6'd1:  hud_char = CH_L; 6'd2:  hud_char = CH_C; 6'd3:  hud_char = CH_D;
                        6'd5:  hud_char = CH_COL; 6'd6: hud_char = {5'd0, s_lcd_en};
                        6'd8:  hud_char = CH_B; 6'd9:  hud_char = CH_P; 6'd10: hud_char = CH_COL;
                        6'd11: hud_char = {2'b00, s_lcd_bpp};
                        6'd13: hud_char = CH_F; 6'd14: hud_char = CH_B; 6'd15: hud_char = CH_COL;
                        6'd16: hud_char = {2'b00, s_lcd_fb[31:28]}; 6'd17: hud_char = {2'b00, s_lcd_fb[27:24]};
                        6'd18: hud_char = {2'b00, s_lcd_fb[23:20]}; 6'd19: hud_char = {2'b00, s_lcd_fb[19:16]};
                        6'd20: hud_char = {2'b00, s_lcd_fb[15:12]}; 6'd21: hud_char = {2'b00, s_lcd_fb[11:8]};
                        6'd22: hud_char = {2'b00, s_lcd_fb[7:4]};   6'd23: hud_char = {2'b00, s_lcd_fb[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd12: begin
                    // "CLK :XXXXXXXX WDT:X"
                    if (s_wdt) begin fg_r = 8'hFF; fg_g = 8'h40; fg_b = 8'h40; end
                    case (hud_col)
                        6'd1:  hud_char = CH_C; 6'd2:  hud_char = CH_L; 6'd3:  hud_char = CH_K;
                        6'd5:  hud_char = CH_COL;
                        6'd6:  hud_char = {2'b00, s_clk_mpll[31:28]}; 6'd7:  hud_char = {2'b00, s_clk_mpll[27:24]};
                        6'd8:  hud_char = {2'b00, s_clk_mpll[23:20]}; 6'd9:  hud_char = {2'b00, s_clk_mpll[19:16]};
                        6'd10: hud_char = {2'b00, s_clk_mpll[15:12]}; 6'd11: hud_char = {2'b00, s_clk_mpll[11:8]};
                        6'd12: hud_char = {2'b00, s_clk_mpll[7:4]};   6'd13: hud_char = {2'b00, s_clk_mpll[3:0]};
                        6'd15: hud_char = CH_W; 6'd16: hud_char = CH_D; 6'd17: hud_char = CH_T; 6'd18: hud_char = CH_COL;
                        6'd19: hud_char = {5'd0, s_wdt};
                        default: hud_char = CH_SP;
                    endcase
                end

                4'd13: begin
                    // "SMC:X I:X A:X BT:XXX" (BT={Start,Sel,R,L,B,A,R,L,D,U})
                    if (s_btns != 10'd0 && hud_col >= 6'd15) begin
                        fg_r = 8'h60; fg_g = 8'hFF; fg_b = 8'h80;
                    end
                    case (hud_col)
                        6'd1:  hud_char = CH_S; 6'd2:  hud_char = CH_M; 6'd3:  hud_char = CH_C;
                        6'd4:  hud_char = CH_COL; 6'd5: hud_char = {4'd0, s_periph[3:2]};
                        6'd7:  hud_char = CH_I; 6'd8:  hud_char = CH_COL; 6'd9:  hud_char = {4'd0, s_periph[1:0]};
                        6'd11: hud_char = CH_A; 6'd12: hud_char = CH_COL; 6'd13: hud_char = {5'd0, s_aud};
                        6'd15: hud_char = CH_B; 6'd16: hud_char = CH_T; 6'd17: hud_char = CH_COL;
                        6'd18: hud_char = {4'd0, s_btns[9:8]};
                        6'd19: hud_char = {2'b00, s_btns[7:4]};
                        6'd20: hud_char = {2'b00, s_btns[3:0]};
                        default: hud_char = CH_SP;
                    endcase
                end

                default: hud_char = CH_SP;
            endcase
        end
    end

    // Pipeline character decode & color attributes on clk_sys (splits critical path for 100 MHz)
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            in_hud_bar_r  <= 1'b0;
            hud_char_r    <= CH_SP;
            hud_glyph_y_r <= 3'd0;
            hud_glyph_x_r <= 3'd0;
            hud_row_vis_r <= 1'b0;
            fg_r_r        <= 8'hFF;
            fg_g_r        <= 8'hFF;
            fg_b_r        <= 8'hE0;
            bar_r_r       <= 8'd0;
            bar_g_r       <= 8'd0;
            bar_b_r       <= 8'd0;
        end else begin
            in_hud_bar_r  <= in_hud_bar;
            hud_char_r    <= hud_char;
            hud_glyph_y_r <= hud_glyph_y;
            hud_glyph_x_r <= hud_glyph_x;
            hud_row_vis_r <= hud_row_vis;
            fg_r_r        <= fg_r;
            fg_g_r        <= fg_g;
            fg_b_r        <= fg_b;
            bar_r_r       <= bar_r;
            bar_g_r       <= bar_g;
            bar_b_r       <= bar_b;
        end
    end

    always_comb begin
        if (dbg_test_pat && !in_hblank && !in_vblank) begin
            base_r = bar_r_r; base_g = bar_g_r; base_b = bar_b_r;
        end else begin
            base_r = in_r; base_g = in_g; base_b = in_b;
        end

        hud_bits     = glyph_row(hud_char_r, hud_glyph_y_r);
        hud_pixel_on = 1'b0;
        if (in_hud_bar_r && hud_row_vis_r && (hud_glyph_x_r < 3'd4)) begin
            case (hud_glyph_x_r[1:0])
                2'd0: hud_pixel_on = hud_bits[3];
                2'd1: hud_pixel_on = hud_bits[2];
                2'd2: hud_pixel_on = hud_bits[1];
                2'd3: hud_pixel_on = hud_bits[0];
            endcase
        end
    end

    // Registered 1-cycle glitch-free video output
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            out_r      <= 8'd0;
            out_g      <= 8'd0;
            out_b      <= 8'd0;
            out_hs     <= 1'b0;
            out_vs     <= 1'b0;
            out_hblank <= 1'b1;
            out_vblank <= 1'b1;
        end else if (ce_pix) begin
            out_hs     <= in_hs;
            out_vs     <= in_vs;
            out_hblank <= in_hblank;
            out_vblank <= in_vblank;
            if (in_hblank || in_vblank) begin
                out_r <= 8'd0;
                out_g <= 8'd0;
                out_b <= 8'd0;
            end else if (in_hud_bar_r) begin
                if (hud_pixel_on) begin
                    out_r <= fg_r_r;
                    out_g <= fg_g_r;
                    out_b <= fg_b_r;
                end else begin
                    // Dark translucent navy backdrop (25% underlying video)
                    out_r <= {2'b00, base_r[7:2]};
                    out_g <= {2'b00, base_g[7:2]};
                    out_b <= 8'h20 + {2'b00, base_b[7:2]};
                end
            end else begin
                out_r <= base_r;
                out_g <= base_g;
                out_b <= base_b;
            end
        end
    end

endmodule
