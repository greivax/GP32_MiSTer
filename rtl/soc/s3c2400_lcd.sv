// s3c2400_lcd.sv — S3C2400X LCD Controller, 256x16 Palette RAM & Portrait->Landscape Rotator
`timescale 1ns/1ps

module s3c2400_lcd #(
    parameter bit NO_ROT_FB = 1'b0        // 0 = Full 320x240 rotation FB (MiSTer); 1 = 2-line ping-pong 240x320 streamer (Pocket)
) (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pix,           // 6.67 MHz pixel clock enable
    input  logic [1:0]  cfg_rot_mode,     // 00=90° CCW Landscape, 01=240x320, 10=270° (ignored when NO_ROT_FB=1)

    // MMIO Slave (0x14A0_0000 - 0x14A0_07FF, includes Palette RAM at +0x400)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [11:0] mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Bus Master Read Port (to s3c2400_bus Priority 1)
    output logic        dma_req,
    output logic [31:0] dma_addr,
    input  logic [31:0] dma_rdata,
    input  logic        dma_ready,

    // Interrupt (VSync / Frame Sync -> INTC bit 16)
    output logic        irq_lcd,

    // Video Output (to video_mixer)
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_hblank,
    output logic        vga_vblank
);

    logic unused_ok;
    assign unused_ok = &{1'b0, mmio_addr[1:0], (NO_ROT_FB ? cfg_rot_mode : 2'b00)};

    // =========================================================================
    // Video Timing Parameters (60 Hz @ 6.667 MHz ce_pix)
    // =========================================================================
    localparam [9:0] LAND_H_ACTIVE = 10'd320;
    localparam [9:0] LAND_H_FP     = 10'd16;
    localparam [9:0] LAND_H_SYNC   = 10'd32;
    localparam [9:0] LAND_H_BP     = 10'd48;
    localparam [9:0] LAND_H_TOTAL  = LAND_H_ACTIVE + LAND_H_FP + LAND_H_SYNC + LAND_H_BP; // 416

    localparam [9:0] LAND_V_ACTIVE = 10'd240;
    localparam [9:0] LAND_V_FP     = 10'd4;
    localparam [9:0] LAND_V_SYNC   = 10'd3;
    localparam [9:0] LAND_V_BP     = 10'd20;
    localparam [9:0] LAND_V_TOTAL  = LAND_V_ACTIVE + LAND_V_FP + LAND_V_SYNC + LAND_V_BP; // 267

    localparam [9:0] PORT_H_ACTIVE = 10'd240;
    localparam [9:0] PORT_H_FP     = 10'd16;
    localparam [9:0] PORT_H_SYNC   = 10'd24;
    localparam [9:0] PORT_H_BP     = 10'd40;
    localparam [9:0] PORT_H_TOTAL  = PORT_H_ACTIVE + PORT_H_FP + PORT_H_SYNC + PORT_H_BP; // 320

    localparam [9:0] PORT_V_ACTIVE = 10'd320;
    localparam [9:0] PORT_V_FP     = 10'd4;
    localparam [9:0] PORT_V_SYNC   = 10'd3;
    localparam [9:0] PORT_V_BP     = 10'd20;
    localparam [9:0] PORT_V_TOTAL  = PORT_V_ACTIVE + PORT_V_FP + PORT_V_SYNC + PORT_V_BP; // 347

    // =========================================================================
    // S3C2400X LCD Registers (0x14A0_0000 - 0x14A0_005C)
    // =========================================================================
    logic [17:0] reg_lcdcon1_lo;   // [0]=ENVID, [4:1]=BPPMODE, [17:5]=misc
    logic [31:0] reg_lcdcon2;      // [23:14]=LINEVAL
    logic [31:0] reg_lcdcon3;      // [18:8]=HOZVAL
    logic [31:0] reg_lcdcon4;
    logic [12:0] reg_lcdcon5_lo;   // [0]=HWSWP, [1]=BSWP, [11]=FRM565, [12]=BPP24BL
    logic [31:0] reg_lcdsaddr1;
    logic [31:0] reg_lcdsaddr2;
    logic [31:0] reg_lcdsaddr3;    // [10:0]=PAGEWIDTH, [21:11]=OFFSIZE
    logic [31:0] reg_redlut;
    logic [31:0] reg_greenlut;
    logic [31:0] reg_bluelut;
    logic [31:0] reg_dithmode;
    logic [31:0] reg_tpal;
    logic [24:0] reg_tpal_active;  // VSYNC-latched TPAL matching real S3C2400X silicon!
    logic [1:0]  reg_lcdintpnd;
    logic [1:0]  reg_lcdsrcpnd;
    logic [1:0]  reg_lcdintmsk;

    logic        reg_envid;
    logic [3:0]  reg_bppmode;
    logic [9:0]  reg_lineval;
    logic [10:0] reg_hozval;
    logic        reg_hwswp;
    logic        reg_bswp;
    logic        reg_frm565;
    logic [10:0] reg_pagewidth;
    logic [10:0] reg_offsize;

    assign reg_envid     = reg_lcdcon1_lo[0];
    assign reg_bppmode   = reg_lcdcon1_lo[4:1];
    assign reg_lineval   = reg_lcdcon2[23:14];
    assign reg_hozval    = reg_lcdcon3[18:8];
    assign reg_hwswp     = reg_lcdcon5_lo[0];
    assign reg_bswp      = reg_lcdcon5_lo[1];
    assign reg_frm565    = reg_lcdcon5_lo[11];
    assign reg_pagewidth = reg_lcdsaddr3[10:0];
    assign reg_offsize   = reg_lcdsaddr3[21:11];

    // =========================================================================
    // 256x16 Dual-Port Palette RAM (+0x400 .. +0x7FF)
    // Split into byte-lane Simple Dual-Port M10Ks (4 x 256x8) so Quartus infers
    // dedicated M10K blocks instead of 4,096 flip-flops + ~3,500 ALMs of muxing.
    // =========================================================================
    logic [7:0]  pal_dma_lo  [0:255];
    logic [7:0]  pal_dma_hi  [0:255];
    logic [7:0]  pal_mmio_lo [0:255];
    logic [7:0]  pal_mmio_hi [0:255];
    logic [7:0]  pal_mmio_lo_q, pal_mmio_hi_q;
    logic [7:0]  pal_dma_lo_q,  pal_dma_hi_q;
    logic [15:0] pal_mmio_q;
    logic [15:0] pal_dma_q;
    logic [7:0]  pal_dma_addr;
    logic        pal_sel;
    logic        pal_we_lo, pal_we_hi;
    logic        was_pal_read;
    logic [31:0] reg_rdata;

    assign pal_sel    = (mmio_addr[11:10] == 2'b01);
    assign pal_we_lo  = mmio_sel && pal_sel && mmio_we && mmio_be[0];
    assign pal_we_hi  = mmio_sel && pal_sel && mmio_we && mmio_be[1];
    assign pal_mmio_q = {pal_mmio_hi_q, pal_mmio_lo_q};
    assign pal_dma_q  = {pal_dma_hi_q,  pal_dma_lo_q};

    always_ff @(posedge clk_sys) begin
        if (pal_we_lo) begin
            pal_dma_lo[mmio_addr[9:2]]  <= mmio_wdata[7:0];
            pal_mmio_lo[mmio_addr[9:2]] <= mmio_wdata[7:0];
        end
        pal_mmio_lo_q <= pal_mmio_lo[mmio_addr[9:2]];
        pal_dma_lo_q  <= pal_dma_lo[pal_dma_addr];
    end

    always_ff @(posedge clk_sys) begin
        if (pal_we_hi) begin
            pal_dma_hi[mmio_addr[9:2]]  <= mmio_wdata[15:8];
            pal_mmio_hi[mmio_addr[9:2]] <= mmio_wdata[15:8];
        end
        pal_mmio_hi_q <= pal_mmio_hi[mmio_addr[9:2]];
        pal_dma_hi_q  <= pal_dma_hi[pal_dma_addr];
    end

    assign mmio_rdata = was_pal_read ? {16'd0, pal_mmio_q} : reg_rdata;

    // =========================================================================
    // Framebuffer (NO_ROT_FB=0: 320x240x16b) or 2-Line Ping-Pong Buffer (NO_ROT_FB=1: 512x16b)
    // =========================================================================
    logic        rot_wr_en;
    logic [16:0] rot_wr_addr;
    logic [15:0] rot_wr_data;
    logic [16:0] rd_addr;
    logic [15:0] fb_rd_data;
    logic [9:0]  hx, vy;

    generate
        if (!NO_ROT_FB) begin : gen_rot_fb
            logic [15:0] rot_fb [0:76799];

            always_ff @(posedge clk_sys) begin
                if (rot_wr_en) begin
                    rot_fb[rot_wr_addr] <= rot_wr_data;
                end
            end

            always_ff @(posedge clk_sys) begin
                if (ce_pix) begin
                    fb_rd_data <= rot_fb[rd_addr];
                end
            end
        end else begin : gen_line_buf
            logic [15:0] line_buf [0:511];
            logic [8:0]  lb_rd_addr;
            logic        unused_rot_hi;

            assign lb_rd_addr    = {vy[0], hx[7:0]};
            assign unused_rot_hi = &{1'b0, rot_wr_addr[16:9], rd_addr};

            always_ff @(posedge clk_sys) begin
                if (rot_wr_en) begin
                    line_buf[rot_wr_addr[8:0]] <= rot_wr_data;
                end
            end

            always_ff @(posedge clk_sys) begin
                if (ce_pix) begin
                    fb_rd_data <= line_buf[lb_rd_addr];
                end
            end
        end
    endgenerate

    // =========================================================================
    // Video Raster Timing, Live Status & Portrait->Landscape Coordinate Mapper
    // =========================================================================
    logic        is_portrait;
    logic [9:0]  h_active, h_fp, h_sync, h_total;
    logic [9:0]  v_active, v_fp, v_sync, v_total;
    logic [9:0]  h_sync_start, h_sync_end;
    logic [9:0]  v_sync_start, v_sync_end;

    logic [9:0]  hx_next, vy_next;
    logic [8:0]  lat_src_lines;
    logic [7:0]  lat_src_cols;
    logic [8:0]  virt_sub;        // 0..311 sub-counter (312 * 320 == 416 * 240 exact!)
    logic [9:0]  virt_line;       // 0..319 portrait-equivalent active scanline for LINECNT
    logic [9:0]  linecnt_src;
    logic        s0_active, s0_hblank, s0_vblank, s0_hs, s0_vs, s0_in_src;
    logic        s1_active, s1_hblank, s1_vblank, s1_hs, s1_vs, s1_in_src;

    logic [1:0]  live_hstatus, live_vstatus;
    logic [9:0]  live_linecnt;
    logic        vblank_start_pulse;
    logic        frame_start_pulse;
    logic        line_trigger_pulse;
    logic        vsync_start_pulse;

    logic [8:0]  rot_mul_a;
    logic [8:0]  rot_add_b;
    logic [16:0] rot_mul_240;

    assign is_portrait = NO_ROT_FB ? 1'b1 : (cfg_rot_mode == 2'b01);

    always_comb begin
        if (is_portrait) begin
            h_active = PORT_H_ACTIVE;
            h_fp     = PORT_H_FP;
            h_sync   = PORT_H_SYNC;
            h_total  = PORT_H_TOTAL;
            v_active = PORT_V_ACTIVE;
            v_fp     = PORT_V_FP;
            v_sync   = PORT_V_SYNC;
            v_total  = PORT_V_TOTAL;
        end else begin
            h_active = LAND_H_ACTIVE;
            h_fp     = LAND_H_FP;
            h_sync   = LAND_H_SYNC;
            h_total  = LAND_H_TOTAL;
            v_active = LAND_V_ACTIVE;
            v_fp     = LAND_V_FP;
            v_sync   = LAND_V_SYNC;
            v_total  = LAND_V_TOTAL;
        end

        h_sync_start = h_active + h_fp;
        h_sync_end   = h_sync_start + h_sync;
        v_sync_start = v_active + v_fp;
        v_sync_end   = v_sync_start + v_sync;

        s0_active = (hx < h_active) && (vy < v_active);
        s0_hblank = (hx >= h_active);
        s0_vblank = (vy >= v_active);
        s0_hs     = (hx >= h_sync_start) && (hx < h_sync_end);
        s0_vs     = (vy >= v_sync_start) && (vy < v_sync_end);
        s0_in_src = (hx < {2'd0, lat_src_cols}) && (vy < {1'b0, lat_src_lines});

        // HSTATUS / VSTATUS: 00=SYNC, 01=BP, 10=ACTIVE, 11=FP
        if (hx < h_active) begin
            live_hstatus = 2'b10;
        end else if (hx < h_sync_start) begin
            live_hstatus = 2'b11;
        end else if (hx < h_sync_end) begin
            live_hstatus = 2'b00;
        end else begin
            live_hstatus = 2'b01;
        end

        if (vy < v_active) begin
            live_vstatus = 2'b10;
        end else if (vy < v_sync_start) begin
            live_vstatus = 2'b11;
        end else if (vy < v_sync_end) begin
            live_vstatus = 2'b00;
        end else begin
            live_vstatus = 2'b01;
        end

        // Real GP32 TFT is 240x320 portrait (LINEVAL=319). In Landscape mode (v_active=240),
        // use virt_line (0..319, advancing every 312 ce_pix ticks) so LINECNT smoothly visits
        // every value 319..0 instead of skipping 79..1 (fixes libmirko gp_waitVsync hangs!).
        linecnt_src = is_portrait ? vy : virt_line;
        if (!reg_envid || (vy >= v_active)) begin
            live_linecnt = 10'd0;
        end else if (reg_lineval >= linecnt_src) begin
            live_linecnt = reg_lineval - linecnt_src;
        end else begin
            live_linecnt = 10'd0;
        end

        if (hx >= (h_total - 10'd1)) begin
            hx_next = 10'd0;
            if (vy >= (v_total - 10'd1)) begin
                vy_next = 10'd0;
            end else begin
                vy_next = vy + 10'd1;
            end
        end else begin
            hx_next = hx + 10'd1;
            vy_next = vy;
        end

        // Portrait->Landscape Rotation Address Mapper: a*240 + b (multiplier-free)
        rot_mul_a = 9'd0;
        rot_add_b = 9'd0;
        if (s0_active) begin
            case (cfg_rot_mode)
                2'b01: begin
                    // Portrait 240x320: y * 240 + x
                    rot_mul_a = vy[8:0];
                    rot_add_b = hx[8:0];
                end
                2'b10: begin
                    // 270° / 90° CW Landscape: (319 - x) * 240 + y
                    rot_mul_a = 9'd319 - hx[8:0];
                    rot_add_b = vy[8:0];
                end
                default: begin
                    // 00 (and 11): 90° CCW Landscape (GP32 default): x * 240 + (239 - y)
                    rot_mul_a = hx[8:0];
                    rot_add_b = 9'd239 - vy[8:0];
                end
            endcase
        end

        rot_mul_240 = {rot_mul_a, 8'd0} - {4'd0, rot_mul_a, 4'd0};
        rd_addr     = s0_active ? (rot_mul_240 + {8'd0, rot_add_b}) : 17'd0;

        vblank_start_pulse = ce_pix && (hx == 10'd0) && (vy == v_active) && reg_envid;
        frame_start_pulse  = NO_ROT_FB
                           ? (ce_pix && (hx == 10'd0) && (vy == (PORT_V_TOTAL - 10'd1)) && reg_envid)
                           : vblank_start_pulse;
        line_trigger_pulse = ce_pix && (hx == 10'd0) && (vy < (PORT_V_ACTIVE - 10'd1));
        vsync_start_pulse  = ce_pix && (hx == 10'd0) && (vy == v_sync_start) && reg_envid;
    end

    // Stage 1 RGB Expansion (RGB555+I vs RGB565)
    logic [7:0] exp_r, exp_g, exp_b;
    always_comb begin
        if (reg_frm565) begin
            exp_r = {fb_rd_data[15:11], fb_rd_data[15:13]};
            exp_g = {fb_rd_data[10:5],  fb_rd_data[10:9]};
            exp_b = {fb_rd_data[4:0],   fb_rd_data[4:2]};
        end else begin
            exp_r = {fb_rd_data[15:11], fb_rd_data[0], fb_rd_data[15:14]};
            exp_g = {fb_rd_data[10:6],  fb_rd_data[0], fb_rd_data[10:9]};
            exp_b = {fb_rd_data[5:1],   fb_rd_data[0], fb_rd_data[5:4]};
        end
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            hx         <= 10'd0;
            vy         <= 10'd0;
            virt_sub   <= 9'd0;
            virt_line  <= 10'd0;
            s1_active  <= 1'b0;
            s1_hblank  <= 1'b1;
            s1_vblank  <= 1'b1;
            s1_hs      <= 1'b0;
            s1_vs      <= 1'b0;
            s1_in_src  <= 1'b0;
            vga_r      <= 8'd0;
            vga_g      <= 8'd0;
            vga_b      <= 8'd0;
            vga_hs     <= 1'b0;
            vga_vs     <= 1'b0;
            vga_hblank      <= 1'b1;
            vga_vblank      <= 1'b1;
            reg_tpal_active <= 25'd0;
        end else if (ce_pix) begin
            // Stage 0 -> Stage 1
            hx        <= hx_next;
            vy        <= vy_next;
            if (!reg_envid || ((vy_next == 10'd0) && (hx_next == 10'd0))) begin
                reg_tpal_active <= reg_tpal[24:0];
            end
            if ((vy_next == 10'd0) && (hx_next == 10'd0)) begin
                virt_sub  <= 9'd0;
                virt_line <= 10'd0;
            end else if (vy < v_active) begin
                if (virt_sub == 9'd311) begin
                    virt_sub <= 9'd0;
                    if (virt_line < 10'd319) begin
                        virt_line <= virt_line + 10'd1;
                    end
                end else begin
                    virt_sub <= virt_sub + 9'd1;
                end
            end
            s1_active <= s0_active;
            s1_hblank <= s0_hblank;
            s1_vblank <= s0_vblank;
            s1_hs     <= s0_hs;
            s1_vs     <= s0_vs;
            s1_in_src <= s0_in_src;

            // Stage 1 -> Output
            vga_hs     <= s1_hs;
            vga_vs     <= s1_vs;
            vga_hblank <= s1_hblank;
            vga_vblank <= s1_vblank;
            if (s1_active && reg_envid) begin
                if (reg_tpal_active[24]) begin
                    // S3C2400X VSYNC-latched TPAL temporary palette solid-color override (24-bit RGB)
                    vga_r <= reg_tpal_active[23:16];
                    vga_g <= reg_tpal_active[15:8];
                    vga_b <= reg_tpal_active[7:0];
                end else if (!NO_ROT_FB || s1_in_src) begin
                    vga_r <= exp_r;
                    vga_g <= exp_g;
                    vga_b <= exp_b;
                end else begin
                    vga_r <= 8'd0;
                    vga_g <= 8'd0;
                    vga_b <= 8'd0;
                end
            end else begin
                vga_r <= 8'd0;
                vga_g <= 8'd0;
                vga_b <= 8'd0;
            end
        end
    end

    // =========================================================================
    // MMIO Register Read / Write + Interrupt Status
    // =========================================================================
    logic [1:0] sw_intpnd_clr;
    logic [1:0] sw_srcpnd_clr;
    logic [1:0] next_intpnd;
    logic [1:0] next_srcpnd;

    always_comb begin
        sw_intpnd_clr = 2'b00;
        sw_srcpnd_clr = 2'b00;
        if (mmio_sel && mmio_we && !pal_sel && mmio_be[0]) begin
            if (mmio_addr[11:2] == 10'h015) sw_intpnd_clr = mmio_wdata[1:0];
            if (mmio_addr[11:2] == 10'h016) sw_srcpnd_clr = mmio_wdata[1:0];
        end

        next_srcpnd = (reg_lcdsrcpnd & ~sw_srcpnd_clr) | (vsync_start_pulse ? 2'b10 : 2'b00);
        next_intpnd = (reg_lcdintpnd & ~sw_intpnd_clr)
                    | ((vsync_start_pulse && !reg_lcdintmsk[1]) ? 2'b10 : 2'b00);
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            reg_lcdcon1_lo <= 18'd0;
            reg_lcdcon2    <= 32'd0;
            reg_lcdcon3    <= 32'd0;
            reg_lcdcon4    <= 32'd0;
            reg_lcdcon5_lo <= 13'd0;
            reg_lcdsaddr1  <= 32'd0;
            reg_lcdsaddr2  <= 32'd0;
            reg_lcdsaddr3  <= 32'd0;
            reg_redlut     <= 32'd0;
            reg_greenlut   <= 32'd0;
            reg_bluelut    <= 32'd0;
            reg_dithmode   <= 32'd0;
            reg_tpal       <= 32'd0;
            reg_lcdintpnd  <= 2'b00;
            reg_lcdsrcpnd  <= 2'b00;
            reg_lcdintmsk  <= 2'b11;
            irq_lcd        <= 1'b0;
            was_pal_read   <= 1'b0;
            reg_rdata      <= 32'd0;
        end else begin
            irq_lcd       <= vsync_start_pulse && !reg_lcdintmsk[1];
            reg_lcdsrcpnd <= next_srcpnd;
            reg_lcdintpnd <= next_intpnd;

            if (mmio_sel) begin
                was_pal_read <= (!mmio_we && pal_sel);

                if (mmio_we && !pal_sel) begin
                    case (mmio_addr[11:2])
                        10'h000: begin
                            if (mmio_be[0]) reg_lcdcon1_lo[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdcon1_lo[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_lcdcon1_lo[17:16] <= mmio_wdata[17:16];
                        end
                        10'h001: begin
                            if (mmio_be[0]) reg_lcdcon2[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdcon2[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_lcdcon2[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_lcdcon2[31:24] <= mmio_wdata[31:24];
                        end
                        10'h002: begin
                            if (mmio_be[0]) reg_lcdcon3[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdcon3[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_lcdcon3[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_lcdcon3[31:24] <= mmio_wdata[31:24];
                        end
                        10'h003: begin
                            if (mmio_be[0]) reg_lcdcon4[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdcon4[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_lcdcon4[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_lcdcon4[31:24] <= mmio_wdata[31:24];
                        end
                        10'h004: begin
                            if (mmio_be[0]) reg_lcdcon5_lo[7:0]  <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdcon5_lo[12:8] <= mmio_wdata[12:8];
                        end
                        10'h005: begin
                            if (mmio_be[0]) reg_lcdsaddr1[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdsaddr1[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_lcdsaddr1[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_lcdsaddr1[31:24] <= mmio_wdata[31:24];
                        end
                        10'h006: begin
                            if (mmio_be[0]) reg_lcdsaddr2[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdsaddr2[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_lcdsaddr2[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_lcdsaddr2[31:24] <= mmio_wdata[31:24];
                        end
                        10'h007: begin
                            if (mmio_be[0]) reg_lcdsaddr3[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_lcdsaddr3[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_lcdsaddr3[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_lcdsaddr3[31:24] <= mmio_wdata[31:24];
                        end
                        10'h008: begin
                            if (mmio_be[0]) reg_redlut[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_redlut[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_redlut[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_redlut[31:24] <= mmio_wdata[31:24];
                        end
                        10'h009: begin
                            if (mmio_be[0]) reg_greenlut[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_greenlut[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_greenlut[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_greenlut[31:24] <= mmio_wdata[31:24];
                        end
                        10'h00A: begin
                            if (mmio_be[0]) reg_bluelut[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_bluelut[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_bluelut[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_bluelut[31:24] <= mmio_wdata[31:24];
                        end
                        10'h013: begin
                            if (mmio_be[0]) reg_dithmode[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_dithmode[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_dithmode[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_dithmode[31:24] <= mmio_wdata[31:24];
                        end
                        10'h014: begin
                            if (mmio_be[0]) reg_tpal[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_tpal[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_tpal[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_tpal[31:24] <= mmio_wdata[31:24];
                        end
                        10'h017: begin
                            if (mmio_be[0]) reg_lcdintmsk <= mmio_wdata[1:0];
                        end
                        default: ;
                    endcase
                end else if (!mmio_we && !pal_sel) begin
                    case (mmio_addr[11:2])
                        10'h000: reg_rdata <= {4'd0, live_linecnt, reg_lcdcon1_lo};
                        10'h001: reg_rdata <= reg_lcdcon2;
                        10'h002: reg_rdata <= reg_lcdcon3;
                        10'h003: reg_rdata <= reg_lcdcon4;
                        10'h004: reg_rdata <= {15'd0, live_vstatus, live_hstatus, reg_lcdcon5_lo};
                        10'h005: reg_rdata <= reg_lcdsaddr1;
                        10'h006: reg_rdata <= reg_lcdsaddr2;
                        10'h007: reg_rdata <= reg_lcdsaddr3;
                        10'h008: reg_rdata <= reg_redlut;
                        10'h009: reg_rdata <= reg_greenlut;
                        10'h00A: reg_rdata <= reg_bluelut;
                        10'h013: reg_rdata <= reg_dithmode;
                        10'h014: reg_rdata <= reg_tpal;
                        10'h015: reg_rdata <= {30'd0, reg_lcdintpnd};
                        10'h016: reg_rdata <= {30'd0, reg_lcdsrcpnd};
                        10'h017: reg_rdata <= {30'd0, reg_lcdintmsk};
                        default: reg_rdata <= 32'd0;
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // Sequential SDRAM DMA Fetcher & Pixel Unpacker (Write side of rot_fb / line_buf)
    // =========================================================================
    typedef enum logic [2:0] {
        DMA_IDLE,
        DMA_WAIT,
        DMA_UNPACK,
        DMA_FLUSH,
        DMA_WAIT_LINE
    } dma_state_t;

    dma_state_t  dma_state;
    logic [31:0] lat_stride_bytes;
    logic [3:0]  lat_bppmode;
    logic        lat_hwswp;
    logic        lat_bswp;

    logic [31:0] cur_line_addr;
    logic [31:0] cur_word_addr;
    logic [31:0] word_buf;
    logic [8:0]  line_cnt;
    logic [7:0]  col_cnt;
    logic [4:0]  pix_in_word;
    logic [16:0] fb_line_base;
    logic [16:0] wr_addr_cur;

    logic        fb16_wr_valid;
    logic [16:0] fb16_wr_addr;
    logic [15:0] fb16_wr_data;
    logic        pal_s1_valid;
    logic [16:0] pal_s1_addr;
    logic [7:0]  pal_addr_reg;
    logic        pal_pipe_valid;
    logic [16:0] pal_pipe_addr;
    logic        flush_wait;
    logic        line_more;

    // Frame geometry / stride helpers
    logic [10:0] calc_raw_lines;
    logic [11:0] calc_raw_cols;
    logic [8:0]  calc_src_lines;
    logic [7:0]  calc_src_cols;
    logic [12:0] calc_stride_bytes;
    logic [31:0] cfg_fb_base;

    // Unpack combinational wires
    logic [31:0] active_word;
    logic [15:0] unpack_pix16;
    logic [7:0]  unpack_pal_idx;
    logic [1:0]  unpack_byte_idx;
    logic [1:0]  unpack_phys_byte_idx;
    logic [7:0]  unpack_byte;
    logic [4:0]  max_pix_word;

    logic [31:0] next_line_byte;
    logic [4:0]  next_line_init_pix;
    logic [4:0]  frame_init_pix;

    function automatic [4:0] calc_init_pix(input [1:0] byte_ofs, input [3:0] bpp);
        begin
            case (bpp)
                4'b1100: calc_init_pix = {4'd0, byte_ofs[1]};          // 16bpp
                4'b1011: calc_init_pix = {3'd0, byte_ofs};             // 8bpp
                4'b1010: calc_init_pix = {2'd0, byte_ofs, 1'b0};       // 4bpp
                4'b1001: calc_init_pix = {1'd0, byte_ofs, 2'b00};      // 2bpp
                4'b1000: calc_init_pix = {byte_ofs, 3'b000};           // 1bpp
                default: calc_init_pix = {4'd0, byte_ofs[1]};
            endcase
        end
    endfunction

    always_comb begin
        cfg_fb_base    = {1'b0, reg_lcdsaddr1[29:0], 1'b0};
        calc_raw_lines = {1'b0, reg_lineval} + 11'd1;
        calc_src_lines = (calc_raw_lines > 11'd320) ? 9'd320 : calc_raw_lines[8:0];
        calc_raw_cols  = {1'b0, reg_hozval} + 12'd1;
        calc_src_cols  = (calc_raw_cols > 12'd240) ? 8'd240 : calc_raw_cols[7:0];

        if (reg_pagewidth != 11'd0) begin
            calc_stride_bytes = ({1'b0, reg_pagewidth} + {1'b0, reg_offsize}) << 1;
        end else begin
            case (reg_bppmode)
                4'b1100: calc_stride_bytes = {4'd0, calc_src_cols, 1'b0};
                4'b1011: calc_stride_bytes = {5'd0, calc_src_cols};
                4'b1010: calc_stride_bytes = {6'd0, calc_src_cols[7:1]};
                4'b1001: calc_stride_bytes = {7'd0, calc_src_cols[7:2]};
                4'b1000: calc_stride_bytes = {8'd0, calc_src_cols[7:3]};
                default: calc_stride_bytes = {4'd0, calc_src_cols, 1'b0};
            endcase
        end

        frame_init_pix     = calc_init_pix(cfg_fb_base[1:0], reg_bppmode);
        next_line_byte     = cur_line_addr + lat_stride_bytes;
        next_line_init_pix = calc_init_pix(next_line_byte[1:0], lat_bppmode);

        // Max pixel index within a 32-bit word
        case (lat_bppmode)
            4'b1100: max_pix_word = 5'd1;
            4'b1011: max_pix_word = 5'd3;
            4'b1010: max_pix_word = 5'd7;
            4'b1001: max_pix_word = 5'd15;
            4'b1000: max_pix_word = 5'd31;
            default: max_pix_word = 5'd1;
        endcase

        // Extract pixel from incoming dma_rdata (in DMA_WAIT) or word_buf (in DMA_UNPACK)
        active_word = (dma_state == DMA_WAIT) ? dma_rdata : word_buf;

        if (lat_hwswp ? pix_in_word[0] : ~pix_in_word[0]) begin
            unpack_pix16 = active_word[31:16];
        end else begin
            unpack_pix16 = active_word[15:0];
        end

        case (lat_bppmode)
            4'b1011: unpack_byte_idx = pix_in_word[1:0];
            4'b1010: unpack_byte_idx = pix_in_word[2:1];
            4'b1001: unpack_byte_idx = pix_in_word[3:2];
            4'b1000: unpack_byte_idx = pix_in_word[4:3];
            default: unpack_byte_idx = pix_in_word[1:0];
        endcase

        // Palette modes (1/2/4/8bpp) only read pal_ram in DMA_UNPACK, where word_buf is already registered
        unpack_phys_byte_idx = lat_bswp ? unpack_byte_idx : ~unpack_byte_idx;
        case (unpack_phys_byte_idx)
            2'd0: unpack_byte = word_buf[7:0];
            2'd1: unpack_byte = word_buf[15:8];
            2'd2: unpack_byte = word_buf[23:16];
            2'd3: unpack_byte = word_buf[31:24];
        endcase

        case (lat_bppmode)
            4'b1011: unpack_pal_idx = unpack_byte;
            4'b1010: unpack_pal_idx = pix_in_word[0] ? {4'd0, unpack_byte[3:0]} : {4'd0, unpack_byte[7:4]};
            4'b1001: begin
                case (pix_in_word[1:0])
                    2'd0: unpack_pal_idx = {6'd0, unpack_byte[7:6]};
                    2'd1: unpack_pal_idx = {6'd0, unpack_byte[5:4]};
                    2'd2: unpack_pal_idx = {6'd0, unpack_byte[3:2]};
                    2'd3: unpack_pal_idx = {6'd0, unpack_byte[1:0]};
                endcase
            end
            4'b1000: unpack_pal_idx = {7'd0, unpack_byte[3'd7 - pix_in_word[2:0]]};
            default: unpack_pal_idx = unpack_byte;
        endcase

        pal_dma_addr = pal_addr_reg;
        wr_addr_cur  = NO_ROT_FB ? {8'd0, line_cnt[0], col_cnt[7:0]} : (fb_line_base + {9'd0, col_cnt});

        rot_wr_en   = fb16_wr_valid | pal_pipe_valid;
        rot_wr_addr = fb16_wr_valid ? fb16_wr_addr : pal_pipe_addr;
        rot_wr_data = fb16_wr_valid ? fb16_wr_data : pal_dma_q;
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            dma_state        <= DMA_IDLE;
            dma_req          <= 1'b0;
            dma_addr         <= 32'd0;
            lat_stride_bytes <= 32'd0;
            lat_src_lines    <= 9'd0;
            lat_src_cols     <= 8'd0;
            lat_bppmode      <= 4'd0;
            lat_hwswp        <= 1'b0;
            lat_bswp         <= 1'b0;
            cur_line_addr    <= 32'd0;
            cur_word_addr    <= 32'd0;
            word_buf         <= 32'd0;
            line_cnt         <= 9'd0;
            col_cnt          <= 8'd0;
            pix_in_word      <= 5'd0;
            fb_line_base     <= 17'd0;
            fb16_wr_valid    <= 1'b0;
            fb16_wr_addr     <= 17'd0;
            fb16_wr_data     <= 16'd0;
            pal_s1_valid     <= 1'b0;
            pal_s1_addr      <= 17'd0;
            pal_addr_reg     <= 8'd0;
            pal_pipe_valid   <= 1'b0;
            pal_pipe_addr    <= 17'd0;
            flush_wait       <= 1'b0;
            line_more        <= 1'b0;
        end else begin
            fb16_wr_valid  <= 1'b0;
            pal_s1_valid   <= 1'b0;
            // Stage 1 -> Stage 2 of palette read pipeline (splits unpack mux from pal_ram read for 100 MHz)
            pal_pipe_valid <= pal_s1_valid;
            pal_pipe_addr  <= pal_s1_addr;

            case (dma_state)
                DMA_IDLE: begin
                    dma_req   <= 1'b0;
                    line_more <= 1'b0;
                    if (frame_start_pulse) begin
                        lat_stride_bytes <= {19'd0, calc_stride_bytes};
                        lat_src_lines    <= calc_src_lines;
                        lat_src_cols     <= calc_src_cols;
                        lat_bppmode      <= reg_bppmode;
                        lat_hwswp        <= reg_hwswp;
                        lat_bswp         <= reg_bswp;
                        cur_line_addr    <= cfg_fb_base;
                        cur_word_addr    <= {cfg_fb_base[31:2], 2'b00};
                        line_cnt         <= 9'd0;
                        col_cnt          <= 8'd0;
                        fb_line_base     <= 17'd0;
                        pix_in_word      <= frame_init_pix;
                        dma_req          <= 1'b1;
                        dma_addr         <= {cfg_fb_base[31:2], 2'b00};
                        dma_state        <= DMA_WAIT;
                    end
                end

                DMA_WAIT: begin
                    if (dma_ready) begin
                        word_buf <= dma_rdata;
                        if (!reg_envid) begin
                            dma_req   <= 1'b0;
                            line_more <= 1'b0;
                            dma_state <= DMA_FLUSH;
                        end else if (lat_bppmode == 4'b1100) begin
                            // 16bpp fast path: write pixel 0 immediately and pipeline next fetch
                            fb16_wr_valid <= 1'b1;
                            fb16_wr_addr  <= wr_addr_cur;
                            fb16_wr_data  <= unpack_pix16;

                            if (col_cnt == (lat_src_cols - 8'd1)) begin
                                if (line_cnt == (lat_src_lines - 9'd1)) begin
                                    dma_req   <= 1'b0;
                                    line_more <= 1'b0;
                                    dma_state <= DMA_FLUSH;
                                end else if (NO_ROT_FB) begin
                                    dma_req   <= 1'b0;
                                    line_more <= 1'b1;
                                    dma_state <= DMA_FLUSH;
                                end else begin
                                    line_cnt      <= line_cnt + 9'd1;
                                    col_cnt       <= 8'd0;
                                    fb_line_base  <= fb_line_base + 17'd240;
                                    cur_line_addr <= next_line_byte;
                                    cur_word_addr <= {next_line_byte[31:2], 2'b00};
                                    pix_in_word   <= next_line_init_pix;
                                    dma_req       <= 1'b1;
                                    dma_addr      <= {next_line_byte[31:2], 2'b00};
                                    dma_state     <= DMA_WAIT;
                                end
                            end else if (pix_in_word[0]) begin
                                // Started unaligned at halfword 1 -> advance to next word
                                col_cnt       <= col_cnt + 8'd1;
                                pix_in_word   <= 5'd0;
                                cur_word_addr <= cur_word_addr + 32'd4;
                                dma_req       <= 1'b1;
                                dma_addr      <= cur_word_addr + 32'd4;
                                dma_state     <= DMA_WAIT;
                            end else begin
                                // Pixel 1 remains in word_buf; pre-fetch next word if more cols follow it
                                col_cnt     <= col_cnt + 8'd1;
                                pix_in_word <= 5'd1;
                                if ((col_cnt + 8'd1) < (lat_src_cols - 8'd1)) begin
                                    cur_word_addr <= cur_word_addr + 32'd4;
                                    dma_req       <= 1'b1;
                                    dma_addr      <= cur_word_addr + 32'd4;
                                end else begin
                                    dma_req       <= 1'b0;
                                end
                                dma_state <= DMA_UNPACK;
                            end
                        end else begin
                            // 1/2/4/8bpp palette modes: unpack sequentially in DMA_UNPACK
                            dma_req   <= 1'b0;
                            dma_state <= DMA_UNPACK;
                        end
                    end
                end

                DMA_UNPACK: begin
                    if (lat_bppmode == 4'b1100) begin
                        fb16_wr_valid <= 1'b1;
                        fb16_wr_addr  <= wr_addr_cur;
                        fb16_wr_data  <= unpack_pix16;

                        if (col_cnt == (lat_src_cols - 8'd1)) begin
                            if ((line_cnt == (lat_src_lines - 9'd1)) || !reg_envid) begin
                                dma_req   <= 1'b0;
                                line_more <= 1'b0;
                                dma_state <= DMA_FLUSH;
                            end else if (NO_ROT_FB) begin
                                dma_req   <= 1'b0;
                                line_more <= 1'b1;
                                dma_state <= DMA_FLUSH;
                            end else begin
                                line_cnt      <= line_cnt + 9'd1;
                                col_cnt       <= 8'd0;
                                fb_line_base  <= fb_line_base + 17'd240;
                                cur_line_addr <= next_line_byte;
                                cur_word_addr <= {next_line_byte[31:2], 2'b00};
                                pix_in_word   <= next_line_init_pix;
                                dma_req       <= 1'b1;
                                dma_addr      <= {next_line_byte[31:2], 2'b00};
                                dma_state     <= DMA_WAIT;
                            end
                        end else begin
                            // Next word was already pre-fetched on DMA_WAIT; wait for dma_ready even if !reg_envid
                            col_cnt     <= col_cnt + 8'd1;
                            pix_in_word <= 5'd0;
                            dma_state   <= DMA_WAIT;
                        end
                    end else begin
                        // 1/2/4/8bpp: register palette index (Stage 1); pal_ram read on Stage 2; fb write on Stage 3
                        pal_s1_valid <= 1'b1;
                        pal_s1_addr  <= wr_addr_cur;
                        pal_addr_reg <= unpack_pal_idx;

                        if (col_cnt == (lat_src_cols - 8'd1)) begin
                            if ((line_cnt == (lat_src_lines - 9'd1)) || !reg_envid) begin
                                line_more  <= 1'b0;
                                flush_wait <= 1'b1;
                                dma_state  <= DMA_FLUSH;
                            end else if (NO_ROT_FB) begin
                                line_more  <= 1'b1;
                                flush_wait <= 1'b1;
                                dma_state  <= DMA_FLUSH;
                            end else begin
                                line_cnt      <= line_cnt + 9'd1;
                                col_cnt       <= 8'd0;
                                fb_line_base  <= fb_line_base + 17'd240;
                                cur_line_addr <= next_line_byte;
                                cur_word_addr <= {next_line_byte[31:2], 2'b00};
                                pix_in_word   <= next_line_init_pix;
                                dma_req       <= 1'b1;
                                dma_addr      <= {next_line_byte[31:2], 2'b00};
                                dma_state     <= DMA_WAIT;
                            end
                        end else if (pix_in_word == max_pix_word) begin
                            col_cnt       <= col_cnt + 8'd1;
                            pix_in_word   <= 5'd0;
                            cur_word_addr <= cur_word_addr + 32'd4;
                            if (!reg_envid) begin
                                line_more  <= 1'b0;
                                flush_wait <= 1'b1;
                                dma_state  <= DMA_FLUSH;
                            end else begin
                                dma_req   <= 1'b1;
                                dma_addr  <= cur_word_addr + 32'd4;
                                dma_state <= DMA_WAIT;
                            end
                        end else begin
                            col_cnt     <= col_cnt + 8'd1;
                            pix_in_word <= pix_in_word + 5'd1;
                        end
                    end
                end

                DMA_FLUSH: begin
                    // 2-cycle drain for pipelined palette->fb write
                    dma_req <= 1'b0;
                    if (flush_wait) begin
                        flush_wait <= 1'b0;
                    end else if (NO_ROT_FB && line_more && reg_envid) begin
                        dma_state <= DMA_WAIT_LINE;
                    end else begin
                        dma_state <= DMA_IDLE;
                    end
                end

                DMA_WAIT_LINE: begin
                    // Streaming portrait mode: wait for start of active scanline to prefetch next line into opposite bank
                    dma_req <= 1'b0;
                    if (!reg_envid) begin
                        line_more <= 1'b0;
                        dma_state <= DMA_IDLE;
                    end else if (line_trigger_pulse) begin
                        line_cnt      <= line_cnt + 9'd1;
                        col_cnt       <= 8'd0;
                        cur_line_addr <= next_line_byte;
                        cur_word_addr <= {next_line_byte[31:2], 2'b00};
                        pix_in_word   <= next_line_init_pix;
                        dma_req       <= 1'b1;
                        dma_addr      <= {next_line_byte[31:2], 2'b00};
                        dma_state     <= DMA_WAIT;
                    end
                end

                default: begin
                    dma_req   <= 1'b0;
                    line_more <= 1'b0;
                    dma_state <= DMA_IDLE;
                end
            endcase
        end
    end

endmodule
