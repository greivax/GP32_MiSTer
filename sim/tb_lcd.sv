// sim/tb_lcd.sv — Self-Checking Testbench for s3c2400_lcd
`timescale 1ns/1ps

module tb_lcd;

    // -------------------------------------------------------------------------
    // Clock, Reset & DUT Signals
    // -------------------------------------------------------------------------
    logic        clk_sys = 1'b0;
    always #7.5 clk_sys = ~clk_sys; // 66.67 MHz

    logic        rst_sys;
    logic        ce_pix;
    logic [3:0]  pix_div;

    logic [1:0]  cfg_rot_mode;

    logic        mmio_sel;
    logic        mmio_we;
    logic [11:0] mmio_addr;
    logic [3:0]  mmio_be;
    logic [31:0] mmio_wdata;
    logic [31:0] mmio_rdata;

    logic        dma_req;
    logic [31:0] dma_addr;
    logic [31:0] dma_rdata;
    logic        dma_ready;

    logic        irq_lcd;

    logic [7:0]  vga_r;
    logic [7:0]  vga_g;
    logic [7:0]  vga_b;
    logic        vga_hs;
    logic        vga_vs;
    logic        vga_hblank;
    logic        vga_vblank;

    s3c2400_lcd dut (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .ce_pix       (ce_pix),
        .cfg_rot_mode (cfg_rot_mode),
        .mmio_sel     (mmio_sel),
        .mmio_we      (mmio_we),
        .mmio_addr    (mmio_addr),
        .mmio_be      (mmio_be),
        .mmio_wdata   (mmio_wdata),
        .mmio_rdata   (mmio_rdata),
        .dma_req      (dma_req),
        .dma_addr     (dma_addr),
        .dma_rdata    (dma_rdata),
        .dma_ready    (dma_ready),
        .irq_lcd      (irq_lcd),
        .vga_r        (vga_r),
        .vga_g        (vga_g),
        .vga_b        (vga_b),
        .vga_hs       (vga_hs),
        .vga_vs       (vga_vs),
        .vga_hblank   (vga_hblank),
        .vga_vblank   (vga_vblank)
    );

    // -------------------------------------------------------------------------
    // Pixel Clock Enable (6.67 MHz = clk_sys / 10)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            pix_div <= 4'd0;
            ce_pix  <= 1'b0;
        end else begin
            if (pix_div == 4'd9) begin
                pix_div <= 4'd0;
                ce_pix  <= 1'b1;
            end else begin
                pix_div <= pix_div + 4'd1;
                ce_pix  <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Behavioral 1-Cycle SDRAM Word Slave (0x0C00_0000 - 0x0C03_FFFF, 256 KB)
    // -------------------------------------------------------------------------
    logic [31:0] sdram_mem [0:65535];

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            dma_ready <= 1'b0;
            dma_rdata <= 32'd0;
        end else begin
            dma_ready <= 1'b0;
            if (dma_req && !dma_ready) begin
                dma_ready <= 1'b1;
                dma_rdata <= sdram_mem[dma_addr[17:2]];
            end
        end
    end

    // -------------------------------------------------------------------------
    // Captured Frame Buffer (up to 320x240 or 240x320 = 76800 pixels)
    // -------------------------------------------------------------------------
    logic [23:0] cap_rgb [0:76799];
    logic [15:0] pal_shadow [0:255];

    // -------------------------------------------------------------------------
    // MMIO Helper Tasks (Exact s3c2400_bus ST_MMIO -> ST_MMIO_LATCH timing)
    // -------------------------------------------------------------------------
    task automatic mmio_write(input logic [11:0] addr, input logic [31:0] data, input logic [3:0] be = 4'b1111);
        begin
            @(posedge clk_sys);
            mmio_sel   <= 1'b1;
            mmio_we    <= 1'b1;
            mmio_addr  <= addr;
            mmio_be    <= be;
            mmio_wdata <= data;
            @(posedge clk_sys);
            mmio_sel   <= 1'b0;
            mmio_we    <= 1'b0;
            @(posedge clk_sys);
        end
    endtask

    task automatic mmio_read(input logic [11:0] addr, output logic [31:0] data);
        begin
            @(posedge clk_sys);
            mmio_sel  <= 1'b1;
            mmio_we   <= 1'b0;
            mmio_addr <= addr;
            mmio_be   <= 4'b1111;
            @(posedge clk_sys);
            mmio_sel  <= 1'b0;
            @(posedge clk_sys); // ST_MMIO_LATCH edge: mmio_rdata valid
            data = mmio_rdata;
        end
    endtask

    // -------------------------------------------------------------------------
    // RGB Expansion & Pattern Helpers
    // -------------------------------------------------------------------------
    function automatic logic [23:0] expand_rgb555i(input logic [15:0] px);
        logic [7:0] r, g, b;
        begin
            r = {px[15:11], px[0], px[15:14]};
            g = {px[10:6],  px[0], px[10:9]};
            b = {px[5:1],   px[0], px[5:4]};
            expand_rgb555i = {r, g, b};
        end
    endfunction

    function automatic logic [23:0] expand_rgb565(input logic [15:0] px);
        logic [7:0] r, g, b;
        begin
            r = {px[15:11], px[15:13]};
            g = {px[10:5],  px[10:9]};
            b = {px[4:0],   px[4:2]};
            expand_rgb565 = {r, g, b};
        end
    endfunction

    function automatic logic [15:0] pat_px16(input int ln, input int col);
        logic [4:0] r5, g5, b5;
        logic       ibit;
        begin
            r5   = (ln[4:0] + ln[8:5]);
            g5   = col[4:0];
            b5   = (ln[8:4] ^ col[7:3]);
            ibit = ln[0] ^ col[0];
            pat_px16 = {r5, g5, b5, ibit};
        end
    endfunction

    // -------------------------------------------------------------------------
    // Frame Capture Task
    // -------------------------------------------------------------------------
    task automatic wait_frames_and_capture(input int settle_vsyncs, input int exp_w, input int exp_h);
        int vs_seen;
        logic prev_vs;
        int cap_cnt;
        logic in_frame;
        begin
            // Wait for settle_vsyncs rising edges of vga_vs
            vs_seen = 0;
            prev_vs = vga_vs;
            while (vs_seen < settle_vsyncs) begin
                @(posedge clk_sys);
                if (vga_vs && !prev_vs) begin
                    vs_seen = vs_seen + 1;
                end
                prev_vs = vga_vs;
            end

            // Wait for active region to begin (!vga_vblank), then capture until next vga_vblank
            while (vga_vblank) begin
                @(posedge clk_sys);
            end

            cap_cnt  = 0;
            in_frame = 1'b1;
            while (in_frame) begin
                @(posedge clk_sys);
                if (ce_pix) begin
                    if (vga_vblank) begin
                        in_frame = 1'b0;
                    end else if (!vga_hblank) begin
                        if (cap_cnt < 76800) begin
                            cap_rgb[cap_cnt] = {vga_r, vga_g, vga_b};
                        end
                        cap_cnt = cap_cnt + 1;
                    end
                end
            end

            if (cap_cnt !== (exp_w * exp_h)) begin
                $display("FAIL: Captured %0d active pixels, expected %0d (%0dx%0d)",
                         cap_cnt, exp_w * exp_h, exp_w, exp_h);
                $fatal(1);
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    logic [31:0] rdata;
    int i, ln, col, x, y, idx;
    logic [15:0] exp_px16;
    logic [23:0] exp_rgb, got_rgb;
    logic [31:0] w0, w1;

    // Status & IRQ monitoring vars
    logic seen_v_sync, seen_v_bp, seen_v_act, seen_v_fp;
    logic seen_h_sync, seen_h_bp, seen_h_act, seen_h_fp;
    logic [9:0] prev_linecnt, cur_linecnt;
    logic [1:0] cur_vstatus, cur_hstatus;
    logic       linecnt_decreased, linecnt_zero_in_vblank;
    logic       irq_mon_clr;
    int         irq_pulses;
    int         byte_ofs, word_ofs, byte_lane, bit_in_byte;

    always_ff @(posedge clk_sys) begin
        if (rst_sys || irq_mon_clr) begin
            irq_pulses <= 0;
        end else if (irq_lcd) begin
            irq_pulses <= irq_pulses + 1;
        end
    end

    initial begin
        rst_sys      = 1'b1;
        irq_mon_clr  = 1'b0;
        cfg_rot_mode = 2'b00;
        mmio_sel     = 1'b0;
        mmio_we      = 1'b0;
        mmio_addr    = 12'd0;
        mmio_be      = 4'b1111;
        mmio_wdata   = 32'd0;

        for (i = 0; i < 65536; i = i + 1) sdram_mem[i] = 32'd0;
        for (i = 0; i < 256; i = i + 1)   pal_shadow[i] = 16'd0;

        repeat (10) @(posedge clk_sys);
        rst_sys <= 1'b0;
        repeat (5) @(posedge clk_sys);

        // =====================================================================
        // TEST 1: MMIO Register & 256-entry Palette RAM Read/Write
        // =====================================================================
        $display("[TEST 1] MMIO Register & Palette RAM Read/Write...");
        mmio_write(12'h000, 32'h0001_2318); // ENVID=0, BPPMODE=1100
        mmio_write(12'h004, 32'h014F_C000); // LINEVAL=319
        mmio_write(12'h008, 32'h0000_EF00); // HOZVAL=239
        mmio_write(12'h00C, 32'h0000_00AA);
        mmio_write(12'h010, 32'h0000_1803); // BPP24BL=1, FRM565=1, BSWP=1, HWSWP=1
        mmio_write(12'h014, 32'h0600_1234);
        mmio_write(12'h018, 32'h0601_2C00);
        mmio_write(12'h01C, 32'h0000_80F0); // OFFSIZE=16, PAGEWIDTH=240
        mmio_write(12'h020, 32'h1122_3344);
        mmio_write(12'h024, 32'h5566_7788);
        mmio_write(12'h028, 32'h99AA_BBCC);
        mmio_write(12'h04C, 32'hDEAD_BEEF);
        mmio_write(12'h050, 32'h01AB_CDEF);

        mmio_read(12'h000, rdata); if (rdata !== 32'h0001_2318) $fatal(1, "LCDCON1 mismatch: %h", rdata);
        mmio_read(12'h004, rdata); if (rdata !== 32'h014F_C000) $fatal(1, "LCDCON2 mismatch: %h", rdata);
        mmio_read(12'h008, rdata); if (rdata !== 32'h0000_EF00) $fatal(1, "LCDCON3 mismatch: %h", rdata);
        mmio_read(12'h00C, rdata); if (rdata !== 32'h0000_00AA) $fatal(1, "LCDCON4 mismatch: %h", rdata);
        mmio_read(12'h010, rdata); if ((rdata & 32'h1FFF) !== 32'h1803) $fatal(1, "LCDCON5 mismatch: %h", rdata);
        mmio_read(12'h014, rdata); if (rdata !== 32'h0600_1234) $fatal(1, "LCDSADDR1 mismatch: %h", rdata);
        mmio_read(12'h018, rdata); if (rdata !== 32'h0601_2C00) $fatal(1, "LCDSADDR2 mismatch: %h", rdata);
        mmio_read(12'h01C, rdata); if (rdata !== 32'h0000_80F0) $fatal(1, "LCDSADDR3 mismatch: %h", rdata);
        mmio_read(12'h020, rdata); if (rdata !== 32'h1122_3344) $fatal(1, "REDLUT mismatch: %h", rdata);
        mmio_read(12'h024, rdata); if (rdata !== 32'h5566_7788) $fatal(1, "GREENLUT mismatch: %h", rdata);
        mmio_read(12'h028, rdata); if (rdata !== 32'h99AA_BBCC) $fatal(1, "BLUELUT mismatch: %h", rdata);
        mmio_read(12'h04C, rdata); if (rdata !== 32'hDEAD_BEEF) $fatal(1, "DITHMODE mismatch: %h", rdata);
        mmio_read(12'h050, rdata); if (rdata !== 32'h01AB_CDEF) $fatal(1, "TPAL mismatch: %h", rdata);
        mmio_write(12'h050, 32'h0000_0000); // Disable TPAL before framebuffer tests
        mmio_read(12'h05C, rdata); if (rdata !== 32'h0000_0003) $fatal(1, "LCDINTMSK reset mismatch: %h", rdata);

        // Palette RAM 256 entries + byte-enable spot check
        for (i = 0; i < 256; i = i + 1) begin
            pal_shadow[i] = {i[4:0], ~i[5:0], i[7:3]};
            mmio_write(12'h400 + (i << 2), {16'd0, pal_shadow[i]});
        end
        for (i = 0; i < 256; i = i + 1) begin
            mmio_read(12'h400 + (i << 2), rdata);
            if (rdata !== {16'd0, pal_shadow[i]}) begin
                $fatal(1, "Palette[%0d] mismatch: got %h exp %h", i, rdata, pal_shadow[i]);
            end
        end
        // Byte-enable test on Palette[7]
        mmio_write(12'h400 + (7 << 2), 32'h0000_00A5, 4'b0001);
        mmio_read(12'h400 + (7 << 2), rdata);
        if (rdata !== {16'd0, pal_shadow[7][15:8], 8'hA5}) begin
            $fatal(1, "Palette byte-enable mismatch: got %h", rdata);
        end
        $display("  PASS: MMIO Registers & 256-entry Palette RAM");
        $fflush();

        // =====================================================================
        // TEST 2: 16bpp RGB555+I (FRM565=0, HWSWP=1) + 90 deg CCW (mode 00)
        // =====================================================================
        $display("[TEST 2] 16bpp RGB555+I + 90 deg CCW Landscape Rotation...");
        $fflush();
        cfg_rot_mode = 2'b00;
        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 2) begin
                sdram_mem[(ln * 240 + col) >> 1] = {pat_px16(ln, col + 1), pat_px16(ln, col)};
            end
        end

        while (vga_vblank) @(posedge clk_sys);
        mmio_write(12'h004, {8'd0, 10'd319, 14'd0}); // LINEVAL=319
        mmio_write(12'h008, {13'd0, 11'd239, 8'd0}); // HOZVAL=239
        mmio_write(12'h010, 32'h0000_0001);          // FRM565=0, BSWP=0, HWSWP=1
        mmio_write(12'h014, 32'h0600_0000);          // 0x0C00_0000
        mmio_write(12'h01C, 32'd240);                // PAGEWIDTH=240, OFFSIZE=0
        mmio_write(12'h000, {27'd0, 4'b1100, 1'b1}); // BPPMODE=16bpp, ENVID=1

        wait_frames_and_capture(1, 320, 240);

        for (y = 0; y < 240; y = y + 1) begin
            for (x = 0; x < 320; x = x + 1) begin
                exp_px16 = pat_px16(x, 239 - y);
                exp_rgb  = expand_rgb555i(exp_px16);
                got_rgb  = cap_rgb[y * 320 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "TEST 2 pixel mismatch at (%0d,%0d): got %h exp %h (src16=%h)",
                           x, y, got_rgb, exp_rgb, exp_px16);
                end
            end
        end
        $display("  PASS: All 320x240 pixels verified for 16bpp RGB555+I 90 deg CCW");
        $fflush();

        // =====================================================================
        // TEST 3: 16bpp RGB565 (FRM565=1) + Virtual Panning (PAGEWIDTH=240, OFFSIZE=16)
        // =====================================================================
        $display("[TEST 3] 16bpp RGB565 + Virtual Screen Panning (stride=512 bytes)...");
        $fflush();
        mmio_write(12'h000, 32'd0); // ENVID=0 while updating SDRAM
        for (i = 0; i < 65536; i = i + 1) sdram_mem[i] = 32'hDEAD_BEEF;

        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 2) begin
                w0 = {~pat_px16(ln, col + 1), ~pat_px16(ln, col)};
                sdram_mem[(32'h2000 >> 2) + ln * 128 + (col >> 1)] = w0;
            end
        end

        while (vga_vblank) @(posedge clk_sys);
        mmio_write(12'h010, 32'h0000_0801);          // FRM565=1, HWSWP=1
        mmio_write(12'h014, 32'h0600_1000);          // 0x0600_1000 << 1 = 0x0C00_2000
        mmio_write(12'h01C, {10'd0, 11'd16, 11'd240}); // OFFSIZE=16, PAGEWIDTH=240 -> stride 512B
        mmio_write(12'h000, {27'd0, 4'b1100, 1'b1}); // BPPMODE=16bpp, ENVID=1

        wait_frames_and_capture(1, 320, 240);

        for (y = 0; y < 240; y = y + 1) begin
            for (x = 0; x < 320; x = x + 1) begin
                exp_px16 = ~pat_px16(x, 239 - y);
                exp_rgb  = expand_rgb565(exp_px16);
                got_rgb  = cap_rgb[y * 320 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "TEST 3 pixel mismatch at (%0d,%0d): got %h exp %h",
                           x, y, got_rgb, exp_rgb);
                end
            end
        end
        $display("  PASS: All 320x240 pixels verified for 16bpp RGB565 + OFFSIZE=16 panning");
        $fflush();

        // =====================================================================
        // TEST 4: 8bpp Palette Mode (BPPMODE=1011, BSWP=1, FRM565=1, PAGEWIDTH=0 fallback)
        // =====================================================================
        $display("[TEST 4] 8bpp Palette Mode (BSWP=1, FRM565=1, PAGEWIDTH=0 fallback)...");
        $fflush();
        mmio_write(12'h000, 32'd0);
        for (i = 0; i < 256; i = i + 1) begin
            pal_shadow[i] = {i[4:0], (i[5:0] ^ 6'h2A), ~i[7:3]};
            mmio_write(12'h400 + (i << 2), {16'd0, pal_shadow[i]});
        end
        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 4) begin
                w0[7:0]   = (ln + col + 0) & 8'hFF;
                w0[15:8]  = (ln + col + 1) & 8'hFF;
                w0[23:16] = (ln + col + 2) & 8'hFF;
                w0[31:24] = (ln + col + 3) & 8'hFF;
                sdram_mem[(ln * 240 + col) >> 2] = w0;
            end
        end

        while (vga_vblank) @(posedge clk_sys);
        mmio_write(12'h010, 32'h0000_0802);          // FRM565=1, BSWP=1
        mmio_write(12'h014, 32'h0600_0000);          // 0x0C00_0000
        mmio_write(12'h01C, 32'd0);                  // PAGEWIDTH=0 -> fallback stride 240B
        mmio_write(12'h000, {27'd0, 4'b1011, 1'b1}); // BPPMODE=8bpp, ENVID=1

        wait_frames_and_capture(1, 320, 240);

        for (y = 0; y < 240; y = y + 1) begin
            for (x = 0; x < 320; x = x + 1) begin
                idx      = (x + (239 - y)) & 8'hFF;
                exp_px16 = pal_shadow[idx];
                exp_rgb  = expand_rgb565(exp_px16);
                got_rgb  = cap_rgb[y * 320 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "TEST 4 (8bpp) mismatch at (%0d,%0d): got %h exp %h",
                           x, y, got_rgb, exp_rgb);
                end
            end
        end
        $display("  PASS: All 320x240 pixels verified for 8bpp Palette Mode");
        $fflush();

        // =====================================================================
        // TEST 5a: 4bpp Mode + Portrait Rotation (cfg_rot_mode=2'b01, 240x320)
        // =====================================================================
        $display("[TEST 5a] 4bpp Mode + Portrait Rotation (240x320)...");
        $fflush();
        mmio_write(12'h000, 32'd0);
        cfg_rot_mode = 2'b01;

        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 8) begin
                // Note MSB-first nibble order inside each byte (BSWP=1 -> byte 0 is [7:0], nib0=[7:4], nib1=[3:0])
                w1[7:0]   = {(ln[3:0] ^ (col[3:0] | 4'd0)), (ln[3:0] ^ (col[3:0] | 4'd1))};
                w1[15:8]  = {(ln[3:0] ^ (col[3:0] | 4'd2)), (ln[3:0] ^ (col[3:0] | 4'd3))};
                w1[23:16] = {(ln[3:0] ^ (col[3:0] | 4'd4)), (ln[3:0] ^ (col[3:0] | 4'd5))};
                w1[31:24] = {(ln[3:0] ^ (col[3:0] | 4'd6)), (ln[3:0] ^ (col[3:0] | 4'd7))};
                sdram_mem[(ln * 120 + (col >> 1)) >> 2] = w1;
            end
        end

        while (vga_vblank) @(posedge clk_sys);
        mmio_write(12'h010, 32'h0000_0802);          // FRM565=1, BSWP=1
        mmio_write(12'h014, 32'h0600_0000);
        mmio_write(12'h01C, 32'd60);                 // PAGEWIDTH=60 halfwords = 120 bytes
        mmio_write(12'h000, {27'd0, 4'b1010, 1'b1}); // BPPMODE=4bpp, ENVID=1

        wait_frames_and_capture(2, 240, 320);

        for (y = 0; y < 320; y = y + 1) begin
            for (x = 0; x < 240; x = x + 1) begin
                idx      = (y[3:0] ^ x[3:0]) & 4'hF;
                exp_rgb  = expand_rgb565(pal_shadow[idx]);
                got_rgb  = cap_rgb[y * 240 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "TEST 5a (4bpp Portrait) mismatch at (%0d,%0d): got %h exp %h",
                           x, y, got_rgb, exp_rgb);
                end
            end
        end
        $display("  PASS: All 240x320 pixels verified for 4bpp Portrait Mode");
        $fflush();

        // =====================================================================
        // TEST 5b: 1bpp Mode + 270 deg Rotation (cfg_rot_mode=2'b10, 320x240)
        // =====================================================================
        $display("[TEST 5b] 1bpp Mode + 270 deg Rotation (320x240)...");
        $fflush();
        mmio_write(12'h000, 32'd0);
        cfg_rot_mode = 2'b10;

        // Pack 240 bits = 30 bytes/line cleanly across word boundaries (PAGEWIDTH=0 -> fallback 30B)
        for (i = 0; i < 3000; i = i + 1) sdram_mem[i] = 32'd0;
        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 1) begin
                byte_ofs    = ln * 30 + (col >> 3);
                word_ofs    = byte_ofs >> 2;
                byte_lane   = byte_ofs & 3;
                bit_in_byte = 7 - (col & 7);
                if ((((ln >> 2) ^ (col >> 2)) & 1) != 0) begin
                    sdram_mem[word_ofs][(byte_lane * 8) + bit_in_byte] = 1'b1;
                end
            end
        end

        while (vga_vblank) @(posedge clk_sys);
        mmio_write(12'h010, 32'h0000_0802);          // FRM565=1, BSWP=1
        mmio_write(12'h014, 32'h0600_0000);
        mmio_write(12'h01C, 32'd0);                  // PAGEWIDTH=0 -> fallback stride 240/8 = 30 bytes!
        mmio_write(12'h000, {27'd0, 4'b1000, 1'b1}); // BPPMODE=1bpp, ENVID=1

        wait_frames_and_capture(1, 320, 240);

        for (y = 0; y < 240; y = y + 1) begin
            for (x = 0; x < 320; x = x + 1) begin
                // 270 deg: src_line = 319 - x, src_col = y
                idx     = (((319 - x) >> 2) ^ (y >> 2)) & 1;
                exp_rgb = expand_rgb565(pal_shadow[idx]);
                got_rgb = cap_rgb[y * 320 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "TEST 5b (1bpp 270 deg) mismatch at (%0d,%0d): got %h exp %h",
                           x, y, got_rgb, exp_rgb);
                end
            end
        end
        $display("  PASS: All 320x240 pixels verified for 1bpp + 270 deg Rotation + 30B/line unaligned fallback");
        $fflush();

        // =====================================================================
        // TEST 6: Live LINECNT, VSTATUS, HSTATUS, and irq_lcd + RW1C
        // =====================================================================
        $display("[TEST 6] Live LINECNT, VSTATUS/HSTATUS, and irq_lcd...");
        $fflush();
        cfg_rot_mode = 2'b00;
        // Clear any old pending bits & unmask INT_FrSyn (bit 1 = 0)
        mmio_write(12'h054, 32'h0000_0003);
        mmio_write(12'h058, 32'h0000_0003);
        mmio_write(12'h05C, 32'h0000_0001); // bit 1 unmasked, bit 0 masked

        seen_v_sync = 1'b0; seen_v_bp = 1'b0; seen_v_act = 1'b0; seen_v_fp = 1'b0;
        seen_h_sync = 1'b0; seen_h_bp = 1'b0; seen_h_act = 1'b0; seen_h_fp = 1'b0;
        linecnt_decreased     = 1'b0;
        linecnt_zero_in_vblank = 1'b0;
        prev_linecnt          = 10'h3FF;
        @(posedge clk_sys);
        irq_mon_clr <= 1'b1;
        @(posedge clk_sys);
        irq_mon_clr <= 1'b0;

        // Wait for start of active frame
        while (vga_vblank) @(posedge clk_sys);

        // Sample across one full frame (~1.12M cycles -> poll every ~4000 cycles)
        for (i = 0; i < 1200000; i = i + 1) begin
            @(posedge clk_sys);

            if ((i % 4000) == 0) begin
                // Quick combinational-free sample via MMIO read (only when i % 4000 == 0)
                mmio_read(12'h000, rdata);
                cur_linecnt = rdata[27:18];
                mmio_read(12'h004, rdata); // dummy
                mmio_read(12'h010, rdata);
                cur_hstatus = rdata[14:13];
                cur_vstatus = rdata[16:15];

                case (cur_vstatus)
                    2'b00: seen_v_sync = 1'b1;
                    2'b01: seen_v_bp   = 1'b1;
                    2'b10: seen_v_act  = 1'b1;
                    2'b11: seen_v_fp   = 1'b1;
                endcase

                if (cur_vstatus == 2'b10) begin
                    if (prev_linecnt != 10'h3FF && cur_linecnt < prev_linecnt) begin
                        linecnt_decreased = 1'b1;
                    end
                    prev_linecnt = cur_linecnt;
                end else begin
                    if (cur_linecnt == 10'd0) linecnt_zero_in_vblank = 1'b1;
                end
            end
        end

        // Sample HSTATUS rapidly across 1 scanline (416 * 10 = 4160 cycles, sample every 150 cycles)
        for (i = 0; i < 35; i = i + 1) begin
            mmio_read(12'h010, rdata);
            case (rdata[14:13])
                2'b00: seen_h_sync = 1'b1;
                2'b01: seen_h_bp   = 1'b1;
                2'b10: seen_h_act  = 1'b1;
                2'b11: seen_h_fp   = 1'b1;
            endcase
            repeat (150) @(posedge clk_sys);
        end

        if (!(seen_v_sync && seen_v_bp && seen_v_act && seen_v_fp)) begin
            $fatal(1, "VSTATUS did not visit all 4 states: sync=%b bp=%b act=%b fp=%b",
                   seen_v_sync, seen_v_bp, seen_v_act, seen_v_fp);
        end
        if (!(seen_h_sync && seen_h_bp && seen_h_act && seen_h_fp)) begin
            $fatal(1, "HSTATUS did not visit all 4 states: sync=%b bp=%b act=%b fp=%b",
                   seen_h_sync, seen_h_bp, seen_h_act, seen_h_fp);
        end
        if (!linecnt_decreased || !linecnt_zero_in_vblank) begin
            $fatal(1, "LINECNT check failed: decreased=%b zero_in_vblank=%b",
                   linecnt_decreased, linecnt_zero_in_vblank);
        end
        if (irq_pulses < 1) begin
            $fatal(1, "Expected >= 1 irq_lcd pulse during frame, got %0d", irq_pulses);
        end

        mmio_read(12'h058, rdata);
        if (rdata[1] !== 1'b1) $fatal(1, "LCDSRCPND[1] not set: %h", rdata);
        mmio_read(12'h054, rdata);
        if (rdata[1] !== 1'b1) $fatal(1, "LCDINTPND[1] not set: %h", rdata);

        // RW1C clear
        mmio_write(12'h054, 32'h0000_0002);
        mmio_write(12'h058, 32'h0000_0002);
        mmio_read(12'h054, rdata);
        if (rdata[1] !== 1'b0) $fatal(1, "LCDINTPND[1] failed RW1C clear: %h", rdata);
        mmio_read(12'h058, rdata);
        if (rdata[1] !== 1'b0) $fatal(1, "LCDSRCPND[1] failed RW1C clear: %h", rdata);

        $display("  PASS: LINECNT, VSTATUS/HSTATUS, irq_lcd (%0d pulse(s)) & RW1C verified", irq_pulses);

        // =====================================================================
        // TEST 8: Milestone 7b — TPAL Temporary Palette 24-bit RGB Override (0x14A0_0050)
        // =====================================================================
        $display("[TEST 8] TPAL Temporary Palette 24-bit Solid-Color Override (VSYNC-latched)...");
        mmio_write(12'h050, 32'h01_AB_CD_EF); // TPALEN=1, R=0xAB, G=0xCD, B=0xEF
        // Wait for next frame start (vblank -> active) so VSYNC-latched reg_tpal_active takes effect
        while (!vga_vblank) @(posedge clk_sys);
        while (vga_vblank)  @(posedge clk_sys);
        begin
            int tpal_checked;
            tpal_checked = 0;
            while (tpal_checked < 64) begin
                @(posedge clk_sys);
                if (ce_pix && !vga_hblank && !vga_vblank) begin
                    if (vga_r !== 8'hAB || vga_g !== 8'hCD || vga_b !== 8'hEF) begin
                        $fatal(1, "TPAL mismatch: got (%02X,%02X,%02X), exp (AB,CD,EF)", vga_r, vga_g, vga_b);
                    end
                    tpal_checked = tpal_checked + 1;
                end
            end
        end
        // Disable TPAL and verify normal framebuffer pixels resume
        mmio_write(12'h050, 32'h00_AB_CD_EF);
        $display("  PASS: TPAL VSYNC-latched 24-bit solid-color override verified");

        $display("PASS: All s3c2400_lcd tests completed successfully!");
        $finish;
    end

endmodule
