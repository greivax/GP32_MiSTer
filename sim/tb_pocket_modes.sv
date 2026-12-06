// sim/tb_pocket_modes.sv — Self-Checking Testbench for Analogue Pocket Shared RTL Options
// Verifies:
//   1. s3c2400_lcd #(.NO_ROT_FB(1'b1)) streaming 2-line ping-pong 240x320 mode:
//      - 16bpp RGB555+I full 240x320 frame (76,800 pixels) with realistic multi-cycle SDRAM latency
//      - 16bpp RGB565 + virtual screen panning (PAGEWIDTH=240, OFFSIZE=16 -> 512B stride)
//      - 8bpp Palette mode (BPPMODE=1011, BSWP=1, FRM565=1) full 240x320 frame
//      - VSYNC-latched TPAL override, LINECNT decrement, and irq_lcd VSync pulse
//   2. gp32_clkgen #(.CLK_SYS_66M(1'b1)) @ 66.6667 MHz:
//      - Exact /10 ce_pix (6.6667 MHz)
//      - Accurate NCO rates for Reset 12 MHz, 40 MHz, 66 MHz, and 132 MHz (1:2:4)
`timescale 1ns/1ps

module tb_pocket_modes;

    logic clk_sys = 1'b0;
    always #7.5 clk_sys = ~clk_sys; // 66.6667 MHz

    // =========================================================================
    // DUT 1: gp32_clkgen (CLK_SYS_66M = 1)
    // =========================================================================
    logic        clk_rst_in;
    logic        clk_rst_sys, clk_rst_cpu;
    logic        ce_cpu, ce_hclk, ce_pclk, ce_pix;
    logic        clk_sel, clk_we;
    logic [4:0]  clk_addr;
    logic [31:0] clk_wdata, clk_rdata;

    gp32_clkgen #(
        .CLK_SYS_66M (1'b1)
    ) u_clkgen (
        .clk_sys         (clk_sys),
        .rst_in          (clk_rst_in),
        .sdram_init_done (1'b1),
        .ioctl_download  (1'b0),
        .rst_sys         (clk_rst_sys),
        .rst_cpu         (clk_rst_cpu),
        .ce_cpu          (ce_cpu),
        .ce_hclk         (ce_hclk),
        .ce_pclk         (ce_pclk),
        .ce_pix          (ce_pix),
        .mmio_sel        (clk_sel),
        .mmio_we         (clk_we),
        .mmio_addr       (clk_addr),
        .mmio_be         (4'b1111),
        .mmio_wdata      (clk_wdata),
        .mmio_rdata      (clk_rdata)
    );

    // =========================================================================
    // DUT 2: s3c2400_lcd (NO_ROT_FB = 1)
    // =========================================================================
    logic        lcd_rst;
    logic        lcd_sel, lcd_we;
    logic [11:0] lcd_addr;
    logic [31:0] lcd_wdata, lcd_rdata;
    logic        dma_req, dma_ready;
    logic [31:0] dma_addr, dma_rdata;
    logic        irq_lcd;
    logic [7:0]  vga_r, vga_g, vga_b;
    logic        vga_hs, vga_vs, vga_hblank, vga_vblank;

    s3c2400_lcd #(
        .NO_ROT_FB (1'b1)
    ) u_lcd (
        .clk_sys      (clk_sys),
        .rst_sys      (lcd_rst),
        .ce_pix       (ce_pix),
        .cfg_rot_mode (2'b00), // Must be ignored when NO_ROT_FB=1 (forced portrait 240x320)
        .mmio_sel     (lcd_sel),
        .mmio_we      (lcd_we),
        .mmio_addr    (lcd_addr),
        .mmio_be      (4'b1111),
        .mmio_wdata   (lcd_wdata),
        .mmio_rdata   (lcd_rdata),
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

    // Realistic SDRAM behavioral slave: 4-word line cache with 14-cycle miss latency, 1-cycle hit
    logic [31:0] sdram_mem [0:65535];
    logic [31:4] cache_tag;
    logic        cache_valid;
    logic [3:0]  lat_cnt;

    always_ff @(posedge clk_sys) begin
        if (lcd_rst) begin
            dma_ready   <= 1'b0;
            dma_rdata   <= 32'd0;
            cache_valid <= 1'b0;
            cache_tag   <= 28'd0;
            lat_cnt     <= 4'd0;
        end else begin
            dma_ready <= 1'b0;
            if (dma_req && !dma_ready) begin
                if (cache_valid && (dma_addr[31:4] == cache_tag)) begin
                    dma_ready <= 1'b1;
                    dma_rdata <= sdram_mem[dma_addr[17:2]];
                end else if (lat_cnt == 4'd13) begin
                    lat_cnt     <= 4'd0;
                    cache_valid <= 1'b1;
                    cache_tag   <= dma_addr[31:4];
                    dma_ready   <= 1'b1;
                    dma_rdata   <= sdram_mem[dma_addr[17:2]];
                end else begin
                    lat_cnt <= lat_cnt + 4'd1;
                end
            end else begin
                lat_cnt <= 4'd0;
            end
        end
    end

    logic [23:0] cap_rgb [0:76799];
    logic [15:0] pal_shadow [0:255];

    task automatic clk_write(input logic [4:0] addr, input logic [31:0] data);
        begin
            @(posedge clk_sys);
            clk_sel   <= 1'b1;
            clk_we    <= 1'b1;
            clk_addr  <= addr;
            clk_wdata <= data;
            @(posedge clk_sys);
            clk_sel   <= 1'b0;
            clk_we    <= 1'b0;
            repeat (35) @(posedge clk_sys); // Wait for 28-cycle divider
        end
    endtask

    task automatic lcd_write(input logic [11:0] addr, input logic [31:0] data);
        begin
            @(posedge clk_sys);
            lcd_sel   <= 1'b1;
            lcd_we    <= 1'b1;
            lcd_addr  <= addr;
            lcd_wdata <= data;
            @(posedge clk_sys);
            lcd_sel   <= 1'b0;
            lcd_we    <= 1'b0;
            @(posedge clk_sys);
        end
    endtask

    task automatic lcd_read(input logic [11:0] addr, output logic [31:0] data);
        begin
            @(posedge clk_sys);
            lcd_sel  <= 1'b1;
            lcd_we   <= 1'b0;
            lcd_addr <= addr;
            @(posedge clk_sys);
            lcd_sel  <= 1'b0;
            @(posedge clk_sys);
            data = lcd_rdata;
        end
    endtask

    function automatic logic [23:0] expand_rgb555i(input logic [15:0] px);
        begin
            expand_rgb555i = {{px[15:11], px[0], px[15:14]},
                              {px[10:6],  px[0], px[10:9]},
                              {px[5:1],   px[0], px[5:4]}};
        end
    endfunction

    function automatic logic [23:0] expand_rgb565(input logic [15:0] px);
        begin
            expand_rgb565 = {{px[15:11], px[15:13]},
                             {px[10:5],  px[10:9]},
                             {px[4:0],   px[4:2]}};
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

    task automatic capture_portrait_frame(input int settle_vsyncs);
        int vs_seen, cap_cnt;
        logic prev_vs, in_frame;
        begin
            vs_seen = 0;
            prev_vs = vga_vs;
            while (vs_seen < settle_vsyncs) begin
                @(posedge clk_sys);
                if (vga_vs && !prev_vs) vs_seen = vs_seen + 1;
                prev_vs = vga_vs;
            end
            while (vga_vblank) @(posedge clk_sys);

            cap_cnt  = 0;
            in_frame = 1'b1;
            while (in_frame) begin
                @(posedge clk_sys);
                if (ce_pix) begin
                    if (vga_vblank) begin
                        in_frame = 1'b0;
                    end else if (!vga_hblank) begin
                        if (cap_cnt < 76800) cap_rgb[cap_cnt] = {vga_r, vga_g, vga_b};
                        cap_cnt = cap_cnt + 1;
                    end
                end
            end
            if (cap_cnt !== 76800) begin
                $fatal(1, "FAIL: Captured %0d pixels, expected 76800 (240x320)", cap_cnt);
            end
        end
    endtask

    task automatic measure_clocks(input int cycles, output int n_cpu, output int n_hclk, output int n_pclk, output int n_pix);
        int k;
        begin
            n_cpu = 0; n_hclk = 0; n_pclk = 0; n_pix = 0;
            for (k = 0; k < cycles; k = k + 1) begin
                @(posedge clk_sys);
                if (ce_cpu)  n_cpu  = n_cpu  + 1;
                if (ce_hclk) n_hclk = n_hclk + 1;
                if (ce_pclk) n_pclk = n_pclk + 1;
                if (ce_pix)  n_pix  = n_pix  + 1;
            end
        end
    endtask

    int n_cpu, n_hclk, n_pclk, n_pix;
    int i, ln, col, x, y, irq_cnt;
    logic [15:0] exp_px16;
    logic [23:0] exp_rgb, got_rgb;
    logic [31:0] rdata;
    logic [9:0]  lc_a, lc_b;

    always_ff @(posedge clk_sys) begin
        if (lcd_rst) irq_cnt <= 0;
        else if (irq_lcd) irq_cnt <= irq_cnt + 1;
    end

    initial begin
        clk_rst_in = 1'b1;
        lcd_rst    = 1'b1;
        clk_sel    = 1'b0; clk_we = 1'b0; clk_addr = 5'd0; clk_wdata = 32'd0;
        lcd_sel    = 1'b0; lcd_we = 1'b0; lcd_addr = 12'd0; lcd_wdata = 32'd0;

        for (i = 0; i < 65536; i = i + 1) sdram_mem[i] = 32'd0;
        for (i = 0; i < 256; i = i + 1)   pal_shadow[i] = 16'd0;

        repeat (10) @(posedge clk_sys);
        clk_rst_in <= 1'b0;
        lcd_rst    <= 1'b0;
        repeat (40) @(posedge clk_sys);

        // =====================================================================
        // PART 1: gp32_clkgen (CLK_SYS_66M = 1) Verification
        // =====================================================================
        $display("[CLK 1] Reset 12 MHz & /10 ce_pix @ 66.6667 MHz...");
        measure_clocks(10000, n_cpu, n_hclk, n_pclk, n_pix);
        if (n_pix !== 1000) $fatal(1, "FAIL: ce_pix=%0d expected 1000 (/10)", n_pix);
        if (n_cpu < 1795 || n_cpu > 1805) $fatal(1, "FAIL: 12MHz n_cpu=%0d expected ~1800", n_cpu);
        $display("  PASS: ce_pix=%0d/10000 (6.667 MHz), reset FCLK=%0d/10000 (~12.00 MHz)", n_pix, n_cpu);

        $display("[CLK 2] 40 MHz 1:1:2 (M=0x48, P=1, S=3, CLKDIVN=1)...");
        clk_write(5'h04, 32'h0004_8013); // M=72(+8=80), P=1(+2=3), S=3(/8) => 40.00 MHz
        clk_write(5'h14, 32'h0000_0001); // 1:1:2
        measure_clocks(10000, n_cpu, n_hclk, n_pclk, n_pix);
        if (n_cpu < 5995 || n_cpu > 6005) $fatal(1, "FAIL: 40MHz n_cpu=%0d expected ~6000", n_cpu);
        if (n_pclk < 2995 || n_pclk > 3005) $fatal(1, "FAIL: 20MHz n_pclk=%0d expected ~3000", n_pclk);
        $display("  PASS: 40 MHz FCLK=%0d, HCLK=%0d, PCLK=%0d", n_cpu, n_hclk, n_pclk);

        $display("[CLK 3] 66 MHz 1:1:2 (M=0x3A, P=1, S=2, CLKDIVN=1)...");
        clk_write(5'h04, 32'h0003_A012); // M=58(+8=66), P=1(+2=3), S=2(/4) => 66.00 MHz
        measure_clocks(10000, n_cpu, n_hclk, n_pclk, n_pix);
        if (n_cpu < 9895 || n_cpu > 9905) $fatal(1, "FAIL: 66MHz n_cpu=%0d expected ~9900", n_cpu);
        if (n_pclk < 4945 || n_pclk > 4955) $fatal(1, "FAIL: 33MHz n_pclk=%0d expected ~4950", n_pclk);
        $display("  PASS: 66 MHz FCLK=%0d, HCLK=%0d, PCLK=%0d", n_cpu, n_hclk, n_pclk);

        $display("[CLK 4] 132 MHz 1:2:4 (M=0x3A, P=1, S=1, CLKDIVN=3)...");
        clk_write(5'h04, 32'h0003_A011); // 132 MHz clamped to 66.67 MHz FCLK, 66 MHz HCLK, 33 MHz PCLK
        clk_write(5'h14, 32'h0000_0003); // 1:2:4
        measure_clocks(10000, n_cpu, n_hclk, n_pclk, n_pix);
        if (n_cpu !== 10000) $fatal(1, "FAIL: 132MHz clamped n_cpu=%0d expected 10000", n_cpu);
        if (n_hclk < 9895 || n_hclk > 9905) $fatal(1, "FAIL: 66MHz n_hclk=%0d expected ~9900", n_hclk);
        if (n_pclk < 4945 || n_pclk > 4955) $fatal(1, "FAIL: 33MHz n_pclk=%0d expected ~4950", n_pclk);
        $display("  PASS: 132 MHz FCLK=%0d (clamped 66.67M), HCLK=%0d (66M), PCLK=%0d (33M)", n_cpu, n_hclk, n_pclk);

        // =====================================================================
        // PART 2: s3c2400_lcd (NO_ROT_FB = 1) Streaming Portrait 240x320 Tests
        // =====================================================================
        $display("[LCD 1] NO_ROT_FB=1 16bpp RGB555+I 240x320 (realistic 14-cycle SDRAM bursts)...");
        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 2) begin
                sdram_mem[(ln * 240 + col) >> 1] = {pat_px16(ln, col + 1), pat_px16(ln, col)};
            end
        end

        lcd_write(12'h004, {8'd0, 10'd319, 14'd0}); // LINEVAL=319
        lcd_write(12'h008, {13'd0, 11'd239, 8'd0}); // HOZVAL=239
        lcd_write(12'h010, 32'h0000_0001);          // FRM565=0, HWSWP=1
        lcd_write(12'h014, 32'h0600_0000);          // 0x0C00_0000
        lcd_write(12'h01C, 32'd240);                // PAGEWIDTH=240, OFFSIZE=0
        lcd_write(12'h05C, 32'h0000_0001);          // Unmask VSync IRQ (bit 1 = 0)
        lcd_write(12'h000, {27'd0, 4'b1100, 1'b1}); // BPPMODE=16bpp, ENVID=1

        capture_portrait_frame(1);

        for (y = 0; y < 320; y = y + 1) begin
            for (x = 0; x < 240; x = x + 1) begin
                exp_px16 = pat_px16(y, x);
                exp_rgb  = expand_rgb555i(exp_px16);
                got_rgb  = cap_rgb[y * 240 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "FAIL LCD 1 mismatch at (%0d,%0d): got %h exp %h", x, y, got_rgb, exp_rgb);
                end
            end
        end
        if (irq_cnt < 1) $fatal(1, "FAIL: irq_lcd did not fire during frame!");
        $display("  PASS: All 240x320 pixels verified (16bpp RGB555+I, irq_cnt=%0d)", irq_cnt);

        $display("[LCD 2] NO_ROT_FB=1 16bpp RGB565 + Virtual Panning (OFFSIZE=16, 512B stride)...");
        lcd_write(12'h000, 32'd0); // ENVID=0
        for (i = 0; i < 65536; i = i + 1) sdram_mem[i] = 32'hDEAD_BEEF;
        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 2) begin
                sdram_mem[(32'h2000 >> 2) + ln * 128 + (col >> 1)] = {~pat_px16(ln, col + 1), ~pat_px16(ln, col)};
            end
        end
        lcd_write(12'h010, 32'h0000_0801);            // FRM565=1, HWSWP=1
        lcd_write(12'h014, 32'h0600_1000);            // 0x0C00_2000
        lcd_write(12'h01C, {10'd0, 11'd16, 11'd240}); // OFFSIZE=16, PAGEWIDTH=240
        lcd_write(12'h000, {27'd0, 4'b1100, 1'b1});   // 16bpp, ENVID=1

        capture_portrait_frame(1);

        for (y = 0; y < 320; y = y + 1) begin
            for (x = 0; x < 240; x = x + 1) begin
                exp_px16 = ~pat_px16(y, x);
                exp_rgb  = expand_rgb565(exp_px16);
                got_rgb  = cap_rgb[y * 240 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "FAIL LCD 2 mismatch at (%0d,%0d): got %h exp %h", x, y, got_rgb, exp_rgb);
                end
            end
        end
        $display("  PASS: All 240x320 pixels verified (16bpp RGB565 + panning)");

        $display("[LCD 3] NO_ROT_FB=1 8bpp Palette Mode (BPPMODE=1011, BSWP=1, FRM565=1)...");
        lcd_write(12'h000, 32'd0);
        for (i = 0; i < 256; i = i + 1) begin
            pal_shadow[i] = {i[4:0], ~i[5:0], i[7:3]};
            lcd_write(12'h400 + (i << 2), {16'd0, pal_shadow[i]});
        end
        for (ln = 0; ln < 320; ln = ln + 1) begin
            for (col = 0; col < 240; col = col + 4) begin
                sdram_mem[(ln * 240 + col) >> 2] = {
                    8'((ln + col + 3) & 8'hFF),
                    8'((ln + col + 2) & 8'hFF),
                    8'((ln + col + 1) & 8'hFF),
                    8'((ln + col + 0) & 8'hFF)
                };
            end
        end
        lcd_write(12'h010, 32'h0000_0802);          // FRM565=1, BSWP=1
        lcd_write(12'h014, 32'h0600_0000);
        lcd_write(12'h01C, 32'd0);                  // PAGEWIDTH=0 fallback
        lcd_write(12'h000, {27'd0, 4'b1011, 1'b1}); // 8bpp, ENVID=1

        capture_portrait_frame(1);

        for (y = 0; y < 320; y = y + 1) begin
            for (x = 0; x < 240; x = x + 1) begin
                exp_px16 = pal_shadow[(y + x) & 8'hFF];
                exp_rgb  = expand_rgb565(exp_px16);
                got_rgb  = cap_rgb[y * 240 + x];
                if (got_rgb !== exp_rgb) begin
                    $fatal(1, "FAIL LCD 3 mismatch at (%0d,%0d): got %h exp %h", x, y, got_rgb, exp_rgb);
                end
            end
        end
        $display("  PASS: All 240x320 pixels verified (8bpp Palette)");

        $display("[LCD 4] NO_ROT_FB=1 VSYNC-latched TPAL & Live LINECNT...");
        lcd_write(12'h050, 32'h0112_3456); // Enable TPAL solid RGB #123456
        capture_portrait_frame(1);
        if (cap_rgb[0] !== 24'h123456 || cap_rgb[76799] !== 24'h123456) begin
            $fatal(1, "FAIL LCD 4 TPAL mismatch: p0=%h plast=%h", cap_rgb[0], cap_rgb[76799]);
        end
        // Verify LINECNT decreases during active display
        while (vga_vblank) @(posedge clk_sys);
        repeat (5000) @(posedge clk_sys);
        lcd_read(12'h000, rdata); lc_a = rdata[27:18];
        repeat (32000) @(posedge clk_sys); // ~10 portrait lines
        lcd_read(12'h000, rdata); lc_b = rdata[27:18];
        if (!(lc_a > lc_b && lc_b > 10'd0)) begin
            $fatal(1, "FAIL LCD 4 LINECNT did not decrement: lc_a=%0d lc_b=%0d", lc_a, lc_b);
        end
        $display("  PASS: TPAL=#123456, LINECNT decremented %0d -> %0d", lc_a, lc_b);

        $display("=== ALL POCKET MODE TESTS PASSED ===");
        $finish;
    end

endmodule
