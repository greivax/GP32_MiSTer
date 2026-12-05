// tb_m7b_wdt_rtc.sv — Milestone 7b Self-Checking Testbench for Watchdog Timer & MiSTer BCD RTC
`timescale 1ns/1ps

module tb_m7b_wdt_rtc;

    logic clk_sys = 1'b0;
    always #6.25 clk_sys = ~clk_sys;

    logic        rst_sys = 1'b1;
    logic        ce_pclk = 1'b1;
    logic [64:0] rtc_in  = 65'd0;

    logic        mmio_sel   = 1'b0;
    logic        mmio_we    = 1'b0;
    logic [15:0] mmio_addr  = 16'd0;
    logic [3:0]  mmio_be    = 4'hF;
    logic [31:0] mmio_wdata = 32'd0;
    logic [31:0] mmio_rdata;

    logic irq_rtc_tick;
    logic irq_wdt;
    logic wdt_reset_req;

    // Fast RTC_TICK_DIV=4 for simulation (1 second = 4 * 128 = 512 clk_sys cycles!)
    s3c2400_misc_stubs #(
        .RTC_TICK_DIV (4)
    ) dut (
        .clk_sys       (clk_sys),
        .rst_sys       (rst_sys),
        .ce_pclk       (ce_pclk),
        .rtc_in        (rtc_in),
        .mmio_sel      (mmio_sel),
        .mmio_we       (mmio_we),
        .mmio_addr     (mmio_addr),
        .mmio_be       (mmio_be),
        .mmio_wdata    (mmio_wdata),
        .mmio_rdata    (mmio_rdata),
        .irq_rtc_tick  (irq_rtc_tick),
        .irq_wdt       (irq_wdt),
        .wdt_reset_req (wdt_reset_req)
    );

    int errors = 0;

    task automatic mmio_wr(input logic [15:0] addr, input logic [31:0] val);
        @(negedge clk_sys);
        mmio_sel   = 1'b1;
        mmio_we    = 1'b1;
        mmio_addr  = addr;
        mmio_be    = 4'hF;
        mmio_wdata = val;
        @(posedge clk_sys);
        @(negedge clk_sys);
        mmio_sel   = 1'b0;
        mmio_we    = 1'b0;
    endtask

    task automatic mmio_rd(input logic [15:0] addr, output logic [31:0] val);
        @(negedge clk_sys);
        mmio_sel  = 1'b1;
        mmio_we   = 1'b0;
        mmio_addr = addr;
        @(posedge clk_sys);
        @(negedge clk_sys);
        mmio_sel  = 1'b0;
        val       = mmio_rdata;
    endtask

    task automatic check32(input string lbl, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $display("FAIL [%s]: got 0x%08X, exp 0x%08X", lbl, got, exp);
            errors = errors + 1;
        end
    endtask

    function automatic logic [64:0] make_rtc(
        input logic       tog,
        input logic [7:0] wday, // 0=Sun..6=Sat
        input logic [7:0] yr,
        input logic [7:0] mon,
        input logic [7:0] date,
        input logic [7:0] hr,
        input logic [7:0] mn,
        input logic [7:0] sc
    );
        make_rtc = {tog, 8'h00, wday, yr, mon, date, hr, mn, sc};
    endfunction

    logic [31:0] r;
    int irq_cnt, rst_cnt, tick_cnt, c;

    initial begin
        repeat (5) @(posedge clk_sys);
        rst_sys = 1'b0;
        @(posedge clk_sys);

        // =====================================================================
        // TEST 1: Boot-Safe Unarmed Watchdog (does NOT reset Quick-Boot .fxe!)
        // =====================================================================
        $display("[TEST 1] Boot-Safe Unarmed Watchdog...");
        mmio_rd(16'h5000, r);
        check32("WDT Reset WTCON", r, 32'h0000_8021);
        mmio_wr(16'h5008, 32'h0000_0001); // Write WTCNT=1 without writing WTCON
        irq_cnt = 0; rst_cnt = 0;
        for (c = 0; c < 3000; c = c + 1) begin
            @(posedge clk_sys);
            if (irq_wdt)       irq_cnt = irq_cnt + 1;
            if (wdt_reset_req) rst_cnt = rst_cnt + 1;
        end
        if (irq_cnt != 0 || rst_cnt != 0) begin
            $display("FAIL [TEST 1]: Unarmed WDT fired unexpectedly (irq=%0d rst=%0d)!", irq_cnt, rst_cnt);
            errors = errors + 1;
        end
        $display("  [TEST 1] PASS");

        // =====================================================================
        // TEST 2: Armed Watchdog IRQ Mode & Auto-Reload
        // =====================================================================
        $display("[TEST 2] Armed Watchdog Countdown, IRQ #9 & Reload...");
        // Prescaler=1 (/2), ClockSel=00 (/16) -> 32 PCLKs per WTCNT tick
        // WTCNT=3, WTDAT=4, WDT_EN=1, INT_EN=1, RST_EN=0 -> WTCON = 0x0000_0124
        mmio_wr(16'h5004, 32'h0000_0004);
        mmio_wr(16'h5008, 32'h0000_0003);
        mmio_wr(16'h5000, 32'h0000_0124);
        irq_cnt = 0; rst_cnt = 0;
        for (c = 0; c < 250; c = c + 1) begin
            @(posedge clk_sys);
            if (irq_wdt)       irq_cnt = irq_cnt + 1;
            if (wdt_reset_req) rst_cnt = rst_cnt + 1;
        end
        // First underflow at 3*32=96 cycs, second at 96+4*32=224 cycs -> exactly 2 IRQs, 0 resets!
        if (irq_cnt != 2 || rst_cnt != 0) begin
            $display("FAIL [TEST 2]: Expected 2 WDT IRQs & 0 resets, got irq=%0d rst=%0d", irq_cnt, rst_cnt);
            errors = errors + 1;
        end
        // Disable WDT
        mmio_wr(16'h5000, 32'h0000_0000);
        $display("  [TEST 2] PASS");

        // =====================================================================
        // TEST 3: Armed Watchdog Hardware Soft-Reset Mode
        // =====================================================================
        $display("[TEST 3] Armed Watchdog Soft-Reset Pulse...");
        // Prescaler=0 (/1), ClockSel=00 (/16), WTCNT=2, WDT_EN=1, RST_EN=1 -> WTCON = 0x0000_0021
        mmio_wr(16'h5008, 32'h0000_0002);
        mmio_wr(16'h5000, 32'h0000_0021);
        rst_cnt = 0;
        for (c = 0; c < 60; c = c + 1) begin
            @(posedge clk_sys);
            if (wdt_reset_req) rst_cnt = rst_cnt + 1;
        end
        if (rst_cnt != 1) begin
            $display("FAIL [TEST 3]: Expected 1 wdt_reset_req pulse, got %0d", rst_cnt);
            errors = errors + 1;
        end
        mmio_wr(16'h5000, 32'h0000_0000);
        $display("  [TEST 3] PASS");

        // =====================================================================
        // TEST 4: MiSTer BCD RTC Sync, 1 Hz Tick, Leap Year & Year Rollover
        // =====================================================================
        $display("[TEST 4] MiSTer BCD RTC Sync, Leap Year (2024-02-29) & Year Rollover...");
        // 4a. Default fallback when rtc_in==0
        mmio_rd(16'h7088, r); check32("Default Year", r, 32'h26);
        mmio_rd(16'h7078, r); check32("Default Hour", r, 32'h12);

        // 4b. Sync to Leap Year 2024-02-28 23:59:59 Wed (wday=3 -> BCDDAY=4)
        rtc_in = make_rtc(1'b1, 8'd3, 8'h24, 8'h02, 8'h28, 8'h23, 8'h59, 8'h59);
        repeat (2) @(posedge clk_sys);
        mmio_rd(16'h7070, r); check32("Sync Sec",  r, 32'h59);
        mmio_rd(16'h7080, r); check32("Sync Day",  r, 32'h04); // Wed = 3 + 1
        mmio_rd(16'h7088, r); check32("Sync Year", r, 32'h24);

        // Wait 1 simulated second (RTC_TICK_DIV*128 = 512 cycles) -> 2024-02-29 00:00:00 Thu (5)
        repeat (515) @(posedge clk_sys);
        mmio_rd(16'h7070, r); check32("Leap Sec",  r, 32'h00);
        mmio_rd(16'h7074, r); check32("Leap Min",  r, 32'h00);
        mmio_rd(16'h7078, r); check32("Leap Hour", r, 32'h00);
        mmio_rd(16'h707C, r); check32("Leap Date", r, 32'h29);
        mmio_rd(16'h7080, r); check32("Leap Day",  r, 32'h05);
        mmio_rd(16'h7084, r); check32("Leap Mon",  r, 32'h02);

        // 4c. Sync to Non-Leap 2025-02-28 23:59:59 Fri (wday=5 -> BCDDAY=6) -> 2025-03-01 00:00:00 Sat (7)
        rtc_in = make_rtc(1'b0, 8'd5, 8'h25, 8'h02, 8'h28, 8'h23, 8'h59, 8'h59);
        repeat (515) @(posedge clk_sys);
        mmio_rd(16'h707C, r); check32("NonLeap Date", r, 32'h01);
        mmio_rd(16'h7084, r); check32("NonLeap Mon",  r, 32'h03);
        mmio_rd(16'h7080, r); check32("NonLeap Day",  r, 32'h07);

        // 4d. Year rollover 2026-12-31 23:59:59 Sat (wday=6 -> BCDDAY=7) -> 2027-01-01 00:00:00 Sun (1)
        rtc_in = make_rtc(1'b1, 8'd6, 8'h26, 8'h12, 8'h31, 8'h23, 8'h59, 8'h59);
        repeat (515) @(posedge clk_sys);
        mmio_rd(16'h707C, r); check32("NewYear Date", r, 32'h01);
        mmio_rd(16'h7084, r); check32("NewYear Mon",  r, 32'h01);
        mmio_rd(16'h7088, r); check32("NewYear Year", r, 32'h27);
        mmio_rd(16'h7080, r); check32("NewYear Day",  r, 32'h01); // Sun!

        // 4e. Software write gating via RTCCON[0] (RTCEN)
        mmio_wr(16'h7040, 32'h0000_0000); // RTCEN=0 -> write ignored!
        mmio_wr(16'h7088, 32'h0000_0099);
        mmio_rd(16'h7088, r); check32("RTC Write Gated", r, 32'h27);
        mmio_wr(16'h7040, 32'h0000_0001); // RTCEN=1 -> write accepted!
        mmio_wr(16'h7088, 32'h0000_0042);
        mmio_rd(16'h7088, r); check32("RTC Write Enabled", r, 32'h42);
        mmio_wr(16'h7040, 32'h0000_0000);

        // 4f. 128 Hz TICINT IRQ #8 check (TICNT = 0x81 -> every 2 base ticks = 8 cycles)
        mmio_wr(16'h7044, 32'h0000_0081);
        tick_cnt = 0;
        for (c = 0; c < 40; c = c + 1) begin
            @(posedge clk_sys);
            if (irq_rtc_tick) tick_cnt = tick_cnt + 1;
        end
        if (tick_cnt < 4) begin
            $display("FAIL [TEST 4]: Expected >=4 irq_rtc_tick pulses, got %0d", tick_cnt);
            errors = errors + 1;
        end
        $display("  [TEST 4] PASS (irq_rtc_tick=%0d)", tick_cnt);

        if (errors == 0) begin
            $display("PASS: All Milestone 7b tb_m7b_wdt_rtc checks passed (0 errors)!");
            $finish;
        end else begin
            $display("FAIL: tb_m7b_wdt_rtc finished with %0d error(s)!", errors);
            $fatal(1, "tb_m7b_wdt_rtc failed");
        end
    end

endmodule
