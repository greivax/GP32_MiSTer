// tb_bus_sdram.sv — Self-Checking Testbench for Milestone 1
// Covers: gp32_clkgen, sdram, gp32_boot_stub_rom, s3c2400_misc_stubs,
//         gp32_ioctl_loader, and s3c2400_bus.
`timescale 1ns/1ps

module tb_bus_sdram;

    // -------------------------------------------------------------------------
    // Clock (100.00 MHz -> 10.0 ns period) & Reset
    // -------------------------------------------------------------------------
    logic clk_sys = 1'b0;
    always #5.0 clk_sys = ~clk_sys;

    logic rst_in;
    logic cfg_ram_32mb;

    // -------------------------------------------------------------------------
    // DUT Wires
    // -------------------------------------------------------------------------
    logic        rst_sys;
    logic        rst_cpu;
    logic        ce_cpu, ce_hclk, ce_pclk, ce_pix;

    logic        sdram_init_done;
    logic        sdram_req, sdram_we, sdram_rvalid, sdram_ready;
    logic [1:0]  sdram_rword_idx;
    logic [25:0] sdram_addr;
    logic [3:0]  sdram_be;
    logic [31:0] sdram_wdata, sdram_rdata;

    logic [12:0] sdram_a;
    logic [1:0]  sdram_ba;
    wire  [15:0] sdram_dq;
    logic        sdram_dqml, sdram_dqmh;
    logic        sdram_nwe, sdram_ncas, sdram_nras, sdram_ncs, sdram_cke;

    // hps_io ioctl signals
    logic        ioctl_download;
    logic [7:0]  ioctl_index;
    logic        ioctl_wr;
    logic [24:0] ioctl_addr;
    logic [15:0] ioctl_dout;
    logic        ioctl_wait;

    logic        dl_req, dl_is_bios, dl_ready;
    logic [24:0] dl_addr;
    logic [15:0] dl_wdata;
    logic        bios_loaded, gxb_loaded, dl_active;

    // Bus Masters 1..3
    logic        lcd_req, lcd_ready;
    logic [31:0] lcd_addr, lcd_rdata;

    logic        dma_req, dma_we, dma_ready;
    logic [1:0]  dma_size;
    logic [31:0] dma_addr, dma_wdata, dma_rdata;

    logic        cpu_req, cpu_we, cpu_ready;
    logic [1:0]  cpu_size;
    logic [31:0] cpu_addr, cpu_wdata, cpu_rdata;

    // MMIO
    logic [15:0] mmio_addr;
    logic        mmio_we;
    logic [3:0]  mmio_be;
    logic [31:0] mmio_wdata;
    logic        sel_clkgen, sel_intc, sel_timers, sel_dma;
    logic        sel_lcd, sel_iis, sel_gpio, sel_misc;
    logic [31:0] rdata_clkgen, rdata_misc;

    // SmartMedia port stub
    logic        smc_req, smc_we;
    logic [7:0]  smc_wdata;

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

    gp32_ioctl_loader u_loader (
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
        .bios_loaded      (bios_loaded),
        .gxb_loaded       (gxb_loaded),
        .dl_active        (dl_active),
        .dbg_bios_bytes   (),
        .dbg_bios_word0   (),
        .dbg_gxb_bytes    (),
        .dbg_gxb_word0    (),
        .dbg_fxe_detected (),
        .dbg_fxe_keylen   (),
        .dbg_fxe_err      ()
    );

    s3c2400_bus u_bus (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .cfg_ram_32mb (cfg_ram_32mb),
        .bios_loaded  (bios_loaded),
        .cache_flush  (1'b0),
        .dl_req       (dl_req),
        .dl_is_bios   (dl_is_bios),
        .dl_addr      (dl_addr),
        .dl_wdata     (dl_wdata),
        .dl_ready     (dl_ready),
        .lcd_req      (lcd_req),
        .lcd_addr     (lcd_addr),
        .lcd_rdata    (lcd_rdata),
        .lcd_ready    (lcd_ready),
        .dma_req      (dma_req),
        .dma_we       (dma_we),
        .dma_size     (dma_size),
        .dma_addr     (dma_addr),
        .dma_wdata    (dma_wdata),
        .dma_rdata    (dma_rdata),
        .dma_ready    (dma_ready),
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
        .sel_clkgen   (sel_clkgen),   .rdata_clkgen (rdata_clkgen),
        .sel_intc     (sel_intc),     .rdata_intc   (32'h0),
        .sel_timers   (sel_timers),   .rdata_timers (32'h0),
        .sel_dma      (sel_dma),      .rdata_dma    (32'h0),
        .sel_lcd      (sel_lcd),      .rdata_lcd    (32'h0),
        .sel_iis      (sel_iis),      .rdata_iis    (32'h0),
        .sel_gpio     (sel_gpio),     .rdata_gpio   (32'h0),
        .sel_misc     (sel_misc),     .rdata_misc   (rdata_misc),
        .smc_req      (smc_req),
        .smc_we       (smc_we),
        .smc_wdata    (smc_wdata),
        .smc_rdata    (8'hA5),
        .smc_ready    (smc_req),
        .smc_busy     (1'b0),
        .sdram_req    (sdram_req),
        .sdram_we     (sdram_we),
        .sdram_addr   (sdram_addr),
        .sdram_be     (sdram_be),
        .sdram_wdata       (sdram_wdata),
        .sdram_rdata       (sdram_rdata),
        .sdram_rvalid      (sdram_rvalid),
        .sdram_rword_idx   (sdram_rword_idx),
        .sdram_ready       (sdram_ready),
        .dbg_unmapped_acc  (),
        .dbg_unmapped_we   (),
        .dbg_unmapped_addr ()
    );

    // -------------------------------------------------------------------------
    // Test Error Counter
    // -------------------------------------------------------------------------
    int fail_cnt = 0;

    // -------------------------------------------------------------------------
    // Behavioral 64 MB 16-bit SDRAM Device Model (CL=3, BL=8 Read, Single Write)
    // Enforces MiSTer hardware byte masks on A[12:11] == {DQMH, DQML} on EVERY write beat!
    // -------------------------------------------------------------------------
    logic [15:0] sdram_mem [0:33554431]; // 32M x 16-bit = 64 MB
    logic [3:0]  bank_active;
    logic [12:0] active_row [0:3];
    logic [2:0]  mode_cl;
    logic [2:0]  mode_bl;
    logic        rd_pipe_v [0:2];
    logic [15:0] rd_pipe_d [0:2];
    logic [2:0]  rd_burst_rem;
    logic [24:0] rd_burst_addr;

    assign sdram_dq = rd_pipe_v[2] ? rd_pipe_d[2] : 16'hZZZZ;

    always @(posedge clk_sys) begin
        if (rst_sys) begin
            bank_active   <= 4'b0000;
            mode_cl       <= 3'd3;
            mode_bl       <= 3'd3;
            rd_pipe_v[0]  <= 1'b0;
            rd_pipe_v[1]  <= 1'b0;
            rd_pipe_v[2]  <= 1'b0;
            rd_pipe_d[0]  <= 16'd0;
            rd_pipe_d[1]  <= 16'd0;
            rd_pipe_d[2]  <= 16'd0;
            rd_burst_rem  <= 3'd0;
            rd_burst_addr <= 25'd0;
        end else if (sdram_cke) begin
            // Shift read CL=3 pipeline
            rd_pipe_v[2] <= rd_pipe_v[1];
            rd_pipe_d[2] <= rd_pipe_d[1];
            rd_pipe_v[1] <= rd_pipe_v[0];
            rd_pipe_d[1] <= rd_pipe_d[0];
            rd_pipe_v[0] <= 1'b0;

            // Beats 1..7 of BL=8 sequential Read
            if (rd_burst_rem != 3'd0) begin
                rd_burst_rem  <= rd_burst_rem - 3'd1;
                rd_burst_addr <= rd_burst_addr + 25'd1;
                rd_pipe_v[0]  <= 1'b1;
                rd_pipe_d[0]  <= sdram_mem[rd_burst_addr];
            end

            case ({sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe})
                4'b0000: begin // LOAD MODE REGISTER
                    mode_cl <= sdram_a[6:4];
                    mode_bl <= sdram_a[2:0];
                    if ((sdram_a[9] !== 1'b1) || (sdram_a[6:4] !== 3'd3) || (sdram_a[2:0] !== 3'd3)) begin
                        $display("FAIL [SDRAM LMR unexpected WB=%0b CL=%0d BL=%0d]", sdram_a[9], sdram_a[6:4], sdram_a[2:0]);
                        fail_cnt++;
                    end
                end
                4'b0010: begin // PRECHARGE
                    if (sdram_a[10]) bank_active <= 4'b0000;
                    else             bank_active[sdram_ba] <= 1'b0;
                end
                4'b0011: begin // ACTIVE
                    bank_active[sdram_ba] <= 1'b1;
                    active_row[sdram_ba]  <= sdram_a;
                end
                4'b0100: begin // Single-Location WRITE (WriteBurst=1)
                    logic [24:0] waddr;
                    if (!bank_active[sdram_ba]) begin
                        $display("FAIL [SDRAM WRITE to inactive bank %0d]", sdram_ba);
                        fail_cnt++;
                    end
                    if ((sdram_a[11] !== sdram_dqml) || (sdram_a[12] !== sdram_dqmh)) begin
                        $display("FAIL [SDRAM WRITE MiSTer DQM/A[12:11] mismatch: A[12:11]=%b DQM=%b]",
                                 sdram_a[12:11], {sdram_dqmh, sdram_dqml});
                        fail_cnt++;
                    end
                    waddr = {sdram_a[9], sdram_ba, active_row[sdram_ba], sdram_a[8:0]};
                    if (!sdram_a[11]) sdram_mem[waddr][7:0]  <= sdram_dq[7:0];
                    if (!sdram_a[12]) sdram_mem[waddr][15:8] <= sdram_dq[15:8];
                    if (sdram_a[10]) bank_active[sdram_ba] <= 1'b0;
                end
                4'b0101: begin // READ (Beat 0 of BL=8 sequential)
                    logic [24:0] raddr;
                    if (!bank_active[sdram_ba]) begin
                        $display("FAIL [SDRAM READ from inactive bank %0d]", sdram_ba);
                        fail_cnt++;
                    end
                    if ((sdram_a[12:11] !== 2'b00) || ({sdram_dqmh, sdram_dqml} !== 2'b00)) begin
                        $display("FAIL [SDRAM READ DQM not cleared: A[12:11]=%b DQM=%b]",
                                 sdram_a[12:11], {sdram_dqmh, sdram_dqml});
                        fail_cnt++;
                    end
                    raddr = {sdram_a[9], sdram_ba, active_row[sdram_ba], sdram_a[8:0]};
                    rd_pipe_v[0]  <= 1'b1;
                    rd_pipe_d[0]  <= sdram_mem[raddr];
                    rd_burst_rem  <= 3'd7;
                    rd_burst_addr <= raddr + 25'd1;
                    if (sdram_a[10]) bank_active[sdram_ba] <= 1'b0;
                end
                default: ; // NOP / AUTO REFRESH
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Test Helpers & Assertions
    // -------------------------------------------------------------------------

    task automatic check_eq32(input string msg, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $display("FAIL [%s]: got=0x%08h exp=0x%08h @ %0t", msg, got, exp, $time);
            fail_cnt++;
        end
    endtask

    task automatic cpu_write(input logic [1:0] sz, input logic [31:0] addr, input logic [31:0] data);
        int t;
        @(negedge clk_sys);
        cpu_req   <= 1'b1;
        cpu_we    <= 1'b1;
        cpu_size  <= sz;
        cpu_addr  <= addr;
        cpu_wdata <= data;
        t = 0;
        @(posedge clk_sys);
        while (!cpu_ready && t < 5000) begin
            @(posedge clk_sys);
            t++;
        end
        if (!cpu_ready) begin
            $display("FAIL [cpu_write timeout] addr=0x%08h", addr);
            fail_cnt++;
        end
        @(negedge clk_sys);
        cpu_req <= 1'b0;
        cpu_we  <= 1'b0;
    endtask

    task automatic cpu_read(input logic [1:0] sz, input logic [31:0] addr, output logic [31:0] data);
        int t;
        @(negedge clk_sys);
        cpu_req  <= 1'b1;
        cpu_we   <= 1'b0;
        cpu_size <= sz;
        cpu_addr <= addr;
        t = 0;
        @(posedge clk_sys);
        while (!cpu_ready && t < 5000) begin
            @(posedge clk_sys);
            t++;
        end
        if (!cpu_ready) begin
            $display("FAIL [cpu_read timeout] addr=0x%08h", addr);
            fail_cnt++;
            data = 32'hXXXX_XXXX;
        end else begin
            data = cpu_rdata;
        end
        @(negedge clk_sys);
        cpu_req <= 1'b0;
    endtask

    task automatic dma_read(input logic [1:0] sz, input logic [31:0] addr, output logic [31:0] data);
        int t;
        @(negedge clk_sys);
        dma_req  <= 1'b1;
        dma_we   <= 1'b0;
        dma_size <= sz;
        dma_addr <= addr;
        t = 0;
        @(posedge clk_sys);
        while (!dma_ready && t < 5000) begin
            @(posedge clk_sys);
            t++;
        end
        if (!dma_ready) begin
            $display("FAIL [dma_read timeout] addr=0x%08h", addr);
            fail_cnt++;
            data = 32'hXXXX_XXXX;
        end else begin
            data = dma_rdata;
        end
        @(negedge clk_sys);
        dma_req <= 1'b0;
    endtask

    task automatic lcd_read(input logic [31:0] addr, output logic [31:0] data);
        int t;
        @(negedge clk_sys);
        lcd_req  <= 1'b1;
        lcd_addr <= addr;
        t = 0;
        @(posedge clk_sys);
        while (!lcd_ready && t < 5000) begin
            @(posedge clk_sys);
            t++;
        end
        if (!lcd_ready) begin
            $display("FAIL [lcd_read timeout] addr=0x%08h", addr);
            fail_cnt++;
            data = 32'hXXXX_XXXX;
        end else begin
            data = lcd_rdata;
        end
        @(negedge clk_sys);
        lcd_req <= 1'b0;
    endtask

    task automatic ioctl_send_hw(input logic [24:0] addr, input logic [15:0] hw);
        int t;
        t = 0;
        while (ioctl_wait && t < 200) begin
            @(posedge clk_sys);
            t++;
        end
        @(negedge clk_sys);
        ioctl_wr   <= 1'b1;
        ioctl_addr <= addr;
        ioctl_dout <= hw;
        @(posedge clk_sys);
        @(negedge clk_sys);
        ioctl_wr   <= 1'b0;
        t = 0;
        while (ioctl_wait && t < 200) begin
            @(posedge clk_sys);
            t++;
        end
        if (ioctl_wait) begin
            $display("FAIL [ioctl_wait timeout] addr=0x%08h", addr);
            fail_cnt++;
        end
    endtask

    task automatic measure_clkgen(output int cpu_cnt, output int hclk_cnt, output int pclk_cnt, output int pix_cnt);
        int i;
        cpu_cnt  = 0;
        hclk_cnt = 0;
        pclk_cnt = 0;
        pix_cnt  = 0;
        for (i = 0; i < 2000; i++) begin
            @(posedge clk_sys);
            if (ce_cpu)  cpu_cnt++;
            if (ce_hclk) hclk_cnt++;
            if (ce_pclk) pclk_cnt++;
            if (ce_pix)  pix_cnt++;
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    initial begin
        logic [31:0] rdata;
        int c_cnt, h_cnt, p_cnt, x_cnt;
        int i;

        rst_in         = 1'b1;
        cfg_ram_32mb   = 1'b0;
        ioctl_download = 1'b0;
        ioctl_index    = 8'd0;
        ioctl_wr       = 1'b0;
        ioctl_addr     = 25'd0;
        ioctl_dout     = 16'd0;
        lcd_req        = 1'b0;
        lcd_addr       = 32'd0;
        dma_req        = 1'b0;
        dma_we         = 1'b0;
        dma_size       = 2'b10;
        dma_addr       = 32'd0;
        dma_wdata      = 32'd0;
        cpu_req        = 1'b0;
        cpu_we         = 1'b0;
        cpu_size       = 2'b10;
        cpu_addr       = 32'd0;
        cpu_wdata      = 32'd0;

        repeat (10) @(posedge clk_sys);
        rst_in = 1'b0;

        // Wait for SDRAM init & rst_cpu release
        wait (sdram_init_done == 1'b1);
        wait (rst_cpu == 1'b0);
        @(posedge clk_sys);

        // ---------------------------------------------------------------------
        // Test 1: Boot Stub ROM Fallback (bios_loaded == 0)
        // ---------------------------------------------------------------------
        $display("--- Test 1: Boot Stub ROM Fallback ---");
        cpu_read(2'b10, 32'h0000_0000, rdata);
        check_eq32("Stub ROM 0x00", rdata, 32'hE59F_F018);
        cpu_read(2'b10, 32'h0000_0008, rdata);
        check_eq32("Stub ROM 0x08 (SWI)", rdata, 32'hEA00_0016);
        cpu_read(2'b10, 32'h0000_0020, rdata);
        check_eq32("Stub ROM 0x20", rdata, 32'h0C00_0000);
        cpu_read(2'b01, 32'h0000_0022, rdata);
        check_eq32("Stub ROM 0x22 halfword", rdata, 32'h0000_0C00);

        // ---------------------------------------------------------------------
        // Test 2: gp32_clkgen Scaling (at 80.00 MHz clk_sys)
        // ---------------------------------------------------------------------
        $display("--- Test 2: gp32_clkgen Scaling ---");
        measure_clkgen(c_cnt, h_cnt, p_cnt, x_cnt);
        $display("  Reset 12MHz counts / 2000: cpu=%0d hclk=%0d pclk=%0d pix=%0d", c_cnt, h_cnt, p_cnt, x_cnt);
        if (c_cnt < 290 || c_cnt > 310) begin
            $display("FAIL [Reset 12MHz ce_cpu]: count=%0d (expected ~300)", c_cnt);
            fail_cnt++;
        end
        if (x_cnt < 166 || x_cnt > 167) begin
            $display("FAIL [ce_pix 6.67MHz]: count=%0d (expected 166..167)", x_cnt);
            fail_cnt++;
        end

        // 40 MHz: MPLLCON = 32'h0004_8013
        cpu_write(2'b10, 32'h1480_0004, 32'h0004_8013);
        repeat (40) @(posedge clk_sys);
        measure_clkgen(c_cnt, h_cnt, p_cnt, x_cnt);
        $display("  40MHz counts / 2000: cpu=%0d hclk=%0d pclk=%0d", c_cnt, h_cnt, p_cnt);
        if (c_cnt < 990 || c_cnt > 1010) begin
            $display("FAIL [40MHz ce_cpu]: count=%0d (expected ~1000)", c_cnt);
            fail_cnt++;
        end

        // 132 MHz + CLKDIVN = 3 (1:2:4 -> FCLK capped 80.0MHz, HCLK=66.0MHz, PCLK=33.0MHz)
        cpu_write(2'b10, 32'h1480_0004, 32'h0003_A011);
        cpu_write(2'b10, 32'h1480_0014, 32'h0000_0003);
        repeat (40) @(posedge clk_sys);
        measure_clkgen(c_cnt, h_cnt, p_cnt, x_cnt);
        $display("  132MHz (1:2:4) counts / 2000: cpu=%0d hclk=%0d pclk=%0d pix=%0d", c_cnt, h_cnt, p_cnt, x_cnt);
        if (c_cnt != 2000) begin
            $display("FAIL [132MHz capped ce_cpu]: count=%0d (expected 2000)", c_cnt);
            fail_cnt++;
        end
        if (h_cnt < 1640 || h_cnt > 1660) begin
            $display("FAIL [132MHz 1:2:4 ce_hclk]: count=%0d (expected ~1650)", h_cnt);
            fail_cnt++;
        end
        if (p_cnt < 815 || p_cnt > 835) begin
            $display("FAIL [132MHz 1:2:4 ce_pclk]: count=%0d (expected ~825)", p_cnt);
            fail_cnt++;
        end
        if (x_cnt < 166 || x_cnt > 167) begin
            $display("FAIL [ce_pix constant]: count=%0d (expected 166..167)", x_cnt);
            fail_cnt++;
        end

        // ---------------------------------------------------------------------
        // Test 3: ioctl BIOS Load (index == 0) + Read-Only Enforcement
        // ---------------------------------------------------------------------
        $display("--- Test 3: ioctl BIOS Load ---");
        @(negedge clk_sys);
        ioctl_download = 1'b1;
        ioctl_index    = 8'd0;
        for (i = 0; i < 8; i++) begin
            logic [31:0] w;
            w = 32'hB105_0000 + i;
            ioctl_send_hw(25'(i * 4),     w[15:0]);
            ioctl_send_hw(25'(i * 4 + 2), w[31:16]);
        end
        @(negedge clk_sys);
        ioctl_download = 1'b0;
        wait (rst_cpu == 1'b0);
        @(posedge clk_sys);

        if (!bios_loaded) begin
            $display("FAIL [bios_loaded not asserted]");
            fail_cnt++;
        end
        for (i = 0; i < 8; i++) begin
            cpu_read(2'b10, 32'(i * 4), rdata);
            check_eq32($sformatf("BIOS word %0d", i), rdata, 32'hB105_0000 + i);
        end
        // Verify CPU write to BIOS ROM is ignored
        cpu_write(2'b10, 32'h0000_0000, 32'hDEAD_BEEF);
        cpu_read(2'b10, 32'h0000_0000, rdata);
        check_eq32("BIOS Read-Only check", rdata, 32'hB105_0000);

        // ---------------------------------------------------------------------
        // Test 4: ioctl Raw .gxb Load (index == 1, non-"fxe ")
        // ---------------------------------------------------------------------
        $display("--- Test 4: ioctl Raw .gxb Load ---");
        @(negedge clk_sys);
        ioctl_download = 1'b1;
        ioctl_index    = 8'd1;
        ioctl_send_hw(25'd0, 16'h0001);
        ioctl_send_hw(25'd2, 16'hEA00); // 0xEA00_0001 (not "fxe ")
        ioctl_send_hw(25'd4, 16'hBEEF);
        ioctl_send_hw(25'd6, 16'hCAFE);
        ioctl_send_hw(25'd8, 16'h5678);
        ioctl_send_hw(25'd10, 16'h1234);
        @(negedge clk_sys);
        ioctl_download = 1'b0;
        wait (rst_cpu == 1'b0);
        @(posedge clk_sys);

        if (!gxb_loaded) begin
            $display("FAIL [gxb_loaded not asserted for .gxb]");
            fail_cnt++;
        end
        cpu_read(2'b10, 32'h0C00_0000, rdata);
        check_eq32("GXB word 0", rdata, 32'hEA00_0001);
        cpu_read(2'b10, 32'h0C00_0004, rdata);
        check_eq32("GXB word 1", rdata, 32'hCAFE_BEEF);
        cpu_read(2'b10, 32'h0C00_0008, rdata);
        check_eq32("GXB word 2", rdata, 32'h1234_5678);

        // ---------------------------------------------------------------------
        // Test 5: ioctl Real Encrypted .fxe Load (index == 0x41, odd 3-byte XOR key!)
        //   0x00: "fxe ", 0x04: TOTALSIZE, 0x08: INFOSIZE=0x14 (16B meta),
        //   0x1C: FILESIZE=12, 0x20: KEYSIZE=3, 0x24..0x26: key^0xFF, 0x27..0x32: encrypted payload
        // ---------------------------------------------------------------------
        $display("--- Test 5: ioctl Real Encrypted .fxe Load (odd 3-byte key) ---");
        begin
            logic [7:0] fxe_buf [0:63];
            logic [7:0] real_key [0:2];
            logic [7:0] plain_gxb [0:11];
            int k;
            real_key[0] = 8'hA5;
            real_key[1] = 8'h3C;
            real_key[2] = 8'h7E;
            // Golden payload: 0x2222_1111, 0x4444_3333, 0x6666_5555
            plain_gxb[ 0] = 8'h11; plain_gxb[ 1] = 8'h11; plain_gxb[ 2] = 8'h22; plain_gxb[ 3] = 8'h22;
            plain_gxb[ 4] = 8'h33; plain_gxb[ 5] = 8'h33; plain_gxb[ 6] = 8'h44; plain_gxb[ 7] = 8'h44;
            plain_gxb[ 8] = 8'h55; plain_gxb[ 9] = 8'h55; plain_gxb[10] = 8'h66; plain_gxb[11] = 8'h66;

            for (k = 0; k < 64; k = k + 1) fxe_buf[k] = 8'h00;
            // "fxe "
            fxe_buf[0] = 8'h66; fxe_buf[1] = 8'h78; fxe_buf[2] = 8'h65; fxe_buf[3] = 8'h20;
            // TOTALFILESIZE = 0x33
            fxe_buf[4] = 8'h33;
            // INFOSIZE = 0x14 (4 + 16 bytes metadata)
            fxe_buf[8] = 8'h14;
            for (k = 12; k < 28; k = k + 1) fxe_buf[k] = 8'hDD; // skipped info/icon
            // FILESIZE = 12 at 0x1C (8 + 0x14)
            fxe_buf[28] = 8'd12;
            // KEYSIZE = 3 at 0x20
            fxe_buf[32] = 8'd3;
            // Inverted key (key ^ 0xFF) at 0x24..0x26
            fxe_buf[36] = real_key[0] ^ 8'hFF;
            fxe_buf[37] = real_key[1] ^ 8'hFF;
            fxe_buf[38] = real_key[2] ^ 8'hFF;
            // Encrypted payload at odd offset 0x27..0x32
            for (k = 0; k < 12; k = k + 1) begin
                fxe_buf[39 + k] = plain_gxb[k] ^ real_key[k % 3];
            end

            @(negedge clk_sys);
            ioctl_download = 1'b1;
            ioctl_index    = 8'h41;
            for (k = 0; k < 52; k = k + 2) begin
                ioctl_send_hw(25'(k), {fxe_buf[k + 1], fxe_buf[k]});
            end
            @(negedge clk_sys);
            ioctl_download = 1'b0;
            wait (rst_cpu == 1'b0);
            @(posedge clk_sys);
        end

        cpu_read(2'b10, 32'h0C00_0000, rdata);
        check_eq32("FXE decrypted word 0", rdata, 32'h2222_1111);
        cpu_read(2'b10, 32'h0C00_0004, rdata);
        check_eq32("FXE decrypted word 1", rdata, 32'h4444_3333);
        cpu_read(2'b10, 32'h0C00_0008, rdata);
        check_eq32("FXE decrypted word 2", rdata, 32'h6666_5555);

        // Verify gp32_boot_stub_rom serves "gp:\GPMM\" from ROM without clobbering BIOS RAM
        if (bios_loaded == 1'b0) begin
            cpu_read(2'b10, 32'h0000_024C, rdata);
            check_eq32("Stub ROM GpAppPathGet word 0", rdata, 32'h5C3A_7067);
            cpu_read(2'b10, 32'h0000_0250, rdata);
            check_eq32("Stub ROM GpAppPathGet word 1", rdata, 32'h4D4D_5047);
            cpu_read(2'b10, 32'h0000_0254, rdata);
            check_eq32("Stub ROM GpAppPathGet word 2", rdata, 32'h0000_005C);
        end

        // Verify automatic .bss zeroing when 0x44450011 GXB header magic is present
        $display("--- Test 5b: ioctl GXB .bss Automatic Zeroing ---");
        cpu_write(2'b10, 32'h0C00_0100, 32'hDEAD_BEEF);
        cpu_write(2'b10, 32'h0C00_0104, 32'hCAFE_BABE);
        @(negedge clk_sys);
        ioctl_download = 1'b1;
        ioctl_index    = 8'd1;
        ioctl_send_hw(25'h00, 16'h000E); ioctl_send_hw(25'h02, 16'hEA00); // b _start2
        ioctl_send_hw(25'h04, 16'h0000); ioctl_send_hw(25'h06, 16'h0C00); // _text_start
        ioctl_send_hw(25'h08, 16'h0040); ioctl_send_hw(25'h0A, 16'h0C00); // _ro_end
        ioctl_send_hw(25'h0C, 16'h0040); ioctl_send_hw(25'h0E, 16'h0C00); // _data_start
        ioctl_send_hw(25'h10, 16'h0108); ioctl_send_hw(25'h12, 16'h0C00); // _bss_end
        ioctl_send_hw(25'h14, 16'h0100); ioctl_send_hw(25'h16, 16'h0C00); // _bss_start = 0x0C00_0100
        ioctl_send_hw(25'h18, 16'h0108); ioctl_send_hw(25'h1A, 16'h0C00); // _bss_end   = 0x0C00_0108
        ioctl_send_hw(25'h1C, 16'h0011); ioctl_send_hw(25'h1E, 16'h4445); // GamePark magic 0x44450011
        @(negedge clk_sys);
        ioctl_download = 1'b0;
        wait (rst_cpu == 1'b0);
        @(posedge clk_sys);

        cpu_read(2'b10, 32'h0C00_0100, rdata);
        check_eq32("GXB .bss zero word 0", rdata, 32'h0000_0000);
        cpu_read(2'b10, 32'h0C00_0104, rdata);
        check_eq32("GXB .bss zero word 1", rdata, 32'h0000_0000);

        // ---------------------------------------------------------------------
        // Test 6: 8/16/32-bit SDRAM R/W & 8 MB vs. 32 MB Aliasing
        // ---------------------------------------------------------------------
        $display("--- Test 6: 8/16/32-bit SDRAM & 8MB/32MB Aliasing ---");
        cpu_write(2'b10, 32'h0C00_1000, 32'hA1B2_C3D4);
        cpu_read (2'b10, 32'h0C00_1000, rdata);
        check_eq32("SDRAM 32-bit RW", rdata, 32'hA1B2_C3D4);

        // 16-bit writes/reads
        cpu_write(2'b01, 32'h0C00_1004, 32'h0000_1357);
        cpu_write(2'b01, 32'h0C00_1006, 32'h0000_2468);
        cpu_read (2'b01, 32'h0C00_1004, rdata);
        check_eq32("SDRAM 16-bit lo", rdata, 32'h0000_1357);
        cpu_read (2'b01, 32'h0C00_1006, rdata);
        check_eq32("SDRAM 16-bit hi", rdata, 32'h0000_2468);
        cpu_read (2'b10, 32'h0C00_1004, rdata);
        check_eq32("SDRAM 16-bit merged 32", rdata, 32'h2468_1357);

        // 8-bit writes/reads
        cpu_write(2'b00, 32'h0C00_1008, 32'h0000_0011);
        cpu_write(2'b00, 32'h0C00_1009, 32'h0000_0022);
        cpu_write(2'b00, 32'h0C00_100A, 32'h0000_0033);
        cpu_write(2'b00, 32'h0C00_100B, 32'h0000_0044);
        cpu_read (2'b00, 32'h0C00_1008, rdata);
        check_eq32("SDRAM 8-bit b0", rdata, 32'h0000_0011);
        cpu_read (2'b00, 32'h0C00_1009, rdata);
        check_eq32("SDRAM 8-bit b1", rdata, 32'h0000_0022);
        cpu_read (2'b00, 32'h0C00_100A, rdata);
        check_eq32("SDRAM 8-bit b2", rdata, 32'h0000_0033);
        cpu_read (2'b00, 32'h0C00_100B, rdata);
        check_eq32("SDRAM 8-bit b3", rdata, 32'h0000_0044);
        cpu_read (2'b10, 32'h0C00_1008, rdata);
        check_eq32("SDRAM 8-bit merged 32", rdata, 32'h4433_2211);

        // 8 MB mode aliasing check
        cfg_ram_32mb = 1'b0;
        cpu_write(2'b10, 32'h0C00_1010, 32'h1122_3344);
        cpu_read (2'b10, 32'h0C80_1010, rdata);
        check_eq32("8MB wrap read 0x0C80_1010", rdata, 32'h1122_3344);
        cpu_write(2'b10, 32'h0C80_1010, 32'h5566_7788);
        cpu_read (2'b10, 32'h0C00_1010, rdata);
        check_eq32("8MB wrap write reflected at 0x0C00_1010", rdata, 32'h5566_7788);

        // 32 MB mode independence + BIOS non-collision check
        cfg_ram_32mb = 1'b1;
        // Load BIOS into 32 MB BIOS region (0x0200_0000 in SDRAM)
        @(negedge clk_sys);
        ioctl_download = 1'b1;
        ioctl_index    = 8'd0;
        ioctl_send_hw(25'h00, 16'hBEE0);
        ioctl_send_hw(25'h02, 16'hF00D);
        @(negedge clk_sys);
        ioctl_download = 1'b0;
        wait (rst_cpu == 1'b0);
        @(posedge clk_sys);

        cpu_write(2'b10, 32'h0C00_1010, 32'hAAAA_5555);
        cpu_write(2'b10, 32'h0C80_1010, 32'h1234_5678);
        cpu_read (2'b10, 32'h0C00_1010, rdata);
        check_eq32("32MB low bank", rdata, 32'hAAAA_5555);
        cpu_read (2'b10, 32'h0C80_1010, rdata);
        check_eq32("32MB high bank", rdata, 32'h1234_5678);
        cpu_read (2'b10, 32'h0000_0000, rdata);
        check_eq32("32MB BIOS non-collision", rdata, 32'hF00D_BEE0);

        // ---------------------------------------------------------------------
        // Test 7: 4 KB Internal SRAM & Misc Stubs
        // ---------------------------------------------------------------------
        $display("--- Test 7: Internal SRAM & Misc Stubs ---");
        cpu_write(2'b10, 32'h4000_0000, 32'hCAFE_BABE);
        cpu_write(2'b00, 32'h4000_0002, 32'h0000_0077); // Byte lane 2 overwrite
        cpu_read (2'b10, 32'h4000_0000, rdata);
        check_eq32("IRAM byte-lane write + 32b read", rdata, 32'hCA77_BABE);
        cpu_read (2'b00, 32'h4000_0003, rdata);
        check_eq32("IRAM 8b read lane 3", rdata, 32'h0000_00CA);
        cpu_write(2'b01, 32'h4000_0FFE, 32'h0000_9876);
        cpu_read (2'b01, 32'h4000_0FFE, rdata);
        check_eq32("IRAM top 16b RW", rdata, 32'h0000_9876);

        // MemCtrl RW
        cpu_write(2'b10, 32'h1400_0000, 32'h2211_1110);
        cpu_write(2'b10, 32'h1400_0030, 32'h0000_0020);
        cpu_read (2'b10, 32'h1400_0000, rdata);
        check_eq32("MemCtrl BWSCON", rdata, 32'h2211_1110);
        cpu_read (2'b10, 32'h1400_0030, rdata);
        check_eq32("MemCtrl MRSRB7", rdata, 32'h0000_0020);

        // ADC & UART0/1
        cpu_read(2'b10, 32'h1580_0000, rdata);
        if (rdata[15] !== 1'b1 || rdata[0] !== 1'b0) begin
            $display("FAIL [ADC ADCCON]: got=0x%08h", rdata);
            fail_cnt++;
        end
        cpu_read(2'b10, 32'h1580_0004, rdata);
        check_eq32("ADC ADCDAT full battery", rdata, 32'h0000_03FF);
        cpu_read(2'b10, 32'h1500_0010, rdata);
        check_eq32("UART0 UTRSTAT", rdata, 32'h0000_0006);
        cpu_read(2'b10, 32'h1500_4010, rdata);
        check_eq32("UART1 UTRSTAT", rdata, 32'h0000_0006);

        // Unmapped address completes cleanly
        cpu_read(2'b10, 32'h3FFF_0000, rdata);
        check_eq32("Unmapped address read", rdata, 32'h0000_0000);

        // ---------------------------------------------------------------------
        // Test 8: Concurrent Arbiter Stress Test (LCD + DMA + CPU)
        // ---------------------------------------------------------------------
        $display("--- Test 8: Concurrent Arbiter Stress Test ---");
        // Seed 64 words each for LCD, DMA, CPU
        for (i = 0; i < 64; i++) begin
            cpu_write(2'b10, 32'h0C10_0000 + i * 4, 32'h1CD0_0000 + i);
            cpu_write(2'b10, 32'h0C20_0000 + i * 4, 32'hD4A0_0000 + i);
            cpu_write(2'b10, 32'h0C30_0000 + i * 4, 32'hC900_0000 + i);
        end

        // Allow the final posted CPU seed write to finish draining before testing idle simultaneous priority
        repeat (20) @(posedge clk_sys);

        // Verify strict single-cycle simultaneous priority: LCD > DMA > CPU
        begin
            int order [0:2];
            int ord_idx;
            ord_idx = 0;
            @(negedge clk_sys);
            lcd_req  <= 1'b1; lcd_addr <= 32'h0C10_0000;
            dma_req  <= 1'b1; dma_we   <= 1'b0; dma_size <= 2'b10; dma_addr <= 32'h0C20_0000;
            cpu_req  <= 1'b1; cpu_we   <= 1'b0; cpu_size <= 2'b10; cpu_addr <= 32'h0C30_0000;
            while (ord_idx < 3) begin
                @(posedge clk_sys);
                if (lcd_ready) begin
                    order[ord_idx] = 1;
                    ord_idx++;
                    check_eq32("Prio LCD", lcd_rdata, 32'h1CD0_0000);
                    lcd_req <= 1'b0;
                end
                if (dma_ready) begin
                    order[ord_idx] = 2;
                    ord_idx++;
                    check_eq32("Prio DMA", dma_rdata, 32'hD4A0_0000);
                    dma_req <= 1'b0;
                end
                if (cpu_ready) begin
                    order[ord_idx] = 3;
                    ord_idx++;
                    check_eq32("Prio CPU", cpu_rdata, 32'hC900_0000);
                    cpu_req <= 1'b0;
                end
            end
            if (order[0] != 1 || order[1] != 2 || order[2] != 3) begin
                $display("FAIL [Arbiter Priority Order]: got %0d, %0d, %0d (expected 1, 2, 3)", order[0], order[1], order[2]);
                fail_cnt++;
            end
            @(negedge clk_sys);
        end

        // 64 back-to-back concurrent transactions from all 3 masters
        fork
            begin : lcd_proc
                logic [31:0] d;
                for (int k = 0; k < 64; k++) begin
                    lcd_read(32'h0C10_0000 + k * 4, d);
                    check_eq32($sformatf("Stress LCD %0d", k), d, 32'h1CD0_0000 + k);
                end
            end
            begin : dma_proc
                logic [31:0] d;
                for (int k = 0; k < 64; k++) begin
                    dma_read(2'b10, 32'h0C20_0000 + k * 4, d);
                    check_eq32($sformatf("Stress DMA %0d", k), d, 32'hD4A0_0000 + k);
                end
            end
            begin : cpu_proc
                logic [31:0] d;
                for (int k = 0; k < 64; k++) begin
                    cpu_read(2'b10, 32'h0C30_0000 + k * 4, d);
                    check_eq32($sformatf("Stress CPU %0d", k), d, 32'hC900_0000 + k);
                end
            end
        join

        // ---------------------------------------------------------------------
        // Test 9: 32 KB 16-Byte Cache Coherency & 4-Word LCD Prefetch Coherency
        // ---------------------------------------------------------------------
        $display("--- Test 9: 16B Cache & 4-Word LCD Prefetch Coherency ---");
        // Seed 4-word aligned block, read to warm cache, then update 32-bit + 8-bit back-to-back
        cpu_write(2'b10, 32'h0C40_0000, 32'h1111_0000);
        cpu_write(2'b10, 32'h0C40_0004, 32'h2222_0000);
        cpu_write(2'b10, 32'h0C40_0008, 32'h3333_0000);
        cpu_write(2'b10, 32'h0C40_000C, 32'h4444_0000);
        // Warm 16-byte CPU cache line (word 0 miss fills all 4 words)
        cpu_read(2'b10, 32'h0C40_0000, rdata); check_eq32("Cache fill w0", rdata, 32'h1111_0000);
        cpu_read(2'b10, 32'h0C40_0004, rdata); check_eq32("Cache hit  w1", rdata, 32'h2222_0000);
        cpu_read(2'b10, 32'h0C40_0008, rdata); check_eq32("Cache hit  w2", rdata, 32'h3333_0000);
        cpu_read(2'b10, 32'h0C40_000C, rdata); check_eq32("Cache hit  w3", rdata, 32'h4444_0000);
        // 32-bit STR hit updates in-place (read immediately while posted write drains!)
        cpu_write(2'b10, 32'h0C40_0004, 32'h2222_AAAA);
        cpu_read (2'b10, 32'h0C40_0004, rdata); check_eq32("Cache WT32 w1", rdata, 32'h2222_AAAA);
        // 8-bit STRB hit invalidates line & forces coherent re-fetch after posted write drains!
        cpu_write(2'b00, 32'h0C40_0009, 32'h0000_00EE);
        cpu_read (2'b10, 32'h0C40_0008, rdata); check_eq32("Cache STRB inv w2", rdata, 32'h3333_EE00);
        // LCD 4-word prefetch warm + CPU write invalidation coherency
        lcd_read (32'h0C40_0000, rdata); check_eq32("LCD fill w0", rdata, 32'h1111_0000);
        lcd_read (32'h0C40_000C, rdata); check_eq32("LCD hit  w3", rdata, 32'h4444_0000);
        cpu_write(2'b10, 32'h0C40_000C, 32'h9999_8888);
        lcd_read (32'h0C40_000C, rdata); check_eq32("LCD coherent after CPU STR", rdata, 32'h9999_8888);

        if (fail_cnt == 0) begin
            $display("PASS: All Milestone 1 tb_bus_sdram checks passed (0 errors)!");
            $finish;
        end else begin
            $fatal(1, "FAIL: tb_bus_sdram completed with %0d errors!", fail_cnt);
        end
    end

endmodule
