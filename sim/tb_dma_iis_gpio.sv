// tb_dma_iis_gpio.sv — Self-Checking Testbench for Milestone 4:
// s3c2400_gpio + UDA1330 L3, s3c2400_dma (DMA0-3), and s3c2400_iis Stereo Audio
`timescale 1ns/1ps

module tb_dma_iis_gpio;

    // -------------------------------------------------------------------------
    // Clock & Reset
    // -------------------------------------------------------------------------
    logic clk_sys = 1'b0;
    always #7.5 clk_sys = ~clk_sys; // ~66.67 MHz

    logic rst_sys;
    logic ce_hclk = 1'b1;
    logic ce_pclk = 1'b1;

    // -------------------------------------------------------------------------
    // CPU BFM Signals -> s3c2400_bus
    // -------------------------------------------------------------------------
    logic        cpu_req;
    logic        cpu_we;
    logic [1:0]  cpu_size;
    logic [31:0] cpu_addr;
    logic [31:0] cpu_wdata;
    logic [31:0] cpu_rdata;
    logic        cpu_ready;

    // DMA <-> Bus
    logic        dma_req;
    logic        dma_we;
    logic [1:0]  dma_size;
    logic [31:0] dma_addr;
    logic [31:0] dma_wdata;
    logic [31:0] dma_rdata;
    logic        dma_ready;

    // MMIO Interconnect
    logic [15:0] mmio_addr;
    logic        mmio_we;
    logic [3:0]  mmio_be;
    logic [31:0] mmio_wdata;
    logic        sel_clkgen, sel_intc, sel_timers, sel_dma, sel_lcd, sel_iis, sel_gpio, sel_misc;
    logic [31:0] rdata_dma, rdata_iis, rdata_gpio;

    // SmartMedia stub wires
    logic        smc_req, smc_we;
    logic [7:0]  smc_wdata;

    // SDRAM interface
    logic        sdram_req;
    logic        sdram_we;
    logic [25:0] sdram_addr;
    logic [3:0]  sdram_be;
    logic [31:0] sdram_wdata;
    logic [31:0] sdram_rdata;
    logic        sdram_rvalid;
    logic [1:0]  sdram_rword_idx;
    logic        sdram_ready;

    // GPIO signals
    logic        btn_up, btn_down, btn_left, btn_right;
    logic        btn_a, btn_b, btn_l, btn_r, btn_start, btn_select;
    logic        smc_pb_read;
    logic [7:0]  smc_datatx;
    logic        smc_nre, smc_nce, smc_nwp, smc_cle, smc_ale, smc_nwe;
    logic [7:0]  smc_datarx;
    logic        smc_rnb, smc_cd_n, smc_wp_n;
    logic        dac_mute;
    logic [5:0]  dac_vol;

    // DMA & IIS signals
    logic        dreq_iis_tx;
    logic [3:0]  irq_dma;
    logic [15:0] audio_l;
    logic [15:0] audio_r;

    // -------------------------------------------------------------------------
    // DUT Instantiations
    // -------------------------------------------------------------------------
    s3c2400_bus u_bus (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .cfg_ram_32mb (1'b0),
        .bios_loaded  (1'b0),
        .cache_flush  (1'b0),

        .dl_req       (1'b0),
        .dl_is_bios   (1'b0),
        .dl_addr      (25'd0),
        .dl_wdata     (16'd0),
        .dl_ready     (),

        .lcd_req      (1'b0),
        .lcd_addr     (32'd0),
        .lcd_rdata    (),
        .lcd_ready    (),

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
        .sel_clkgen   (sel_clkgen), .rdata_clkgen (32'd0),
        .sel_intc     (sel_intc),   .rdata_intc   (32'd0),
        .sel_timers   (sel_timers), .rdata_timers (32'd0),
        .sel_dma      (sel_dma),    .rdata_dma    (rdata_dma),
        .sel_lcd      (sel_lcd),    .rdata_lcd    (32'd0),
        .sel_iis      (sel_iis),    .rdata_iis    (rdata_iis),
        .sel_gpio     (sel_gpio),   .rdata_gpio   (rdata_gpio),
        .sel_misc     (sel_misc),   .rdata_misc   (32'd0),

        .smc_req      (smc_req),
        .smc_we       (smc_we),
        .smc_wdata    (smc_wdata),
        .smc_rdata    (8'h00),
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

    s3c2400_gpio u_gpio (
        .clk_sys     (clk_sys),
        .rst_sys     (rst_sys),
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

    s3c2400_dma u_dma (
        .clk_sys     (clk_sys),
        .rst_sys     (rst_sys),
        .ce_hclk     (ce_hclk),
        .mmio_sel    (sel_dma),
        .mmio_we     (mmio_we),
        .mmio_addr   (mmio_addr[6:0]),
        .mmio_be     (mmio_be),
        .mmio_wdata  (mmio_wdata),
        .mmio_rdata  (rdata_dma),

        .dreq_iis_tx (dreq_iis_tx),
        .dreq_iis_rx (1'b0),
        .dreq_ext    (4'b0000),

        .bus_req     (dma_req),
        .bus_we      (dma_we),
        .bus_size    (dma_size),
        .bus_addr    (dma_addr),
        .bus_wdata   (dma_wdata),
        .bus_rdata   (dma_rdata),
        .bus_ready   (dma_ready),

        .irq_dma     (irq_dma)
    );

    s3c2400_iis u_iis (
        .clk_sys    (clk_sys),
        .rst_sys    (rst_sys),
        .ce_pclk    (ce_pclk),
        .mmio_sel   (sel_iis),
        .mmio_we    (mmio_we),
        .mmio_addr  (mmio_addr[4:0]),
        .mmio_be    (mmio_be),
        .mmio_wdata (mmio_wdata),
        .mmio_rdata (rdata_iis),

        .dac_mute   (dac_mute),
        .dac_vol    (dac_vol),
        .dreq_tx    (dreq_iis_tx),
        .audio_l    (audio_l),
        .audio_r    (audio_r)
    );

    // -------------------------------------------------------------------------
    // Fast Behavioral 4-Word Burst SDRAM Model (64 KB window backed by 16-bit array)
    // -------------------------------------------------------------------------
    localparam int SDRAM_HALFWORDS = 32768; // 64 KB
    logic [15:0] sdram_mem [0:SDRAM_HALFWORDS-1];
    logic        rd_burst_act;
    logic [1:0]  rd_burst_idx;
    logic [15:4] rd_burst_base;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            sdram_ready     <= 1'b0;
            sdram_rvalid    <= 1'b0;
            sdram_rword_idx <= 2'd0;
            sdram_rdata     <= 32'd0;
            rd_burst_act    <= 1'b0;
            rd_burst_idx    <= 2'd0;
            rd_burst_base   <= 12'd0;
        end else begin
            sdram_ready  <= 1'b0;
            sdram_rvalid <= 1'b0;
            if (rd_burst_act) begin
                sdram_rdata     <= {sdram_mem[{rd_burst_base, rd_burst_idx, 1'b1}],
                                    sdram_mem[{rd_burst_base, rd_burst_idx, 1'b0}]};
                sdram_rvalid    <= 1'b1;
                sdram_rword_idx <= rd_burst_idx;
                if (rd_burst_idx == 2'd3) begin
                    sdram_ready  <= 1'b1;
                    rd_burst_act <= 1'b0;
                end else begin
                    rd_burst_idx <= rd_burst_idx + 2'd1;
                end
            end else if (sdram_req && !sdram_ready) begin
                if (sdram_we) begin
                    sdram_ready <= 1'b1;
                    if (sdram_be[0]) sdram_mem[{sdram_addr[15:2], 1'b0}][7:0]  <= sdram_wdata[7:0];
                    if (sdram_be[1]) sdram_mem[{sdram_addr[15:2], 1'b0}][15:8] <= sdram_wdata[15:8];
                    if (sdram_be[2]) sdram_mem[{sdram_addr[15:2], 1'b1}][7:0]  <= sdram_wdata[23:16];
                    if (sdram_be[3]) sdram_mem[{sdram_addr[15:2], 1'b1}][15:8] <= sdram_wdata[31:24];
                end else begin
                    rd_burst_act  <= 1'b1;
                    rd_burst_idx  <= 2'd0;
                    rd_burst_base <= sdram_addr[15:4];
                end
            end
        end
    end

    // Track DMA2 IRQ pulses asynchronously to MMIO tasks
    logic irq_dma0_seen;
    logic irq_dma2_seen;
    int   irq_dma2_count;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            irq_dma0_seen  <= 1'b0;
            irq_dma2_seen  <= 1'b0;
            irq_dma2_count <= 0;
        end else begin
            if (irq_dma[0]) irq_dma0_seen <= 1'b1;
            if (irq_dma[2]) begin
                irq_dma2_seen  <= 1'b1;
                irq_dma2_count <= irq_dma2_count + 1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // CPU Bus Master Tasks
    // -------------------------------------------------------------------------
    task automatic bus_write(
        input logic [31:0] addr,
        input logic [31:0] data,
        input logic [1:0]  size
    );
        int timeout;
        @(posedge clk_sys);
        cpu_req   <= 1'b1;
        cpu_we    <= 1'b1;
        cpu_size  <= size;
        cpu_addr  <= addr;
        cpu_wdata <= data;
        timeout   = 0;
        do begin
            @(posedge clk_sys);
            timeout++;
            if (timeout > 1000) $fatal(1, "Timeout on bus_write addr=0x%08x", addr);
        end while (!cpu_ready);
        cpu_req <= 1'b0;
        cpu_we  <= 1'b0;
    endtask

    task automatic bus_read(
        input  logic [31:0] addr,
        input  logic [1:0]  size,
        output logic [31:0] data
    );
        int timeout;
        @(posedge clk_sys);
        cpu_req   <= 1'b1;
        cpu_we    <= 1'b0;
        cpu_size  <= size;
        cpu_addr  <= addr;
        cpu_wdata <= 32'd0;
        timeout   = 0;
        do begin
            @(posedge clk_sys);
            timeout++;
            if (timeout > 1000) $fatal(1, "Timeout on bus_read addr=0x%08x", addr);
        end while (!cpu_ready);
        data = cpu_rdata;
        cpu_req <= 1'b0;
    endtask

    task automatic clear_buttons();
        btn_up     = 1'b0;
        btn_down   = 1'b0;
        btn_left   = 1'b0;
        btn_right  = 1'b0;
        btn_a      = 1'b0;
        btn_b      = 1'b0;
        btn_l      = 1'b0;
        btn_r      = 1'b0;
        btn_start  = 1'b0;
        btn_select = 1'b0;
    endtask

    // Bit-bang 1 byte over UDA1330ATS L3 interface (PEDAT[9]=CLK, [10]=MODE, [11]=DATA)
    task automatic l3_send_byte(
        input logic       mode,
        input logic [7:0] val
    );
        int b;
        logic [31:0] base_pe;
        base_pe = 32'h0000_0008 | (mode ? 32'h0000_0400 : 32'h0000_0000); // keep nWE=1
        // Set MODE with L3CLOCK=1
        bus_write(32'h1560_0030, base_pe | 32'h0000_0200, 2'b10);
        for (b = 0; b < 8; b = b + 1) begin
            // L3CLOCK=0 + L3DATA=val[b]
            bus_write(32'h1560_0030, base_pe | (val[b] ? 32'h0000_0800 : 32'h0000_0000), 2'b10);
            // Rising edge: L3CLOCK=1 + L3DATA=val[b]
            bus_write(32'h1560_0030, base_pe | 32'h0000_0200 | (val[b] ? 32'h0000_0800 : 32'h0000_0000), 2'b10);
        end
    endtask

    task automatic l3_set_reg(
        input logic [7:0] addr,
        input logic [7:0] data
    );
        l3_send_byte(1'b0, addr);
        l3_send_byte(1'b1, data);
    endtask

    // -------------------------------------------------------------------------
    // Main Test Sequence
    // -------------------------------------------------------------------------
    logic [31:0] rval;
    int idx;
    int wait_cnt;
    int sample_idx;
    int underflow_err;
    logic signed [15:0] exp_l, exp_r;

    // Register addresses
    localparam logic [31:0] GPIO_PBCON = 32'h1560_0008;
    localparam logic [31:0] GPIO_PBDAT = 32'h1560_000C;
    localparam logic [31:0] GPIO_PDDAT = 32'h1560_0024;
    localparam logic [31:0] GPIO_PEDAT = 32'h1560_0030;

    localparam logic [31:0] DMA0_BASE  = 32'h1460_0000;
    localparam logic [31:0] DMA2_BASE  = 32'h1460_0040;

    localparam logic [31:0] IISCON     = 32'h1550_8000;
    localparam logic [31:0] IISMOD     = 32'h1550_8004;
    localparam logic [31:0] IISPSR     = 32'h1550_8008;
    localparam logic [31:0] IISFCON    = 32'h1550_800C;
    localparam logic [31:0] IISFIF     = 32'h1550_8010;

    initial begin
        // Initialize inputs
        rst_sys    = 1'b1;
        cpu_req    = 1'b0;
        cpu_we     = 1'b0;
        cpu_size   = 2'b10;
        cpu_addr   = 32'd0;
        cpu_wdata  = 32'd0;
        clear_buttons();
        smc_datarx = 8'hFF;
        smc_rnb    = 1'b1;
        smc_cd_n   = 1'b0;
        smc_wp_n   = 1'b1;

        for (idx = 0; idx < SDRAM_HALFWORDS; idx = idx + 1) begin
            sdram_mem[idx] = 16'h0000;
        end

        repeat (5) @(posedge clk_sys);
        rst_sys = 1'b0;
        repeat (2) @(posedge clk_sys);

        // =====================================================================
        // TEST 1: GP32 Controls & SmartMedia GPIO Pins
        // =====================================================================
        $display("[TEST 1] GP32 GPIO Controls & SmartMedia Pins...");
        if (dac_mute !== 1'b0 || dac_vol !== 6'd0)
            $fatal(1, "Reset L3 defaults wrong: mute=%b vol=%d", dac_mute, dac_vol);
        if (!smc_pb_read || !smc_nre || !smc_nce || !smc_nwp || smc_cle || smc_ale || !smc_nwe)
            $fatal(1, "Reset SMC pin defaults wrong");

        // All buttons released -> active-LOW bits must be 1
        bus_read(GPIO_PBDAT, 2'b10, rval);
        if (rval[15:8] !== 8'hFF) $fatal(1, "Released PBDAT[15:8]=0x%02x != 0xFF", rval[15:8]);
        bus_read(GPIO_PEDAT, 2'b10, rval);
        if (rval[7:6] !== 2'b11) $fatal(1, "Released PEDAT[7:6]=0x%01x != 2'b11", rval[7:6]);

        // Test each button individually
        clear_buttons(); btn_left  = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b1111_1110) $fatal(1, "btn_left fail: %b", rval[15:8]);
        clear_buttons(); btn_down  = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b1111_1101) $fatal(1, "btn_down fail: %b", rval[15:8]);
        clear_buttons(); btn_right = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b1111_1011) $fatal(1, "btn_right fail: %b", rval[15:8]);
        clear_buttons(); btn_up    = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b1111_0111) $fatal(1, "btn_up fail: %b", rval[15:8]);
        clear_buttons(); btn_l     = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b1110_1111) $fatal(1, "btn_l fail: %b", rval[15:8]);
        clear_buttons(); btn_b     = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b1101_1111) $fatal(1, "btn_b fail: %b", rval[15:8]);
        clear_buttons(); btn_a     = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b1011_1111) $fatal(1, "btn_a fail: %b", rval[15:8]);
        clear_buttons(); btn_r     = 1'b1; #1; bus_read(GPIO_PBDAT, 2'b10, rval); if (rval[15:8] !== 8'b0111_1111) $fatal(1, "btn_r fail: %b", rval[15:8]);

        clear_buttons(); btn_start  = 1'b1; #1; bus_read(GPIO_PEDAT, 2'b10, rval); if (rval[7:6] !== 2'b10) $fatal(1, "btn_start fail: %b", rval[7:6]);
        clear_buttons(); btn_select = 1'b1; #1; bus_read(GPIO_PEDAT, 2'b10, rval); if (rval[7:6] !== 2'b01) $fatal(1, "btn_select fail: %b", rval[7:6]);

        // Combined press
        clear_buttons();
        btn_left = 1'b1; btn_a = 1'b1; btn_start = 1'b1; btn_select = 1'b1;
        #1;
        bus_read(GPIO_PBDAT, 2'b10, rval);
        if (rval[15:8] !== 8'b1011_1110) $fatal(1, "Combined PBDAT fail: %b", rval[15:8]);
        bus_read(GPIO_PEDAT, 2'b10, rval);
        if (rval[7:6] !== 2'b00) $fatal(1, "Combined PEDAT fail: %b", rval[7:6]);
        clear_buttons();

        // SmartMedia GPIO routing
        smc_datarx = 8'hA5;
        bus_write(GPIO_PBCON, 32'h0000_0000, 2'b10); // PBCON[0]=0 -> Read
        bus_read(GPIO_PBDAT, 2'b10, rval);
        if (rval[7:0] !== 8'hA5 || !smc_pb_read) $fatal(1, "SMC PB read fail: %02x", rval[7:0]);

        bus_write(GPIO_PBCON, 32'h0000_0001, 2'b10); // PBCON[0]=1 -> Write
        bus_write(GPIO_PBDAT, 32'h0000_005A, 2'b10);
        if (smc_pb_read || smc_datatx !== 8'h5A) $fatal(1, "SMC PB write fail");

        bus_write(GPIO_PDDAT, 32'h0000_0000, 2'b10); // nRE=0, nCE=0, nWP=0
        smc_rnb = 1'b0; smc_wp_n = 1'b0;
        bus_read(GPIO_PDDAT, 2'b10, rval);
        if (smc_nre || smc_nce || smc_nwp || rval[9] !== 1'b0 || rval[6] !== 1'b0)
            $fatal(1, "SMC PDDAT fail: rval=0x%08x", rval);

        bus_write(GPIO_PEDAT, 32'h0000_0630, 2'b10); // CLE=1, ALE=1, nWE=0, L3 idle
        smc_cd_n = 1'b1;
        bus_read(GPIO_PEDAT, 2'b10, rval);
        if (!smc_cle || !smc_ale || smc_nwe || rval[2] !== 1'b1)
            $fatal(1, "SMC PEDAT fail: rval=0x%08x", rval);

        // Restore SMC idle pins
        bus_write(GPIO_PDDAT, 32'h0000_01C0, 2'b10);
        bus_write(GPIO_PEDAT, 32'h0000_0608, 2'b10);
        smc_rnb = 1'b1; smc_wp_n = 1'b1; smc_cd_n = 1'b0;
        $display("[TEST 1] PASS");

        // =====================================================================
        // TEST 2: UDA1330ATS L3 Bit-Bang Decode
        // =====================================================================
        $display("[TEST 2] UDA1330ATS L3 Bit-Bang Decoder...");
        l3_set_reg(8'h14, 8'h10); // Volume = 16
        if (dac_vol !== 6'd16 || dac_mute !== 1'b0)
            $fatal(1, "L3 volume set fail: vol=%d mute=%b", dac_vol, dac_mute);

        l3_set_reg(8'h14, 8'h84); // Mute = 1
        if (dac_mute !== 1'b1 || dac_vol !== 6'd16)
            $fatal(1, "L3 mute set fail: vol=%d mute=%b", dac_vol, dac_mute);

        l3_set_reg(8'h14, 8'h80); // Mute = 0
        l3_set_reg(8'h14, 8'h00); // Volume = 0 (0 dB)
        if (dac_mute !== 1'b0 || dac_vol !== 6'd0)
            $fatal(1, "L3 unmute/0dB fail: vol=%d mute=%b", dac_vol, dac_mute);
        $display("[TEST 2] PASS");

        // =====================================================================
        // TEST 3: DMA0 Software Memory-to-Memory Copy
        // =====================================================================
        $display("[TEST 3] DMA0 Software Memory-to-Memory Copy...");
        // 3a: 16 x 32-bit words, 1-unit single service, one-shot (RELOAD=1)
        for (idx = 0; idx < 16; idx = idx + 1) begin
            sdram_mem[idx*2]     = 16'h0000 + idx[15:0];
            sdram_mem[idx*2 + 1] = 16'hA500 + idx[15:0];
        end

        bus_write(DMA0_BASE + 32'h00, 32'h0C00_0000, 2'b10); // DISRC (inc=0)
        bus_write(DMA0_BASE + 32'h04, 32'h0C00_0400, 2'b10); // DIDST (inc=0)
        // INT=1 (b28), TSZ=0 (b27), SERV=0 (b26), SWHW=0 (b23), RELOAD=1 (b22), DSZ=10 (b21:20), TC=16
        bus_write(DMA0_BASE + 32'h08, 32'h1060_0010, 2'b10);
        bus_write(DMA0_BASE + 32'h18, 32'h0000_0003, 2'b10); // ON_OFF=1, SW_TRIG=1

        wait_cnt = 0;
        while (!irq_dma0_seen) begin
            @(posedge clk_sys);
            wait_cnt++;
            if (wait_cnt > 5000) $fatal(1, "Timeout waiting for DMA0 32-bit IRQ");
        end
        repeat (4) @(posedge clk_sys);

        bus_read(DMA0_BASE + 32'h0C, 2'b10, rval);
        if (rval !== 32'd0) $fatal(1, "DMA0 DSTAT not 0 after copy: 0x%08x", rval);
        bus_read(DMA0_BASE + 32'h18, 2'b10, rval);
        if (rval[1] !== 1'b0) $fatal(1, "DMA0 ON_OFF not cleared on RELOAD=1");

        for (idx = 0; idx < 16; idx = idx + 1) begin
            if (sdram_mem[(32'h0400 >> 1) + idx*2] !== (16'h0000 + idx[15:0]) ||
                sdram_mem[(32'h0400 >> 1) + idx*2 + 1] !== (16'hA500 + idx[15:0])) begin
                $fatal(1, "DMA0 32-bit copy mismatch at word %0d", idx);
            end
        end

        // 3b: 10 x 16-bit halfwords, 4-unit burst (TSZ=1), RELOAD=1
        @(posedge clk_sys);
        // Clear irq_dma0_seen by resetting? Let's just use DMA1 or check DSTAT/data!
        // Actually let's use DMA1 (0x1460_0020) or poll DMASKTRIG.ON_OFF==0.
        for (idx = 0; idx < 10; idx = idx + 1) begin
            sdram_mem[(32'h0100 >> 1) + idx] = 16'h5A00 + idx[15:0];
        end
        sdram_mem[(32'h0500 >> 1) + 10] = 16'hDEAD; // sentinel past end

        bus_write(DMA0_BASE + 32'h00, 32'h0C00_0100, 2'b10); // DISRC
        bus_write(DMA0_BASE + 32'h04, 32'h0C00_0500, 2'b10); // DIDST
        // INT=1 (b28), TSZ=1 (b27), SERV=0 (b26), SWHW=0 (b23), RELOAD=1 (b22), DSZ=01 (b21:20), TC=10
        bus_write(DMA0_BASE + 32'h08, 32'h1850_000A, 2'b10);
        bus_write(DMA0_BASE + 32'h18, 32'h0000_0003, 2'b10); // ON_OFF=1, SW_TRIG=1

        wait_cnt = 0;
        do begin
            bus_read(DMA0_BASE + 32'h18, 2'b10, rval);
            wait_cnt++;
            if (wait_cnt > 500) $fatal(1, "Timeout waiting for DMA0 16-bit burst");
        end while (rval[1] == 1'b1);

        bus_read(DMA0_BASE + 32'h0C, 2'b10, rval);
        if (rval !== 32'd0) $fatal(1, "DMA0 16-bit burst DSTAT != 0: 0x%08x", rval);
        for (idx = 0; idx < 10; idx = idx + 1) begin
            if (sdram_mem[(32'h0500 >> 1) + idx] !== (16'h5A00 + idx[15:0]))
                $fatal(1, "DMA0 16-bit burst mismatch at halfword %0d", idx);
        end
        if (sdram_mem[(32'h0500 >> 1) + 10] !== 16'hDEAD)
            $fatal(1, "DMA0 16-bit burst overwrote past TC!");
        $display("[TEST 3] PASS");

        // =====================================================================
        // TEST 4: DMA2 Hardware-Triggered Audio Streaming (SDRAM -> IISFIF)
        // =====================================================================
        $display("[TEST 4] DMA2 -> s3c2400_iis Stereo Audio Streaming...");
        // Fill 64 stereo 16-bit samples (128 halfwords) at 0x0C00_1000
        for (idx = 0; idx < 64; idx = idx + 1) begin
            exp_l = 16'sd1024 + $signed(idx[15:0]) * 16'sd256;
            exp_r = -16'sd1024 - $signed(idx[15:0]) * 16'sd256;
            sdram_mem[(32'h1000 >> 1) + idx*2]     = exp_l;
            sdram_mem[(32'h1000 >> 1) + idx*2 + 1] = exp_r;
        end

        // Program DMA2
        bus_write(DMA2_BASE + 32'h00, 32'h0C00_1000, 2'b10);                 // DISRC inc=0
        bus_write(DMA2_BASE + 32'h04, 32'h1550_8010 | (32'd1 << 29), 2'b10); // DIDST fixed (INC=1)
        // INT=1(28), TSZ=0(27), SERV=0(26), HWSRC=00(25:24), SWHW=1(23), RELOAD=0(22), DSZ=01(21:20), TC=128
        bus_write(DMA2_BASE + 32'h08, 32'h1090_0080, 2'b10);
        bus_write(DMA2_BASE + 32'h18, 32'h0000_0002, 2'b10);                 // ON_OFF=1

        // Program IIS at 0x1550_8000
        bus_write(IISMOD,  32'h0000_0008, 2'b10); // 16-bit BLC=1, 256fs CODECLK=0
        bus_write(IISPSR,  32'h0000_0000, 2'b10); // PSR_A=0 (fast sim: 256 cyc/sample)
        bus_write(IISFCON, 32'h0000_A000, 2'b10); // TX FIFO DMA + TX FIFO enable
        bus_write(IISCON,  32'h0000_0023, 2'b10); // TXDMAEN=1, PSREN=1, IISEN=1

        // Monitor all 64 stereo samples in exact L/R order
        underflow_err = 0;
        for (sample_idx = 0; sample_idx < 64; sample_idx = sample_idx + 1) begin
            wait_cnt = 0;
            while (!u_iis.sample_tick) begin
                @(posedge clk_sys);
                wait_cnt++;
                if (wait_cnt > 1000) $fatal(1, "Timeout waiting for sample_tick %0d", sample_idx);
            end
            // Check FIFO never underflows at sample_tick
            if (u_iis.tx_count < 6'd2) underflow_err++;
            // Sample pops on this posedge, registered to audio_l/audio_r 2 cycles later (pcm -> atten -> audio)
            @(posedge clk_sys);
            @(posedge clk_sys);

            exp_l = 16'sd1024 + $signed(sample_idx[15:0]) * 16'sd256;
            exp_r = -16'sd1024 - $signed(sample_idx[15:0]) * 16'sd256;
            if ($signed(audio_l) !== exp_l || $signed(audio_r) !== exp_r) begin
                $fatal(1, "Audio sample %0d mismatch: got L=%0d R=%0d, exp L=%0d R=%0d",
                       sample_idx, $signed(audio_l), $signed(audio_r), exp_l, exp_r);
            end
        end

        if (underflow_err != 0)
            $fatal(1, "IIS FIFO underflowed %0d times during streaming!", underflow_err);

        // Wait up to a few samples if needed for auto-reload IRQ pulse
        wait_cnt = 0;
        while (irq_dma2_count < 1) begin
            @(posedge clk_sys);
            wait_cnt++;
            if (wait_cnt > 5000) $fatal(1, "Timeout waiting for DMA2 auto-reload irq_dma[2]");
        end

        // Check IISFCON TX count and IISCON[7] full flag while streaming
        bus_read(IISFCON, 2'b10, rval);
        if (rval[11:6] == 6'd0) $fatal(1, "IISFCON TX FIFO count unexpectedly 0 while DMA2 active");
        bus_read(IISCON, 2'b10, rval);
        if (rval[7] !== 1'b0) $fatal(1, "IISCON[7] TX FIFO Full flag unexpectedly 1 (count<32)");

        // Test L3 1 dB Logarithmic Volume Attenuation (-6 dB -> Q15 16423, -16 dB -> Q15 5193)
        l3_set_reg(8'h14, 8'h06); // dac_vol = 6 (-6 dB)
        @(posedge clk_sys);
        while (!u_iis.sample_tick) @(posedge clk_sys);
        @(posedge clk_sys);
        begin
            logic signed [32:0] ml, mr;
            ml    = u_iis.pcm_l * 17'sd16423;
            mr    = u_iis.pcm_r * 17'sd16423;
            exp_l = ml[30:15];
            exp_r = mr[30:15];
        end
        @(posedge clk_sys);
        if ($signed(audio_l) !== exp_l || $signed(audio_r) !== exp_r) begin
            $fatal(1, "L3 -6dB attenuation mismatch: got L=%0d R=%0d, exp L=%0d R=%0d",
                   $signed(audio_l), $signed(audio_r), exp_l, exp_r);
        end

        l3_set_reg(8'h14, 8'h10); // dac_vol = 16 (-16 dB)
        @(posedge clk_sys);
        while (!u_iis.sample_tick) @(posedge clk_sys);
        @(posedge clk_sys);
        begin
            logic signed [32:0] ml, mr;
            ml    = u_iis.pcm_l * 17'sd5193;
            mr    = u_iis.pcm_r * 17'sd5193;
            exp_l = ml[30:15];
            exp_r = mr[30:15];
        end
        @(posedge clk_sys);
        if ($signed(audio_l) !== exp_l || $signed(audio_r) !== exp_r) begin
            $fatal(1, "L3 -16dB attenuation mismatch: got L=%0d R=%0d, exp L=%0d R=%0d",
                   $signed(audio_l), $signed(audio_r), exp_l, exp_r);
        end

        // Test L3 Mute
        l3_set_reg(8'h14, 8'h84); // dac_mute = 1
        repeat (3) @(posedge clk_sys);
        if (audio_l !== 16'd0 || audio_r !== 16'd0)
            $fatal(1, "L3 mute failed to zero audio outputs: L=%0d R=%0d", audio_l, audio_r);

        // Unmute and restore 0 dB
        l3_set_reg(8'h14, 8'h80);
        l3_set_reg(8'h14, 8'h00);
        repeat (3) @(posedge clk_sys);
        if (audio_l === 16'd0 && u_iis.pcm_l !== 16'sd0)
            $fatal(1, "L3 unmute failed to restore audio output");

        $display("[TEST 4] PASS (irq_dma2_count=%0d)", irq_dma2_count);
        $display("============================================================");
        $display("ALL MILESTONE 4 TESTS PASSED!");
        $display("============================================================");
        $finish;
    end

endmodule
