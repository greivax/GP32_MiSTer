// s3c2400_bus.sv — Lean 5-Master Bus Arbiter, Memory Map & 4-Word LCD Prefetch Buffer
// Masters: M_DL (ioctl) > M_LCD (1:1 fair) > M_DMA > M_CPU (gp32_dcache / legacy CPU) > M_ICACHE (gp32_icache)
// Split 16 KB I-Cache (gp32_icache.sv) and 16 KB D-Cache + 4-entry Posted Write FIFO (gp32_dcache.sv)
// sit directly on the CPU Harvard ports for 1-cycle hit throughput and 100 MHz timing closure.
`timescale 1ns/1ps

module s3c2400_bus #(
    parameter bit ENABLE_IRAM_4000 = 1'b1 // 0 = Real S3C2400X01 (0x4000_0000 aliases Bank 0 BIOS ROM); 1 = Legacy sim mailbox
) (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        cfg_ram_32mb,
    input  logic        bios_loaded,
    input  logic        cache_flush,      // High invalidates 4-word LCD prefetch buffer

    // Master 0: ioctl Downloader (Highest Priority)
    input  logic        dl_req,
    input  logic        dl_is_bios,       // 1 = BIOS SDRAM region, 0 = 0x0C00_0000 RAM
    input  logic [24:0] dl_addr,          // Byte address within target region
    input  logic [15:0] dl_wdata,
    output logic        dl_ready,

    // Master 1: LCD DMA Read Burst Port
    input  logic        lcd_req,
    input  logic [31:0] lcd_addr,         // Word-aligned physical address
    output logic [31:0] lcd_rdata,
    output logic        lcd_ready,

    // Master 2: DMA0-3 Controller Port
    input  logic        dma_req,
    input  logic        dma_we,
    input  logic [1:0]  dma_size,         // 00=8b, 01=16b, 10=32b
    input  logic [31:0] dma_addr,
    input  logic [31:0] dma_wdata,
    output logic [31:0] dma_rdata,
    output logic        dma_ready,

    // Master 3: CPU Data Port (gp32_dcache refill/write/bypass, or legacy arm7tdmi_wrap)
    input  logic        cpu_req,
    input  logic        cpu_burst_req,    // 1 = 16-byte BL=8 D-Cache fill, 0 = single read/write
    input  logic        cpu_we,
    input  logic [1:0]  cpu_size,         // 00=8b, 01=16b, 10=32b
    input  logic [3:0]  cpu_be_ov,        // Non-zero = pre-aligned 32-bit coalesced write byte enables
    input  logic [31:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_fill_valid,   // 1-cycle pulse per streamed BL=8 word (0..3)
    output logic [1:0]  cpu_fill_word_idx,
    output logic [31:0] cpu_fill_data,
    output logic [31:0] cpu_rdata,
    output logic        cpu_ready,

    // Master 4: CPU Instruction Refill Port (gp32_icache)
    input  logic        ic_req,
    input  logic        ic_burst_req,     // 1 = 16-byte BL=8 I-Cache fill, 0 = single non-cacheable read
    input  logic [31:0] ic_addr,
    output logic        ic_fill_valid,
    output logic [1:0]  ic_fill_word_idx,
    output logic [31:0] ic_fill_data,
    output logic [31:0] ic_rdata,
    output logic        ic_ready,

    // Hardware Snoop Invalidation Output (1-cycle pulse after M_DL or M_DMA SDRAM write commits)
    output logic        bus_snoop_valid,
    output logic [9:0]  bus_snoop_line,   // 10-bit 16-byte line index = sdram_word[13:4]

    // Unified SFR Peripheral Bus (shared address/write data, per-slave select & rdata)
    output logic [15:0] mmio_addr,        // Offset within selected peripheral block
    output logic        mmio_we,
    output logic [3:0]  mmio_be,
    output logic [31:0] mmio_wdata,
    output logic        sel_clkgen,       input logic [31:0] rdata_clkgen,
    output logic        sel_intc,         input logic [31:0] rdata_intc,
    output logic        sel_timers,       input logic [31:0] rdata_timers,
    output logic        sel_dma,          input logic [31:0] rdata_dma,
    output logic        sel_lcd,          input logic [31:0] rdata_lcd,
    output logic        sel_iis,          input logic [31:0] rdata_iis,
    output logic        sel_gpio,         input logic [31:0] rdata_gpio,
    output logic        sel_misc,         input logic [31:0] rdata_misc,

    // SmartMedia 8-bit Port (0x0200_0000) & Busy Sideband
    output logic        smc_req,
    output logic        smc_we,
    output logic [7:0]  smc_wdata,
    input  logic [7:0]  smc_rdata,
    input  logic        smc_ready,
    input  logic        smc_busy,         // High while gp32_smc awaits HPS SD I/O (defers CPU PBDAT/PDDAT)

    // External 100 MHz BL=8 SDRAM Controller Interface (to sdram.sv)
    output logic        sdram_req,
    output logic        sdram_we,
    output logic [25:0] sdram_addr,       // Word-aligned byte address (up to 64 MB)
    output logic [3:0]  sdram_be,         // Active-high byte enables for 32-bit write
    output logic [31:0] sdram_wdata,
    input  logic [31:0] sdram_rdata,
    input  logic        sdram_rvalid,     // 1-cycle pulse per streamed word (0..3)
    input  logic [1:0]  sdram_rword_idx,  // Streamed word index within 16-byte burst
    input  logic        sdram_ready,      // 1-cycle pulse on completion (word 3 or write done)

    // Hardware Diagnostics: Unmapped CPU Access Monitor
    output logic        dbg_unmapped_acc,
    output logic        dbg_unmapped_we,
    output logic [31:0] dbg_unmapped_addr
);

    // -------------------------------------------------------------------------
    // Fallback 1 KB Boot Stub ROM (0x0000_0000 when bios_loaded == 0, for D-side / legacy CPU)
    // -------------------------------------------------------------------------
    logic [7:0]  stub_rom_addr;
    logic [31:0] stub_rom_rdata;

    gp32_boot_stub_rom u_boot_stub_rom (
        .clk_sys (clk_sys),
        .addr    (stub_rom_addr),
        .rdata   (stub_rom_rdata)
    );

    // -------------------------------------------------------------------------
    // Internal 4 KB SRAM (0x4000_0000 - 0x4000_0FFF, inferred M10K BRAM)
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K" *) logic [7:0] iram_b0 [0:1023];
    (* ramstyle = "M10K" *) logic [7:0] iram_b1 [0:1023];
    (* ramstyle = "M10K" *) logic [7:0] iram_b2 [0:1023];
    (* ramstyle = "M10K" *) logic [7:0] iram_b3 [0:1023];

    logic        iram_en;
    logic [3:0]  iram_we_lanes;
    logic [9:0]  iram_waddr;
    logic [31:0] iram_din;
    logic [31:0] iram_rdata;

    always_ff @(posedge clk_sys) begin
        if (iram_en) begin
            if (iram_we_lanes[0]) iram_b0[iram_waddr] <= iram_din[7:0];
            if (iram_we_lanes[1]) iram_b1[iram_waddr] <= iram_din[15:8];
            if (iram_we_lanes[2]) iram_b2[iram_waddr] <= iram_din[23:16];
            if (iram_we_lanes[3]) iram_b3[iram_waddr] <= iram_din[31:24];
            iram_rdata[7:0]   <= iram_b0[iram_waddr];
            iram_rdata[15:8]  <= iram_b1[iram_waddr];
            iram_rdata[23:16] <= iram_b2[iram_waddr];
            iram_rdata[31:24] <= iram_b3[iram_waddr];
        end
    end

    // -------------------------------------------------------------------------
    // 4-Word (16-Byte) LCD Line Prefetch Buffer (cuts 16bpp LCD SDRAM traffic 4x)
    // -------------------------------------------------------------------------
    logic        lcd_buf_valid;
    logic [21:0] lcd_buf_tag;         // 16-byte aligned SDRAM block address [25:4]
    logic [31:0] lcd_buf [0:3];
    logic        prev_cfg_ram_32mb;

    logic [21:0] lcd_line_addr;
    logic        lcd_is_sdram;
    logic        lcd_buf_hit;
    logic        unused_bus_bits;

    assign unused_bus_bits = &{1'b0, dl_addr[0], lcd_addr[1:0], ic_addr[1:0]};

    // -------------------------------------------------------------------------
    // Arbiter & Transaction State Machine
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE       = 4'd0,
        ST_SDRAM_WAIT = 4'd1,
        ST_STUB_WAIT  = 4'd2,
        ST_STUB_LATCH = 4'd3,
        ST_IRAM_LATCH = 4'd4,
        ST_MMIO       = 4'd5,
        ST_MMIO_LATCH = 4'd6,
        ST_SMC_WAIT   = 4'd7,
        ST_LCD_HIT    = 4'd8,
        ST_ZERO_RET   = 4'd9
    } state_t;

    // Separate done flag keeps state encoding compact (3 bits) and timing tight
    logic        done_r;

    typedef enum logic [2:0] {
        M_DL     = 3'd0,
        M_LCD    = 3'd1,
        M_DMA    = 3'd2,
        M_CPU    = 3'd3,
        M_ICACHE = 3'd4
    } master_t;

    typedef enum logic [3:0] {
        SLV_NONE   = 4'd0,
        SLV_CLKGEN = 4'd1,
        SLV_INTC   = 4'd2,
        SLV_TIMERS = 4'd3,
        SLV_DMA    = 4'd4,
        SLV_LCD    = 4'd5,
        SLV_IIS    = 4'd6,
        SLV_GPIO   = 4'd7,
        SLV_MISC   = 4'd8
    } mmio_slv_t;

    state_t      state;
    master_t     lat_master;
    logic [1:0]  lcd_fair_cnt;
    mmio_slv_t   lat_mmio_slv;
    logic [1:0]  lat_size;
    logic        lat_we;
    logic        lat_burst;
    logic        lat_lcd_fill;
    logic [1:0]  lat_addr_lo;
    logic [23:0] lat_sdram_word;      // [23:12]=tag, [11:2]=10b line_idx, [1:0]=word_off
    logic [31:0] lat_rdata;

    // Combinational winner & decode for ST_IDLE
    logic        cpu_is_smc_gpio;
    logic        cpu_req_eff;
    logic        any_req;
    master_t     win_master;
    logic        m_we;
    logic        m_burst;
    logic [1:0]  m_size;
    logic [31:0] m_addr;
    logic [31:0] m_wdata;

    logic        is_bios_rom;
    logic        is_smc;
    logic        is_sdram;
    logic        is_iram;
    logic [25:2] dec_sdram_word;
    logic [25:2] dl_sdram_word;
    logic [3:0]  dec_be32;
    logic [31:0] dec_wdata32;
    mmio_slv_t   dec_mmio_slv;
    logic [15:0] dec_mmio_addr;

    function automatic logic [31:0] extract_rdata(
        input logic [31:0] word32,
        input logic [1:0]  size,
        input logic [1:0]  addr_lo
    );
        logic [31:0] res;
        res = 32'h0000_0000;
        case (size)
            2'b00: begin
                case (addr_lo)
                    2'b00: res = {24'd0, word32[7:0]};
                    2'b01: res = {24'd0, word32[15:8]};
                    2'b10: res = {24'd0, word32[23:16]};
                    2'b11: res = {24'd0, word32[31:24]};
                endcase
            end
            2'b01: begin
                res = addr_lo[1] ? {16'd0, word32[31:16]} : {16'd0, word32[15:0]};
            end
            default: begin
                res = word32;
            end
        endcase
        extract_rdata = res;
    endfunction

    always_comb begin
        // Precompute LCD prefetch buffer hit directly from lcd_addr
        lcd_line_addr = cfg_ram_32mb ? {1'b0, lcd_addr[24:4]} : {3'b000, lcd_addr[22:4]};
        lcd_is_sdram  = (lcd_addr[31:25] == 7'b0000_110);
        lcd_buf_hit   = lcd_buf_valid && lcd_is_sdram && (lcd_line_addr == lcd_buf_tag);

        // Defer CPU SmartMedia GPIO accesses (PBDAT 0x1560_000C / PDDAT 0x1560_0024) while
        // gp32_smc awaits HPS SD I/O so BIOS RnB polling never times out & LCD/DMA stay unblocked.
        cpu_is_smc_gpio = (cpu_addr[31:12] == 20'h15600) && ((cpu_addr[6:2] == 5'h09) || (cpu_addr[6:2] == 5'h03));
        cpu_req_eff     = cpu_req && !(smc_busy && cpu_is_smc_gpio);

        // Priority arbitration: M_DL > M_LCD (1:1 fair) > M_DMA > M_CPU (D-Cache) > M_ICACHE (I-Cache)
        any_req    = 1'b0;
        win_master = M_CPU;
        m_we       = 1'b0;
        m_burst    = 1'b0;
        m_size     = 2'b10;
        m_addr     = 32'd0;
        m_wdata    = 32'd0;

        if (dl_req) begin
            any_req    = 1'b1;
            win_master = M_DL;
        end else if (lcd_req && ((lcd_fair_cnt < 2'd1) || (!dma_req && !cpu_req_eff && !ic_req))) begin
            any_req    = 1'b1;
            win_master = M_LCD;
            m_we       = 1'b0;
            m_burst    = 1'b0;
            m_size     = 2'b10;
            m_addr     = lcd_addr;
            m_wdata    = 32'd0;
        end else if (dma_req) begin
            any_req    = 1'b1;
            win_master = M_DMA;
            m_we       = dma_we;
            m_burst    = 1'b0;
            m_size     = dma_size;
            m_addr     = dma_addr;
            m_wdata    = dma_wdata;
        end else if (cpu_req_eff) begin
            any_req    = 1'b1;
            win_master = M_CPU;
            m_we       = cpu_we;
            m_burst    = cpu_burst_req;
            m_size     = cpu_size;
            m_addr     = cpu_addr;
            m_wdata    = cpu_wdata;
        end else if (ic_req) begin
            any_req    = 1'b1;
            win_master = M_ICACHE;
            m_we       = 1'b0;
            m_burst    = ic_burst_req;
            m_size     = 2'b10;
            m_addr     = {ic_addr[31:2], 2'b00};
            m_wdata    = 32'd0;
        end else if (lcd_req) begin
            any_req    = 1'b1;
            win_master = M_LCD;
            m_we       = 1'b0;
            m_burst    = 1'b0;
            m_size     = 2'b10;
            m_addr     = lcd_addr;
            m_wdata    = 32'd0;
        end

        // Address decode for Masters 1..4
        // Real S3C2400X01 (verified on GP32 BLU): 0x4000_0000 aliases Bank 0 BIOS ROM (no S3C2410 SRAM!)
        is_bios_rom = (m_addr[31:19] == 13'h0000) || (!ENABLE_IRAM_4000 && (m_addr[31:19] == 13'h0800));
        is_smc      = (m_addr[31:16] == 16'h0200);
        is_sdram    = (m_addr[31:25] == 7'b0000_110); // 0x0C00_0000 - 0x0DFF_FFFF
        is_iram     = ENABLE_IRAM_4000 && (m_addr[31:12] == 20'h4000_0);  // 0x4000_0000 - 0x4000_0FFF (sim only)

        if (is_bios_rom) begin
            dec_sdram_word = cfg_ram_32mb ? {7'b100_0000, m_addr[18:2]} : {7'b001_0000, m_addr[18:2]};
        end else begin
            dec_sdram_word = cfg_ram_32mb ? {1'b0, m_addr[24:2]} : {3'b000, m_addr[22:2]};
        end

        if (dl_is_bios) begin
            dl_sdram_word = cfg_ram_32mb ? {7'b100_0000, dl_addr[18:2]} : {7'b001_0000, dl_addr[18:2]};
        end else begin
            dl_sdram_word = cfg_ram_32mb ? {1'b0, dl_addr[24:2]} : {3'b000, dl_addr[22:2]};
        end

        // Byte enables and aligned write data for 32-bit targets (SDRAM / SRAM / MMIO)
        dec_be32    = 4'b1111;
        dec_wdata32 = m_wdata;
        if ((win_master == M_CPU) && (cpu_be_ov != 4'b0000)) begin
            dec_be32    = cpu_be_ov;
            dec_wdata32 = m_wdata;
        end else begin
            case (m_size)
                2'b00: begin
                    dec_be32    = 4'b0001 << m_addr[1:0];
                    dec_wdata32 = {4{m_wdata[7:0]}};
                end
                2'b01: begin
                    dec_be32    = m_addr[1] ? 4'b1100 : 4'b0011;
                    dec_wdata32 = {2{m_wdata[15:0]}};
                end
                default: begin
                    dec_be32    = 4'b1111;
                    dec_wdata32 = m_wdata;
                end
            endcase
        end

        // MMIO peripheral decode (0x1400_0000 - 0x15AF_FFFF)
        dec_mmio_slv  = SLV_NONE;
        dec_mmio_addr = {4'h0, m_addr[11:0]};
        case (m_addr[31:12])
            20'h14000: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h0, m_addr[11:0]}; end
            20'h14200: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h1, m_addr[11:0]}; end
            20'h14400: begin dec_mmio_slv = SLV_INTC;   dec_mmio_addr = {4'h0, m_addr[11:0]}; end
            20'h14600: begin dec_mmio_slv = SLV_DMA;    dec_mmio_addr = {4'h0, m_addr[11:0]}; end
            20'h14800: begin dec_mmio_slv = SLV_CLKGEN; dec_mmio_addr = {4'h0, m_addr[11:0]}; end
            20'h14A00: begin dec_mmio_slv = SLV_LCD;    dec_mmio_addr = {4'h0, m_addr[11:0]}; end
            20'h15000: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h2, m_addr[11:0]}; end // UART0
            20'h15004: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h3, m_addr[11:0]}; end // UART1
            20'h15100: begin dec_mmio_slv = SLV_TIMERS; dec_mmio_addr = {4'h0, m_addr[11:0]}; end
            20'h15200: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h4, m_addr[11:0]}; end
            20'h15300: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h5, m_addr[11:0]}; end
            20'h15400: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h6, m_addr[11:0]}; end
            20'h15500,
            20'h15508: begin dec_mmio_slv = SLV_IIS;    dec_mmio_addr = {4'h0, m_addr[11:0]}; end // S3C2400X IIS
            20'h15600: begin dec_mmio_slv = SLV_GPIO;   dec_mmio_addr = {4'h0, m_addr[11:0]}; end
            20'h15700: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h7, m_addr[11:0]}; end
            20'h15800: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h8, m_addr[11:0]}; end
            20'h15900: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'h9, m_addr[11:0]}; end
            20'h15A00: begin dec_mmio_slv = SLV_MISC;   dec_mmio_addr = {4'hA, m_addr[11:0]}; end
            default:   begin dec_mmio_slv = SLV_NONE;   dec_mmio_addr = {4'h0, m_addr[11:0]}; end
        endcase

        // Internal SRAM synchronous trigger in ST_IDLE
        iram_en       = (state == ST_IDLE) && !done_r && any_req && (win_master != M_DL) && is_iram;
        iram_we_lanes = m_we ? dec_be32 : 4'b0000;
        iram_waddr    = m_addr[11:2];
        iram_din      = dec_wdata32;
    end

    // Mux MMIO slave read data
    logic [31:0] mmio_mux_rdata;
    always_comb begin
        case (lat_mmio_slv)
            SLV_CLKGEN: mmio_mux_rdata = rdata_clkgen;
            SLV_INTC:   mmio_mux_rdata = rdata_intc;
            SLV_TIMERS: mmio_mux_rdata = rdata_timers;
            SLV_DMA:    mmio_mux_rdata = rdata_dma;
            SLV_LCD:    mmio_mux_rdata = rdata_lcd;
            SLV_IIS:    mmio_mux_rdata = rdata_iis;
            SLV_GPIO:   mmio_mux_rdata = rdata_gpio;
            SLV_MISC:   mmio_mux_rdata = rdata_misc;
            default:    mmio_mux_rdata = 32'h0000_0000;
        endcase
    end

    // Drive master ready/rdata/burst-fill outputs cleanly
    always_comb begin
        dl_ready  = done_r && (lat_master == M_DL);
        lcd_ready = done_r && (lat_master == M_LCD);
        dma_ready = done_r && (lat_master == M_DMA);
        cpu_ready = done_r && (lat_master == M_CPU);
        ic_ready  = done_r && (lat_master == M_ICACHE);

        lcd_rdata = lat_rdata;
        dma_rdata = lat_rdata;
        cpu_rdata = lat_rdata;
        ic_rdata  = lat_rdata;

        cpu_fill_valid    = (state == ST_SDRAM_WAIT) && (lat_master == M_CPU)    && lat_burst && sdram_rvalid;
        cpu_fill_word_idx = sdram_rword_idx;
        cpu_fill_data     = sdram_rdata;

        ic_fill_valid     = (state == ST_SDRAM_WAIT) && (lat_master == M_ICACHE) && lat_burst && sdram_rvalid;
        ic_fill_word_idx  = sdram_rword_idx;
        ic_fill_data      = sdram_rdata;
    end

    // Sequential FSM
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            state             <= ST_IDLE;
            done_r            <= 1'b0;
            lat_master        <= M_CPU;
            lcd_fair_cnt      <= 2'd0;
            lat_mmio_slv      <= SLV_NONE;
            lat_size          <= 2'b10;
            lat_we            <= 1'b0;
            lat_burst         <= 1'b0;
            lat_lcd_fill      <= 1'b0;
            lat_addr_lo       <= 2'd0;
            lat_sdram_word    <= 24'd0;
            lat_rdata         <= 32'd0;
            prev_cfg_ram_32mb <= 1'b0;

            lcd_buf_valid     <= 1'b0;
            lcd_buf_tag       <= 22'd0;
            lcd_buf[0]        <= 32'd0;
            lcd_buf[1]        <= 32'd0;
            lcd_buf[2]        <= 32'd0;
            lcd_buf[3]        <= 32'd0;

            bus_snoop_valid   <= 1'b0;
            bus_snoop_line    <= 10'd0;

            stub_rom_addr  <= 8'd0;
            mmio_addr      <= 16'd0;
            mmio_we        <= 1'b0;
            mmio_be        <= 4'd0;
            mmio_wdata     <= 32'd0;
            sel_clkgen     <= 1'b0;
            sel_intc       <= 1'b0;
            sel_timers     <= 1'b0;
            sel_dma        <= 1'b0;
            sel_lcd        <= 1'b0;
            sel_iis        <= 1'b0;
            sel_gpio       <= 1'b0;
            sel_misc       <= 1'b0;

            smc_req        <= 1'b0;
            smc_we         <= 1'b0;
            smc_wdata      <= 8'd0;

            sdram_req      <= 1'b0;
            sdram_we       <= 1'b0;
            sdram_addr     <= 26'd0;
            sdram_be       <= 4'b0000;
            sdram_wdata    <= 32'd0;

            dbg_unmapped_acc  <= 1'b0;
            dbg_unmapped_we   <= 1'b0;
            dbg_unmapped_addr <= 32'd0;
        end else begin
            // Clear single-cycle pulses by default
            done_r           <= 1'b0;
            bus_snoop_valid  <= 1'b0;
            dbg_unmapped_acc <= 1'b0;
            sel_clkgen <= 1'b0;
            sel_intc   <= 1'b0;
            sel_timers <= 1'b0;
            sel_dma    <= 1'b0;
            sel_lcd    <= 1'b0;
            sel_iis    <= 1'b0;
            sel_gpio   <= 1'b0;
            sel_misc   <= 1'b0;

            prev_cfg_ram_32mb <= cfg_ram_32mb;
            if ((cfg_ram_32mb != prev_cfg_ram_32mb) || cache_flush) begin
                lcd_buf_valid <= 1'b0;
            end

            case (state)
                ST_IDLE: begin
                    // Drive MMIO bus registers unconditionally in ST_IDLE (clean 100 MHz timing)
                    mmio_addr  <= dec_mmio_addr;
                    mmio_we    <= m_we;
                    mmio_be    <= dec_be32;
                    mmio_wdata <= dec_wdata32;

                    if (!done_r && any_req) begin
                        lat_master  <= win_master;
                        if (win_master == M_LCD) begin
                            if (lcd_fair_cnt < 2'd2) lcd_fair_cnt <= lcd_fair_cnt + 2'd1;
                        end else begin
                            lcd_fair_cnt <= 2'd0;
                        end
                        lat_size    <= m_size;
                        lat_we      <= m_we;
                        lat_burst   <= m_burst;
                        lat_addr_lo <= m_addr[1:0];

                        if (win_master == M_DL) begin
                            // Master 0: ioctl 16-bit write onto SDRAM
                            lat_sdram_word <= dl_sdram_word;
                            lat_lcd_fill   <= 1'b0;
                            lcd_buf_valid  <= 1'b0;
                            sdram_req      <= 1'b1;
                            sdram_we       <= 1'b1;
                            sdram_be       <= dl_addr[1] ? 4'b1100 : 4'b0011;
                            sdram_wdata    <= {dl_wdata, dl_wdata};
                            sdram_addr     <= {dl_sdram_word, 2'b00};
                            state          <= ST_SDRAM_WAIT;
                        end else if (is_bios_rom) begin
                            if (m_we) begin
                                state <= ST_ZERO_RET;
                            end else if (!bios_loaded) begin
                                stub_rom_addr <= m_addr[9:2];
                                state         <= ST_STUB_WAIT;
                            end else begin
                                lat_sdram_word <= dec_sdram_word;
                                lat_lcd_fill   <= 1'b0;
                                sdram_req      <= 1'b1;
                                sdram_we       <= 1'b0;
                                sdram_addr     <= {dec_sdram_word, 2'b00};
                                sdram_be       <= 4'b1111;
                                sdram_wdata    <= 32'd0;
                                state          <= ST_SDRAM_WAIT;
                            end
                        end else if (is_smc) begin
                            smc_req   <= 1'b1;
                            smc_we    <= m_we;
                            smc_wdata <= m_wdata[7:0];
                            state     <= ST_SMC_WAIT;
                        end else if (is_sdram) begin
                            // Coherency: invalidate LCD 4-word line buffer on any matching SDRAM write
                            if (m_we && lcd_buf_valid && (dec_sdram_word[25:4] == lcd_buf_tag)) begin
                                lcd_buf_valid <= 1'b0;
                            end

                            if ((win_master == M_LCD) && lcd_buf_hit) begin
                                // Dedicated 1-cycle state keeps 5-master arbitration off lat_rdata[31:0]!
                                lat_sdram_word <= dec_sdram_word;
                                state          <= ST_LCD_HIT;
                            end else begin
                                lat_sdram_word <= dec_sdram_word;
                                lat_lcd_fill   <= (win_master == M_LCD);
                                sdram_req      <= 1'b1;
                                sdram_we       <= m_we;
                                sdram_addr     <= {dec_sdram_word, 2'b00};
                                sdram_be       <= m_we ? dec_be32 : 4'b1111;
                                sdram_wdata    <= dec_wdata32;
                                state          <= ST_SDRAM_WAIT;
                            end
                        end else if (is_iram) begin
                            if (m_we) begin
                                done_r <= 1'b1;
                            end else begin
                                state  <= ST_IRAM_LATCH;
                            end
                        end else if (dec_mmio_slv != SLV_NONE) begin
                            lat_mmio_slv <= dec_mmio_slv;
                            case (dec_mmio_slv)
                                SLV_CLKGEN: sel_clkgen <= 1'b1;
                                SLV_INTC:   sel_intc   <= 1'b1;
                                SLV_TIMERS: sel_timers <= 1'b1;
                                SLV_DMA:    sel_dma    <= 1'b1;
                                SLV_LCD:    sel_lcd    <= 1'b1;
                                SLV_IIS:    sel_iis    <= 1'b1;
                                SLV_GPIO:   sel_gpio   <= 1'b1;
                                SLV_MISC:   sel_misc   <= 1'b1;
                                default: ;
                            endcase
                            state <= ST_MMIO;
                        end else begin
                            // Unmapped address: complete cleanly without hanging & report to diagnostics
                            if ((win_master == M_CPU) || (win_master == M_ICACHE)) begin
                                dbg_unmapped_acc  <= 1'b1;
                                dbg_unmapped_we   <= m_we;
                                dbg_unmapped_addr <= m_addr;
                            end
                            state <= ST_ZERO_RET;
                        end
                    end
                end

                ST_SDRAM_WAIT: begin
                    if (sdram_rvalid) begin
                        if (lat_lcd_fill) begin
                            lcd_buf[sdram_rword_idx] <= sdram_rdata;
                        end
                        if ((lat_master != M_DL) && !lat_we && (sdram_rword_idx == lat_sdram_word[1:0])) begin
                            lat_rdata <= extract_rdata(sdram_rdata, lat_size, lat_addr_lo);
                        end
                    end
                    if (sdram_ready) begin
                        sdram_req <= 1'b0;
                        if (lat_lcd_fill) begin
                            lcd_buf_valid <= 1'b1;
                            lcd_buf_tag   <= lat_sdram_word[23:2];
                            lat_lcd_fill  <= 1'b0;
                        end
                        if ((lat_master == M_DL) || lat_we) begin
                            lat_rdata <= 32'h0000_0000;
                        end
                        // Post-commit snoop invalidation to I-Cache & D-Cache on M_DL / M_DMA SDRAM writes
                        if ((lat_master == M_DL) || ((lat_master == M_DMA) && lat_we)) begin
                            bus_snoop_valid <= 1'b1;
                            bus_snoop_line  <= lat_sdram_word[11:2]; // sdram_word[13:4]
                        end
                        done_r <= 1'b1;
                        state  <= ST_IDLE;
                    end
                end

                ST_STUB_WAIT: begin
                    state <= ST_STUB_LATCH;
                end

                ST_STUB_LATCH: begin
                    lat_rdata <= extract_rdata(stub_rom_rdata, lat_size, lat_addr_lo);
                    done_r    <= 1'b1;
                    state     <= ST_IDLE;
                end

                ST_IRAM_LATCH: begin
                    lat_rdata <= extract_rdata(iram_rdata, lat_size, lat_addr_lo);
                    done_r    <= 1'b1;
                    state     <= ST_IDLE;
                end

                ST_MMIO: begin
                    state <= ST_MMIO_LATCH;
                end

                ST_MMIO_LATCH: begin
                    lat_rdata <= lat_we ? 32'h0000_0000 : extract_rdata(mmio_mux_rdata, lat_size, lat_addr_lo);
                    done_r    <= 1'b1;
                    state     <= ST_IDLE;
                end

                ST_SMC_WAIT: begin
                    if (smc_ready) begin
                        smc_req   <= 1'b0;
                        lat_rdata <= {24'd0, smc_rdata};
                        done_r    <= 1'b1;
                        state     <= ST_IDLE;
                    end
                end

                ST_LCD_HIT: begin
                    lat_rdata <= lcd_buf[lat_sdram_word[1:0]];
                    done_r    <= 1'b1;
                    state     <= ST_IDLE;
                end

                ST_ZERO_RET: begin
                    lat_rdata <= 32'h0000_0000;
                    done_r    <= 1'b1;
                    state     <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
