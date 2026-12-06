// gp32_dcache.sv — Dedicated 16 KB 1-Cycle Byte-Enabled Harvard Data Cache + 4-Entry Posted Write FIFO
// Organization: 1024 lines x 16 bytes (4 words/line) = 4 x (4096 x 8-bit) M10K data + 1024 x 13-bit SDP M10K tag
// Features:
//   - 1-cycle load hit throughput + 1-cycle store-to-load bypass (immune to M10K SDP RW collision)
//   - 1-cycle write-through hit update + 4-entry posted write FIFO draining in background to SDRAM
//   - Strict memory ordering: drains posted write FIFO before any read-miss fill or MMIO/IRAM/SMC access
//   - Hardware snoop invalidation output to gp32_icache (self-modifying code coherence)
//   - Hardware snoop invalidation input from s3c2400_bus (DMA / ioctl SDRAM write coherence)
`timescale 1ns/1ps

module gp32_dcache (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        cfg_ram_32mb,
    input  logic        bios_loaded,
    input  logic        cache_flush,
    input  logic        cache_flush_mva,
    input  logic [7:0]  cache_flush_mva_lo,

    // CPU Data Port (strictly registered from gp32_arm9 EX/MEM stage)
    input  logic        d_req,
    input  logic        d_we,
    input  logic [1:0]  d_size,           // 00=8b, 01=16b, 10=32b
    input  logic [31:0] d_addr,
    input  logic [31:0] d_wdata,
    input  logic        d_force_nc,       // 1 = MMU page C=0 (non-cacheable reads/writes)
    input  logic        d_allow_buf,      // 1 = MMU page B=1 or MMU off (allow posted write FIFO for C=0,B=1)
    input  logic        d_adv,            // 1 = MEM->WB advancing (latch new request)
    output logic [31:0] d_rdata,
    output logic        d_ready,
    output logic        wfifo_empty_out,  // 1 = posted write FIFO drained to SDRAM (for MMU walk coherence)

    // Snoop Invalidation Output to gp32_icache (1-cycle pulse on CPU SDRAM write)
    output logic        d_snoop_valid,
    output logic [9:0]  d_snoop_line,

    // Snoop Invalidation Input from s3c2400_bus (M_DL / M_DMA SDRAM writes)
    input  logic        bus_snoop_valid,
    input  logic [9:0]  bus_snoop_line,

    // Bus Refill / Posted Write / Non-Cacheable Port (to s3c2400_bus M_DCACHE)
    output logic        dc_bus_req,
    output logic        dc_bus_burst,     // 1 = 16-byte BL=8 read fill, 0 = single read/write
    output logic        dc_bus_we,
    output logic [1:0]  dc_bus_size,
    output logic [3:0]  dc_bus_be_ov,     // Non-zero = pre-aligned 32-bit coalesced write byte enables
    output logic [31:0] dc_bus_addr,
    output logic [31:0] dc_bus_wdata,
    input  logic        dc_fill_valid,    // 1-cycle pulse per streamed SDRAM word (0..3)
    input  logic [1:0]  dc_fill_word_idx,
    input  logic [31:0] dc_fill_data,
    input  logic [31:0] dc_bus_rdata,     // Single-word non-cacheable return data
    input  logic        dc_bus_ready      // 1-cycle completion pulse
);

    // =========================================================================
    // Byte-Enabled M10K Cache Storage (Simple Dual-Port: Port A = Read, Port B = Write)
    // =========================================================================
    (* ramstyle = "M10K" *) logic [7:0]  dc_b0  [0:4095]; // 4 KB (4 M10K)
    (* ramstyle = "M10K" *) logic [7:0]  dc_b1  [0:4095]; // 4 KB (4 M10K)
    (* ramstyle = "M10K" *) logic [7:0]  dc_b2  [0:4095]; // 4 KB (4 M10K)
    (* ramstyle = "M10K" *) logic [7:0]  dc_b3  [0:4095]; // 4 KB (4 M10K)
    (* ramstyle = "M10K" *) logic [12:0] dc_tag [0:511];  // 512 x 32B ARM920T lines: [12]=valid, [11:0]=sdram_word[25:14]

    logic [11:0] rd_data_addr;
    logic [8:0]  rd_tag_addr;
    logic [31:0] dc_data_q;
    logic [12:0] dc_tag_q;

    logic [3:0]  wr_data_be;
    logic [11:0] wr_data_addr;
    logic [31:0] wr_data_din;

    logic        wr_tag_we;
    logic [8:0]  wr_tag_addr;
    logic [12:0] wr_tag_din;

    always_ff @(posedge clk_sys) begin
        if (wr_data_be[0]) dc_b0[wr_data_addr] <= wr_data_din[7:0];
        if (wr_data_be[1]) dc_b1[wr_data_addr] <= wr_data_din[15:8];
        if (wr_data_be[2]) dc_b2[wr_data_addr] <= wr_data_din[23:16];
        if (wr_data_be[3]) dc_b3[wr_data_addr] <= wr_data_din[31:24];
        dc_data_q[7:0]   <= dc_b0[rd_data_addr];
        dc_data_q[15:8]  <= dc_b1[rd_data_addr];
        dc_data_q[23:16] <= dc_b2[rd_data_addr];
        dc_data_q[31:24] <= dc_b3[rd_data_addr];
    end

    always_ff @(posedge clk_sys) begin
        if (wr_tag_we) dc_tag[wr_tag_addr] <= wr_tag_din;
        dc_tag_q <= dc_tag[rd_tag_addr];
    end

    // =========================================================================
    // Incoming Address Decode & Byte-Lane Formatting
    // (Only 7-bit cur_is_sdram is computed before FF; 13-bit lat_is_bios, lat_cacheable,
    //  and lat_tag derive from registered lat_addr -> cuts ~1.2 ns off u_mmu -> u_dcache!)
    // =========================================================================
    logic        cur_is_sdram;
    logic        cur_addr_hi_z;
    logic [3:0]  cur_be;
    logic [31:0] cur_wdata32;

    always_comb begin
        cur_is_sdram  = (d_addr[31:25] == 7'b0000_110);
        cur_addr_hi_z = (d_addr[31:25] == 7'd0);

        cur_be      = 4'b1111;
        cur_wdata32 = d_wdata;
        case (d_size)
            2'b00: begin
                cur_be      = 4'b0001 << d_addr[1:0];
                cur_wdata32 = {4{d_wdata[7:0]}};
            end
            2'b01: begin
                cur_be      = d_addr[1] ? 4'b1100 : 4'b0011;
                cur_wdata32 = {2{d_wdata[15:0]}};
            end
            default: begin
                cur_be      = 4'b1111;
                cur_wdata32 = d_wdata;
            end
        endcase
    end

    // =========================================================================
    // 8-Entry Coalescing Posted Write FIFO (Drains Cacheable SDRAM Writes in Background)
    // Merges consecutive byte/halfword/word writes to the same 32-bit word (2x-4x faster 16bpp/8bpp blits!)
    // =========================================================================
    logic [31:2] wfifo_waddr [0:7];
    logic [3:0]  wfifo_be    [0:7];
    logic [31:0] wfifo_data  [0:7];
    logic [2:0]  wfifo_head;
    logic [2:0]  wfifo_tail;
    logic [3:0]  wfifo_cnt;
    logic [31:2] wfifo_last_waddr; // Registered copy of wfifo_waddr[tail-1] for 100 MHz timing
    logic [31:2] wfifo_head_waddr; // Registered head outputs (removes 8:1 mux from u_bus critical path!)
    logic [3:0]  wfifo_head_be;
    logic [31:0] wfifo_head_data;

    logic        wfifo_empty;
    logic        wfifo_full;
    logic [2:0]  wfifo_last;
    logic        wfifo_can_merge;
    assign wfifo_empty     = (wfifo_cnt == 4'd0);
    assign wfifo_full      = (wfifo_cnt == 4'd8);
    assign wfifo_last      = wfifo_tail - 3'd1;

    // =========================================================================
    // 1-Cycle Store-to-Load Bypass Register (Resolves M10K SDP RW Hazard)
    // Pre-registered lat_byp_be eliminates 12-bit comparator from d_rdata critical path!
    // =========================================================================
    logic [3:0]  lat_byp_be;
    logic [31:0] byp_data;

    // =========================================================================
    // Main FSM & Registered Lookup State
    // =========================================================================
    typedef enum logic [1:0] {
        DC_IDLE    = 2'd0,
        DC_FILL    = 2'd1,
        DC_NC_WAIT = 2'd2,
        DC_DONE    = 2'd3
    } dc_state_t;

    dc_state_t   state;
    logic        lat_req;
    logic        lat_we;
    logic        lat_is_sdram;
    logic        lat_addr_hi_z;
    logic        lat_allow_buf;
    logic        lat_mmu_nc;
    logic        lat_can_post;
    logic        lat_snoop_killed;
    logic [1:0]  lat_size;
    logic [31:0] lat_addr;
    logic [31:0] lat_wdata_raw;
    logic [31:0] lat_wdata32;
    logic [3:0]  lat_be;
    logic [8:0]  lat_line;       // 512 x 32-byte ARM920T lines = d_addr[13:5]
    logic [2:0]  lat_word_off;   // 8 words per 32-byte line = d_addr[4:2]

    logic        lat_is_bios;
    logic        lat_cacheable;
    logic        lat_bufferable;
    logic [11:0] lat_tag;

    logic [31:0] fill_target_word;
    logic        fill_snooped;
    logic        fill_half;      // 0 = lower 16B burst (words 0..3), 1 = upper 16B burst (words 4..7)

    // Full (512-cyc) / 4-cycle MVA color-alias invalidation sweep
    logic        inv_busy;
    logic        inv_full;
    logic [8:0]  inv_idx;
    logic        prev_cfg_ram_32mb;
    logic        prev_bios_loaded;
    logic        unused_dc_bits;
    assign unused_dc_bits = &{1'b0, lat_bufferable, bus_snoop_line[0], cache_flush_mva_lo[0]};

    // 1-entry pending bus snoop buffer (in case bus_snoop_valid collides with DC_FILL completion)
    logic        pend_snoop_v;
    logic [8:0]  pend_snoop_line;

    logic        snoop_hit_lat;
    logic        snoop_hit_cur;
    logic        tag_hit;
    logic        store_accept;
    logic        bios_wr_nop;
    logic        load_hit;
    logic        accept_new;
    logic        wfifo_push;
    logic        wfifo_pop;
    logic        d_snoop_next;
    logic [31:0] load_merged_data;
    logic        fill_uses_portb;

    always_comb begin
        // 1-LUT lat_is_bios using pre-registered lat_addr_hi_z (cuts ~1.1 ns off lat_addr -> d_ready -> u_regfile!)
        lat_is_bios    = lat_addr_hi_z && (lat_addr[24:19] == 6'd0);
        // PIPT D-Cache is write-through + hardware-snooped on M_DMA/M_DL SDRAM writes
        lat_cacheable  = lat_is_sdram || (!lat_mmu_nc && lat_is_bios && bios_loaded && !lat_we);
        // ARM920T B=1 (Bufferable) attribute tracked for telemetry/MMU tests
        lat_bufferable = lat_allow_buf && lat_is_sdram;
        if (lat_is_bios) begin
            lat_tag = cfg_ram_32mb ? {7'b100_0000, lat_addr[18:14]} : {7'b001_0000, lat_addr[18:14]};
        end else begin
            lat_tag = cfg_ram_32mb ? {1'b0, lat_addr[24:14]} : {3'b000, lat_addr[22:14]};
        end

        snoop_hit_lat = (bus_snoop_valid && (bus_snoop_line[9:1] == lat_line))
                     || (pend_snoop_v    && (pend_snoop_line == lat_line));

        fill_uses_portb = (state == DC_FILL) && fill_half && dc_bus_ready;
        // Compare against registered wfifo_last_waddr (zero 8:1 mux in critical path!)
        wfifo_can_merge = (wfifo_cnt >= 4'd2) && (wfifo_last_waddr == lat_addr[31:2]);

        tag_hit = lat_req && !inv_busy
               && dc_tag_q[12] && (dc_tag_q[11:0] == lat_tag)
               && !snoop_hit_lat && !lat_snoop_killed;

        load_hit     = (state == DC_IDLE) && !lat_we && lat_cacheable && tag_hit;
        bios_wr_nop  = (state == DC_IDLE) && lat_req && lat_we && lat_is_bios;
        // Pre-registered lat_can_post = (cacheable || bufferable) && is_sdram keeps d_ready razor-fast!
        store_accept = (state == DC_IDLE) && lat_req && lat_we && lat_can_post && !wfifo_full && !inv_busy;

        // Merge 1-cycle store-to-load bypass over M10K read data (pure FF select -> zero comparator in d_rdata!)
        load_merged_data[7:0]   = lat_byp_be[0] ? byp_data[7:0]   : dc_data_q[7:0];
        load_merged_data[15:8]  = lat_byp_be[1] ? byp_data[15:8]  : dc_data_q[15:8];
        load_merged_data[23:16] = lat_byp_be[2] ? byp_data[23:16] : dc_data_q[23:16];
        load_merged_data[31:24] = lat_byp_be[3] ? byp_data[31:24] : dc_data_q[31:24];

        // CPU output handshake (strictly independent of d_adv and d_addr)
        d_ready = 1'b0;
        d_rdata = load_merged_data;

        case (state)
            DC_IDLE: begin
                if (!lat_req || load_hit || store_accept || bios_wr_nop) begin
                    d_ready = 1'b1;
                end else begin
                    d_ready = 1'b0;
                end
            end
            DC_DONE: begin
                d_ready = 1'b1;
                d_rdata = fill_target_word;
            end
            default: begin
                d_ready = 1'b0;
                d_rdata = fill_target_word;
            end
        endcase
    end

    always_comb begin
        snoop_hit_cur = (bus_snoop_valid && (bus_snoop_line[9:1] == d_addr[13:5]))
                     || (pend_snoop_v    && (pend_snoop_line == d_addr[13:5]));

        accept_new = d_adv && d_ready;

        // Posted Write FIFO push / pop (coalescing merge does not allocate a new slot!)
        wfifo_push = store_accept && !wfifo_can_merge;
        wfifo_pop  = (state == DC_IDLE) && !wfifo_empty && dc_bus_ready;

        // Next-cycle registered snoop pulse to gp32_icache (decouples D-Cache from I-Cache 80 MHz critical path)
        d_snoop_next    = store_accept || ((state == DC_NC_WAIT) && lat_we && lat_is_sdram && dc_bus_ready);
        wfifo_empty_out = wfifo_empty;

        // M10K Port A read address (d_addr[13:2] is identical for BIOS & SDRAM!)
        rd_data_addr = accept_new ? d_addr[13:2] : {lat_line, lat_word_off};
        rd_tag_addr  = accept_new ? d_addr[13:5] : lat_line;

        // M10K Port B data write: keep wr_data_addr decoupled from tag_hit for 100 MHz M10K timing!
        wr_data_be   = 4'b0000;
        wr_data_addr = (state == DC_FILL) ? {lat_line, fill_half, dc_fill_word_idx} : {lat_line, lat_word_off};
        wr_data_din  = (state == DC_FILL) ? dc_fill_data : lat_wdata32;

        if ((state == DC_FILL) && dc_fill_valid) begin
            wr_data_be = 4'b1111;
        end else if (store_accept && tag_hit) begin
            wr_data_be = lat_be;
        end

        // M10K Port B tag write priority: inv_busy > fill completion > bus snoop invalidation
        wr_tag_we   = 1'b0;
        wr_tag_addr = 9'd0;
        wr_tag_din  = 13'd0;

        if (inv_busy) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = inv_idx;
            wr_tag_din  = 13'd0;
        end else if (fill_uses_portb) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = lat_line;
            wr_tag_din  = (fill_snooped || snoop_hit_lat) ? 13'd0 : {1'b1, lat_tag};
        end else if (pend_snoop_v) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = pend_snoop_line;
            wr_tag_din  = 13'd0;
        end else if (bus_snoop_valid) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = bus_snoop_line[9:1];
            wr_tag_din  = 13'd0;
        end

        // Bus Port Drive (Background Posted Write FIFO drain vs 2-Phase 32B Fill vs Non-Cacheable)
        dc_bus_req   = 1'b0;
        dc_bus_burst = 1'b0;
        dc_bus_we    = 1'b0;
        dc_bus_size  = 2'b10;
        dc_bus_be_ov = 4'b0000;
        dc_bus_addr  = 32'd0;
        dc_bus_wdata = 32'd0;

        case (state)
            DC_IDLE: begin
                if (!wfifo_empty) begin
                    dc_bus_req   = 1'b1;
                    dc_bus_burst = 1'b0;
                    dc_bus_we    = 1'b1;
                    dc_bus_size  = 2'b10;
                    dc_bus_be_ov = wfifo_head_be;
                    dc_bus_addr  = {wfifo_head_waddr, 2'b00};
                    dc_bus_wdata = wfifo_head_data;
                end
            end
            DC_FILL: begin
                dc_bus_req   = 1'b1;
                dc_bus_burst = 1'b1;
                dc_bus_we    = 1'b0;
                dc_bus_size  = 2'b10;
                dc_bus_be_ov = 4'b0000;
                dc_bus_addr  = {lat_addr[31:5], fill_half, 4'b0000};
                dc_bus_wdata = 32'd0;
            end
            DC_NC_WAIT: begin
                dc_bus_req   = 1'b1;
                dc_bus_burst = 1'b0;
                dc_bus_we    = lat_we;
                dc_bus_size  = lat_size;
                dc_bus_be_ov = 4'b0000;
                dc_bus_addr  = lat_addr;
                dc_bus_wdata = lat_wdata_raw;
            end
            default: ;
        endcase
    end

    integer fi;
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            state             <= DC_IDLE;
            lat_req           <= 1'b0;
            lat_we            <= 1'b0;
            lat_is_sdram      <= 1'b0;
            lat_addr_hi_z     <= 1'b0;
            lat_allow_buf     <= 1'b0;
            lat_mmu_nc        <= 1'b0;
            lat_can_post      <= 1'b0;
            lat_snoop_killed  <= 1'b0;
            lat_size          <= 2'b10;
            lat_addr          <= 32'd0;
            lat_wdata_raw     <= 32'd0;
            lat_wdata32       <= 32'd0;
            lat_be            <= 4'b1111;
            lat_line          <= 9'd0;
            lat_word_off      <= 3'd0;
            fill_target_word  <= 32'd0;
            fill_snooped      <= 1'b0;
            fill_half         <= 1'b0;
            inv_busy          <= 1'b1;
            inv_full          <= 1'b1;
            inv_idx           <= 9'd0;
            prev_cfg_ram_32mb <= cfg_ram_32mb;
            prev_bios_loaded  <= bios_loaded;
            pend_snoop_v      <= 1'b0;
            pend_snoop_line   <= 9'd0;
            lat_byp_be        <= 4'd0;
            byp_data          <= 32'd0;
            d_snoop_valid     <= 1'b0;
            d_snoop_line      <= 10'd0;
            wfifo_head        <= 3'd0;
            wfifo_tail        <= 3'd0;
            wfifo_cnt         <= 4'd0;
            wfifo_last_waddr  <= 30'd0;
            wfifo_head_waddr  <= 30'd0;
            wfifo_head_be     <= 4'd0;
            wfifo_head_data   <= 32'd0;
            for (fi = 0; fi < 8; fi = fi + 1) begin
                wfifo_waddr[fi] <= 30'd0;
                wfifo_be[fi]    <= 4'd0;
                wfifo_data[fi]  <= 32'd0;
            end
        end else begin
            prev_cfg_ram_32mb <= cfg_ram_32mb;
            prev_bios_loaded  <= bios_loaded;
            d_snoop_valid     <= d_snoop_next;
            d_snoop_line      <= {lat_line, lat_word_off[2]};

            // Full (512-cyc) / 4-cycle MVA color-alias invalidation trigger
            if (cache_flush || (cfg_ram_32mb != prev_cfg_ram_32mb) || (bios_loaded != prev_bios_loaded)) begin
                inv_busy     <= 1'b1;
                inv_full     <= 1'b1;
                inv_idx      <= 9'd0;
                pend_snoop_v <= 1'b0;
            end else if (cache_flush_mva && !(inv_busy && inv_full)) begin
                inv_busy     <= 1'b1;
                inv_full     <= 1'b0;
                inv_idx      <= {2'b00, cache_flush_mva_lo[7:1]};
            end else if (inv_busy) begin
                if (inv_full) begin
                    if (inv_idx == 9'd511) inv_busy <= 1'b0;
                    else                   inv_idx  <= inv_idx + 9'd1;
                end else begin
                    if (inv_idx[8:7] == 2'b11) inv_busy <= 1'b0;
                    else                       inv_idx  <= {inv_idx[8:7] + 2'd1, inv_idx[6:0]};
                end
            end else begin
                // Manage 1-entry pending snoop buffer
                if (fill_uses_portb) begin
                    if (bus_snoop_valid) begin
                        pend_snoop_v    <= 1'b1;
                        pend_snoop_line <= bus_snoop_line[9:1];
                    end
                end else if (pend_snoop_v) begin
                    if (bus_snoop_valid) begin
                        pend_snoop_v    <= 1'b1;
                        pend_snoop_line <= bus_snoop_line[9:1];
                    end else begin
                        pend_snoop_v <= 1'b0;
                    end
                end
            end

            // Posted Write FIFO coalescing merge / push / pop + registered head outputs
            if (store_accept && wfifo_can_merge) begin
                wfifo_be[wfifo_last] <= wfifo_be[wfifo_last] | lat_be;
                if (lat_be[0]) wfifo_data[wfifo_last][7:0]   <= lat_wdata32[7:0];
                if (lat_be[1]) wfifo_data[wfifo_last][15:8]  <= lat_wdata32[15:8];
                if (lat_be[2]) wfifo_data[wfifo_last][23:16] <= lat_wdata32[23:16];
                if (lat_be[3]) wfifo_data[wfifo_last][31:24] <= lat_wdata32[31:24];
            end else if (wfifo_push) begin
                wfifo_waddr[wfifo_tail] <= lat_addr[31:2];
                wfifo_be[wfifo_tail]    <= lat_be;
                wfifo_data[wfifo_tail]  <= lat_wdata32;
                wfifo_last_waddr        <= lat_addr[31:2];
                wfifo_tail              <= wfifo_tail + 3'd1;
            end
            if (wfifo_pop) begin
                wfifo_head <= wfifo_head + 3'd1;
            end
            // Maintain registered head outputs (0-cycle latency to s3c2400_bus, zero 8:1 mux!)
            if (wfifo_push && (wfifo_empty || (wfifo_pop && (wfifo_cnt == 4'd1)))) begin
                wfifo_head_waddr <= lat_addr[31:2];
                wfifo_head_be    <= lat_be;
                wfifo_head_data  <= lat_wdata32;
            end else if (wfifo_pop && (wfifo_cnt >= 4'd2)) begin
                wfifo_head_waddr <= wfifo_waddr[wfifo_head + 3'd1];
                if (store_accept && wfifo_can_merge && (wfifo_cnt == 4'd2)) begin
                    wfifo_head_be          <= wfifo_be[wfifo_head + 3'd1] | lat_be;
                    wfifo_head_data[7:0]   <= lat_be[0] ? lat_wdata32[7:0]   : wfifo_data[wfifo_head + 3'd1][7:0];
                    wfifo_head_data[15:8]  <= lat_be[1] ? lat_wdata32[15:8]  : wfifo_data[wfifo_head + 3'd1][15:8];
                    wfifo_head_data[23:16] <= lat_be[2] ? lat_wdata32[23:16] : wfifo_data[wfifo_head + 3'd1][23:16];
                    wfifo_head_data[31:24] <= lat_be[3] ? lat_wdata32[31:24] : wfifo_data[wfifo_head + 3'd1][31:24];
                end else begin
                    wfifo_head_be   <= wfifo_be[wfifo_head + 3'd1];
                    wfifo_head_data <= wfifo_data[wfifo_head + 3'd1];
                end
            end
            case ({wfifo_push, wfifo_pop})
                2'b10:   wfifo_cnt <= wfifo_cnt + 4'd1;
                2'b01:   wfifo_cnt <= wfifo_cnt - 4'd1;
                default: ;
            endcase

            // 1-Cycle Store-to-Load Bypass Update (pre-registered against next word address!)
            if (cache_flush || (cfg_ram_32mb != prev_cfg_ram_32mb) || (bios_loaded != prev_bios_loaded)
                || (cache_flush_mva && !(inv_busy && inv_full))) begin
                lat_byp_be <= 4'b0000;
            end else if (store_accept && tag_hit) begin
                lat_byp_be <= (!accept_new || (d_addr[13:2] == {lat_line, lat_word_off})) ? lat_be : 4'b0000;
                byp_data   <= lat_wdata32;
            end else if (accept_new || (state == DC_FILL)) begin
                lat_byp_be <= 4'b0000;
            end else if (bus_snoop_valid && (|lat_byp_be) && (lat_line == bus_snoop_line[9:1])) begin
                lat_byp_be <= 4'b0000;
            end

            // Main FSM
            case (state)
                DC_IDLE: begin
                    if (accept_new) begin
                        lat_req          <= d_req;
                        lat_we           <= d_we;
                        lat_is_sdram     <= cur_is_sdram;
                        lat_addr_hi_z    <= cur_addr_hi_z;
                        lat_allow_buf    <= d_allow_buf;
                        lat_mmu_nc       <= d_force_nc;
                        // All SDRAM writes (including GP32 BIOS C=0,B=0 NCNB framebuffers) safely post &
                        // coalesce in wfifo because DC_IDLE strictly drains wfifo_empty before every NC read,
                        // cache-miss fill, MMIO access (LCD flip/DMA/INTC/SMC), and MMU page-table walk!
                        lat_can_post     <= cur_is_sdram;
                        lat_snoop_killed <= snoop_hit_cur;
                        lat_size         <= d_size;
                        lat_addr         <= d_addr;
                        lat_wdata_raw    <= d_wdata;
                        lat_wdata32      <= cur_wdata32;
                        lat_be           <= cur_be;
                        lat_line         <= d_addr[13:5];
                        lat_word_off     <= d_addr[4:2];
                    end else if (lat_req) begin
                        if (snoop_hit_lat) lat_snoop_killed <= 1'b1;

                        // Wait for posted write FIFO to drain completely before any miss fill or non-cacheable access
                        if (!lat_we && lat_cacheable && !tag_hit) begin
                            if (!inv_busy && wfifo_empty) begin
                                fill_snooped <= 1'b0;
                                fill_half    <= 1'b0;
                                state        <= DC_FILL;
                            end
                        end else if (!lat_cacheable && !(lat_we && lat_can_post) && !(lat_we && lat_is_bios)) begin
                            if (wfifo_empty) begin
                                state <= DC_NC_WAIT;
                            end
                        end
                    end
                end

                DC_FILL: begin
                    if (snoop_hit_lat || cache_flush || cache_flush_mva || (cfg_ram_32mb != prev_cfg_ram_32mb) || (bios_loaded != prev_bios_loaded)) begin
                        fill_snooped <= 1'b1;
                    end
                    if (dc_fill_valid && ({fill_half, dc_fill_word_idx} == lat_word_off)) begin
                        fill_target_word <= dc_fill_data;
                    end
                    if (dc_bus_ready) begin
                        if (!fill_half) begin
                            fill_half <= 1'b1;
                        end else begin
                            state <= DC_DONE;
                        end
                    end
                end

                DC_NC_WAIT: begin
                    if (dc_bus_ready) begin
                        // Replicate narrow non-cacheable read data across all byte/halfword lanes
                        // so gp32_arm9's format_load_data extracts the exact lane at any lat_addr[1:0]
                        case (lat_size)
                            2'b00:   fill_target_word <= {4{dc_bus_rdata[7:0]}};
                            2'b01:   fill_target_word <= {2{dc_bus_rdata[15:0]}};
                            default: fill_target_word <= dc_bus_rdata;
                        endcase
                        state <= DC_DONE;
                    end
                end

                DC_DONE: begin
                    if (accept_new) begin
                        state            <= DC_IDLE;
                        lat_req          <= d_req;
                        lat_we           <= d_we;
                        lat_is_sdram     <= cur_is_sdram;
                        lat_addr_hi_z    <= cur_addr_hi_z;
                        lat_allow_buf    <= d_allow_buf;
                        lat_mmu_nc       <= d_force_nc;
                        // All SDRAM writes (including GP32 BIOS C=0,B=0 NCNB framebuffers) safely post &
                        // coalesce in wfifo because DC_IDLE strictly drains wfifo_empty before every NC read,
                        // cache-miss fill, MMIO access (LCD flip/DMA/INTC/SMC), and MMU page-table walk!
                        lat_can_post     <= cur_is_sdram;
                        lat_snoop_killed <= snoop_hit_cur;
                        lat_size         <= d_size;
                        lat_addr         <= d_addr;
                        lat_wdata_raw    <= d_wdata;
                        lat_wdata32      <= cur_wdata32;
                        lat_be           <= cur_be;
                        lat_line         <= d_addr[13:5];
                        lat_word_off     <= d_addr[4:2];
                    end
                end
            endcase
        end
    end

endmodule
