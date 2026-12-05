// gp32_icache.sv — Dedicated 16 KB 1-Cycle Direct-Mapped Harvard Instruction Cache
// Organization: 1024 lines x 16 bytes (4 words/line) = 4096 x 32-bit M10K data + 1024 x 13-bit SDP M10K tag
// Features:
//   - 1-cycle hit throughput (1.0 insn/cycle sustained to gp32_arm9)
//   - 1-cycle local gp32_boot_stub_rom fast path when bios_loaded == 0
//   - 4-word (16-byte) BL=8 SDRAM burst line fills via s3c2400_bus M_ICACHE port
//   - Non-cacheable 1-word bypass for code executing from 4 KB IRAM (0x4000_0000)
//   - Hardware snoop invalidation from CPU D-Cache stores and DMA/ioctl SDRAM writes
`timescale 1ns/1ps

module gp32_icache (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        cfg_ram_32mb,
    input  logic        bios_loaded,
    input  logic        cache_flush,
    input  logic        cache_flush_mva,
    input  logic [7:0]  cache_flush_mva_lo,

    // CPU Instruction Port (from gp32_arm9 / gp32_arm9_mmu)
    input  logic        i_req,
    input  logic        i_lookup_en,      // Early BRAM read-addr enable (excludes MMU uTLB hit compare)
    input  logic [31:0] i_addr,           // Word-aligned fetch address
    output logic [31:0] i_rdata,
    output logic        i_ready,

    // Snoop Invalidation Inputs (10-bit 16-byte line index = sdram_word[13:4])
    input  logic        d_snoop_valid,    // From gp32_dcache on CPU SDRAM write
    input  logic [9:0]  d_snoop_line,
    input  logic        bus_snoop_valid,  // From s3c2400_bus on M_DL / M_DMA SDRAM write
    input  logic [9:0]  bus_snoop_line,

    // Bus Refill / Non-Cacheable Port (to s3c2400_bus M_ICACHE)
    output logic        ic_bus_req,
    output logic        ic_bus_burst,     // 1 = 16-byte BL=8 cacheable fill, 0 = single non-cacheable read
    output logic [31:0] ic_bus_addr,
    input  logic        ic_fill_valid,    // 1-cycle pulse per streamed SDRAM word (0..3)
    input  logic [1:0]  ic_fill_word_idx,
    input  logic [31:0] ic_fill_data,
    input  logic [31:0] ic_bus_rdata,     // Single-word non-cacheable return data
    input  logic        ic_bus_ready      // 1-cycle completion pulse
);

    // =========================================================================
    // Local 1 KB Boot Stub ROM (1-cycle hit at 0x0000_0000 when !bios_loaded)
    // =========================================================================
    logic [7:0]  stub_rom_addr;
    logic [31:0] stub_rom_rdata;

    gp32_boot_stub_rom u_ic_boot_stub_rom (
        .clk_sys (clk_sys),
        .addr    (stub_rom_addr),
        .rdata   (stub_rom_rdata)
    );

    // =========================================================================
    // M10K Cache Storage (Simple Dual-Port: Port A = Read, Port B = Write)
    // =========================================================================
    (* ramstyle = "M10K" *) logic [31:0] ic_data [0:4095]; // 16 KB (16 M10K)
    (* ramstyle = "M10K" *) logic [12:0] ic_tag  [0:1023]; // [12]=valid, [11:0]=sdram_word[25:14] (2 M10K)

    logic [11:0] rd_data_addr;
    logic [9:0]  rd_tag_addr;
    logic [31:0] ic_data_q;
    logic [12:0] ic_tag_q;

    logic        wr_data_we;
    logic [11:0] wr_data_addr;
    logic [31:0] wr_data_din;

    logic        wr_tag_we;
    logic [9:0]  wr_tag_addr;
    logic [12:0] wr_tag_din;

    always_ff @(posedge clk_sys) begin
        if (wr_data_we) ic_data[wr_data_addr] <= wr_data_din;
        ic_data_q <= ic_data[rd_data_addr];
    end

    always_ff @(posedge clk_sys) begin
        if (wr_tag_we) ic_tag[wr_tag_addr] <= wr_tag_din;
        ic_tag_q <= ic_tag[rd_tag_addr];
    end

    // =========================================================================
    // Address Classification & SDRAM Word Address Mapping (Matches s3c2400_bus)
    // =========================================================================
    logic        cur_is_bios;
    logic        cur_is_sdram;
    logic        cur_is_stub;
    logic        cur_cacheable;
    logic [25:2] cur_sdram_word;

    always_comb begin
        cur_is_bios   = (i_addr[31:19] == 13'h0000);
        cur_is_sdram  = (i_addr[31:25] == 7'b0000_110);
        cur_is_stub   = cur_is_bios && !bios_loaded;
        cur_cacheable = cur_is_sdram || (cur_is_bios && bios_loaded);

        if (cur_is_bios) begin
            cur_sdram_word = cfg_ram_32mb ? {7'b100_0000, i_addr[18:2]} : {7'b001_0000, i_addr[18:2]};
        end else begin
            cur_sdram_word = cfg_ram_32mb ? {1'b0, i_addr[24:2]} : {3'b000, i_addr[22:2]};
        end
    end

    // =========================================================================
    // FSM & Registered Lookup State
    // =========================================================================
    typedef enum logic [1:0] {
        IC_IDLE      = 2'd0,
        IC_FILL      = 2'd1,
        IC_NC_WAIT   = 2'd2,
        IC_FILL_DONE = 2'd3
    } ic_state_t;

    ic_state_t   state;
    logic        lat_valid;
    logic        lat_is_stub;
    logic        lat_cacheable;
    logic        lat_snoop_killed;
    logic [31:0] lat_addr;
    logic [11:0] lat_tag;
    logic [9:0]  lat_line;
    logic [1:0]  lat_word_off;

    logic [31:0] fill_target_word;
    logic        fill_snooped;

    // Full / 4-cycle MVA color-alias invalidation sweep (reset, cache_flush, or cfg_ram_32mb toggle)
    logic        inv_busy;
    logic        inv_full;
    logic [9:0]  inv_idx;
    logic        prev_cfg_ram_32mb;
    logic        prev_bios_loaded;

    // 2-entry snoop queue (handles simultaneous d_snoop + bus_snoop or collision with tag fill)
    logic        snoop_q0_v, snoop_q1_v;
    logic [9:0]  snoop_q0_line, snoop_q1_line;

    logic        snoop_hit_lat;
    logic        snoop_hit_cur;
    logic        fill_uses_portb;
    logic        cache_hit;
    logic        accept_new;
    logic        lookup_new;

    // Split response (i_ready/i_rdata) from request-accept (i_req/i_addr) to avoid event-sim delta loops
    always_comb begin
        // Check if any incoming or queued snoop matches the currently looked-up line
        snoop_hit_lat = (d_snoop_valid   && (d_snoop_line   == lat_line))
                     || (bus_snoop_valid && (bus_snoop_line == lat_line))
                     || (snoop_q0_v      && (snoop_q0_line  == lat_line))
                     || (snoop_q1_v      && (snoop_q1_line  == lat_line));

        fill_uses_portb = (state == IC_FILL) && ic_bus_ready;

        cache_hit = lat_valid && lat_cacheable && !inv_busy
                 && ic_tag_q[12] && (ic_tag_q[11:0] == lat_tag)
                 && !snoop_hit_lat && !lat_snoop_killed;

        // Output handshake (strictly independent of i_req and i_addr)
        i_ready = 1'b0;
        i_rdata = ic_data_q;

        case (state)
            IC_IDLE: begin
                if (!lat_valid) begin
                    // First cycle after reset: ready to accept initial i_addr
                    i_ready = 1'b1;
                    i_rdata = 32'd0;
                end else if (lat_is_stub) begin
                    i_ready = 1'b1;
                    i_rdata = stub_rom_rdata;
                end else if (cache_hit) begin
                    i_ready = 1'b1;
                    i_rdata = ic_data_q;
                end else begin
                    i_ready = 1'b0;
                end
            end
            IC_FILL_DONE: begin
                i_ready = 1'b1;
                i_rdata = fill_target_word;
            end
            default: begin
                i_ready = 1'b0;
                i_rdata = fill_target_word;
            end
        endcase
    end

    always_comb begin
        snoop_hit_cur = (d_snoop_valid   && (d_snoop_line   == cur_sdram_word[13:4]))
                     || (bus_snoop_valid && (bus_snoop_line == cur_sdram_word[13:4]))
                     || (snoop_q0_v      && (snoop_q0_line  == cur_sdram_word[13:4]))
                     || (snoop_q1_v      && (snoop_q1_line  == cur_sdram_word[13:4]));

        accept_new = i_req       && ((state == IC_FILL_DONE) || ((state == IC_IDLE) && (!lat_valid || lat_is_stub || cache_hit)));
        lookup_new = i_lookup_en && ((state == IC_FILL_DONE) || ((state == IC_IDLE) && (!lat_valid || lat_is_stub || cache_hit)));

        // M10K Port A read address (driven by early lookup_new so 20-bit uTLB compare stays off M10K addr!)
        rd_data_addr  = lookup_new ? cur_sdram_word[13:2] : {lat_line, lat_word_off};
        rd_tag_addr   = lookup_new ? cur_sdram_word[13:4] : lat_line;
        stub_rom_addr = (i_lookup_en && ((state == IC_FILL_DONE) || (state == IC_IDLE))) ? i_addr[9:2] : lat_addr[9:2];

        // M10K Port B data write (during BL=8 fill)
        wr_data_we   = (state == IC_FILL) && ic_fill_valid;
        wr_data_addr = {lat_line, ic_fill_word_idx};
        wr_data_din  = ic_fill_data;

        // M10K Port B tag write priority: inv_busy > fill completion > snoop invalidation
        wr_tag_we   = 1'b0;
        wr_tag_addr = 10'd0;
        wr_tag_din  = 13'd0;

        if (inv_busy) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = inv_idx;
            wr_tag_din  = 13'd0;
        end else if ((state == IC_FILL) && ic_bus_ready) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = lat_line;
            wr_tag_din  = (fill_snooped || snoop_hit_lat) ? 13'd0 : {1'b1, lat_tag};
        end else if (snoop_q0_v) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = snoop_q0_line;
            wr_tag_din  = 13'd0;
        end else if (d_snoop_valid) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = d_snoop_line;
            wr_tag_din  = 13'd0;
        end else if (bus_snoop_valid) begin
            wr_tag_we   = 1'b1;
            wr_tag_addr = bus_snoop_line;
            wr_tag_din  = 13'd0;
        end

        // Bus request outputs
        ic_bus_req   = (state == IC_FILL) || (state == IC_NC_WAIT);
        ic_bus_burst = (state == IC_FILL);
        ic_bus_addr  = (state == IC_FILL) ? {lat_addr[31:4], 4'b0000} : {lat_addr[31:2], 2'b00};
    end

    logic unused_ic_bits;
    assign unused_ic_bits = &{1'b0, i_addr[1:0], lat_addr[1:0]};

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            state             <= IC_IDLE;
            lat_valid         <= 1'b0;
            lat_is_stub       <= 1'b0;
            lat_cacheable     <= 1'b0;
            lat_snoop_killed  <= 1'b0;
            lat_addr          <= 32'd0;
            lat_tag           <= 12'd0;
            lat_line          <= 10'd0;
            lat_word_off      <= 2'd0;
            fill_target_word  <= 32'd0;
            fill_snooped      <= 1'b0;
            inv_busy          <= 1'b1;
            inv_full          <= 1'b1;
            inv_idx           <= 10'd0;
            prev_cfg_ram_32mb <= cfg_ram_32mb;
            prev_bios_loaded  <= bios_loaded;
            snoop_q0_v        <= 1'b0;
            snoop_q1_v        <= 1'b0;
            snoop_q0_line     <= 10'd0;
            snoop_q1_line     <= 10'd0;
        end else begin
            prev_cfg_ram_32mb <= cfg_ram_32mb;
            prev_bios_loaded  <= bios_loaded;

            // Full / 4-cycle MVA color-alias invalidation trigger
            if (cache_flush || (cfg_ram_32mb != prev_cfg_ram_32mb) || (bios_loaded != prev_bios_loaded)) begin
                inv_busy   <= 1'b1;
                inv_full   <= 1'b1;
                inv_idx    <= 10'd0;
                snoop_q0_v <= 1'b0;
                snoop_q1_v <= 1'b0;
            end else if (cache_flush_mva && !(inv_busy && inv_full)) begin
                inv_busy   <= 1'b1;
                inv_full   <= 1'b0;
                inv_idx    <= {2'b00, cache_flush_mva_lo};
            end else if (inv_busy) begin
                if (inv_full) begin
                    if (inv_idx == 10'd1023) inv_busy <= 1'b0;
                    else                     inv_idx  <= inv_idx + 10'd1;
                end else begin
                    if (inv_idx[9:8] == 2'b11) inv_busy <= 1'b0;
                    else                       inv_idx  <= {inv_idx[9:8] + 2'd1, inv_idx[7:0]};
                end
            end else begin
                // Manage 2-entry snoop queue when Port B is busy or both snoops arrive together
                if (!fill_uses_portb && snoop_q0_v) begin
                    // Pop q0 (just written on Port B), shift q1 -> q0
                    snoop_q0_v    <= snoop_q1_v;
                    snoop_q0_line <= snoop_q1_line;
                    snoop_q1_v    <= 1'b0;
                    // Enqueue any new incoming snoops
                    if (d_snoop_valid && bus_snoop_valid) begin
                        snoop_q0_v    <= 1'b1;
                        snoop_q0_line <= d_snoop_line;
                        snoop_q1_v    <= 1'b1;
                        snoop_q1_line <= bus_snoop_line;
                    end else if (d_snoop_valid) begin
                        if (snoop_q1_v) begin
                            snoop_q1_v    <= 1'b1;
                            snoop_q1_line <= d_snoop_line;
                        end else begin
                            snoop_q0_v    <= 1'b1;
                            snoop_q0_line <= d_snoop_line;
                        end
                    end else if (bus_snoop_valid) begin
                        if (snoop_q1_v) begin
                            snoop_q1_v    <= 1'b1;
                            snoop_q1_line <= bus_snoop_line;
                        end else begin
                            snoop_q0_v    <= 1'b1;
                            snoop_q0_line <= bus_snoop_line;
                        end
                    end
                end else if (fill_uses_portb) begin
                    // Port B occupied by fill tag write: buffer incoming snoops
                    if (d_snoop_valid && !snoop_q0_v) begin
                        snoop_q0_v    <= 1'b1;
                        snoop_q0_line <= d_snoop_line;
                        if (bus_snoop_valid) begin
                            snoop_q1_v    <= 1'b1;
                            snoop_q1_line <= bus_snoop_line;
                        end
                    end else if (d_snoop_valid) begin
                        snoop_q1_v    <= 1'b1;
                        snoop_q1_line <= d_snoop_line;
                    end else if (bus_snoop_valid) begin
                        if (!snoop_q0_v) begin
                            snoop_q0_v    <= 1'b1;
                            snoop_q0_line <= bus_snoop_line;
                        end else begin
                            snoop_q1_v    <= 1'b1;
                            snoop_q1_line <= bus_snoop_line;
                        end
                    end
                end else begin
                    // q0 was empty and Port B serviced d_snoop (if present) or bus_snoop (if only bus_snoop)
                    if (d_snoop_valid && bus_snoop_valid) begin
                        snoop_q0_v    <= 1'b1;
                        snoop_q0_line <= bus_snoop_line;
                    end
                end
            end

            // Main FSM
            case (state)
                IC_IDLE: begin
                    if (accept_new) begin
                        lat_valid        <= 1'b1;
                        lat_is_stub      <= cur_is_stub;
                        lat_cacheable    <= cur_cacheable;
                        lat_snoop_killed <= snoop_hit_cur;
                        lat_addr         <= i_addr;
                        lat_tag          <= cur_sdram_word[25:14];
                        lat_line         <= cur_sdram_word[13:4];
                        lat_word_off     <= cur_sdram_word[3:2];
                    end else if (lat_valid && !lat_is_stub && !cache_hit) begin
                        // Cache miss or non-cacheable fetch (wait if inv_busy still finishing)
                        if (!inv_busy) begin
                            fill_snooped <= 1'b0;
                            if (lat_cacheable) state <= IC_FILL;
                            else               state <= IC_NC_WAIT;
                        end
                    end else if (!i_req) begin
                        lat_valid <= 1'b0;
                    end
                end

                IC_FILL: begin
                    if (snoop_hit_lat || cache_flush || cache_flush_mva || (cfg_ram_32mb != prev_cfg_ram_32mb) || (bios_loaded != prev_bios_loaded)) begin
                        fill_snooped <= 1'b1;
                    end
                    if (ic_fill_valid && (ic_fill_word_idx == lat_word_off)) begin
                        fill_target_word <= ic_fill_data;
                    end
                    if (ic_bus_ready) begin
                        state <= IC_FILL_DONE;
                    end
                end

                IC_NC_WAIT: begin
                    if (ic_bus_ready) begin
                        fill_target_word <= ic_bus_rdata;
                        state            <= IC_FILL_DONE;
                    end
                end

                IC_FILL_DONE: begin
                    // On this edge, i_ready==1 was seen by CPU and M10K latched next i_addr (if i_req)
                    state <= IC_IDLE;
                    if (i_req) begin
                        lat_valid        <= 1'b1;
                        lat_is_stub      <= cur_is_stub;
                        lat_cacheable    <= cur_cacheable;
                        lat_snoop_killed <= snoop_hit_cur;
                        lat_addr         <= i_addr;
                        lat_tag          <= cur_sdram_word[25:14];
                        lat_line         <= cur_sdram_word[13:4];
                        lat_word_off     <= cur_sdram_word[3:2];
                    end else begin
                        lat_valid <= 1'b0;
                    end
                end
            endcase
        end
    end

endmodule
