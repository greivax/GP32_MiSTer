// tb_smc.sv — Milestone 5 Self-Checking SmartMedia NAND + Streaming SSFDC OOB/ECC Testbench
// Tests BOTH real GP32 GPIO SmartMedia protocol (via s3c2400_gpio) AND 0x0200_0000 bus port.
`timescale 1ns/1ps

module tb_smc;

    logic clk_sys = 1'b0;
    always #7.5 clk_sys = ~clk_sys;

    logic rst_sys = 1'b1;

    // -------------------------------------------------------------------------
    // GPIO MMIO Signals (to drive real GP32 SmartMedia GPIO pins via s3c2400_gpio)
    // -------------------------------------------------------------------------
    logic        gpio_sel   = 1'b0;
    logic        gpio_we    = 1'b0;
    logic [6:0]  gpio_addr  = 7'd0;
    logic [3:0]  gpio_be    = 4'hF;
    logic [31:0] gpio_wdata = 32'd0;
    logic [31:0] gpio_rdata;

    // SMC <-> GPIO interconnect
    logic        smc_pb_read;
    logic [7:0]  smc_datatx;
    logic        smc_nre;
    logic        smc_nce;
    logic        smc_nwp;
    logic        smc_cle;
    logic        smc_ale;
    logic        smc_nwe;
    logic [7:0]  smc_datarx;
    logic        smc_rnb;
    logic        smc_cd_n;
    logic        smc_wp_n;

    // 0x0200_0000 Bus Port signals
    logic        bus_req   = 1'b0;
    logic        bus_we    = 1'b0;
    logic [7:0]  bus_wdata = 8'd0;
    logic [7:0]  bus_rdata;
    logic        bus_ready;

    // hps_io SD Block Interface
    logic        img_mounted  = 1'b0;
    logic        img_readonly = 1'b0;
    logic [63:0] img_size     = 64'd0;
    logic [31:0] sd_lba;
    logic        sd_rd;
    logic        sd_wr;
    logic        sd_ack       = 1'b0;
    logic [8:0]  sd_buff_addr = 9'd0;
    logic [7:0]  sd_buff_dout = 8'd0;
    logic [7:0]  sd_buff_din;
    logic [15:0] sd_buff_din16;
    logic        sd_buff_wr   = 1'b0;

    // -------------------------------------------------------------------------
    // DUT Instantiations (s3c2400_gpio + gp32_smc wired exactly as in gp32_top)
    // -------------------------------------------------------------------------
    s3c2400_gpio u_gpio (
        .clk_sys     (clk_sys),
        .rst_sys     (rst_sys),
        .mmio_sel    (gpio_sel),
        .mmio_we     (gpio_we),
        .mmio_addr   (gpio_addr),
        .mmio_be     (gpio_be),
        .mmio_wdata  (gpio_wdata),
        .mmio_rdata  (gpio_rdata),
        .btn_up      (1'b0),
        .btn_down    (1'b0),
        .btn_left    (1'b0),
        .btn_right   (1'b0),
        .btn_a       (1'b0),
        .btn_b       (1'b0),
        .btn_l       (1'b0),
        .btn_r       (1'b0),
        .btn_start   (1'b0),
        .btn_select  (1'b0),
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
        .dac_mute    (),
        .dac_vol     ()
    );

    gp32_smc u_smc (
        .clk_sys      (clk_sys),
        .rst_sys      (rst_sys),
        .bus_req      (bus_req),
        .bus_we       (bus_we),
        .bus_wdata    (bus_wdata),
        .bus_rdata    (bus_rdata),
        .bus_ready    (bus_ready),
        .smc_pb_read  (smc_pb_read),
        .smc_datatx   (smc_datatx),
        .smc_nre      (smc_nre),
        .smc_nwe      (smc_nwe),
        .smc_cle      (smc_cle),
        .smc_ale      (smc_ale),
        .smc_nce      (smc_nce),
        .smc_nwp      (smc_nwp),
        .smc_datarx   (smc_datarx),
        .smc_rnb      (smc_rnb),
        .smc_busy     (),
        .smc_cd_n     (smc_cd_n),
        .smc_wp_n     (smc_wp_n),
        .img_mounted  (img_mounted),
        .img_readonly (img_readonly),
        .img_size     (img_size),
        .sd_lba       (sd_lba),
        .sd_rd        (sd_rd),
        .sd_wr        (sd_wr),
        .sd_ack       (sd_ack),
        .sd_buff_addr (sd_buff_addr),
        .sd_buff_dout  (sd_buff_dout),
        .sd_buff_din   (sd_buff_din),
        .sd_buff_din16 (sd_buff_din16),
        .sd_buff_wr    (sd_buff_wr)
    );

    // -------------------------------------------------------------------------
    // Mock hps_io SD Block Server (Read + Write Persistence + 16-bit Check)
    //   - When use_ram_disk == 0: deterministic pattern (LBA 5 -> all 0xFF)
    //   - When use_ram_disk == 1: backed by sd_disk[0..127][0..511] (64 KB)
    // -------------------------------------------------------------------------
    int          sd_fetch_count = 0;
    int          sd_write_count = 0;
    logic [31:0] last_sd_lba    = 32'd0;
    logic [31:0] last_wr_lba    = 32'd0;
    bit          use_ram_disk   = 1'b0;
    logic [7:0]  sd_disk [0:127][0:511];
    int          din16_mismatch = 0;

    function automatic logic [7:0] expected_page_byte(input logic [31:0] lba, input int idx);
        logic [31:0] tmp;
        if (lba == 32'h0000_0005) begin
            expected_page_byte = 8'hFF;
        end else begin
            tmp = (lba * 32'd37) + (idx * 32'd13) + (idx >> 3);
            expected_page_byte = tmp[7:0] ^ 8'hA5;
        end
    endfunction

    // Background SD responder (handles BOTH sd_rd and sd_wr)
    always begin
        @(posedge clk_sys);
        if (!rst_sys && sd_rd) begin
            logic [31:0] latched_lba;
            int b;
            latched_lba    = sd_lba;
            last_sd_lba    = latched_lba;
            sd_fetch_count = sd_fetch_count + 1;

            repeat (4) @(posedge clk_sys);
            sd_ack <= 1'b1;
            @(posedge clk_sys);
            for (b = 0; b < 512; b = b + 1) begin
                sd_buff_addr <= b[8:0];
                if (use_ram_disk && (latched_lba < 32'd128)) begin
                    sd_buff_dout <= sd_disk[latched_lba[6:0]][b];
                end else begin
                    sd_buff_dout <= expected_page_byte(latched_lba, b);
                end
                sd_buff_wr   <= 1'b1;
                @(posedge clk_sys);
            end
            sd_buff_wr <= 1'b0;
            repeat (2) @(posedge clk_sys);
            sd_ack <= 1'b0;
            @(posedge clk_sys);
        end else if (!rst_sys && sd_wr) begin
            logic [31:0] latched_lba;
            logic [7:0]  even_b, odd_b;
            int b;
            latched_lba    = sd_lba;
            last_wr_lba    = latched_lba;
            sd_write_count = sd_write_count + 1;

            repeat (4) @(posedge clk_sys);
            sd_ack <= 1'b1;
            for (b = 0; b < 512; b = b + 1) begin
                sd_buff_addr <= b[8:0];
                @(posedge clk_sys);
                #1;
                if (latched_lba < 32'd128) begin
                    sd_disk[latched_lba[6:0]][b] = sd_buff_din;
                end
                // Cross-check 16-bit hps_io(WIDE=1) output port on every word!
                if (b[0] == 1'b0) begin
                    even_b = sd_buff_din;
                end else begin
                    odd_b = sd_buff_din;
                    if (sd_buff_din16 !== {odd_b, even_b}) begin
                        din16_mismatch = din16_mismatch + 1;
                    end
                end
            end
            repeat (2) @(posedge clk_sys);
            sd_ack <= 1'b0;
            @(posedge clk_sys);
        end
    end

    // -------------------------------------------------------------------------
    // Golden Reference SmartMedia 256-Byte Hamming ECC Function
    // -------------------------------------------------------------------------
    task automatic calc_golden_ecc256(
        input  logic [31:0] lba,
        input  int          half_offset, // 0 or 256
        input  int          flip_byte,   // -1 for none, 0..255 to inject 1-bit flip
        input  int          flip_bit,    // 0..7
        output logic [7:0]  ecc0,
        output logic [7:0]  ecc1,
        output logic [7:0]  ecc2
    );
        logic [7:0] lp_odd, lp_even;
        logic [5:0] cp;
        logic [7:0] d, idx;
        logic       bp;
        int         i;
        lp_odd  = 8'd0;
        lp_even = 8'd0;
        cp      = 6'd0;
        for (i = 0; i < 256; i = i + 1) begin
            idx = i[7:0];
            d   = expected_page_byte(lba, half_offset + i);
            if (i == flip_byte) d = d ^ (8'd1 << flip_bit);
            bp = ^d;
            if (bp) begin
                lp_odd  = lp_odd  ^ idx;
                lp_even = lp_even ^ (~idx);
            end
            cp[0] = cp[0] ^ (d[6] ^ d[4] ^ d[2] ^ d[0]);
            cp[1] = cp[1] ^ (d[7] ^ d[5] ^ d[3] ^ d[1]);
            cp[2] = cp[2] ^ (d[5] ^ d[4] ^ d[1] ^ d[0]);
            cp[3] = cp[3] ^ (d[7] ^ d[6] ^ d[3] ^ d[2]);
            cp[4] = cp[4] ^ (d[3] ^ d[2] ^ d[1] ^ d[0]);
            cp[5] = cp[5] ^ (d[7] ^ d[6] ^ d[5] ^ d[4]);
        end
        ecc0 = ~{lp_odd[3], lp_even[3], lp_odd[2], lp_even[2], lp_odd[1], lp_even[1], lp_odd[0], lp_even[0]};
        ecc1 = ~{lp_odd[7], lp_even[7], lp_odd[6], lp_even[6], lp_odd[5], lp_even[5], lp_odd[4], lp_even[4]};
        ecc2 = {~cp[5], ~cp[4], ~cp[3], ~cp[2], ~cp[1], ~cp[0], 2'b11};
    endtask

    // -------------------------------------------------------------------------
    // GPIO MMIO & GP32 SmartMedia Bit-Bang Helper Tasks
    // -------------------------------------------------------------------------
    int errors = 0;

    task automatic check8(input string lbl, input logic [7:0] got, input logic [7:0] exp);
        if (got !== exp) begin
            $display("FAIL [%s]: got 0x%02X, expected 0x%02X", lbl, got, exp);
            errors = errors + 1;
        end
    endtask

    task automatic gpio_wr(input logic [6:0] addr, input logic [31:0] val);
        @(negedge clk_sys);
        gpio_sel   = 1'b1;
        gpio_we    = 1'b1;
        gpio_addr  = addr;
        gpio_wdata = val;
        @(posedge clk_sys);
        @(negedge clk_sys);
        gpio_sel   = 1'b0;
        gpio_we    = 1'b0;
    endtask

    task automatic gpio_rd(input logic [6:0] addr, output logic [31:0] val);
        @(negedge clk_sys);
        gpio_sel  = 1'b1;
        gpio_we   = 1'b0;
        gpio_addr = addr;
        @(posedge clk_sys);
        @(negedge clk_sys);
        gpio_sel  = 1'b0;
        val       = gpio_rdata;
    endtask

    // Real GP32 GPIO SmartMedia sequences (matching MAME gp32.cpp / GP32 BIOS):
    // PBCON[0]: 1=write, 0=read
    // PDDAT: [8]=nRE, [7]=nCE, [6]=nWP, [9]=RnB(in)
    // PEDAT: [5]=CLE, [4]=ALE, [3]=nWE, [2]=CD_n(in)
    task automatic smc_gpio_select(input logic ce_active);
        // Keep nRE=1, nWP=1, set nCE=~ce_active
        gpio_wr(7'h24, {23'd0, 1'b1, ~ce_active, 1'b1, 6'd0});
    endtask

    task automatic smc_gpio_cmd(input logic [7:0] cmd);
        gpio_wr(7'h08, 32'h0000_0001);                  // PBCON[0]=1 (write)
        gpio_wr(7'h0C, {24'd0, cmd});                   // PBDAT[7:0]=cmd
        gpio_wr(7'h30, 32'h0000_0628);                  // CLE=1, ALE=0, nWE=1
        gpio_wr(7'h30, 32'h0000_0620);                  // CLE=1, ALE=0, nWE=0 (falling edge!)
        gpio_wr(7'h30, 32'h0000_0608);                  // CLE=0, ALE=0, nWE=1
    endtask

    task automatic smc_gpio_addr(input logic [7:0] a);
        gpio_wr(7'h08, 32'h0000_0001);                  // PBCON[0]=1 (write)
        gpio_wr(7'h0C, {24'd0, a});                     // PBDAT[7:0]=a
        gpio_wr(7'h30, 32'h0000_0618);                  // CLE=0, ALE=1, nWE=1
        gpio_wr(7'h30, 32'h0000_0610);                  // CLE=0, ALE=1, nWE=0 (falling edge!)
        gpio_wr(7'h30, 32'h0000_0608);                  // CLE=0, ALE=0, nWE=1
    endtask

    task automatic smc_gpio_data_w(input logic [7:0] d);
        gpio_wr(7'h08, 32'h0000_0001);                  // PBCON[0]=1 (write)
        gpio_wr(7'h0C, {24'd0, d});                     // PBDAT[7:0]=d
        gpio_wr(7'h30, 32'h0000_0608);                  // CLE=0, ALE=0, nWE=1
        gpio_wr(7'h30, 32'h0000_0600);                  // CLE=0, ALE=0, nWE=0
        gpio_wr(7'h30, 32'h0000_0608);                  // CLE=0, ALE=0, nWE=1
    endtask

    task automatic smc_gpio_wait_ready();
        logic [31:0] pd;
        int guard;
        guard = 0;
        gpio_rd(7'h24, pd);
        while ((pd[9] == 1'b0) && (guard < 50000)) begin
            @(posedge clk_sys);
            gpio_rd(7'h24, pd);
            guard = guard + 1;
        end
        if (pd[9] !== 1'b1) begin
            $display("FAIL [smc_gpio_wait_ready]: timeout waiting for PDDAT[9] RnB==1!");
            errors = errors + 1;
        end
    endtask

    task automatic smc_gpio_read(output logic [7:0] d);
        logic [31:0] pb;
        gpio_wr(7'h08, 32'h0000_0000);                  // PBCON[0]=0 (read)
        gpio_wr(7'h24, 32'h0000_0140);                  // nRE=1, nCE=0, nWP=1
        gpio_wr(7'h24, 32'h0000_0040);                  // nRE=0, nCE=0, nWP=1 (falling edge!)
        @(posedge clk_sys);                             // allow smc_datarx to latch
        gpio_rd(7'h0C, pb);                             // read PBDAT[7:0]
        gpio_wr(7'h24, 32'h0000_0140);                  // nRE=1, nCE=0, nWP=1
        d = pb[7:0];
    endtask

    // 0x0200_0000 Bus Port helpers
    task automatic smc_bus_write(input logic cle, input logic ale, input logic [7:0] d);
        gpio_wr(7'h30, {26'd0, cle, ale, 1'b1, 3'd0} | 32'h0000_0608);
        @(negedge clk_sys);
        bus_req   = 1'b1;
        bus_we    = 1'b1;
        bus_wdata = d;
        @(posedge clk_sys);
        while (!bus_ready) @(posedge clk_sys);
        @(negedge clk_sys);
        bus_req   = 1'b0;
        bus_we    = 1'b0;
        gpio_wr(7'h30, 32'h0000_0608);
    endtask

    task automatic smc_bus_read(output logic [7:0] d);
        @(negedge clk_sys);
        bus_req = 1'b1;
        bus_we  = 1'b0;
        @(posedge clk_sys);
        while (!bus_ready) @(posedge clk_sys);
        d = bus_rdata;
        @(negedge clk_sys);
        bus_req = 1'b0;
    endtask

    task automatic mount_card(input logic [63:0] size_bytes, input logic ro);
        @(negedge clk_sys);
        img_size     = size_bytes;
        img_readonly = ro;
        img_mounted  = 1'b1;
        @(posedge clk_sys);
        @(negedge clk_sys);
        img_mounted  = 1'b0;
        repeat (2) @(posedge clk_sys);
        // Wait for automatic LBA 0 header/CIS probe (OP_READ_HDR) if triggered
        if (size_bytes != 64'd0) begin
            smc_gpio_wait_ready();
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Test Suite
    // -------------------------------------------------------------------------
    initial begin
        logic [7:0]  d, mfg, dev;
        logic [7:0]  oob [0:15];
        logic [7:0]  g_lo0, g_lo1, g_lo2, g_hi0, g_hi1, g_hi2;
        logic [7:0]  f_lo0, f_lo1, f_lo2, f_hi0, f_hi1, f_hi2;
        logic [7:0]  syn0, syn1, syn2;
        logic [15:0] ba_word;
        logic [9:0]  exp_blk;
        logic        exp_par;
        logic [31:0] pe_val;
        int          i, prev_fetches;

        // Reset
        repeat (5) @(posedge clk_sys);
        rst_sys = 1'b0;
        repeat (3) @(posedge clk_sys);

        // =====================================================================
        // TEST 1: Unmounted Card Detection (CD_n == 1)
        // =====================================================================
        $display("[TEST 1] Unmounted Card Detection...");
        gpio_rd(7'h30, pe_val);
        if (pe_val[2] !== 1'b1) begin
            $display("FAIL [TEST 1]: Expected PEDAT[2] smc_cd_n==1 when unmounted, got %b", pe_val[2]);
            errors = errors + 1;
        end
        smc_gpio_select(1'b1);
        smc_gpio_cmd(8'h90);
        smc_gpio_addr(8'h00);
        smc_gpio_read(d);
        check8("Unmounted Read ID -> 0xFF", d, 8'hFF);
        smc_gpio_select(1'b0);
        $display("  [TEST 1] PASS");

        // =====================================================================
        // TEST 2: Read ID (0x90) for All 5 Capacities (8/16/32/64/128 MB)
        // =====================================================================
        $display("[TEST 2] Auto-Detected Read ID for 8/16/32/64/128 MB (GPIO + Bus)...");
        begin
            logic [63:0] sizes [0:4];
            logic [7:0]  ids   [0:4];
            sizes[0] = 64'd8_388_608;   ids[0] = 8'hE6; // 8 MB
            sizes[1] = 64'd16_777_216;  ids[1] = 8'h73; // 16 MB
            sizes[2] = 64'd33_554_432;  ids[2] = 8'h75; // 32 MB
            sizes[3] = 64'd67_108_864;  ids[3] = 8'h76; // 64 MB
            sizes[4] = 64'd134_217_728; ids[4] = 8'h79; // 128 MB

            for (i = 0; i < 5; i = i + 1) begin
                mount_card(sizes[i], 1'b0);
                gpio_rd(7'h30, pe_val);
                if (pe_val[2] !== 1'b0) begin
                    $display("FAIL [TEST 2]: Expected smc_cd_n==0 after mount %0d", i);
                    errors = errors + 1;
                end

                // Check via GPIO protocol
                smc_gpio_select(1'b1);
                smc_gpio_cmd(8'h90);
                smc_gpio_addr(8'h00);
                smc_gpio_read(mfg);
                smc_gpio_read(dev);
                check8("GPIO ReadID Mfg", mfg, 8'hEC);
                check8("GPIO ReadID Dev", dev, ids[i]);

                // Also check via 0x0200_0000 bus port
                smc_bus_write(1'b1, 1'b0, 8'h90);
                smc_bus_write(1'b0, 1'b1, 8'h00);
                smc_bus_read(mfg);
                smc_bus_read(dev);
                check8("Bus ReadID Mfg", mfg, 8'hEC);
                check8("Bus ReadID Dev", dev, ids[i]);
                smc_gpio_select(1'b0);
            end
        end
        $display("  [TEST 2] PASS");

        // =====================================================================
        // TEST 3: 16 MB Card (3-Byte Addr) Sequential Read (0x00), Area B (0x01),
        //         Spare Read (0x50), Cache Hit, RnB Timing & SSFDC ECC Verification
        // =====================================================================
        $display("[TEST 3] 16 MB Page Read (0x00 / 0x01 / 0x50), Cache Hit & Hamming ECC...");
        mount_card(64'd16_777_216, 1'b0); // 16 MB -> 3-byte addr, 32 pages/block
        sd_fetch_count = 0;

        // Read page 0x0123 (pblk = 9 -> Zone 0 log_blk = 8, flat file LBA = 8*32 + 3 = 0x103) via GPIO!
        smc_gpio_select(1'b1);
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'h00); // col = 0
        smc_gpio_addr(8'h23); // page[7:0]
        smc_gpio_addr(8'h01); // page[15:8] -> triggers SD fetch!

        // Immediately check smc_rnb dropped to 0 (Busy during SD fetch)
        if (smc_rnb !== 1'b0) begin
            $display("FAIL [TEST 3]: Expected smc_rnb==0 while SD fetch in progress!");
            errors = errors + 1;
        end
        smc_gpio_wait_ready();

        if (sd_fetch_count != 1 || last_sd_lba != 32'h0000_0103) begin
            $display("FAIL [TEST 3]: Expected 1 SD fetch for LBA 0x103, got cnt=%0d lba=0x%08X", sd_fetch_count, last_sd_lba);
            errors = errors + 1;
        end

        // Read all 512 data bytes + 16 OOB bytes sequentially (0..527)!
        for (i = 0; i < 512; i = i + 1) begin
            smc_gpio_read(d);
            check8("Page 0x123 Data", d, expected_page_byte(32'h0000_0103, i));
        end
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(oob[i]);
        end

        // Verify SSFDC OOB spare block (bytes 0..15)
        for (i = 0; i < 6; i = i + 1) check8("OOB Reserved/Status", oob[i], 8'hFF);

        exp_blk = 10'd8; // Zone 0: pblk=9 -> log_blk = 9 - 1 = 8 (pblk=0 is Virtual CIS)
        exp_par = ^({5'b00010, exp_blk});
        ba_word = {5'b00010, exp_blk, exp_par};
        check8("OOB BA1 Hi", oob[6],  ba_word[15:8]);
        check8("OOB BA1 Lo", oob[7],  ba_word[7:0]);
        check8("OOB BA2 Hi", oob[11], ba_word[15:8]);
        check8("OOB BA2 Lo", oob[12], ba_word[7:0]);

        calc_golden_ecc256(32'h0000_0103, 0,   -1, 0, g_lo0, g_lo1, g_lo2);
        calc_golden_ecc256(32'h0000_0103, 256, -1, 0, g_hi0, g_hi1, g_hi2);
        check8("OOB Upper ECC0", oob[8],  g_hi0);
        check8("OOB Upper ECC1", oob[9],  g_hi1);
        check8("OOB Upper ECC2", oob[10], g_hi2);
        check8("OOB Lower ECC0", oob[13], g_lo0);
        check8("OOB Lower ECC1", oob[14], g_lo1);
        check8("OOB Lower ECC2", oob[15], g_lo2);

        // Proof of single-bit error correction syndrome:
        // Flip byte 173 bit 5 in lower 256B and verify XOR syndrome locates (173, 5)!
        calc_golden_ecc256(32'h0000_0103, 0, 173, 5, f_lo0, f_lo1, f_lo2);
        syn0 = oob[13] ^ f_lo0;
        syn1 = oob[14] ^ f_lo1;
        syn2 = oob[15] ^ f_lo2;
        if (({syn1[7], syn1[5], syn1[3], syn1[1], syn0[7], syn0[5], syn0[3], syn0[1]} !== 8'd173) ||
            ({syn2[7], syn2[5], syn2[3]} !== 3'd5)) begin
            $display("FAIL [TEST 3]: Lower ECC 1-bit syndrome mismatch! syn=%02X %02X %02X", syn0, syn1, syn2);
            errors = errors + 1;
        end
        // Flip byte 42 bit 2 in upper 256B and verify XOR syndrome locates (42, 2)!
        calc_golden_ecc256(32'h0000_0103, 256, 42, 2, f_hi0, f_hi1, f_hi2);
        syn0 = oob[8]  ^ f_hi0;
        syn1 = oob[9]  ^ f_hi1;
        syn2 = oob[10] ^ f_hi2;
        if (({syn1[7], syn1[5], syn1[3], syn1[1], syn0[7], syn0[5], syn0[3], syn0[1]} !== 8'd42) ||
            ({syn2[7], syn2[5], syn2[3]} !== 3'd2)) begin
            $display("FAIL [TEST 3]: Upper ECC 1-bit syndrome mismatch! syn=%02X %02X %02X", syn0, syn1, syn2);
            errors = errors + 1;
        end

        // Verify reading all 528 bytes leaves smc_rnb == 1 (lazy sequential row read does no speculative SD fetch!)
        if (smc_rnb !== 1'b1) begin
            $display("FAIL [TEST 3]: Expected smc_rnb==1 after completing 528-byte read!");
            errors = errors + 1;
        end

        // Cache hit test: issue 0x01 (Area B, col=10 -> byte 266) on ALREADY cached page 0x0123!
        prev_fetches = sd_fetch_count;
        smc_gpio_cmd(8'h01);
        smc_gpio_addr(8'd10);
        smc_gpio_addr(8'h23);
        smc_gpio_addr(8'h01);
        smc_gpio_wait_ready();
        if (sd_fetch_count != prev_fetches) begin
            $display("FAIL [TEST 3]: Expected cache hit (no extra SD fetch) on page 0x123!");
            errors = errors + 1;
        end
        smc_gpio_read(d);
        check8("Area B Cache Hit Byte 266", d, expected_page_byte(32'h0000_0103, 266));

        // 0x50 Spare Read test on cached page 0x0123 (still cache hit!)
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'h23);
        smc_gpio_addr(8'h01);
        smc_gpio_wait_ready();
        if (sd_fetch_count != prev_fetches) begin
            $display("FAIL [TEST 3]: Expected cache hit on 0x50 spare read of page 0x123!");
            errors = errors + 1;
        end
        for (i = 0; i < 16; i = i + 1) smc_gpio_read(oob[i]);
        calc_golden_ecc256(32'h0000_0103, 0, -1, 0, g_lo0, g_lo1, g_lo2);
        check8("0x50 Spare Lower ECC0", oob[13], g_lo0);
        check8("0x50 Spare Lower ECC1", oob[14], g_lo1);
        check8("0x50 Spare Lower ECC2", oob[15], g_lo2);
        smc_gpio_select(1'b0);
        $display("  [TEST 3] PASS");

        // =====================================================================
        // TEST 4: All-0xFF Erased Page ECC == FF FF FF (file LBA 0x05 -> ppage 0x25)
        // =====================================================================
        $display("[TEST 4] Erased All-0xFF Page ECC Check...");
        smc_gpio_select(1'b1);
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'h25); // pblk=1, pg=5 -> flat file LBA 5 (all 0xFF)
        smc_gpio_addr(8'h00);
        smc_gpio_wait_ready();
        for (i = 0; i < 16; i = i + 1) smc_gpio_read(oob[i]);
        check8("Erased Hi ECC0", oob[8],  8'hFF);
        check8("Erased Hi ECC1", oob[9],  8'hFF);
        check8("Erased Hi ECC2", oob[10], 8'hFF);
        check8("Erased Lo ECC0", oob[13], 8'hFF);
        check8("Erased Lo ECC1", oob[14], 8'hFF);
        check8("Erased Lo ECC2", oob[15], 8'hFF);
        smc_gpio_select(1'b0);
        $display("  [TEST 4] PASS");

        // =====================================================================
        // TEST 5: 128 MB Card (4-Byte Addr) + SSFDC Zone LBA Mapping
        // =====================================================================
        $display("[TEST 5] 128 MB 4-Byte Address & SSFDC Zone LBA Field...");
        mount_card(64'd134_217_728, 1'b0); // 128 MB -> 4-byte addr, 32 pages/block
        // Page 0x03_1234 -> pblk = 0x31234 >> 5 = 6289 -> zone = 6, binz = 145 (<1000) ->
        //   log_blk = 145, file_blk = 6*1000 + 145 = 6145 -> file_lba = 6145*32 + 0x14 = 0x0003_0034!
        smc_gpio_select(1'b1);
        smc_bus_write(1'b1, 1'b0, 8'h00);
        smc_bus_write(1'b0, 1'b1, 8'h00); // col 0
        smc_bus_write(1'b0, 1'b1, 8'h34); // page[7:0]
        smc_bus_write(1'b0, 1'b1, 8'h12); // page[15:8]
        smc_bus_write(1'b0, 1'b1, 8'h03); // page[23:16] -> triggers SD fetch!
        // Bus read stalls cleanly until SD fetch completes!
        smc_bus_read(d);
        check8("128MB Bus Page 0x31234 Byte 0", d, expected_page_byte(32'h0003_0034, 0));
        if (last_sd_lba != 32'h0003_0034) begin
            $display("FAIL [TEST 5]: Expected 4-byte LBA 0x00030034, got 0x%08X", last_sd_lba);
            errors = errors + 1;
        end
        // Read OOB via 0x50 on cached page 0x31234
        smc_bus_write(1'b1, 1'b0, 8'h50);
        smc_bus_write(1'b0, 1'b1, 8'h00);
        smc_bus_write(1'b0, 1'b1, 8'h34);
        smc_bus_write(1'b0, 1'b1, 8'h12);
        smc_bus_write(1'b0, 1'b1, 8'h03);
        for (i = 0; i < 16; i = i + 1) smc_bus_read(oob[i]);
        exp_blk = 10'd145; // Zone 6, binz = 6289 - 6144 = 145
        exp_par = ^({5'b00010, exp_blk});
        ba_word = {5'b00010, exp_blk, exp_par};
        check8("128MB OOB BA Hi (zone6 log_blk=145)", oob[6], ba_word[15:8]);
        check8("128MB OOB BA Lo (zone6 log_blk=145)", oob[7], ba_word[7:0]);
        smc_gpio_select(1'b0);
        $display("  [TEST 5] PASS");

        // =====================================================================
        // TEST 6: Status (0x70), Reset (0xFF), Read-Only Protection & 8MB LBA
        // =====================================================================
        $display("[TEST 6] Status (0x70), Reset (0xFF), RO Protection & 8MB LBA...");
        smc_gpio_select(1'b1);
        smc_gpio_cmd(8'h70);
        smc_gpio_read(d);
        check8("Read Status (Writable+Ready)", d, 8'hC0);

        // Mount 8 MB read-only: Program and Erase MUST NOT assert sd_wr and MUST set fail bit!
        mount_card(64'd8_388_608, 1'b1); // 8 MB read-only
        smc_gpio_cmd(8'h70);
        smc_gpio_read(d);
        check8("Read Status (RO+Ready+Pass)", d, 8'h40);

        begin
            int prev_wrs;
            prev_wrs = sd_write_count;
            smc_gpio_cmd(8'h00);
            smc_gpio_cmd(8'h80);
            smc_gpio_addr(8'h00);
            smc_gpio_addr(8'h00);
            smc_gpio_addr(8'h00);
            smc_gpio_data_w(8'hAA);
            smc_gpio_cmd(8'h10);
            repeat (10) @(posedge clk_sys);
            if (sd_write_count != prev_wrs) begin
                $display("FAIL [TEST 6]: sd_wr fired on read-only mount!");
                errors = errors + 1;
            end
            smc_gpio_cmd(8'h70);
            smc_gpio_read(d);
            check8("RO Program Status Fail", d, 8'h41);

            smc_gpio_cmd(8'hFF);
            smc_gpio_cmd(8'h70);
            smc_gpio_read(d);
            check8("0xFF Clears Status Fail", d, 8'h40);

            smc_gpio_cmd(8'h60);
            smc_gpio_addr(8'h00);
            smc_gpio_addr(8'h00);
            smc_gpio_cmd(8'hD0);
            repeat (10) @(posedge clk_sys);
            if (sd_write_count != prev_wrs) begin
                $display("FAIL [TEST 6]: sd_wr fired on RO erase!");
                errors = errors + 1;
            end
            smc_gpio_cmd(8'h70);
            smc_gpio_read(d);
            check8("RO Erase Status Fail", d, 8'h41);
            smc_gpio_cmd(8'hFF);
        end

        // Verify 8 MB uses 16 pages/block: page 35 -> pblk = 35 >> 4 = 2 -> Zone 0 log_blk = 1!
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'd35);
        smc_gpio_addr(8'h00);
        smc_gpio_wait_ready();
        for (i = 0; i < 16; i = i + 1) smc_gpio_read(oob[i]);
        exp_blk = 10'd1;
        exp_par = ^({5'b00010, exp_blk});
        ba_word = {5'b00010, exp_blk, exp_par};
        check8("8MB OOB BA Hi (16 pg/blk -> log_blk=1)", oob[6], ba_word[15:8]);
        check8("8MB OOB BA Lo (16 pg/blk -> log_blk=1)", oob[7], ba_word[7:0]);
        smc_gpio_select(1'b0);
        $display("  [TEST 6] PASS");

        // =====================================================================
        // TEST 7: Milestone 7a — 512B Block Erase, Full/Partial Page Program & Persistence
        // =====================================================================
        $display("[TEST 7] 512B Block Erase, Full/Partial Program & OOB-Only No-Op...");
        use_ram_disk = 1'b1;
        for (i = 0; i < 128; i = i + 1) begin
            for (int b = 0; b < 512; b = b + 1) begin
                sd_disk[i][b] = ((i * 7 + b * 3) ^ 8'h5A) & 8'hFF;
            end
        end
        mount_card(64'd16_777_216, 1'b0); // 16 MB writable, 512B/page flat (pblk 2 -> file LBA 32..63!)
        smc_gpio_select(1'b1);

        // 7a. Erase Physical Block 2 (pages 64..95 -> file LBA 32..63) via 0x60 + 2 row addr bytes + 0xD0
        begin
            int prev_wrs, saw_busy;
            logic [7:0] st;
            prev_wrs = sd_write_count;
            saw_busy = 0;
            smc_gpio_cmd(8'h60);
            smc_gpio_addr(8'd67); // Any page inside pblk 2 aligns down to 64 (file LBA 32)!
            smc_gpio_addr(8'd0);
            smc_gpio_cmd(8'hD0);
            // Poll via 0x70 while busy!
            smc_gpio_cmd(8'h70);
            smc_gpio_read(st);
            if ((st & 8'h40) == 8'h00) saw_busy = 1;
            smc_gpio_wait_ready();
            smc_gpio_cmd(8'h70);
            smc_gpio_read(st);
            check8("512B Erase Done Status", st, 8'hC0);
            if (!saw_busy) begin
                $display("FAIL [TEST 7]: Expected Busy (bit6=0) during 32-sector block erase!");
                errors = errors + 1;
            end
            if ((sd_write_count - prev_wrs) != 32) begin
                $display("FAIL [TEST 7]: Expected 32 SD writes for 16MB 512B erase, got %0d", sd_write_count - prev_wrs);
                errors = errors + 1;
            end
            // Verify sectors 32..63 are all 0xFF, while 31 and 64 are untouched!
            for (i = 32; i < 64; i = i + 1) begin
                if (sd_disk[i][0] !== 8'hFF || sd_disk[i][511] !== 8'hFF) begin
                    $display("FAIL [TEST 7]: Erased sector %0d not 0xFF!", i);
                    errors = errors + 1;
                end
            end
            check8("Neighbor Sector 31 Preserved", sd_disk[31][0],   ((31 * 7) ^ 8'h5A) & 8'hFF);
            check8("Neighbor Sector 64 Preserved", sd_disk[64][511], ((64 * 7 + 511 * 3) ^ 8'h5A) & 8'hFF);
        end

        // 7b. Full 512B Page Program on erased ppage 66 (file LBA 34), then read back!
        smc_gpio_cmd(8'h00);
        smc_gpio_cmd(8'h80);
        smc_gpio_addr(8'd0);  // col 0
        smc_gpio_addr(8'd66); // page[7:0]
        smc_gpio_addr(8'd0);  // page[15:8]
        for (i = 0; i < 512; i = i + 1) begin
            smc_gpio_data_w(((i * 11) ^ 8'h3C) & 8'hFF);
        end
        smc_gpio_cmd(8'h10);
        smc_gpio_wait_ready();
        smc_gpio_cmd(8'h70);
        smc_gpio_read(d);
        check8("512B Full Program Status", d, 8'hC0);

        // Read ppage 66 back via 0x00 (must re-fetch from SD and match all 512 bytes!)
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd66);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        for (i = 0; i < 512; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("512B Prog Readback[%0d]", i), d, ((i * 11) ^ 8'h3C) & 8'hFF);
        end

        // 7c. Split Partial Page Program on erased ppage 67 (file LBA 35: Area A 256B, then Area B 256B!)
        smc_gpio_cmd(8'h00);
        smc_gpio_cmd(8'h80);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd67);
        smc_gpio_addr(8'd0);
        for (i = 0; i < 256; i = i + 1) smc_gpio_data_w(i[7:0] ^ 8'h11);
        smc_gpio_cmd(8'h10);
        smc_gpio_wait_ready();

        smc_gpio_cmd(8'h01); // Area B!
        smc_gpio_cmd(8'h80);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd67);
        smc_gpio_addr(8'd0);
        for (i = 0; i < 256; i = i + 1) smc_gpio_data_w(i[7:0] ^ 8'h22);
        smc_gpio_cmd(8'h10);
        smc_gpio_wait_ready();

        // 7d. OOB-Only write on 512B image must NOT touch SD or corrupt data!
        begin
            int prev_wrs;
            prev_wrs = sd_write_count;
            smc_gpio_cmd(8'h50);
            smc_gpio_cmd(8'h80);
            smc_gpio_addr(8'd0);
            smc_gpio_addr(8'd67);
            smc_gpio_addr(8'd0);
            for (i = 0; i < 16; i = i + 1) smc_gpio_data_w(8'h00);
            smc_gpio_cmd(8'h10);
            smc_gpio_wait_ready();
            if (sd_write_count != prev_wrs) begin
                $display("FAIL [TEST 7]: OOB-only write on 512B image should not issue sd_wr!");
                errors = errors + 1;
            end
        end

        // Read back ppage 67 and verify BOTH Area A and Area B survived!
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd67);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        for (i = 0; i < 256; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("512B Partial A[%0d]", i), d, i[7:0] ^ 8'h11);
        end
        for (i = 0; i < 256; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("512B Partial B[%0d]", i), d, i[7:0] ^ 8'h22);
        end
        smc_gpio_select(1'b0);
        $display("  [TEST 7] PASS");

        // =====================================================================
        // TEST 8: Milestone 7a — 528B/Page Raw NAND Dump (16 MB = 17,301,504 B)
        // =====================================================================
        $display("[TEST 8] 16 MB 528B/Page Auto-Detect, Cross-Sector Read, Erase & Program...");
        // Pack unique 528-byte pages into sd_disk[0..127] at exact byte offset (page * 528)
        for (int p = 0; p < 70; p = p + 1) begin
            int base_byte;
            base_byte = p * 528;
            for (int k = 0; k < 528; k = k + 1) begin
                int abs_b, s_lba, s_off;
                abs_b = base_byte + k;
                s_lba = abs_b >> 9;
                s_off = abs_b & 511;
                if (s_lba < 128) begin
                    if (k < 512)
                        sd_disk[s_lba][s_off] = ((p * 19 + k * 5) ^ 8'h6B) & 8'hFF;
                    else
                        sd_disk[s_lba][s_off] = ((p * 3 + (k - 512) * 17) ^ 8'hC3) & 8'hFF;
                end
            end
        end

        mount_card(64'd17_301_504, 1'b0); // 16 MB 528B/page!
        if (!u_smc.is_528 || u_smc.has_fmt2_hdr || u_smc.id_bytes[1] !== 8'h73) begin
            $display("FAIL [TEST 8]: 16MB 528B auto-detect failed (is_528=%0b fmt2=%0b dev_id=0x%02X)", u_smc.is_528, u_smc.has_fmt2_hdr, u_smc.id_bytes[1]);
            errors = errors + 1;
        end

        smc_gpio_select(1'b1);
        // 8a. Read pages P=0 (off0=0), P=1 (off0=16), P=31 (off0=496), P=32 (LBA=33, off0=0)
        begin
            int test_pages [0:3];
            test_pages[0] = 0;
            test_pages[1] = 1;
            test_pages[2] = 31;
            test_pages[3] = 32;
            for (int tp = 0; tp < 4; tp = tp + 1) begin
                int p;
                p = test_pages[tp];
                smc_gpio_cmd(8'h00);
                smc_gpio_addr(8'd0);
                smc_gpio_addr(p[7:0]);
                smc_gpio_addr(p[15:8]);
                smc_gpio_wait_ready();
                for (i = 0; i < 512; i = i + 1) begin
                    smc_gpio_read(d);
                    check8($sformatf("528B P=%0d Data[%0d]", p, i), d, ((p * 19 + i * 5) ^ 8'h6B) & 8'hFF);
                end
                for (i = 0; i < 16; i = i + 1) begin
                    smc_gpio_read(d);
                    check8($sformatf("528B P=%0d RawOOB[%0d]", p, i), d, ((p * 3 + i * 17) ^ 8'hC3) & 8'hFF);
                end
            end
        end

        // 8b. Erase Block 1 (pages 32..63 -> exact 33 sectors LBA 33..65!)
        begin
            int prev_wrs;
            prev_wrs = sd_write_count;
            smc_gpio_cmd(8'h60);
            smc_gpio_addr(8'd32);
            smc_gpio_addr(8'd0);
            smc_gpio_cmd(8'hD0);
            smc_gpio_wait_ready();
            if ((sd_write_count - prev_wrs) != 33) begin
                $display("FAIL [TEST 8]: Expected 33 SD writes for 16MB 528B block erase, got %0d", sd_write_count - prev_wrs);
                errors = errors + 1;
            end
            for (i = 33; i < 66; i = i + 1) begin
                if (sd_disk[i][0] !== 8'hFF || sd_disk[i][511] !== 8'hFF) begin
                    $display("FAIL [TEST 8]: 528B erased LBA %0d not 0xFF!", i);
                    errors = errors + 1;
                end
            end
            // Page 31 ends at LBA 32[511] and Page 64 starts at LBA 66[0]: MUST be untouched!
            check8("528B P=31 Last OOB Preserved",  sd_disk[32][511], ((31 * 3 + 15 * 17) ^ 8'hC3) & 8'hFF);
            check8("528B P=64 First Data Preserved", sd_disk[66][0],   ((64 * 19) ^ 8'h6B) & 8'hFF);
        end

        // 8c. Program P=33 (LBA0=34, off0=16: spans LBA 34[16..511] + LBA 35[0..31]) with 512B + 16B OOB
        // Put sentinel bytes in P=32 (LBA 34[0..15]) and P=34 (LBA 35[32..511]) first!
        sd_disk[34][0]  = 8'h42;
        sd_disk[34][15] = 8'h43;
        sd_disk[35][32] = 8'h44;
        sd_disk[35][511]= 8'h45;

        smc_gpio_cmd(8'h00);
        smc_gpio_cmd(8'h80);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd33);
        smc_gpio_addr(8'd0);
        for (i = 0; i < 512; i = i + 1) smc_gpio_data_w(((i * 9) ^ 8'hE1) & 8'hFF);
        for (i = 0; i < 16;  i = i + 1) smc_gpio_data_w(8'hF0 | i[3:0]);
        smc_gpio_cmd(8'h10);
        smc_gpio_wait_ready();

        // Verify neighbors in LBA 34 and LBA 35 survived RMW!
        check8("528B Neighbor P=32 OOB[0]",  sd_disk[34][0],   8'h42);
        check8("528B Neighbor P=32 OOB[15]", sd_disk[34][15],  8'h43);
        check8("528B Neighbor P=34 Data[0]", sd_disk[35][32],  8'h44);
        check8("528B Neighbor P=34 Tail",    sd_disk[35][511], 8'h45);

        // 8d. OOB-only NAND AND-mask write on P=33: write FF,FF,FF,FF,FF,00 to mark OOB[5]=00 while keeping OOB[0..4] intact!
        smc_gpio_cmd(8'h50);
        smc_gpio_cmd(8'h80);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd33);
        smc_gpio_addr(8'd0);
        smc_gpio_data_w(8'hFF);
        smc_gpio_data_w(8'hFF);
        smc_gpio_data_w(8'hFF);
        smc_gpio_data_w(8'hFF);
        smc_gpio_data_w(8'hFF);
        smc_gpio_data_w(8'h00); // Clear bad-block marker byte 5!
        smc_gpio_cmd(8'h10);
        smc_gpio_wait_ready();

        // Read P=33 back via 0x00 and verify all 512 data + 16 OOB bytes (with OOB[5]==0x00 and all others intact!)
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd33);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        for (i = 0; i < 512; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("528B P=33 Readback Data[%0d]", i), d, ((i * 9) ^ 8'hE1) & 8'hFF);
        end
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(d);
            if (i == 5) check8("528B P=33 OOB[5] Masked 0x00", d, 8'h00);
            else        check8($sformatf("528B P=33 OOB[%0d] Intact", i), d, 8'hF0 | i[3:0]);
        end
        smc_gpio_select(1'b0);
        $display("  [TEST 8] PASS");

        // =====================================================================
        // TEST 9: 8 MB 528B/Page Half-Sector Even & Odd Block Erase (8,650,752 B)
        // =====================================================================
        $display("[TEST 9] 8 MB 528B/Page Even & Odd Block Half-Sector Erase...");
        mount_card(64'd8_650_752, 1'b0); // 8 MB 528B/page!
        if (!u_smc.is_528 || !u_smc.is_8mb || u_smc.has_fmt2_hdr || u_smc.id_bytes[1] !== 8'hE6) begin
            $display("FAIL [TEST 9]: 8MB 528B geometry wrong!");
            errors = errors + 1;
        end
        for (i = 0; i < 40; i = i + 1)
            for (int b = 0; b < 512; b = b + 1) sd_disk[i][b] = 8'hAA;

        smc_gpio_select(1'b1);
        // Erase Even Block 0 (pages 0..15 -> LBA 0..15 full + LBA 16[0..255]!)
        smc_gpio_cmd(8'h60);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_cmd(8'hD0);
        smc_gpio_wait_ready();
        check8("8MB 528B Even LBA 0[0]",     sd_disk[0][0],    8'hFF);
        check8("8MB 528B Even LBA 15[511]",  sd_disk[15][511], 8'hFF);
        check8("8MB 528B Even LBA 16[0]",    sd_disk[16][0],   8'hFF);
        check8("8MB 528B Even LBA 16[255]",  sd_disk[16][255], 8'hFF);
        check8("8MB 528B Even LBA 16[256]",  sd_disk[16][256], 8'hAA); // Neighbor block 1 untouched!
        check8("8MB 528B Even LBA 16[511]",  sd_disk[16][511], 8'hAA);

        // Re-fill with 0x55 and erase Odd Block 1 (pages 16..31 -> LBA 16[256..511] + LBA 17..32 full!)
        for (i = 0; i < 40; i = i + 1)
            for (int b = 0; b < 512; b = b + 1) sd_disk[i][b] = 8'h55;
        smc_gpio_cmd(8'h60);
        smc_gpio_addr(8'd16);
        smc_gpio_addr(8'd0);
        smc_gpio_cmd(8'hD0);
        smc_gpio_wait_ready();
        check8("8MB 528B Odd LBA 16[0]",     sd_disk[16][0],   8'h55); // Neighbor block 0 untouched!
        check8("8MB 528B Odd LBA 16[255]",   sd_disk[16][255], 8'h55);
        check8("8MB 528B Odd LBA 16[256]",   sd_disk[16][256], 8'hFF);
        check8("8MB 528B Odd LBA 16[511]",   sd_disk[16][511], 8'hFF);
        check8("8MB 528B Odd LBA 17[0]",     sd_disk[17][0],   8'hFF);
        check8("8MB 528B Odd LBA 32[511]",   sd_disk[32][511], 8'hFF);
        check8("8MB 528B Odd LBA 33[0]",     sd_disk[33][0],   8'h55); // Neighbor block 2 untouched!
        smc_gpio_select(1'b0);
        $display("  [TEST 9] PASS");

        // =====================================================================
        // TEST 10: 128 MB 528B/Page 4-Byte Address Erase & 16-bit sd_buff_din16 Check
        // =====================================================================
        $display("[TEST 10] 128 MB 528B 4-Byte Erase & sd_buff_din16 Integrity...");
        mount_card(64'd138_412_032, 1'b0); // 128 MB 528B/page!
        if (!u_smc.is_528 || !u_smc.addr_4byte || u_smc.has_fmt2_hdr || u_smc.id_bytes[1] !== 8'h79) begin
            $display("FAIL [TEST 10]: 128MB 528B geometry wrong!");
            errors = errors + 1;
        end
        smc_gpio_select(1'b1);
        // Erase block at page 0x02_0020 (block 0x1001 = 4097 -> LBA start = 4097 * 33 = 135201 = 0x21021, last LBA = 0x21041)
        smc_gpio_cmd(8'h60);
        smc_gpio_addr(8'h20);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'h02);
        smc_gpio_cmd(8'hD0);
        smc_gpio_wait_ready();
        if (last_wr_lba !== 32'h0002_1041) begin
            $display("FAIL [TEST 10]: Expected 128MB 528B last_wr_lba=0x00021041, got 0x%08X", last_wr_lba);
            errors = errors + 1;
        end
        if (din16_mismatch != 0) begin
            $display("FAIL [TEST 10]: sd_buff_din16 had %0d mismatches vs 8-bit sd_buff_din!", din16_mismatch);
            errors = errors + 1;
        end
        smc_gpio_select(1'b0);
        $display("  [TEST 10] PASS");

        // =====================================================================
        // TEST 11: MAME / GeePee32 Format-2 .smc (1024-Byte Header + 528B/page)
        //          Verifies 16/32/64/128MB size detect, 3-byte ID, 0x30/0x65 UID,
        //          +2 LBA bias, single-sector 0x50 OOB scan, & Erase/Program bias!
        // =====================================================================
        $display("[TEST 11] Format-2 .smc (1024B Header + 528B/page): ID, UID (0x30/0x65), +2 Bias & Fast 0x50...");
        use_ram_disk = 1'b1;
        for (i = 0; i < 128; i = i + 1)
            for (int b = 0; b < 512; b = b + 1) sd_disk[i][b] = 8'h00;

        // Populate Format-2 1024-byte header at LBA 0..1 (Toshiba 16MB ID-protected card)
        sd_disk[0][0] = 8'h98; // Toshiba Manufacturer ID
        sd_disk[0][1] = 8'h73; // 16 MB Device ID
        sd_disk[0][2] = 8'hA5; // SmartMedia ID-protected 3rd ID byte
        for (i = 0; i < 16; i = i + 1) begin
            sd_disk[0][256 + i] = 8'hA0 + i[7:0]; // 16-byte Card Unique ID (UID)
            sd_disk[0][272 + i] = 8'h50 + i[7:0]; // 16-byte UID OOB
        end

        // Populate NAND pages 0..35 starting at byte offset 1024 (LBA 2!)
        for (int p = 0; p < 36; p = p + 1) begin
            int base_byte;
            base_byte = 1024 + (p * 528);
            for (int k = 0; k < 528; k = k + 1) begin
                int abs_b, s_lba, s_off;
                abs_b = base_byte + k;
                s_lba = abs_b >> 9;
                s_off = abs_b & 511;
                if (s_lba < 128) begin
                    if (k < 512) sd_disk[s_lba][s_off] = ((p * 23 + k * 7) ^ 8'h4D) & 8'hFF;
                    else         sd_disk[s_lba][s_off] = ((p * 11 + (k - 512) * 5) ^ 8'h9E) & 8'hFF;
                end
            end
        end

        // Verify ALL Format-2 sizes classify accurately (not bumped to next 512B tier!)
        mount_card(64'd34_604_032, 1'b0); // 32 MB Format-2 (Astonishia Story R)
        if (!u_smc.is_528 || !u_smc.has_fmt2_hdr || u_smc.addr_4byte) begin
            $display("FAIL [TEST 11]: 32MB Format-2 misclassified! is_528=%0b fmt2=%0b 4b=%0b", u_smc.is_528, u_smc.has_fmt2_hdr, u_smc.addr_4byte);
            errors = errors + 1;
        end
        mount_card(64'd69_207_040, 1'b0); // 64 MB Format-2
        if (!u_smc.is_528 || !u_smc.has_fmt2_hdr || !u_smc.addr_4byte) begin
            $display("FAIL [TEST 11]: 64MB Format-2 misclassified!");
            errors = errors + 1;
        end
        mount_card(64'd138_413_056, 1'b0); // 128 MB Format-2
        if (!u_smc.is_528 || !u_smc.has_fmt2_hdr || !u_smc.addr_4byte) begin
            $display("FAIL [TEST 11]: 128MB Format-2 misclassified!");
            errors = errors + 1;
        end

        // Mount 16 MB Format-2 (17,302,528 B — Blue Angelo, Dooly Soccer, Dungeon & Guarder)
        mount_card(64'd17_302_528, 1'b0);
        if (!u_smc.is_528 || !u_smc.has_fmt2_hdr || u_smc.addr_4byte) begin
            $display("FAIL [TEST 11]: 16MB Format-2 misclassified!");
            errors = errors + 1;
        end

        smc_gpio_select(1'b1);
        // 11a. Verify 3-byte Read ID (0x90) came from Format-2 header: 0x98, 0x73, 0xA5
        begin
            logic [7:0] id2;
            smc_gpio_cmd(8'h90);
            smc_gpio_addr(8'h00);
            smc_gpio_read(mfg);
            smc_gpio_read(dev);
            smc_gpio_read(id2);
            check8("Fmt2 ReadID[0]", mfg, 8'h98);
            check8("Fmt2 ReadID[1]", dev, 8'h73);
            check8("Fmt2 ReadID[2]", id2, 8'hA5);
            // Also check non-zero address cycle on 0x90 (addr=1 -> dev_id directly)
            smc_gpio_cmd(8'h90);
            smc_gpio_addr(8'h01);
            smc_gpio_read(dev);
            check8("Fmt2 ReadID(addr=1)", dev, 8'h73);
        end

        // 11b. Verify 0x30 -> 0x65 SmartMedia Card Unique ID (UID) read mode
        smc_gpio_cmd(8'h30);
        smc_gpio_cmd(8'h65);
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'h00);
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("Fmt2 UID[%0d]", i), d, 8'hA0 + i[7:0]);
        end
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("Fmt2 ~UID[%0d]", i), d, ~(8'hA0 + i[7:0]));
        end
        // Read UID OOB via 0x50 while still in 30/65 mode
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'h00);
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("Fmt2 UID OOB[%0d]", i), d, 8'h50 + i[7:0]);
        end
        smc_gpio_cmd(8'hFF); // Exit 30/65 mode!

        // 11c. Fast 1-sector 0x50 OOB scan on Page 0 & Page 32 (MUST issue only 1 SD read each!)
        prev_fetches = sd_fetch_count;
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        if ((sd_fetch_count - prev_fetches) != 1 || last_sd_lba != 32'd3) begin
            $display("FAIL [TEST 11]: Expected 1 SD read at LBA 3 for Fmt2 P=0 0x50, got cnt=%0d lba=%0d",
                     sd_fetch_count - prev_fetches, last_sd_lba);
            errors = errors + 1;
        end
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("Fmt2 P=0 FastOOB[%0d]", i), d, ((i * 5) ^ 8'h9E) & 8'hFF);
        end

        // 11d. Full data + OOB read of Page 1 (byte offset 1024 + 528 = LBA 3 off 16 .. LBA 4 off 31)
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd1);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        for (i = 0; i < 512; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("Fmt2 P=1 Data[%0d]", i), d, ((23 + i * 7) ^ 8'h4D) & 8'hFF);
        end
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("Fmt2 P=1 OOB[%0d]", i), d, ((11 + i * 5) ^ 8'h9E) & 8'hFF);
        end

        // 11e. Block Erase Block 0 on Format-2 MUST preserve LBA 0..1 header and erase LBA 2..34!
        smc_gpio_cmd(8'h60);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_cmd(8'hD0);
        smc_gpio_wait_ready();
        check8("Fmt2 Header LBA0[0] Preserved", sd_disk[0][0], 8'h98);
        check8("Fmt2 Header LBA0[2] Preserved", sd_disk[0][2], 8'hA5);
        check8("Fmt2 Block0 LBA2[0] Erased",    sd_disk[2][0], 8'hFF);
        check8("Fmt2 Block0 LBA34[511] Erased", sd_disk[34][511], 8'hFF);
        check8("Fmt2 Block1 LBA35[0] Intact",   sd_disk[35][0], ((32 * 23) ^ 8'h4D) & 8'hFF);
        smc_gpio_select(1'b0);
        $display("  [TEST 11] PASS");

        // =====================================================================
        // TEST 12: Flat 512B Virtual CIS + SSFDC Zone Spare Blocks (1001..1023)
        //          + Auto-Detect of 512B Image with Existing CIS at LBA 0
        // =====================================================================
        $display("[TEST 12] Flat 512B Virtual CIS, Zone Spare 0xFF & Existing-CIS Auto-Detect...");
        use_ram_disk = 1'b0;
        mount_card(64'd16_777_216, 1'b0); // Flat 16 MB 512B (LBA 0 != CIS -> Virtual CIS!)
        if (u_smc.raw_has_cis !== 1'b0) begin
            $display("FAIL [TEST 12]: Expected raw_has_cis==0 on flat 512B image!");
            errors = errors + 1;
        end
        smc_gpio_select(1'b1);

        // 12a. Read Physical Block 0 Page 0: MUST return Virtual CIS signature + OOB ba=0x0000 with 0 SD reads!
        prev_fetches = sd_fetch_count;
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        if (sd_fetch_count != prev_fetches) begin
            $display("FAIL [TEST 12]: Virtual CIS Block 0 should NOT issue SD read!");
            errors = errors + 1;
        end
        begin
            logic [7:0] cis_exp [0:9];
            cis_exp[0] = 8'h01; cis_exp[1] = 8'h03; cis_exp[2] = 8'hD9; cis_exp[3] = 8'h01; cis_exp[4] = 8'hFF;
            cis_exp[5] = 8'h18; cis_exp[6] = 8'h02; cis_exp[7] = 8'hDF; cis_exp[8] = 8'h01; cis_exp[9] = 8'h20;
            for (i = 0; i < 10; i = i + 1) begin
                smc_gpio_read(d);
                check8($sformatf("Virtual CIS[%0d]", i), d, cis_exp[i]);
            end
        end
        // Read OOB of Physical Block 0 Page 0 -> ba MUST be 0x0000 (NOT 0x1000!)
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        for (i = 0; i < 16; i = i + 1) smc_gpio_read(oob[i]);
        check8("CIS OOB BA1 Hi", oob[6],  8'h00);
        check8("CIS OOB BA1 Lo", oob[7],  8'h00);
        check8("CIS OOB BA2 Hi", oob[11], 8'h00);
        check8("CIS OOB BA2 Lo", oob[12], 8'h00);

        // 12b. Read Physical Block 1 Page 0 (ppage 32): MUST map to log_blk=0 (ba=0x1000) & read file LBA 0!
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd32);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        if (last_sd_lba != 32'd0) begin
            $display("FAIL [TEST 12]: Physical Block 1 Page 0 should read file LBA 0, got %0d!", last_sd_lba);
            errors = errors + 1;
        end
        smc_gpio_read(d);
        check8("PBlk1 Pg0 == File LBA0[0]", d, expected_page_byte(32'd0, 0));
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd32);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        for (i = 0; i < 16; i = i + 1) smc_gpio_read(oob[i]);
        check8("PBlk1 OOB BA1 Hi (log_blk=0)", oob[6], 8'h10);
        check8("PBlk1 OOB BA1 Lo (log_blk=0)", oob[7], 8'h01); // parity({5'b00010, 10'd0}) = 1

        // 12c. Spare Block 1001 (ppage = 1001*32 = 32032 = 0x7D20): MUST return all 0xFF OOB (0 SD reads)!
        prev_fetches = sd_fetch_count;
        smc_gpio_cmd(8'h50);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'h20);
        smc_gpio_addr(8'h7D);
        smc_gpio_wait_ready();
        if (sd_fetch_count != prev_fetches) begin
            $display("FAIL [TEST 12]: Spare block 1001 should NOT issue SD read!");
            errors = errors + 1;
        end
        for (i = 0; i < 16; i = i + 1) begin
            smc_gpio_read(d);
            check8($sformatf("Spare Blk 1001 OOB[%0d]", i), d, 8'hFF);
        end
        smc_gpio_select(1'b0);

        // 12d. Mount a 512B image whose LBA 0 ALREADY has a CIS signature -> raw_has_cis MUST be 1!
        use_ram_disk = 1'b1;
        for (i = 0; i < 512; i = i + 1) sd_disk[0][i] = 8'hFF;
        sd_disk[0][0] = 8'h01; sd_disk[0][1] = 8'h03; sd_disk[0][2] = 8'hD9; sd_disk[0][3] = 8'h01; sd_disk[0][4] = 8'hFF;
        sd_disk[0][5] = 8'h18; sd_disk[0][6] = 8'h02; sd_disk[0][7] = 8'hDF; sd_disk[0][8] = 8'h01; sd_disk[0][9] = 8'h20;
        sd_disk[0][20] = 8'h77; // Custom byte inside image's own CIS block!
        mount_card(64'd16_777_216, 1'b0);
        if (u_smc.raw_has_cis !== 1'b1) begin
            $display("FAIL [TEST 12]: Expected raw_has_cis==1 when LBA 0 has CIS signature!");
            errors = errors + 1;
        end
        smc_gpio_select(1'b1);
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd20);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        smc_gpio_read(d);
        check8("Existing CIS Image Byte 20", d, 8'h77);
        smc_gpio_select(1'b0);
        $display("  [TEST 12] PASS");

        // =====================================================================
        // TEST 13: Lazy Sequential Row Read Across Page Boundary & Busy-Safe GPIO Read
        // =====================================================================
        $display("[TEST 13] Lazy Sequential Row Read & Busy-Safe GPIO Read...");
        use_ram_disk = 1'b0;
        mount_card(64'd16_777_216, 1'b0);
        smc_gpio_select(1'b1);
        // Start at ppage 32 (file LBA 0), col 527 (actually use 0x50 col 15 -> byte 527!)
        smc_gpio_cmd(8'h00);
        smc_gpio_addr(8'd0);
        smc_gpio_addr(8'd32);
        smc_gpio_addr(8'd0);
        smc_gpio_wait_ready();
        // Read all 528 bytes of ppage 32 (file LBA 0)
        for (i = 0; i < 528; i = i + 1) smc_gpio_read(d);
        // Continue reading byte 528 WITHOUT a new command -> lazy sequential row read fetches ppage 33 (file LBA 1)!
        gpio_wr(7'h08, 32'h0000_0000); // PBCON=read
        gpio_wr(7'h24, 32'h0000_0140); // nRE=1, nCE=0
        gpio_wr(7'h24, 32'h0000_0040); // nRE=0 -> triggers lazy fetch of ppage 33 + latches gpio_rd_pending!
        smc_gpio_wait_ready();         // waits for SD fetch + pending GPIO read completion!
        begin
            logic [31:0] pb;
            gpio_rd(7'h0C, pb);
            gpio_wr(7'h24, 32'h0000_0140);
            check8("Seq Row Read P33 Byte 0 (File LBA 1)", pb[7:0], expected_page_byte(32'd1, 0));
        end
        smc_gpio_read(d);
        check8("Seq Row Read P33 Byte 1 (File LBA 1)", d, expected_page_byte(32'd1, 1));
        smc_gpio_select(1'b0);
        $display("  [TEST 13] PASS");

        if (errors == 0) begin
            $display("PASS: All 13 tb_smc SmartMedia checks passed (0 errors)!");
            $finish;
        end else begin
            $display("FAIL: tb_smc finished with %0d error(s)!", errors);
            $fatal(1, "tb_smc failed");
        end
    end

endmodule
