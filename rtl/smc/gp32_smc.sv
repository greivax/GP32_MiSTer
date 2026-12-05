// gp32_smc.sv — SmartMedia NAND Flash Controller, hps_io SD R/W Sector Cache & Streaming SSFDC OOB/ECC
// Supports BOTH real GP32 GPIO SmartMedia protocol (PBDAT[7:0] + PDDAT/PEDAT, verified against MAME gp32.cpp)
// AND the 8-bit 0x0200_0000 bus port.
// Supported .smc formats (auto-detected on img_mounted + LBA 0 header probe):
//   1. MAME / GeePee32 Format-2 (4/8/16/32/64/128 MB: pages*528 + 1024-byte header w/ ID[0..2] + 16B UID)
//   2. Raw 528-byte/page NAND dumps (4/8/16/32/64/128 MB: Data + raw 16-byte OOB)
//   3. Raw 512-byte/page .smc images (4/8/16/32/64/128 MB: auto-detects existing CIS vs flat FAT image
//      and synthesizes SSFDC Block 0 CIS/IDI, per-zone 1000-block LBA mapping, 24 spare blocks/zone, & ECC)
`timescale 1ns/1ps

module gp32_smc (
    input  logic        clk_sys,
    input  logic        rst_sys,

    // 8-bit NAND Bus Port (from s3c2400_bus at 0x0200_0000)
    input  logic        bus_req,
    input  logic        bus_we,
    input  logic [7:0]  bus_wdata,
    output logic [7:0]  bus_rdata,
    output logic        bus_ready,

    // SmartMedia Control & GPIO Data Pins (from/to s3c2400_gpio, verified against MAME gp32.cpp)
    input  logic        smc_pb_read,      // ~PBCON[0] (1=read direction on PBDAT[7:0])
    input  logic [7:0]  smc_datatx,       // PBDAT[7:0] write data from CPU
    input  logic        smc_nre,          // Read Enable strobe (PDDAT[8], active low)
    input  logic        smc_nwe,          // Write Enable strobe (PEDAT[3], active low)
    input  logic        smc_cle,          // Command Latch Enable (PEDAT[5], active high)
    input  logic        smc_ale,          // Address Latch Enable (PEDAT[4], active high)
    input  logic        smc_nce,          // Chip Enable (PDDAT[7], active low)
    input  logic        smc_nwp,          // Write Protect from host (PDDAT[6], active low; unused input)
    output logic [7:0]  smc_datarx,       // PBDAT[7:0] read data to CPU
    output logic        smc_rnb,          // Ready/nBusy (PDDAT[9]: 1=Ready, 0=Busy)
    output logic        smc_busy,         // High during active NAND data/prog/erase SD I/O (for bus deferral)
    output logic        smc_cd_n,         // Card Detect (PEDAT[2]: 0=Inserted, 1=Removed)
    output logic        smc_wp_n,         // Write Protect switch (PDDAT[6]: 1=Writable, 0=RO)

    // hps_io SD Block Interface (512-byte sectors)
    input  logic        img_mounted,      // 1-cycle pulse on mount/unmount
    input  logic        img_readonly,
    input  logic [63:0] img_size,         // Mounted .smc byte size (0 = unmounted)
    output logic [31:0] sd_lba,
    output logic        sd_rd,
    output logic        sd_wr,
    input  logic        sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din,
    output logic [15:0] sd_buff_din16,    // 1-cycle {odd, even} read at sd_buff_addr[8:1] for hps_io(WIDE=1)
    input  logic        sd_buff_wr
);

    logic unused_nwp;
    assign unused_nwp = smc_nwp;

    // -------------------------------------------------------------------------
    // Card Geometry & Format State (auto-detected on img_mounted + LBA 0 probe)
    // -------------------------------------------------------------------------
    logic        card_present;
    logic        card_readonly;
    logic [7:0]  id_bytes [0:2];  // 3-byte NAND ID: [0]=Mfr (0xEC/0x98), [1]=DevID, [2]=Option (0xA5/0x00)
    logic [7:0]  hdr_id0, hdr_id1, hdr_id2;
    logic        addr_4byte;      // 0 = 3-byte addr (4-32MB), 1 = 4-byte addr (64/128MB)
    logic        is_4mb;          // 1 = 4MB (512 blocks, 16 pg/blk, 500 logical blocks)
    logic        is_8mb;          // 1 = 16 pages/block (4/8MB), 0 = 32 pages/block (16-128MB)
    logic        is_528;          // 0 = 512B/page (synth OOB/ECC), 1 = 528B/page (raw OOB)
    logic        has_fmt2_hdr;    // 1 = 1024-byte MAME/GeePee32 Format-2 header (+2 LBA bias)
    logic        raw_has_cis;     // 1 = 512B/page image already contains CIS in Physical Block 0
    logic        cis_match_ok;    // Accumulator during OP_READ_HDR checking 10-byte CIS signature
    logic [23:0] total_pages;     // Total physical NAND pages on mounted card

    // SmartMedia Format-2 Card Unique ID (UID) for 0x30 -> 0x65 copy-protection reads
    logic [7:0]  uid_data [0:15];
    logic [7:0]  uid_oob  [0:15];

    assign smc_cd_n = ~card_present;
    assign smc_wp_n = card_present ? ~card_readonly : 1'b1;

    // -------------------------------------------------------------------------
    // State Types
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        MODE_IDLE   = 3'd0,
        MODE_READ   = 3'd1,
        MODE_ID     = 3'd2,
        MODE_STATUS = 3'd3,
        MODE_PROG   = 3'd4,
        MODE_ERASE  = 3'd5,
        MODE_30     = 3'd6
    } nand_mode_t;

    typedef enum logic [1:0] {
        AREA_A = 2'd0, // 0..255
        AREA_B = 2'd1, // 256..511
        AREA_C = 2'd2  // 512..527 (OOB)
    } nand_area_t;

    typedef enum logic [2:0] {
        OP_NONE        = 3'd0,
        OP_READ        = 3'd1,
        OP_PROG_DIRECT = 3'd2,
        OP_PROG_RMW    = 3'd3,
        OP_ERASE       = 3'd4,
        OP_READ_HDR    = 3'd5
    } sd_op_t;

    typedef enum logic [3:0] {
        SD_IDLE        = 4'd0,
        SD_RD_REQ      = 4'd1,
        SD_RD_WAIT_ACK = 4'd2,
        SD_MERGE       = 4'd3,
        SD_FILL_FF     = 4'd4,
        SD_WR_REQ      = 4'd5,
        SD_WR_WAIT_ACK = 4'd6,
        SD_PREFETCH    = 4'd7,
        SD_FILL_VIRT   = 4'd8
    } sd_state_t;

    nand_mode_t  mode;
    nand_area_t  area;
    sd_op_t      sd_op;
    sd_state_t   sd_state;

    logic        mode_3065;       // 1 = SmartMedia UID read mode active (0x30 -> 0x65)
    logic [2:0]  addr_cnt;
    logic [23:0] req_page;
    logic [23:0] cached_page;
    logic        cache_valid;
    logic [23:0] oob_cached_page;
    logic        oob_cache_valid;
    logic        fetch_pending;
    logic [23:0] pending_page;
    logic        pending_oob_only;
    logic        seq_need_fetch;  // Lazy sequential row read: fetch next page only if read continues past byte 527
    logic [9:0]  byte_ptr;        // 0..528 within page
    logic [1:0]  id_idx;
    logic        status_fail;

    // Cached 512B/page OOB metadata for currently loaded page
    logic [9:0]  cached_log_blk;
    logic        cached_is_cis;
    logic        cached_is_spare;

    // Active SD operation bookkeeping
    logic [23:0] op_page;
    logic [8:0]  op_off0;         // Byte offset within LBA0 (0, 16, ..., 496) for 528B mode
    logic        op_sub_sec;      // 0 = LBA0, 1 = LBA0 + 1 (528B mode)
    logic        op_oob_only;     // 1 = 528B AREA_C single-sector fetch (LBA0 + 1 only)
    logic        op_virt_cis;     // 1 = SD_FILL_VIRT writes CIS/IDI sector, 0 = 0xFF
    logic [5:0]  op_rem_secs;     // Remaining sectors to process
    logic        erase_pre_rmw;   // 4/8MB 528B odd block: RMW first sector [256..511] -> 0xFF
    logic        erase_post_rmw;  // 4/8MB 528B even block: schedule post RMW [0..255] -> 0xFF
    logic        erase_post_act;  // 4/8MB 528B even block: currently executing post RMW
    logic [23:0] sd_wd_cnt;       // Safety watchdog (~210 ms @ 80 MHz) if HPS never acks

    // Program staging range [prog_start_col, prog_end_col) and OOB staging registers
    logic [9:0]  prog_start_col;
    logic [9:0]  prog_end_col;
    logic [7:0]  prog_oob [0:15];
    logic [7:0]  oob_buf  [0:15]; // Raw 16-byte OOB loaded from 528B/page image

    // SD_MERGE / SD_FILL_FF / SD_FILL_VIRT 1-cycle pipeline registers
    logic [9:0]  merge_cnt;
    logic        merge_pipe_v;
    logic [8:0]  merge_pipe_idx;
    logic        merge_pipe_copy;
    logic        merge_pipe_mask;
    logic        merge_pipe_ff;
    logic        merge_pipe_is_oob;
    logic [7:0]  merge_pipe_oob_val;

    // -------------------------------------------------------------------------
    // M10K BRAM 1: 512-Byte Read Page Cache (Pure 1W + 1R SDP)
    // -------------------------------------------------------------------------
    logic [7:0]  page_buf [0:511];
    logic        page_wr_en;
    logic [8:0]  page_wr_addr;
    logic [7:0]  page_wr_data;
    logic [8:0]  buf_rd_addr;
    logic [7:0]  buf_rd_q;

    always_ff @(posedge clk_sys) begin
        if (page_wr_en) begin
            page_buf[page_wr_addr] <= page_wr_data;
        end
        buf_rd_q <= page_buf[buf_rd_addr];
    end

    // -------------------------------------------------------------------------
    // M10K BRAM 2: 512-Byte Program Staging Buffer (Pure 1W + 1R SDP)
    // -------------------------------------------------------------------------
    logic [7:0]  prog_buf [0:511];
    logic        prog_wr_en;
    logic [8:0]  prog_wr_addr;
    logic [7:0]  prog_wr_data;
    logic [8:0]  prog_rd_addr;
    logic [7:0]  prog_rd_q;

    always_ff @(posedge clk_sys) begin
        if (prog_wr_en) begin
            prog_buf[prog_wr_addr] <= prog_wr_data;
        end
        prog_rd_q <= prog_buf[prog_rd_addr];
    end

    // -------------------------------------------------------------------------
    // M10K BRAM 3 & 4: Split Even/Odd 512-Byte SD TX Sector Buffer
    // Provides 1-cycle simultaneous 16-bit sd_buff_din16 AND 8-bit sd_buff_din!
    // -------------------------------------------------------------------------
    logic [7:0]  sd_tx_even [0:255];
    logic [7:0]  sd_tx_odd  [0:255];
    logic        sd_tx_wr_en;
    logic [8:0]  sd_tx_wr_addr;
    logic [7:0]  sd_tx_wr_data;
    logic [7:0]  sd_tx_rd_addr;
    logic [7:0]  sd_tx_even_q;
    logic [7:0]  sd_tx_odd_q;
    logic        sd_din_lsb_q;

    always_ff @(posedge clk_sys) begin
        if (sd_tx_wr_en) begin
            if (!sd_tx_wr_addr[0]) begin
                sd_tx_even[sd_tx_wr_addr[8:1]] <= sd_tx_wr_data;
            end else begin
                sd_tx_odd[sd_tx_wr_addr[8:1]]  <= sd_tx_wr_data;
            end
        end
        sd_tx_even_q <= sd_tx_even[sd_tx_rd_addr];
        sd_tx_odd_q  <= sd_tx_odd[sd_tx_rd_addr];
        sd_din_lsb_q <= sd_buff_addr[0];
    end

    assign sd_buff_din   = sd_din_lsb_q ? sd_tx_odd_q : sd_tx_even_q;
    assign sd_buff_din16 = {sd_tx_odd_q, sd_tx_even_q};

    // -------------------------------------------------------------------------
    // Standard SSFDC v1.3 Card Information Structure (CIS/IDI) ROM Function
    // Used both for LBA 0 CIS signature auto-detection and Virtual Block 0 CIS
    // synthesis on flat 512B/page FAT .smc images.
    // -------------------------------------------------------------------------
    function automatic logic [7:0] cis_rom_byte(input logic [8:0] idx);
        logic [7:0] b;
        b = 8'hFF;
        if (idx >= 9'd256) begin
            // IDI (Identify Drive Information) upper 256 bytes
            b = 8'h00;
            case (idx[7:0])
                8'd0: b = 8'h84;
                8'd1: b = 8'h8A;
                default: b = 8'h00;
            endcase
        end else begin
            // SSFDC CIS Tuples (bytes 0..109, 0xFF padded to 255)
            case (idx[7:0])
                8'd0:   b = 8'h01; 8'd1:   b = 8'h03; 8'd2:   b = 8'hD9; 8'd3:   b = 8'h01;
                8'd4:   b = 8'hFF; 8'd5:   b = 8'h18; 8'd6:   b = 8'h02; 8'd7:   b = 8'hDF;
                8'd8:   b = 8'h01; 8'd9:   b = 8'h20; 8'd10:  b = 8'h04; 8'd11:  b = 8'h00;
                8'd12:  b = 8'h00; 8'd13:  b = 8'h00; 8'd14:  b = 8'h00; 8'd15:  b = 8'h21;
                8'd16:  b = 8'h02; 8'd17:  b = 8'h04; 8'd18:  b = 8'h01; 8'd19:  b = 8'h22;
                8'd20:  b = 8'h02; 8'd21:  b = 8'h01; 8'd22:  b = 8'h01; 8'd23:  b = 8'h22;
                8'd24:  b = 8'h03; 8'd25:  b = 8'h02; 8'd26:  b = 8'h04; 8'd27:  b = 8'h07;
                8'd28:  b = 8'h1A; 8'd29:  b = 8'h05; 8'd30:  b = 8'h01; 8'd31:  b = 8'h03;
                8'd32:  b = 8'h00; 8'd33:  b = 8'h02; 8'd34:  b = 8'h0F; 8'd35:  b = 8'h1B;
                8'd36:  b = 8'h08; 8'd37:  b = 8'hC0; 8'd38:  b = 8'hC0; 8'd39:  b = 8'hA1;
                8'd40:  b = 8'h01; 8'd41:  b = 8'h55; 8'd42:  b = 8'h08; 8'd43:  b = 8'h00;
                8'd44:  b = 8'h20; 8'd45:  b = 8'h1B; 8'd46:  b = 8'h0A; 8'd47:  b = 8'hC1;
                8'd48:  b = 8'h41; 8'd49:  b = 8'h99; 8'd50:  b = 8'h01; 8'd51:  b = 8'h55;
                8'd52:  b = 8'h64; 8'd53:  b = 8'hF0; 8'd54:  b = 8'hFF; 8'd55:  b = 8'hFF;
                8'd56:  b = 8'h20; 8'd57:  b = 8'h1B; 8'd58:  b = 8'h0C; 8'd59:  b = 8'h82;
                8'd60:  b = 8'h41; 8'd61:  b = 8'h18; 8'd62:  b = 8'hEA; 8'd63:  b = 8'h61;
                8'd64:  b = 8'hF0; 8'd65:  b = 8'h01; 8'd66:  b = 8'h07; 8'd67:  b = 8'hF6;
                8'd68:  b = 8'h03; 8'd69:  b = 8'h01; 8'd70:  b = 8'hEE; 8'd71:  b = 8'h1B;
                8'd72:  b = 8'h0C; 8'd73:  b = 8'h83; 8'd74:  b = 8'h41; 8'd75:  b = 8'h18;
                8'd76:  b = 8'hEA; 8'd77:  b = 8'h61; 8'd78:  b = 8'h70; 8'd79:  b = 8'h01;
                8'd80:  b = 8'h07; 8'd81:  b = 8'h76; 8'd82:  b = 8'h03; 8'd83:  b = 8'h01;
                8'd84:  b = 8'hEE; 8'd85:  b = 8'h15; 8'd86:  b = 8'h14; 8'd87:  b = 8'h05;
                8'd88:  b = 8'h00; 8'd89:  b = 8'h20; 8'd90:  b = 8'h20; 8'd91:  b = 8'h20;
                8'd92:  b = 8'h20; 8'd93:  b = 8'h20; 8'd94:  b = 8'h20; 8'd95:  b = 8'h20;
                8'd96:  b = 8'h00; 8'd97:  b = 8'h20; 8'd98:  b = 8'h20; 8'd99:  b = 8'h20;
                8'd100: b = 8'h20; 8'd101: b = 8'h00; 8'd102: b = 8'h30; 8'd103: b = 8'h2E;
                8'd104: b = 8'h30; 8'd105: b = 8'h00; 8'd106: b = 8'hFF; 8'd107: b = 8'h14;
                8'd108: b = 8'h00; 8'd109: b = 8'hFF;
                default: b = 8'hFF;
            endcase
        end
        cis_rom_byte = b;
    endfunction

    // -------------------------------------------------------------------------
    // Streaming SmartMedia SSFDC 256-Byte Hamming ECC Accumulators (512B mode)
    // Shared by incoming hps_io SD reads AND SD_FILL_VIRT (Virtual CIS / 0xFF).
    // -------------------------------------------------------------------------
    logic [7:0] ecc_lo_lp_odd, ecc_lo_lp_even;
    logic [5:0] ecc_lo_cp;
    logic [7:0] ecc_hi_lp_odd, ecc_hi_lp_even;
    logic [5:0] ecc_hi_cp;

    logic       ecc_in_en;
    logic [8:0] ecc_in_addr;
    logic [7:0] ecc_in_data;
    logic [7:0] virt_fill_byte;

    logic       in_bp;
    logic [5:0] in_cp;
    logic [7:0] in_idx;

    always_comb begin
        virt_fill_byte = op_virt_cis ? cis_rom_byte(merge_cnt[8:0]) : 8'hFF;

        if ((sd_state == SD_FILL_VIRT) && (merge_cnt < 10'd512)) begin
            ecc_in_en   = 1'b1;
            ecc_in_addr = merge_cnt[8:0];
            ecc_in_data = virt_fill_byte;
        end else begin
            ecc_in_en   = sd_buff_wr && (sd_op == OP_READ) && (!is_528);
            ecc_in_addr = sd_buff_addr;
            ecc_in_data = sd_buff_dout;
        end

        in_idx   = ecc_in_addr[7:0];
        in_bp    = ^ecc_in_data;
        in_cp[0] = ecc_in_data[6] ^ ecc_in_data[4] ^ ecc_in_data[2] ^ ecc_in_data[0];
        in_cp[1] = ecc_in_data[7] ^ ecc_in_data[5] ^ ecc_in_data[3] ^ ecc_in_data[1];
        in_cp[2] = ecc_in_data[5] ^ ecc_in_data[4] ^ ecc_in_data[1] ^ ecc_in_data[0];
        in_cp[3] = ecc_in_data[7] ^ ecc_in_data[6] ^ ecc_in_data[3] ^ ecc_in_data[2];
        in_cp[4] = ecc_in_data[3] ^ ecc_in_data[2] ^ ecc_in_data[1] ^ ecc_in_data[0];
        in_cp[5] = ecc_in_data[7] ^ ecc_in_data[6] ^ ecc_in_data[5] ^ ecc_in_data[4];
    end

    logic [7:0] ecc_lo_b0, ecc_lo_b1, ecc_lo_b2;
    logic [7:0] ecc_hi_b0, ecc_hi_b1, ecc_hi_b2;

    always_comb begin
        ecc_lo_b0 = ~{ecc_lo_lp_odd[3], ecc_lo_lp_even[3], ecc_lo_lp_odd[2], ecc_lo_lp_even[2],
                      ecc_lo_lp_odd[1], ecc_lo_lp_even[1], ecc_lo_lp_odd[0], ecc_lo_lp_even[0]};
        ecc_lo_b1 = ~{ecc_lo_lp_odd[7], ecc_lo_lp_even[7], ecc_lo_lp_odd[6], ecc_lo_lp_even[6],
                      ecc_lo_lp_odd[5], ecc_lo_lp_even[5], ecc_lo_lp_odd[4], ecc_lo_lp_even[4]};
        ecc_lo_b2 = {~ecc_lo_cp[5], ~ecc_lo_cp[4], ~ecc_lo_cp[3], ~ecc_lo_cp[2],
                     ~ecc_lo_cp[1], ~ecc_lo_cp[0], 2'b11};

        ecc_hi_b0 = ~{ecc_hi_lp_odd[3], ecc_hi_lp_even[3], ecc_hi_lp_odd[2], ecc_hi_lp_even[2],
                      ecc_hi_lp_odd[1], ecc_hi_lp_even[1], ecc_hi_lp_odd[0], ecc_hi_lp_even[0]};
        ecc_hi_b1 = ~{ecc_hi_lp_odd[7], ecc_hi_lp_even[7], ecc_hi_lp_odd[6], ecc_hi_lp_even[6],
                      ecc_hi_lp_odd[5], ecc_hi_lp_even[5], ecc_hi_lp_odd[4], ecc_hi_lp_even[4]};
        ecc_hi_b2 = {~ecc_hi_cp[5], ~ecc_hi_cp[4], ~ecc_hi_cp[3], ~ecc_hi_cp[2],
                     ~ecc_hi_cp[1], ~ecc_hi_cp[0], 2'b11};
    end

    // -------------------------------------------------------------------------
    // Synthesized 16-Byte OOB Spare Mux (512B/page mode, bytes 0..15)
    //   - Spare / unused blocks (blocks 1001..1023 in Zone 0, 1000..1023 in Zones 1..7): all 0xFF
    //   - Physical Block 0 Page 0 (CIS/IDI): ba = 0x0000 + exact Hamming ECC
    //   - Valid Data Blocks: ba = {5'b00010, log_blk[9:0], even_parity} + exact Hamming ECC
    // -------------------------------------------------------------------------
    logic       ba_parity;
    logic [7:0] ba_hi, ba_lo;
    logic [3:0] oob_idx;
    logic [7:0] oob_synth_byte;

    always_comb begin
        ba_parity = ^({5'b00010, cached_log_blk});
        if (cached_is_cis) begin
            ba_hi = 8'h00;
            ba_lo = 8'h00;
        end else begin
            ba_hi = {5'b00010, cached_log_blk[9:7]};
            ba_lo = {cached_log_blk[6:0], ba_parity};
        end

        oob_synth_byte = 8'hFF;
        if (cached_is_spare) begin
            oob_synth_byte = 8'hFF;
        end else begin
            case (oob_idx)
                4'd0:    oob_synth_byte = 8'hFF;    // Reserved
                4'd1:    oob_synth_byte = 8'hFF;    // Reserved
                4'd2:    oob_synth_byte = 8'hFF;    // Reserved
                4'd3:    oob_synth_byte = 8'hFF;    // Reserved
                4'd4:    oob_synth_byte = 8'hFF;    // Data Status (valid)
                4'd5:    oob_synth_byte = 8'hFF;    // Block Status (good block)
                4'd6:    oob_synth_byte = ba_hi;    // Block Address Field 1 (MSB)
                4'd7:    oob_synth_byte = ba_lo;    // Block Address Field 1 (LSB)
                4'd8:    oob_synth_byte = ecc_hi_b0;// Upper 256B ECC byte 0
                4'd9:    oob_synth_byte = ecc_hi_b1;// Upper 256B ECC byte 1
                4'd10:   oob_synth_byte = ecc_hi_b2;// Upper 256B ECC byte 2
                4'd11:   oob_synth_byte = ba_hi;    // Block Address Field 2 (MSB copy)
                4'd12:   oob_synth_byte = ba_lo;    // Block Address Field 2 (LSB copy)
                4'd13:   oob_synth_byte = ecc_lo_b0;// Lower 256B ECC byte 0
                4'd14:   oob_synth_byte = ecc_lo_b1;// Lower 256B ECC byte 1
                4'd15:   oob_synth_byte = ecc_lo_b2;// Lower 256B ECC byte 2
                default: oob_synth_byte = 8'hFF;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // GPIO Full-Condition Edge Detectors & Bus Event Arbitrator
    // Matches MAME gp32.cpp smc_update() semantics regardless of PBCON/PDDAT/PEDAT order.
    // -------------------------------------------------------------------------
    logic        gpio_wr_cond;
    logic        gpio_rd_cond;
    logic        prev_gpio_wr_cond;
    logic        prev_gpio_rd_cond;
    logic        gpio_wr_evt;
    logic        gpio_rd_evt;
    logic        gpio_rd_pending;

    logic        bus_pending;
    logic        bus_pending_we;
    logic [7:0]  bus_pending_wdata;
    logic        bus_wait_sd;

    logic        evt_wr;
    logic        evt_rd;
    logic        evt_from_bus;
    logic [7:0]  evt_wdata;

    logic        smc_ready_now;
    assign smc_ready_now = (sd_state == SD_IDLE) && (!fetch_pending);
    assign smc_rnb       = smc_ready_now && (!gpio_rd_pending);
    assign smc_busy      = ((sd_state != SD_IDLE) && (sd_op != OP_READ_HDR)) || fetch_pending || gpio_rd_pending;
    assign buf_rd_addr   = byte_ptr[8:0];
    assign oob_idx       = byte_ptr[3:0];

    always_comb begin
        gpio_wr_cond = (!smc_nce) && (!smc_pb_read) && (!smc_nwe);
        gpio_rd_cond = (!smc_nce) && smc_pb_read && smc_nwe && (!smc_cle) && (!smc_ale) && (!smc_nre);
        gpio_wr_evt  = gpio_wr_cond && (!prev_gpio_wr_cond);
        gpio_rd_evt  = gpio_rd_cond && (!prev_gpio_rd_cond);

        evt_wr       = 1'b0;
        evt_rd       = 1'b0;
        evt_from_bus = 1'b0;
        evt_wdata    = 8'h00;

        if (gpio_wr_evt) begin
            evt_wr    = 1'b1;
            evt_wdata = smc_datatx;
        end else if (gpio_rd_evt && ((mode != MODE_READ) || mode_3065 || (smc_ready_now && (!seq_need_fetch)))) begin
            evt_rd    = 1'b1;
        end else if (gpio_rd_pending && smc_ready_now && (!seq_need_fetch)) begin
            evt_rd    = 1'b1;
        end else if (bus_pending && (!smc_nce)) begin
            if (bus_pending_we) begin
                evt_wr       = 1'b1;
                evt_from_bus = 1'b1;
                evt_wdata    = bus_pending_wdata;
            end else if ((mode == MODE_STATUS) || mode_3065 || (smc_ready_now && (!bus_wait_sd) && (!seq_need_fetch))) begin
                evt_rd       = 1'b1;
                evt_from_bus = 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Combinational Current Read Byte
    // -------------------------------------------------------------------------
    logic [7:0] curr_read_byte;
    always_comb begin
        curr_read_byte = 8'hFF;
        if (!card_present) begin
            curr_read_byte = 8'hFF;
        end else begin
            case (mode)
                MODE_READ: begin
                    if (mode_3065) begin
                        // SmartMedia Card Unique ID (UID) read area (0x30 -> 0x65)
                        if (byte_ptr < 10'd256) begin
                            curr_read_byte = byte_ptr[4] ? (~uid_data[byte_ptr[3:0]]) : uid_data[byte_ptr[3:0]];
                        end else if ((byte_ptr < 10'd272) || ((byte_ptr >= 10'd512) && (byte_ptr < 10'd528))) begin
                            curr_read_byte = uid_oob[byte_ptr[3:0]];
                        end else begin
                            curr_read_byte = 8'hFF;
                        end
                    end else if (byte_ptr < 10'd512) begin
                        curr_read_byte = buf_rd_q;
                    end else begin
                        curr_read_byte = is_528 ? oob_buf[oob_idx] : oob_synth_byte;
                    end
                end
                MODE_ID: begin
                    case (id_idx)
                        2'd0:    curr_read_byte = id_bytes[0];
                        2'd1:    curr_read_byte = id_bytes[1];
                        2'd2:    curr_read_byte = id_bytes[2];
                        default: curr_read_byte = 8'h00;
                    endcase
                end
                MODE_STATUS: begin
                    // Bit 7: nWP (1=writable), Bit 6: Ready/nBusy (1=ready), Bit 0: 0=Pass / 1=Fail
                    curr_read_byte = {smc_wp_n, smc_rnb, 5'b00000, status_fail};
                end
                default: begin
                    curr_read_byte = 8'hFF;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Combinational BRAM Write/Read Port Steering & SD_MERGE Indexing
    // -------------------------------------------------------------------------
    logic [10:0] rd_pidx;
    logic        rd_pidx_valid;
    logic        rd_is_oob_wr;
    logic [3:0]  rd_oob_wr_idx;

    logic [10:0] m_pidx;
    logic        m_pidx_valid;
    logic        m_in_prog_range;
    logic        m_is_oob;
    logic        m_force_ff;
    logic [7:0]  m_sd_tx_cur;
    logic [7:0]  m_prog_val;

    always_comb begin
        // 1. Incoming sd_buff_wr / SD_FILL_VIRT decoding for page_buf & oob_buf
        rd_pidx       = 11'd0;
        rd_pidx_valid = 1'b0;
        rd_is_oob_wr  = 1'b0;
        rd_oob_wr_idx = 4'd0;

        page_wr_en    = 1'b0;
        page_wr_addr  = 9'd0;
        page_wr_data  = sd_buff_dout;

        if ((sd_state == SD_FILL_VIRT) && (merge_cnt < 10'd512)) begin
            page_wr_en   = 1'b1;
            page_wr_addr = merge_cnt[8:0];
            page_wr_data = virt_fill_byte;
        end else if (sd_buff_wr && (sd_op == OP_READ)) begin
            if (!is_528) begin
                page_wr_en   = 1'b1;
                page_wr_addr = sd_buff_addr;
            end else if (!op_sub_sec) begin
                // 528B Sector 0 (LBA0): bytes [op_off0 .. 511] -> page [0 .. 511 - op_off0]
                if (sd_buff_addr >= op_off0) begin
                    page_wr_en   = 1'b1;
                    page_wr_addr = sd_buff_addr - op_off0;
                end
            end else begin
                // 528B Sector 1 (LBA0 + 1): page_idx = (512 - op_off0) + sd_buff_addr
                rd_pidx       = (11'd512 - {2'd0, op_off0}) + {2'd0, sd_buff_addr};
                rd_pidx_valid = (rd_pidx < 11'd528);
                if (rd_pidx < 11'd512) begin
                    // In AREA_C OOB-only mode, preserve main page_buf contents
                    page_wr_en   = !op_oob_only;
                    page_wr_addr = rd_pidx[8:0];
                end else if (rd_pidx_valid) begin
                    rd_is_oob_wr  = 1'b1;
                    rd_oob_wr_idx = rd_pidx[3:0];
                end
            end
        end

        // 2. Program staging buffer write (from CPU 0x80 data writes)
        prog_wr_en   = evt_wr && (!smc_cle) && (!smc_ale) && (mode == MODE_PROG) && (byte_ptr < 10'd512);
        prog_wr_addr = byte_ptr[8:0];
        prog_wr_data = evt_wdata;

        // 3. SD_MERGE combinational index & mask decoding (Stage 0 -> Stage 1)
        m_pidx          = 11'd0;
        m_pidx_valid    = 1'b0;
        m_in_prog_range = 1'b0;
        m_is_oob        = 1'b0;
        m_force_ff      = 1'b0;

        if (sd_op == OP_PROG_DIRECT) begin
            m_pidx          = {1'b0, merge_cnt};
            m_pidx_valid    = (merge_cnt < 10'd512);
            m_in_prog_range = m_pidx_valid;
        end else if (sd_op == OP_PROG_RMW) begin
            if (!is_528) begin
                m_pidx       = {1'b0, merge_cnt};
                m_pidx_valid = (merge_cnt < 10'd512);
            end else if (!op_sub_sec) begin
                m_pidx_valid = (merge_cnt[8:0] >= op_off0) && (merge_cnt < 10'd512);
                m_pidx       = {2'd0, merge_cnt[8:0] - op_off0};
            end else begin
                m_pidx       = (11'd512 - {2'd0, op_off0}) + {1'b0, merge_cnt};
                m_pidx_valid = (merge_cnt < 10'd512) && (m_pidx < 11'd528);
            end
            m_in_prog_range = m_pidx_valid && (m_pidx >= {1'b0, prog_start_col}) && (m_pidx < {1'b0, prog_end_col});
            m_is_oob        = m_pidx_valid && (m_pidx >= 11'd512);
        end else if (sd_op == OP_ERASE) begin
            if (erase_pre_rmw) begin
                m_force_ff = (merge_cnt < 10'd512) && (merge_cnt[8:0] >= 9'd256);
            end else if (erase_post_act) begin
                m_force_ff = (merge_cnt < 10'd512) && (merge_cnt[8:0] < 9'd256);
            end
        end

        prog_rd_addr  = m_pidx[8:0];
        sd_tx_rd_addr = (sd_state == SD_MERGE) ? merge_cnt[8:1] : sd_buff_addr[8:1];

        // 4. SD_TX write port steering (incoming RMW read / SD_FILL_FF / SD_MERGE commit)
        m_sd_tx_cur   = merge_pipe_idx[0] ? sd_tx_odd_q : sd_tx_even_q;
        m_prog_val    = merge_pipe_is_oob ? merge_pipe_oob_val : prog_rd_q;

        sd_tx_wr_en   = 1'b0;
        sd_tx_wr_addr = 9'd0;
        sd_tx_wr_data = 8'hFF;

        if (sd_buff_wr && (sd_op != OP_READ) && (sd_op != OP_READ_HDR)) begin
            sd_tx_wr_en   = 1'b1;
            sd_tx_wr_addr = sd_buff_addr;
            sd_tx_wr_data = sd_buff_dout;
        end else if (sd_state == SD_FILL_FF) begin
            sd_tx_wr_en   = (merge_cnt < 10'd512);
            sd_tx_wr_addr = merge_cnt[8:0];
            sd_tx_wr_data = 8'hFF;
        end else if ((sd_state == SD_MERGE) && merge_pipe_v) begin
            if (merge_pipe_copy) begin
                sd_tx_wr_en   = 1'b1;
                sd_tx_wr_addr = merge_pipe_idx;
                sd_tx_wr_data = prog_rd_q;
            end else if (merge_pipe_mask) begin
                sd_tx_wr_en   = 1'b1;
                sd_tx_wr_addr = merge_pipe_idx;
                sd_tx_wr_data = m_sd_tx_cur & m_prog_val;
            end else if (merge_pipe_ff) begin
                sd_tx_wr_en   = 1'b1;
                sd_tx_wr_addr = merge_pipe_idx;
                sd_tx_wr_data = 8'hFF;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Physical Page -> SSFDC Zone / Logical Block / Host File LBA Mapping
    // -------------------------------------------------------------------------
    logic [31:0] lba_bias;
    assign lba_bias = has_fmt2_hdr ? 32'd2 : 32'd0;

    logic [23:0] next_req_page;
    logic        trigger_fetch_addr;
    logic        addr_cache_hit;
    logic [23:0] fetch_page_sel;
    logic        fetch_oob_only_sel;
    logic        start_sd_fetch;

    // Decoded geometry for fetch_page_sel (read path)
    logic [13:0] f_pblk;
    logic [3:0]  f_zone;
    logic [9:0]  f_binz;
    logic [4:0]  f_pginb;
    logic        f_is_cis;
    logic        f_is_spare;
    logic [9:0]  f_log_blk;
    logic [13:0] f_zone_base;
    logic [13:0] f_file_blk;
    logic [31:0] f_lba_512;
    logic [31:0] f_lba_528;

    // Decoded geometry for req_page (program / erase path)
    logic [13:0] w_pblk;
    logic [3:0]  w_zone;
    logic [9:0]  w_binz;
    logic        w_is_cis;
    logic        w_is_spare;
    logic [9:0]  w_log_blk;
    logic [13:0] w_zone_base;
    logic [13:0] w_file_blk;
    logic [31:0] w_lba_512;
    logic [31:0] w_lba_528;

    logic        prog_has_data;
    logic        prog_full_512;
    logic        prog_has_oob;
    logic [23:0] erase_base_page;
    logic [31:0] erase_lba_start;
    logic [23:0] next_seq_page;
    logic        seq_cache_hit;

    always_comb begin
        next_req_page      = req_page;
        trigger_fetch_addr = 1'b0;
        if (evt_wr && (!smc_cle) && smc_ale && (mode == MODE_READ) && (!mode_3065)) begin
            if ((!addr_4byte) && (addr_cnt == 3'd2)) begin
                next_req_page      = {8'd0, evt_wdata, req_page[7:0]};
                trigger_fetch_addr = 1'b1;
            end else if (addr_4byte && (addr_cnt == 3'd3)) begin
                next_req_page      = {evt_wdata, req_page[15:0]};
                trigger_fetch_addr = 1'b1;
            end
        end

        addr_cache_hit = (area == AREA_C)
            ? (oob_cache_valid && (next_req_page == oob_cached_page))
            : (cache_valid     && (next_req_page == cached_page));

        // Always launch SD/virtual fetches from registered pending_page (1-cycle pipeline cuts evt_wdata->sd_lba adder!)
        start_sd_fetch     = fetch_pending && card_present;
        fetch_page_sel     = pending_page;
        fetch_oob_only_sel = pending_oob_only;

        // Read-path SSFDC zone / logical block / file LBA calculation
        f_pblk      = is_8mb ? fetch_page_sel[17:4] : fetch_page_sel[18:5];
        f_zone      = f_pblk[13:10];
        f_binz      = f_pblk[9:0];
        f_pginb     = is_8mb ? {1'b0, fetch_page_sel[3:0]} : fetch_page_sel[4:0];
        f_is_cis    = (f_pblk == 14'd0);
        if (is_4mb) begin
            f_is_spare = (f_zone != 4'd0) || (f_binz > 10'd500);
        end else begin
            f_is_spare = (f_zone == 4'd0) ? (f_binz > 10'd1000) : (f_binz >= 10'd1000);
        end
        f_log_blk   = (f_zone == 4'd0) ? (f_binz - 10'd1) : f_binz;
        f_zone_base = {f_zone, 10'd0} - {6'd0, f_zone, 4'd0} - {7'd0, f_zone, 3'd0}; // f_zone * 1000
        f_file_blk  = f_zone_base + {4'd0, f_log_blk};
        f_lba_512   = raw_has_cis ? {8'd0, fetch_page_sel}
                                  : (is_8mb ? {14'd0, f_file_blk, fetch_page_sel[3:0]}
                                            : {13'd0, f_file_blk, fetch_page_sel[4:0]});
        f_lba_528   = {8'd0, fetch_page_sel} + {13'd0, fetch_page_sel[23:5]} + lba_bias;

        // Write/Erase-path SSFDC zone / logical block / file LBA calculation
        w_pblk      = is_8mb ? req_page[17:4] : req_page[18:5];
        w_zone      = w_pblk[13:10];
        w_binz      = w_pblk[9:0];
        w_is_cis    = (w_pblk == 14'd0);
        if (is_4mb) begin
            w_is_spare = (w_zone != 4'd0) || (w_binz > 10'd500);
        end else begin
            w_is_spare = (w_zone == 4'd0) ? (w_binz > 10'd1000) : (w_binz >= 10'd1000);
        end
        w_log_blk   = (w_zone == 4'd0) ? (w_binz - 10'd1) : w_binz;
        w_zone_base = {w_zone, 10'd0} - {6'd0, w_zone, 4'd0} - {7'd0, w_zone, 3'd0};
        w_file_blk  = w_zone_base + {4'd0, w_log_blk};
        w_lba_512   = raw_has_cis ? {8'd0, req_page}
                                  : (is_8mb ? {14'd0, w_file_blk, req_page[3:0]}
                                            : {13'd0, w_file_blk, req_page[4:0]});
        w_lba_528   = {8'd0, req_page} + {13'd0, req_page[23:5]} + lba_bias;

        prog_has_data   = (prog_start_col < 10'd512) && (prog_end_col > prog_start_col);
        prog_full_512   = (prog_start_col == 10'd0) && (prog_end_col >= 10'd512);
        prog_has_oob    = (prog_end_col > 10'd512);

        erase_base_page = is_8mb ? {req_page[23:4], 4'b0000} : {req_page[23:5], 5'b00000};
        if (is_528) begin
            erase_lba_start = {8'd0, erase_base_page} + {13'd0, erase_base_page[23:5]} + lba_bias;
        end else begin
            erase_lba_start = raw_has_cis ? {8'd0, erase_base_page}
                                          : (is_8mb ? {14'd0, w_file_blk, 4'b0000}
                                                    : {13'd0, w_file_blk, 5'b00000});
        end

        // Sequential row read next page (Samsung K9F m_sequential_row_read = 1)
        next_seq_page = ((req_page + 24'd1) >= total_pages) ? 24'd0 : (req_page + 24'd1);
        seq_cache_hit = (area == AREA_C)
            ? (oob_cache_valid && (req_page == oob_cached_page))
            : (cache_valid     && (req_page == cached_page));
    end

    // -------------------------------------------------------------------------
    // Main Sequential Logic
    // -------------------------------------------------------------------------
    integer oi;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            card_present       <= 1'b0;
            card_readonly      <= 1'b0;
            id_bytes[0]        <= 8'hEC;
            id_bytes[1]        <= 8'h73;
            id_bytes[2]        <= 8'h00;
            hdr_id0            <= 8'h00;
            hdr_id1            <= 8'h00;
            hdr_id2            <= 8'h00;
            addr_4byte         <= 1'b0;
            is_4mb             <= 1'b0;
            is_8mb             <= 1'b0;
            is_528             <= 1'b0;
            has_fmt2_hdr       <= 1'b0;
            raw_has_cis        <= 1'b0;
            cis_match_ok       <= 1'b0;
            total_pages        <= 24'd32768;

            mode               <= MODE_IDLE;
            area               <= AREA_A;
            mode_3065          <= 1'b0;
            sd_op              <= OP_NONE;
            sd_state           <= SD_IDLE;
            addr_cnt           <= 3'd0;
            req_page           <= 24'd0;
            cached_page        <= 24'd0;
            cache_valid        <= 1'b0;
            oob_cached_page    <= 24'd0;
            oob_cache_valid    <= 1'b0;
            fetch_pending      <= 1'b0;
            pending_page       <= 24'd0;
            pending_oob_only   <= 1'b0;
            seq_need_fetch     <= 1'b0;
            byte_ptr           <= 10'd0;
            id_idx             <= 2'd0;
            status_fail        <= 1'b0;

            cached_log_blk     <= 10'd0;
            cached_is_cis      <= 1'b0;
            cached_is_spare    <= 1'b0;

            op_page            <= 24'd0;
            op_off0            <= 9'd0;
            op_sub_sec         <= 1'b0;
            op_oob_only        <= 1'b0;
            op_virt_cis        <= 1'b0;
            op_rem_secs        <= 6'd0;
            erase_pre_rmw      <= 1'b0;
            erase_post_rmw     <= 1'b0;
            erase_post_act     <= 1'b0;
            sd_wd_cnt          <= 24'd0;

            prog_start_col     <= 10'd0;
            prog_end_col       <= 10'd0;
            for (oi = 0; oi < 16; oi = oi + 1) begin
                prog_oob[oi] <= 8'hFF;
                oob_buf[oi]  <= 8'hFF;
                uid_data[oi] <= 8'hFF;
                uid_oob[oi]  <= 8'hFF;
            end

            merge_cnt          <= 10'd0;
            merge_pipe_v       <= 1'b0;
            merge_pipe_idx     <= 9'd0;
            merge_pipe_copy    <= 1'b0;
            merge_pipe_mask    <= 1'b0;
            merge_pipe_ff      <= 1'b0;
            merge_pipe_is_oob  <= 1'b0;
            merge_pipe_oob_val <= 8'hFF;

            sd_lba             <= 32'd0;
            sd_rd              <= 1'b0;
            sd_wr              <= 1'b0;

            ecc_lo_lp_odd      <= 8'd0;
            ecc_lo_lp_even     <= 8'd0;
            ecc_lo_cp          <= 6'd0;
            ecc_hi_lp_odd      <= 8'd0;
            ecc_hi_lp_even     <= 8'd0;
            ecc_hi_cp          <= 6'd0;

            prev_gpio_wr_cond  <= 1'b0;
            prev_gpio_rd_cond  <= 1'b0;
            gpio_rd_pending    <= 1'b0;
            smc_datarx         <= 8'hFF;

            bus_pending        <= 1'b0;
            bus_pending_we     <= 1'b0;
            bus_pending_wdata  <= 8'd0;
            bus_wait_sd        <= 1'b0;
            bus_rdata          <= 8'hFF;
            bus_ready          <= 1'b0;
        end else begin
            prev_gpio_wr_cond <= gpio_wr_cond;
            prev_gpio_rd_cond <= gpio_rd_cond;
            bus_ready         <= 1'b0;

            // Capture raw 16-byte OOB when reading 528B/page image
            if (rd_is_oob_wr) begin
                oob_buf[rd_oob_wr_idx] <= sd_buff_dout;
            end

            // Capture LBA 0 Header / CIS Probe bytes during OP_READ_HDR
            if (sd_buff_wr && (sd_op == OP_READ_HDR)) begin
                if (has_fmt2_hdr) begin
                    if (sd_buff_addr == 9'd0) hdr_id0 <= sd_buff_dout;
                    if (sd_buff_addr == 9'd1) hdr_id1 <= sd_buff_dout;
                    if (sd_buff_addr == 9'd2) hdr_id2 <= sd_buff_dout;
                    if (sd_buff_addr[8:4] == 5'b10000) uid_data[sd_buff_addr[3:0]] <= sd_buff_dout;
                    if (sd_buff_addr[8:4] == 5'b10001) uid_oob[sd_buff_addr[3:0]]  <= sd_buff_dout;
                end else if (sd_buff_addr < 9'd10) begin
                    if (sd_buff_dout != cis_rom_byte(sd_buff_addr)) begin
                        cis_match_ok <= 1'b0;
                    end
                end
            end

            // 1. Card Mount / Unmount handling (auto-detect capacity, 512B vs 528B, & Format-2 header)
            if (img_mounted) begin
                cache_valid      <= 1'b0;
                oob_cache_valid  <= 1'b0;
                fetch_pending    <= 1'b0;
                seq_need_fetch   <= 1'b0;
                gpio_rd_pending  <= 1'b0;
                mode_3065        <= 1'b0;
                status_fail      <= 1'b0;
                card_readonly    <= img_readonly;
                hdr_id0          <= 8'h00;
                hdr_id1          <= 8'h00;
                hdr_id2          <= 8'h00;
                raw_has_cis      <= 1'b0;
                cis_match_ok     <= 1'b1;
                sd_wd_cnt        <= 24'd0;
                for (oi = 0; oi < 16; oi = oi + 1) begin
                    uid_data[oi] <= 8'hFF;
                    uid_oob[oi]  <= 8'hFF;
                end

                if (img_size == 64'd0) begin
                    card_present <= 1'b0;
                    is_528       <= 1'b0;
                    has_fmt2_hdr <= 1'b0;
                    sd_rd        <= 1'b0;
                    sd_wr        <= 1'b0;
                    sd_op        <= OP_NONE;
                    sd_state     <= SD_IDLE;
                end else begin
                    card_present <= 1'b1;
                    id_bytes[0]  <= 8'hEC;
                    id_bytes[2]  <= 8'h00;

                    if (img_size <= 64'd4_194_304) begin
                        id_bytes[1]  <= 8'hE3; // 4 MB, 512B/page
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b1;
                        is_8mb       <= 1'b1;
                        is_528       <= 1'b0;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd8192;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd4_325_376) begin
                        id_bytes[1]  <= 8'hE3; // 4 MB, raw 528B/page
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b1;
                        is_8mb       <= 1'b1;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd8192;
                    end else if (img_size <= 64'd4_326_400) begin
                        id_bytes[1]  <= 8'hE3; // 4 MB, Format-2 528B + 1024B header
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b1;
                        is_8mb       <= 1'b1;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b1;
                        total_pages  <= 24'd8192;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd8_388_608) begin
                        id_bytes[1]  <= 8'hE6; // 8 MB, 512B/page
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b1;
                        is_528       <= 1'b0;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd16384;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd8_650_752) begin
                        id_bytes[1]  <= 8'hE6; // 8 MB, raw 528B/page (16,384 * 528)
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b1;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd16384;
                    end else if (img_size <= 64'd8_651_776) begin
                        id_bytes[1]  <= 8'hE6; // 8 MB, Format-2 528B + 1024B header
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b1;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b1;
                        total_pages  <= 24'd16384;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd16_777_216) begin
                        id_bytes[1]  <= 8'h73; // 16 MB, 512B/page
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b0;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd32768;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd17_301_504) begin
                        id_bytes[1]  <= 8'h73; // 16 MB, raw 528B/page (32,768 * 528)
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd32768;
                    end else if (img_size <= 64'd17_302_528) begin
                        id_bytes[1]  <= 8'h73; // 16 MB, Format-2 528B + 1024B header (MAME/GeePee32)
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b1;
                        total_pages  <= 24'd32768;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd33_554_432) begin
                        id_bytes[1]  <= 8'h75; // 32 MB, 512B/page
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b0;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd65536;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd34_603_008) begin
                        id_bytes[1]  <= 8'h75; // 32 MB, raw 528B/page (65,536 * 528)
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd65536;
                    end else if (img_size <= 64'd34_604_032) begin
                        id_bytes[1]  <= 8'h75; // 32 MB, Format-2 528B + 1024B header (MAME/GeePee32)
                        addr_4byte   <= 1'b0;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b1;
                        total_pages  <= 24'd65536;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd67_108_864) begin
                        id_bytes[1]  <= 8'h76; // 64 MB, 512B/page
                        addr_4byte   <= 1'b1;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b0;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd131072;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd69_206_016) begin
                        id_bytes[1]  <= 8'h76; // 64 MB, raw 528B/page (131,072 * 528)
                        addr_4byte   <= 1'b1;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd131072;
                    end else if (img_size <= 64'd69_207_040) begin
                        id_bytes[1]  <= 8'h76; // 64 MB, Format-2 528B + 1024B header (MAME/GeePee32)
                        addr_4byte   <= 1'b1;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b1;
                        total_pages  <= 24'd131072;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd134_217_728) begin
                        id_bytes[1]  <= 8'h79; // 128 MB, 512B/page
                        addr_4byte   <= 1'b1;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b0;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd262144;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end else if (img_size <= 64'd138_412_032) begin
                        id_bytes[1]  <= 8'h79; // 128 MB, raw 528B/page (262,144 * 528)
                        addr_4byte   <= 1'b1;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b0;
                        total_pages  <= 24'd262144;
                    end else begin
                        id_bytes[1]  <= 8'h79; // 128 MB, Format-2 528B + 1024B header
                        addr_4byte   <= 1'b1;
                        is_4mb       <= 1'b0;
                        is_8mb       <= 1'b0;
                        is_528       <= 1'b1;
                        has_fmt2_hdr <= 1'b1;
                        total_pages  <= 24'd262144;
                        sd_op        <= OP_READ_HDR;
                        sd_lba       <= 32'd0;
                        sd_rd        <= 1'b1;
                        sd_state     <= SD_RD_REQ;
                    end
                end
            end

            // 2. 0x0200_0000 Bus Request Capture / Standby Completion
            if (bus_req && (!bus_pending) && (!bus_ready)) begin
                if (smc_nce) begin
                    bus_rdata <= 8'hFF;
                    bus_ready <= 1'b1;
                end else begin
                    bus_pending       <= 1'b1;
                    bus_pending_we    <= bus_we;
                    bus_pending_wdata <= bus_wdata;
                    bus_wait_sd       <= (!bus_we) && (mode != MODE_STATUS) && (!mode_3065) && (!smc_ready_now);
                end
            end

            if (bus_wait_sd && smc_ready_now) begin
                bus_wait_sd <= 1'b0;
            end

            // Latch pending GPIO read if CPU drops nRE while SD fetch is still in progress or lazy seq fetch needed
            if (gpio_rd_evt && (mode == MODE_READ) && (!mode_3065) && ((!smc_ready_now) || seq_need_fetch)) begin
                gpio_rd_pending <= 1'b1;
            end else if (gpio_rd_pending && smc_ready_now && (!seq_need_fetch) && evt_rd && (!evt_from_bus)) begin
                gpio_rd_pending <= 1'b0;
            end

            // Trigger lazy sequential row read fetch only when a read actually continues into next page
            if (seq_need_fetch && card_present && (mode == MODE_READ) && (!mode_3065) &&
                (gpio_rd_evt || (bus_pending && (!bus_pending_we) && (!smc_nce)))) begin
                seq_need_fetch <= 1'b0;
                if (!seq_cache_hit) begin
                    fetch_pending    <= 1'b1;
                    pending_page     <= req_page;
                    pending_oob_only <= is_528 && (area == AREA_C);
                end else if (sd_state == SD_IDLE) begin
                    sd_state <= SD_PREFETCH;
                end
            end

            // Queue page fetch on read address completion (1-cycle registered pending_page for clean 80 MHz sd_lba timing)
            if (trigger_fetch_addr && card_present && (!addr_cache_hit)) begin
                fetch_pending    <= 1'b1;
                pending_page     <= next_req_page;
                pending_oob_only <= is_528 && (area == AREA_C);
            end

            // 3. Streaming ECC updates (512B OP_READ and SD_FILL_VIRT)
            if (ecc_in_en) begin
                if (!ecc_in_addr[8]) begin
                    if (in_bp) begin
                        ecc_lo_lp_odd  <= ecc_lo_lp_odd  ^ in_idx;
                        ecc_lo_lp_even <= ecc_lo_lp_even ^ (~in_idx);
                    end
                    ecc_lo_cp <= ecc_lo_cp ^ in_cp;
                end else begin
                    if (in_bp) begin
                        ecc_hi_lp_odd  <= ecc_hi_lp_odd  ^ in_idx;
                        ecc_hi_lp_even <= ecc_hi_lp_even ^ (~in_idx);
                    end
                    ecc_hi_cp <= ecc_hi_cp ^ in_cp;
                end
            end

            // 4. Unified SD Sector Read / Virtual Fill / Merge / Erase / Write FSM
            case (sd_state)
                SD_IDLE: begin
                    sd_wd_cnt <= 24'd0;
                    if (start_sd_fetch) begin
                        fetch_pending <= 1'b0;
                        op_page       <= fetch_page_sel;
                        op_off0       <= is_528 ? {fetch_page_sel[4:0], 4'b0000} : 9'd0;
                        op_rem_secs   <= 6'd0;

                        if (!is_528) begin
                            // 512B/page mode: update SSFDC block metadata & reset ECC accumulators
                            cached_log_blk  <= f_log_blk;
                            cached_is_cis   <= f_is_cis && (f_pginb == 5'd0);
                            cached_is_spare <= f_is_spare || (f_is_cis && (f_pginb != 5'd0) && (!raw_has_cis));
                            ecc_lo_lp_odd   <= 8'd0;
                            ecc_lo_lp_even  <= 8'd0;
                            ecc_lo_cp       <= 6'd0;
                            ecc_hi_lp_odd   <= 8'd0;
                            ecc_hi_lp_even  <= 8'd0;
                            ecc_hi_cp       <= 6'd0;

                            if (f_is_spare || (f_is_cis && (!raw_has_cis))) begin
                                // Synthesize Virtual CIS (Block 0 Page 0) or 0xFF (unused/spare) with 0 SD reads
                                op_virt_cis <= f_is_cis && (f_pginb == 5'd0);
                                op_oob_only <= 1'b0;
                                op_sub_sec  <= 1'b0;
                                merge_cnt   <= 10'd0;
                                sd_op       <= OP_READ;
                                sd_state    <= SD_FILL_VIRT;
                            end else begin
                                op_oob_only <= 1'b0;
                                op_sub_sec  <= 1'b0;
                                sd_op       <= OP_READ;
                                sd_lba      <= f_lba_512;
                                sd_rd       <= 1'b1;
                                sd_state    <= SD_RD_REQ;
                            end
                        end else begin
                            // 528B/page mode (raw or Format-2):
                            // AREA_C OOB bytes 512..527 ALWAYS lie 100% inside LBA0 + 1!
                            op_oob_only <= fetch_oob_only_sel;
                            op_sub_sec  <= fetch_oob_only_sel;
                            sd_op       <= OP_READ;
                            sd_lba      <= fetch_oob_only_sel ? (f_lba_528 + 32'd1) : f_lba_528;
                            sd_rd       <= 1'b1;
                            sd_state    <= SD_RD_REQ;
                        end
                    end
                end

                SD_FILL_VIRT: begin
                    if (merge_cnt < 10'd512) begin
                        merge_cnt <= merge_cnt + 10'd1;
                    end else begin
                        cached_page     <= op_page;
                        cache_valid     <= 1'b1;
                        oob_cached_page <= op_page;
                        oob_cache_valid <= 1'b1;
                        sd_op           <= OP_NONE;
                        sd_state        <= SD_PREFETCH;
                    end
                end

                SD_RD_REQ: begin
                    if (sd_ack) begin
                        sd_rd     <= 1'b0;
                        sd_wd_cnt <= 24'd0;
                        sd_state  <= SD_RD_WAIT_ACK;
                    end else if (sd_wd_cnt == 24'hFFFFFF) begin
                        // Watchdog safety abort (~210 ms) prevents CPU lockup if HPS never responds
                        sd_rd       <= 1'b0;
                        sd_wd_cnt   <= 24'd0;
                        sd_op       <= OP_NONE;
                        status_fail <= 1'b1;
                        sd_state    <= SD_IDLE;
                    end else begin
                        sd_wd_cnt <= sd_wd_cnt + 24'd1;
                    end
                end

                SD_RD_WAIT_ACK: begin
                    if (!sd_ack) begin
                        if (sd_op == OP_READ_HDR) begin
                            if (has_fmt2_hdr) begin
                                if ((hdr_id0 == 8'hEC) || (hdr_id0 == 8'h98)) begin
                                    id_bytes[0] <= hdr_id0;
                                    id_bytes[1] <= hdr_id1;
                                    id_bytes[2] <= hdr_id2;
                                end
                            end else begin
                                raw_has_cis <= cis_match_ok;
                            end
                            sd_op    <= OP_NONE;
                            sd_state <= SD_IDLE;
                        end else if (sd_op == OP_READ) begin
                            if (is_528 && (!op_sub_sec)) begin
                                // Fetch second 512B sector (LBA0 + 1) for 528B page
                                op_sub_sec <= 1'b1;
                                sd_lba     <= sd_lba + 32'd1;
                                sd_rd      <= 1'b1;
                                sd_wd_cnt  <= 24'd0;
                                sd_state   <= SD_RD_REQ;
                            end else begin
                                oob_cached_page <= op_page;
                                oob_cache_valid <= 1'b1;
                                if (!op_oob_only) begin
                                    cached_page <= op_page;
                                    cache_valid <= 1'b1;
                                end
                                sd_op    <= OP_NONE;
                                sd_state <= SD_PREFETCH;
                            end
                        end else begin
                            // OP_PROG_RMW or OP_ERASE RMW read finished -> merge into sd_tx
                            merge_cnt    <= 10'd0;
                            merge_pipe_v <= 1'b0;
                            sd_state     <= SD_MERGE;
                        end
                    end
                end

                SD_MERGE: begin
                    if (merge_cnt < 10'd512) begin
                        merge_cnt          <= merge_cnt + 10'd1;
                        merge_pipe_v       <= 1'b1;
                        merge_pipe_idx     <= merge_cnt[8:0];
                        merge_pipe_copy    <= (sd_op == OP_PROG_DIRECT);
                        merge_pipe_mask    <= (sd_op == OP_PROG_RMW) && m_in_prog_range;
                        merge_pipe_ff      <= (sd_op == OP_ERASE) && m_force_ff;
                        merge_pipe_is_oob  <= m_is_oob;
                        merge_pipe_oob_val <= prog_oob[m_pidx[3:0]];
                    end else if (merge_pipe_v) begin
                        // Drain final pipelined write (index 511)
                        merge_pipe_v <= 1'b0;
                    end else begin
                        sd_wr     <= 1'b1;
                        sd_wd_cnt <= 24'd0;
                        sd_state  <= SD_WR_REQ;
                    end
                end

                SD_FILL_FF: begin
                    if (merge_cnt < 10'd512) begin
                        merge_cnt <= merge_cnt + 10'd1;
                    end else begin
                        sd_wr     <= 1'b1;
                        sd_wd_cnt <= 24'd0;
                        sd_state  <= SD_WR_REQ;
                    end
                end

                SD_WR_REQ: begin
                    if (sd_ack) begin
                        sd_wr     <= 1'b0;
                        sd_wd_cnt <= 24'd0;
                        sd_state  <= SD_WR_WAIT_ACK;
                    end else if (sd_wd_cnt == 24'hFFFFFF) begin
                        sd_wr       <= 1'b0;
                        sd_wd_cnt   <= 24'd0;
                        sd_op       <= OP_NONE;
                        status_fail <= 1'b1;
                        sd_state    <= SD_IDLE;
                    end else begin
                        sd_wd_cnt <= sd_wd_cnt + 24'd1;
                    end
                end

                SD_WR_WAIT_ACK: begin
                    if (!sd_ack) begin
                        if (sd_op == OP_PROG_DIRECT) begin
                            sd_op    <= OP_NONE;
                            sd_state <= SD_IDLE;
                        end else if (sd_op == OP_PROG_RMW) begin
                            if (is_528 && (!op_sub_sec)) begin
                                op_sub_sec <= 1'b1;
                                sd_lba     <= sd_lba + 32'd1;
                                sd_rd      <= 1'b1;
                                sd_wd_cnt  <= 24'd0;
                                sd_state   <= SD_RD_REQ;
                            end else begin
                                sd_op    <= OP_NONE;
                                sd_state <= SD_IDLE;
                            end
                        end else if (sd_op == OP_ERASE) begin
                            if (erase_pre_rmw) begin
                                erase_pre_rmw <= 1'b0;
                                sd_lba        <= sd_lba + 32'd1;
                                merge_cnt     <= 10'd0;
                                sd_state      <= SD_FILL_FF;
                            end else if (op_rem_secs != 6'd0) begin
                                op_rem_secs <= op_rem_secs - 6'd1;
                                sd_lba      <= sd_lba + 32'd1;
                                sd_wr       <= 1'b1;
                                sd_wd_cnt   <= 24'd0;
                                sd_state    <= SD_WR_REQ;
                            end else if (erase_post_rmw) begin
                                erase_post_rmw <= 1'b0;
                                erase_post_act <= 1'b1;
                                sd_lba         <= sd_lba + 32'd1;
                                sd_rd          <= 1'b1;
                                sd_wd_cnt      <= 24'd0;
                                sd_state       <= SD_RD_REQ;
                            end else begin
                                erase_post_act <= 1'b0;
                                sd_op          <= OP_NONE;
                                sd_state       <= SD_IDLE;
                            end
                        end else begin
                            sd_op    <= OP_NONE;
                            sd_state <= SD_IDLE;
                        end
                    end
                end

                SD_PREFETCH: begin
                    // 1-cycle BRAM read sync so buf_rd_q holds page_buf[byte_ptr]
                    sd_state <= SD_IDLE;
                end

                default: sd_state <= SD_IDLE;
            endcase

            // 5. NAND Write Event (GPIO write or 0x0200_0000 bus write)
            if (evt_wr) begin
                if (evt_from_bus) begin
                    bus_rdata   <= 8'hFF;
                    bus_ready   <= 1'b1;
                    bus_pending <= 1'b0;
                end

                if (smc_cle) begin
                    // Command Latch
                    addr_cnt       <= 3'd0;
                    seq_need_fetch <= 1'b0;
                    case (evt_wdata)
                        8'h00: begin
                            mode <= MODE_READ;
                            area <= AREA_A;
                        end
                        8'h01: begin
                            mode <= MODE_READ;
                            area <= AREA_B;
                        end
                        8'h50: begin
                            mode <= MODE_READ;
                            area <= AREA_C;
                        end
                        8'h70: begin
                            mode <= MODE_STATUS;
                        end
                        8'h90: begin
                            mode   <= MODE_ID;
                            id_idx <= 2'd0;
                        end
                        8'h30: begin
                            mode <= MODE_30;
                        end
                        8'h65: begin
                            if (mode == MODE_30) begin
                                mode_3065 <= 1'b1;
                            end else begin
                                mode <= MODE_IDLE;
                            end
                        end
                        8'hFF: begin
                            mode        <= MODE_IDLE;
                            area        <= AREA_A;
                            mode_3065   <= 1'b0;
                            byte_ptr    <= 10'd0;
                            id_idx      <= 2'd0;
                            status_fail <= 1'b0;
                        end
                        8'h80: begin
                            // Serial Data Input (preserves current area A/B/C per K9Fxx08 spec!)
                            mode           <= MODE_PROG;
                            prog_start_col <= 10'd0;
                            prog_end_col   <= 10'd0;
                        end
                        8'h10: begin
                            // Page Program Confirm -> commit staged data via hps_io sd_wr
                            mode <= MODE_IDLE;
                            if (area == AREA_B) area <= AREA_A;
                            if (!card_present || card_readonly) begin
                                status_fail <= 1'b1;
                            end else if (sd_state == SD_IDLE) begin
                                status_fail     <= 1'b0;
                                cache_valid     <= 1'b0;
                                oob_cache_valid <= 1'b0;
                                if (!is_528) begin
                                    if (w_is_spare || (w_is_cis && (!raw_has_cis))) begin
                                        // Protect virtual CIS / unused spare blocks from corrupting flat FAT file
                                    end else if (prog_full_512) begin
                                        op_page      <= req_page;
                                        op_sub_sec   <= 1'b0;
                                        op_rem_secs  <= 6'd0;
                                        sd_lba       <= w_lba_512;
                                        merge_cnt    <= 10'd0;
                                        merge_pipe_v <= 1'b0;
                                        sd_op        <= OP_PROG_DIRECT;
                                        sd_state     <= SD_MERGE;
                                    end else if (prog_has_data) begin
                                        op_page     <= req_page;
                                        op_off0     <= 9'd0;
                                        op_sub_sec  <= 1'b0;
                                        op_rem_secs <= 6'd0;
                                        sd_lba      <= w_lba_512;
                                        sd_rd       <= 1'b1;
                                        sd_wd_cnt   <= 24'd0;
                                        sd_op       <= OP_PROG_RMW;
                                        sd_state    <= SD_RD_REQ;
                                    end
                                end else if (prog_has_data || prog_has_oob) begin
                                    // 528B image: RMW LBA0 and LBA0 + 1 preserving neighbor pages
                                    op_page     <= req_page;
                                    op_off0     <= {req_page[4:0], 4'b0000};
                                    op_sub_sec  <= 1'b0;
                                    op_rem_secs <= 6'd1;
                                    sd_lba      <= w_lba_528;
                                    sd_rd       <= 1'b1;
                                    sd_wd_cnt   <= 24'd0;
                                    sd_op       <= OP_PROG_RMW;
                                    sd_state    <= SD_RD_REQ;
                                end
                            end
                        end
                        8'h60: begin
                            mode     <= MODE_ERASE;
                            req_page <= 24'd0;
                        end
                        8'hD0: begin
                            // Block Erase Confirm -> write 0xFF across entire physical block
                            mode <= MODE_IDLE;
                            if (area == AREA_B) area <= AREA_A;
                            if (!card_present || card_readonly) begin
                                status_fail <= 1'b1;
                            end else if (sd_state == SD_IDLE) begin
                                status_fail     <= 1'b0;
                                cache_valid     <= 1'b0;
                                oob_cache_valid <= 1'b0;
                                if ((!is_528) && (w_is_spare || (w_is_cis && (!raw_has_cis)))) begin
                                    // Instant pass for virtual CIS / unused spare blocks
                                end else begin
                                    sd_op     <= OP_ERASE;
                                    sd_lba    <= erase_lba_start;
                                    merge_cnt <= 10'd0;
                                    if (!is_528) begin
                                        erase_pre_rmw  <= 1'b0;
                                        erase_post_rmw <= 1'b0;
                                        erase_post_act <= 1'b0;
                                        op_rem_secs    <= is_8mb ? 6'd15 : 6'd31;
                                        sd_state       <= SD_FILL_FF;
                                    end else if (!is_8mb) begin
                                        // 16-128 MB 528B: 32 pages * 528B = exact 33 * 512B sectors
                                        erase_pre_rmw  <= 1'b0;
                                        erase_post_rmw <= 1'b0;
                                        erase_post_act <= 1'b0;
                                        op_rem_secs    <= 6'd32;
                                        sd_state       <= SD_FILL_FF;
                                    end else if (!erase_base_page[4]) begin
                                        // 4/8 MB 528B even block: 16 full sectors + trailing half-sector RMW
                                        erase_pre_rmw  <= 1'b0;
                                        erase_post_rmw <= 1'b1;
                                        erase_post_act <= 1'b0;
                                        op_rem_secs    <= 6'd15;
                                        sd_state       <= SD_FILL_FF;
                                    end else begin
                                        // 4/8 MB 528B odd block: leading half-sector RMW + 16 full sectors
                                        erase_pre_rmw  <= 1'b1;
                                        erase_post_rmw <= 1'b0;
                                        erase_post_act <= 1'b0;
                                        op_rem_secs    <= 6'd15;
                                        sd_rd          <= 1'b1;
                                        sd_wd_cnt      <= 24'd0;
                                        sd_state       <= SD_RD_REQ;
                                    end
                                end
                            end
                        end
                        default: ;
                    endcase
                end else if (smc_ale) begin
                    // Address Latch
                    if ((mode == MODE_READ) || (mode == MODE_PROG)) begin
                        case (addr_cnt)
                            3'd0: begin
                                case (area)
                                    AREA_A: begin
                                        byte_ptr       <= {2'b00, evt_wdata};
                                        prog_start_col <= {2'b00, evt_wdata};
                                        prog_end_col   <= {2'b00, evt_wdata};
                                    end
                                    AREA_B: begin
                                        byte_ptr       <= {2'b01, evt_wdata};
                                        prog_start_col <= {2'b01, evt_wdata};
                                        prog_end_col   <= {2'b01, evt_wdata};
                                        if (mode == MODE_READ) area <= AREA_A;
                                    end
                                    AREA_C: begin
                                        if (mode_3065) begin
                                            byte_ptr <= {6'b010000, evt_wdata[3:0]}; // 256 + col[3:0]
                                        end else begin
                                            byte_ptr <= {6'b100000, evt_wdata[3:0]}; // 512 + col[3:0]
                                        end
                                        prog_start_col <= {6'b100000, evt_wdata[3:0]};
                                        prog_end_col   <= {6'b100000, evt_wdata[3:0]};
                                    end
                                    default: begin
                                        byte_ptr       <= {2'b00, evt_wdata};
                                        prog_start_col <= {2'b00, evt_wdata};
                                        prog_end_col   <= {2'b00, evt_wdata};
                                    end
                                endcase
                                addr_cnt <= 3'd1;
                            end
                            3'd1: begin
                                req_page[7:0] <= evt_wdata;
                                addr_cnt      <= 3'd2;
                            end
                            3'd2: begin
                                req_page[15:8] <= evt_wdata;
                                if (!addr_4byte) begin
                                    req_page[23:16] <= 8'd0;
                                    addr_cnt        <= 3'd0;
                                    if ((mode == MODE_READ) && (!mode_3065) && addr_cache_hit && (sd_state == SD_IDLE)) begin
                                        sd_state <= SD_PREFETCH;
                                    end
                                end else begin
                                    addr_cnt <= 3'd3;
                                end
                            end
                            3'd3: begin
                                req_page[23:16] <= evt_wdata;
                                addr_cnt        <= 3'd0;
                                if ((mode == MODE_READ) && (!mode_3065) && addr_cache_hit && (sd_state == SD_IDLE)) begin
                                    sd_state <= SD_PREFETCH;
                                end
                            end
                            default: addr_cnt <= 3'd0;
                        endcase
                    end else if (mode == MODE_ERASE) begin
                        // Block Erase takes ONLY 2 (3-byte card) or 3 (4-byte card) row address bytes
                        case (addr_cnt)
                            3'd0: begin
                                req_page[7:0] <= evt_wdata;
                                addr_cnt      <= 3'd1;
                            end
                            3'd1: begin
                                req_page[15:8] <= evt_wdata;
                                if (!addr_4byte) begin
                                    req_page[23:16] <= 8'd0;
                                    addr_cnt        <= 3'd0;
                                end else begin
                                    addr_cnt <= 3'd2;
                                end
                            end
                            3'd2: begin
                                req_page[23:16] <= evt_wdata;
                                addr_cnt        <= 3'd0;
                            end
                            default: addr_cnt <= 3'd0;
                        endcase
                    end else if (mode == MODE_ID) begin
                        if (addr_cnt == 3'd0) begin
                            id_idx <= evt_wdata[1:0];
                        end
                        addr_cnt <= addr_cnt + 3'd1;
                    end else begin
                        addr_cnt <= addr_cnt + 3'd1;
                    end
                end else if (mode == MODE_PROG) begin
                    // Serial Data Input byte write (prog_buf write handled via prog_wr_en)
                    if (byte_ptr < 10'd528) begin
                        if (byte_ptr >= 10'd512) begin
                            prog_oob[byte_ptr[3:0]] <= evt_wdata;
                        end
                        byte_ptr     <= byte_ptr + 10'd1;
                        prog_end_col <= byte_ptr + 10'd1;
                    end
                end
            end

            // 6. NAND Read Event (GPIO read or 0x0200_0000 bus read)
            if (evt_rd) begin
                if (evt_from_bus) begin
                    bus_rdata   <= curr_read_byte;
                    bus_ready   <= 1'b1;
                    bus_pending <= 1'b0;
                end else begin
                    smc_datarx <= curr_read_byte;
                end

                if (card_present) begin
                    case (mode)
                        MODE_READ: begin
                            if (mode_3065) begin
                                if (byte_ptr < 10'd271) begin
                                    byte_ptr <= byte_ptr + 10'd1;
                                end else begin
                                    byte_ptr <= (area == AREA_C) ? 10'd256 : 10'd0;
                                end
                            end else if (byte_ptr < 10'd527) begin
                                byte_ptr <= byte_ptr + 10'd1;
                            end else begin
                                // Lazy Sequential Row Read: advance pointer/page now, fetch only if read continues!
                                byte_ptr       <= (area == AREA_C) ? 10'd512 : 10'd0;
                                req_page       <= next_seq_page;
                                seq_need_fetch <= 1'b1;
                            end
                        end
                        MODE_ID: begin
                            if (id_idx < 2'd3) begin
                                id_idx <= id_idx + 2'd1;
                            end
                        end
                        default: ;
                    endcase
                end
            end
        end
    end

endmodule
