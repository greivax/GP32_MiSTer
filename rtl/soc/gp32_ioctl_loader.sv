// gp32_ioctl_loader.sv — MiSTer hps_io 16-bit BIOS / GXB / Real Encrypted FXE Sideloader
// Supports:
//   - ioctl_index[5:0] == 0 (MiSTer auto-loaded boot.rom / boot0.rom) or 2 (OSD F2 Load BIOS ROM) -> BIOS SDRAM
//   - ioctl_index[5:0] == 1 (OSD F1 Load & Run GXB/FXE):
//       * Raw .gxb binaries -> streamed directly to 0x0C00_0000
//       * Real GP32 .fxe containers ("fxe " + TOTALFILESIZE + INFOSIZE + metadata/icon +
//         FILESIZE + KEYSIZE + XOR-0xFF inverted key[0..KEYSIZE-1] + XOR-encrypted GXB payload;
//         handles both Game Park SDK encrypted .fxe and b2fxec self-extracting .fxe, even or odd KEYSIZE up to 1024B)
`timescale 1ns/1ps

module gp32_ioctl_loader (
    input  logic        clk_sys,
    input  logic        rst_sys,

    // hps_io download interface
    input  logic        ioctl_download,
    input  logic [7:0]  ioctl_index,
    input  logic        ioctl_wr,
    input  logic [24:0] ioctl_addr,
    input  logic [15:0] ioctl_dout,
    output logic        ioctl_wait,

    // s3c2400_bus Master 0 interface
    output logic        dl_req,
    output logic        dl_is_bios,
    output logic [24:0] dl_addr,
    output logic [15:0] dl_wdata,
    input  logic        dl_ready,

    // Status outputs
    output logic        bios_loaded,
    output logic        gxb_loaded,
    output logic        dl_active,

    // Live Hardware Diagnostics Telemetry
    output logic [23:0] dbg_bios_bytes,
    output logic [31:0] dbg_bios_word0,
    output logic [23:0] dbg_gxb_bytes,
    output logic [31:0] dbg_gxb_word0,
    output logic        dbg_fxe_detected,
    output logic [15:0] dbg_fxe_keylen,
    output logic        dbg_fxe_err
);

    // MiSTer hps_io places menu slot in ioctl_index[5:0] and extension index in [7:6]
    logic unused_ext_idx;
    assign unused_ext_idx = &{1'b0, ioctl_index[7:6]};

    logic is_bios_slot;
    logic is_gxb_slot;
    assign is_bios_slot = (ioctl_index[5:0] == 6'd0) || (ioctl_index[5:0] == 6'd2);
    assign is_gxb_slot  = (ioctl_index[5:0] == 6'd1);

    // 1024-byte FXE decryption key buffer (inferred single M10K BRAM)
    logic [7:0] key_ram [0:1023];
    logic [9:0] key_rd_addr;
    logic [7:0] key_ram_q;
    logic       key_we;
    logic [9:0] key_wr_addr;
    logic [7:0] key_wr_data;

    always_ff @(posedge clk_sys) begin
        if (key_we) begin
            key_ram[key_wr_addr] <= key_wr_data;
        end
        key_ram_q <= key_ram[key_rd_addr];
    end

    typedef enum logic [3:0] {
        ST_IDLE,
        ST_BIOS_WAIT,       // Waiting for BIOS 16-bit SDRAM write
        ST_RAW_WAIT,        // Waiting for raw GXB 16-bit SDRAM write
        ST_PROC_BYTE,       // Byte-level FXE header/key/data FSM step
        ST_KEY_APPLY,       // Apply XOR decryption & pack halfword (key_ram_q ready)
        ST_FLUSH_HW0,       // Raw GXB: flush bytes [1:0]
        ST_FLUSH_HW1,       // Raw GXB: flush bytes [3:2]
        ST_FXE_WAIT,        // Waiting for decrypted FXE 16-bit SDRAM write
        ST_FXE_FLUSH_ODD,   // Flush final odd byte on download end
        ST_BSS_ZERO,        // Post-load zeroing of GXB/FXE .bss section (gp32_crt0 relies on BIOS)
        ST_PATH_INIT        // Post-load init of 0x0C7B_0C00/0D00 ("gp:\GPMM\") for SWI 0x0F GpAppPathGet
    } bus_state_t;

    typedef enum logic [3:0] {
        FXE_MAGIC,          // Bytes 0..3: "fxe " check
        FXE_HDR_TOT,        // Bytes 4..7: TOTALFILESIZE
        FXE_HDR_INFO,       // Bytes 8..11: INFOSIZE
        FXE_SKIP_INFO,      // Metadata + 32x32 icon (INFOSIZE - 4 bytes)
        FXE_HDR_FSIZE,      // FILESIZE (4 bytes LE)
        FXE_HDR_KSIZE,      // KEYSIZE (4 bytes LE)
        FXE_KEY,            // KEYSIZE bytes (XOR 0xFF stored into key_ram)
        FXE_DATA,           // Encrypted payload bytes
        FXE_RAW_GXB,        // Raw GXB halfword passthrough
        FXE_ERR_DROP        // Malformed FXE header; drop remaining bytes
    } fxe_state_t;

    bus_state_t bus_state;
    fxe_state_t fxe_state;

    logic        prev_download;
    logic [15:0] in_hw;
    logic        in_byte_sel;       // 0 = low byte in_hw[7:0], 1 = high byte in_hw[15:8]
    logic [7:0]  cur_byte;

    // Header parsing accumulators
    logic [1:0]  field_idx;
    logic [7:0]  hdr_b0, hdr_b1, hdr_b2;
    logic [23:0] field_acc;
    logic [31:0] skip_rem;
    logic [31:0] fxe_filesize;
    logic [10:0] fxe_keysize;       // 0..1024
    logic [10:0] key_pos;

    // Decrypted output halfword packer
    logic [24:0] out_addr;
    logic [31:0] out_bytes_emitted;
    logic [7:0]  pack_lo;
    logic        pack_hi;

    // GXB header capture for automatic post-download .bss zeroing & GpAppPathGet init
    logic [31:0] hdr_bss_start;
    logic [31:0] hdr_bss_end;
    logic [31:0] hdr_magic;
    logic        gxb_post_pending;
    logic [24:0] bss_cur;
    logic [24:0] bss_end;
    logic [2:0]  path_idx;
    logic [2:0]  path_idx_lut;
    logic        bss_valid_comb;
    logic [24:0] path_addr_comb;
    logic [15:0] path_data_comb;

    assign cur_byte   = in_byte_sel ? in_hw[15:8] : in_hw[7:0];
    assign ioctl_wait = (bus_state != ST_IDLE);
    assign dl_req     = (bus_state == ST_BIOS_WAIT) || (bus_state == ST_RAW_WAIT) ||
                        (bus_state == ST_FLUSH_HW0) || (bus_state == ST_FLUSH_HW1) ||
                        (bus_state == ST_FXE_WAIT)  || (bus_state == ST_FXE_FLUSH_ODD) ||
                        (bus_state == ST_BSS_ZERO)  || (bus_state == ST_PATH_INIT);
    assign dl_active  = ioctl_download || (bus_state != ST_IDLE) || gxb_post_pending;

    // Combinational helpers
    logic [31:0] field_word_le;
    logic [7:0]  dec_byte_comb;
    assign field_word_le = {cur_byte, field_acc[23:0]};
    assign dec_byte_comb = (fxe_keysize == 11'd0) ? cur_byte : (cur_byte ^ key_ram_q);

    always_comb begin
        bss_valid_comb = (hdr_magic == 32'h4445_0011) &&
                         (hdr_bss_start >= 32'h0C00_0020) &&
                         (hdr_bss_end   >  hdr_bss_start) &&
                         (hdr_bss_end   <= 32'h0C78_0000);

        path_idx_lut = (bus_state == ST_PATH_INIT) ? (path_idx + 3'd1) : 3'd0;

        // Little-endian "gp:\GPMM\\0\0\0" at 0x0C7B_0C00 + length 9 at 0x0C7B_0D00
        case (path_idx_lut)
            3'd0: begin path_addr_comb = 25'h7B_0C00; path_data_comb = 16'h7067; end // "gp"
            3'd1: begin path_addr_comb = 25'h7B_0C02; path_data_comb = 16'h5C3A; end // ":\"
            3'd2: begin path_addr_comb = 25'h7B_0C04; path_data_comb = 16'h5047; end // "GP"
            3'd3: begin path_addr_comb = 25'h7B_0C06; path_data_comb = 16'h4D4D; end // "MM"
            3'd4: begin path_addr_comb = 25'h7B_0C08; path_data_comb = 16'h005C; end // "\\0"
            3'd5: begin path_addr_comb = 25'h7B_0C0A; path_data_comb = 16'h0000; end // "\0\0"
            3'd6: begin path_addr_comb = 25'h7B_0D00; path_data_comb = 16'h0009; end // len=9 lo
            default: begin path_addr_comb = 25'h7B_0D02; path_data_comb = 16'h0000; end // len=9 hi
        endcase
    end

    always_comb begin
        key_we      = 1'b0;
        key_wr_addr = key_pos[9:0];
        key_wr_data = cur_byte ^ 8'hFF;
        key_rd_addr = key_pos[9:0];

        if ((bus_state == ST_PROC_BYTE) && (fxe_state == FXE_KEY)) begin
            key_we = 1'b1;
        end
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            bus_state         <= ST_IDLE;
            fxe_state         <= FXE_MAGIC;
            prev_download     <= 1'b0;
            in_hw             <= 16'd0;
            in_byte_sel       <= 1'b0;
            field_idx         <= 2'd0;
            hdr_b0            <= 8'd0;
            hdr_b1            <= 8'd0;
            hdr_b2            <= 8'd0;
            field_acc         <= 24'd0;
            skip_rem          <= 32'd0;
            fxe_filesize      <= 32'd0;
            fxe_keysize       <= 11'd0;
            key_pos           <= 11'd0;
            out_addr          <= 25'd0;
            out_bytes_emitted <= 32'd0;
            pack_lo           <= 8'd0;
            pack_hi           <= 1'b0;
            hdr_bss_start     <= 32'd0;
            hdr_bss_end       <= 32'd0;
            hdr_magic         <= 32'd0;
            gxb_post_pending  <= 1'b0;
            bss_cur           <= 25'd0;
            bss_end           <= 25'd0;
            path_idx          <= 3'd0;
            dl_is_bios        <= 1'b0;
            dl_addr           <= 25'd0;
            dl_wdata          <= 16'd0;
            bios_loaded       <= 1'b0;
            gxb_loaded        <= 1'b0;
            dbg_bios_bytes    <= 24'd0;
            dbg_bios_word0    <= 32'd0;
            dbg_gxb_bytes     <= 24'd0;
            dbg_gxb_word0     <= 32'd0;
            dbg_fxe_detected  <= 1'b0;
            dbg_fxe_keylen    <= 16'd0;
            dbg_fxe_err       <= 1'b0;
        end else begin
            prev_download <= ioctl_download;

            // Reset per-file parser state on start of a new download
            if (ioctl_download && !prev_download) begin
                if (is_bios_slot) begin
                    gxb_loaded       <= 1'b0;
                    dbg_bios_bytes   <= 24'd0;
                    dbg_bios_word0   <= 32'd0;
                    gxb_post_pending <= 1'b0;
                end else if (is_gxb_slot) begin
                    fxe_state         <= FXE_MAGIC;
                    field_idx         <= 2'd0;
                    field_acc         <= 24'd0;
                    skip_rem          <= 32'd0;
                    fxe_filesize      <= 32'd0;
                    fxe_keysize       <= 11'd0;
                    key_pos           <= 11'd0;
                    out_addr          <= 25'd0;
                    out_bytes_emitted <= 32'd0;
                    pack_lo           <= 8'd0;
                    pack_hi           <= 1'b0;
                    hdr_bss_start     <= 32'd0;
                    hdr_bss_end       <= 32'd0;
                    hdr_magic         <= 32'd0;
                    gxb_post_pending  <= 1'b1;
                    bss_cur           <= 25'd0;
                    bss_end           <= 25'd0;
                    path_idx          <= 3'd0;
                    dbg_gxb_bytes     <= 24'd0;
                    dbg_gxb_word0     <= 32'd0;
                    dbg_fxe_detected  <= 1'b0;
                    dbg_fxe_keylen    <= 16'd0;
                    dbg_fxe_err       <= 1'b0;
                end
            end

            case (bus_state)
                ST_IDLE: begin
                    if (!ioctl_download && gxb_post_pending) begin
                        if (pack_hi) begin
                            // Flush final odd decrypted byte at end of FXE download
                            dl_is_bios    <= 1'b0;
                            dl_addr       <= out_addr;
                            dl_wdata      <= {8'h00, pack_lo};
                            pack_hi       <= 1'b0;
                            gxb_loaded    <= 1'b1;
                            dbg_gxb_bytes <= dbg_gxb_bytes + 24'd1;
                            if (out_addr == 25'd0) dbg_gxb_word0[15:0]  <= {8'h00, pack_lo};
                            if (out_addr == 25'd2) dbg_gxb_word0[31:16] <= {8'h00, pack_lo};
                            bus_state     <= ST_FXE_FLUSH_ODD;
                        end else if (gxb_loaded && !dbg_fxe_err) begin
                            if (bss_valid_comb) begin
                                // Zero GXB/FXE .bss section (gp32_crt0.s relies on BIOS zeroing .bss)
                                dl_is_bios <= 1'b0;
                                dl_addr    <= {2'b00, hdr_bss_start[22:1], 1'b0};
                                dl_wdata   <= 16'h0000;
                                bss_cur    <= {2'b00, hdr_bss_start[22:1], 1'b0};
                                bss_end    <= {2'b00, hdr_bss_end[22:0]};
                                bus_state  <= ST_BSS_ZERO;
                            end else begin
                                // Never touch BIOS RAM (0x0C7B_xxxx); stub ROM serves SWI 0x0F from ROM
                                gxb_post_pending <= 1'b0;
                            end
                        end else begin
                            gxb_post_pending <= 1'b0;
                        end
                    end else if (ioctl_download && ioctl_wr) begin
                        if (is_bios_slot) begin
                            gxb_loaded     <= 1'b0;
                            dl_is_bios     <= 1'b1;
                            dl_addr        <= ioctl_addr;
                            dl_wdata       <= ioctl_dout;
                            bios_loaded    <= 1'b1;
                            dbg_bios_bytes <= dbg_bios_bytes + 24'd2;
                            if (ioctl_addr == 25'd0) dbg_bios_word0[15:0]  <= ioctl_dout;
                            if (ioctl_addr == 25'd2) dbg_bios_word0[31:16] <= ioctl_dout;
                            bus_state      <= ST_BIOS_WAIT;
                        end else if (is_gxb_slot) begin
                            gxb_post_pending <= 1'b1;
                            if ((fxe_state == FXE_RAW_GXB) && prev_download) begin
                                dl_is_bios    <= 1'b0;
                                dl_addr       <= ioctl_addr;
                                dl_wdata      <= ioctl_dout;
                                gxb_loaded    <= 1'b1;
                                dbg_gxb_bytes <= dbg_gxb_bytes + 24'd2;
                                if (ioctl_addr == 25'h14) hdr_bss_start[15:0]  <= ioctl_dout;
                                if (ioctl_addr == 25'h16) hdr_bss_start[31:16] <= ioctl_dout;
                                if (ioctl_addr == 25'h18) hdr_bss_end[15:0]    <= ioctl_dout;
                                if (ioctl_addr == 25'h1A) hdr_bss_end[31:16]   <= ioctl_dout;
                                if (ioctl_addr == 25'h1C) hdr_magic[15:0]      <= ioctl_dout;
                                if (ioctl_addr == 25'h1E) hdr_magic[31:16]     <= ioctl_dout;
                                bus_state     <= ST_RAW_WAIT;
                            end else if ((fxe_state == FXE_ERR_DROP) && prev_download) begin
                                bus_state     <= ST_IDLE;
                            end else begin
                                in_hw       <= ioctl_dout;
                                in_byte_sel <= 1'b0;
                                bus_state   <= ST_PROC_BYTE;
                            end
                        end
                    end
                end

                ST_BIOS_WAIT,
                ST_RAW_WAIT,
                ST_FXE_FLUSH_ODD: begin
                    if (dl_ready) begin
                        bus_state <= ST_IDLE;
                    end
                end

                ST_PROC_BYTE: begin
                    case (fxe_state)
                        FXE_MAGIC: begin
                            case (field_idx)
                                2'd0: begin
                                    hdr_b0    <= cur_byte;
                                    field_idx <= 2'd1;
                                    if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                                end
                                2'd1: begin
                                    hdr_b1    <= cur_byte;
                                    field_idx <= 2'd2;
                                    if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                                end
                                2'd2: begin
                                    hdr_b2    <= cur_byte;
                                    field_idx <= 2'd3;
                                    if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                                end
                                2'd3: begin
                                    field_idx <= 2'd0;
                                    if ({cur_byte, hdr_b2, hdr_b1, hdr_b0} == 32'h2065_7866) begin
                                        // Valid GP32 "fxe " container header
                                        dbg_fxe_detected <= 1'b1;
                                        fxe_state        <= FXE_HDR_TOT;
                                        bus_state        <= ST_IDLE; // byte 3 is always high byte of hw1
                                    end else begin
                                        // Raw .gxb binary: flush bytes 0..3 as two halfwords
                                        dbg_fxe_detected <= 1'b0;
                                        dl_is_bios       <= 1'b0;
                                        dl_addr          <= 25'd0;
                                        dl_wdata         <= {hdr_b1, hdr_b0};
                                        dbg_gxb_word0    <= {cur_byte, hdr_b2, hdr_b1, hdr_b0};
                                        dbg_gxb_bytes    <= 24'd4;
                                        gxb_loaded       <= 1'b1;
                                        fxe_state        <= FXE_RAW_GXB;
                                        bus_state        <= ST_FLUSH_HW0;
                                    end
                                end
                            endcase
                        end

                        FXE_HDR_TOT: begin
                            // Bytes 4..7: TOTALFILESIZE (skip)
                            if (field_idx == 2'd3) begin
                                field_idx <= 2'd0;
                                fxe_state <= FXE_HDR_INFO;
                            end else begin
                                field_idx <= field_idx + 2'd1;
                            end
                            if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                        end

                        FXE_HDR_INFO: begin
                            // Bytes 8..11: INFOSIZE (usually 0x0454 = 1108)
                            case (field_idx)
                                2'd0: begin field_acc[7:0]   <= cur_byte; field_idx <= 2'd1; end
                                2'd1: begin field_acc[15:8]  <= cur_byte; field_idx <= 2'd2; end
                                2'd2: begin field_acc[23:16] <= cur_byte; field_idx <= 2'd3; end
                                2'd3: begin
                                    field_idx <= 2'd0;
                                    if (field_word_le < 32'd4) begin
                                        dbg_fxe_err <= 1'b1;
                                        fxe_state   <= FXE_ERR_DROP;
                                    end else if (field_word_le == 32'd4) begin
                                        fxe_state <= FXE_HDR_FSIZE;
                                    end else begin
                                        skip_rem  <= field_word_le - 32'd4;
                                        fxe_state <= FXE_SKIP_INFO;
                                    end
                                end
                            endcase
                            if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                        end

                        FXE_SKIP_INFO: begin
                            // Skip title (32B) + author (32B) + reserved (16B) + 32x32 icon (1024B)
                            if (skip_rem <= 32'd1) begin
                                field_idx <= 2'd0;
                                fxe_state <= FXE_HDR_FSIZE;
                            end else begin
                                skip_rem <= skip_rem - 32'd1;
                            end
                            if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                        end

                        FXE_HDR_FSIZE: begin
                            // FILESIZE (4 bytes LE)
                            case (field_idx)
                                2'd0: begin field_acc[7:0]   <= cur_byte; field_idx <= 2'd1; end
                                2'd1: begin field_acc[15:8]  <= cur_byte; field_idx <= 2'd2; end
                                2'd2: begin field_acc[23:16] <= cur_byte; field_idx <= 2'd3; end
                                2'd3: begin
                                    fxe_filesize <= field_word_le;
                                    field_idx    <= 2'd0;
                                    fxe_state    <= FXE_HDR_KSIZE;
                                end
                            endcase
                            if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                        end

                        FXE_HDR_KSIZE: begin
                            // KEYSIZE (4 bytes LE)
                            case (field_idx)
                                2'd0: begin field_acc[7:0]   <= cur_byte; field_idx <= 2'd1; end
                                2'd1: begin field_acc[15:8]  <= cur_byte; field_idx <= 2'd2; end
                                2'd2: begin field_acc[23:16] <= cur_byte; field_idx <= 2'd3; end
                                2'd3: begin
                                    field_idx      <= 2'd0;
                                    dbg_fxe_keylen <= field_word_le[15:0];
                                    key_pos        <= 11'd0;
                                    if (field_word_le > 32'd1024) begin
                                        dbg_fxe_err <= 1'b1;
                                        fxe_state   <= FXE_ERR_DROP;
                                    end else if (field_word_le == 32'd0) begin
                                        fxe_keysize <= 11'd0;
                                        fxe_state   <= FXE_DATA;
                                    end else begin
                                        fxe_keysize <= field_word_le[10:0];
                                        fxe_state   <= FXE_KEY;
                                    end
                                end
                            endcase
                            if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                        end

                        FXE_KEY: begin
                            // key_ram[key_pos] <= cur_byte ^ 0xFF happens in key_ram block
                            if ((key_pos + 11'd1) >= fxe_keysize) begin
                                key_pos   <= 11'd0;
                                fxe_state <= FXE_DATA;
                            end else begin
                                key_pos <= key_pos + 11'd1;
                            end
                            if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                        end

                        FXE_DATA: begin
                            if (out_bytes_emitted >= fxe_filesize) begin
                                // Ignore any trailing padding past FILESIZE
                                if (!in_byte_sel) in_byte_sel <= 1'b1; else bus_state <= ST_IDLE;
                            end else begin
                                // key_ram_q latches key_ram[key_pos] on this posedge -> ready in ST_KEY_APPLY
                                bus_state <= ST_KEY_APPLY;
                            end
                        end

                        default: begin
                            bus_state <= ST_IDLE;
                        end
                    endcase
                end

                ST_KEY_APPLY: begin
                    // Advance key index modulo fxe_keysize
                    if (fxe_keysize != 11'd0) begin
                        if ((key_pos + 11'd1) >= fxe_keysize) begin
                            key_pos <= 11'd0;
                        end else begin
                            key_pos <= key_pos + 11'd1;
                        end
                    end

                    out_bytes_emitted <= out_bytes_emitted + 32'd1;

                    if (!pack_hi) begin
                        pack_lo <= dec_byte_comb;
                        pack_hi <= 1'b1;
                        if (!in_byte_sel) begin
                            in_byte_sel <= 1'b1;
                            bus_state   <= ST_PROC_BYTE;
                        end else begin
                            bus_state   <= ST_IDLE;
                        end
                    end else begin
                        dl_is_bios    <= 1'b0;
                        dl_addr       <= out_addr;
                        dl_wdata      <= {dec_byte_comb, pack_lo};
                        out_addr      <= out_addr + 25'd2;
                        pack_hi       <= 1'b0;
                        gxb_loaded    <= 1'b1;
                        dbg_gxb_bytes <= dbg_gxb_bytes + 24'd2;
                        if (out_addr == 25'd0)  dbg_gxb_word0[15:0]  <= {dec_byte_comb, pack_lo};
                        if (out_addr == 25'd2)  dbg_gxb_word0[31:16] <= {dec_byte_comb, pack_lo};
                        if (out_addr == 25'h14) hdr_bss_start[15:0]  <= {dec_byte_comb, pack_lo};
                        if (out_addr == 25'h16) hdr_bss_start[31:16] <= {dec_byte_comb, pack_lo};
                        if (out_addr == 25'h18) hdr_bss_end[15:0]    <= {dec_byte_comb, pack_lo};
                        if (out_addr == 25'h1A) hdr_bss_end[31:16]   <= {dec_byte_comb, pack_lo};
                        if (out_addr == 25'h1C) hdr_magic[15:0]      <= {dec_byte_comb, pack_lo};
                        if (out_addr == 25'h1E) hdr_magic[31:16]     <= {dec_byte_comb, pack_lo};
                        bus_state     <= ST_FXE_WAIT;
                    end
                end

                ST_FXE_WAIT: begin
                    if (dl_ready) begin
                        if (!in_byte_sel) begin
                            in_byte_sel <= 1'b1;
                            bus_state   <= ST_PROC_BYTE;
                        end else begin
                            bus_state   <= ST_IDLE;
                        end
                    end
                end

                ST_FLUSH_HW0: begin
                    if (dl_ready) begin
                        dl_is_bios <= 1'b0;
                        dl_addr    <= 25'd2;
                        dl_wdata   <= {in_hw[15:8], hdr_b2};
                        bus_state  <= ST_FLUSH_HW1;
                    end
                end

                ST_FLUSH_HW1: begin
                    if (dl_ready) begin
                        bus_state <= ST_IDLE;
                    end
                end

                ST_BSS_ZERO: begin
                    if (dl_ready) begin
                        if ((bss_cur + 25'd2) < bss_end) begin
                            bss_cur  <= bss_cur + 25'd2;
                            dl_addr  <= bss_cur + 25'd2;
                            dl_wdata <= 16'h0000;
                        end else begin
                            gxb_post_pending <= 1'b0;
                            bus_state        <= ST_IDLE;
                        end
                    end
                end

                ST_PATH_INIT: begin
                    if (dl_ready) begin
                        if (path_idx == 3'd7) begin
                            gxb_post_pending <= 1'b0;
                            bus_state        <= ST_IDLE;
                        end else begin
                            path_idx <= path_idx + 3'd1;
                            dl_addr  <= path_addr_comb;
                            dl_wdata <= path_data_comb;
                        end
                    end
                end

                default: bus_state <= ST_IDLE;
            endcase
        end
    end

endmodule
