// sdram.sv — Synthesizable MiSTer 80 MHz CL=3 SDRAM Controller
// - READ:  BL=8 sequential 16-byte (4 x 32-bit word) aligned burst with auto-precharge,
//          streaming words via sdram_rvalid / sdram_rword_idx[1:0] / sdram_rdata[31:0].
// - WRITE: Single-location mode (WriteBurst=1) issuing 1 beat (8/16-bit) or 2 back-to-back
//          beats (32-bit) within the same open row, closing with auto-precharge (A10=1).
// - DQM:   Drives MiSTer hardware byte masks on BOTH SDRAM_A[12:11] (UDQM/LDQM) and
//          SDRAM_DQMH/DQML on every write beat; clears SDRAM_A=0 on all NOP/READ cycles.
`timescale 1ns/1ps

module sdram #(
    parameter int INIT_WAIT_CYCLES = 16000, // 200.0 us at 80.00 MHz (override in sim)
    parameter int REFRESH_CYCLES   = 624    // 7.80 us at 80.00 MHz (4096 rows in 31.95 ms)
) (
    input  logic        clk_sys,
    input  logic        rst_sys,

    // Internal 32-bit Native Bus Interface (4-word streaming read, 1-word masked write)
    input  logic        sdram_req,
    input  logic        sdram_we,
    input  logic [25:0] sdram_addr,       // Word-aligned byte address (reads align to [25:4])
    input  logic [3:0]  sdram_be,         // Active-high byte enables for 32-bit write
    input  logic [31:0] sdram_wdata,
    output logic [31:0] sdram_rdata,
    output logic        sdram_rvalid,     // 1-cycle pulse for each of the 4 words in a read burst
    output logic [1:0]  sdram_rword_idx,  // Word index 0..3 within the 16-byte read burst
    output logic        sdram_ready,      // 1-cycle pulse on completion (coincides with read word 3)
    output logic        init_done,

    // Physical 16-bit SDRAM Pins
    output logic [12:0] sdram_a,
    output logic [1:0]  sdram_ba,
    inout  wire  [15:0] sdram_dq,
    output logic        sdram_dqml,
    output logic        sdram_dqmh,
    output logic        sdram_nwe,
    output logic        sdram_ncas,
    output logic        sdram_nras,
    output logic        sdram_ncs,
    output logic        sdram_cke
);

    // SDRAM Commands: {nCS, nRAS, nCAS, nWE}
    localparam logic [3:0] CMD_NOP       = 4'b0111;
    localparam logic [3:0] CMD_ACTIVE    = 4'b0011;
    localparam logic [3:0] CMD_READ      = 4'b0101;
    localparam logic [3:0] CMD_WRITE     = 4'b0100;
    localparam logic [3:0] CMD_PRECHARGE = 4'b0010;
    localparam logic [3:0] CMD_REFRESH   = 4'b0001;
    localparam logic [3:0] CMD_LMR       = 4'b0000;

    // Mode Register: Reserved=0, WriteBurst=1 (single write), OpMode=00, CL=011 (3), BT=0 (seq), BL=011 (8)
    localparam logic [12:0] MODE_REG = 13'b000_1_00_011_0_011;

    typedef enum logic [4:0] {
        ST_INIT_WAIT,
        ST_INIT_PRE,
        ST_INIT_PRE_WAIT,
        ST_INIT_REF1,
        ST_INIT_REF1_WAIT,
        ST_INIT_REF2,
        ST_INIT_REF2_WAIT,
        ST_INIT_LMR,
        ST_INIT_LMR_WAIT,
        ST_IDLE,
        ST_PRE_WAIT,
        ST_REFRESH,
        ST_REFRESH_WAIT,
        ST_ACT_W0,
        ST_RW_CMD,
        ST_READ_WAIT,
        ST_READ_LO,
        ST_READ_HI,
        ST_WRITE_B1
    } state_t;

    state_t state;

    logic [15:0] wait_cnt;
    logic [9:0]  ref_cnt;
    logic        refresh_pending;

    // Open-row page-mode write tracker (JEDEC-compliant: tWR >= 25 ns, tRP >= 25 ns)
    logic        row_open;
    logic [1:0]  open_ba;
    logic [12:0] open_row;
    logic [3:0]  open_idle_cnt;

    // Latched request fields
    logic        lat_we;
    logic [3:0]  lat_be;
    logic [31:0] lat_wdata;
    logic [9:1]  lat_col_hi;      // Word-aligned column [9:1] (bit 0 = halfword select)
    logic [1:0]  lat_ba;
    logic [1:0]  read_word_idx;
    logic [15:0] read_lo_half;
    logic        unused_addr_lo;

    assign unused_addr_lo = &{1'b0, sdram_addr[1:0]};

    // Address decomposition (64 MB max, 32 MB compatible): halfword index = {sdram_addr[25:2], 1'b0}
    logic [9:1]  col_hi_comb;
    logic [12:0] row_comb;
    logic [1:0]  ba_comb;

    always_comb begin
        col_hi_comb = {sdram_addr[25], sdram_addr[9:2]};
        row_comb    = sdram_addr[22:10];
        ba_comb     = sdram_addr[24:23];
    end

    // Tri-state DQ driver
    logic        dq_oe;
    logic [15:0] dq_out;
    assign sdram_dq = dq_oe ? dq_out : 16'hZZZZ;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            state           <= ST_INIT_WAIT;
            wait_cnt        <= 16'(INIT_WAIT_CYCLES);
            ref_cnt         <= 10'd0;
            refresh_pending <= 1'b0;
            init_done       <= 1'b0;
            sdram_ready     <= 1'b0;
            sdram_rvalid    <= 1'b0;
            sdram_rword_idx <= 2'd0;
            sdram_rdata     <= 32'd0;
            sdram_cke       <= 1'b1;
            {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_NOP;
            sdram_a         <= 13'b11000_0000_0000;
            sdram_ba        <= 2'd0;
            sdram_dqml      <= 1'b1;
            sdram_dqmh      <= 1'b1;
            dq_oe           <= 1'b0;
            dq_out          <= 16'd0;
            lat_we          <= 1'b0;
            lat_be          <= 4'b0000;
            lat_wdata       <= 32'd0;
            lat_col_hi      <= 9'd0;
            lat_ba          <= 2'd0;
            read_word_idx   <= 2'd0;
            read_lo_half    <= 16'd0;
            row_open        <= 1'b0;
            open_ba         <= 2'd0;
            open_row        <= 13'd0;
            open_idle_cnt   <= 4'd0;
        end else begin
            // Default single-cycle signals (A[12:11]=00 clears MiSTer UDQM/LDQM on all NOP/READ cycles)
            {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_NOP;
            sdram_a      <= 13'd0;
            sdram_dqml   <= 1'b0;
            sdram_dqmh   <= 1'b0;
            sdram_ready  <= 1'b0;
            sdram_rvalid <= 1'b0;
            dq_oe        <= 1'b0;
            sdram_cke    <= 1'b1;

            // Periodic refresh timer once initialized
            if (init_done) begin
                if (ref_cnt >= 10'(REFRESH_CYCLES - 1)) begin
                    ref_cnt         <= 10'd0;
                    refresh_pending <= 1'b1;
                end else begin
                    ref_cnt <= ref_cnt + 10'd1;
                end
            end

            case (state)
                ST_INIT_WAIT: begin
                    sdram_a    <= 13'b11000_0000_0000; // A12=UDQM=1, A11=LDQM=1 during power-up
                    sdram_dqml <= 1'b1;
                    sdram_dqmh <= 1'b1;
                    if (wait_cnt == 16'd0) begin
                        state <= ST_INIT_PRE;
                    end else begin
                        wait_cnt <= wait_cnt - 16'd1;
                    end
                end

                ST_INIT_PRE: begin
                    {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_PRECHARGE;
                    sdram_a  <= 13'b00100_0000_0000; // A10=1 (All banks)
                    sdram_ba <= 2'b00;
                    wait_cnt <= 16'd1; // tRP = 37.5 ns (>= 20 ns)
                    state    <= ST_INIT_PRE_WAIT;
                end

                ST_INIT_PRE_WAIT: begin
                    if (wait_cnt == 16'd0) state <= ST_INIT_REF1;
                    else wait_cnt <= wait_cnt - 16'd1;
                end

                ST_INIT_REF1: begin
                    {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_REFRESH;
                    wait_cnt <= 16'd5; // tRFC = 87.5 ns (>= 70 ns)
                    state    <= ST_INIT_REF1_WAIT;
                end

                ST_INIT_REF1_WAIT: begin
                    if (wait_cnt == 16'd0) state <= ST_INIT_REF2;
                    else wait_cnt <= wait_cnt - 16'd1;
                end

                ST_INIT_REF2: begin
                    {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_REFRESH;
                    wait_cnt <= 16'd5; // tRFC = 87.5 ns (>= 70 ns)
                    state    <= ST_INIT_REF2_WAIT;
                end

                ST_INIT_REF2_WAIT: begin
                    if (wait_cnt == 16'd0) state <= ST_INIT_LMR;
                    else wait_cnt <= wait_cnt - 16'd1;
                end

                ST_INIT_LMR: begin
                    {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_LMR;
                    sdram_a  <= MODE_REG;
                    sdram_ba <= 2'b00;
                    wait_cnt <= 16'd1; // tMRD = 37.5 ns (>= 20 ns)
                    state    <= ST_INIT_LMR_WAIT;
                end

                ST_INIT_LMR_WAIT: begin
                    if (wait_cnt == 16'd0) begin
                        init_done <= 1'b1;
                        state     <= ST_IDLE;
                    end else begin
                        wait_cnt <= wait_cnt - 16'd1;
                    end
                end

                ST_IDLE: begin
                    if (refresh_pending && !sdram_ready) begin
                        if (row_open) begin
                            {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_PRECHARGE;
                            sdram_a  <= 13'b00100_0000_0000; // A10=1 (All banks)
                            row_open <= 1'b0;
                            wait_cnt <= 16'd1; // tRP = 25.0 ns (>= 20 ns)
                            state    <= ST_PRE_WAIT;
                        end else begin
                            state <= ST_REFRESH;
                        end
                    end else if (sdram_req && !sdram_ready) begin
                        if (row_open && sdram_we && (ba_comb == open_ba) && (row_comb == open_row)) begin
                            // Open-row page-mode write hit: skip ACTIVATE & PRECHARGE!
                            lat_we        <= 1'b1;
                            lat_be        <= sdram_be;
                            lat_wdata     <= sdram_wdata;
                            lat_col_hi    <= col_hi_comb;
                            lat_ba        <= ba_comb;
                            open_idle_cnt <= 4'd0;
                            state         <= ST_RW_CMD;
                        end else if (row_open) begin
                            // Close open write row cleanly before READ or different row/bank
                            {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_PRECHARGE;
                            sdram_a  <= 13'b00100_0000_0000; // A10=1 (All banks)
                            row_open <= 1'b0;
                            wait_cnt <= 16'd1; // tRP = 25.0 ns (>= 20 ns)
                            state    <= ST_PRE_WAIT;
                        end else begin
                            lat_we        <= sdram_we;
                            lat_be        <= sdram_be;
                            lat_wdata     <= sdram_wdata;
                            lat_col_hi    <= col_hi_comb;
                            lat_ba        <= ba_comb;
                            row_open      <= sdram_we; // Keep row open on writes; reads use Auto-Precharge
                            open_ba       <= ba_comb;
                            open_row      <= row_comb;
                            open_idle_cnt <= 4'd0;

                            {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_ACTIVE;
                            sdram_a  <= row_comb;
                            sdram_ba <= ba_comb;
                            // 1 NOP cycle -> tRCD = 2 clk_sys cycles = 25.0 ns (>= 20 ns on -75 SDRAM)
                            state    <= ST_ACT_W0;
                        end
                    end else if (row_open && !sdram_ready) begin
                        // Auto-close idle open write row after 12 cycles (keeps tRAS well under spec)
                        if (open_idle_cnt == 4'd12) begin
                            {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_PRECHARGE;
                            sdram_a  <= 13'b00100_0000_0000;
                            row_open <= 1'b0;
                            wait_cnt <= 16'd1;
                            state    <= ST_PRE_WAIT;
                        end else begin
                            open_idle_cnt <= open_idle_cnt + 4'd1;
                        end
                    end
                end

                ST_PRE_WAIT: begin
                    if (wait_cnt == 16'd0) state <= ST_IDLE;
                    else wait_cnt <= wait_cnt - 16'd1;
                end

                ST_REFRESH: begin
                    {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_REFRESH;
                    refresh_pending <= 1'b0;
                    wait_cnt        <= 16'd5; // tRFC = 87.5 ns (>= 70 ns)
                    state           <= ST_REFRESH_WAIT;
                end

                ST_REFRESH_WAIT: begin
                    if (wait_cnt == 16'd0) state <= ST_IDLE;
                    else wait_cnt <= wait_cnt - 16'd1;
                end

                ST_ACT_W0: begin
                    state <= ST_RW_CMD;
                end

                ST_RW_CMD: begin
                    sdram_ba <= lat_ba;
                    if (lat_we) begin
                        {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_WRITE;
                        dq_oe <= 1'b1;
                        if (lat_be[3:2] == 2'b00) begin
                            // Lower halfword only: keep row open (A10=0) for page-mode writes!
                            sdram_a     <= {~lat_be[1], ~lat_be[0], 1'b0, lat_col_hi, 1'b0};
                            sdram_dqml  <= ~lat_be[0];
                            sdram_dqmh  <= ~lat_be[1];
                            dq_out      <= lat_wdata[15:0];
                            sdram_ready <= 1'b1;
                            state       <= ST_IDLE;
                        end else if (lat_be[1:0] == 2'b00) begin
                            // Upper halfword only: keep row open (A10=0) for page-mode writes!
                            sdram_a     <= {~lat_be[3], ~lat_be[2], 1'b0, lat_col_hi, 1'b1};
                            sdram_dqml  <= ~lat_be[2];
                            sdram_dqmh  <= ~lat_be[3];
                            dq_out      <= lat_wdata[31:16];
                            sdram_ready <= 1'b1;
                            state       <= ST_IDLE;
                        end else begin
                            // 32-bit write: Beat 0 (A10=0 keep row open), Beat 1 next cycle (A10=0)
                            sdram_a    <= {~lat_be[1], ~lat_be[0], 1'b0, lat_col_hi, 1'b0};
                            sdram_dqml <= ~lat_be[0];
                            sdram_dqmh <= ~lat_be[1];
                            dq_out     <= lat_wdata[15:0];
                            state      <= ST_WRITE_B1;
                        end
                    end else begin
                        // BL=8 (16-byte / 4-word) aligned READ with Auto-Precharge (A10=1)
                        {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_READ;
                        sdram_a       <= {2'b00, 1'b1, lat_col_hi[9:3], 3'b000};
                        sdram_dqml    <= 1'b0;
                        sdram_dqmh    <= 1'b0;
                        wait_cnt      <= 16'd3; // CL=3: Beat 0 valid 4 edges after ST_RW_CMD
                        read_word_idx <= 2'd0;
                        state         <= ST_READ_WAIT;
                    end
                end

                ST_READ_WAIT: begin
                    if (wait_cnt == 16'd0) begin
                        read_lo_half <= sdram_dq;
                        state        <= ST_READ_HI;
                    end else begin
                        wait_cnt <= wait_cnt - 16'd1;
                    end
                end

                ST_READ_LO: begin
                    read_lo_half <= sdram_dq;
                    state        <= ST_READ_HI;
                end

                ST_READ_HI: begin
                    sdram_rdata     <= {sdram_dq, read_lo_half};
                    sdram_rvalid    <= 1'b1;
                    sdram_rword_idx <= read_word_idx;
                    if (read_word_idx == 2'd3) begin
                        sdram_ready <= 1'b1;
                        state       <= ST_IDLE;
                    end else begin
                        read_word_idx <= read_word_idx + 2'd1;
                        state         <= ST_READ_LO;
                    end
                end

                ST_WRITE_B1: begin
                    // Beat 1 of 32-bit write in same open row (A10=0 keep row open!)
                    // Next cycle in ST_IDLE has sdram_ready=1 (NOP), guaranteeing tWR >= 25 ns before any PRECHARGE!
                    {sdram_ncs, sdram_nras, sdram_ncas, sdram_nwe} <= CMD_WRITE;
                    sdram_ba    <= lat_ba;
                    sdram_a     <= {~lat_be[3], ~lat_be[2], 1'b0, lat_col_hi, 1'b1};
                    sdram_dqml  <= ~lat_be[2];
                    sdram_dqmh  <= ~lat_be[3];
                    dq_oe       <= 1'b1;
                    dq_out      <= lat_wdata[31:16];
                    sdram_ready <= 1'b1;
                    state       <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
