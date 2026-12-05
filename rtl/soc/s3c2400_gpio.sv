// s3c2400_gpio.sv — S3C2400X GPIO Ports A-G (0x1560_0000), GP32 Controls,
// SmartMedia GPIO Pins & Philips UDA1330ATS L3 Bit-Bang Decoder
`timescale 1ns/1ps

module s3c2400_gpio (
    input  logic        clk_sys,
    input  logic        rst_sys,

    // MMIO Slave (0x1560_0000 - 0x1560_005B)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [6:0]  mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Active-HIGH MiSTer button inputs
    input  logic        btn_up,
    input  logic        btn_down,
    input  logic        btn_left,
    input  logic        btn_right,
    input  logic        btn_a,
    input  logic        btn_b,
    input  logic        btn_l,
    input  logic        btn_r,
    input  logic        btn_start,
    input  logic        btn_select,

    // SmartMedia GPIO pins (to/from gp32_smc.sv)
    output logic        smc_pb_read,      // ~PBCON[0] (1 = read direction)
    output logic [7:0]  smc_datatx,       // PBDAT[7:0]
    output logic        smc_nre,          // PDDAT[8], active-low
    output logic        smc_nce,          // PDDAT[7], active-low
    output logic        smc_nwp,          // PDDAT[6], active-low
    output logic        smc_cle,          // PEDAT[5], active-high
    output logic        smc_ale,          // PEDAT[4], active-high
    output logic        smc_nwe,          // PEDAT[3], active-low
    input  logic [7:0]  smc_datarx,
    input  logic        smc_rnb,          // 1 = Ready, 0 = Busy
    input  logic        smc_cd_n,         // 0 = Inserted, 1 = No Card
    input  logic        smc_wp_n,         // 1 = Writable, 0 = Write-Protected

    // UDA1330ATS L3 outputs (to s3c2400_iis.sv)
    output logic        dac_mute,
    output logic [5:0]  dac_vol
);

    // -------------------------------------------------------------------------
    // Parameterized GP32 Pin Mapping (verified against MAME gp32.cpp)
    // -------------------------------------------------------------------------
    // Port B (PBDAT[15:8] = active-LOW buttons, PBDAT[7:0] = SMC data bus)
    localparam int PIN_BTN_LEFT   = 8;
    localparam int PIN_BTN_DOWN   = 9;
    localparam int PIN_BTN_RIGHT  = 10;
    localparam int PIN_BTN_UP     = 11;
    localparam int PIN_BTN_L      = 12;
    localparam int PIN_BTN_B      = 13;
    localparam int PIN_BTN_A      = 14;
    localparam int PIN_BTN_R      = 15;

    // Port D (SmartMedia nRE, nCE, nWP, RnB)
    localparam int PIN_SMC_NWP    = 6;
    localparam int PIN_SMC_NCE    = 7;
    localparam int PIN_SMC_NRE    = 8;
    localparam int PIN_SMC_RNB    = 9;

    // Port E (SmartMedia CD_n, nWE, ALE, CLE; START/SELECT; UDA1330 L3)
    localparam int PIN_SMC_CD_N   = 2;
    localparam int PIN_SMC_NWE    = 3;
    localparam int PIN_SMC_ALE    = 4;
    localparam int PIN_SMC_CLE    = 5;
    localparam int PIN_BTN_START  = 6;
    localparam int PIN_BTN_SELECT = 7;
    localparam int PIN_L3_CLOCK   = 9;
    localparam int PIN_L3_MODE    = 10;
    localparam int PIN_L3_DATA    = 11;

    localparam logic [7:0] UDA1330_ADDR_DATA0 = 8'h14;

    logic unused_addr_lo;
    assign unused_addr_lo = &{1'b0, mmio_addr[1:0]};

    // -------------------------------------------------------------------------
    // GPIO Backing Registers (Ports A-G + OPENCR/MISCCR/EXTINT)
    // -------------------------------------------------------------------------
    logic [31:0] reg_pacon,  reg_padat;
    logic [31:0] reg_pbcon,  reg_pbdat, reg_pbup;
    logic [31:0] reg_pccon,  reg_pcdat, reg_pcup;
    logic [31:0] reg_pdcon,  reg_pddat, reg_pdup;
    logic [31:0] reg_pecon,  reg_pedat, reg_peup;
    logic [31:0] reg_pfcon,  reg_pfdat, reg_pfup;
    logic [31:0] reg_pgcon,  reg_pgdat, reg_pgup;
    logic [31:0] reg_opencr, reg_misccr, reg_extint;

    // UDA1330ATS L3 bit-bang state
    logic        l3_clk_prev;
    logic        l3_mode_prev;
    logic [2:0]  l3_bit_cnt;
    logic [6:0]  l3_shift;
    logic [7:0]  l3_addr;

    logic        l3_clk;
    logic        l3_mode;
    logic        l3_data;
    logic [7:0]  l3_next_byte;

    // Composite pin readback views
    logic [31:0] pbdat_rd;
    logic [31:0] pddat_rd;
    logic [31:0] pedat_rd;
    logic [31:0] rdata_mux;

    function automatic logic [31:0] apply_be(
        input logic [31:0] old_val,
        input logic [31:0] new_val,
        input logic [3:0]  be
    );
        logic [31:0] res;
        res[7:0]   = be[0] ? new_val[7:0]   : old_val[7:0];
        res[15:8]  = be[1] ? new_val[15:8]  : old_val[15:8];
        res[23:16] = be[2] ? new_val[23:16] : old_val[23:16];
        res[31:24] = be[3] ? new_val[31:24] : old_val[31:24];
        apply_be = res;
    endfunction

    // SmartMedia output pin assignments
    assign smc_pb_read = ~reg_pbcon[0];
    assign smc_datatx  = reg_pbdat[7:0];
    assign smc_nre     = reg_pddat[PIN_SMC_NRE];
    assign smc_nce     = reg_pddat[PIN_SMC_NCE];
    assign smc_nwp     = reg_pddat[PIN_SMC_NWP];
    assign smc_cle     = reg_pedat[PIN_SMC_CLE];
    assign smc_ale     = reg_pedat[PIN_SMC_ALE];
    assign smc_nwe     = reg_pedat[PIN_SMC_NWE];

    // UDA1330 L3 signals from Port E
    assign l3_clk       = reg_pedat[PIN_L3_CLOCK];
    assign l3_mode      = reg_pedat[PIN_L3_MODE];
    assign l3_data      = reg_pedat[PIN_L3_DATA];
    assign l3_next_byte = {l3_data, l3_shift};

    // Combinational readback assembly (zero latches: defaults at top)
    always_comb begin
        pbdat_rd = reg_pbdat;
        pbdat_rd[7:0]           = smc_pb_read ? smc_datarx : reg_pbdat[7:0];
        pbdat_rd[PIN_BTN_LEFT]  = ~btn_left;
        pbdat_rd[PIN_BTN_DOWN]  = ~btn_down;
        pbdat_rd[PIN_BTN_RIGHT] = ~btn_right;
        pbdat_rd[PIN_BTN_UP]    = ~btn_up;
        pbdat_rd[PIN_BTN_L]     = ~btn_l;
        pbdat_rd[PIN_BTN_B]     = ~btn_b;
        pbdat_rd[PIN_BTN_A]     = ~btn_a;
        pbdat_rd[PIN_BTN_R]     = ~btn_r;

        pddat_rd = reg_pddat;
        pddat_rd[PIN_SMC_RNB] = smc_rnb;
        pddat_rd[PIN_SMC_NRE] = reg_pddat[PIN_SMC_NRE];
        pddat_rd[PIN_SMC_NCE] = reg_pddat[PIN_SMC_NCE];
        pddat_rd[PIN_SMC_NWP] = smc_wp_n;

        pedat_rd = reg_pedat;
        pedat_rd[PIN_BTN_SELECT] = ~btn_select;
        pedat_rd[PIN_BTN_START]  = ~btn_start;
        pedat_rd[PIN_SMC_CLE]    = reg_pedat[PIN_SMC_CLE];
        pedat_rd[PIN_SMC_ALE]    = reg_pedat[PIN_SMC_ALE];
        pedat_rd[PIN_SMC_NWE]    = reg_pedat[PIN_SMC_NWE];
        pedat_rd[PIN_SMC_CD_N]   = smc_cd_n;

        rdata_mux = 32'h0000_0000;
        case (mmio_addr[6:2])
            5'h00: rdata_mux = reg_pacon;
            5'h01: rdata_mux = reg_padat;
            5'h02: rdata_mux = reg_pbcon;
            5'h03: rdata_mux = pbdat_rd;
            5'h04: rdata_mux = reg_pbup;
            5'h05: rdata_mux = reg_pccon;
            5'h06: rdata_mux = reg_pcdat;
            5'h07: rdata_mux = reg_pcup;
            5'h08: rdata_mux = reg_pdcon;
            5'h09: rdata_mux = pddat_rd;
            5'h0A: rdata_mux = reg_pdup;
            5'h0B: rdata_mux = reg_pecon;
            5'h0C: rdata_mux = pedat_rd;
            5'h0D: rdata_mux = reg_peup;
            5'h0E: rdata_mux = reg_pfcon;
            5'h0F: rdata_mux = reg_pfdat;
            5'h10: rdata_mux = reg_pfup;
            5'h11: rdata_mux = reg_pgcon;
            5'h12: rdata_mux = reg_pgdat;
            5'h13: rdata_mux = reg_pgup;
            5'h14: rdata_mux = reg_opencr;
            5'h15: rdata_mux = reg_misccr;
            5'h16: rdata_mux = reg_extint;
            default: rdata_mux = 32'h0000_0000;
        endcase
    end

    // Sequential Register File & UDA1330 L3 Decoder
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            reg_pacon    <= 32'h0000_0000;
            reg_padat    <= 32'h0000_0000;
            reg_pbcon    <= 32'h0000_0000;
            reg_pbdat    <= 32'h0000_FF00;
            reg_pbup     <= 32'h0000_0000;
            reg_pccon    <= 32'h0000_0000;
            reg_pcdat    <= 32'h0000_0000;
            reg_pcup     <= 32'h0000_0000;
            reg_pdcon    <= 32'h0000_0000;
            reg_pddat    <= 32'h0000_01C0; // nRE=1, nCE=1, nWP=1
            reg_pdup     <= 32'h0000_0000;
            reg_pecon    <= 32'h0000_0000;
            reg_pedat    <= 32'h0000_0608; // nWE=1, L3MODE=1, L3CLOCK=1
            reg_peup     <= 32'h0000_0000;
            reg_pfcon    <= 32'h0000_0000;
            reg_pfdat    <= 32'h0000_0000;
            reg_pfup     <= 32'h0000_0000;
            reg_pgcon    <= 32'h0000_0000;
            reg_pgdat    <= 32'h0000_0000;
            reg_pgup     <= 32'h0000_0000;
            reg_opencr   <= 32'h0000_0000;
            reg_misccr   <= 32'h0000_0000;
            reg_extint   <= 32'h0000_0000;

            mmio_rdata   <= 32'h0000_0000;

            l3_clk_prev  <= 1'b1;
            l3_mode_prev <= 1'b1;
            l3_bit_cnt   <= 3'd0;
            l3_shift     <= 7'h00;
            l3_addr      <= 8'h00;
            dac_mute     <= 1'b0;
            dac_vol      <= 6'd0;
        end else begin
            // Track L3 edge history
            l3_clk_prev  <= l3_clk;
            l3_mode_prev <= l3_mode;

            // UDA1330ATS L3 bit-bang protocol decoder (LSB-first)
            if (l3_mode != l3_mode_prev) begin
                // Resync bit counter on any L3MODE edge
                l3_bit_cnt <= 3'd0;
            end else if (l3_clk && !l3_clk_prev) begin
                l3_shift <= {l3_data, l3_shift[6:1]};
                if (l3_bit_cnt == 3'd7) begin
                    l3_bit_cnt <= 3'd0;
                    if (!l3_mode) begin
                        // Address phase
                        l3_addr <= l3_next_byte;
                    end else begin
                        // Data transfer phase
                        if (l3_addr == UDA1330_ADDR_DATA0) begin
                            if (l3_next_byte[7:6] == 2'b00) begin
                                dac_vol <= l3_next_byte[5:0];
                            end else if (l3_next_byte[7:6] == 2'b10) begin
                                dac_mute <= l3_next_byte[2];
                            end
                        end
                    end
                end else begin
                    l3_bit_cnt <= l3_bit_cnt + 3'd1;
                end
            end

            // MMIO Slave read/write (1-cycle registered rdata)
            if (mmio_sel) begin
                if (mmio_we) begin
                    case (mmio_addr[6:2])
                        5'h00: reg_pacon  <= apply_be(reg_pacon,  mmio_wdata, mmio_be);
                        5'h01: reg_padat  <= apply_be(reg_padat,  mmio_wdata, mmio_be);
                        5'h02: reg_pbcon  <= apply_be(reg_pbcon,  mmio_wdata, mmio_be);
                        5'h03: reg_pbdat  <= apply_be(reg_pbdat,  mmio_wdata, mmio_be);
                        5'h04: reg_pbup   <= apply_be(reg_pbup,   mmio_wdata, mmio_be);
                        5'h05: reg_pccon  <= apply_be(reg_pccon,  mmio_wdata, mmio_be);
                        5'h06: reg_pcdat  <= apply_be(reg_pcdat,  mmio_wdata, mmio_be);
                        5'h07: reg_pcup   <= apply_be(reg_pcup,   mmio_wdata, mmio_be);
                        5'h08: reg_pdcon  <= apply_be(reg_pdcon,  mmio_wdata, mmio_be);
                        5'h09: reg_pddat  <= apply_be(reg_pddat,  mmio_wdata, mmio_be);
                        5'h0A: reg_pdup   <= apply_be(reg_pdup,   mmio_wdata, mmio_be);
                        5'h0B: reg_pecon  <= apply_be(reg_pecon,  mmio_wdata, mmio_be);
                        5'h0C: reg_pedat  <= apply_be(reg_pedat,  mmio_wdata, mmio_be);
                        5'h0D: reg_peup   <= apply_be(reg_peup,   mmio_wdata, mmio_be);
                        5'h0E: reg_pfcon  <= apply_be(reg_pfcon,  mmio_wdata, mmio_be);
                        5'h0F: reg_pfdat  <= apply_be(reg_pfdat,  mmio_wdata, mmio_be);
                        5'h10: reg_pfup   <= apply_be(reg_pfup,   mmio_wdata, mmio_be);
                        5'h11: reg_pgcon  <= apply_be(reg_pgcon,  mmio_wdata, mmio_be);
                        5'h12: reg_pgdat  <= apply_be(reg_pgdat,  mmio_wdata, mmio_be);
                        5'h13: reg_pgup   <= apply_be(reg_pgup,   mmio_wdata, mmio_be);
                        5'h14: reg_opencr <= apply_be(reg_opencr, mmio_wdata, mmio_be);
                        5'h15: reg_misccr <= apply_be(reg_misccr, mmio_wdata, mmio_be);
                        5'h16: reg_extint <= apply_be(reg_extint, mmio_wdata, mmio_be);
                        default: ;
                    endcase
                end else begin
                    mmio_rdata <= rdata_mux;
                end
            end
        end
    end

endmodule
