// gp32_clkgen.sv — S3C2400X Clock & Power Management (0x1480_0000) + Synchronous NCO Strobes
`timescale 1ns/1ps

module gp32_clkgen #(
    parameter bit CLK_SYS_66M = 1'b0      // 0 = 80.00 MHz (MiSTer), 1 = 66.6667 MHz (200/3 MHz, Analogue Pocket)
) (
    input  logic        clk_sys,          // Master system clock (80.00 MHz or 66.6667 MHz)
    input  logic        rst_in,           // External/OSD/PLL async reset (active high)
    input  logic        sdram_init_done,  // Hold rst_cpu until SDRAM initialized
    input  logic        ioctl_download,   // Hold rst_cpu during ioctl download

    output logic        rst_sys,          // Synchronized system reset
    output logic        rst_cpu,          // CPU reset (held 32 cycles after init/download)

    output logic        ce_cpu,           // Synchronous CPU clock enable (<= clk_sys)
    output logic        ce_hclk,          // Synchronous HCLK enable (<= clk_sys)
    output logic        ce_pclk,          // Synchronous PCLK enable (<= clk_sys)
    output logic        ce_pix,           // Fixed 6.667 MHz pixel clock enable (/12 @ 80 MHz, /10 @ 66.67 MHz)

    // MMIO Slave (0x1480_0000 - 0x1480_0017)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [4:0]  mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata
);

    // -------------------------------------------------------------------------
    // 2-Stage Reset Synchronizer (async assert, sync deassert)
    // -------------------------------------------------------------------------
    logic rst_sync_0, rst_sync_1;

    always_ff @(posedge clk_sys or posedge rst_in) begin
        if (rst_in) begin
            rst_sync_0 <= 1'b1;
            rst_sync_1 <= 1'b1;
        end else begin
            rst_sync_0 <= 1'b0;
            rst_sync_1 <= rst_sync_0;
        end
    end

    assign rst_sys = rst_sync_1;

    // Hold rst_cpu for 32 clk_sys cycles after rst_sys clears, SDRAM inits, and download finishes
    logic [5:0] cpu_rst_cnt;

    always_ff @(posedge clk_sys) begin
        if (rst_sys || !sdram_init_done || ioctl_download) begin
            cpu_rst_cnt <= 6'd32;
            rst_cpu     <= 1'b1;
        end else if (cpu_rst_cnt != 6'd0) begin
            cpu_rst_cnt <= cpu_rst_cnt - 6'd1;
            rst_cpu     <= 1'b1;
        end else begin
            rst_cpu     <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // S3C2400X Clock & Power Management Registers (0x1480_0000)
    // -------------------------------------------------------------------------
    logic [31:0] reg_locktime;
    logic [31:0] reg_mpllcon;
    logic [31:0] reg_upllcon;
    logic [31:0] reg_clkcon;
    logic [31:0] reg_clkslow;
    logic [31:0] reg_clkdivn;
    logic        mpll_written;

    // -------------------------------------------------------------------------
    // Sequential 28-Cycle Shift-Subtract Divider for Fractional NCO Step
    // -------------------------------------------------------------------------
    // Fin = 12 MHz.
    // @ 80.0000 MHz (CLK_SYS_66M == 0):
    //   Slow mode: (12 * 65536) / (80 * div_val)          = 786432 / (80 * div_val)
    //   PLL  mode: ((m + 8) * 3 * 65536) / (20 * (p + 2) * (1 << s))
    // @ 66.6667 MHz = 200/3 MHz (CLK_SYS_66M == 1):
    //   Slow mode: (12 * 65536) / ((200/3) * div_val)     = 589824 / (50 * div_val)
    //   PLL  mode: ((m + 8) * 9 * 65536) / (50 * (p + 2) * (1 << s))
    localparam logic [21:0] RESET_FCLK_STEP = CLK_SYS_66M ? 22'd11796 : 22'd9830; // 12.00 MHz
    localparam logic [3:0]  PIX_DIV_MAX     = CLK_SYS_66M ? 4'd9      : 4'd11;    // 6.6667 MHz ce_pix

    logic        div_start;
    logic        div_busy;
    logic [4:0]  div_cnt;
    logic [27:0] div_num;
    logic [15:0] div_den;
    logic [15:0] div_rem;
    logic [20:0] div_quot;
    logic [21:0] fclk_raw_step;

    logic [27:0] next_num_comb;
    logic [15:0] next_den_comb;
    logic [7:0]  mpll_m;
    logic [5:0]  mpll_p;
    logic [1:0]  mpll_s;
    logic [2:0]  slow_val;
    logic        slow_bit;
    logic [3:0]  slow_div_val;
    logic [8:0]  m_plus_8;
    logic [6:0]  p_plus_2;
    logic [15:0] den_base;
    logic        unused_addr_bits;

    assign unused_addr_bits = &{1'b0, mmio_addr[1:0]};

    // Combinational next-step calculation from current/pending register values
    always_comb begin
        mpll_m   = reg_mpllcon[19:12];
        mpll_p   = reg_mpllcon[9:4];
        mpll_s   = reg_mpllcon[1:0];
        slow_val = reg_clkslow[2:0];
        slow_bit = reg_clkslow[4];

        // Slow divider: when CLKSLOW[4]==1 use SLOW_VAL (0 -> 1, n -> 2*n);
        // before first MPLLCON write with CLKSLOW[4]==0, default Fin = 12 MHz (div = 1).
        if (slow_bit) begin
            slow_div_val = (slow_val == 3'd0) ? 4'd1 : {slow_val, 1'b0};
        end else begin
            slow_div_val = 4'd1;
        end

        m_plus_8 = {1'b0, mpll_m} + 9'd8;
        p_plus_2 = {1'b0, mpll_p} + 7'd2;
        den_base = ({9'd0, p_plus_2} * (CLK_SYS_66M ? 16'd50 : 16'd20));

        if (slow_bit || !mpll_written) begin
            // 80 MHz: 12 * 65536 / (80 * div); 66.67 MHz: 9 * 65536 / (50 * div)
            next_num_comb = CLK_SYS_66M ? 28'd589824 : 28'd786432;
            next_den_comb = {12'd0, slow_div_val} * (CLK_SYS_66M ? 16'd50 : 16'd80);
        end else begin
            // 80 MHz: ((m+8)*3) << 16 (max 789); 66.67 MHz: ((m+8)*9) << 16 (max 2367, fits 12 bits)
            next_num_comb = {({3'd0, m_plus_8} * (CLK_SYS_66M ? 12'd9 : 12'd3)), 16'd0};
            case (mpll_s)
                2'd0: next_den_comb = den_base;
                2'd1: next_den_comb = {den_base[14:0], 1'b0};
                2'd2: next_den_comb = {den_base[13:0], 2'b00};
                2'd3: next_den_comb = {den_base[12:0], 3'b000};
            endcase
        end
    end

    // Register writes & divider trigger
    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            reg_locktime <= 32'h00FF_FFFF;
            reg_mpllcon  <= 32'h0005_C080;
            reg_upllcon  <= 32'h0002_8080;
            reg_clkcon   <= 32'h0000_7FF8;
            reg_clkslow  <= 32'h0000_0004;
            reg_clkdivn  <= 32'h0000_0000;
            mpll_written <= 1'b0;
            mmio_rdata   <= 32'h0000_0000;
            div_start    <= 1'b0;
        end else begin
            div_start <= 1'b0;

            if (mmio_sel) begin
                if (mmio_we) begin
                    case (mmio_addr[4:2])
                        3'd0: begin
                            if (mmio_be[0]) reg_locktime[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_locktime[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_locktime[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_locktime[31:24] <= mmio_wdata[31:24];
                        end
                        3'd1: begin
                            if (mmio_be[0]) reg_mpllcon[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_mpllcon[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_mpllcon[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_mpllcon[31:24] <= mmio_wdata[31:24];
                            mpll_written <= 1'b1;
                            div_start    <= 1'b1;
                        end
                        3'd2: begin
                            if (mmio_be[0]) reg_upllcon[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_upllcon[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_upllcon[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_upllcon[31:24] <= mmio_wdata[31:24];
                        end
                        3'd3: begin
                            if (mmio_be[0]) reg_clkcon[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_clkcon[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_clkcon[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_clkcon[31:24] <= mmio_wdata[31:24];
                        end
                        3'd4: begin
                            if (mmio_be[0]) reg_clkslow[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_clkslow[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_clkslow[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_clkslow[31:24] <= mmio_wdata[31:24];
                            div_start <= 1'b1;
                        end
                        3'd5: begin
                            if (mmio_be[0]) reg_clkdivn[7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_clkdivn[15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_clkdivn[23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_clkdivn[31:24] <= mmio_wdata[31:24];
                        end
                        default: ;
                    endcase
                end else begin
                    case (mmio_addr[4:2])
                        3'd0: mmio_rdata <= reg_locktime;
                        3'd1: mmio_rdata <= reg_mpllcon;
                        3'd2: mmio_rdata <= reg_upllcon;
                        3'd3: mmio_rdata <= reg_clkcon;
                        3'd4: mmio_rdata <= reg_clkslow;
                        3'd5: mmio_rdata <= reg_clkdivn;
                        default: mmio_rdata <= 32'h0000_0000;
                    endcase
                end
            end
        end
    end

    // Sequential restoring shift-subtract divider (28 cycles)
    logic [16:0] div_next_rem;
    logic [15:0] div_sub_rem;
    logic        div_ge;

    always_comb begin
        div_next_rem = {div_rem, div_num[27]};
        div_ge       = (div_next_rem >= {1'b0, div_den});
        div_sub_rem  = div_next_rem[15:0] - div_den;
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            div_busy      <= 1'b0;
            div_cnt       <= 5'd0;
            div_num       <= 28'd0;
            div_den       <= 16'd1;
            div_rem       <= 16'd0;
            div_quot      <= 21'd0;
            fclk_raw_step <= RESET_FCLK_STEP;
        end else if (div_start) begin
            div_busy <= 1'b1;
            div_cnt  <= 5'd27;
            div_num  <= next_num_comb;
            div_den  <= (next_den_comb == 16'd0) ? 16'd1 : next_den_comb;
            div_rem  <= 16'd0;
            div_quot <= 21'd0;
        end else if (div_busy) begin
            div_num <= {div_num[26:0], 1'b0};
            if (div_ge) begin
                div_rem  <= div_sub_rem;
                div_quot <= {div_quot[19:0], 1'b1};
            end else begin
                div_rem  <= div_next_rem[15:0];
                div_quot <= {div_quot[19:0], 1'b0};
            end

            if (div_cnt == 5'd0) begin
                div_busy      <= 1'b0;
                if (div_ge) begin
                    fclk_raw_step <= {div_quot, 1'b1};
                end else begin
                    fclk_raw_step <= {div_quot, 1'b0};
                end
            end else begin
                div_cnt <= div_cnt - 5'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Clamped Steps & 16-bit Fractional NCO Phase Accumulators
    // -------------------------------------------------------------------------
    logic [21:0] hclk_raw_step;
    logic [21:0] pclk_raw_step;
    logic [16:0] cpu_step;
    logic [16:0] hclk_step;
    logic [16:0] pclk_step;

    always_comb begin
        hclk_raw_step = reg_clkdivn[1] ? {1'b0, fclk_raw_step[21:1]} : fclk_raw_step;
        pclk_raw_step = reg_clkdivn[0] ? {1'b0, hclk_raw_step[21:1]} : hclk_raw_step;

        cpu_step  = (fclk_raw_step >= 22'h010000) ? 17'h10000 : fclk_raw_step[16:0];
        hclk_step = (hclk_raw_step >= 22'h010000) ? 17'h10000 : hclk_raw_step[16:0];
        pclk_step = (pclk_raw_step >= 22'h010000) ? 17'h10000 : pclk_raw_step[16:0];
    end

    logic [15:0] acc_cpu, acc_hclk, acc_pclk;
    logic [3:0]  pix_cnt;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            acc_cpu  <= 16'd0;
            acc_hclk <= 16'd0;
            acc_pclk <= 16'd0;
            ce_cpu   <= 1'b0;
            ce_hclk  <= 1'b0;
            ce_pclk  <= 1'b0;
            pix_cnt  <= 4'd0;
            ce_pix   <= 1'b0;
        end else begin
            {ce_cpu,  acc_cpu}  <= {1'b0, acc_cpu}  + cpu_step;
            {ce_hclk, acc_hclk} <= {1'b0, acc_hclk} + hclk_step;
            {ce_pclk, acc_pclk} <= {1'b0, acc_pclk} + pclk_step;

            if (pix_cnt == PIX_DIV_MAX) begin
                pix_cnt <= 4'd0;
                ce_pix  <= 1'b1;
            end else begin
                pix_cnt <= pix_cnt + 4'd1;
                ce_pix  <= 1'b0;
            end
        end
    end

endmodule
