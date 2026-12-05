// s3c2400_misc_stubs.sv — S3C2400X Watchdog Timer, Live BCD/Tick RTC, Memory Controller & Misc Peripherals
`timescale 1ns/1ps

module s3c2400_misc_stubs #(
    parameter int RTC_TICK_DIV = 625000   // 80.00 MHz / 128 Hz = 625,000 cycles per 128 Hz RTC base tick
) (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pclk,          // Scaled PCLK enable for Watchdog Timer (0x1530_0000)

    // MiSTer hps_io Wall-Clock RTC [64:0]:
    //   [64]=toggle, [55:48]=wday(0=Sun..6=Sat), [47:40]=BCD year, [39:32]=BCD mon,
    //   [31:24]=BCD day, [23:16]=BCD hour, [15:8]=BCD min, [7:0]=BCD sec
    input  logic [64:0] rtc_in,

    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [15:0] mmio_addr,        // [15:12]=sub-block ID, [11:0]=offset
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    output logic        irq_rtc_tick,     // 1-cycle pulse -> INTC bit 8 (INT_TICK)
    output logic        irq_wdt,          // 1-cycle pulse -> INTC bit 9 (INT_WDT)
    output logic        wdt_reset_req     // 1-cycle pulse -> synchronous SoC soft-reset
);

    // Sub-block IDs (driven by s3c2400_bus on mmio_addr[15:12]):
    // 4'h0: Memory Controller (0x1400_0000)
    // 4'h1: USB Host          (0x1420_0000)
    // 4'h2: UART0             (0x1500_0000)
    // 4'h3: UART1             (0x1500_4000)
    // 4'h4: USB Device        (0x1520_0000)
    // 4'h5: Watchdog Timer    (0x1530_0000)
    // 4'h6: I2C               (0x1540_0000)
    // 4'h7: RTC               (0x1570_0000)
    // 4'h8: ADC               (0x1580_0000)
    // 4'h9: SPI               (0x1590_0000)
    // 4'hA: MMC               (0x15A0_0000)

    logic unused_rtc_bits;
    assign unused_rtc_bits = &{1'b0, rtc_in[63:51], rtc_in[31:30], rtc_in[23:22], rtc_in[15], rtc_in[7], rtc_in[39:37]};

    // 4'h0: Memory Controller (13 RW regs: +0x00 .. +0x30)
    logic [31:0] memctrl_regs [0:12];

    // 4'h2 / 4'h3: UART0 / UART1 RW regs
    logic [31:0] uart_ulcon  [0:1];
    logic [31:0] uart_ucon   [0:1];
    logic [31:0] uart_ufcon  [0:1];
    logic [31:0] uart_umcon  [0:1];
    logic [31:0] uart_ubrdiv [0:1];

    // 4'h5: S3C2400X Watchdog Timer (0x1530_0000)
    //   WTCON[15:8]=Prescaler, [5]=WDT_EN, [4:3]=ClockSel(/16,/32,/64,/128), [2]=INT_EN, [0]=RST_EN
    //   wdt_sw_armed stays 0 at boot so Quick-Boot .fxe/.gxb titles (which expect BIOS to have
    //   disabled WDT) are never unexpectedly reset, while any software write to WTCON arms it.
    logic [31:0] wdt_wtcon;
    logic [31:0] wdt_wtdat;
    logic [31:0] wdt_wtcnt;
    logic        wdt_sw_armed;
    logic [7:0]  wdt_pre_cnt;
    logic [6:0]  wdt_div_cnt;
    logic [6:0]  wdt_div_reload;

    // 4'h6: I2C
    logic [31:0] iic_con;
    logic [31:0] iic_stat;
    logic [31:0] iic_add;
    logic [31:0] iic_ds;

    // 4'h7: RTC — 128 Hz TICINT Tick Counter (IRQ #8) + Live BCD Calendar synced to MiSTer hps_io
    logic [31:0] rtc_con;
    logic [31:0] rtc_ticnt;
    logic [31:0] rtc_alm;
    logic [19:0] rtc_div_cnt;
    logic [6:0]  rtc_tic_cur;

    logic [19:0] rtc_128_div;
    logic [6:0]  rtc_1hz_cnt;
    logic        rtc_toggle_prev;
    logic [6:0]  bcd_sec;   // 00..59
    logic [6:0]  bcd_min;   // 00..59
    logic [5:0]  bcd_hour;  // 00..23
    logic [5:0]  bcd_date;  // 01..31
    logic [2:0]  bcd_day;   // 1..7 (Sun..Sat)
    logic [4:0]  bcd_mon;   // 01..12
    logic [7:0]  bcd_year;  // 00..99

    // 4'h8: ADC
    logic [31:0] adc_con;

    // 4'h9: SPI
    logic [31:0] spi_con;
    logic [31:0] spi_pin;
    logic [31:0] spi_pre;
    logic [31:0] spi_tdat;

    // 4'h1, 4'h4, 4'hA: Single RW scratch regs for USBH / USBD / MMC
    logic [31:0] usbh_stub;
    logic [31:0] usbd_stub;
    logic [31:0] mmc_stub;

    logic [3:0]  blk_id;
    logic [11:0] blk_off;
    logic        uart_ch;
    integer      idx;

    // Combinational helpers for WDT divider reload & BCD days-in-month
    logic [5:0]  bcd_max_date;
    logic        is_leap_year;

    always_comb begin
        blk_id  = mmio_addr[15:12];
        blk_off = mmio_addr[11:0];
        uart_ch = mmio_addr[12]; // 4'h2 -> 0 (UART0), 4'h3 -> 1 (UART1)

        case (wdt_wtcon[4:3])
            2'b00: wdt_div_reload = 7'd15;   // /16
            2'b01: wdt_div_reload = 7'd31;   // /32
            2'b10: wdt_div_reload = 7'd63;   // /64
            2'b11: wdt_div_reload = 7'd127;  // /128
        endcase

        // BCD year % 4 == 0: (tens even & ones in {0,4,8}) OR (tens odd & ones in {2,6})
        is_leap_year = (!bcd_year[4] && (bcd_year[1:0] == 2'b00))
                    || ( bcd_year[4] && (bcd_year[1:0] == 2'b10));

        case (bcd_mon)
            5'h02:                         bcd_max_date = is_leap_year ? 6'h29 : 6'h28;
            5'h04, 5'h06, 5'h09, 5'h11:    bcd_max_date = 6'h30;
            default:                       bcd_max_date = 6'h31;
        endcase
    end

    // Helper function for byte-enabled 32-bit merge (pure combinational, no local state)
    function automatic logic [31:0] be_merge(
        input logic [31:0] old_val,
        input logic [31:0] new_val,
        input logic [3:0]  be
    );
        logic [31:0] res;
        res = old_val;
        if (be[0]) res[7:0]   = new_val[7:0];
        if (be[1]) res[15:8]  = new_val[15:8];
        if (be[2]) res[23:16] = new_val[23:16];
        if (be[3]) res[31:24] = new_val[31:24];
        be_merge = res;
    endfunction

    // Helper: increment a 2-digit BCD value
    function automatic logic [7:0] bcd_inc8(input logic [7:0] v);
        if (v[3:0] == 4'd9) bcd_inc8 = {v[7:4] + 4'd1, 4'd0};
        else                bcd_inc8 = {v[7:4], v[3:0] + 4'd1};
    endfunction

    logic [7:0] next_sec_inc, next_min_inc, next_hour_inc, next_date_inc, next_mon_inc, next_year_inc;
    logic       unused_bcd_inc;
    assign unused_bcd_inc = &{1'b0, next_sec_inc[7], next_min_inc[7], next_hour_inc[7:6], next_date_inc[7:6], next_mon_inc[7:5]};
    always_comb begin
        next_sec_inc  = bcd_inc8({1'b0, bcd_sec});
        next_min_inc  = bcd_inc8({1'b0, bcd_min});
        next_hour_inc = bcd_inc8({2'b00, bcd_hour});
        next_date_inc = bcd_inc8({2'b00, bcd_date});
        next_mon_inc  = bcd_inc8({3'b000, bcd_mon});
        next_year_inc = bcd_inc8(bcd_year);
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            for (idx = 0; idx < 13; idx = idx + 1) begin
                memctrl_regs[idx] <= 32'h0000_0000;
            end
            for (idx = 0; idx < 2; idx = idx + 1) begin
                uart_ulcon[idx]  <= 32'h0000_0000;
                uart_ucon[idx]   <= 32'h0000_0000;
                uart_ufcon[idx]  <= 32'h0000_0000;
                uart_umcon[idx]  <= 32'h0000_0000;
                uart_ubrdiv[idx] <= 32'h0000_0000;
            end
            wdt_wtcon       <= 32'h0000_8021;
            wdt_wtdat       <= 32'h0000_8000;
            wdt_wtcnt       <= 32'h0000_8000;
            wdt_sw_armed    <= 1'b0;
            wdt_pre_cnt     <= 8'h80;
            wdt_div_cnt     <= 7'd15;
            irq_wdt         <= 1'b0;
            wdt_reset_req   <= 1'b0;

            iic_con         <= 32'h0000_0000;
            iic_stat        <= 32'h0000_0000;
            iic_add         <= 32'h0000_0000;
            iic_ds          <= 32'h0000_0000;

            rtc_con         <= 32'h0000_0000;
            rtc_ticnt       <= 32'h0000_0000;
            rtc_alm         <= 32'h0000_0000;
            rtc_div_cnt     <= 20'd0;
            rtc_tic_cur     <= 7'd0;
            irq_rtc_tick    <= 1'b0;

            rtc_128_div     <= 20'(RTC_TICK_DIV - 1);
            rtc_1hz_cnt     <= 7'd127;
            rtc_toggle_prev <= rtc_in[64];
            if (rtc_in[39:32] != 8'd0) begin
                // MiSTer HPS has populated live wall-clock BCD time
                bcd_sec  <= rtc_in[6:0];
                bcd_min  <= rtc_in[14:8];
                bcd_hour <= rtc_in[21:16];
                bcd_date <= rtc_in[29:24];
                bcd_day  <= rtc_in[50:48] + 3'd1;
                bcd_mon  <= rtc_in[36:32];
                bcd_year <= rtc_in[47:40];
            end else begin
                // Fallback default when rtc_in is tied 0 (e.g. unit simulation)
                bcd_sec  <= 7'h00;
                bcd_min  <= 7'h00;
                bcd_hour <= 6'h12;
                bcd_date <= 6'h01;
                bcd_day  <= 3'd5;   // Thursday
                bcd_mon  <= 5'h01;
                bcd_year <= 8'h26;  // 2026
            end

            adc_con         <= 32'h0000_BC40; // ECFLG=1, ENABLE_START=0
            spi_con         <= 32'h0000_0000;
            spi_pin         <= 32'h0000_0000;
            spi_pre         <= 32'h0000_0000;
            spi_tdat        <= 32'h0000_00FF;
            usbh_stub       <= 32'h0000_0000;
            usbd_stub       <= 32'h0000_0000;
            mmc_stub        <= 32'h0000_0000;
            mmio_rdata      <= 32'h0000_0000;
        end else begin
            // Default single-cycle pulses
            irq_rtc_tick  <= 1'b0;
            irq_wdt       <= 1'b0;
            wdt_reset_req <= 1'b0;

            // -----------------------------------------------------------------
            // 1. S3C2400X Watchdog Timer Countdown (clocked by ce_pclk)
            // -----------------------------------------------------------------
            if (wdt_sw_armed && wdt_wtcon[5]) begin
                if (ce_pclk) begin
                    if (wdt_pre_cnt == 8'd0) begin
                        wdt_pre_cnt <= wdt_wtcon[15:8];
                        if (wdt_div_cnt == 7'd0) begin
                            wdt_div_cnt <= wdt_div_reload;
                            if (wdt_wtcnt[15:0] <= 16'd1) begin
                                wdt_wtcnt[15:0] <= wdt_wtdat[15:0];
                                if (wdt_wtcon[2]) irq_wdt       <= 1'b1;
                                if (wdt_wtcon[0]) wdt_reset_req <= 1'b1;
                            end else begin
                                wdt_wtcnt[15:0] <= wdt_wtcnt[15:0] - 16'd1;
                            end
                        end else begin
                            wdt_div_cnt <= wdt_div_cnt - 7'd1;
                        end
                    end else begin
                        wdt_pre_cnt <= wdt_pre_cnt - 8'd1;
                    end
                end
            end else begin
                wdt_pre_cnt <= wdt_wtcon[15:8];
                wdt_div_cnt <= wdt_div_reload;
            end

            // -----------------------------------------------------------------
            // 2. S3C2400X RTC Tick Timer (0x1570_0044 TICINT: 128 Hz -> IRQ #8)
            // -----------------------------------------------------------------
            if (rtc_ticnt[7]) begin
                if (rtc_div_cnt == 20'd0) begin
                    rtc_div_cnt <= 20'(RTC_TICK_DIV - 1);
                    if (rtc_tic_cur == 7'd0) begin
                        rtc_tic_cur  <= rtc_ticnt[6:0];
                        irq_rtc_tick <= 1'b1;
                    end else begin
                        rtc_tic_cur <= rtc_tic_cur - 7'd1;
                    end
                end else begin
                    rtc_div_cnt <= rtc_div_cnt - 20'd1;
                end
            end else begin
                rtc_div_cnt <= 20'(RTC_TICK_DIV - 1);
                rtc_tic_cur <= rtc_ticnt[6:0];
            end

            // -----------------------------------------------------------------
            // 3. Live BCD Calendar Clock (synced to MiSTer hps_io RTC[64:0] + 1 Hz tick)
            // -----------------------------------------------------------------
            rtc_toggle_prev <= rtc_in[64];
            if (rtc_in[64] != rtc_toggle_prev) begin
                bcd_sec     <= rtc_in[6:0];
                bcd_min     <= rtc_in[14:8];
                bcd_hour    <= rtc_in[21:16];
                bcd_date    <= rtc_in[29:24];
                bcd_day     <= rtc_in[50:48] + 3'd1;
                bcd_mon     <= rtc_in[36:32];
                bcd_year    <= rtc_in[47:40];
                rtc_128_div <= 20'(RTC_TICK_DIV - 1);
                rtc_1hz_cnt <= 7'd127;
            end else if (rtc_128_div == 20'd0) begin
                rtc_128_div <= 20'(RTC_TICK_DIV - 1);
                if (rtc_1hz_cnt == 7'd0) begin
                    rtc_1hz_cnt <= 7'd127;
                    if (bcd_sec == 7'h59) begin
                        bcd_sec <= 7'h00;
                        if (bcd_min == 7'h59) begin
                            bcd_min <= 7'h00;
                            if (bcd_hour == 6'h23) begin
                                bcd_hour <= 6'h00;
                                bcd_day  <= (bcd_day == 3'd7) ? 3'd1 : (bcd_day + 3'd1);
                                if (bcd_date >= bcd_max_date) begin
                                    bcd_date <= 6'h01;
                                    if (bcd_mon == 5'h12) begin
                                        bcd_mon  <= 5'h01;
                                        bcd_year <= (bcd_year == 8'h99) ? 8'h00 : next_year_inc;
                                    end else begin
                                        bcd_mon <= next_mon_inc[4:0];
                                    end
                                end else begin
                                    bcd_date <= next_date_inc[5:0];
                                end
                            end else begin
                                bcd_hour <= next_hour_inc[5:0];
                            end
                        end else begin
                            bcd_min <= next_min_inc[6:0];
                        end
                    end else begin
                        bcd_sec <= next_sec_inc[6:0];
                    end
                end else begin
                    rtc_1hz_cnt <= rtc_1hz_cnt - 7'd1;
                end
            end else begin
                rtc_128_div <= rtc_128_div - 20'd1;
            end

            // -----------------------------------------------------------------
            // 4. Unified MMIO Register Read / Write
            // -----------------------------------------------------------------
            if (mmio_sel) begin
            if (mmio_we) begin
                case (blk_id)
                    4'h0: begin
                        if (blk_off[11:2] <= 10'd12) begin
                            memctrl_regs[blk_off[5:2]] <= be_merge(memctrl_regs[blk_off[5:2]], mmio_wdata, mmio_be);
                        end
                    end
                    4'h1: begin
                        if (blk_off == 12'h000) usbh_stub <= be_merge(usbh_stub, mmio_wdata, mmio_be);
                    end
                    4'h2, 4'h3: begin
                        case (blk_off[5:2])
                            4'h0: uart_ulcon[uart_ch]  <= be_merge(uart_ulcon[uart_ch],  mmio_wdata, mmio_be);
                            4'h1: uart_ucon[uart_ch]   <= be_merge(uart_ucon[uart_ch],   mmio_wdata, mmio_be);
                            4'h2: uart_ufcon[uart_ch]  <= be_merge(uart_ufcon[uart_ch],  mmio_wdata, mmio_be);
                            4'h3: uart_umcon[uart_ch]  <= be_merge(uart_umcon[uart_ch],  mmio_wdata, mmio_be);
                            4'hA: uart_ubrdiv[uart_ch] <= be_merge(uart_ubrdiv[uart_ch], mmio_wdata, mmio_be);
                            default: ;
                        endcase
                    end
                    4'h4: begin
                        if (blk_off == 12'h000) usbd_stub <= be_merge(usbd_stub, mmio_wdata, mmio_be);
                    end
                    4'h5: begin
                        case (blk_off[3:2])
                            2'd0: begin
                                wdt_wtcon    <= be_merge(wdt_wtcon, mmio_wdata, mmio_be);
                                wdt_sw_armed <= 1'b1;
                                if (mmio_be[1]) wdt_pre_cnt <= mmio_wdata[15:8];
                                if (mmio_be[0]) begin
                                    case (mmio_wdata[4:3])
                                        2'b00: wdt_div_cnt <= 7'd15;
                                        2'b01: wdt_div_cnt <= 7'd31;
                                        2'b10: wdt_div_cnt <= 7'd63;
                                        2'b11: wdt_div_cnt <= 7'd127;
                                    endcase
                                end
                            end
                            2'd1: wdt_wtdat <= be_merge(wdt_wtdat, mmio_wdata, mmio_be);
                            2'd2: wdt_wtcnt <= be_merge(wdt_wtcnt, mmio_wdata, mmio_be);
                            default: ;
                        endcase
                    end
                    4'h6: begin
                        case (blk_off[3:2])
                            2'd0: iic_con  <= be_merge(iic_con,  mmio_wdata, mmio_be);
                            2'd1: iic_stat <= be_merge(iic_stat, mmio_wdata, mmio_be);
                            2'd2: iic_add  <= be_merge(iic_add,  mmio_wdata, mmio_be);
                            2'd3: iic_ds   <= be_merge(iic_ds,   mmio_wdata, mmio_be);
                        endcase
                    end
                    4'h7: begin
                        case (blk_off)
                            12'h040: rtc_con   <= be_merge(rtc_con,   mmio_wdata, mmio_be);
                            12'h044: begin
                                rtc_ticnt <= be_merge(rtc_ticnt, mmio_wdata, mmio_be);
                                if (mmio_be[0]) begin
                                    rtc_div_cnt <= 20'(RTC_TICK_DIV - 1);
                                    rtc_tic_cur <= mmio_wdata[6:0];
                                end
                            end
                            12'h050: rtc_alm   <= be_merge(rtc_alm,   mmio_wdata, mmio_be);
                            12'h070: if (rtc_con[0] && mmio_be[0]) bcd_sec  <= mmio_wdata[6:0];
                            12'h074: if (rtc_con[0] && mmio_be[0]) bcd_min  <= mmio_wdata[6:0];
                            12'h078: if (rtc_con[0] && mmio_be[0]) bcd_hour <= mmio_wdata[5:0];
                            12'h07C: if (rtc_con[0] && mmio_be[0]) bcd_date <= mmio_wdata[5:0];
                            12'h080: if (rtc_con[0] && mmio_be[0]) bcd_day  <= mmio_wdata[2:0];
                            12'h084: if (rtc_con[0] && mmio_be[0]) bcd_mon  <= mmio_wdata[4:0];
                            12'h088: if (rtc_con[0] && mmio_be[0]) bcd_year <= mmio_wdata[7:0];
                            default: ;
                        endcase
                    end
                    4'h8: begin
                        if (blk_off == 12'h000) begin
                            adc_con <= (be_merge(adc_con, mmio_wdata, mmio_be) | 32'h0000_8000) & 32'hFFFF_FFFE;
                        end
                    end
                    4'h9: begin
                        case (blk_off[4:2])
                            3'd0: spi_con  <= be_merge(spi_con,  mmio_wdata, mmio_be);
                            3'd2: spi_pin  <= be_merge(spi_pin,  mmio_wdata, mmio_be);
                            3'd3: spi_pre  <= be_merge(spi_pre,  mmio_wdata, mmio_be);
                            3'd4: spi_tdat <= be_merge(spi_tdat, mmio_wdata, mmio_be);
                            default: ;
                        endcase
                    end
                    4'hA: begin
                        if (blk_off == 12'h000) mmc_stub <= be_merge(mmc_stub, mmio_wdata, mmio_be);
                    end
                    default: ;
                endcase
            end else begin
                case (blk_id)
                    4'h0: begin
                        if (blk_off[11:2] <= 10'd12) mmio_rdata <= memctrl_regs[blk_off[5:2]];
                        else mmio_rdata <= 32'h0000_0000;
                    end
                    4'h1: begin
                        mmio_rdata <= (blk_off == 12'h000) ? usbh_stub : 32'h0000_0000;
                    end
                    4'h2, 4'h3: begin
                        case (blk_off[5:2])
                            4'h0: mmio_rdata <= uart_ulcon[uart_ch];
                            4'h1: mmio_rdata <= uart_ucon[uart_ch];
                            4'h2: mmio_rdata <= uart_ufcon[uart_ch];
                            4'h3: mmio_rdata <= uart_umcon[uart_ch];
                            4'h4: mmio_rdata <= 32'h0000_0006; // UTRSTAT: TX buf & shifter empty
                            4'h5: mmio_rdata <= 32'h0000_0000; // UERSTAT
                            4'h6: mmio_rdata <= 32'h0000_0000; // UFSTAT
                            4'h7: mmio_rdata <= 32'h0000_0000; // UMSTAT
                            4'h9: mmio_rdata <= 32'h0000_0000; // URXH
                            4'hA: mmio_rdata <= uart_ubrdiv[uart_ch];
                            default: mmio_rdata <= 32'h0000_0000;
                        endcase
                    end
                    4'h4: begin
                        mmio_rdata <= (blk_off == 12'h000) ? usbd_stub : 32'h0000_0000;
                    end
                    4'h5: begin
                        case (blk_off[3:2])
                            2'd0: mmio_rdata <= wdt_wtcon;
                            2'd1: mmio_rdata <= wdt_wtdat;
                            2'd2: mmio_rdata <= wdt_wtcnt;
                            default: mmio_rdata <= 32'h0000_0000;
                        endcase
                    end
                    4'h6: begin
                        case (blk_off[3:2])
                            2'd0: mmio_rdata <= iic_con;
                            2'd1: mmio_rdata <= iic_stat;
                            2'd2: mmio_rdata <= iic_add;
                            2'd3: mmio_rdata <= iic_ds;
                        endcase
                    end
                    4'h7: begin
                        case (blk_off)
                            12'h040: mmio_rdata <= rtc_con;
                            12'h044: mmio_rdata <= rtc_ticnt;
                            12'h050: mmio_rdata <= rtc_alm;
                            12'h070: mmio_rdata <= {25'd0, bcd_sec};
                            12'h074: mmio_rdata <= {25'd0, bcd_min};
                            12'h078: mmio_rdata <= {26'd0, bcd_hour};
                            12'h07C: mmio_rdata <= {26'd0, bcd_date};
                            12'h080: mmio_rdata <= {29'd0, bcd_day};
                            12'h084: mmio_rdata <= {27'd0, bcd_mon};
                            12'h088: mmio_rdata <= {24'd0, bcd_year};
                            default: mmio_rdata <= 32'h0000_0000;
                        endcase
                    end
                    4'h8: begin
                        case (blk_off)
                            12'h000: mmio_rdata <= {adc_con[31:16], 1'b1, adc_con[14:1], 1'b0}; // ADCCON: ECFLG=1, START=0
                            12'h004: mmio_rdata <= 32'h0000_03FF; // ADCDAT: Full battery
                            default: mmio_rdata <= 32'h0000_0000;
                        endcase
                    end
                    4'h9: begin
                        case (blk_off[4:2])
                            3'd0: mmio_rdata <= spi_con;
                            3'd1: mmio_rdata <= 32'h0000_0001; // SPSTA: REDY=1
                            3'd2: mmio_rdata <= spi_pin;
                            3'd3: mmio_rdata <= spi_pre;
                            3'd4: mmio_rdata <= spi_tdat;
                            3'd5: mmio_rdata <= 32'h0000_00FF; // SPRDAT
                            default: mmio_rdata <= 32'h0000_0000;
                        endcase
                    end
                    4'hA: begin
                        mmio_rdata <= (blk_off == 12'h000) ? mmc_stub : 32'h0000_0000;
                    end
                    default: mmio_rdata <= 32'h0000_0000;
                endcase
            end
            end
        end
    end

endmodule
