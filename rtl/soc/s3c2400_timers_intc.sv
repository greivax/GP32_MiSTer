// s3c2400_timers_intc.sv — S3C2400X Interrupt Controller (0x1440_0000) & PWM Timers 0-4 (0x1510_0000)
`timescale 1ns/1ps

module s3c2400_timers_intc (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pclk,          // Scaled peripheral clock enable for timers

    // INTC MMIO Slave (0x1440_0000 - 0x1440_0017)
    input  logic        intc_sel,
    input  logic        intc_we,
    input  logic [4:0]  intc_addr,
    input  logic [31:0] intc_wdata,
    output logic [31:0] intc_rdata,

    // Timers MMIO Slave (0x1510_0000 - 0x1510_0043)
    input  logic        tmr_sel,
    input  logic        tmr_we,
    input  logic [6:0]  tmr_addr,
    input  logic [31:0] tmr_wdata,
    output logic [31:0] tmr_rdata,

    // External Interrupt Sources (1-cycle rising pulses or level per source)
    input  logic [7:0]  irq_eint,         // Bits 0..7
    input  logic        irq_lcd,          // Bit 16
    input  logic [3:0]  irq_dma,          // Bits 17..20
    input  logic [31:0] irq_misc_mask,    // Optional RTC/UART/WDT sources

    // CPU Interrupt Outputs (active HIGH levels to arm7tdmi_wrap)
    output logic        cpu_irq,
    output logic        cpu_fiq
);

    logic unused_addr_bits;
    assign unused_addr_bits = &{1'b0, intc_addr[1:0], tmr_addr[1:0]};

    // =========================================================================
    // PWM Timers 0-4 (0x1510_0000 - 0x1510_0043)
    // =========================================================================
    logic [31:0] reg_tcfg0;
    logic [31:0] reg_tcfg1;
    logic [31:0] reg_tcon;
    logic [15:0] reg_tcntb [0:4];
    logic [15:0] reg_tcmpb [0:3];
    logic [15:0] tcnt      [0:4];

    logic [7:0]  presc_cnt0;
    logic [7:0]  presc_cnt1;
    logic [3:0]  mux_cnt   [0:4];
    logic [4:0]  irq_timer;

    logic        presc_tick0;
    logic        presc_tick1;
    logic [4:0]  tmr_start;
    logic [4:0]  tmr_man;
    logic [4:0]  tmr_auto;
    logic [4:0]  tmr_man_wr;
    logic [3:0]  mux_limit [0:4];
    logic [4:0]  tmr_p_tick;
    logic [4:0]  tmr_tick;

    integer      t_seq;

    assign presc_tick0 = ce_pclk && (presc_cnt0 == 8'd0);
    assign presc_tick1 = ce_pclk && (presc_cnt1 == 8'd0);

    assign tmr_start = {reg_tcon[20], reg_tcon[16], reg_tcon[12], reg_tcon[8], reg_tcon[0]};
    assign tmr_man   = {reg_tcon[21], reg_tcon[17], reg_tcon[13], reg_tcon[9], reg_tcon[1]};
    assign tmr_auto  = {reg_tcon[22], reg_tcon[19], reg_tcon[15], reg_tcon[11], reg_tcon[3]};

    assign tmr_man_wr = (tmr_sel && tmr_we && (tmr_addr[6:2] == 5'h02))
                      ? {tmr_wdata[21], tmr_wdata[17], tmr_wdata[13], tmr_wdata[9], tmr_wdata[1]}
                      : 5'b00000;

    genvar g_t;
    generate
        for (g_t = 0; g_t < 5; g_t = g_t + 1) begin : gen_tmr_div
            assign tmr_p_tick[g_t] = (g_t < 2) ? presc_tick0 : presc_tick1;

            always_comb begin
                case (reg_tcfg1[g_t*4 +: 4])
                    4'b0000: mux_limit[g_t] = 4'd1;   // /2
                    4'b0001: mux_limit[g_t] = 4'd3;   // /4
                    4'b0010: mux_limit[g_t] = 4'd7;   // /8
                    4'b0011: mux_limit[g_t] = 4'd15;  // /16
                    default: mux_limit[g_t] = 4'd1;   // Fallback /2
                endcase
            end

            assign tmr_tick[g_t] = tmr_p_tick[g_t] && (mux_cnt[g_t] >= mux_limit[g_t]);
        end
    endgenerate

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            reg_tcfg0  <= 32'h0000_0000;
            reg_tcfg1  <= 32'h0000_0000;
            reg_tcon   <= 32'h0000_0000;
            presc_cnt0 <= 8'd0;
            presc_cnt1 <= 8'd0;
            irq_timer  <= 5'b00000;
            tmr_rdata  <= 32'h0000_0000;

            for (t_seq = 0; t_seq < 5; t_seq = t_seq + 1) begin
                reg_tcntb[t_seq] <= 16'd0;
                tcnt[t_seq]      <= 16'd0;
                mux_cnt[t_seq]   <= 4'd0;
            end
            for (t_seq = 0; t_seq < 4; t_seq = t_seq + 1) begin
                reg_tcmpb[t_seq] <= 16'd0;
            end
        end else begin
            // 1-cycle interrupt pulses from timers
            irq_timer <= 5'b00000;

            // Prescaler counters (clocked by ce_pclk)
            if (ce_pclk) begin
                if (presc_cnt0 == 8'd0) begin
                    presc_cnt0 <= reg_tcfg0[7:0];
                end else begin
                    presc_cnt0 <= presc_cnt0 - 8'd1;
                end

                if (presc_cnt1 == 8'd0) begin
                    presc_cnt1 <= reg_tcfg0[15:8];
                end else begin
                    presc_cnt1 <= presc_cnt1 - 8'd1;
                end
            end

            // Per-timer MUX dividers & down-counters
            for (t_seq = 0; t_seq < 5; t_seq = t_seq + 1) begin
                if (tmr_man_wr[t_seq] || tmr_man[t_seq]) begin
                    tcnt[t_seq]    <= reg_tcntb[t_seq];
                    mux_cnt[t_seq] <= 4'd0;
                end else begin
                    if (tmr_p_tick[t_seq]) begin
                        if (mux_cnt[t_seq] >= mux_limit[t_seq]) begin
                            mux_cnt[t_seq] <= 4'd0;
                        end else begin
                            mux_cnt[t_seq] <= mux_cnt[t_seq] + 4'd1;
                        end
                    end

                    if (tmr_start[t_seq] && tmr_tick[t_seq]) begin
                        if (tcnt[t_seq] > 16'd1) begin
                            tcnt[t_seq] <= tcnt[t_seq] - 16'd1;
                        end else if (tcnt[t_seq] == 16'd1) begin
                            irq_timer[t_seq] <= 1'b1;
                            if (tmr_auto[t_seq]) begin
                                tcnt[t_seq] <= reg_tcntb[t_seq];
                            end else begin
                                tcnt[t_seq] <= 16'd0;
                            end
                        end
                    end
                end
            end

            // Timers MMIO Register Read / Write
            if (tmr_sel) begin
                if (tmr_we) begin
                    case (tmr_addr[6:2])
                        5'h00: reg_tcfg0    <= tmr_wdata;
                        5'h01: reg_tcfg1    <= tmr_wdata;
                        5'h02: reg_tcon     <= tmr_wdata;
                        5'h03: reg_tcntb[0] <= tmr_wdata[15:0];
                        5'h04: reg_tcmpb[0] <= tmr_wdata[15:0];
                        5'h06: reg_tcntb[1] <= tmr_wdata[15:0];
                        5'h07: reg_tcmpb[1] <= tmr_wdata[15:0];
                        5'h09: reg_tcntb[2] <= tmr_wdata[15:0];
                        5'h0A: reg_tcmpb[2] <= tmr_wdata[15:0];
                        5'h0C: reg_tcntb[3] <= tmr_wdata[15:0];
                        5'h0D: reg_tcmpb[3] <= tmr_wdata[15:0];
                        5'h0F: reg_tcntb[4] <= tmr_wdata[15:0];
                        default: ;
                    endcase
                end else begin
                    case (tmr_addr[6:2])
                        5'h00: tmr_rdata <= reg_tcfg0;
                        5'h01: tmr_rdata <= reg_tcfg1;
                        5'h02: tmr_rdata <= reg_tcon;
                        5'h03: tmr_rdata <= {16'd0, reg_tcntb[0]};
                        5'h04: tmr_rdata <= {16'd0, reg_tcmpb[0]};
                        5'h05: tmr_rdata <= {16'd0, tcnt[0]};
                        5'h06: tmr_rdata <= {16'd0, reg_tcntb[1]};
                        5'h07: tmr_rdata <= {16'd0, reg_tcmpb[1]};
                        5'h08: tmr_rdata <= {16'd0, tcnt[1]};
                        5'h09: tmr_rdata <= {16'd0, reg_tcntb[2]};
                        5'h0A: tmr_rdata <= {16'd0, reg_tcmpb[2]};
                        5'h0B: tmr_rdata <= {16'd0, tcnt[2]};
                        5'h0C: tmr_rdata <= {16'd0, reg_tcntb[3]};
                        5'h0D: tmr_rdata <= {16'd0, reg_tcmpb[3]};
                        5'h0E: tmr_rdata <= {16'd0, tcnt[3]};
                        5'h0F: tmr_rdata <= {16'd0, reg_tcntb[4]};
                        5'h10: tmr_rdata <= {16'd0, tcnt[4]};
                        default: tmr_rdata <= 32'h0000_0000;
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // Interrupt Controller (0x1440_0000 - 0x1440_0017)
    // =========================================================================
    logic [31:0] reg_srcpnd;
    logic [31:0] reg_intmod;
    logic [31:0] reg_intmsk;
    logic [31:0] reg_priority;
    logic [31:0] reg_intpnd;
    logic [4:0]  reg_intoffset;

    logic [31:0] hw_irq_set;
    logic [31:0] sw_srcpnd_clr;
    logic [31:0] sw_intpnd_clr;
    logic [31:0] next_srcpnd;
    logic [31:0] next_intmod;
    logic [31:0] next_intmsk;
    logic [31:0] intpnd_after_clr;
    logic [31:0] pending_irq;
    logic [31:0] first_pending_onehot;
    logic [4:0]  first_pending_idx;
    integer      bit_i;

    assign sw_srcpnd_clr = (intc_sel && intc_we && (intc_addr[4:2] == 3'd0)) ? intc_wdata : 32'd0;
    assign sw_intpnd_clr = (intc_sel && intc_we && (intc_addr[4:2] == 3'd4)) ? intc_wdata : 32'd0;
    assign next_intmod   = (intc_sel && intc_we && (intc_addr[4:2] == 3'd1)) ? intc_wdata : reg_intmod;
    assign next_intmsk   = (intc_sel && intc_we && (intc_addr[4:2] == 3'd2)) ? intc_wdata : reg_intmsk;

    assign cpu_irq = (reg_intpnd != 32'd0);
    assign cpu_fiq = ((reg_srcpnd & ~reg_intmsk & reg_intmod) != 32'd0);

    always_comb begin
        hw_irq_set = irq_misc_mask
                   | {24'd0, irq_eint}
                   | {17'd0, irq_timer, 10'd0}
                   | {15'd0, irq_lcd, 16'd0}
                   | {11'd0, irq_dma, 17'd0};

        // Hardware set takes priority over simultaneous SW clear so no pulse is lost
        next_srcpnd      = (reg_srcpnd & ~sw_srcpnd_clr) | hw_irq_set;
        intpnd_after_clr = reg_intpnd & ~sw_intpnd_clr;

        pending_irq = next_srcpnd & ~next_intmsk & ~next_intmod;

        // Priority encoder: lowest bit index (0..31) wins
        first_pending_onehot = 32'd0;
        first_pending_idx    = 5'd0;
        for (bit_i = 31; bit_i >= 0; bit_i = bit_i - 1) begin
            if (pending_irq[bit_i]) begin
                first_pending_onehot = (32'd1 << bit_i);
                first_pending_idx    = bit_i[4:0];
            end
        end
    end

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            reg_srcpnd    <= 32'h0000_0000;
            reg_intmod    <= 32'h0000_0000;
            reg_intmsk    <= 32'hFFFF_FFFF;
            reg_priority  <= 32'h0000_007F;
            reg_intpnd    <= 32'h0000_0000;
            reg_intoffset <= 5'd0;
            intc_rdata    <= 32'h0000_0000;
        end else begin
            reg_srcpnd <= next_srcpnd;
            reg_intmod <= next_intmod;
            reg_intmsk <= next_intmsk;

            if (intc_sel && intc_we && (intc_addr[4:2] == 3'd3)) begin
                reg_priority <= intc_wdata;
            end

            if (intpnd_after_clr == 32'd0) begin
                reg_intpnd    <= first_pending_onehot;
                reg_intoffset <= first_pending_idx;
            end else begin
                reg_intpnd <= intpnd_after_clr;
            end

            if (intc_sel && !intc_we) begin
                case (intc_addr[4:2])
                    3'd0:    intc_rdata <= reg_srcpnd;
                    3'd1:    intc_rdata <= reg_intmod;
                    3'd2:    intc_rdata <= reg_intmsk;
                    3'd3:    intc_rdata <= reg_priority;
                    3'd4:    intc_rdata <= reg_intpnd;
                    3'd5:    intc_rdata <= {27'd0, reg_intoffset};
                    default: intc_rdata <= 32'h0000_0000;
                endcase
            end
        end
    end

endmodule
