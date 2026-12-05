// s3c2400_iis.sv — S3C2400X IIS / I2S Stereo Audio Controller (0x1550_8000 / 0x1550_0000)
`timescale 1ns/1ps

module s3c2400_iis (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_pclk,          // Scaled PCLK enable for IISPSR prescaler

    // MMIO Slave (0x1550_0000 - 0x1550_0013)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [4:0]  mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // UDA1330ATS L3 Control Inputs (from s3c2400_gpio)
    input  logic        dac_mute,         // Reset 0 (unmuted)
    input  logic [5:0]  dac_vol,          // Reset 0 (0 dB attenuation)

    // DMA Request (to s3c2400_dma DMA2)
    output logic        dreq_tx,

    // Stereo Audio Output (16-bit signed PCM)
    output logic [15:0] audio_l,
    output logic [15:0] audio_r
);

    logic unused_addr_lo;
    assign unused_addr_lo = &{1'b0, mmio_addr[1:0]};

    // -------------------------------------------------------------------------
    // Registers
    // -------------------------------------------------------------------------
    logic [8:0]  reg_iiscon;  // [0]=IISEN, [1]=PSREN, [5]=TXDMAEN, [7]=TXFIFORDY(RO)
    logic [8:0]  reg_iismod;  // [2]=CODECLK (0=256fs,1=384fs), [3]=BLC (0=8b,1=16b)
    logic [9:0]  reg_iispsr;  // [9:5]=PSR_A, [4:0]=PSR_B
    logic [15:0] reg_iisfcon; // [15:12] RW, [11:6]=TX FIFO count (RO)

    // -------------------------------------------------------------------------
    // 32x16-bit Synchronous TX FIFO
    // -------------------------------------------------------------------------
    logic [15:0] tx_fifo [0:31];
    logic [4:0]  wr_ptr;
    logic [4:0]  rd_ptr;
    logic [5:0]  tx_count;

    // Sample-rate divider state
    logic [4:0]  psr_cnt;
    logic [8:0]  fs_cnt;

    logic        iis_en;
    logic        psr_en;
    logic        tx_dma_en;
    logic        codeclk;
    logic        blc_16b;
    logic [4:0]  psr_a;

    logic        mclk_tick;
    logic        sample_tick;

    // Unattenuated signed 16-bit PCM latches
    logic signed [15:0] pcm_l;
    logic signed [15:0] pcm_r;

    assign iis_en    = reg_iiscon[0];
    assign psr_en    = reg_iiscon[1];
    assign tx_dma_en = reg_iiscon[5];
    assign codeclk   = reg_iismod[2];
    assign blc_16b   = reg_iismod[3];
    assign psr_a     = reg_iispsr[9:5];

    // Assert TX DMA request when enabled and FIFO has < 16 entries (half-empty)
    assign dreq_tx = iis_en && tx_dma_en && (tx_count < 6'd16);

    // Sample rate tick generation (clocked by ce_pclk)
    logic [4:0] psr_limit;
    logic [8:0] fs_limit;
    assign psr_limit   = psr_en ? psr_a : 5'd0;
    assign fs_limit    = codeclk ? 9'd383 : 9'd255;
    assign mclk_tick   = iis_en && ce_pclk && (psr_cnt >= psr_limit);
    assign sample_tick = mclk_tick && (fs_cnt >= fs_limit);

    // FIFO write & readback decode
    logic        fifo_wr_hit;
    logic [1:0]  push_req_cnt;
    logic [15:0] push_val0;
    logic [15:0] push_val1;
    logic [5:0]  push_avail;
    logic [5:0]  actual_push;
    logic        do_pop;
    logic [5:0]  pop_cnt;

    logic [15:0] raw_l;
    logic [15:0] raw_r;
    logic signed [16:0] vol_gain_q15;
    logic signed [32:0] mul_l;
    logic signed [32:0] mul_r;
    logic               unused_mul_bits;
    assign unused_mul_bits = &{1'b0, mul_l[32:31], mul_l[14:0], mul_r[32:31], mul_r[14:0]};
    logic signed [15:0] atten_l;
    logic signed [15:0] atten_r;

    logic [31:0] rdata_mux;
    logic [8:0]  iiscon_rd;
    logic [15:0] iisfcon_rd;
    logic [5:0]  tx_count_clamped;

    always_comb begin
        fifo_wr_hit  = mmio_sel && mmio_we && (mmio_addr[4:2] == 3'd4);
        push_req_cnt = 2'd0;
        push_val0    = 16'd0;
        push_val1    = 16'd0;

        if (fifo_wr_hit) begin
            case (mmio_be)
                4'b1111: begin
                    push_req_cnt = 2'd2;
                    push_val0    = mmio_wdata[15:0];
                    push_val1    = mmio_wdata[31:16];
                end
                4'b0011: begin
                    push_req_cnt = 2'd1;
                    push_val0    = mmio_wdata[15:0];
                end
                4'b1100: begin
                    push_req_cnt = 2'd1;
                    push_val0    = mmio_wdata[31:16];
                end
                4'b0001: begin
                    push_req_cnt = 2'd1;
                    push_val0    = {8'h00, mmio_wdata[7:0]};
                end
                4'b0010: begin
                    push_req_cnt = 2'd1;
                    push_val0    = {8'h00, mmio_wdata[15:8]};
                end
                4'b0100: begin
                    push_req_cnt = 2'd1;
                    push_val0    = {8'h00, mmio_wdata[23:16]};
                end
                4'b1000: begin
                    push_req_cnt = 2'd1;
                    push_val0    = {8'h00, mmio_wdata[31:24]};
                end
                default: begin
                    push_req_cnt = 2'd0;
                end
            endcase
        end

        push_avail = (tx_count <= 6'd32) ? (6'd32 - tx_count) : 6'd0;
        if (push_req_cnt == 2'd2) begin
            if (push_avail >= 6'd2)      actual_push = 6'd2;
            else if (push_avail == 6'd1) actual_push = 6'd1;
            else                         actual_push = 6'd0;
        end else if (push_req_cnt == 2'd1) begin
            actual_push = (push_avail >= 6'd1) ? 6'd1 : 6'd0;
        end else begin
            actual_push = 6'd0;
        end

        do_pop  = sample_tick && (tx_count >= 6'd2);
        pop_cnt = do_pop ? 6'd2 : 6'd0;

        raw_l = tx_fifo[rd_ptr];
        raw_r = tx_fifo[rd_ptr + 5'd1];

        // UDA1330ATS true 1 dB logarithmic attenuation LUT (Q15: round(32768 * 10^(-dB/20)))
        // 0 dB = bypass (exact pcm_l/r); 1..60 dB = 1 dB steps; >= 61 or dac_mute = 0 (muted)
        vol_gain_q15 = 17'sd0;
        case (dac_vol)
            6'd0:  vol_gain_q15 = 17'sd32768; 6'd1:  vol_gain_q15 = 17'sd29205;
            6'd2:  vol_gain_q15 = 17'sd26029; 6'd3:  vol_gain_q15 = 17'sd23198;
            6'd4:  vol_gain_q15 = 17'sd20675; 6'd5:  vol_gain_q15 = 17'sd18427;
            6'd6:  vol_gain_q15 = 17'sd16423; 6'd7:  vol_gain_q15 = 17'sd14637;
            6'd8:  vol_gain_q15 = 17'sd13045; 6'd9:  vol_gain_q15 = 17'sd11627;
            6'd10: vol_gain_q15 = 17'sd10362; 6'd11: vol_gain_q15 = 17'sd9235;
            6'd12: vol_gain_q15 = 17'sd8231;  6'd13: vol_gain_q15 = 17'sd7336;
            6'd14: vol_gain_q15 = 17'sd6538;  6'd15: vol_gain_q15 = 17'sd5827;
            6'd16: vol_gain_q15 = 17'sd5193;  6'd17: vol_gain_q15 = 17'sd4629;
            6'd18: vol_gain_q15 = 17'sd4125;  6'd19: vol_gain_q15 = 17'sd3677;
            6'd20: vol_gain_q15 = 17'sd3277;  6'd21: vol_gain_q15 = 17'sd2920;
            6'd22: vol_gain_q15 = 17'sd2603;  6'd23: vol_gain_q15 = 17'sd2320;
            6'd24: vol_gain_q15 = 17'sd2068;  6'd25: vol_gain_q15 = 17'sd1843;
            6'd26: vol_gain_q15 = 17'sd1642;  6'd27: vol_gain_q15 = 17'sd1464;
            6'd28: vol_gain_q15 = 17'sd1305;  6'd29: vol_gain_q15 = 17'sd1163;
            6'd30: vol_gain_q15 = 17'sd1036;  6'd31: vol_gain_q15 = 17'sd924;
            6'd32: vol_gain_q15 = 17'sd823;   6'd33: vol_gain_q15 = 17'sd734;
            6'd34: vol_gain_q15 = 17'sd654;   6'd35: vol_gain_q15 = 17'sd583;
            6'd36: vol_gain_q15 = 17'sd519;   6'd37: vol_gain_q15 = 17'sd463;
            6'd38: vol_gain_q15 = 17'sd413;   6'd39: vol_gain_q15 = 17'sd368;
            6'd40: vol_gain_q15 = 17'sd328;   6'd41: vol_gain_q15 = 17'sd292;
            6'd42: vol_gain_q15 = 17'sd260;   6'd43: vol_gain_q15 = 17'sd232;
            6'd44: vol_gain_q15 = 17'sd207;   6'd45: vol_gain_q15 = 17'sd184;
            6'd46: vol_gain_q15 = 17'sd164;   6'd47: vol_gain_q15 = 17'sd146;
            6'd48: vol_gain_q15 = 17'sd130;   6'd49: vol_gain_q15 = 17'sd116;
            6'd50: vol_gain_q15 = 17'sd104;   6'd51: vol_gain_q15 = 17'sd92;
            6'd52: vol_gain_q15 = 17'sd82;    6'd53: vol_gain_q15 = 17'sd73;
            6'd54: vol_gain_q15 = 17'sd65;    6'd55: vol_gain_q15 = 17'sd58;
            6'd56: vol_gain_q15 = 17'sd52;    6'd57: vol_gain_q15 = 17'sd46;
            6'd58: vol_gain_q15 = 17'sd41;    6'd59: vol_gain_q15 = 17'sd37;
            6'd60: vol_gain_q15 = 17'sd33;
            default: vol_gain_q15 = 17'sd0;
        endcase

        mul_l = pcm_l * vol_gain_q15;
        mul_r = pcm_r * vol_gain_q15;

        if (dac_mute || (dac_vol >= 6'd61)) begin
            atten_l = 16'sd0;
            atten_r = 16'sd0;
        end else if (dac_vol == 6'd0) begin
            atten_l = pcm_l;
            atten_r = pcm_r;
        end else begin
            atten_l = mul_l[30:15];
            atten_r = mul_r[30:15];
        end

        // Readback views
        tx_count_clamped = (tx_count > 6'd32) ? 6'd32 : tx_count;

        iiscon_rd    = reg_iiscon;
        iiscon_rd[6] = 1'b0;
        iiscon_rd[7] = (tx_count >= 6'd32); // 1 = TX FIFO Full (wait), 0 = Ready

        iisfcon_rd       = reg_iisfcon;
        iisfcon_rd[11:6] = tx_count_clamped;
        iisfcon_rd[5:0]  = 6'd0;

        rdata_mux = 32'h0000_0000;
        case (mmio_addr[4:2])
            3'd0: rdata_mux = {23'd0, iiscon_rd};
            3'd1: rdata_mux = {23'd0, reg_iismod};
            3'd2: rdata_mux = {22'd0, reg_iispsr};
            3'd3: rdata_mux = {16'd0, iisfcon_rd};
            default: rdata_mux = 32'h0000_0000;
        endcase
    end

    integer f_idx;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            reg_iiscon  <= 9'd0;
            reg_iismod  <= 9'd0;
            reg_iispsr  <= 10'd0;
            reg_iisfcon <= 16'd0;

            for (f_idx = 0; f_idx < 32; f_idx = f_idx + 1) begin
                tx_fifo[f_idx] <= 16'd0;
            end
            wr_ptr      <= 5'd0;
            rd_ptr      <= 5'd0;
            tx_count    <= 6'd0;

            psr_cnt     <= 5'd0;
            fs_cnt      <= 9'd0;
            pcm_l       <= 16'sd0;
            pcm_r       <= 16'sd0;
            audio_l     <= 16'd0;
            audio_r     <= 16'd0;
            mmio_rdata  <= 32'd0;
        end else begin
            // Sample-rate dividers
            if (!iis_en) begin
                psr_cnt <= 5'd0;
                fs_cnt  <= 9'd0;
            end else if (ce_pclk) begin
                if (mclk_tick) begin
                    psr_cnt <= 5'd0;
                    if (sample_tick) begin
                        fs_cnt <= 9'd0;
                    end else begin
                        fs_cnt <= fs_cnt + 9'd1;
                    end
                end else begin
                    psr_cnt <= psr_cnt + 5'd1;
                end
            end

            // FIFO push
            if (actual_push == 6'd2) begin
                tx_fifo[wr_ptr]        <= push_val0;
                tx_fifo[wr_ptr + 5'd1] <= push_val1;
                wr_ptr                 <= wr_ptr + 5'd2;
            end else if (actual_push == 6'd1) begin
                tx_fifo[wr_ptr] <= push_val0;
                wr_ptr          <= wr_ptr + 5'd1;
            end

            // FIFO pop on sample_tick
            if (do_pop) begin
                rd_ptr <= rd_ptr + 5'd2;
                if (blc_16b) begin
                    pcm_l <= $signed(raw_l);
                    pcm_r <= $signed(raw_r);
                end else begin
                    pcm_l <= $signed({raw_l[7:0], 8'h00});
                    pcm_r <= $signed({raw_r[7:0], 8'h00});
                end
            end

            tx_count <= tx_count + actual_push - pop_cnt;

            // Registered attenuated stereo audio output
            audio_l <= atten_l;
            audio_r <= atten_r;

            // MMIO Register Read / Write
            if (mmio_sel) begin
                if (mmio_we) begin
                    case (mmio_addr[4:2])
                        3'd0: begin
                            if (mmio_be[0]) reg_iiscon[7:0] <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_iiscon[8]   <= mmio_wdata[8];
                        end
                        3'd1: begin
                            if (mmio_be[0]) reg_iismod[7:0] <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_iismod[8]   <= mmio_wdata[8];
                        end
                        3'd2: begin
                            if (mmio_be[0]) reg_iispsr[7:0] <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_iispsr[9:8] <= mmio_wdata[9:8];
                        end
                        3'd3: begin
                            if (mmio_be[1]) reg_iisfcon[15:12] <= mmio_wdata[15:12];
                        end
                        default: ;
                    endcase
                end else begin
                    mmio_rdata <= rdata_mux;
                end
            end
        end
    end

endmodule
