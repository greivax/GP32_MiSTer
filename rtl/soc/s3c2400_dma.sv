// s3c2400_dma.sv — S3C2400X 4-Channel DMA Controller (0x1460_0000 - 0x1460_007F)
`timescale 1ns/1ps

module s3c2400_dma (
    input  logic        clk_sys,
    input  logic        rst_sys,
    input  logic        ce_hclk,

    // MMIO Slave (0x1460_0000 - 0x1460_007F)
    input  logic        mmio_sel,
    input  logic        mmio_we,
    input  logic [6:0]  mmio_addr,
    input  logic [3:0]  mmio_be,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Hardware Peripheral DMA Requests
    input  logic        dreq_iis_tx,      // DMA2 HWSRCSEL 000 (IIS TX FIFO)
    input  logic        dreq_iis_rx,      // DMA1/2 optional stub
    input  logic [3:0]  dreq_ext,         // Reserved external/UART/SPI stubs

    // Bus Master Port (to s3c2400_bus Priority 2)
    output logic        bus_req,
    output logic        bus_we,
    output logic [1:0]  bus_size,         // 00=8b, 01=16b, 10=32b
    output logic [31:0] bus_addr,
    output logic [31:0] bus_wdata,
    input  logic [31:0] bus_rdata,
    input  logic        bus_ready,

    // Interrupt Pulses (1-cycle pulses -> INTC bits 17..20)
    output logic [3:0]  irq_dma
);

    logic unused_inputs;
    assign unused_inputs = &{1'b0, ce_hclk, mmio_addr[1:0]};

    // -------------------------------------------------------------------------
    // Per-Channel Registers & Internal State (DMA0 - DMA3)
    // -------------------------------------------------------------------------
    logic [30:0] reg_disrc [0:3];
    logic [30:0] reg_didst [0:3];
    logic [31:0] reg_dcon  [0:3];

    logic [19:0] curr_tc   [0:3];
    logic [28:0] curr_src  [0:3];
    logic [28:0] curr_dst  [0:3];
    logic [3:0]  on_off;
    logic [3:0]  sw_pending;

    typedef enum logic [1:0] {
        DMA_IDLE  = 2'd0,
        DMA_READ  = 2'd1,
        DMA_WRITE = 2'd2
    } dma_state_t;

    dma_state_t  state;
    logic [1:0]  active_ch;
    logic [1:0]  burst_rem;
    logic [1:0]  rr_ptr;

    // Decode MMIO channel and word offset
    logic [1:0]  mmio_ch;
    logic [2:0]  mmio_off;
    assign mmio_ch  = mmio_addr[6:5];
    assign mmio_off = mmio_addr[4:2];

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

    // Combinational request matching, arbitration, MMIO readback, and next-unit math
    logic [3:0]  hw_req;
    logic [3:0]  ch_ready;
    logic        any_ch_ready;
    logic [1:0]  win_ch;
    logic [1:0]  rr_cand;

    logic [1:0]  act_dsz;
    logic [28:0] step_bytes;
    logic [28:0] next_src;
    logic [28:0] next_dst;
    logic [19:0] next_tc;

    logic [31:0] rdata_mux;
    logic [1:0]  rd_stat;
    integer      i;

    always_comb begin
        // Hardware DREQ routing
        hw_req = 4'b0000;
        hw_req[0] = dreq_ext[0];
        hw_req[1] = (reg_dcon[1][25:24] == 2'b10) ? dreq_iis_rx : dreq_ext[1];
        case (reg_dcon[2][25:24])
            2'b00:   hw_req[2] = dreq_iis_tx;
            2'b01:   hw_req[2] = dreq_iis_rx;
            default: hw_req[2] = dreq_ext[2];
        endcase
        hw_req[3] = dreq_ext[3];

        // Channel ready status
        for (i = 0; i < 4; i = i + 1) begin
            ch_ready[i] = on_off[i]
                        && (curr_tc[i] != 20'd0)
                        && (reg_dcon[i][23] ? hw_req[i] : sw_pending[i]);
        end

        // Arbitration: prioritize DMA2 (IIS audio), then round-robin across 0..3
        any_ch_ready = |ch_ready;
        win_ch       = 2'd0;
        rr_cand      = 2'd0;
        if (ch_ready[2]) begin
            win_ch = 2'd2;
        end else begin
            for (i = 3; i >= 0; i = i - 1) begin
                rr_cand = rr_ptr + i[1:0];
                if (ch_ready[rr_cand]) begin
                    win_ch = rr_cand;
                end
            end
        end

        // Active channel address/TC update math
        act_dsz = reg_dcon[active_ch][21:20];
        case (act_dsz)
            2'b00:   step_bytes = 29'd1;
            2'b01:   step_bytes = 29'd2;
            default: step_bytes = 29'd4;
        endcase
        next_src = reg_disrc[active_ch][29] ? curr_src[active_ch] : (curr_src[active_ch] + step_bytes);
        next_dst = reg_didst[active_ch][29] ? curr_dst[active_ch] : (curr_dst[active_ch] + step_bytes);
        next_tc  = curr_tc[active_ch] - 20'd1;

        // MMIO Readback mux
        rd_stat   = ((state != DMA_IDLE) && (active_ch == mmio_ch)) ? 2'b01 : 2'b00;
        rdata_mux = 32'h0000_0000;
        case (mmio_off)
            3'd0: rdata_mux = {1'b0, reg_disrc[mmio_ch]};
            3'd1: rdata_mux = {1'b0, reg_didst[mmio_ch]};
            3'd2: rdata_mux = reg_dcon[mmio_ch];
            3'd3: rdata_mux = {10'd0, rd_stat, curr_tc[mmio_ch]};
            3'd4: rdata_mux = {3'b000, curr_src[mmio_ch]};
            3'd5: rdata_mux = {3'b000, curr_dst[mmio_ch]};
            3'd6: rdata_mux = {30'd0, on_off[mmio_ch], 1'b0};
            default: rdata_mux = 32'h0000_0000;
        endcase
    end

    integer k;

    always_ff @(posedge clk_sys) begin
        if (rst_sys) begin
            for (k = 0; k < 4; k = k + 1) begin
                reg_disrc[k] <= 31'd0;
                reg_didst[k] <= 31'd0;
                reg_dcon[k]  <= 32'd0;
                curr_tc[k]   <= 20'd0;
                curr_src[k]  <= 29'd0;
                curr_dst[k]  <= 29'd0;
            end
            on_off     <= 4'b0000;
            sw_pending <= 4'b0000;
            state      <= DMA_IDLE;
            active_ch  <= 2'd0;
            burst_rem  <= 2'd0;
            rr_ptr     <= 2'd0;

            bus_req    <= 1'b0;
            bus_we     <= 1'b0;
            bus_size   <= 2'b10;
            bus_addr   <= 32'd0;
            bus_wdata  <= 32'd0;
            irq_dma    <= 4'b0000;
            mmio_rdata <= 32'd0;
        end else begin
            // 1-cycle interrupt pulses
            irq_dma <= 4'b0000;

            // -----------------------------------------------------------------
            // DMA Transfer Engine
            // -----------------------------------------------------------------
            case (state)
                DMA_IDLE: begin
                    bus_req <= 1'b0;
                    bus_we  <= 1'b0;
                    if (any_ch_ready) begin
                        active_ch <= win_ch;
                        burst_rem <= reg_dcon[win_ch][27] ? 2'd3 : 2'd0;
                        rr_ptr    <= win_ch + 2'd1;

                        bus_req   <= 1'b1;
                        bus_we    <= 1'b0;
                        bus_size  <= reg_dcon[win_ch][21:20];
                        bus_addr  <= {3'b000, curr_src[win_ch]};
                        state     <= DMA_READ;
                    end
                end

                DMA_READ: begin
                    if (bus_ready) begin
                        bus_req   <= 1'b1;
                        bus_we    <= 1'b1;
                        bus_size  <= act_dsz;
                        bus_addr  <= {3'b000, curr_dst[active_ch]};
                        bus_wdata <= bus_rdata;
                        state     <= DMA_WRITE;
                    end
                end

                DMA_WRITE: begin
                    if (bus_ready) begin
                        curr_src[active_ch] <= next_src;
                        curr_dst[active_ch] <= next_dst;
                        curr_tc[active_ch]  <= next_tc;

                        if (next_tc == 20'd0) begin
                            if (reg_dcon[active_ch][28]) begin
                                irq_dma[active_ch] <= 1'b1;
                            end
                            if (reg_dcon[active_ch][22] == 1'b0) begin
                                // Auto-reload: reload counters & wait for next DREQ/SW_TRIG
                                curr_tc[active_ch]    <= reg_dcon[active_ch][19:0];
                                curr_src[active_ch]   <= reg_disrc[active_ch][28:0];
                                curr_dst[active_ch]   <= reg_didst[active_ch][28:0];
                                sw_pending[active_ch] <= 1'b0;
                            end else begin
                                // One-shot: clear ON_OFF
                                on_off[active_ch]     <= 1'b0;
                                sw_pending[active_ch] <= 1'b0;
                            end
                            bus_req <= 1'b0;
                            bus_we  <= 1'b0;
                            state   <= DMA_IDLE;
                        end else if (!on_off[active_ch]) begin
                            // Aborted cleanly via DMASKTRIG.STOP
                            bus_req <= 1'b0;
                            bus_we  <= 1'b0;
                            state   <= DMA_IDLE;
                        end else if (reg_dcon[active_ch][26] || (burst_rem != 2'd0)) begin
                            // Whole service (SERVMODE=1) or 4-unit burst (TSZ=1) continuation
                            if (!reg_dcon[active_ch][26]) begin
                                burst_rem <= burst_rem - 2'd1;
                            end
                            bus_req  <= 1'b1;
                            bus_we   <= 1'b0;
                            bus_size <= act_dsz;
                            bus_addr <= {3'b000, next_src};
                            state    <= DMA_READ;
                        end else begin
                            // Single service unit/burst complete; return to arbitration
                            bus_req <= 1'b0;
                            bus_we  <= 1'b0;
                            state   <= DMA_IDLE;
                        end
                    end
                end

                default: begin
                    bus_req <= 1'b0;
                    bus_we  <= 1'b0;
                    state   <= DMA_IDLE;
                end
            endcase

            // -----------------------------------------------------------------
            // MMIO Register Read / Write (takes priority on register reload/stop)
            // -----------------------------------------------------------------
            if (mmio_sel) begin
                if (mmio_we) begin
                    case (mmio_off)
                        3'd0: begin
                            if (mmio_be[0]) reg_disrc[mmio_ch][7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_disrc[mmio_ch][15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_disrc[mmio_ch][23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_disrc[mmio_ch][30:24] <= mmio_wdata[30:24];
                        end
                        3'd1: begin
                            if (mmio_be[0]) reg_didst[mmio_ch][7:0]   <= mmio_wdata[7:0];
                            if (mmio_be[1]) reg_didst[mmio_ch][15:8]  <= mmio_wdata[15:8];
                            if (mmio_be[2]) reg_didst[mmio_ch][23:16] <= mmio_wdata[23:16];
                            if (mmio_be[3]) reg_didst[mmio_ch][30:24] <= mmio_wdata[30:24];
                        end
                        3'd2: begin
                            reg_dcon[mmio_ch] <= apply_be(reg_dcon[mmio_ch], mmio_wdata, mmio_be);
                        end
                        3'd6: begin
                            if (mmio_be[0]) begin
                                if (mmio_wdata[2]) begin
                                    // STOP: clear ON_OFF and abort pending SW request
                                    on_off[mmio_ch]     <= 1'b0;
                                    sw_pending[mmio_ch] <= 1'b0;
                                end else begin
                                    on_off[mmio_ch] <= mmio_wdata[1];
                                    if (!on_off[mmio_ch] && mmio_wdata[1]) begin
                                        // ON_OFF 0 -> 1: reload & arm SW trigger if SWHW_SEL == 0
                                        curr_tc[mmio_ch]  <= reg_dcon[mmio_ch][19:0];
                                        curr_src[mmio_ch] <= reg_disrc[mmio_ch][28:0];
                                        curr_dst[mmio_ch] <= reg_didst[mmio_ch][28:0];
                                        if (!reg_dcon[mmio_ch][23]) begin
                                            sw_pending[mmio_ch] <= 1'b1;
                                        end
                                    end else if (on_off[mmio_ch] && mmio_wdata[1] && mmio_wdata[0]
                                                 && !reg_dcon[mmio_ch][23] && !sw_pending[mmio_ch]) begin
                                        // SW_TRIG written while ON_OFF==1, SWHW_SEL==0 and idle
                                        curr_tc[mmio_ch]    <= reg_dcon[mmio_ch][19:0];
                                        curr_src[mmio_ch]   <= reg_disrc[mmio_ch][28:0];
                                        curr_dst[mmio_ch]   <= reg_didst[mmio_ch][28:0];
                                        sw_pending[mmio_ch] <= 1'b1;
                                    end
                                end
                            end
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
