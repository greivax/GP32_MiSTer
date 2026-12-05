// arm7tdmi_wrap.sv — SystemVerilog Wrapper for Patched GBA_MiSTer ARM7TDMI VHDL Core
// Adapts gba_cpu's 1-cycle gb_bus_ena pulse protocol to s3c2400_bus's held cpu_req/cpu_ready handshake,
// exposes synchronous CP15 sideband ports, FIQ/IRQ inputs, and reset vector override.
`timescale 1ns/1ps

module arm7tdmi_wrap (
    input  logic        clk_sys,
    input  logic        rst_cpu,          // Active-high CPU reset

    input  logic        ce_cpu,           // Synchronous CPU clock enable (from gp32_clkgen)
    input  logic        boot_vec_override,// 1 = start PC at boot_vec_addr on reset release
    input  logic [31:0] boot_vec_addr,    // e.g. 32'h0C00_0000 for Quick-Boot .gxb

    // Interrupt Inputs (Active HIGH levels from s3c2400_timers_intc)
    input  logic        cpu_irq,
    input  logic        cpu_fiq,

    // Master 3 Bus Interface (to s3c2400_bus)
    output logic        cpu_req,
    output logic        cpu_we,
    output logic [1:0]  cpu_size,         // 00=8b, 01=16b, 10=32b
    output logic [31:0] cpu_addr,
    output logic [31:0] cpu_wdata,
    input  logic [31:0] cpu_rdata,
    input  logic        cpu_ready,

    // Synchronous CP15 Coprocessor Sideband (to cp15_stub)
    output logic        cp15_req,
    output logic        cp15_wr,
    output logic [3:0]  cp15_crn,
    output logic [3:0]  cp15_crm,
    output logic [2:0]  cp15_op1,
    output logic [2:0]  cp15_op2,
    output logic [31:0] cp15_wdata,
    input  logic [31:0] cp15_rdata,

    // Debug / Status
    output logic        cpu_done,
    output logic [31:0] debug_cpu_pc,
    output logic [31:0] debug_cpu_mixed,
    output logic [31:0] debug_cpu_opcode
);

    // Raw gba_cpu VHDL bus signals
    logic [31:0] gb_bus_Adr;
    logic        gb_bus_rnw;
    logic        gb_bus_ena;
    logic [1:0]  gb_bus_acc;
    logic [31:0] gb_bus_dout;
    logic [31:0] gb_bus_din;
    logic        gb_bus_done;
    logic        unused_bus_idle;
    logic        unused_pc_in_bios;

    // 1-entry request holder converting 1-cycle gb_bus_ena pulse to held cpu_req
    logic        req_active;
    logic        lat_we;
    logic [1:0]  lat_size;
    logic [31:0] lat_addr;
    logic [31:0] lat_wdata;

    always_ff @(posedge clk_sys) begin
        if (rst_cpu) begin
            req_active <= 1'b0;
            lat_we     <= 1'b0;
            lat_size   <= 2'b10;
            lat_addr   <= 32'd0;
            lat_wdata  <= 32'd0;
        end else begin
            if (!req_active) begin
                if (gb_bus_ena && !cpu_ready) begin
                    req_active <= 1'b1;
                    lat_we     <= ~gb_bus_rnw;
                    lat_size   <= gb_bus_acc;
                    lat_addr   <= gb_bus_Adr;
                    lat_wdata  <= gb_bus_dout;
                end
            end else begin
                if (cpu_ready) begin
                    req_active <= 1'b0;
                end
            end
        end
    end

    // Drive s3c2400_bus signals with zero extra cycle latency
    logic [1:0] active_size;
    logic [1:0] active_addr_lo;
    logic       active_we;

    always_comb begin
        cpu_req        = 1'b0;
        cpu_we         = 1'b0;
        cpu_size       = 2'b10;
        cpu_addr       = 32'd0;
        cpu_wdata      = 32'd0;
        active_we      = 1'b0;
        active_size    = 2'b10;
        active_addr_lo = 2'b00;

        if (!rst_cpu) begin
            if (req_active) begin
                cpu_req        = 1'b1;
                cpu_we         = lat_we;
                cpu_size       = lat_size;
                cpu_addr       = lat_addr;
                cpu_wdata      = lat_wdata;
                active_we      = lat_we;
                active_size    = lat_size;
                active_addr_lo = lat_addr[1:0];
            end else if (gb_bus_ena) begin
                cpu_req        = 1'b1;
                cpu_we         = ~gb_bus_rnw;
                cpu_size       = gb_bus_acc;
                cpu_addr       = gb_bus_Adr;
                cpu_wdata      = gb_bus_dout;
                active_we      = ~gb_bus_rnw;
                active_size    = gb_bus_acc;
                active_addr_lo = gb_bus_Adr[1:0];
            end
        end
    end

    // Return data path (includes ARMv4T unaligned 32-bit LDR right-rotation)
    always_comb begin
        gb_bus_done = (!rst_cpu) && (req_active || gb_bus_ena) && cpu_ready;
        gb_bus_din  = cpu_rdata;

        if (!active_we && (active_size == 2'b10)) begin
            case (active_addr_lo)
                2'b00: gb_bus_din = cpu_rdata;
                2'b01: gb_bus_din = {cpu_rdata[7:0],  cpu_rdata[31:8]};
                2'b10: gb_bus_din = {cpu_rdata[15:0], cpu_rdata[31:16]};
                2'b11: gb_bus_din = {cpu_rdata[23:0], cpu_rdata[31:24]};
            endcase
        end
    end

    // Instantiate patched GBA_MiSTer ARM7TDMI core (VHDL in Quartus, GHDL-synthesized Verilog in sim)
    gba_cpu u_gba_cpu (
        .clk100            (clk_sys),
        .gb_on             (~rst_cpu),
        .reset             (rst_cpu),

        .boot_vec_override (boot_vec_override),
        .boot_vec_addr     (boot_vec_addr),

        .gb_bus_Adr        (gb_bus_Adr),
        .gb_bus_rnw        (gb_bus_rnw),
        .gb_bus_ena        (gb_bus_ena),
        .gb_bus_acc        (gb_bus_acc),
        .gb_bus_dout       (gb_bus_dout),
        .gb_bus_din        (gb_bus_din),
        .gb_bus_done       (gb_bus_done),

        .do_step           (ce_cpu),
        .done              (cpu_done),
        .CPU_bus_idle      (unused_bus_idle),
        .PC_in_BIOS        (unused_pc_in_bios),

        .cpu_IRP           (cpu_irq),
        .FIQ_in            (cpu_fiq),

        .cp15_req          (cp15_req),
        .cp15_wr           (cp15_wr),
        .cp15_crn          (cp15_crn),
        .cp15_crm          (cp15_crm),
        .cp15_op1          (cp15_op1),
        .cp15_op2          (cp15_op2),
        .cp15_wdata        (cp15_wdata),
        .cp15_rdata        (cp15_rdata),

        .debug_cpu_pc      (debug_cpu_pc),
        .debug_cpu_mixed   (debug_cpu_mixed),
        .debug_cpu_opcode  (debug_cpu_opcode)
    );

endmodule
