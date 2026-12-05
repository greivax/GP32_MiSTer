// gp32_arm9_regfile.sv — Banked ARMv4T Register File (FF-based, 3-Read / 2-Write + WB Bypass)
`timescale 1ns/1ps

module gp32_arm9_regfile (
    input  logic        clk_sys,
    input  logic        rst_cpu,
    input  logic        boot_vec_override, // 1 = Quick-Boot GP32 BIOS stack pointers

    input  logic [4:0]  cur_mode,        // Active CPSR[4:0] mode
    input  logic [31:0] cpsr_in,         // Live CPSR (returned for SPSR read in USR/SYS)

    // 3 Combinational Read Ports (with optional user_bank override for LDM/STM ^)
    input  logic [3:0]  ra_idx,
    input  logic        ra_user,
    output logic [31:0] ra_data,

    input  logic [3:0]  rb_idx,
    input  logic        rb_user,
    output logic [31:0] rb_data,

    input  logic [3:0]  rc_idx,
    input  logic        rc_user,
    output logic [31:0] rc_data,

    // SPSR Read (current mode)
    output logic [31:0] spsr_rdata,

    // Write Port 0 (Primary WB result: ALU / Load / Mul / CP15 / Exception LR)
    input  logic        w0_en,
    input  logic [3:0]  w0_idx,
    input  logic [4:0]  w0_mode,
    input  logic        w0_user,
    input  logic [31:0] w0_data,

    // Write Port 1 (Secondary WB: Base-register writeback '!' / 64-bit Mul RdHi / BL LR)
    input  logic        w1_en,
    input  logic [3:0]  w1_idx,
    input  logic [4:0]  w1_mode,
    input  logic        w1_user,
    input  logic [31:0] w1_data,

    // SPSR Write (Exception entry or MSR SPSR)
    input  logic        spsr_we,
    input  logic [4:0]  spsr_wmode,
    input  logic [31:0] spsr_wdata
);

    import gp32_arm9_pkg::*;

    // Physical banked storage (31 GPRs + 5 SPSRs = 36 x 32-bit FFs)
    logic [31:0] r_usr [0:14];      // R0..R14 (User / System)
    logic [31:0] r_fiq [8:14];      // R8_fiq..R14_fiq
    logic [31:0] r_irq [13:14];     // R13_irq, R14_irq
    logic [31:0] r_svc [13:14];     // R13_svc, R14_svc
    logic [31:0] r_abt [13:14];     // R13_abt, R14_abt
    logic [31:0] r_und [13:14];     // R13_und, R14_und

    logic [31:0] spsr_fiq;
    logic [31:0] spsr_irq;
    logic [31:0] spsr_svc;
    logic [31:0] spsr_abt;
    logic [31:0] spsr_und;

    // Map (reg_idx, mode, force_user) -> 5-bit physical register ID (0..30)
    // 0..14  = r_usr[0..14]
    // 15..21 = r_fiq[8..14]
    // 22..23 = r_irq[13..14]
    // 24..25 = r_svc[13..14]
    // 26..27 = r_abt[13..14]
    // 28..29 = r_und[13..14]
    // 31     = R15 (PC, handled externally in pipeline)
    function automatic logic [4:0] phys_id(
        input logic [3:0] idx,
        input logic [4:0] mode,
        input logic       force_user
    );
        logic [4:0] eff_mode;
        eff_mode = force_user ? MODE_USR : mode;
        if (idx == 4'd15) begin
            phys_id = 5'd31;
        end else if (idx < 4'd8) begin
            phys_id = {1'b0, idx};
        end else if (idx < 4'd13) begin
            if (eff_mode == MODE_FIQ) phys_id = 5'd15 + {1'b0, idx} - 5'd8;
            else                      phys_id = {1'b0, idx};
        end else begin
            // R13 / R14
            case (eff_mode)
                MODE_FIQ: phys_id = (idx == 4'd13) ? 5'd20 : 5'd21;
                MODE_IRQ: phys_id = (idx == 4'd13) ? 5'd22 : 5'd23;
                MODE_SVC: phys_id = (idx == 4'd13) ? 5'd24 : 5'd25;
                MODE_ABT: phys_id = (idx == 4'd13) ? 5'd26 : 5'd27;
                MODE_UND: phys_id = (idx == 4'd13) ? 5'd28 : 5'd29;
                default:  phys_id = {1'b0, idx}; // USR / SYS
            endcase
        end
    endfunction

    function automatic logic [31:0] read_raw(input logic [4:0] pid);
        case (pid)
            5'd0:  read_raw = r_usr[0];
            5'd1:  read_raw = r_usr[1];
            5'd2:  read_raw = r_usr[2];
            5'd3:  read_raw = r_usr[3];
            5'd4:  read_raw = r_usr[4];
            5'd5:  read_raw = r_usr[5];
            5'd6:  read_raw = r_usr[6];
            5'd7:  read_raw = r_usr[7];
            5'd8:  read_raw = r_usr[8];
            5'd9:  read_raw = r_usr[9];
            5'd10: read_raw = r_usr[10];
            5'd11: read_raw = r_usr[11];
            5'd12: read_raw = r_usr[12];
            5'd13: read_raw = r_usr[13];
            5'd14: read_raw = r_usr[14];
            5'd15: read_raw = r_fiq[8];
            5'd16: read_raw = r_fiq[9];
            5'd17: read_raw = r_fiq[10];
            5'd18: read_raw = r_fiq[11];
            5'd19: read_raw = r_fiq[12];
            5'd20: read_raw = r_fiq[13];
            5'd21: read_raw = r_fiq[14];
            5'd22: read_raw = r_irq[13];
            5'd23: read_raw = r_irq[14];
            5'd24: read_raw = r_svc[13];
            5'd25: read_raw = r_svc[14];
            5'd26: read_raw = r_abt[13];
            5'd27: read_raw = r_abt[14];
            5'd28: read_raw = r_und[13];
            5'd29: read_raw = r_und[14];
            default: read_raw = 32'd0;
        endcase
    endfunction

    logic [4:0] pid_a, pid_b, pid_c, pid_w0, pid_w1;

    always_comb begin
        pid_a  = phys_id(ra_idx, cur_mode, ra_user);
        pid_b  = phys_id(rb_idx, cur_mode, rb_user);
        pid_c  = phys_id(rc_idx, cur_mode, rc_user);
        pid_w0 = phys_id(w0_idx, w0_mode,  w0_user);
        pid_w1 = phys_id(w1_idx, w1_mode,  w1_user);

        // Read with same-cycle WB bypass (w0 has priority over w1 if both hit same reg, e.g., LDR Rn, [Rn], #4!)
        ra_data = read_raw(pid_a);
        if (w1_en && (pid_w1 == pid_a) && (pid_a != 5'd31)) ra_data = w1_data;
        if (w0_en && (pid_w0 == pid_a) && (pid_a != 5'd31)) ra_data = w0_data;

        rb_data = read_raw(pid_b);
        if (w1_en && (pid_w1 == pid_b) && (pid_b != 5'd31)) rb_data = w1_data;
        if (w0_en && (pid_w0 == pid_b) && (pid_b != 5'd31)) rb_data = w0_data;

        rc_data = read_raw(pid_c);
        if (w1_en && (pid_w1 == pid_c) && (pid_c != 5'd31)) rc_data = w1_data;
        if (w0_en && (pid_w0 == pid_c) && (pid_c != 5'd31)) rc_data = w0_data;

        // Current mode SPSR read (registered: SPSR writes happen in EX, so next EX sees updated SPSR)
        case (cur_mode)
            MODE_FIQ: spsr_rdata = spsr_fiq;
            MODE_IRQ: spsr_rdata = spsr_irq;
            MODE_SVC: spsr_rdata = spsr_svc;
            MODE_ABT: spsr_rdata = spsr_abt;
            MODE_UND: spsr_rdata = spsr_und;
            default:  spsr_rdata = cpsr_in; // USR / SYS reads CPSR
        endcase
    end

    integer i;
    always_ff @(posedge clk_sys) begin
        if (rst_cpu) begin
            for (i = 0; i <= 14; i = i + 1) r_usr[i] <= 32'd0;
            for (i = 8; i <= 14; i = i + 1) r_fiq[i] <= 32'd0;
            r_irq[13] <= 32'd0; r_irq[14] <= 32'd0;
            r_svc[13] <= 32'd0; r_svc[14] <= 32'd0;
            r_abt[13] <= 32'd0; r_abt[14] <= 32'd0;
            r_und[13] <= 32'd0; r_und[14] <= 32'd0;
            if (boot_vec_override) begin
                r_usr[13] <= 32'h0C78_0000;
                r_fiq[13] <= 32'h0C7A_D400;
                r_irq[13] <= 32'h0C7A_E800;
                r_svc[13] <= 32'h0C7A_FF00;
                r_abt[13] <= 32'h0C7A_CC00;
                r_und[13] <= 32'h0C7A_C800;
            end
            spsr_fiq  <= 32'h0000_00D3;
            spsr_irq  <= 32'h0000_00D3;
            spsr_svc  <= 32'h0000_00D3;
            spsr_abt  <= 32'h0000_00D3;
            spsr_und  <= 32'h0000_00D3;
        end else begin
            // Port 1 first so Port 0 wins on collision (e.g. LDR Rn, [Rn], #4)
            if (w1_en && (pid_w1 != 5'd31)) begin
                case (pid_w1)
                    5'd0:  r_usr[0]  <= w1_data;
                    5'd1:  r_usr[1]  <= w1_data;
                    5'd2:  r_usr[2]  <= w1_data;
                    5'd3:  r_usr[3]  <= w1_data;
                    5'd4:  r_usr[4]  <= w1_data;
                    5'd5:  r_usr[5]  <= w1_data;
                    5'd6:  r_usr[6]  <= w1_data;
                    5'd7:  r_usr[7]  <= w1_data;
                    5'd8:  r_usr[8]  <= w1_data;
                    5'd9:  r_usr[9]  <= w1_data;
                    5'd10: r_usr[10] <= w1_data;
                    5'd11: r_usr[11] <= w1_data;
                    5'd12: r_usr[12] <= w1_data;
                    5'd13: r_usr[13] <= w1_data;
                    5'd14: r_usr[14] <= w1_data;
                    5'd15: r_fiq[8]  <= w1_data;
                    5'd16: r_fiq[9]  <= w1_data;
                    5'd17: r_fiq[10] <= w1_data;
                    5'd18: r_fiq[11] <= w1_data;
                    5'd19: r_fiq[12] <= w1_data;
                    5'd20: r_fiq[13] <= w1_data;
                    5'd21: r_fiq[14] <= w1_data;
                    5'd22: r_irq[13] <= w1_data;
                    5'd23: r_irq[14] <= w1_data;
                    5'd24: r_svc[13] <= w1_data;
                    5'd25: r_svc[14] <= w1_data;
                    5'd26: r_abt[13] <= w1_data;
                    5'd27: r_abt[14] <= w1_data;
                    5'd28: r_und[13] <= w1_data;
                    5'd29: r_und[14] <= w1_data;
                    default: ;
                endcase
            end

            if (w0_en && (pid_w0 != 5'd31)) begin
                case (pid_w0)
                    5'd0:  r_usr[0]  <= w0_data;
                    5'd1:  r_usr[1]  <= w0_data;
                    5'd2:  r_usr[2]  <= w0_data;
                    5'd3:  r_usr[3]  <= w0_data;
                    5'd4:  r_usr[4]  <= w0_data;
                    5'd5:  r_usr[5]  <= w0_data;
                    5'd6:  r_usr[6]  <= w0_data;
                    5'd7:  r_usr[7]  <= w0_data;
                    5'd8:  r_usr[8]  <= w0_data;
                    5'd9:  r_usr[9]  <= w0_data;
                    5'd10: r_usr[10] <= w0_data;
                    5'd11: r_usr[11] <= w0_data;
                    5'd12: r_usr[12] <= w0_data;
                    5'd13: r_usr[13] <= w0_data;
                    5'd14: r_usr[14] <= w0_data;
                    5'd15: r_fiq[8]  <= w0_data;
                    5'd16: r_fiq[9]  <= w0_data;
                    5'd17: r_fiq[10] <= w0_data;
                    5'd18: r_fiq[11] <= w0_data;
                    5'd19: r_fiq[12] <= w0_data;
                    5'd20: r_fiq[13] <= w0_data;
                    5'd21: r_fiq[14] <= w0_data;
                    5'd22: r_irq[13] <= w0_data;
                    5'd23: r_irq[14] <= w0_data;
                    5'd24: r_svc[13] <= w0_data;
                    5'd25: r_svc[14] <= w0_data;
                    5'd26: r_abt[13] <= w0_data;
                    5'd27: r_abt[14] <= w0_data;
                    5'd28: r_und[13] <= w0_data;
                    5'd29: r_und[14] <= w0_data;
                    default: ;
                endcase
            end

            if (spsr_we) begin
                case (spsr_wmode)
                    MODE_FIQ: spsr_fiq <= spsr_wdata;
                    MODE_IRQ: spsr_irq <= spsr_wdata;
                    MODE_SVC: spsr_svc <= spsr_wdata;
                    MODE_ABT: spsr_abt <= spsr_wdata;
                    MODE_UND: spsr_und <= spsr_wdata;
                    default: ;
                endcase
            end
        end
    end

endmodule
