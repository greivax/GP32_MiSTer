//============================================================================
//  GP32.sv — MiSTer FPGA Top-Level (module emu) for Game Park GP32
//
//  Based on MiSTer-devel/Template_MiSTer (Copyright (C) Sorgelig & MiSTer contributors)
//  Licensed under the GNU General Public License v2.0 (see LICENSE)
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

	///////// Default values for unused pins /////////
	assign ADC_BUS  = 'Z;
	assign USER_OUT = '1;
	assign {UART_RTS, UART_TXD, UART_DTR} = 0;
	assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
	assign {DDRAM_CLK, DDRAM_BURSTCNT, DDRAM_ADDR, DDRAM_DIN, DDRAM_BE, DDRAM_RD, DDRAM_WE} = '0;
	assign BUTTONS = 2'b00;

	assign VGA_SCALER  = 1'b0;
	assign VGA_DISABLE = 1'b0;
	assign VGA_F1      = 1'b0;
	assign HDMI_FREEZE = 1'b0;
	assign HDMI_BLACKOUT  = 1'b0;
	assign HDMI_BOB_DEINT = 1'b0;

	// -------------------------------------------------------------------------
	// Clocks & PLL (80.00 MHz clk_sys + phase-shifted clk_sdram)
	// -------------------------------------------------------------------------
	wire clk_sys;
	wire clk_sdram;
	wire pll_locked;

	pll pll (
		.refclk   (CLK_50M),
		.rst      (1'b0),
		.outclk_0 (clk_sys),
		.outclk_1 (clk_sdram),
		.locked   (pll_locked)
	);

	assign SDRAM_CLK = clk_sdram;
	assign CLK_VIDEO = clk_sys;

	// -------------------------------------------------------------------------
	// MiSTer OSD Configuration String (CONF_STR)
	// -------------------------------------------------------------------------
`include "build_id.v"
	localparam CONF_STR = {
		"GP32;;",
		"-;",
		"F1,GXBFXE,Load & Run GXB/FXE;",
		"F2,BINROM,Load BIOS ROM;",
		"S0,SMC,Mount SmartMedia;",
		"-;",
		"O[5],Boot Mode,Auto (GXB/FXE),Force BIOS;",
		"O[29],FXE SWI Handler,Auto (BIOS if loaded),Built-in Stub;",
		"O[2],RAM Size,8MB (Stock),32MB (Mod);",
		"O[4:3],Orientation,Landscape 90 CCW,Portrait 240x320,Landscape 270;",
		"O[21:20],Debug Overlay,Off,Compact Bar,Full Diagnostics;",
		"-;",
		"P1,Video & Audio;",
		"P1O[7:6],Aspect Ratio,Original (4:3),Full Screen,[ARC1],[ARC2];",
		"P1O[10:8],Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
		"P1O[19:18],Stereo Mix,None,25%,50%,100% (Mono);",
		"P1O[16],Audio Mute,Off,On;",
		"P2,Controls;",
		"P2-,OSD Right -> Define GP32 buttons;",
		"P2-;",
		"P2O[22],Swap A / B,Off,On;",
		"P2O[23],Swap L / R,Off,On;",
		"P2O[24],Swap Select / Start,Off,On;",
		"P2O[26:25],Extra Select Combo,Off,L+R,Start+B,Start+A;",
		"P2O[28:27],Remap L/R to Select,Off,L -> Select,R -> Select;",
		"P3,Debug & Diagnostics;",
		"P3O[12],LCD Test Pattern,Off,Color Bars;",
		"P3O[13],CPU Clock,Auto (MPLLCON),Full 80MHz (Turbo);",
		"P3O[14],CPU Execution,Run,Paused;",
		"P3T[15],CPU Single Step;",
		"P3-;",
		"P3R[17],Cold Reset (Clear BIOS/FXE);",
		"-;",
		"R[0],Reset;",
		"J1,A,B,L,R,Select,Start;",
		"jn,A,B,L,R,Select,Start;",
		"V,v",`BUILD_DATE
	};

	// -------------------------------------------------------------------------
	// hps_io Instance (WIDE=1 for 16-bit ioctl, VDNUM=1 for .smc SD block mount)
	// -------------------------------------------------------------------------
	wire [127:0] status;
	wire   [1:0] buttons;
	wire  [31:0] joystick_0;
	wire  [64:0] rtc;
	wire         forced_scandoubler;
	wire  [21:0] gamma_bus;

	wire         ioctl_download;
	wire   [7:0] ioctl_index;
	wire         ioctl_wr;
	wire  [26:0] ioctl_addr;
	wire  [15:0] ioctl_dout;
	wire         ioctl_wait;

	wire   [0:0] img_mounted;
	wire         img_readonly;
	wire  [63:0] img_size;
	wire  [31:0] smc_sd_lba;
	wire   [0:0] smc_sd_rd;
	wire   [0:0] smc_sd_wr;
	wire   [0:0] hps_sd_ack;
	wire   [7:0] hps_sd_buff_addr;
	wire  [15:0] hps_sd_buff_dout;
	wire  [15:0] hps_sd_buff_din;
	wire         hps_sd_buff_wr;

	hps_io #(.CONF_STR(CONF_STR), .WIDE(1), .VDNUM(1)) hps_io (
		.clk_sys            (clk_sys),
		.HPS_BUS            (HPS_BUS),
		.gamma_bus          (gamma_bus),
		.forced_scandoubler (forced_scandoubler),

		.buttons            (buttons),
		.status             (status),
		.status_menumask    (16'd0),
		.joystick_0         (joystick_0),
		.RTC                (rtc),

		.ioctl_download     (ioctl_download),
		.ioctl_wr           (ioctl_wr),
		.ioctl_addr         (ioctl_addr),
		.ioctl_dout         (ioctl_dout),
		.ioctl_index        (ioctl_index),
		.ioctl_wait         (ioctl_wait),

		.img_mounted        (img_mounted),
		.img_readonly       (img_readonly),
		.img_size           (img_size),
		.sd_lba             ('{smc_sd_lba}),
		.sd_rd              (smc_sd_rd),
		.sd_wr              (smc_sd_wr),
		.sd_ack             (hps_sd_ack),
		.sd_buff_addr       (hps_sd_buff_addr),
		.sd_buff_dout       (hps_sd_buff_dout),
		.sd_buff_din        ('{hps_sd_buff_din}),
		.sd_buff_wr         (hps_sd_buff_wr)
	);

	// -------------------------------------------------------------------------
	// System Reset & LED Status
	// -------------------------------------------------------------------------
	wire core_rst_in = RESET | status[0] | buttons[1] | ~pll_locked;

	assign LED_USER  = ioctl_download;
	assign LED_POWER = 2'b00;
	assign LED_DISK  = {1'b1, smc_sd_rd[0] | smc_sd_wr[0]};

	// -------------------------------------------------------------------------
	// Bidirectional 16-bit hps_io(WIDE=1) <-> gp32_smc SD Sector Buffer Bridge
	//   - SD Read:  16-bit hps_sd_buff_dout unpacked via FIFO into 8-bit smc_sd_buff_dout
	//   - SD Write: hps_sd_buff_addr[7:0] directly indexes gp32_smc's split even/odd BRAM
	//               for 1-cycle zero-race 16-bit hps_sd_buff_din reads
	// -------------------------------------------------------------------------
	reg  [7:0] q_addr [0:7];
	reg [15:0] q_data [0:7];
	reg  [2:0] q_wr_ptr;
	reg  [2:0] q_rd_ptr;
	reg  [3:0] q_count;
	reg        unpack_phase;
	reg        smc_sd_wr_mode;

	reg        smc_sd_buff_wr;
	reg  [8:0] smc_sd_buff_addr;
	reg  [7:0] smc_sd_buff_dout;
	wire [7:0] smc_sd_buff_din;
	wire [15:0] smc_sd_buff_din16;

	always @(posedge clk_sys) begin
		if (~pll_locked) begin
			q_wr_ptr         <= 3'd0;
			q_rd_ptr         <= 3'd0;
			q_count          <= 4'd0;
			unpack_phase     <= 1'b0;
			smc_sd_wr_mode   <= 1'b0;
			smc_sd_buff_wr   <= 1'b0;
			smc_sd_buff_addr <= 9'd0;
			smc_sd_buff_dout <= 8'd0;
		end else begin
			smc_sd_buff_wr <= 1'b0;

			if (smc_sd_wr[0])      smc_sd_wr_mode <= 1'b1;
			else if (smc_sd_rd[0]) smc_sd_wr_mode <= 1'b0;

			if (hps_sd_buff_wr && (q_count < 4'd8)) begin
				q_addr[q_wr_ptr] <= hps_sd_buff_addr;
				q_data[q_wr_ptr] <= hps_sd_buff_dout;
				q_wr_ptr         <= q_wr_ptr + 3'd1;
			end

			if (q_count != 4'd0) begin
				smc_sd_buff_wr <= 1'b1;
				if (!unpack_phase) begin
					smc_sd_buff_addr <= {q_addr[q_rd_ptr], 1'b0};
					smc_sd_buff_dout <= q_data[q_rd_ptr][7:0];
					unpack_phase     <= 1'b1;
				end else begin
					smc_sd_buff_addr <= {q_addr[q_rd_ptr], 1'b1};
					smc_sd_buff_dout <= q_data[q_rd_ptr][15:8];
					unpack_phase     <= 1'b0;
					q_rd_ptr         <= q_rd_ptr + 3'd1;
				end
			end

			case ({(hps_sd_buff_wr && (q_count < 4'd8)), (q_count != 4'd0 && unpack_phase)})
				2'b10:   q_count <= q_count + 4'd1;
				2'b01:   q_count <= q_count - 4'd1;
				default: q_count <= q_count;
			endcase
		end
	end

	wire       core_sd_wr_sel    = smc_sd_wr_mode | smc_sd_wr[0];
	wire [8:0] core_sd_buff_addr = core_sd_wr_sel ? {hps_sd_buff_addr, 1'b0} : smc_sd_buff_addr;
	wire       core_sd_buff_wr   = core_sd_wr_sel ? 1'b0 : smc_sd_buff_wr;
	assign     hps_sd_buff_din   = smc_sd_buff_din16;

	wire smc_sd_ack = hps_sd_ack[0] | (q_count != 4'd0) | unpack_phase | smc_sd_buff_wr;

	// -------------------------------------------------------------------------
	// GP32 SoC Core Instance
	// -------------------------------------------------------------------------
	wire       ce_pix;
	wire [7:0] vga_r;
	wire [7:0] vga_g;
	wire [7:0] vga_b;
	wire       vga_hs;
	wire       vga_vs;
	wire       vga_hblank;
	wire       vga_vblank;

	wire [15:0] audio_l;
	wire [15:0] audio_r;

	// -------------------------------------------------------------------------
	// Controller Button Remapping (OSD Controls Submenu)
	// -------------------------------------------------------------------------
	wire raw_a      = joystick_0[4];
	wire raw_b      = joystick_0[5];
	wire raw_l      = joystick_0[6];
	wire raw_r      = joystick_0[7];
	wire raw_select = joystick_0[8];
	wire raw_start  = joystick_0[9];

	wire map_a      = status[22] ? raw_b : raw_a;
	wire map_b      = status[22] ? raw_a : raw_b;
	wire map_l_sw   = status[23] ? raw_r : raw_l;
	wire map_r_sw   = status[23] ? raw_l : raw_r;
	wire map_l      = (status[28:27] == 2'd1) ? 1'b0 : map_l_sw;
	wire map_r      = (status[28:27] == 2'd2) ? 1'b0 : map_r_sw;

	wire combo_sel  = ((status[26:25] == 2'd1) && (map_l_sw & map_r_sw)) ||
	                  ((status[26:25] == 2'd2) && (raw_start & map_b))   ||
	                  ((status[26:25] == 2'd3) && (raw_start & map_a));
	wire remap_sel  = ((status[28:27] == 2'd1) && map_l_sw) ||
	                  ((status[28:27] == 2'd2) && map_r_sw);

	wire eff_select = (status[24] ? raw_start : raw_select) | combo_sel | remap_sel;
	wire eff_start  = status[24] ? raw_select : raw_start;

	gp32_top #(.ENABLE_IRAM_4000(1'b0)) gp32_core (
		.clk_sys        (clk_sys),
		.rst_mem_in     (~pll_locked),
		.rst_in         (core_rst_in),

		.cfg_ram_32mb     (status[2]),
		.cfg_rot_mode     (status[4:3]),
		.cfg_quick_boot   (~status[5]),
		.cfg_fxe_bios_rom (~status[29]),

		.dbg_hud_mode   (status[21:20]),
		.dbg_test_pat   (status[12]),
		.dbg_cpu_turbo  (status[13]),
		.dbg_cpu_pause  (status[14]),
		.dbg_cpu_step   (status[15]),
		.dbg_audio_mute (status[16]),
		.dbg_cold_reset (status[17]),
		.rtc_in         (rtc),

		.btn_right      (joystick_0[0]),
		.btn_left       (joystick_0[1]),
		.btn_down       (joystick_0[2]),
		.btn_up         (joystick_0[3]),
		.btn_a          (map_a),
		.btn_b          (map_b),
		.btn_l          (map_l),
		.btn_r          (map_r),
		.btn_select     (eff_select),
		.btn_start      (eff_start),

		.ioctl_download (ioctl_download),
		.ioctl_index    (ioctl_index),
		.ioctl_wr       (ioctl_wr),
		.ioctl_addr     (ioctl_addr[24:0]),
		.ioctl_dout     (ioctl_dout),
		.ioctl_wait     (ioctl_wait),

		.img_mounted    (img_mounted[0]),
		.img_readonly   (img_readonly),
		.img_size       (img_size),
		.sd_lba         (smc_sd_lba),
		.sd_rd          (smc_sd_rd[0]),
		.sd_wr          (smc_sd_wr[0]),
		.sd_ack         (smc_sd_ack),
		.sd_buff_addr   (core_sd_buff_addr),
		.sd_buff_dout   (smc_sd_buff_dout),
		.sd_buff_din    (smc_sd_buff_din),
		.sd_buff_din16  (smc_sd_buff_din16),
		.sd_buff_wr     (core_sd_buff_wr),

		.ce_pix         (ce_pix),
		.vga_r          (vga_r),
		.vga_g          (vga_g),
		.vga_b          (vga_b),
		.vga_hs         (vga_hs),
		.vga_vs         (vga_vs),
		.vga_hblank     (vga_hblank),
		.vga_vblank     (vga_vblank),

		.audio_l        (audio_l),
		.audio_r        (audio_r),

		.sdram_a        (SDRAM_A),
		.sdram_ba       (SDRAM_BA),
		.sdram_dq       (SDRAM_DQ),
		.sdram_dqml     (SDRAM_DQML),
		.sdram_dqmh     (SDRAM_DQMH),
		.sdram_nwe      (SDRAM_nWE),
		.sdram_ncas     (SDRAM_nCAS),
		.sdram_nras     (SDRAM_nRAS),
		.sdram_ncs      (SDRAM_nCS),
		.sdram_cke      (SDRAM_CKE)
	);

	// -------------------------------------------------------------------------
	// Video Mixer & Aspect Ratio
	// -------------------------------------------------------------------------
	wire [2:0] fx          = status[10:8];
	wire [2:0] sl          = fx ? fx - 3'd1 : 3'd0;
	wire       scandoubler = (|fx) || forced_scandoubler;
	assign VGA_SL = sl[1:0];

	wire [1:0] ar = status[7:6];
	wire       is_portrait = (status[4:3] == 2'b01);
	assign VIDEO_ARX = (!ar) ? (is_portrait ? 13'd3 : 13'd4) : {11'd0, (ar - 2'd1)};
	assign VIDEO_ARY = (!ar) ? (is_portrait ? 13'd4 : 13'd3) : 13'd0;

	video_mixer #(.LINE_LENGTH(320), .GAMMA(1)) video_mixer (
		.*,
		.ce_pix      (ce_pix),
		.hq2x        (fx == 3'd1),
		.scandoubler (scandoubler),
		.gamma_bus   (gamma_bus),
		.freeze_sync (),

		.R           (vga_r),
		.G           (vga_g),
		.B           (vga_b),
		.HBlank      (vga_hblank),
		.VBlank      (vga_vblank),
		.HSync       (vga_hs),
		.VSync       (vga_vs)
	);

	// -------------------------------------------------------------------------
	// Stereo Audio Output
	// -------------------------------------------------------------------------
	assign AUDIO_S   = 1'b1;
	assign AUDIO_L   = audio_l;
	assign AUDIO_R   = audio_r;
	assign AUDIO_MIX = status[19:18];

endmodule
