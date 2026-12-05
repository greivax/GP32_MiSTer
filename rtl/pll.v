`timescale 1 ps / 1 ps
module pll (
	input  wire refclk,   //  refclk.clk  (50.0 MHz DE10-Nano oscillator)
	input  wire rst,      //   reset.reset
	output wire outclk_0, // outclk0.clk  (66.666667 MHz clk_sys, 0 ps)
	output wire outclk_1, // outclk1.clk  (66.666667 MHz clk_sdram, -2500 ps)
	output wire locked    //  locked.export
);

	pll_0002 pll_inst (
		.refclk   (refclk),
		.rst      (rst),
		.outclk_0 (outclk_0),
		.outclk_1 (outclk_1),
		.locked   (locked)
	);

endmodule
