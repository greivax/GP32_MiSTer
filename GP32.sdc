derive_pll_clocks
derive_clock_uncertainty

# GP32 core specific constraints
# Master clock domain: clk_sys = 80.000000 MHz (pll|pll_inst|altera_pll_i|general[0].gpll~PLL_OUTPUT_COUNTER|divclk)
# Phase-shifted SDRAM clock: clk_sdram = 80.000000 MHz, -3125 ps (general[1])
