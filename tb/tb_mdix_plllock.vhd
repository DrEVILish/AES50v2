-- tb_mdix_plllock.vhd: verifies that MDI-X freezes as soon as both sync pairs are active,
-- even while the external PLL is still locking (pll_lock_n_i = '1'), and still toggles when
-- a sync pair is missing. An all-zero G_MDIX_SEED runs like the default seed.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_mdix_plllock is
end entity;

architecture sim of tb_mdix_plllock is
	signal clk			: std_logic := '0';
	signal rst			: std_logic := '1';
	signal clk_a, clk_b	: std_logic := '0';
	signal drive_a		: boolean := false;
	signal drive_b		: boolean := false;
	signal pll_lock_n	: std_logic := '1';
	signal mdix			: std_logic;
	signal mdix_seed0	: std_logic;
	signal clock_ok		: std_logic;
	signal health_good	: std_logic;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk <= not clk after 10 ns;		-- 50 MHz

	-- 3.072 MHz (~325.5 ns period -> 163 ns half period) sync clocks
	process begin
		wait for 163 ns;
		if drive_a then clk_a <= not clk_a; else clk_a <= '0'; end if;
		if drive_b then clk_b <= not clk_b; else clk_b <= '0'; end if;
	end process;

	u_dut : entity work.aes50_link_ctrl
		port map (
			clk_i					=> clk,
			rst_i					=> rst,
			aes_clk_a_rx_i			=> clk_a,
			aes_clk_b_rx_i			=> clk_b,
			pll_lock_n_i			=> pll_lock_n,
			rx_dv_i					=> '0',
			wd_aes_clk_timeout_i	=> 25,
			wd_aes_rx_dv_timeout_i	=> 7500,
			mdix_timer_1ms_i		=> 500,		-- scaled 10 us for fast simulation
			aes_clk_ok_ref_i		=> 200,		-- scaled 4 us
			mdix_o					=> mdix,
			aes_clock_ok_o			=> clock_ok,
			clock_health_good_o		=> health_good,
			rx_ok_o					=> open,
			clk625_o				=> open
		);

	-- an all-zero seed (an LFSR lock-up) must fall back to the default seed: same MDI-X as u_dut at every clock
	u_seed0 : entity work.aes50_link_ctrl
		generic map (G_MDIX_SEED => "00000000000")
		port map (clk_i => clk, rst_i => rst, aes_clk_a_rx_i => clk_a, aes_clk_b_rx_i => clk_b,
				  pll_lock_n_i => pll_lock_n, rx_dv_i => '0', wd_aes_clk_timeout_i => 25,
				  wd_aes_rx_dv_timeout_i => 7500, mdix_timer_1ms_i => 500, aes_clk_ok_ref_i => 200,
				  mdix_o => mdix_seed0, aes_clock_ok_o => open, clock_health_good_o => open, rx_ok_o => open,
				  clk625_o => open);
	process (clk) begin
		if rising_edge(clk) then
			assert mdix_seed0 = mdix report "G_MDIX_SEED = 0 does not run like the default seed" severity failure;
		end if;
	end process;

	process
		variable errors		: natural := 0;
		variable mdix_init	: std_logic;
		variable mdix_flips	: natural := 0;
		variable prev_mdix	: std_logic := '0';
	begin
		wait for 100 ns;
		rst <= '0';

		-- Phase 1: only pair A active -> MDI-X must toggle
		drive_a <= true; drive_b <= false; pll_lock_n <= '1';
		prev_mdix := mdix;
		for i in 1 to 5000 loop
			wait until rising_edge(clk);
			if mdix /= prev_mdix then
				mdix_flips := mdix_flips + 1;
				prev_mdix := mdix;
			end if;
		end loop;
		if mdix_flips = 0 then
			errors := errors + 1;
			say("FAIL detail: MDI-X never toggled when pair B was missing");
		end if;

		-- Phase 2: both pairs active, PLL STILL UNLOCKED (pll_lock_n = '1')
		-- MDI-X must freeze immediately and stay stable across many timer periods
		drive_a <= true; drive_b <= true; pll_lock_n <= '1';
		for i in 1 to 100 loop wait until rising_edge(clk); end loop;
		mdix_init := mdix;
		for i in 1 to 5000 loop		-- 10 MDI-X timer periods
			wait until rising_edge(clk);
			if mdix /= mdix_init then
				errors := errors + 1;
				say("FAIL detail: MDI-X flipped while both sync pairs were active and PLL was locking");
				exit;
			end if;
			if clock_ok /= '0' or health_good /= '0' then
				errors := errors + 1;
				say("FAIL detail: clock_ok or health_good asserted while PLL was unlocked");
				exit;
			end if;
		end loop;

		-- Phase 3: PLL locks -> clock_ok and health_good must assert
		pll_lock_n <= '0';
		for i in 1 to 300 loop wait until rising_edge(clk); end loop;
		if clock_ok /= '1' or health_good /= '1' then
			errors := errors + 1;
			say("FAIL detail: clock_ok or health_good did not assert after PLL locked");
		end if;

		if errors = 0 then
			say("PASS tb_mdix_plllock: MDI-X toggles with missing pair, freezes during PLL lock when both pairs are active, and clock_ok/health_good follow PLL lock; a zero seed falls back to the default");
		else
			say("FAIL tb_mdix_plllock: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
