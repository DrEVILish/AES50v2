-- tb_assm_pair.vhd: verifies aes50_clk_audio received ASSM detection in both default
-- (G_STRICT_ASSM_PAIR => false) and strict short->long pair mode (G_STRICT_ASSM_PAIR => true),
-- including live self-generated ASSM loopback.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_assm_pair is
end entity;

architecture sim of tb_assm_pair is
	signal clk			: std_logic := '0';
	signal rst			: std_logic := '1';
	signal sync_in		: std_logic := '0';
	signal tgl_legacy	: std_logic;
	signal tgl_strict	: std_logic;
	signal gen_sync		: std_logic;
	signal gen_self		: std_logic;
	signal tgl_loop		: std_logic;
	signal cnt_leg		: natural := 0;
	signal cnt_str		: natural := 0;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk <= not clk after 10 ns;

	u_legacy : entity work.aes50_clk_audio
		generic map (G_ASSM_SAMPLES => 16, G_STRICT_ASSM_PAIR => false)
		port map (
			clk_i => clk, rst_i => rst, sys_mode_i => "00", i2s_i => '0',
			aes_clk_in_i => sync_in, aes_clk_gen_o => open,
			assm_self_tgl_o => open, assm_remote_tgl_o => tgl_legacy,
			wclk_readback_i => '0', mclk_o => open, bclk_o => open, wclk_o => open
		);

	u_strict : entity work.aes50_clk_audio
		generic map (G_ASSM_SAMPLES => 16, G_STRICT_ASSM_PAIR => true)
		port map (
			clk_i => clk, rst_i => rst, sys_mode_i => "00", i2s_i => '0',
			aes_clk_in_i => sync_in, aes_clk_gen_o => open,
			assm_self_tgl_o => open, assm_remote_tgl_o => tgl_strict,
			wclk_readback_i => '0', mclk_o => open, bclk_o => open, wclk_o => open
		);

	-- Master generator looped directly into a strict detector
	u_gen : entity work.aes50_clk_audio
		generic map (G_ASSM_SAMPLES => 8, G_ASSM_INIT => 8 * 64 - 8, G_STRICT_ASSM_PAIR => true)
		port map (
			clk_i => clk, rst_i => rst, sys_mode_i => "01", i2s_i => '0',
			aes_clk_in_i => gen_sync, aes_clk_gen_o => gen_sync,
			assm_self_tgl_o => gen_self, assm_remote_tgl_o => tgl_loop,
			wclk_readback_i => '0', mclk_o => open, bclk_o => open, wclk_o => open
		);

	process (tgl_legacy) begin
		if tgl_legacy = '0' or tgl_legacy = '1' then cnt_leg <= cnt_leg + 1; end if;
	end process;
	process (tgl_strict) begin
		if tgl_strict = '0' or tgl_strict = '1' then cnt_str <= cnt_str + 1; end if;
	end process;

	process
		variable errors : natural := 0;
		variable prev_loop : std_logic;
		variable c0_leg, c0_str : natural;

		procedure pulse(hi_clks : natural; lo_clks : natural) is
		begin
			sync_in <= '1';
			for i in 1 to hi_clks loop wait until falling_edge(clk); end loop;
			sync_in <= '0';
			for i in 1 to lo_clks loop wait until falling_edge(clk); end loop;
		end procedure;

		procedure settle is
		begin
			for i in 1 to 6 loop wait until falling_edge(clk); end loop;
		end procedure;

		procedure idle_clocks(n : natural) is
		begin
			for k in 1 to n loop pulse(8, 8); end loop;
			settle;
		end procedure;

		procedure snap is
		begin
			c0_leg := cnt_leg;
			c0_str := cnt_str;
		end procedure;
	begin
		rst <= '1'; sync_in <= '0';
		for i in 1 to 10 loop wait until falling_edge(clk); end loop;
		rst <= '0';
		for i in 1 to 5 loop wait until falling_edge(clk); end loop;

		-- 1. Normal 8/16 pulses: neither detector should toggle
		snap;
		for k in 1 to 4 loop pulse(8, 8); end loop;
		settle;
		if cnt_leg /= c0_leg or cnt_str /= c0_str then
			errors := errors + 1; say("FAIL detail: normal 8/16 pulses triggered ASSM");
		end if;

		-- 2. Stray single long 10/16 pulse: legacy toggles once, strict rejects
		idle_clocks(2); snap;
		pulse(10, 6);
		settle;
		if cnt_leg /= c0_leg + 1 then
			errors := errors + 1; say("FAIL detail: legacy mode missed single long pulse");
		end if;
		if cnt_str /= c0_str then
			errors := errors + 1; say("FAIL detail: strict mode accepted stray single long pulse");
		end if;

		-- 3. Short 6/16 -> normal 8/16 -> long 10/16: strict must reject (non-adjacent)
		idle_clocks(2); snap;
		pulse(6, 10);
		pulse(8, 8);
		pulse(10, 6);
		settle;
		if cnt_leg /= c0_leg + 1 then
			errors := errors + 1; say("FAIL detail: legacy mode missed separated long pulse");
		end if;
		if cnt_str /= c0_str then
			errors := errors + 1; say("FAIL detail: strict mode accepted non-adjacent short/long pulses");
		end if;

		-- 4. Valid AES50-2011 pair: short 6/16 -> long 10/16: both toggle once
		idle_clocks(2); snap;
		pulse(6, 10);
		pulse(10, 6);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: valid 6/16 -> 10/16 pair not detected once");
		end if;

		-- 5. Narrowed pair (5/16 -> 9/16) and (6/16 -> 9/16): both must toggle once (1-clock pulse narrowing margin)
		idle_clocks(2); snap;
		pulse(5, 11);
		pulse(9, 7);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: narrowed 5/16 -> 9/16 pair not detected once");
		end if;
		idle_clocks(2); snap;
		pulse(6, 10);
		pulse(9, 7);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: narrowed 6/16 -> 9/16 pair not detected once");
		end if;

		-- 6. Widened skewed normal clocks (9/7) must not trigger; widened 7/9 -> 11/5 ASSM triggers both once
		idle_clocks(2); snap;
		for k in 1 to 4 loop pulse(9, 7); end loop;
		settle;
		if cnt_leg /= c0_leg or cnt_str /= c0_str then
			errors := errors + 1; say("FAIL detail: widened 9/7 normal clocks triggered ASSM");
		end if;
		snap;
		pulse(7, 9);
		pulse(11, 5);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: widened 7/9 -> 11/5 pair not detected once");
		end if;

		-- 7. Inverted LVDS polarity: 10/16 -> 6/16 and narrowed 9/16 -> 5/16: both must toggle EXACTLY ONCE
		idle_clocks(2); snap;
		pulse(10, 6);
		pulse(6, 10);
		pulse(8, 8);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: inverted 10/16 -> 6/16 pair leg=" & integer'image(cnt_leg - c0_leg) & " str=" & integer'image(cnt_str - c0_str));
		end if;
		idle_clocks(2); snap;
		pulse(9, 7);
		pulse(5, 11);
		pulse(8, 8);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: inverted narrowed 9/16 -> 5/16 pair leg=" & integer'image(cnt_leg - c0_leg) & " str=" & integer'image(cnt_str - c0_str));
		end if;

		-- 8. Wide 4/16 -> 12/16 normal and inverted 12/16 -> 4/16 pairs: both toggle once
		idle_clocks(2); snap;
		pulse(4, 12);
		pulse(12, 4);
		pulse(8, 8);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: wide 4/16 -> 12/16 pair not detected once");
		end if;
		idle_clocks(2); snap;
		pulse(12, 4);
		pulse(4, 12);
		pulse(8, 8);
		settle;
		if cnt_leg /= c0_leg + 1 or cnt_str /= c0_str + 1 then
			errors := errors + 1; say("FAIL detail: inverted wide 12/16 -> 4/16 pair not detected once");
		end if;

		-- 9. Stray short glitch (4/16 -> 8/16): neither mode triggers
		idle_clocks(2); snap;
		pulse(4, 12);
		pulse(8, 8);
		settle;
		if cnt_leg /= c0_leg or cnt_str /= c0_str then
			errors := errors + 1; say("FAIL detail: stray 4/16 -> 8/16 glitch triggered ASSM");
		end if;

		-- 10. Self-generated ASSM looped back into strict detector
		prev_loop := tgl_loop;
		for i in 1 to 10000 loop
			wait until falling_edge(clk);
			exit when tgl_loop /= prev_loop;
		end loop;
		if tgl_loop = prev_loop then
			errors := errors + 1; say("FAIL detail: strict detector did not lock onto self-generated ASSM pair");
		end if;

		if errors = 0 then
			say("PASS tb_assm_pair: legacy and strict ASSM pair modes detect narrowed, widened, and inverted polarity pairs cleanly without double toggles");
		else
			say("FAIL tb_assm_pair: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
