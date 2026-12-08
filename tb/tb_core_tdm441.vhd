-- tb_core_tdm441.vhd: two full-config aes50_core (G_SUPPORT_44K1 true) at 44.1 kHz, master "01" <-> slave "00", over a
-- modelled cable (RMII crossed, sync pairs crossed). Each side sends TDM8 audio on lines 0..5 (every word: marker,
-- side, 16-bit frame counter, channel) and TDM aux on line 6 (page counter and index in every word, pages not
-- aligned to the TX blocks). The other side must play whole TDM frames, each word in its own slot, frames
-- consecutive, and complete consecutive aux pages. This covers the 44.1k TX ring (528-word blocks in 1024 words) end
-- to end. A 3 ms cable cut may cost one frame jump and one aux page jump per side, never a corrupt frame, and both
-- sides must play again after it.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_core_tdm441 is
end;

architecture sim of tb_core_tdm441 is
	constant HPPS		: natural := 11072;		-- half period of the 1024*fs PLL clock in ps (45.158 MHz)
	signal clk, clka	: std_logic := '0';
	signal rst			: std_logic := '1';
	type sl2_t is array (0 to 1) of std_logic;
	type d2_t is array (0 to 1) of std_logic_vector(1 downto 0);
	type v7_t is array (0 to 1) of std_logic_vector(6 downto 0);
	type n2_t is array (0 to 1) of natural;
	signal txen, a_tx, a_en, b_tx, b_en, a_rx, b_rx, crs, wclk, bclk, aok : sl2_t;
	signal txd, rxd		: d2_t;
	signal tin, tout	: v7_t;
	signal l1, l2, l1c, l2c, cut : std_logic := '0';
	signal corrupt, jumps : n2_t := (0, 0);
	signal good, auxpg, auxbad : n2_t := (0, 0);
	constant NF : natural := 11;		-- frames per 44.1k block
	constant NW : natural := 88;		-- aux words per 44.1k block
	procedure say(s : string) is variable l : line; begin write(l, s); writeline(output, l); end;
begin
	clk  <= not clk after 10 ns;
	clka <= not clka after HPPS * 1 ps;
	l1 <= a_tx(0) when a_en(0) = '1' else b_tx(1) when b_en(1) = '1' else '0';
	l2 <= b_tx(0) when b_en(0) = '1' else a_tx(1) when a_en(1) = '1' else '0';
	l1c <= l1 and not cut; l2c <= l2 and not cut;
	a_rx(0) <= l1c; b_rx(0) <= l2c; a_rx(1) <= l2c; b_rx(1) <= l1c;
	crs(0) <= txen(1) and not cut; rxd(0) <= txd(1);
	crs(1) <= txen(0) and not cut; rxd(1) <= txd(0);

	gen_side : for i in 0 to 1 generate
		constant MODE : std_logic_vector(1 downto 0) := std_logic_vector(to_unsigned(1 - i, 2));	-- "01" / "00"
	begin
		u_core : entity work.aes50_core
			generic map (G_SUPPORT_44K1 => true, G_SIM_ASSM_SAMPLES => 64)
			port map (
				clk50_i => clk, rst_i => rst, fs_mode_i => "00", sys_mode_i => MODE, tdm8_i2s_mode_i => '0',
				aux_tx_tdm_uart_select_i => '0',
				rmii_crs_dv_i => crs(i), rmii_rxd_i => rxd(i), rmii_tx_en_o => txen(i), rmii_txd_o => txd(i), phy_rst_n_o => open,
				aes50_clk_a_rx_i => a_rx(i), aes50_clk_a_tx_o => a_tx(i), aes50_clk_a_tx_en_o => a_en(i),
				aes50_clk_b_rx_i => b_rx(i), aes50_clk_b_tx_o => b_tx(i), aes50_clk_b_tx_en_o => b_en(i),
				clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open, pll_mult_value_o => open,
				pll_init_busy_i => '0', mclk_o => open, wclk_o => wclk(i), bclk_o => bclk(i),
				wclk_readback_i => wclk(i), bclk_readback_i => bclk(i), wclk_out_en_o => open, bclk_out_en_o => open,
				tdm_i => tin(i), tdm_o => tout(i), i2s_i => '0', i2s_o => open,
				aes_ok_o => aok(i), rx_blk_drop_o => open, rx_fec_corr_o => open, rx_fec_uncorr_o => open,
				dbg_o => open, uart_o => open, uart_i => '1',
				debug_out_signal_pulse_len_i => 500000, first_transmit_start_counter_48k_i => 0, first_transmit_start_counter_44k1_i => 0,
				wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
				mdix_timer_1ms_reference_i => 500, aes_clk_ok_counter_reference_i => 500,
				mult_clk625_48k_i => 8246337, mult_clk625_44k1_i => 7576322,
				uart_clks_per_bit_i => 16, uart_timeout_clks_i => 64, uart_overflow_o => open);

		-- TDM source + sink on this side (core is TDM master)
		process (bclk(i))
			type sh_t is array (0 to 6) of std_logic_vector(23 downto 0);
			variable sh : sh_t;
			variable pos : natural := 0;
			variable wprev : std_logic := '0';
			variable framed : boolean := false;
			variable frame : natural := 0;		-- source frame counter
			variable np, sl, bt, idx : natural;
			variable w : std_logic_vector(23 downto 0);
			variable fc, prevfc : integer := -1;
			variable started : boolean := false;
			variable allz, frm_bad : boolean;
			variable apage, aprev : integer := -1;
			variable astarted : boolean := false;
		begin
			if rising_edge(bclk(i)) then
				if wclk(i) = '1' and wprev = '0' then
					if framed then
						-- previous frame complete: evaluate sink
						if allz then
							null;						-- silence (no link yet / during the cut)
						elsif not frm_bad then
							if started and fc /= (prevfc + 1) mod 65536 then jumps(i) <= jumps(i) + 1; end if;
							started := true; prevfc := fc; good(i) <= good(i) + 1;
						else
							if started then corrupt(i) <= corrupt(i) + 1; end if;
						end if;
						frame := frame + 1;
					end if;
					pos := 0; framed := true; allz := true; frm_bad := false; fc := -1;
				else
					pos := (pos + 1) mod 256;
				end if;
				wprev := wclk(i);
				-- sink capture
				if framed then
					sl := pos / 32; bt := pos mod 32;
					if bt <= 23 then
						for k in 0 to 6 loop sh(k) := sh(k)(22 downto 0) & tout(i)(k); end loop;
					end if;
					if bt = 23 then
						for k in 0 to 5 loop
							w := sh(k);
							if is_x(w) then null;
							elsif w /= x"000000" then
								allz := false;
								if w(23) /= '1' or w(22) /= std_logic(to_unsigned(1 - i, 1)(0)) or to_integer(unsigned(w(5 downto 0))) /= k * 8 + sl then
									frm_bad := true;
								elsif fc = -1 then fc := to_integer(unsigned(w(21 downto 6)));
								elsif fc /= to_integer(unsigned(w(21 downto 6))) then frm_bad := true;
								end if;
							else
								frm_bad := true;	-- a zero word inside a non-zero frame (or zero frame, fixed below)
							end if;
						end loop;
						if allz then frm_bad := false; end if;
						-- aux line
						w := sh(6);
						if not is_x(w) and w(7) = '1' then
							idx := to_integer(unsigned(w(6 downto 0)));
							if to_integer(unsigned(w(14 downto 8))) /= idx then
								auxbad(i) <= auxbad(i) + 1;
							elsif idx = 0 then
								apage := to_integer(unsigned(w(23 downto 15)));
								if astarted and apage /= (aprev + 1) mod 512 then auxbad(i) <= auxbad(i) + 1; end if;
								astarted := true; aprev := apage; auxpg(i) <= auxpg(i) + 1;
							elsif apage /= to_integer(unsigned(w(23 downto 15))) then
								auxbad(i) <= auxbad(i) + 1;
							end if;
						end if;
					end if;
				end if;
				-- source: drive bit for the next position
				np := (pos + 1) mod 256;
				sl := np / 32; bt := np mod 32;
				for k in 0 to 5 loop
					if bt <= 23 then
						w := '1' & std_logic(to_unsigned(i, 1)(0)) & std_logic_vector(to_unsigned((frame + (pos + 1) / 256) mod 65536, 16)) &
							 std_logic_vector(to_unsigned(k * 8 + sl, 6));
						tin(i)(k) <= w(23 - bt) after 20 ns;
					else
						tin(i)(k) <= '0' after 20 ns;
					end if;
				end loop;
				-- aux: page per NF frames, idx = (frame mod NF)*8 + slot
				idx := ((frame + (pos + 1) / 256) mod NF) * 8 + sl;
				if bt <= 23 and idx < NW then
					w := std_logic_vector(to_unsigned(((frame + (pos + 1) / 256) / NF) mod 512, 9)) & std_logic_vector(to_unsigned(idx, 7)) &
						 '1' & std_logic_vector(to_unsigned(idx, 7));
					tin(i)(6) <= w(23 - bt) after 20 ns;
				else
					tin(i)(6) <= '0' after 20 ns;
				end if;
			end if;
		end process;
	end generate;

	process
		variable g0, a0 : n2_t;
		variable errors : natural := 0;
	begin
		wait for 200 ns; rst <= '0';
		wait for 6 ms;
		for i in 0 to 1 loop
			if good(i) < 50 then
				errors := errors + 1; say("FAIL detail: side " & integer'image(i) & " plays only " & integer'image(good(i)) & " good frames before the cut");
			end if;
		end loop;
		cut <= '1'; wait for 3 ms; cut <= '0';
		g0 := good; a0 := auxpg;
		wait for 8 ms;
		for i in 0 to 1 loop
			say("tb_core_tdm441: side " & integer'image(i) & ": good frames " & integer'image(good(i)) & " (" & integer'image(good(i) - g0(i)) &
				" after the cut), jumps " & integer'image(jumps(i)) & ", corrupt " & integer'image(corrupt(i)) & ", aux pages " &
				integer'image(auxpg(i)) & ", aux errors " & integer'image(auxbad(i)));
			if good(i) - g0(i) < 150 or auxpg(i) - a0(i) < 10 or corrupt(i) /= 0 or jumps(i) > 1 or auxbad(i) > 1 then
				errors := errors + 1;
				say("FAIL detail: side " & integer'image(i) & ": want >= 150 good frames and >= 10 aux pages after the cut, no corrupt frame, at most one frame jump and one aux error");
			end if;
		end loop;
		if errors = 0 then
			say("PASS tb_core_tdm441: aes50_core master <-> slave at 44.1k, TDM8 audio and TDM aux both ways: whole frames in order, every word in its slot, consecutive aux pages; back after a 3 ms cable cut");
		else
			say("FAIL tb_core_tdm441: " & integer'image(errors) & " errors");
		end if;
		std.env.stop; wait;
	end process;
end;
