-- tb_core_modes.vhd: aes50_core in I2S mode and in the slave clock modes, end to end.
-- Core M (sys_mode "01", AES50 master) and core S (sys_mode "00", AES50 slave), both tdm8_i2s_mode_i = '1', over a
-- modelled cable (RMII crossed, sync pairs crossed, half-duplex: a pair carries whichever side drives it). Each side
-- plays a constant stereo pair into i2s_i (M: L 5A3C96 / R 0F1E2D, S: L A5C369 / R F0E1D2):
--  * the far side's i2s_o must give back exactly that pair, frame after frame, once it has started;
--  * on the wire (a deframer on each direction) every good block carries it on channels 0 / 1 in all 6 samples,
--    once started, and zeros on channels 2..47 always (the framer mutes them in I2S mode).
-- Clock pins and PLL reference, per mode: "01": WCLK/BCLK driven, PLL from the 6.25 MHz clock at the 48k ratio;
-- "00": WCLK/BCLK driven, PLL from the received sync clock, x16; "10" (TDM/I2S slave, cores T and I without audio):
-- WCLK/BCLK not driven, PLL from the BCLK pin, x4 in TDM and x16 in I2S. G_SIM_ASSM_SAMPLES = 64 keeps it short.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_core_modes is
end entity;

architecture sim of tb_core_modes is
	constant MULT_X4	: natural := 4194304;
	constant MULT_X16	: natural := 16777216;
	constant MULT_48K	: natural := 8246337;
	type pair_t is array (0 to 1) of std_logic_vector(23 downto 0);
	type pairs_t is array (0 to 1) of pair_t;
	constant PLAY		: pairs_t := ((x"5A3C96", x"0F1E2D"), (x"A5C369", x"F0E1D2"));	-- side 0 = M, 1 = S

	signal clk, clka	: std_logic := '0';
	signal rst			: std_logic := '1';
	signal bclk_ext		: std_logic := '0';		-- external BCLK for the "10" cores

	type sl2_t is array (0 to 1) of std_logic;
	type d2_t is array (0 to 1) of std_logic_vector(1 downto 0);
	type n2_t is array (0 to 1) of natural;
	signal txen, a_tx, a_en, b_tx, b_en, a_rx, b_rx, crs, wclk, bclk, i2s_in, i2s_out, wen, ben, cpll, aok : sl2_t;
	signal txd, rxd		: d2_t;
	signal mult			: n2_t;
	signal l1, l2		: std_logic;
	signal s_in			: std_logic;		-- the pair S receives the sync clock on (B with MDI, A with MDI-X)
	-- results, one element per side (written by that side's processes only)
	signal i2s_good, i2s_bad, blk_good, blk_bad, mute_bad : n2_t := (0, 0);
	signal t_wclk, t_bclk, t_cpll, i_wclk, i_bclk, i_cpll : std_logic;
	signal t_mult, i_mult : natural;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk  <= not clk after 10 ns;			-- 50 MHz
	clka <= not clka after 10.1725 ns;		-- 49.152 MHz, the PLL of both sides (locked to the same reference)
	bclk_ext <= not bclk_ext after 162.76 ns;	-- 3.072 MHz

	-- cable: side 0 = M, side 1 = S
	l1 <= a_tx(0) when a_en(0) = '1' else b_tx(1) when b_en(1) = '1' else '0';
	l2 <= b_tx(0) when b_en(0) = '1' else a_tx(1) when a_en(1) = '1' else '0';
	a_rx(0) <= l1; b_rx(0) <= l2; a_rx(1) <= l2; b_rx(1) <= l1;
	s_in <= l1 when a_en(1) = '1' else l2;
	crs(0) <= txen(1); rxd(0) <= txd(1);
	crs(1) <= txen(0); rxd(1) <= txd(0);

	gen_side : for i in 0 to 1 generate
		constant MODE : std_logic_vector(1 downto 0) := std_logic_vector(to_unsigned(1 - i, 2));	-- M "01", S "00"
		type ram_t is array (0 to 511) of std_logic_vector(23 downto 0);
		signal ram			: ram_t := (others => (others => '0'));
		signal mwe, bdone, bok : std_logic;
		signal maddr, bbase	: unsigned(8 downto 0);
		signal mdata		: std_logic_vector(23 downto 0);
	begin
		u_core : entity work.aes50_core
			generic map (G_SUPPORT_44K1 => false, G_SIM_ASSM_SAMPLES => 64)
			port map (
				clk50_i => clk, rst_i => rst,
				fs_mode_i => "01", sys_mode_i => MODE, tdm8_i2s_mode_i => '1',
				aux_tx_tdm_uart_select_i => '1',
				rmii_crs_dv_i => crs(i), rmii_rxd_i => rxd(i),
				rmii_tx_en_o => txen(i), rmii_txd_o => txd(i), phy_rst_n_o => open,
				aes50_clk_a_rx_i => a_rx(i), aes50_clk_a_tx_o => a_tx(i), aes50_clk_a_tx_en_o => a_en(i),
				aes50_clk_b_rx_i => b_rx(i), aes50_clk_b_tx_o => b_tx(i), aes50_clk_b_tx_en_o => b_en(i),
				clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => cpll(i), pll_mult_value_o => mult(i),
				pll_init_busy_i => '0',
				mclk_o => open, wclk_o => wclk(i), bclk_o => bclk(i), wclk_readback_i => wclk(i), bclk_readback_i => bclk(i),
				wclk_out_en_o => wen(i), bclk_out_en_o => ben(i),
				tdm_i => (others => '0'), tdm_o => open,
				i2s_i => i2s_in(i), i2s_o => i2s_out(i),
				aes_ok_o => aok(i), rx_blk_drop_o => open, rx_fec_corr_o => open, rx_fec_uncorr_o => open,
				dbg_o => open, uart_o => open, uart_i => '1',
				debug_out_signal_pulse_len_i => 500000,
				first_transmit_start_counter_48k_i => 0, first_transmit_start_counter_44k1_i => 0,
				wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
				mdix_timer_1ms_reference_i => 500, aes_clk_ok_counter_reference_i => 500,
				mult_clk625_48k_i => MULT_48K, mult_clk625_44k1_i => 7576322,
				uart_clks_per_bit_i => 16, uart_timeout_clks_i => 64, uart_overflow_o => open);

		-- I2S in: the serdes samples on rising BCLK; the first rising edge that sees WCLK low takes the last bit of
		-- the right slot, the next one the MSB of the left slot. k counts rising edges since that edge; after
		-- edge k the bit for slot position k is put out (sampled at edge k + 1).
		-- I2S out: the bit of position p is on i2s_o at edge p + 1.
		process (bclk(i))
			variable wprev		: std_logic := '1';
			variable k			: natural := 0;
			variable lo, ro		: std_logic_vector(23 downto 0);
			variable started	: boolean := false;
			variable want		: pair_t;
		begin
			if rising_edge(bclk(i)) then
				want := PLAY(1 - i);
				if wclk(i) = '0' and wprev = '1' then
					-- a whole frame was captured: check it
					if lo = want(0) and ro = want(1) then
						started := true;
						i2s_good(i) <= i2s_good(i) + 1;
					elsif started then
						i2s_bad(i) <= i2s_bad(i) + 1;
					end if;
					k := 0;
				else
					k := k + 1;
				end if;
				wprev := wclk(i);
				if k >= 1 and k <= 24 then lo := lo(22 downto 0) & i2s_out(i); end if;
				if k >= 33 and k <= 56 then ro := ro(22 downto 0) & i2s_out(i); end if;
				if k <= 23 then
					i2s_in(i) <= PLAY(i)(0)(23 - k) after 20 ns;
				elsif k >= 32 and k <= 55 then
					i2s_in(i) <= PLAY(i)(1)(55 - k) after 20 ns;
				else
					i2s_in(i) <= '0' after 20 ns;
				end if;
			end if;
		end process;

		-- the wire from this side, seen by a monitor deframer
		u_mon : entity work.aes50_rx_deframer
			generic map (G_AW => 9)
			port map (clk_i => clk, rst_i => rst, fs48_i => '1', rmii_crs_dv_i => txen(i), rmii_rxd_i => txd(i),
					  ram_we_o => mwe, ram_addr_o => maddr, ram_data_o => mdata,
					  aux_we_o => open, aux_addr_o => open, aux_data_o => open,
					  blk_done_o => bdone, blk_base_o => bbase, blk_page_o => open, blk_ok_o => bok, blk_assm_o => open,
					  frame_ok_o => open, frame_err_o => open, fmt_valid_o => open, fmt_bad_o => open, fmt_o => open,
					  sync_o => open);
		process (clk)
			variable started	: boolean := false;
			variable match, muted : boolean;
			variable x			: std_logic_vector(23 downto 0);
		begin
			if rising_edge(clk) then
				if mwe = '1' then ram(to_integer(maddr)) <= mdata; end if;
				if bdone = '1' and bok = '1' then
					match := true; muted := true;
					for s in 0 to 5 loop
						for ch in 0 to 47 loop
							x := ram(to_integer(bbase + to_unsigned(48 * s + ch, 9)));
							if ch < 2 then
								if x /= PLAY(i)(ch) then match := false; end if;
							elsif x /= x"000000" then
								muted := false;
							end if;
						end loop;
					end loop;
					if not muted then mute_bad(i) <= mute_bad(i) + 1; end if;
					if match then
						started := true;
						blk_good(i) <= blk_good(i) + 1;
					elsif started then
						blk_bad(i) <= blk_bad(i) + 1;
					end if;
				end if;
			end if;
		end process;
	end generate;

	-- "10" cores: TDM (T) and I2S (I), clock pins and PLL reference only
	u_t : entity work.aes50_core
		port map (
			clk50_i => clk, rst_i => rst, fs_mode_i => "01", sys_mode_i => "10", tdm8_i2s_mode_i => '0',
			aux_tx_tdm_uart_select_i => '1', rmii_crs_dv_i => '0', rmii_rxd_i => "00",
			rmii_tx_en_o => open, rmii_txd_o => open, phy_rst_n_o => open,
			aes50_clk_a_rx_i => '0', aes50_clk_a_tx_o => open, aes50_clk_a_tx_en_o => open,
			aes50_clk_b_rx_i => '0', aes50_clk_b_tx_o => open, aes50_clk_b_tx_en_o => open,
			clk_1024xfs_from_pll_i => '0', pll_lock_n_i => '0', clk_to_pll_o => t_cpll, pll_mult_value_o => t_mult,
			pll_init_busy_i => '0', mclk_o => open, wclk_o => open, bclk_o => open,
			wclk_readback_i => '0', bclk_readback_i => bclk_ext, wclk_out_en_o => t_wclk, bclk_out_en_o => t_bclk,
			tdm_i => (others => '0'), tdm_o => open, i2s_i => '0', i2s_o => open,
			aes_ok_o => open, dbg_o => open, uart_o => open, uart_i => '1',
			debug_out_signal_pulse_len_i => 500000, first_transmit_start_counter_48k_i => 0,
			first_transmit_start_counter_44k1_i => 0, wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_reference_i => 500, aes_clk_ok_counter_reference_i => 500,
			mult_clk625_48k_i => MULT_48K, mult_clk625_44k1_i => 7576322, uart_clks_per_bit_i => 16,
			uart_timeout_clks_i => 64);
	u_i : entity work.aes50_core
		port map (
			clk50_i => clk, rst_i => rst, fs_mode_i => "01", sys_mode_i => "10", tdm8_i2s_mode_i => '1',
			aux_tx_tdm_uart_select_i => '1', rmii_crs_dv_i => '0', rmii_rxd_i => "00",
			rmii_tx_en_o => open, rmii_txd_o => open, phy_rst_n_o => open,
			aes50_clk_a_rx_i => '0', aes50_clk_a_tx_o => open, aes50_clk_a_tx_en_o => open,
			aes50_clk_b_rx_i => '0', aes50_clk_b_tx_o => open, aes50_clk_b_tx_en_o => open,
			clk_1024xfs_from_pll_i => '0', pll_lock_n_i => '0', clk_to_pll_o => i_cpll, pll_mult_value_o => i_mult,
			pll_init_busy_i => '0', mclk_o => open, wclk_o => open, bclk_o => open,
			wclk_readback_i => '0', bclk_readback_i => bclk_ext, wclk_out_en_o => i_wclk, bclk_out_en_o => i_bclk,
			tdm_i => (others => '0'), tdm_o => open, i2s_i => '0', i2s_o => open,
			aes_ok_o => open, dbg_o => open, uart_o => open, uart_i => '1',
			debug_out_signal_pulse_len_i => 500000, first_transmit_start_counter_48k_i => 0,
			first_transmit_start_counter_44k1_i => 0, wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_reference_i => 500, aes_clk_ok_counter_reference_i => 500,
			mult_clk625_48k_i => MULT_48K, mult_clk625_44k1_i => 7576322, uart_clks_per_bit_i => 16,
			uart_timeout_clks_i => 64);

	process
		variable errors : natural := 0;
		procedure check(c : boolean; what : string) is
		begin
			if not c then errors := errors + 1; say("FAIL detail: " & what); end if;
		end procedure;
		-- the PLL reference pin must follow the given source for a while
		procedure follows(signal p, src : std_logic; what : string) is
			variable bad : natural := 0;
		begin
			for n in 1 to 200 loop
				wait until clk'event and clk = '1';
				if p /= src then bad := bad + 1; end if;
			end loop;
			check(bad = 0, what & ": clk_to_pll_o does not follow its source (" & integer'image(bad) & " of 200 clocks)");
		end procedure;
		variable t0 : time;
	begin
		wait for 200 ns;
		rst <= '0';
		t0 := now;
		while not (i2s_good(0) >= 60 and i2s_good(1) >= 60 and blk_good(0) >= 10 and blk_good(1) >= 10) and now - t0 < 30 ms loop
			wait for 100 us;
		end loop;
		say("tb_core_modes: after " & integer'image((now - t0) / 1 us) & " us: I2S frames right at M " & integer'image(i2s_good(0)) &
			", at S " & integer'image(i2s_good(1)) & "; wire blocks right M->S " & integer'image(blk_good(0)) & ", S->M " & integer'image(blk_good(1)));
		for i in 0 to 1 loop
			check(i2s_good(i) >= 60 and i2s_good(1 - i) >= 60, "I2S audio did not come through both ways");
			check(i2s_bad(i) = 0, "side " & integer'image(i) & ": " & integer'image(i2s_bad(i)) & " wrong I2S frames after the first right one");
			check(blk_good(i) >= 10, "side " & integer'image(i) & ": only " & integer'image(blk_good(i)) & " wire blocks with its pair on channels 0 / 1");
			check(blk_bad(i) = 0, "side " & integer'image(i) & ": " & integer'image(blk_bad(i)) & " wrong wire blocks after the first right one");
			check(mute_bad(i) = 0, "side " & integer'image(i) & ": " & integer'image(mute_bad(i)) & " wire blocks with sound on channels 2..47");
		end loop;
		-- clock pins and PLL reference
		check(wen(0) = '1' and ben(0) = '1' and wen(1) = '1' and ben(1) = '1', "modes 01 / 00 must drive WCLK and BCLK");
		check(mult(0) = MULT_48K, "mode 01: PLL ratio " & integer'image(mult(0)));
		check(mult(1) = MULT_X16, "mode 00: PLL ratio " & integer'image(mult(1)));
		follows(cpll(1), s_in, "mode 00 (the received sync clock)");
		check(t_wclk = '0' and t_bclk = '0' and i_wclk = '0' and i_bclk = '0', "mode 10 must not drive WCLK / BCLK");
		check(t_mult = MULT_X4, "mode 10 TDM: PLL ratio " & integer'image(t_mult));
		check(i_mult = MULT_X16, "mode 10 I2S: PLL ratio " & integer'image(i_mult));
		follows(t_cpll, bclk_ext, "mode 10 TDM");
		follows(i_cpll, bclk_ext, "mode 10 I2S");
		if errors = 0 then
			say("PASS tb_core_modes: aes50_core master (01) <-> slave (00) in I2S mode: both stereo pairs bit-exact through, channels 2..47 muted on the wire; clock pins and PLL reference / ratio right in modes 01, 00 and 10 (TDM and I2S)");
		else
			say("FAIL tb_core_modes: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
