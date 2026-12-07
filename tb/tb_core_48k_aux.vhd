-- tb_core_48k_aux.vhd: verifies aes50_core(G_SUPPORT_44K1 => false) with packed 48k aux RAMs:
-- 1) G_UART_AUX=true, G_TDM_AUX=true: multi-block UART stream across both RX/TX aux pages 0 & 1 and TDM RX line 6;
-- 2) G_UART_AUX=false, G_TDM_AUX=true (aux_tx_tdm_uart_select_i='0'): TDM line-6 TX aux words written across
--    all 4 packed pages (192x16 u_tx_aux_ram) and received bit-exact on TDM line 6 output.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_core_48k_aux is
end entity;

architecture sim of tb_core_48k_aux is
	constant N_BYTES	: natural := 160;		-- > 44 aux words -> exercises multiple blocks and both aux pages 0 & 1
	signal clk, clka	: std_logic := '0';
	signal rst			: std_logic := '1';

	signal sync_pin, a_en : std_logic;
	signal wclk, bclk	: std_logic;
	signal tdm_o		: std_logic_vector(6 downto 0);
	signal tx_en		: std_logic;
	signal txd			: std_logic_vector(1 downto 0);
	signal uart_in		: std_logic := '1';
	signal uart_out		: std_logic;
	signal aes_ok, ovf	: std_logic;

	signal rx_valid		: std_logic;
	signal rx_data		: std_logic_vector(7 downto 0);
	signal rx_count		: natural := 0;
	signal data_errors	: natural := 0;
	signal tdm_aux_cnt	: natural := 0;
	signal tdm_idx_err	: natural := 0;
	signal tdm_nonempty	: natural := 0;

	-- Second core: TDM-aux TX -> TDM-aux RX (aux_tx_tdm_uart_select_i = '0', packed 4-page u_tx_aux_ram)
	signal sync_pin_t, a_en_t, wclk_t, bclk_t, tx_en_t, aes_ok_t : std_logic;
	signal txd_t		: std_logic_vector(1 downto 0);
	signal tdm_i_t		: std_logic_vector(6 downto 0) := (others => '0');
	signal tdm_o_t		: std_logic_vector(6 downto 0);
	signal tdm_tx_words	: natural := 0;
	signal tdm_tx_err	: natural := 0;
	signal tdm_tx_blks	: natural := 0;

	function tdm_aux_pat(blk_id, idx : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned(blk_id mod 256, 8)) &
			   std_logic_vector(to_unsigned((idx * 5 + 3) mod 256, 8));
	end function;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;

	function byte_pat(i : natural) return natural is
	begin
		return (i * 37 + 11) mod 251;
	end function;
begin
	clk  <= not clk after 10 ns;
	clka <= not clka after 10.1725 ns;

	u_core : entity work.aes50_core
		generic map (
			G_SUPPORT_44K1 => false,
			G_UART_AUX => true,
			G_TDM_AUX => true,
			G_SIM_ASSM_SAMPLES => 64
		)
		port map (
			clk50_i => clk, rst_i => rst,
			fs_mode_i => "01", sys_mode_i => "01", tdm8_i2s_mode_i => '0',
			aux_tx_tdm_uart_select_i => '1',
			rmii_crs_dv_i => tx_en, rmii_rxd_i => txd,
			rmii_tx_en_o => tx_en, rmii_txd_o => txd, phy_rst_n_o => open,
			aes50_clk_a_rx_i => sync_pin, aes50_clk_a_tx_o => sync_pin, aes50_clk_a_tx_en_o => a_en,
			aes50_clk_b_rx_i => sync_pin, aes50_clk_b_tx_o => open, aes50_clk_b_tx_en_o => open,
			clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open, pll_mult_value_o => open,
			pll_init_busy_i => '0',
			mclk_o => open, wclk_o => wclk, bclk_o => bclk, wclk_readback_i => wclk, bclk_readback_i => bclk,
			wclk_out_en_o => open, bclk_out_en_o => open,
			tdm_i => (others => '0'), tdm_o => tdm_o,
			i2s_i => '0', i2s_o => open,
			aes_ok_o => aes_ok, rx_blk_drop_o => open, rx_fec_corr_o => open, rx_fec_uncorr_o => open,
			dbg_o => open, uart_o => uart_out, uart_i => uart_in,
			debug_out_signal_pulse_len_i => 500000,
			first_transmit_start_counter_48k_i => 0, first_transmit_start_counter_44k1_i => 0,
			wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_reference_i => 500, aes_clk_ok_counter_reference_i => 500,
			mult_clk625_48k_i => 8246337, mult_clk625_44k1_i => 7576322,
			uart_clks_per_bit_i => 16, uart_timeout_clks_i => 64,
			uart_overflow_o => ovf
		);

	u_uart_rx : entity work.aes50_uart_rx
		port map (clk_i => clk, rx_i => uart_out, clks_per_bit_i => 16, valid_o => rx_valid, data_o => rx_data);

	-- Check UART output byte sequence
	process (clk) begin
		if rising_edge(clk) then
			if rx_valid = '1' then
				if rx_count >= N_BYTES or to_integer(unsigned(rx_data)) /= byte_pat(rx_count) then
					data_errors <= data_errors + 1;
					say("FAIL detail: UART byte " & integer'image(rx_count) & " got 0x" & to_hstring(rx_data));
				end if;
				rx_count <= rx_count + 1;
			end if;
		end if;
	end process;

	u_core_tdm_aux : entity work.aes50_core
		generic map (
			G_SUPPORT_44K1 => false,
			G_UART_AUX => false,
			G_TDM_AUX => true,
			G_SIM_ASSM_SAMPLES => 64
		)
		port map (
			clk50_i => clk, rst_i => rst,
			fs_mode_i => "01", sys_mode_i => "01", tdm8_i2s_mode_i => '0',
			aux_tx_tdm_uart_select_i => '0',
			rmii_crs_dv_i => tx_en_t, rmii_rxd_i => txd_t,
			rmii_tx_en_o => tx_en_t, rmii_txd_o => txd_t, phy_rst_n_o => open,
			aes50_clk_a_rx_i => sync_pin_t, aes50_clk_a_tx_o => sync_pin_t, aes50_clk_a_tx_en_o => a_en_t,
			aes50_clk_b_rx_i => sync_pin_t, aes50_clk_b_tx_o => open, aes50_clk_b_tx_en_o => open,
			clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open, pll_mult_value_o => open,
			pll_init_busy_i => '0',
			mclk_o => open, wclk_o => wclk_t, bclk_o => bclk_t, wclk_readback_i => wclk_t, bclk_readback_i => bclk_t,
			wclk_out_en_o => open, bclk_out_en_o => open,
			tdm_i => tdm_i_t, tdm_o => tdm_o_t,
			i2s_i => '0', i2s_o => open,
			aes_ok_o => aes_ok_t, rx_blk_drop_o => open, rx_fec_corr_o => open, rx_fec_uncorr_o => open,
			dbg_o => open, uart_o => open, uart_i => '1',
			debug_out_signal_pulse_len_i => 500000,
			first_transmit_start_counter_48k_i => 0, first_transmit_start_counter_44k1_i => 0,
			wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_reference_i => 500, aes_clk_ok_counter_reference_i => 500,
			mult_clk625_48k_i => 8246337, mult_clk625_44k1_i => 7576322,
			uart_clks_per_bit_i => 16, uart_timeout_clks_i => 64,
			uart_overflow_o => open
		);

	-- Drive TDM line-6 TX aux words (24-bit: word16 & valid='1' & idx7) on falling_edge(bclk_t)
	process (bclk_t)
		variable wprev_f	: std_logic := '0';
		variable armed		: boolean := false;
		variable sl_in_blk	: natural := 0;
		variable bt			: natural := 0;
		variable blk_tx		: natural := 1;
		variable w24		: std_logic_vector(23 downto 0) := (others => '0');
	begin
		if falling_edge(bclk_t) then
			if rst = '1' then
				wprev_f := '0'; armed := false; sl_in_blk := 0; bt := 0; blk_tx := 1;
				tdm_i_t(6) <= '0';
			else
				if wclk_t = '1' and wprev_f = '0' then
					if aes_ok_t = '1' and not armed then
						armed := true;
						sl_in_blk := 0;
					elsif armed then
						if sl_in_blk = 47 then
							sl_in_blk := 0;
							blk_tx := blk_tx + 1;
						else
							sl_in_blk := sl_in_blk + 1;
						end if;
					end if;
					bt := 0;
				elsif armed then
					if (bt mod 32) = 31 then
						if sl_in_blk = 47 then
							sl_in_blk := 0;
							blk_tx := blk_tx + 1;
						else
							sl_in_blk := sl_in_blk + 1;
						end if;
						bt := 0;
					else
						bt := bt + 1;
					end if;
				end if;
				wprev_f := wclk_t;
				if armed and bt <= 23 and sl_in_blk < 44 then
					w24 := tdm_aux_pat(blk_tx, sl_in_blk) & '1' & std_logic_vector(to_unsigned(sl_in_blk, 7));
					tdm_i_t(6) <= w24(23 - bt);
				else
					tdm_i_t(6) <= '0';
				end if;
			end if;
		end if;
	end process;

	-- Monitor TDM line-6 RX output on u_core_tdm_aux
	process (bclk_t)
		variable wprev		: std_logic := '0';
		variable framed		: boolean := false;
		variable pos		: natural := 0;
		variable sl, bt		: natural;
		variable sh			: std_logic_vector(23 downto 0) := (others => '0');
		variable idx		: natural;
		variable exp_idx	: natural := 0;
		variable exp_blk	: natural := 0;
		variable got_blk	: boolean := false;
	begin
		if rising_edge(bclk_t) then
			if wclk_t = '1' and wprev = '0' then
				pos := 0; framed := true;
			end if;
			wprev := wclk_t;
			if framed then
				sl := pos / 32; bt := pos mod 32;
				if bt <= 23 then
					sh := sh(22 downto 0) & tdm_o_t(6);
				end if;
				if bt = 23 and sl <= 7 and not is_x(sh) and sh(7) = '1' then
					idx := to_integer(unsigned(sh(6 downto 0)));
					if idx >= 44 then
						tdm_tx_err <= tdm_tx_err + 1;
					elsif sh(23 downto 8) /= x"0000" then
						if not got_blk then
							got_blk := true;
							exp_blk := to_integer(unsigned(sh(23 downto 16)));
							exp_idx := 0;
						end if;
						if idx /= exp_idx or sh(23 downto 8) /= tdm_aux_pat(exp_blk, exp_idx) then
							tdm_tx_err <= tdm_tx_err + 1;
							if tdm_tx_err < 5 then
								say("FAIL detail: TDM aux TX mismatch got idx=" & integer'image(idx) &
									" val=0x" & to_hstring(sh(23 downto 8)) & " want idx=" & integer'image(exp_idx) &
									" blk=" & integer'image(exp_blk));
							end if;
						end if;
						tdm_tx_words <= tdm_tx_words + 1;
						if exp_idx = 43 then
							exp_idx := 0;
							exp_blk := (exp_blk + 1) mod 256;
							tdm_tx_blks <= tdm_tx_blks + 1;
						else
							exp_idx := exp_idx + 1;
						end if;
					end if;
				end if;
				pos := pos + 1;
			end if;
		end if;
	end process;

	-- Monitor TDM line 6 (valid bit 7, index 6..0)
	process (bclk)
		variable wprev	: std_logic := '0';
		variable framed	: boolean := false;
		variable pos	: natural := 0;
		variable sl, bt	: natural;
		variable sh		: std_logic_vector(23 downto 0) := (others => '0');
		variable idx	: natural;
	begin
		if rising_edge(bclk) then
			if wclk = '1' and wprev = '0' then
				pos := 0; framed := true;
			end if;
			wprev := wclk;
			if framed then
				sl := pos / 32; bt := pos mod 32;
				if bt <= 23 then
					sh := sh(22 downto 0) & tdm_o(6);
				end if;
				if bt = 23 and sl <= 7 and not is_x(sh) and sh(7) = '1' then
					idx := to_integer(unsigned(sh(6 downto 0)));
					if idx >= 44 then
						tdm_idx_err <= tdm_idx_err + 1;
					else
						tdm_aux_cnt <= tdm_aux_cnt + 1;
						if sh(23 downto 8) /= x"0000" then
							tdm_nonempty <= tdm_nonempty + 1;
						end if;
					end if;
				end if;
				pos := pos + 1;
			end if;
		end if;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		variable b : std_logic_vector(7 downto 0);
	begin
		clocks(10); rst <= '0';
		wait until aes_ok = '1';
		wait for 300 us;

		for i in 0 to N_BYTES - 1 loop
			b := std_logic_vector(to_unsigned(byte_pat(i), 8));
			uart_in <= '0'; clocks(16);
			for k in 0 to 7 loop
				uart_in <= b(k); clocks(16);
			end loop;
			uart_in <= '1'; clocks(16);
			if (i mod 32) = 31 then
				clocks(120);		-- periodic UART idle flush across blocks/pages
			end if;
		end loop;

		wait for 4 ms;
		if data_errors /= 0 or rx_count /= N_BYTES or ovf = '1' or
		   tdm_idx_err /= 0 or tdm_aux_cnt < 88 or tdm_nonempty = 0 or
		   tdm_tx_err /= 0 or tdm_tx_blks < 5 or tdm_tx_words < 220 then
			say("FAIL tb_core_48k_aux: rx=" & integer'image(rx_count) & "/" & integer'image(N_BYTES) &
				" data_err=" & integer'image(data_errors) & " ovf=" & std_logic'image(ovf) &
				" tdm_aux=" & integer'image(tdm_aux_cnt) & " tdm_nonempty=" & integer'image(tdm_nonempty) &
				" tdm_idx_err=" & integer'image(tdm_idx_err) &
				" tdm_tx_blks=" & integer'image(tdm_tx_blks) & " tdm_tx_words=" & integer'image(tdm_tx_words) &
				" tdm_tx_err=" & integer'image(tdm_tx_err));
		else
			say("PASS tb_core_48k_aux: G_SUPPORT_44K1=false (96x16 & 192x16 aux RAMs) delivered " &
				integer'image(rx_count) & " UART bytes bit-exact, " & integer'image(tdm_aux_cnt) &
				" TDM RX aux words, and " & integer'image(tdm_tx_blks) & " blocks (" &
				integer'image(tdm_tx_words) & " words) over TDM aux TX");
		end if;
		std.env.stop;
		wait;
	end process;

	process begin wait for 15 ms; assert false report "tb_core_48k_aux timeout" severity failure; end process;
end architecture;
