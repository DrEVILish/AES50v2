-- tb_par_fec.vhd: end-to-end aes50_par_core(G_FEC_ENABLE => true) loopback at 48 kHz with
-- periodic 1-bit wire fault injection on the RMII path (A -> B). Verifies that SECDED FEC
-- recovers corrupted frames with rx_fec_corr_o pulsing, rx_fec_uncorr_o = 0, rx_block_drop_o = 0,
-- and bit-exact consecutive audio periods and aux words delivered through aes50_par_core.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_par_fec is
end entity;

architecture sim of tb_par_fec is
	constant ASSM_FR	: natural := 64;
	signal clk			: std_logic := '0';
	signal clka			: std_logic := '0';
	signal rst			: std_logic := '1';

	-- A (master) -> B (slave) signals
	signal a_txen, b_txen	: std_logic;
	signal a_txd, b_txd		: std_logic_vector(1 downto 0);
	signal a_atx, a_aen, a_btx, a_ben : std_logic;
	signal b_atx, b_aen, b_btx, b_ben : std_logic;
	signal l1, l2			: std_logic;
	signal b_rxd			: std_logic_vector(1 downto 0);

	-- A producer
	signal a_tick, a_areq	: std_logic;
	signal a_pwe, a_pawe	: std_logic := '0';
	signal a_pch			: std_logic_vector(5 downto 0) := (others => '0');
	signal a_ps				: std_logic_vector(23 downto 0) := (others => '0');
	signal a_pad			: std_logic_vector(15 downto 0) := (others => '0');

	-- B consumer & FEC status
	signal b_ov, b_oph		: std_logic;
	signal b_och			: std_logic_vector(5 downto 0);
	signal b_os				: std_logic_vector(23 downto 0);
	signal b_acnt			: unsigned(5 downto 0);
	signal b_arf, b_ard_en	: std_logic := '0';
	signal b_ard			: std_logic_vector(15 downto 0);
	signal b_fec_corr, b_fec_uncorr, b_blk_drop, b_blk_ok : std_logic;
	signal b_ok				: std_logic;

	-- Wire fault injector on A -> B RMII
	signal inject_en		: std_logic := '0';
	signal fec_corr_cnt		: natural := 0;
	signal fec_uncorr_cnt	: natural := 0;
	signal blk_drop_cnt		: natural := 0;
	signal good_periods		: natural := 0;
	signal good_aux_blks	: natural := 0;
	signal data_errors		: natural := 0;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk  <= not clk after 10 ns;			-- 50 MHz
	clka <= not clka after 10.1725 ns;		-- 49.152 MHz

	l1 <= a_atx when a_aen = '1' else b_btx when b_ben = '1' else '0';
	l2 <= a_btx when a_ben = '1' else b_atx when b_aen = '1' else '0';

	-- Inject a single-bit flip at dibit 600 of every 2nd frame once inject_en = '1'
	process (clk)
		variable in_frm	: boolean := false;
		variable dib	: natural := 0;
		variable fnum	: natural := 0;
	begin
		if rising_edge(clk) then
			if a_txen = '1' then
				if not in_frm then
					in_frm := true;
					dib := 0;
					fnum := fnum + 1;
				else
					dib := dib + 1;
				end if;
			else
				in_frm := false;
			end if;
			if inject_en = '1' and in_frm and (fnum mod 2 = 0) and dib = 600 then
				b_rxd <= a_txd xor "01";
			else
				b_rxd <= a_txd;
			end if;
		end if;
	end process;

	-- Delay b_crs by 1 cycle to stay aligned with registered b_rxd
	u_a : entity work.aes50_par_core
		generic map (G_ASSM_INIT => (ASSM_FR - 20) * 64, G_ASSM_FRAMES => ASSM_FR, G_CLK_OK_REF => 5000, G_FEC_ENABLE => true)
		port map (
			clk50_i => clk, rst_i => rst, fs96_i => '0', sys_mode_i => "01",
			rmii_crs_dv_i => b_txen, rmii_rxd_i => b_txd, rmii_tx_en_o => a_txen, rmii_txd_o => a_txd, phy_rst_n_o => open,
			aes50_clk_a_rx_i => l1, aes50_clk_a_tx_o => a_atx, aes50_clk_a_tx_en_o => a_aen,
			aes50_clk_b_rx_i => l2, aes50_clk_b_tx_o => a_btx, aes50_clk_b_tx_en_o => a_ben,
			clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open,
			sample_tick_o => a_tick, par_in_we_i => a_pwe, par_in_ch_i => a_pch, par_in_sample_i => a_ps,
			par_out_valid_o => open, par_out_ch_o => open, par_out_phase_o => open, par_out_sample_o => open,
			aux_tx_req_o => a_areq, aux_tx_we_i => a_pawe, aux_tx_data_i => a_pad,
			aux_rx_count_o => open, aux_rx_rd_i => '0', aux_rx_data_o => open, aux_rx_first_o => open,
			aes_ok_o => open, rx_ok_o => open, tx_started_o => open, tx_frame_o => open,
			rx_frame_ok_o => open, rx_frame_err_o => open, rx_fec_corr_o => open, rx_fec_uncorr_o => open,
			rx_block_o => open, rx_block_drop_o => open, rx_assm_o => open,
			fmt_valid_o => open, fmt_bad_o => open, fmt_o => open
		);

	block_b : block
		signal a_txen_d : std_logic := '0';
	begin
		process (clk) begin
			if rising_edge(clk) then a_txen_d <= a_txen; end if;
		end process;
		u_b : entity work.aes50_par_core
			generic map (G_ASSM_INIT => (ASSM_FR - 20) * 64, G_ASSM_FRAMES => ASSM_FR, G_CLK_OK_REF => 5000, G_FEC_ENABLE => true)
			port map (
				clk50_i => clk, rst_i => rst, fs96_i => '0', sys_mode_i => "00",
				rmii_crs_dv_i => a_txen_d, rmii_rxd_i => b_rxd, rmii_tx_en_o => b_txen, rmii_txd_o => b_txd, phy_rst_n_o => open,
				aes50_clk_a_rx_i => l2, aes50_clk_a_tx_o => b_atx, aes50_clk_a_tx_en_o => b_aen,
				aes50_clk_b_rx_i => l1, aes50_clk_b_tx_o => b_btx, aes50_clk_b_tx_en_o => b_ben,
				clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open,
				sample_tick_o => open, par_in_we_i => '0', par_in_ch_i => (others => '0'), par_in_sample_i => (others => '0'),
				par_out_valid_o => b_ov, par_out_ch_o => b_och, par_out_phase_o => b_oph, par_out_sample_o => b_os,
				aux_tx_req_o => open, aux_tx_we_i => '0', aux_tx_data_i => (others => '0'),
				aux_rx_count_o => b_acnt, aux_rx_rd_i => b_ard_en, aux_rx_data_o => b_ard, aux_rx_first_o => b_arf,
				aes_ok_o => b_ok, rx_ok_o => open, tx_started_o => open, tx_frame_o => open,
				rx_frame_ok_o => open, rx_frame_err_o => open, rx_fec_corr_o => b_fec_corr, rx_fec_uncorr_o => b_fec_uncorr,
				rx_block_o => b_blk_ok, rx_block_drop_o => b_blk_drop, rx_assm_o => open,
				fmt_valid_o => open, fmt_bad_o => open, fmt_o => open
			);
	end block;

	-- A producer: 48 channels per sample_tick + 44 aux words per aux_tx_req
	process (clk)
		variable ch		: natural := 48;
		variable per	: natural := 0;
		variable aj		: natural := 44;
		variable aw		: unsigned(15 downto 0) := x"1000";
	begin
		if rising_edge(clk) then
			a_pwe <= '0'; a_pawe <= '0';
			if rst = '1' then
				ch := 48; per := 0; aj := 44; aw := x"1000";
			else
				if a_tick = '1' then
					ch := 0; per := per + 1;
				end if;
				if ch < 48 then
					a_pwe <= '1';
					a_pch <= std_logic_vector(to_unsigned(ch, 6));
					a_ps  <= x"A" & std_logic_vector(to_unsigned(per mod 16384, 14)) & std_logic_vector(to_unsigned(ch, 6));
					ch := ch + 1;
				end if;
				if a_areq = '1' then aj := 0; end if;
				if aj < 44 then
					a_pawe <= '1';
					a_pad  <= std_logic_vector(aw);
					aw := aw + 1;
					aj := aj + 1;
				end if;
			end if;
		end if;
	end process;

	-- B checker: verify consecutive audio periods, consecutive aux words, and FEC counters
	process (clk)
		variable exp_per	: integer := -1;
		variable exp_ch		: natural := 0;
		variable got_per	: natural;
		variable rd_ph		: natural range 0 to 3 := 0;
		variable exp_aw		: unsigned(15 downto 0) := x"1000";
		variable aux_synced	: boolean := false;
		variable aux_cnt_blk: natural := 0;
	begin
		if rising_edge(clk) then
			b_ard_en <= '0';
			if rst = '1' then
				exp_per := -1; exp_ch := 0; rd_ph := 0; aux_synced := false; aux_cnt_blk := 0;
			else
				if b_fec_corr = '1' then fec_corr_cnt <= fec_corr_cnt + 1; end if;
				if b_fec_uncorr = '1' then fec_uncorr_cnt <= fec_uncorr_cnt + 1; end if;
				if b_blk_drop = '1' and inject_en = '1' then blk_drop_cnt <= blk_drop_cnt + 1; end if;

				if b_ov = '1' then
					if b_os(23 downto 20) = x"A" then
						got_per := to_integer(unsigned(b_os(19 downto 6)));
						if exp_per = -1 then
							if to_integer(unsigned(b_och)) = 0 then
								exp_per := got_per;
								exp_ch := 1;
							end if;
						else
							if to_integer(unsigned(b_och)) /= exp_ch or got_per /= (exp_per mod 16384) or
							   to_integer(unsigned(b_os(5 downto 0))) /= exp_ch then
								data_errors <= data_errors + 1;
							end if;
							if exp_ch = 47 then
								exp_ch := 0;
								exp_per := exp_per + 1;
								good_periods <= good_periods + 1;
							else
								exp_ch := exp_ch + 1;
							end if;
						end if;
					end if;
				end if;

				case rd_ph is
					when 0 =>
						if b_acnt > 0 then
							b_ard_en <= '1';
							rd_ph := 1;
						end if;
					when 1 => rd_ph := 2;
					when 2 =>
						if not aux_synced then
							if b_arf = '1' and b_ard(15 downto 12) = x"1" then
								aux_synced := true;
								exp_aw := unsigned(b_ard) + 1;
								aux_cnt_blk := 1;
							end if;
						else
							if unsigned(b_ard) /= exp_aw then
								data_errors <= data_errors + 1;
							end if;
							exp_aw := exp_aw + 1;
							aux_cnt_blk := aux_cnt_blk + 1;
							if aux_cnt_blk = 44 then
								aux_cnt_blk := 0;
								good_aux_blks <= good_aux_blks + 1;
							end if;
						end if;
						rd_ph := 3;
					when others => rd_ph := 0;
				end case;
			end if;
		end if;
	end process;

	process
	begin
		rst <= '1';
		wait for 2 us;
		rst <= '0';
		wait until good_periods >= 24;
		inject_en <= '1';
		wait until fec_corr_cnt >= 6 and good_periods >= 120 and good_aux_blks >= 8;
		if fec_uncorr_cnt = 0 and blk_drop_cnt = 0 and data_errors = 0 then
			say("PASS tb_par_fec: aes50_par_core(G_FEC_ENABLE=true) recovered " & integer'image(fec_corr_cnt) &
				" corrupted frames with 0 drops, 0 uncorrectable, " & integer'image(good_periods) &
				" bit-exact periods and " & integer'image(good_aux_blks) & " aux blocks");
		else
			say("FAIL tb_par_fec: uncorr=" & integer'image(fec_uncorr_cnt) & " drops=" & integer'image(blk_drop_cnt) &
				" data_err=" & integer'image(data_errors));
		end if;
		std.env.stop;
		wait;
	end process;

	process begin wait for 15 ms; assert false report "tb_par_fec timeout" severity failure; end process;
end architecture;
