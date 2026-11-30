-- tb_uart_fecgap.vhd: aes50_core with G_FEC_ENABLE at 48k receives a UART stream over aux; before every 5th frame
-- the gap is only 100 clocks, so that frame arrives during the previous frame's FEC row drain and is skipped. The
-- skip is reported (frame_err) with the previous frame's completion, so the replay after the gap resyncs: the UART
-- output is runs of the sent bytes (counting modulo 251), at most one jump per skipped frame, never misaligned bytes.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use std.textio.all;

entity tb_uart_fecgap is end;

architecture sim of tb_uart_fecgap is
	constant N_BYTES	: natural := 600;
	signal clk, clka	: std_logic := '0';
	signal rst			: std_logic := '1';
	signal uart_out		: std_logic;
	signal req, enc_done, awe : std_logic := '0';
	signal uart_in		: std_logic := '1';
	signal awaddr		: unsigned(7 downto 0);
	signal awdata, adata : std_logic_vector(15 downto 0);
	signal aaddr		: unsigned(6 downto 0);
	type ram_t is array (0 to 255) of std_logic_vector(15 downto 0);
	signal ram			: ram_t;
	signal start, assm, busy, txen : std_logic := '0';
	signal txd			: std_logic_vector(1 downto 0);
	signal hide			: boolean := false;
	signal epage, fpage	: std_logic := '0';		-- encoder fills one aux page while the framer sends the other
	signal wire_en		: std_logic;
	signal valid		: std_logic;
	signal data			: std_logic_vector(7 downto 0);
	signal received, jumps, vanished : natural := 0;
	signal sent_all		: boolean := false;

	function q(i : natural) return natural is begin return i mod 251; end;
begin
	clk  <= not clk after 10 ns;
	clka <= not clka after 10.1725 ns;

	u : entity work.aes50_core generic map (G_FEC_ENABLE => true)
		port map (
			clk50_i => clk, rst_i => rst, fs_mode_i => "01", sys_mode_i => "01", tdm8_i2s_mode_i => '0',
			aux_tx_tdm_uart_select_i => '1', rmii_crs_dv_i => wire_en, rmii_rxd_i => txd, rmii_tx_en_o => open,
			rmii_txd_o => open, phy_rst_n_o => open,
			aes50_clk_a_rx_i => '0', aes50_clk_a_tx_o => open, aes50_clk_a_tx_en_o => open,
			aes50_clk_b_rx_i => '0', aes50_clk_b_tx_o => open, aes50_clk_b_tx_en_o => open,
			clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open, pll_mult_value_o => open,
			pll_init_busy_i => '0', mclk_o => open, wclk_o => open, bclk_o => open, wclk_readback_i => '0',
			bclk_readback_i => '0', wclk_out_en_o => open, bclk_out_en_o => open, tdm_i => (others => '0'), tdm_o => open,
			i2s_i => '0', i2s_o => open, aes_ok_o => open, dbg_o => open, uart_o => uart_out, uart_i => '1',
			debug_out_signal_pulse_len_i => 500000, first_transmit_start_counter_48k_i => 0,
			first_transmit_start_counter_44k1_i => 0, wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_reference_i => 50000, aes_clk_ok_counter_reference_i => 500000,
			mult_clk625_48k_i => 8246337, mult_clk625_44k1_i => 7576322, uart_clks_per_bit_i => 16,
			uart_timeout_clks_i => 500000);
	enc : entity work.aes50_aux_uart_enc
		port map (clk_i => clk, rst_i => rst, uart_i => uart_in, clks_per_bit_i => 16, timeout_clks_i => 32,
				  fs48_i => '1', req_i => req, req_page_i => epage,
				  aux_we_o => awe, aux_addr_o => awaddr, aux_data_o => awdata, done_o => enc_done);
	tx : entity work.aes50_tx_framer
		port map (clk_i => clk, rst_i => rst, fs48_i => '1', i2s_i => '0', start_i => start,
				  base_i => (others => '0'), assm_i => assm, aux_valid_i => '1', busy_o => busy, frame_o => open,
				  ram_addr_o => open, ram_data_i => x"000000", aux_addr_o => aaddr, aux_data_i => adata,
				  rmii_txd_o => txd, rmii_tx_en_o => txen);
	wire_en <= '0' when hide else txen;
	rx : entity work.aes50_uart_rx
		port map (clk_i => clk, rx_i => uart_out, clks_per_bit_i => 16, valid_o => valid, data_o => data);

	process (clk)
		variable p : natural := 0;
	begin
		if rising_edge(clk) then
			if awe = '1' then ram(to_integer(awaddr)) <= awdata; end if;
			adata <= ram(to_integer(fpage & aaddr));
			if valid = '1' then
				if to_integer(unsigned(data)) /= q(p) then
					jumps <= jumps + 1;
					p := p + (to_integer(unsigned(data)) - q(p) + 251) mod 251;
				end if;
				p := p + 1;
				received <= received + 1;
			end if;
		end if;
	end process;

	-- one 48k block every 6250 clocks (125 us): the framer sends the page the encoder filled for the previous block
	-- while the encoder fills the other one; every 5th frame never reaches the receiver
	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		variable blk : natural := 0;
	begin
		wait until rst = '0';
		wait for 1.2 ms;
		clocks(1);
		req <= '1'; clocks(1); req <= '0';
		wait until enc_done = '1'; clocks(1);
		while not sent_all or blk < 400 loop
			blk := blk + 1;
			fpage <= epage; epage <= not epage;
			hide <= false;
			if blk mod 5 = 0 and blk > 4 then vanished <= vanished + 1; end if;
			if blk = 1 then assm <= '1'; else assm <= '0'; end if;
			clocks(1);
			start <= '1'; req <= '1'; clocks(1); start <= '0'; req <= '0';
			if (blk + 1) mod 5 = 0 and blk > 3 then clocks(5); wait until busy = '0'; clocks(100); else clocks(6250 - 2); end if;
			assert busy = '0' report "framer still busy at the next block" severity failure;
		end loop;
		wait;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		variable d : std_logic_vector(7 downto 0);
		variable s1, s2 : positive := 3;
		variable r : real;
	begin
		clocks(10); rst <= '0';
		wait for 1.3 ms;
		for b in 0 to N_BYTES - 1 loop
			d := std_logic_vector(to_unsigned(q(b), 8));
			uart_in <= '0'; clocks(16);
			for k in 0 to 7 loop uart_in <= d(k); clocks(16); end loop;
			uart_in <= '1'; clocks(16);
			uniform(s1, s2, r); clocks(integer(floor(r * 1200.0)));
		end loop;
		sent_all <= true;
		wait for 4 ms;
		assert jumps <= vanished and received > N_BYTES / 2
			report integer'image(jumps) & " jumps for " & integer'image(vanished) & " vanished frames, " &
				integer'image(received) & " of " & integer'image(N_BYTES) & " bytes" severity failure;
		write(output, "PASS tb_uart_fecgap: " & integer'image(vanished) & " frames skipped in the FEC drain (short gap); the UART output lost " &
			integer'image(N_BYTES - received) & " bytes in " & integer'image(jumps) & " gaps and had no misaligned byte" & LF);
		std.env.stop;
		wait;
	end process;
end;
