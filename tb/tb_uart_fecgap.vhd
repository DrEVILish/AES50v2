-- tb_uart_fecgap.vhd: aes50_core with G_FEC_ENABLE at 48k receives a UART stream over aux:
-- 1) before every 5th frame the gap is only 100 clocks while ping-pong row buffering keeps draining the previous
--    frame's row 10: every frame must be received losslessly with 0 jumps and all bytes delivered in order;
-- 2) a bad-header frame arriving 60 clocks after good Frame 1 (during Frame 1's Row-10 FEC drain) must not trigger
--    a false resync on Frame 1, and must properly resync before Frame 3 so no broken Packet B bytes leak.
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
	signal req_p1, req_p2 : std_logic := '0';
	signal uart_in		: std_logic := '1';
	signal awaddr		: unsigned(7 downto 0);
	signal awdata, adata : std_logic_vector(15 downto 0);
	signal aaddr		: unsigned(6 downto 0);
	type ram_t is array (0 to 255) of std_logic_vector(15 downto 0);
	signal ram			: ram_t;
	signal start, assm, busy, txen : std_logic := '0';
	signal start_p1, start_p2 : std_logic := '0';
	signal txd			: std_logic_vector(1 downto 0);
	signal epage, fpage	: std_logic := '0';		-- encoder fills one aux page while the framer sends the other
	signal epage_p1, fpage_p1 : std_logic := '0';
	signal epage_p2, fpage_p2 : std_logic := '0';
	signal p2_sel		: boolean := false;
	signal p1_done		: boolean := false;
	signal p2_replay	: boolean := false;
	signal p2_dv		: std_logic := '0';
	signal p2_rd		: std_logic_vector(1 downto 0) := "00";
	signal rx_dv_in		: std_logic;
	signal rx_rd_in		: std_logic_vector(1 downto 0);
	signal p2_mode		: boolean := false;
	signal p2_done		: boolean := false;
	signal valid		: std_logic;
	signal data			: std_logic_vector(7 downto 0);
	signal received, jumps, short_gaps : natural := 0;
	signal p2_rx_cnt, p2_err : natural := 0;

	constant P2_A_LEN	: natural := 110;
	constant P2_C_LEN	: natural := 40;
	function q(i : natural) return natural is begin return i mod 251; end;
	function p2_a(i : natural) return natural is begin return (i * 3 + 17) mod 251; end;
	function p2_c(i : natural) return natural is begin return (i * 7 + 53) mod 251; end;
	function p2_exp(i : natural) return natural is
	begin
		if i < P2_A_LEN then return p2_a(i); else return p2_c(i - P2_A_LEN); end if;
	end function;
begin
	clk  <= not clk after 10 ns;
	clka <= not clka after 10.1725 ns;

	u : entity work.aes50_core generic map (G_FEC_ENABLE => true)
		port map (
			clk50_i => clk, rst_i => rst, fs_mode_i => "01", sys_mode_i => "01", tdm8_i2s_mode_i => '0',
			aux_tx_tdm_uart_select_i => '1', rmii_crs_dv_i => rx_dv_in, rmii_rxd_i => rx_rd_in, rmii_tx_en_o => open,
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
	req		<= req_p2 when p2_sel else req_p1;
	start	<= start_p2 when p2_sel else start_p1;
	fpage	<= fpage_p2 when p2_sel else fpage_p1;
	epage	<= epage_p2 when p2_sel else epage_p1;
	rx_dv_in <= p2_dv when p2_replay else txen;
	rx_rd_in <= p2_rd when p2_replay else txd;
	rx : entity work.aes50_uart_rx
		port map (clk_i => clk, rx_i => uart_out, clks_per_bit_i => 16, valid_o => valid, data_o => data);

	process (clk)
		variable p : natural := 0;
	begin
		if rising_edge(clk) then
			if awe = '1' then ram(to_integer(awaddr)) <= awdata; end if;
			adata <= ram(to_integer(fpage & aaddr));
			if valid = '1' then
				if not p2_mode then
					if to_integer(unsigned(data)) /= q(p) then
						jumps <= jumps + 1;
						p := p + (to_integer(unsigned(data)) - q(p) + 251) mod 251;
					end if;
					p := p + 1;
					received <= received + 1;
				else
					if p2_rx_cnt >= P2_A_LEN + P2_C_LEN or to_integer(unsigned(data)) /= p2_exp(p2_rx_cnt) then
						p2_err <= p2_err + 1;
					end if;
					p2_rx_cnt <= p2_rx_cnt + 1;
				end if;
			end if;
		end if;
	end process;

	-- one 48k block every 6250 clocks (125 us): the framer sends the page the encoder filled for the previous block
	-- while the encoder fills the other one; every 5th frame has a 100-clock IFG
	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		variable blk : natural := 0;
	begin
		wait until rst = '0';
		wait for 1.2 ms;
		clocks(1);
		req_p1 <= '1'; clocks(1); req_p1 <= '0';
		wait until enc_done = '1'; clocks(1);
		while not p1_done loop
			blk := blk + 1;
			fpage_p1 <= epage_p1; epage_p1 <= not epage_p1;
			if blk mod 5 = 0 and blk > 4 then short_gaps <= short_gaps + 1; end if;
			if blk = 1 then assm <= '1'; else assm <= '0'; end if;
			clocks(1);
			start_p1 <= '1'; req_p1 <= '1'; clocks(1); start_p1 <= '0'; req_p1 <= '0';
			if (blk + 1) mod 5 = 0 and blk > 3 then clocks(5); wait until busy = '0'; clocks(100); else clocks(6250 - 2); end if;
			assert busy = '0' report "framer still busy at the next block" severity failure;
		end loop;
		p2_done <= true;
		wait;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		procedure uart_send_byte(val : natural) is
			variable b : std_logic_vector(7 downto 0) := std_logic_vector(to_unsigned(val, 8));
		begin
			uart_in <= '0'; clocks(16);
			for k in 0 to 7 loop uart_in <= b(k); clocks(16); end loop;
			uart_in <= '1'; clocks(16);
		end procedure;
		type cap_frames_t is array (0 to 6, 0 to 5999) of std_logic_vector(1 downto 0);
		type cap_lens_t is array (0 to 6) of natural;
		variable cf		: cap_frames_t := (others => (others => "00"));
		variable cl		: cap_lens_t := (others => 0);
		variable ncap	: natural;
		procedure gen_p2_frame(idx : natural) is
		begin
			fpage_p2 <= epage_p2; epage_p2 <= not epage_p2;
			clocks(1);
			start_p2 <= '1'; req_p2 <= '1'; clocks(1); start_p2 <= '0'; req_p2 <= '0';
			wait until txen = '1';
			ncap := 0;
			while txen = '1' loop
				wait until falling_edge(clk);
				exit when txen = '0';
				cf(idx, ncap) := txd;
				ncap := ncap + 1;
			end loop;
			cl(idx) := ncap;
			wait until busy = '0';
		end procedure;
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
		wait for 4 ms;
		assert jumps = 0 and received = N_BYTES
			report integer'image(jumps) & " jumps for " & integer'image(short_gaps) & " short-gap frames, " &
				integer'image(received) & " of " & integer'image(N_BYTES) & " bytes" severity failure;
		p1_done <= true;
		wait until p2_done;

		-- Phase 2: bad-header frame arriving 60 clks after Packet A's second half (F1) during F1's Row-10 FEC drain
		p2_replay <= true;
		p2_mode <= true;
		p2_sel <= true;
		-- Idle sync frame (cf(0)) re-establishes rx_ok + delimiter alignment before Packet A
		req_p2 <= '1'; clocks(1); req_p2 <= '0'; wait until enc_done = '1'; clocks(1);
		gen_p2_frame(0);		-- Idle sync frame
		-- Generate F0 + F1 (cf(1..2)) carrying Packet A (110 bytes: splits across F0 and F1)
		for i in 0 to P2_A_LEN - 1 loop uart_send_byte(p2_a(i)); end loop;
		clocks(48);
		req_p2 <= '1'; clocks(1); req_p2 <= '0'; wait until enc_done = '1'; clocks(1);
		gen_p2_frame(1);		-- F0: first ~86 bytes of Packet A
		gen_p2_frame(2);		-- F1: remaining ~24 bytes of Packet A + delimiter
		-- Generate F2 + F3 (cf(3..4)) carrying Packet B (110 bytes of 0xA5): F2 will be header-corrupted
		for i in 0 to 109 loop uart_send_byte(16#A5#); end loop;
		clocks(48);
		req_p2 <= '1'; clocks(1); req_p2 <= '0'; wait until enc_done = '1'; clocks(1);
		gen_p2_frame(3);		-- F2: first ~86 bytes of Packet B (unterminated at frame end)
		gen_p2_frame(4);		-- F3: trailing ~24 orphan mid-packet bytes of Packet B
		-- Generate F4 + F5 (cf(5..6)) carrying Packet C (40 bytes)
		for i in 0 to P2_C_LEN - 1 loop uart_send_byte(p2_c(i)); end loop;
		clocks(48);
		req_p2 <= '1'; clocks(1); req_p2 <= '0'; wait until enc_done = '1'; clocks(1);
		gen_p2_frame(5);		-- F4: all 40 bytes of Packet C
		gen_p2_frame(6);		-- F5: idle delimiter flush

		-- Corrupt header octet 21 CRC-8 on F2 = cf(3) (dibit 32 + 87)
		cf(3, 32 + 87) := cf(3, 32 + 87) xor "01";

		-- Replay cf(0..6) into u_core, putting F2_bad = cf(3) only 60 clocks after F1 = cf(2) ends
		for idx in 0 to 6 loop
			for k in 0 to cl(idx) - 1 loop
				wait until rising_edge(clk);
				p2_dv <= '1'; p2_rd <= cf(idx, k);
			end loop;
			wait until rising_edge(clk);
			p2_dv <= '0'; p2_rd <= "00";
			if idx = 2 then
				clocks(60);		-- hits during F1's 421-clock Row-10 FEC drain!
			else
				clocks(600);
			end if;
		end loop;
		wait for 2.5 ms;
		assert p2_err = 0 and p2_rx_cnt = P2_A_LEN + P2_C_LEN
			report "Phase 2 FEC+UART gap resync failed: got " & integer'image(p2_rx_cnt) & "/" &
				integer'image(P2_A_LEN + P2_C_LEN) & " bytes, errors=" & integer'image(p2_err) severity failure;

		write(output, "PASS tb_uart_fecgap: " & integer'image(short_gaps) & " short-gap (100-clock IFG) frames lossless (" &
			integer'image(received) & "/" & integer'image(N_BYTES) & " bytes, 0 jumps), and 60-clock bad-header during F1 FEC drain kept Packet A/C intact (" &
			integer'image(p2_rx_cnt) & "/" & integer'image(P2_A_LEN + P2_C_LEN) & " bytes, 0 leaked)" & LF);
		std.env.stop;
		wait;
	end process;
end;
