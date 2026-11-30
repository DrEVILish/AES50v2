-- tb_uart_txkeep.vhd: aes50_core UART -> aux TX path (uart_i, encoder, ready page, framer) with eight PLL-lock drops
-- (audio_clock_ok falls) at random times. The aux words the framer really sends (idle words for blocks without aux)
-- go to a decoder: every UART byte must arrive once, in order; a page filled before a drop is sent after it.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;
use work.aes50_pkg.all;

entity tb_uart_txkeep is generic (FS : std_logic_vector(1 downto 0) := "01"); end;

architecture sim of tb_uart_txkeep is
	constant N_BYTES : natural := 1000;
	signal clk, clka : std_logic := '0';
	signal rst : std_logic := '1';
	signal lock_n : std_logic := '0';
	signal serial : std_logic := '1';
	signal aclk : std_logic;
	signal bclk, wclk : std_logic;
	type wq_t is array (0 to 65535) of std_logic_vector(15 downto 0);
	signal wq : wq_t;
	signal wq_n : natural := 0;
	signal blocks, idle_blocks, drops : natural := 0;
	signal dwe, dstart : std_logic := '0';
	signal dword : std_logic_vector(15 downto 0);
	signal n_rx, errs : natural := 0;
	signal ovf : std_logic;
	function q(i : natural) return natural is begin return i mod 251; end;
	function nwords return natural is begin if FS = "01" then return 44; else return 88; end if; end;
begin
	clk <= not clk after 10 ns;
	clka <= not clka after 10.1725 ns;

	u_a : entity work.aes50_core
		generic map (G_SIM_ASSM_SAMPLES => 64, G_UART_FIFO_AW => 11)
		port map (
			clk50_i => clk, rst_i => rst, fs_mode_i => FS, sys_mode_i => "01", tdm8_i2s_mode_i => '0',
			aux_tx_tdm_uart_select_i => '1',
			rmii_crs_dv_i => '0', rmii_rxd_i => "00", rmii_tx_en_o => open, rmii_txd_o => open, phy_rst_n_o => open,
			aes50_clk_a_rx_i => aclk, aes50_clk_a_tx_o => aclk, aes50_clk_a_tx_en_o => open,
			aes50_clk_b_rx_i => aclk, aes50_clk_b_tx_o => open, aes50_clk_b_tx_en_o => open,
			clk_1024xfs_from_pll_i => clka, pll_lock_n_i => lock_n, clk_to_pll_o => open, pll_mult_value_o => open,
			pll_init_busy_i => '0',
			mclk_o => open, wclk_o => wclk, bclk_o => bclk, wclk_readback_i => wclk, bclk_readback_i => bclk,
			wclk_out_en_o => open, bclk_out_en_o => open, tdm_i => (others => '0'), tdm_o => open,
			i2s_i => '0', i2s_o => open, aes_ok_o => open, rx_blk_drop_o => open, dbg_o => open, uart_o => open, uart_i => serial,
			debug_out_signal_pulse_len_i => 10, first_transmit_start_counter_48k_i => 0,
			first_transmit_start_counter_44k1_i => 0, wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_reference_i => 50000, aes_clk_ok_counter_reference_i => 500,
			mult_clk625_48k_i => 8246337, mult_clk625_44k1_i => 7576322, uart_clks_per_bit_i => 16, uart_timeout_clks_i => 300,
			uart_overflow_o => ovf);

	dec : entity work.aes50_aux_uart_dec
		port map (clk_i => clk, rst_i => rst, aux_we_i => dwe, aux_data_i => dword,
				  aux_start_i => dstart, aux_resync_i => '0', clks_per_bit_i => 0, uart_o => open);

	cap : block
		alias fstart is <<signal .tb_uart_txkeep.u_a.framer_start : std_logic>>;
		alias fauxv is <<signal .tb_uart_txkeep.u_a.framer_auxv : std_logic>>;
		alias lstep is <<signal .tb_uart_txkeep.u_a.u_framer.aux_load_step : unsigned(5 downto 0)>>;
		alias lvalid is <<signal .tb_uart_txkeep.u_a.u_framer.aux_valid : std_logic>>;
		alias adata is <<signal .tb_uart_txkeep.u_a.framer_aux_data : std_logic_vector(15 downto 0)>>;
		alias bv is <<signal .tb_uart_txkeep.dec.byte_valid : std_logic>>;
		alias bd is <<signal .tb_uart_txkeep.dec.byte_data : std_logic_vector(7 downto 0)>>;
	begin
		process (clk)
			variable n : natural := 0;
			variable w : std_logic_vector(15 downto 0);
			variable pending_idle : boolean := false;
		begin
			if rising_edge(clk) then
				if fstart = '1' then
					blocks <= blocks + 1;
					if fauxv = '0' then
						idle_blocks <= idle_blocks + 1;
						for fr in 0 to nwords / 44 - 1 loop
							for j in 0 to 43 loop
								for k in 0 to 15 loop w(k) := aux_idle_bit(to_unsigned((16 * j + k) mod 11, 4)); end loop;
								wq(n) <= w; n := n + 1;
							end loop;
						end loop;
					end if;
				end if;
				if lvalid = '1' and lstep >= 3 and lstep <= 6 then
					wq(n) <= adata; n := n + 1;
				end if;
				wq_n <= n;
				if bv = '1' then
					if to_integer(unsigned(bd)) /= q(n_rx) then
						if errs < 5 then report "byte " & integer'image(n_rx) & " got " & integer'image(to_integer(unsigned(bd))) & " exp " & integer'image(q(n_rx)) severity note; end if;
						errs <= errs + 1;
					end if;
					n_rx <= n_rx + 1;
				end if;
				assert ovf = '0' report "overflow" severity failure;
			end if;
		end process;
	end block;

	-- replay captured words, 20 clocks each, frame start at word 0 / 44 of each block
	process
		variable i : natural := 0;
	begin
		wait until rst = '0';
		loop
			wait until falling_edge(clk);
			if i < wq_n then
				dword <= wq(i);
				if (i mod nwords) = 0 or (i mod nwords) = 44 then dstart <= '1'; else dstart <= '0'; end if;
				dwe <= '1';
				wait until falling_edge(clk); dwe <= '0';
				for c in 1 to 19 loop wait until falling_edge(clk); end loop;
				i := i + 1;
			end if;
		end loop;
	end process;

	-- PLL lock drops (audio_clock_ok falls) at pseudo-random times
	process
		variable s1, s2 : positive := 3;
		variable r : real;
	begin
		wait for 4 ms;
		for d in 1 to 8 loop
			uniform(s1, s2, r);
			wait for r * 1 ms;
			lock_n <= '1'; drops <= drops + 1;
			uniform(s1, s2, r);
			wait for 50 us + r * 300 us;
			lock_n <= '0';
			wait for 2 ms;
		end loop;
		wait;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		variable data : std_logic_vector(7 downto 0);
		variable s1, s2 : positive := 7;
		variable r : real;
	begin
		clocks(5); rst <= '0';
		wait for 3 ms;
		for b in 0 to N_BYTES - 1 loop
			data := std_logic_vector(to_unsigned(q(b), 8));
			serial <= '0'; clocks(16);
			for k in 0 to 7 loop serial <= data(k); clocks(16); end loop;
			serial <= '1'; clocks(16);
			uniform(s1, s2, r); clocks(integer(floor(r * 3000.0)));
		end loop;
		wait for 4 ms;
		assert errs = 0 and n_rx = N_BYTES report integer'image(n_rx) & " of " & integer'image(N_BYTES) & " bytes, " &
			integer'image(errs) & " wrong" severity failure;
		std.textio.write(std.textio.output, "PASS tb_uart_txkeep: " & integer'image(N_BYTES) & " UART bytes in order through the core's aux TX over " &
			integer'image(blocks) & " blocks with " & integer'image(drops) & " PLL-lock drops" & LF);
		std.env.stop;
		wait;
	end process;
end;
