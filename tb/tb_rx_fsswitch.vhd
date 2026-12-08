-- A sample-rate change without a reset (48k -> 44.1k -> 48k) must not let the receiver use the old two-frame
-- phase: after the switch to 44.1k no block may come out good until an ASSM block, then every block is good and
-- whole again, and the same after the switch back to 48k. Run for the plain and the FEC deframer.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.aes50_pkg.all;

entity tb_rx_fsswitch is end;

architecture sim of tb_rx_fsswitch is
	type nat2 is array (0 to 1) of natural;
	signal clk		: std_logic := '0';
	signal rst		: std_logic := '1';
	signal fs48		: std_logic := '1';
	signal start, assm, busy, txen : std_logic := '0';
	signal txd		: std_logic_vector(1 downto 0);
	signal tag		: std_logic_vector(23 downto 0) := x"000000";
	signal n_good, n_mixed : nat2 := (0, 0);
begin
	clk <= not clk after 10 ns;

	u_tx : entity work.aes50_tx_framer
		generic map (G_AW => 10)
		port map (clk_i => clk, rst_i => rst, fs48_i => fs48, i2s_i => '0', start_i => start,
				  base_i => (others => '0'), assm_i => assm, aux_valid_i => '0', busy_o => busy, frame_o => open,
				  ram_addr_o => open, ram_data_i => tag, aux_addr_o => open, aux_data_i => x"0000",
				  rmii_txd_o => txd, rmii_tx_en_o => txen);

	gen_rx : for i in 0 to 1 generate
		signal done, ok, we : std_logic;
		signal wdata : std_logic_vector(23 downto 0);
	begin
		u_rx : entity work.aes50_rx_deframer
			generic map (G_FEC_ENABLE => i = 1)
			port map (clk_i => clk, rst_i => rst, fs48_i => fs48, rmii_crs_dv_i => txen, rmii_rxd_i => txd,
					  ram_we_o => we, ram_addr_o => open, ram_data_o => wdata,
					  aux_we_o => open, aux_addr_o => open, aux_data_o => open,
					  blk_done_o => done, blk_base_o => open, blk_page_o => open, blk_ok_o => ok, blk_assm_o => open,
					  frame_ok_o => open, frame_err_o => open, fmt_valid_o => open, fmt_bad_o => open, fmt_o => open,
					  sync_o => open);

		-- every block is sent with one tag in all its samples: a good block holding two tags mixes two blocks
		process(clk)
			variable first	: integer := -1;
			variable mixed	: boolean := false;
		begin
			if rising_edge(clk) then
				if we = '1' then
					if first = -1 then
						first := to_integer(unsigned(wdata));
					elsif to_integer(unsigned(wdata)) /= first then
						mixed := true;
					end if;
				end if;
				if done = '1' then
					if ok = '1' then
						n_good(i) <= n_good(i) + 1;
						if mixed then
							n_mixed(i) <= n_mixed(i) + 1;
						end if;
					end if;
					first := -1;
					mixed := false;
				end if;
			end if;
		end process;
	end generate;

	process
		variable l : line;
		variable t : natural := 1;
		procedure clocks(n : natural) is
		begin
			for k in 1 to n loop
				wait until falling_edge(clk);
			end loop;
		end procedure;
		procedure send(a : std_logic) is
		begin
			tag <= std_logic_vector(to_unsigned(t, 24));
			t := t + 1;
			assm <= a;
			start <= '1';
			clocks(1);
			start <= '0';
			wait until txen = '1';
			wait until busy = '0';
			clocks(600);
		end procedure;
		procedure expect(phase : string; good : natural) is
		begin
			clocks(1000);									-- let the FEC drain report the last block
			for i in 0 to 1 loop
				assert n_good(i) = good and n_mixed(i) = 0
					report phase & ": rx " & integer'image(i) & " good=" & integer'image(n_good(i)) &
						   " (want " & integer'image(good) & ") mixed=" & integer'image(n_mixed(i))
					severity failure;
			end loop;
		end procedure;
	begin
		clocks(5);
		rst <= '0';
		clocks(5);
		for k in 1 to 3 loop send('0'); end loop;
		expect("48k", 3);

		fs48 <= '0';										-- 48k -> 44.1k, no reset
		clocks(10);
		for k in 1 to 4 loop send('0'); end loop;
		expect("44.1k before ASSM", 3);
		send('1');
		for k in 1 to 2 loop send('0'); end loop;
		expect("44.1k after ASSM", 6);

		fs48 <= '1';										-- 44.1k -> 48k, no reset
		clocks(10);
		for k in 1 to 3 loop send('0'); end loop;
		expect("48k again", 9);

		write(l, string'("PASS tb_rx_fsswitch: no good block across 48k/44.1k switches until the phase is known"));
		writeline(output, l);
		std.env.stop;
		wait;
	end process;
end architecture;
