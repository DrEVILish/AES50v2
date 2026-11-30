-- 44.1k: a half-block whose header fails (CRC-8 error in octet 19) must not shift the two-frame phase. No block
-- mixing two halves may come out as good; the deframer resyncs at the next ASSM and plays good blocks again.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.aes50_pkg.all;

entity tb_rx_hdr441 is end;

architecture sim of tb_rx_hdr441 is
	signal clk		: std_logic := '0';
	signal rst		: std_logic := '1';
	signal start, assm, busy, txen : std_logic := '0';
	signal txd, rd	: std_logic_vector(1 downto 0);
	signal done, ok, we : std_logic;
	signal wdata	: std_logic_vector(23 downto 0);
	signal tag		: std_logic_vector(23 downto 0) := x"000000";
	signal dib		: natural := 0;
	signal corrupt	: boolean := false;
	signal good_mask : std_logic_vector(15 downto 0) := (others => '0');
	signal n_mixed	: natural := 0;
begin
	clk <= not clk after 10 ns;

	u_tx : entity work.aes50_tx_framer
		generic map (G_AW => 10)
		port map (clk_i => clk, rst_i => rst, fs48_i => '0', i2s_i => '0', start_i => start,
				  base_i => (others => '0'), assm_i => assm, aux_valid_i => '0', busy_o => busy, frame_o => open,
				  ram_addr_o => open, ram_data_i => tag, aux_addr_o => open, aux_data_i => x"0000",
				  rmii_txd_o => txd, rmii_tx_en_o => txen);

	rd <= (txd xor "01") when corrupt and dib = 32 + 77 else txd;	-- octet 19: header CRC-8 fails

	u_rx : entity work.aes50_rx_deframer
		port map (clk_i => clk, rst_i => rst, fs48_i => '0', rmii_crs_dv_i => txen, rmii_rxd_i => rd,
				  ram_we_o => we, ram_addr_o => open, ram_data_o => wdata,
				  aux_we_o => open, aux_addr_o => open, aux_data_o => open,
				  blk_done_o => done, blk_base_o => open, blk_page_o => open, blk_ok_o => ok, blk_assm_o => open,
				  frame_ok_o => open, frame_err_o => open, fmt_valid_o => open, fmt_bad_o => open, fmt_o => open,
				  sync_o => open);

	process(clk)
		variable first, other : integer := -1;
	begin
		if rising_edge(clk) then
			if txen = '1' then dib <= dib + 1; else dib <= 0; end if;
			if we = '1' then
				if first = -1 then first := to_integer(unsigned(wdata));
				elsif to_integer(unsigned(wdata)) /= first then other := to_integer(unsigned(wdata)); end if;
			end if;
			if done = '1' then
				if ok = '1' then
					if other /= -1 then
						report "good block mixes tags " & integer'image(first) & " and " & integer'image(other) severity error;
						n_mixed <= n_mixed + 1;
					elsif first >= 0 and first < 16 then
						good_mask(first) <= '1';
					end if;
				end if;
				first := -1; other := -1;
			end if;
		end if;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		procedure send(a : std_logic; t : natural; c : boolean) is
		begin
			tag <= std_logic_vector(to_unsigned(t, 24)); assm <= a; start <= '1'; clocks(1); start <= '0';
			corrupt <= c; wait until txen = '1'; wait until txen = '0'; corrupt <= false;	-- first frame only
			wait until busy = '0'; clocks(100);
		end;
	begin
		clocks(5); rst <= '0'; clocks(5);
		send('1', 1, false);
		send('0', 2, false);
		send('0', 3, true);
		for b in 4 to 6 loop send('0', b, false); end loop;
		send('1', 7, false);
		send('0', 8, false);
		clocks(100);
		assert n_mixed = 0 report "blocks mixing two halves were played as good" severity failure;
		assert good_mask(1) = '1' and good_mask(2) = '1' and good_mask(7) = '1' and good_mask(8) = '1'
			report "good blocks 1, 2, 7, 8 not all received" severity failure;
		assert good_mask(3) = '0' report "the block with the bad header came out good" severity failure;
		std.textio.write(std.textio.output, "PASS tb_rx_hdr441: a 44.1k header CRC-8 reject plays no mixed block as good and resyncs at the next ASSM" & LF);
		std.env.stop;
		wait;
	end process;
end;
