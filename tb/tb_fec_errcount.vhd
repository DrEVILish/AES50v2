-- tb_fec_errcount.vhd: aes50_rx_deframer(G_FEC_ENABLE) at 48k. Frame A has an uncorrectable row error, frame B is
-- good and follows A after a gap swept clock by clock through the row-10 FEC drain. A frame starting during the drain
-- is skipped. Every frame must give exactly one result pulse: frame_ok_o or frame_err_o, so ok + err = 2 for every gap,
-- also when B's skip and A's failed completion fall in the same clock.
-- Then the drain margin: our TX framer sends a 48k frame every 6250 clocks (125 us); the gap it leaves must be at
-- least 50 clocks wider than the smallest gap that still receives B.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.aes50_pkg.all;

entity tb_fec_errcount is
end entity;

architecture sim of tb_fec_errcount is
	constant AW			: natural := 10;
	constant G_LO		: natural := 250;		-- swept gaps, start_i of B after A's carrier ends
	constant G_HI		: natural := 480;
	signal clk			: std_logic := '0';
	signal rst			: std_logic := '1';
	signal start		: std_logic := '0';
	signal busy, txen	: std_logic;
	signal txd, txd_w	: std_logic_vector(1 downto 0);
	signal corrupt		: boolean := false;
	signal dib			: integer := 0;
	signal frame_ok, frame_err : std_logic;
	signal n_ok, n_err	: natural := 0;
	signal len, gap		: natural := 0;			-- last carrier length, last carrier gap (clocks)

	-- dibit index after SFD of row r, block b, dibit d (the header is 88 dibits)
	function pay_dib(r, b, d : natural) return integer is begin return 88 + r * 512 + b * 16 + d; end;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk <= not clk after 10 ns;

	u_tx : entity work.aes50_tx_framer
		generic map (G_AW => AW)
		port map (clk_i => clk, rst_i => rst, fs48_i => '1', i2s_i => '0', start_i => start,
				  base_i => (others => '0'), assm_i => '1', aux_valid_i => '1', busy_o => busy, frame_o => open,
				  ram_addr_o => open, ram_data_i => x"123456", aux_addr_o => open, aux_data_i => x"9ABC",
				  rmii_txd_o => txd, rmii_tx_en_o => txen);

	-- uncorrectable: the same bit column in two blocks of row 4
	txd_w <= txd xor "01" when corrupt and (dib - 32 = pay_dib(4, 2, 6) or dib - 32 = pay_dib(4, 9, 6)) else txd;

	u_rx : entity work.aes50_rx_deframer
		generic map (G_AW => AW, G_FEC_ENABLE => true)
		port map (clk_i => clk, rst_i => rst, fs48_i => '1', rmii_crs_dv_i => txen, rmii_rxd_i => txd_w,
				  ram_we_o => open, ram_addr_o => open, ram_data_o => open,
				  aux_we_o => open, aux_addr_o => open, aux_data_o => open,
				  blk_done_o => open, blk_base_o => open, blk_page_o => open, blk_ok_o => open, blk_assm_o => open,
				  frame_ok_o => frame_ok, frame_err_o => frame_err, fmt_valid_o => open, fmt_bad_o => open,
				  fmt_o => open, sync_o => open);

	process (clk)
		variable n_hi, n_lo : natural := 0;
	begin
		if rising_edge(clk) then
			if txen = '1' then
				dib <= dib + 1; n_hi := n_hi + 1;
				if n_lo /= 0 then gap <= n_lo; end if;
				n_lo := 0;
			else
				dib <= 0; n_lo := n_lo + 1;
				if n_hi /= 0 then len <= n_hi; end if;
				n_hi := 0;
			end if;
			if frame_ok = '1' then n_ok <= n_ok + 1; end if;
			if frame_err = '1' then n_err <= n_err + 1; end if;
		end if;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until rising_edge(clk); end loop; end;
		procedure send(c : boolean) is
		begin
			corrupt <= c; start <= '1'; clocks(1); start <= '0';
			wait until txen = '1'; wait until txen = '0';
		end;
		variable errors, ok0, err0, n_skip : natural := 0;
		variable gap_min, gap_max_skip, gap_first : integer := -1;
		variable frame_len, own_gap : natural;
	begin
		clocks(10); rst <= '0'; clocks(10);
		send(false); clocks(1000);		-- sync on a clean frame
		frame_len := len;
		own_gap := 6250 - frame_len;
		for g in G_LO to G_HI loop
			ok0 := n_ok; err0 := n_err;
			send(true);
			clocks(g);
			send(false);
			clocks(1000);
			if g = G_LO then gap_first := gap; end if;
			if n_err - err0 < 1 or (n_ok - ok0) + (n_err - err0) /= 2 then
				errors := errors + 1;
				if errors <= 5 then
					say("FAIL detail: start gap " & integer'image(g) & " (carrier gap " & integer'image(gap) & "): " &
						integer'image(n_ok - ok0) & " ok + " & integer'image(n_err - err0) & " err pulses for 2 frames");
				end if;
			end if;
			if n_ok - ok0 = 1 then
				if gap_min < 0 then gap_min := gap; end if;
			else
				n_skip := n_skip + 1;
				gap_max_skip := gap;
			end if;
		end loop;
		if n_skip = 0 or gap_min < 0 or gap_max_skip > gap_min then
			errors := errors + 1;
			say("FAIL detail: the sweep must go from skipped to received B: " & integer'image(n_skip) &
				" skipped, last skipped gap " & integer'image(gap_max_skip) & ", first received gap " & integer'image(gap_min));
		elsif own_gap < gap_min + 50 then
			errors := errors + 1;
			say("FAIL detail: a 48k frame lasts " & integer'image(frame_len) & " clocks, the 6250-clock period leaves a " &
				integer'image(own_gap) & "-clock gap, the FEC drain needs " & integer'image(gap_min) & " (margin under 50)");
		end if;
		if errors = 0 then
			say("PASS tb_fec_errcount: one ok or err pulse per frame for carrier gaps " & integer'image(gap_first) &
				".." & integer'image(gap) & " around the FEC drain; B is received from a " & integer'image(gap_min) &
				"-clock gap, our 48k TX leaves " & integer'image(own_gap) & " (margin " & integer'image(own_gap - gap_min) & " clocks)");
		else
			say("FAIL tb_fec_errcount: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
