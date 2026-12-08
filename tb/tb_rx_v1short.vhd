-- tb_rx_v1short.vhd: the deframer must accept the AES50 v1 IP's frames, which end one 32-bit word
-- early (row 10's global parity block missing, 1430 bytes after the SFD), as well as full frames.
-- The framer's real frames are captured and replayed into the deframer as: full; short (row 10 block 31 removed, the
-- FCS recomputed over the first 1426 bytes); full / short with CRS_DV toggling over the last 4 bytes (the PHY's
-- behaviour at a frame end, seen on the PRO1 with a DL8); full / short with one payload bit flipped. Every good frame's
-- block must be reported ok and bit-exact (all samples, all aux words); a corrupted one must not; frame_short_o must
-- count the good short frames. A short checksum followed by extra bytes must be rejected.
-- Every frame goes to two deframers at once: G_FEC_ENABLE false and true. With FEC, a full frame with one bad payload
-- bit is repaired (bit-exact, frame_fec_corr_o); a short frame with a bad checksum is never repaired (its row 10 has
-- the checksum where the global parity should be), neither is a full frame cut before its checksum. A runt frame
-- 60 clocks after a full frame (inside the FEC row-10 drain) must not spoil that full frame's block, nor may a frame
-- there whose header passes and whose carrier drops 72 clocks into payload row 0.
-- aes50_par_core gets the same frames: once its receiver is out of reset (PHY reset, RX activity), its
-- rx_frame_short_o must count exactly the short frames the deframer without FEC counts in that time.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_rx_v1short is
end entity;

architecture sim of tb_rx_v1short is
	-- what each block is sent as
	type kind_t is (FULL, SHORT, FULL_TOGGLE, SHORT_TOGGLE, FULL_BAD, SHORT_BAD, SHORT_EXTRA, SHORT_EXTRA_TOGGLE,
					SHORT_ROW10_2BIT, FULL_CUT, FULL_THEN_RUNT, FULL_THEN_ROW0CUT);
	type plan_t is array (natural range <>) of kind_t;
	constant PLAN : plan_t := (FULL, SHORT, SHORT, SHORT, FULL, FULL_TOGGLE, SHORT_TOGGLE, SHORT_BAD, FULL_BAD,
							   SHORT, SHORT_TOGGLE, FULL, SHORT, FULL_TOGGLE, SHORT, SHORT_EXTRA, SHORT_EXTRA_TOGGLE, SHORT,
							   SHORT_ROW10_2BIT, SHORT, FULL_CUT, FULL, FULL_THEN_RUNT, FULL_THEN_ROW0CUT, SHORT_BAD, SHORT);
	signal clk			: std_logic := '0';
	signal rst			: std_logic := '1';
	signal start, assm	: std_logic := '0';
	signal busy			: std_logic;
	signal raddr		: unsigned(8 downto 0);
	signal rdata		: std_logic_vector(23 downto 0);
	signal aaddr		: unsigned(6 downto 0);
	signal adata		: std_logic_vector(15 downto 0);
	signal txd			: std_logic_vector(1 downto 0);
	signal txen			: std_logic;
	signal blk			: natural := 0;
	-- capture of the framer's frame (dibits, preamble included)
	type dib_t is array (0 to 8191) of std_logic_vector(1 downto 0);
	signal cap			: dib_t;
	signal ncap			: natural := 0;
	signal capturing	: boolean := false;
	-- replay into the deframer
	signal dv			: std_logic := '0';
	signal rd			: std_logic_vector(1 downto 0) := "00";
	-- per deframer: 0 = G_FEC_ENABLE false, 1 = true
	type ram_t is array (0 to 511) of std_logic_vector(23 downto 0);
	type aram_t is array (0 to 255) of std_logic_vector(15 downto 0);
	type ram2_t is array (0 to 1) of ram_t;
	type aram2_t is array (0 to 1) of aram_t;
	type nat2_t is array (0 to 1) of natural;
	type base2_t is array (0 to 1) of unsigned(8 downto 0);
	signal rxram		: ram2_t := (others => (others => (others => '0')));
	signal auxram		: aram2_t := (others => (others => (others => '0')));
	-- block reports, written by the monitor processes only
	signal ndone, nshort, ncorr : nat2_t := (0, 0);
	signal got_ok, got_page : std_logic_vector(0 to 1) := "00";
	signal got_base		: base2_t;
	signal par_short, par_ok : std_logic;
	signal n_par, n_ref	: natural := 0;		-- short frames counted while the par_core receiver runs

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
	function pat(b, a : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned(b mod 128, 7)) & std_logic_vector(to_unsigned(a / 48, 5)) &
			   std_logic_vector(to_unsigned(a mod 48, 6)) & "000001";
	end function;
	function apat(b, j : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned(b mod 128, 7)) & '1' & std_logic_vector(to_unsigned(j, 8));
	end function;
begin
	clk <= not clk after 10 ns;
	process (clk) begin
		if rising_edge(clk) then rdata <= pat(blk, to_integer(raddr)); adata <= apat(blk, to_integer(aaddr)); end if;
	end process;
	u_tx : entity work.aes50_tx_framer
		generic map (G_AW => 9)
		port map (clk_i => clk, rst_i => rst, fs48_i => '1', i2s_i => '0', start_i => start, base_i => (others => '0'),
				  assm_i => assm, aux_valid_i => '1', busy_o => busy, frame_o => open, ram_addr_o => raddr,
				  ram_data_i => rdata, aux_addr_o => aaddr, aux_data_i => adata, rmii_txd_o => txd, rmii_tx_en_o => txen);
	process (clk) begin
		if rising_edge(clk) then
			if txen = '1' then
				if not capturing then capturing <= true; cap(0) <= txd; ncap <= 1;
				else cap(ncap) <= txd; ncap <= ncap + 1; end if;
			else
				capturing <= false;
			end if;
		end if;
	end process;

	gen_rx : for i in 0 to 1 generate
		signal rwe, awe		: std_logic;
		signal rwaddr		: unsigned(8 downto 0);
		signal rwdata		: std_logic_vector(23 downto 0);
		signal awaddr		: unsigned(7 downto 0);
		signal awdata		: std_logic_vector(15 downto 0);
		signal bdone, bok, bpage, fshort, fcorr : std_logic;
		signal bbase		: unsigned(8 downto 0);
	begin
		u_rx : entity work.aes50_rx_deframer
			generic map (G_AW => 9, G_FEC_ENABLE => i = 1)
			port map (clk_i => clk, rst_i => rst, fs48_i => '1', rmii_crs_dv_i => dv, rmii_rxd_i => rd,
					  ram_we_o => rwe, ram_addr_o => rwaddr, ram_data_o => rwdata, aux_we_o => awe, aux_addr_o => awaddr,
					  aux_data_o => awdata, blk_done_o => bdone, blk_base_o => bbase, blk_page_o => bpage, blk_ok_o => bok,
					  blk_assm_o => open, frame_ok_o => open, frame_err_o => open, frame_short_o => fshort,
					  frame_fec_corr_o => fcorr, sync_o => open);
		process (clk) begin
			if rising_edge(clk) then
				if rwe = '1' then rxram(i)(to_integer(rwaddr)) <= rwdata; end if;
				if awe = '1' then auxram(i)(to_integer(awaddr)) <= awdata; end if;
				if fshort = '1' then nshort(i) <= nshort(i) + 1; end if;
				if fcorr = '1' then ncorr(i) <= ncorr(i) + 1; end if;
				if bdone = '1' then ndone(i) <= ndone(i) + 1; got_ok(i) <= bok; got_page(i) <= bpage; got_base(i) <= bbase; end if;
			end if;
		end process;
	end generate;

	u_par : entity work.aes50_par_core
		port map (clk50_i => clk, rst_i => rst, fs96_i => '0', sys_mode_i => "01",
				  rmii_crs_dv_i => dv, rmii_rxd_i => rd, rmii_tx_en_o => open, rmii_txd_o => open, phy_rst_n_o => open,
				  aes50_clk_a_rx_i => '0', aes50_clk_a_tx_o => open, aes50_clk_a_tx_en_o => open,
				  aes50_clk_b_rx_i => '0', aes50_clk_b_tx_o => open, aes50_clk_b_tx_en_o => open,
				  clk_1024xfs_from_pll_i => '0', pll_lock_n_i => '0', clk_to_pll_o => open,
				  sample_tick_o => open, par_in_we_i => '0', par_in_ch_i => "000000", par_in_sample_i => x"000000",
				  par_out_valid_o => open, par_out_ch_o => open, par_out_phase_o => open, par_out_sample_o => open,
				  aux_tx_req_o => open, aux_tx_we_i => '0', aux_tx_data_i => x"0000",
				  aux_rx_count_o => open, aux_rx_rd_i => '0', aux_rx_first_o => open, aux_rx_data_o => open,
				  aes_ok_o => open, rx_ok_o => open, tx_started_o => open, tx_frame_o => open, rx_frame_ok_o => par_ok,
				  rx_frame_err_o => open, rx_frame_short_o => par_short, rx_block_o => open, rx_block_drop_o => open,
				  rx_assm_o => open, fmt_valid_o => open, fmt_bad_o => open, fmt_o => open);
	par_chk : block
		alias par_rx_rst is <<signal .tb_rx_v1short.u_par.rx_rst : std_logic>>;
		alias ref_short is <<signal .tb_rx_v1short.gen_rx(0).fshort : std_logic>>;
	begin
		process (clk) begin
			if rising_edge(clk) then
				if par_rx_rst = '0' then
					if par_short = '1' then
						n_par <= n_par + 1;
						assert par_ok = '1' report "rx_frame_short_o without rx_frame_ok_o" severity error;
					end if;
					if ref_short = '1' then n_ref <= n_ref + 1; end if;
				end if;
			end if;
		end process;
	end block;

	process
		type bytes_t is array (0 to 1433) of std_logic_vector(7 downto 0);
		variable by		: bytes_t;
		variable nby	: natural;
		variable crc	: std_logic_vector(31 downto 0);
		variable errors	: natural := 0;
		variable nok, nbad, want_short, want_corr : nat2_t := (0, 0);
		variable k		: kind_t;
		variable is_short, toggle, bad : boolean;
		variable d, dd	: natural;
		variable b8		: std_logic_vector(7 downto 0);
		variable x		: std_logic_vector(23 downto 0);
		variable n0		: nat2_t;
		variable got, bad_i : boolean;
		variable nrx	: natural;
		function crc32(c : std_logic_vector(31 downto 0); b : std_logic_vector(7 downto 0)) return std_logic_vector is
			variable r : std_logic_vector(31 downto 0) := c xor (x"000000" & b);
		begin
			for i in 0 to 7 loop
				if r(0) = '1' then r := ('0' & r(31 downto 1)) xor x"EDB88320"; else r := '0' & r(31 downto 1); end if;
			end loop;
			return r;
		end function;
	begin
		wait for 50 ns; rst <= '0';
		for b in PLAN'range loop
			k := PLAN(b);
			is_short := k = SHORT or k = SHORT_TOGGLE or k = SHORT_BAD or k = SHORT_EXTRA or k = SHORT_EXTRA_TOGGLE or
						k = SHORT_ROW10_2BIT;
			toggle := k = FULL_TOGGLE or k = SHORT_TOGGLE or k = SHORT_EXTRA_TOGGLE;
			-- bad for the deframer without FEC; with FEC, FULL_BAD (one bit) is repaired
			bad := k = FULL_BAD or k = SHORT_BAD or k = SHORT_EXTRA or k = SHORT_EXTRA_TOGGLE or k = SHORT_ROW10_2BIT or
				   k = FULL_CUT;
			-- frame the block
			wait until rising_edge(clk);
			blk <= b; if b = 0 then assm <= '1'; else assm <= '0'; end if;
			start <= '1'; wait until rising_edge(clk); start <= '0';
			wait until rising_edge(clk); wait until busy = '0'; wait until rising_edge(clk); wait until rising_edge(clk);
			assert ncap = 32 + 4 * 1434 report "framer frame length" severity failure;
			-- bytes after the SFD (dibit 32 on), LSB dibit first
			for i in 0 to 1433 loop
				by(i) := cap(32 + 4 * i + 3) & cap(32 + 4 * i + 2) & cap(32 + 4 * i + 1) & cap(32 + 4 * i);
			end loop;
			nby := 1434;
			if is_short then
				-- drop row 10 block 31 (bytes 1426..1429) and recompute the FCS over the first 1426 bytes
				crc := x"FFFFFFFF";
				for i in 0 to 1425 loop crc := crc32(crc, by(i)); end loop;
				crc := not crc;
				by(1426) := crc(7 downto 0); by(1427) := crc(15 downto 8); by(1428) := crc(23 downto 16); by(1429) := crc(31 downto 24);
				nby := 1430;
			end if;
			if k = SHORT_EXTRA or k = SHORT_EXTRA_TOGGLE then
				nby := 1434;
				for i in 1430 to 1433 loop by(i) := x"00"; end loop;
			end if;
			if k = FULL_BAD or k = SHORT_BAD then by(600) := by(600) xor x"10"; end if;	-- one bit in the payload
			if k = SHORT_ROW10_2BIT then							-- two bits in row 10 (bytes 1302..1425)
				by(1310) := by(1310) xor x"01"; by(1350) := by(1350) xor x"01";
			end if;
			if k = FULL_CUT then nby := 1430; end if;				-- the full frame up to its checksum, which is missing
			-- replay: preamble + SFD, then the bytes; CRS_DV toggles (low on even dibits) over the last 4 bytes
			n0 := ndone;
			-- the inter-frame gap covers the FEC row-10 drain (about 406 clocks)
			for i in 0 to 31 loop
				wait until rising_edge(clk); dv <= '1'; rd <= cap(i);
			end loop;
			for i in 0 to nby - 1 loop
				b8 := by(i);
				for j in 0 to 3 loop
					wait until rising_edge(clk);
					d := 4 * i + j;
					rd <= b8(2 * j + 1 downto 2 * j);
					if toggle and i >= nby - 4 and (d mod 2) = 0 then dv <= '0'; else dv <= '1'; end if;
				end loop;
			end loop;
			wait until rising_edge(clk); dv <= '0'; rd <= "00";
			if k = FULL_THEN_RUNT then
				-- a runt frame 60 clocks later, inside the FEC row-10 drain of the full frame
				for i in 1 to 60 loop wait until rising_edge(clk); end loop;
				for i in 0 to 31 loop wait until rising_edge(clk); dv <= '1'; rd <= cap(i); end loop;
				for i in 0 to 39 loop wait until rising_edge(clk); dv <= '1'; rd <= "10"; end loop;
				wait until rising_edge(clk); dv <= '0'; rd <= "00";
				for i in 1 to 400 loop wait until rising_edge(clk); end loop;
			elsif k = FULL_THEN_ROW0CUT then
				-- 60 clocks later the same frame again, cut after its header and 72 clocks (18 bytes) of row 0
				for i in 1 to 60 loop wait until rising_edge(clk); end loop;
				for i in 0 to 31 loop wait until rising_edge(clk); dv <= '1'; rd <= cap(i); end loop;
				for i in 0 to 39 loop
					b8 := by(i);
					for j in 0 to 3 loop wait until rising_edge(clk); dv <= '1'; rd <= b8(2 * j + 1 downto 2 * j); end loop;
				end loop;
				wait until rising_edge(clk); dv <= '0'; rd <= "00";
				for i in 1 to 500 loop wait until rising_edge(clk); end loop;
			else
				for i in 1 to 500 loop wait until rising_edge(clk); end loop;
			end if;
			-- the verdict, per deframer
			for r in 0 to 1 loop
				bad_i := bad and not (r = 1 and k = FULL_BAD);
				got := ndone(r) > n0(r);
				if bad_i then
					if got and got_ok(r) = '1' then
						errors := errors + 1;
						say("FAIL detail: FEC " & integer'image(r) & " block " & integer'image(b) & " (" & kind_t'image(k) & ") corrupted but reported ok");
					end if;
					nbad(r) := nbad(r) + 1;
				else
					if is_short then want_short(r) := want_short(r) + 1; end if;
					if r = 1 and k = FULL_BAD then want_corr(r) := want_corr(r) + 1; end if;
					if not got or got_ok(r) /= '1' then
						errors := errors + 1;
						say("FAIL detail: FEC " & integer'image(r) & " block " & integer'image(b) & " (" & kind_t'image(k) & ") not reported ok");
					else
						nok(r) := nok(r) + 1;
						for s in 0 to 5 loop
							for ch in 0 to 47 loop
								x := rxram(r)(to_integer(got_base(r) + to_unsigned(48 * s + ch, 9)));
								if x /= pat(b, 48 * s + ch) then
									errors := errors + 1;
									if errors < 6 then say("FAIL detail: FEC " & integer'image(r) & " block " & integer'image(b) & " s " & integer'image(s) & " ch " & integer'image(ch)); end if;
								end if;
							end loop;
						end loop;
						for j in 0 to 43 loop
							if auxram(r)(to_integer(unsigned'(got_page(r) & to_unsigned(j, 7)))) /= apat(b, j) then
								errors := errors + 1;
								if errors < 6 then say("FAIL detail: FEC " & integer'image(r) & " block " & integer'image(b) & " aux word " & integer'image(j)); end if;
							end if;
						end loop;
					end if;
				end if;
			end loop;
		end loop;
		for r in 0 to 1 loop
			if nshort(r) /= want_short(r) then
				errors := errors + 1;
				say("FAIL detail: FEC " & integer'image(r) & " frame_short_o " & integer'image(nshort(r)) & ", want " & integer'image(want_short(r)));
			end if;
			if ncorr(r) /= want_corr(r) then
				errors := errors + 1;
				say("FAIL detail: FEC " & integer'image(r) & " frame_fec_corr_o " & integer'image(ncorr(r)) & ", want " & integer'image(want_corr(r)));
			end if;
			say("tb_rx_v1short: FEC " & integer'image(r) & ": " & integer'image(nok(r)) & " good frames bit-exact (" &
				integer'image(want_short(r)) & " short, " & integer'image(want_corr(r)) & " FEC-repaired), " & integer'image(nbad(r)) & " corrupted rejected");
		end loop;
		if n_ref = 0 or n_par /= n_ref then
			errors := errors + 1;
			say("FAIL detail: aes50_par_core rx_frame_short_o counted " & integer'image(n_par) & " short frames, want " & integer'image(n_ref));
		end if;
		say("tb_rx_v1short: aes50_par_core rx_frame_short_o: " & integer'image(n_par) & " of " & integer'image(n_ref) & " short frames while its receiver ran");
		if errors = 0 then
			say("PASS tb_rx_v1short: without and with FEC: full and v1-style short frames (1430 bytes) accepted bit-exact, also with CRS_DV toggling at the frame end; corrupted short frames (also two bits in row 10) and a full frame cut before its checksum rejected, never FEC-repaired; a one-bit full frame repaired with FEC; a runt or a frame cut in row 0 inside the FEC drain harmless; short frames counted, also on aes50_par_core rx_frame_short_o");
		else
			say("FAIL tb_rx_v1short: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
