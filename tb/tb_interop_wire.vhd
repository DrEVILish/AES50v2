-- tb_interop_wire.vhd: regression bench for wire-level AES50 interoperability hardening:
--   1) aes50_link_ctrl dual-edge sync watchdog across inverted 44.1 kHz ASSM (6/10 and 4/12) + stuck fault drops,
--   2) aes50_link_ctrl MDI-X hardening: master >= 8-tick dwell, slave 1.0/1.5-tick random toggle, seed divergence,
--   3) aes50_rx_deframer 2-clock CRS_DV EOF tolerance (8-byte early dithering on v1-short in FEC & non-FEC) + true 2-clock cut reject,
--   4) aes50_rx_deframer G_STRICT_HEADER = false vs true with valid-CRC-8 alternate octets 16/17/19/20 and non-audio rejection.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.aes50_pkg.all;

entity tb_interop_wire is
end entity;

architecture sim of tb_interop_wire is
	signal clk			: std_logic := '0';

	-- 1 & 2: link_ctrl signals
	signal rst_l		: std_logic := '1';
	signal clk_a, clk_b	: std_logic := '0';
	signal drive_44k	: boolean := true;
	signal clk_ok, health_ok : std_logic;
	signal mdix_m1, mdix_m2, mdix_s : std_logic;

	-- 3 & 4: deframer signals
	signal rst_rx		: std_logic := '1';
	signal tx_start, tx_assm, tx_busy, tx_en : std_logic := '0';
	signal tx_d			: std_logic_vector(1 downto 0);
	signal tx_raddr		: unsigned(8 downto 0);
	signal tx_rdata		: std_logic_vector(23 downto 0) := (others => '0');
	signal tx_aaddr		: unsigned(6 downto 0);
	signal tx_adata		: std_logic_vector(15 downto 0) := (others => '0');
	type cap_t is array (0 to 8191) of std_logic_vector(1 downto 0);
	signal cap			: cap_t := (others => "00");
	signal ncap			: natural := 0;
	signal capturing	: boolean := false;

	signal rx_dv		: std_logic := '0';
	signal rx_rd		: std_logic_vector(1 downto 0) := "00";

	-- 4 deframer instances: no-fec permissive, fec permissive, no-fec strict
	type sram_t is array (0 to 511) of std_logic_vector(23 downto 0);
	type aram_t is array (0 to 255) of std_logic_vector(15 downto 0);
	signal sram_nf, sram_fec, sram_st : sram_t := (others => (others => '0'));
	signal aram_nf, aram_fec, aram_st : aram_t := (others => (others => '0'));

	signal nf_rwe, nf_awe, nf_bd, nf_bok, nf_bassm, nf_bp, nf_fok, nf_ferr, nf_fsh, nf_fv, nf_fb : std_logic;
	signal nf_ra, nf_bb	: unsigned(8 downto 0);
	signal nf_rd		: std_logic_vector(23 downto 0);
	signal nf_aa		: unsigned(7 downto 0);
	signal nf_ad		: std_logic_vector(15 downto 0);

	signal fec_rwe, fec_awe, fec_bd, fec_bok, fec_bassm, fec_bp, fec_fok, fec_ferr, fec_fsh, fec_fv, fec_fb : std_logic;
	signal fec_ra, fec_bb : unsigned(8 downto 0);
	signal fec_rd		: std_logic_vector(23 downto 0);
	signal fec_aa		: unsigned(7 downto 0);
	signal fec_ad		: std_logic_vector(15 downto 0);

	signal st_rwe, st_bd, st_bok, st_fok, st_ferr, st_fv, st_fb : std_logic;
	signal st_ra		: unsigned(8 downto 0);
	signal st_rd		: std_logic_vector(23 downto 0);

	type stat_t is record
		fok, ferr, fsh, bd, bok, fv, fb : natural;
		last_base : unsigned(8 downto 0);
		last_page, last_assm : std_logic;
	end record;
	signal st_nf, st_fec, st_strict : stat_t := (0, 0, 0, 0, 0, 0, 0, (others => '0'), '0', '0');

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;

	function pat(b, a : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned(b mod 64 + 1, 8)) & std_logic_vector(to_unsigned(a / 48, 4)) &
			   std_logic_vector(to_unsigned(a mod 48, 6)) & "101010";
	end function;

	function apat(b, j : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned(b mod 128, 7)) & '1' & std_logic_vector(to_unsigned(j, 8));
	end function;
begin
	clk <= not clk after 10 ns;		-- 50 MHz

	-- 1. Inverted 44.1 kHz clock generator (1024*44100 = 45.1584 MHz -> 22.144 ns/tick, 16 ticks = 354.3 ns)
	-- Injects inverted ASSM 10H/6L -> 6H/10L and wide 12H/4L -> 4H/12L periodically.
	process
		variable cyc : natural := 0;
		procedure inv_pulse(hi_t, lo_t : natural) is
		begin
			if drive_44k then
				clk_a <= '1'; clk_b <= '1';
				wait for hi_t * 22.144 ns;
				clk_a <= '0'; clk_b <= '0';
				wait for lo_t * 22.144 ns;
			else
				clk_a <= '0'; clk_b <= '0';
				wait for 200 ns;
			end if;
		end procedure;
	begin
		if (cyc mod 40) = 10 then
			inv_pulse(10, 6);
			inv_pulse(6, 10);
		elsif (cyc mod 40) = 25 then
			inv_pulse(12, 4);
			inv_pulse(4, 12);
		else
			inv_pulse(8, 8);
		end if;
		cyc := cyc + 1;
	end process;

	u_link_inv : entity work.aes50_link_ctrl
		port map (
			clk_i => clk, rst_i => rst_l, is_master_i => '0',
			aes_clk_a_rx_i => clk_a, aes_clk_b_rx_i => clk_b,
			pll_lock_n_i => '0', rx_dv_i => '0',
			wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_i => 100, aes_clk_ok_ref_i => 200,
			mdix_o => open, aes_clock_ok_o => clk_ok, clock_health_good_o => health_ok,
			rx_ok_o => open, clk625_o => open
		);

	u_link_m1 : entity work.aes50_link_ctrl
		generic map (G_MDIX_SEED => "10110101011")
		port map (
			clk_i => clk, rst_i => rst_l, is_master_i => '1',
			aes_clk_a_rx_i => '1', aes_clk_b_rx_i => '0',
			pll_lock_n_i => '1', rx_dv_i => '0',
			wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_i => 100, aes_clk_ok_ref_i => 200,
			mdix_o => mdix_m1, aes_clock_ok_o => open, clock_health_good_o => open,
			rx_ok_o => open, clk625_o => open
		);

	u_link_m2 : entity work.aes50_link_ctrl
		generic map (G_MDIX_SEED => "01011010101")
		port map (
			clk_i => clk, rst_i => rst_l, is_master_i => '1',
			aes_clk_a_rx_i => '1', aes_clk_b_rx_i => '0',
			pll_lock_n_i => '1', rx_dv_i => '0',
			wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_i => 100, aes_clk_ok_ref_i => 200,
			mdix_o => mdix_m2, aes_clock_ok_o => open, clock_health_good_o => open,
			rx_ok_o => open, clk625_o => open
		);

	u_link_s : entity work.aes50_link_ctrl
		generic map (G_MDIX_SEED => "10110101011")
		port map (
			clk_i => clk, rst_i => rst_l, is_master_i => '0',
			aes_clk_a_rx_i => '1', aes_clk_b_rx_i => '0',
			pll_lock_n_i => '1', rx_dv_i => '0',
			wd_aes_clk_timeout_i => 25, wd_aes_rx_dv_timeout_i => 7500,
			mdix_timer_1ms_i => 100, aes_clk_ok_ref_i => 200,
			mdix_o => mdix_s, aes_clock_ok_o => open, clock_health_good_o => open,
			rx_ok_o => open, clk625_o => open
		);

	-- 3 & 4: Framer source + 3 deframer DUTs
	process (clk) begin
		if rising_edge(clk) then
			tx_rdata <= pat(1, to_integer(tx_raddr));
			tx_adata <= apat(1, to_integer(tx_aaddr));
			if tx_en = '1' then
				if not capturing then
					capturing <= true; cap(0) <= tx_d; ncap <= 1;
				else
					cap(ncap) <= tx_d; ncap <= ncap + 1;
				end if;
			else
				capturing <= false;
			end if;
		end if;
	end process;

	u_tx : entity work.aes50_tx_framer
		generic map (G_AW => 9)
		port map (
			clk_i => clk, rst_i => rst_rx, fs48_i => '1', i2s_i => '0', start_i => tx_start,
			base_i => (others => '0'), assm_i => tx_assm, aux_valid_i => '1',
			busy_o => tx_busy, frame_o => open,
			ram_addr_o => tx_raddr, ram_data_i => tx_rdata,
			aux_addr_o => tx_aaddr, aux_data_i => tx_adata,
			rmii_txd_o => tx_d, rmii_tx_en_o => tx_en
		);

	u_rx_nf : entity work.aes50_rx_deframer
		generic map (G_AW => 9, G_FEC_ENABLE => false, G_STRICT_HEADER => false)
		port map (
			clk_i => clk, rst_i => rst_rx, fs48_i => '1', rmii_crs_dv_i => rx_dv, rmii_rxd_i => rx_rd,
			ram_we_o => nf_rwe, ram_addr_o => nf_ra, ram_data_o => nf_rd,
			aux_we_o => nf_awe, aux_addr_o => nf_aa, aux_data_o => nf_ad,
			blk_done_o => nf_bd, blk_base_o => nf_bb, blk_page_o => nf_bp, blk_ok_o => nf_bok, blk_assm_o => nf_bassm,
			frame_ok_o => nf_fok, frame_err_o => nf_ferr, frame_short_o => nf_fsh,
			fmt_valid_o => nf_fv, fmt_bad_o => nf_fb, fmt_o => open, sync_o => open
		);

	u_rx_fec : entity work.aes50_rx_deframer
		generic map (G_AW => 9, G_FEC_ENABLE => true, G_STRICT_HEADER => false)
		port map (
			clk_i => clk, rst_i => rst_rx, fs48_i => '1', rmii_crs_dv_i => rx_dv, rmii_rxd_i => rx_rd,
			ram_we_o => fec_rwe, ram_addr_o => fec_ra, ram_data_o => fec_rd,
			aux_we_o => fec_awe, aux_addr_o => fec_aa, aux_data_o => fec_ad,
			blk_done_o => fec_bd, blk_base_o => fec_bb, blk_page_o => fec_bp, blk_ok_o => fec_bok, blk_assm_o => fec_bassm,
			frame_ok_o => fec_fok, frame_err_o => fec_ferr, frame_short_o => fec_fsh,
			fmt_valid_o => fec_fv, fmt_bad_o => fec_fb, fmt_o => open, sync_o => open
		);

	u_rx_st : entity work.aes50_rx_deframer
		generic map (G_AW => 9, G_FEC_ENABLE => false, G_STRICT_HEADER => true)
		port map (
			clk_i => clk, rst_i => rst_rx, fs48_i => '1', rmii_crs_dv_i => rx_dv, rmii_rxd_i => rx_rd,
			ram_we_o => st_rwe, ram_addr_o => st_ra, ram_data_o => st_rd,
			aux_we_o => open, aux_addr_o => open, aux_data_o => open,
			blk_done_o => st_bd, blk_base_o => open, blk_page_o => open, blk_ok_o => st_bok, blk_assm_o => open,
			frame_ok_o => st_fok, frame_err_o => st_ferr, frame_short_o => open,
			fmt_valid_o => st_fv, fmt_bad_o => st_fb, fmt_o => open, sync_o => open
		);

	process (clk) begin
		if rising_edge(clk) then
			if nf_rwe = '1' then sram_nf(to_integer(nf_ra)) <= nf_rd; end if;
			if nf_awe = '1' then aram_nf(to_integer(nf_aa)) <= nf_ad; end if;
			if nf_fok = '1' then st_nf.fok <= st_nf.fok + 1; end if;
			if nf_ferr = '1' then st_nf.ferr <= st_nf.ferr + 1; end if;
			if nf_fsh = '1' then st_nf.fsh <= st_nf.fsh + 1; end if;
			if nf_fv = '1' then st_nf.fv <= st_nf.fv + 1; end if;
			if nf_fb = '1' then st_nf.fb <= st_nf.fb + 1; end if;
			if nf_bd = '1' then
				st_nf.bd <= st_nf.bd + 1;
				if nf_bok = '1' then st_nf.bok <= st_nf.bok + 1; end if;
				st_nf.last_base <= nf_bb; st_nf.last_page <= nf_bp; st_nf.last_assm <= nf_bassm;
			end if;

			if fec_rwe = '1' then sram_fec(to_integer(fec_ra)) <= fec_rd; end if;
			if fec_awe = '1' then aram_fec(to_integer(fec_aa)) <= fec_ad; end if;
			if fec_fok = '1' then st_fec.fok <= st_fec.fok + 1; end if;
			if fec_ferr = '1' then st_fec.ferr <= st_fec.ferr + 1; end if;
			if fec_fsh = '1' then st_fec.fsh <= st_fec.fsh + 1; end if;
			if fec_fv = '1' then st_fec.fv <= st_fec.fv + 1; end if;
			if fec_fb = '1' then st_fec.fb <= st_fec.fb + 1; end if;
			if fec_bd = '1' then
				st_fec.bd <= st_fec.bd + 1;
				if fec_bok = '1' then st_fec.bok <= st_fec.bok + 1; end if;
				st_fec.last_base <= fec_bb; st_fec.last_page <= fec_bp; st_fec.last_assm <= fec_bassm;
			end if;

			if st_fok = '1' then st_strict.fok <= st_strict.fok + 1; end if;
			if st_ferr = '1' then st_strict.ferr <= st_strict.ferr + 1; end if;
			if st_fv = '1' then st_strict.fv <= st_strict.fv + 1; end if;
			if st_fb = '1' then st_strict.fb <= st_strict.fb + 1; end if;
			if st_bd = '1' then
				st_strict.bd <= st_strict.bd + 1;
				if st_bok = '1' then st_strict.bok <= st_strict.bok + 1; end if;
			end if;
		end if;
	end process;

	process
		variable errors : natural := 0;
		variable prev_m1, prev_m2, prev_s : std_logic;
		variable m1_flips, s_flips, diverge_cnt : natural := 0;
		variable last_m1_clk : integer := -400;	-- ~8 us (400 clks) elapsed since reset release
		variable last_s_clk : natural := 0;
		variable min_m1_gap, min_s_gap : natural := 99999;
		variable max_s_gap : natural := 0;

		type bytes_t is array (0 to 1433) of std_logic_vector(7 downto 0);
		variable base_by, by : bytes_t;

		function crc32_b(c : std_logic_vector(31 downto 0); b : std_logic_vector(7 downto 0)) return std_logic_vector is
			variable r : std_logic_vector(31 downto 0) := c xor (x"000000" & b);
		begin
			for i in 0 to 7 loop
				if r(0) = '1' then r := ('0' & r(31 downto 1)) xor x"EDB88320"; else r := '0' & r(31 downto 1); end if;
			end loop;
			return r;
		end function;

		function crc8_hdr(o16, o17, o18, o19, o20 : std_logic_vector(7 downto 0)) return std_logic_vector is
			variable c : std_logic_vector(7 downto 0) := x"FF";
			type oct5_t is array (0 to 4) of std_logic_vector(7 downto 0);
			variable octs : oct5_t := (o16, o17, o18, o19, o20);
		begin
			for o in 0 to 4 loop
				for d in 0 to 3 loop
					c := crc8_d2(c, octs(o)(2 * d + 1 downto 2 * d));
				end loop;
			end loop;
			return c;
		end function;

		procedure replay_bytes(arr : bytes_t; nbytes : natural; dither_from : integer; dither_phase : natural; cut_at_byte : integer := -1) is
			variable b8 : std_logic_vector(7 downto 0);
			variable d, limit : natural;
		begin
			if cut_at_byte >= 0 then limit := cut_at_byte; else limit := nbytes; end if;
			for i in 0 to 31 loop
				wait until rising_edge(clk); rx_dv <= '1'; rx_rd <= cap(i);
			end loop;
			for i in 0 to limit - 1 loop
				b8 := arr(i);
				for j in 0 to 3 loop
					wait until rising_edge(clk);
					d := 4 * i + j;
					rx_rd <= b8(2 * j + 1 downto 2 * j);
					if dither_from >= 0 and i >= dither_from and (d mod 2) = dither_phase then
						rx_dv <= '0';
					else
						rx_dv <= '1';
					end if;
				end loop;
			end loop;
			wait until rising_edge(clk); rx_dv <= '0'; rx_rd <= "00";
			for i in 1 to 520 loop wait until rising_edge(clk); end loop;
		end procedure;

		procedure check_payload(sram : sram_t; aram : aram_t; base : unsigned(8 downto 0); page : std_logic; label_s : string) is
		begin
			for s in 0 to 5 loop
				for ch in 0 to 47 loop
					if sram(to_integer(base + to_unsigned(48 * s + ch, 9))) /= pat(1, 48 * s + ch) then
						errors := errors + 1;
						say("FAIL detail (" & label_s & "): audio mismatch");
						return;
					end if;
				end loop;
			end loop;
			for j in 0 to 43 loop
				if aram(to_integer(unsigned'(page & to_unsigned(j, 7)))) /= apat(1, j) then
					errors := errors + 1;
					say("FAIL detail (" & label_s & "): aux mismatch");
					return;
				end if;
			end loop;
		end procedure;

		variable crc : std_logic_vector(31 downto 0);
		variable nf0, fec0, st0 : stat_t;
	begin
		wait for 100 ns;
		rst_l <= '0'; rst_rx <= '0';

		-- Test 1 & 2: Inverted 44.1 kHz watchdog survival + MDI-X timers/seed divergence
		wait for 8 us;
		if clk_ok /= '1' or health_ok /= '1' then
			errors := errors + 1; say("FAIL detail: inverted 44.1k clock with ASSM 6/10 & 4/12 failed health");
		end if;
		prev_m1 := mdix_m1; prev_m2 := mdix_m2; prev_s := mdix_s;
		last_s_clk := 0;
		for c in 1 to 6000 loop
			wait until rising_edge(clk);
			if clk_ok /= '1' or health_ok /= '1' then
				errors := errors + 1; say("FAIL detail: inverted 44.1k ASSM dropped link clock watchdog"); exit;
			end if;
			if mdix_m1 /= prev_m1 then
				if c - last_m1_clk < min_m1_gap then min_m1_gap := c - last_m1_clk; end if;
				last_m1_clk := c; m1_flips := m1_flips + 1; prev_m1 := mdix_m1;
			end if;
			if mdix_m2 /= prev_m2 then prev_m2 := mdix_m2; end if;
			if mdix_m1 /= mdix_m2 then diverge_cnt := diverge_cnt + 1; end if;
			if mdix_s /= prev_s then
				if last_s_clk > 0 then
					if c - last_s_clk < min_s_gap then min_s_gap := c - last_s_clk; end if;
					if c - last_s_clk > max_s_gap then max_s_gap := c - last_s_clk; end if;
				end if;
				last_s_clk := c; s_flips := s_flips + 1; prev_s := mdix_s;
			end if;
		end loop;
		if m1_flips < 3 or min_m1_gap < 750 then
			errors := errors + 1; say("FAIL detail: master MDI-X dwell too short: flips=" & integer'image(m1_flips) & " min_gap=" & integer'image(min_m1_gap));
		end if;
		if s_flips < 30 or min_s_gap < 95 or max_s_gap > 156 then
			errors := errors + 1; say("FAIL detail: slave MDI-X interval out of range: min=" & integer'image(min_s_gap) & " max=" & integer'image(max_s_gap));
		end if;
		if diverge_cnt = 0 then
			errors := errors + 1; say("FAIL detail: distinct G_MDIX_SEED masters stayed in lockstep");
		end if;

		drive_44k <= false;
		wait for 2 us;
		if clk_ok /= '0' or health_ok /= '0' then
			errors := errors + 1; say("FAIL detail: stuck missing clock did not drop clk_ok/health_ok");
		end if;

		-- Capture reference 48k frame from tx_framer
		wait until rising_edge(clk); tx_assm <= '1'; tx_start <= '1';
		wait until rising_edge(clk); tx_start <= '0';
		wait until tx_busy = '0';
		for i in 1 to 10 loop wait until rising_edge(clk); end loop;
		for i in 0 to 1433 loop
			base_by(i) := cap(32 + 4 * i + 3) & cap(32 + 4 * i + 2) & cap(32 + 4 * i + 1) & cap(32 + 4 * i);
		end loop;

		-- Test 3a & 3b: v1-short (1430 bytes) with 8-byte early CRS_DV dithering (bytes 1422..1429 = block 30 + 31) on BOTH phases
		for ph in 0 to 1 loop
			by := base_by;
			crc := (others => '1');
			for i in 0 to 1425 loop crc := crc32_b(crc, by(i)); end loop;
			crc := not crc;
			by(1426) := crc(7 downto 0); by(1427) := crc(15 downto 8); by(1428) := crc(23 downto 16); by(1429) := crc(31 downto 24);
			nf0 := st_nf; fec0 := st_fec;
			replay_bytes(by, 1430, 1422, ph);
			if st_nf.bok /= nf0.bok + 1 or st_nf.fsh /= nf0.fsh + 1 or st_nf.ferr /= nf0.ferr then
				errors := errors + 1; say("FAIL detail: non-FEC missed early-dither v1-short ph=" & integer'image(ph));
			else
				check_payload(sram_nf, aram_nf, st_nf.last_base, st_nf.last_page, "non-FEC early-dither");
			end if;
			if st_fec.bok /= fec0.bok + 1 or st_fec.fsh /= fec0.fsh + 1 or st_fec.ferr /= fec0.ferr then
				errors := errors + 1; say("FAIL detail: FEC missed early-dither v1-short ph=" & integer'image(ph));
			else
				check_payload(sram_fec, aram_fec, st_fec.last_base, st_fec.last_page, "FEC early-dither");
			end if;
		end loop;

		-- Test 3c: True 2-clock CRS_DV = 0 mid-payload cut must be rejected
		nf0 := st_nf; fec0 := st_fec;
		replay_bytes(base_by, 1434, -1, 0, 500);
		if st_nf.ferr /= nf0.ferr + 1 or st_nf.bd /= nf0.bd or st_fec.ferr /= fec0.ferr + 1 or st_fec.bd /= fec0.bd then
			errors := errors + 1; say("FAIL detail: mid-payload cut not rejected");
		end if;

		-- Test 4a: Permissive header accepts valid-CRC-8 third-party frame (0x30, 0x21, 0x12, 0x34), strict rejects
		by := base_by;
		by(16) := x"30"; by(17) := x"21"; by(18) := FMT_48K; by(19) := x"12"; by(20) := x"34";
		by(21) := crc8_hdr(by(16), by(17), by(18), by(19), by(20));
		crc := (others => '1');
		for i in 0 to 1429 loop crc := crc32_b(crc, by(i)); end loop;
		crc := not crc;
		by(1430) := crc(7 downto 0); by(1431) := crc(15 downto 8); by(1432) := crc(23 downto 16); by(1433) := crc(31 downto 24);
		nf0 := st_nf; fec0 := st_fec; st0 := st_strict;
		replay_bytes(by, 1434, -1, 0);
		if st_nf.bok /= nf0.bok + 1 or st_nf.fv /= nf0.fv + 1 or st_nf.last_assm /= '0' or
		   st_fec.bok /= fec0.bok + 1 or st_fec.fv /= fec0.fv + 1 or st_fec.last_assm /= '0' then
			errors := errors + 1; say("FAIL detail: G_STRICT_HEADER=false rejected valid 3rd-party header");
		end if;
		if st_strict.ferr /= st0.ferr + 1 or st_strict.fb /= st0.fb + 1 or st_strict.bok /= st0.bok then
			errors := errors + 1; say("FAIL detail: G_STRICT_HEADER=true accepted non-standard header");
		end if;

		-- Test 4b: Same with ASSM flag bit 4 set (0x31) -> blk_assm_o = '1'
		by(17) := x"31";
		by(21) := crc8_hdr(by(16), by(17), by(18), by(19), by(20));
		crc := (others => '1');
		for i in 0 to 1429 loop crc := crc32_b(crc, by(i)); end loop;
		crc := not crc;
		by(1430) := crc(7 downto 0); by(1431) := crc(15 downto 8); by(1432) := crc(23 downto 16); by(1433) := crc(31 downto 24);
		nf0 := st_nf; fec0 := st_fec; st0 := st_strict;
		replay_bytes(by, 1434, -1, 0);
		if st_nf.bok /= nf0.bok + 1 or st_nf.last_assm /= '1' or st_fec.bok /= fec0.bok + 1 or st_fec.last_assm /= '1' then
			errors := errors + 1; say("FAIL detail: G_STRICT_HEADER=false missed ASSM bit in octet 17 = 0x31");
		end if;
		if st_strict.ferr /= st0.ferr + 1 or st_strict.fb /= st0.fb + 1 then
			errors := errors + 1; say("FAIL detail: G_STRICT_HEADER=true accepted 0x30/0x31 header");
		end if;

		-- Test 4c: Non-audio octet 17 = 0x00 with valid CRC-8 must be rejected in BOTH modes
		by(17) := x"00";
		by(21) := crc8_hdr(by(16), by(17), by(18), by(19), by(20));
		nf0 := st_nf; fec0 := st_fec; st0 := st_strict;
		replay_bytes(by, 1434, -1, 0);
		if st_nf.ferr /= nf0.ferr + 1 or st_fec.ferr /= fec0.ferr + 1 or st_strict.ferr /= st0.ferr + 1 or
		   st_nf.fb /= nf0.fb + 1 or st_strict.fb /= st0.fb + 1 then
			errors := errors + 1; say("FAIL detail: non-audio octet 17 = 0x00 not rejected");
		end if;

		-- Test 4d: Bad header CRC-8 rejected in BOTH modes
		by(17) := x"01"; by(16) := x"31"; by(19) := x"00"; by(20) := x"00";
		by(21) := crc8_hdr(by(16), by(17), by(18), by(19), by(20)) xor x"01";
		nf0 := st_nf; st0 := st_strict;
		replay_bytes(by, 1434, -1, 0);
		if st_nf.ferr /= nf0.ferr + 1 or st_strict.ferr /= st0.ferr + 1 or st_nf.fb /= nf0.fb + 1 then
			errors := errors + 1; say("FAIL detail: bad header CRC-8 not rejected");
		end if;

		if errors = 0 then
			say("PASS tb_interop_wire: inverted 44.1k ASSM watchdogs, master/slave MDI-X dwell & seed divergence, 2-clock CRS_DV EOF on early-dithered v1-short, and G_STRICT_HEADER gating all verified");
		else
			say("FAIL tb_interop_wire: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
