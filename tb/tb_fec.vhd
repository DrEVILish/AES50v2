-- tb_fec.vhd: verifies AES50-2011 row-level SECDED FEC and strict header CRC-8 validation
-- in aes50_rx_deframer(G_FEC_ENABLE => true) at 48 kHz and 44.1 kHz.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use work.aes50_pkg.all;

entity tb_fec is
end entity;

architecture sim of tb_fec is
	constant AW : natural := 10;
	signal clk				: std_logic := '0';
	signal rst				: std_logic := '1';
	signal fs48				: std_logic := '1';
	signal start, assm		: std_logic := '0';
	signal tx_user			: std_logic_vector(7 downto 0) := x"A5";
	signal busy				: std_logic;
	signal tx_raddr			: unsigned(AW - 1 downto 0);
	signal tx_rdata			: std_logic_vector(23 downto 0) := (others => '0');
	signal tx_aaddr			: unsigned(6 downto 0);
	signal tx_adata			: std_logic_vector(15 downto 0) := (others => '0');
	signal txd, txd_w		: std_logic_vector(1 downto 0);
	signal txen				: std_logic;

	-- RX outputs
	signal rx_rwe			: std_logic;
	signal rx_raddr			: unsigned(AW - 1 downto 0);
	signal rx_rdata			: std_logic_vector(23 downto 0);
	signal rx_awe			: std_logic;
	signal rx_aaddr			: unsigned(7 downto 0);
	signal rx_adata			: std_logic_vector(15 downto 0);
	signal blk_done			: std_logic;
	signal blk_base			: unsigned(AW - 1 downto 0);
	signal blk_page			: std_logic;
	signal blk_ok			: std_logic;
	signal frame_ok			: std_logic;
	signal frame_err		: std_logic;
	signal fec_corr			: std_logic;
	signal fec_uncorr		: std_logic;
	signal fmt_valid		: std_logic;
	signal fmt_bad			: std_logic;
	signal rx_user			: std_logic_vector(7 downto 0);

	-- RX sample & aux RAM models
	type sram_t is array (0 to 2 ** AW - 1) of std_logic_vector(23 downto 0);
	type aram_t is array (0 to 255) of std_logic_vector(15 downto 0);
	signal rx_sram			: sram_t := (others => (others => '0'));
	signal rx_aram			: aram_t := (others => (others => '0'));

	-- Fault injection: flip bit mask at up to 2 dibit ranges (dibit index after SFD, 0 = octet 0 dibit 0)
	signal dib				: integer := 0;
	signal flip_lo1			: integer := -1;
	signal flip_hi1			: integer := -1;
	signal flip_mask1		: std_logic_vector(1 downto 0) := "00";
	signal flip_lo2			: integer := -1;
	signal flip_hi2			: integer := -1;
	signal flip_mask2		: std_logic_vector(1 downto 0) := "00";
	signal flip_half		: natural := 0;		-- which frame in a 44.1k pair (0 or 1)
	signal cur_half			: natural := 0;

	-- Event counters
	signal n_blk, n_blk_ok, n_fok, n_ferr, n_corr, n_uncorr, n_fv, n_fb : natural := 0;
	signal last_base		: unsigned(AW - 1 downto 0) := (others => '0');
	signal last_page		: std_logic := '0';
	signal last_ok			: std_logic := '0';
	signal blk_id			: natural := 1;

	function sample_pat(b, addr : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned((b * 131 + addr * 17 + 7) mod 16777216, 24));
	end function;

	function aux_pat(b, idx : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned((b * 97 + idx * 257 + 19) mod 65536, 16));
	end function;

	-- dibit index after SFD for payload (row r, block blk, dibit d): header is 88 dibits
	function pay_dib(r, blk, d : natural) return integer is
	begin
		return 88 + r * 512 + blk * 16 + d;
	end function;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk <= not clk after 10 ns;

	process (clk) begin
		if rising_edge(clk) then
			tx_rdata <= sample_pat(blk_id, to_integer(tx_raddr));
			tx_adata <= aux_pat(blk_id, to_integer(tx_aaddr));
		end if;
	end process;

	u_tx : entity work.aes50_tx_framer
		generic map (G_AW => AW)
		port map (
			clk_i => clk, rst_i => rst, fs48_i => fs48, fs96_i => '0', i2s_i => '0',
			start_i => start, base_i => (others => '0'), assm_i => assm, aux_valid_i => '1',
			user_i => tx_user, busy_o => busy, frame_o => open,
			ram_addr_o => tx_raddr, ram_data_i => tx_rdata,
			aux_addr_o => tx_aaddr, aux_data_i => tx_adata,
			rmii_txd_o => txd, rmii_tx_en_o => txen
		);

	process (clk)
		variable prev_en : std_logic := '0';
	begin
		if rising_edge(clk) then
			if start = '1' then
				cur_half <= 0;
			elsif prev_en = '1' and txen = '0' then
				cur_half <= cur_half + 1;
			end if;
			prev_en := txen;
			if txen = '1' then dib <= dib + 1; else dib <= 0; end if;
		end if;
	end process;

	process (txd, dib, cur_half, flip_half, flip_lo1, flip_hi1, flip_mask1, flip_lo2, flip_hi2, flip_mask2)
		variable d : integer;
		variable m : std_logic_vector(1 downto 0);
	begin
		d := dib - 32;		-- dibit index after SFD
		m := "00";
		if cur_half = flip_half then
			if d >= flip_lo1 and d <= flip_hi1 then m := m xor flip_mask1; end if;
			if d >= flip_lo2 and d <= flip_hi2 then m := m xor flip_mask2; end if;
		end if;
		txd_w <= txd xor m;
	end process;

	u_rx : entity work.aes50_rx_deframer
		generic map (G_AW => AW, G_FEC_ENABLE => true)
		port map (
			clk_i => clk, rst_i => rst, fs48_i => fs48, fs96_i => '0',
			rmii_crs_dv_i => txen, rmii_rxd_i => txd_w,
			ram_we_o => rx_rwe, ram_addr_o => rx_raddr, ram_data_o => rx_rdata,
			aux_we_o => rx_awe, aux_addr_o => rx_aaddr, aux_data_o => rx_adata,
			blk_done_o => blk_done, blk_base_o => blk_base, blk_page_o => blk_page,
			blk_ok_o => blk_ok, blk_assm_o => open,
			frame_ok_o => frame_ok, frame_err_o => frame_err, frame_short_o => open,
			frame_fec_corr_o => fec_corr, frame_fec_uncorr_o => fec_uncorr,
			fmt_valid_o => fmt_valid, fmt_bad_o => fmt_bad, fmt_o => open,
			user_o => rx_user, sync_o => open
		);

	process (clk) begin
		if rising_edge(clk) then
			if rx_rwe = '1' then rx_sram(to_integer(rx_raddr)) <= rx_rdata; end if;
			if rx_awe = '1' then rx_aram(to_integer(rx_aaddr)) <= rx_adata; end if;
			if blk_done = '1' then
				n_blk <= n_blk + 1;
				last_base <= blk_base;
				last_page <= blk_page;
				last_ok <= blk_ok;
				if blk_ok = '1' then n_blk_ok <= n_blk_ok + 1; end if;
			end if;
			if frame_ok = '1' then n_fok <= n_fok + 1; end if;
			if frame_err = '1' then n_ferr <= n_ferr + 1; end if;
			if fec_corr = '1' then n_corr <= n_corr + 1; end if;
			if fec_uncorr = '1' then n_uncorr <= n_uncorr + 1; end if;
			if fmt_valid = '1' then n_fv <= n_fv + 1; end if;
			if fmt_bad = '1' then n_fb <= n_fb + 1; end if;
		end if;
	end process;

	process
		variable errors : natural := 0;

		procedure send_block(
			id		: natural;
			a		: std_logic;
			usr		: std_logic_vector(7 downto 0);
			lo1, hi1: integer;
			m1		: std_logic_vector(1 downto 0);
			lo2, hi2: integer;
			m2		: std_logic_vector(1 downto 0);
			fh		: natural := 0
		) is
		begin
			wait until rising_edge(clk);
			blk_id <= id; assm <= a; tx_user <= usr;
			flip_lo1 <= lo1; flip_hi1 <= hi1; flip_mask1 <= m1;
			flip_lo2 <= lo2; flip_hi2 <= hi2; flip_mask2 <= m2;
			flip_half <= fh;
			start <= '1';
			wait until rising_edge(clk);
			start <= '0';
			wait until busy = '0';
			for i in 1 to 460 loop wait until rising_edge(clk); end loop;
		end procedure;

		procedure check_payload(id : natural; rate48 : std_logic; label_s : string) is
			variable n_smp, n_aux : natural;
			variable a_idx : unsigned(AW - 1 downto 0);
			variable got_s, exp_s : std_logic_vector(23 downto 0);
			variable got_a, exp_a : std_logic_vector(15 downto 0);
			variable mismatch : natural := 0;
		begin
			n_smp := block_words(rate48);
			n_aux := to_integer(aux_words(rate48));
			for i in 0 to n_smp - 1 loop
				a_idx := last_base + to_unsigned(i, AW);
				got_s := rx_sram(to_integer(a_idx));
				exp_s := sample_pat(id, i);
				if got_s /= exp_s then mismatch := mismatch + 1; end if;
			end loop;
			for j in 0 to n_aux - 1 loop
				got_a := rx_aram(to_integer(unsigned'(last_page & to_unsigned(j, 7))));
				exp_a := aux_pat(id, j);
				if got_a /= exp_a then mismatch := mismatch + 1; end if;
			end loop;
			if mismatch /= 0 then
				errors := errors + 1;
				say("FAIL detail (" & label_s & "): " & integer'image(mismatch) & " sample/aux mismatches");
			end if;
		end procedure;

		variable c0, u0, ok0, e0, b0, fb0 : natural;
	begin
		for i in 1 to 10 loop wait until rising_edge(clk); end loop;
		rst <= '0';
		for i in 1 to 5 loop wait until rising_edge(clk); end loop;

		-- 1. 48 kHz clean frame
		c0 := n_corr; u0 := n_uncorr; ok0 := n_fok; b0 := n_blk_ok;
		send_block(1, '1', x"5A", -1, -1, "00", -1, -1, "00");
		if n_fok /= ok0 + 1 or n_corr /= c0 or n_uncorr /= u0 or n_blk_ok /= b0 + 1 or rx_user /= x"5A" then
			errors := errors + 1; say("FAIL detail: 48k clean frame failed");
		end if;
		check_payload(1, '1', "48k clean");

		-- 2. 48 kHz single-bit error in audio block (row 3, block 5, dibit 7)
		c0 := n_corr; u0 := n_uncorr; ok0 := n_fok; b0 := n_blk_ok;
		send_block(2, '0', x"99", pay_dib(3, 5, 7), pay_dib(3, 5, 7), "01", -1, -1, "00");
		if n_fok /= ok0 + 1 or n_corr /= c0 + 1 or n_uncorr /= u0 or n_blk_ok /= b0 + 1 then
			errors := errors + 1; say("FAIL detail: 48k single-bit audio error not corrected by FEC");
		end if;
		if rx_user /= x"5A" then
			errors := errors + 1; say("FAIL detail: user_o changed on bad-FCS FEC-recovered frame");
		end if;
		check_payload(2, '1', "48k 1-bit audio FEC");

		-- 3. 48 kHz full 32-bit burst error (all 16 dibits of block 12 in row 7 flipped!)
		c0 := n_corr; u0 := n_uncorr; ok0 := n_fok; b0 := n_blk_ok;
		send_block(3, '0', x"33", pay_dib(7, 12, 0), pay_dib(7, 12, 15), "11", -1, -1, "00");
		if n_fok /= ok0 + 1 or n_corr /= c0 + 1 or n_uncorr /= u0 or n_blk_ok /= b0 + 1 then
			errors := errors + 1; say("FAIL detail: 48k 32-bit burst error not corrected by FEC");
		end if;
		check_payload(3, '1', "48k 32-bit burst FEC");

		-- 4. 48 kHz error in AUX block (row 5, block 26 = LC24, dibit 4)
		c0 := n_corr; u0 := n_uncorr; ok0 := n_fok; b0 := n_blk_ok;
		send_block(4, '0', x"44", pay_dib(5, 26, 4), pay_dib(5, 26, 4), "10", -1, -1, "00");
		if n_fok /= ok0 + 1 or n_corr /= c0 + 1 or n_uncorr /= u0 or n_blk_ok /= b0 + 1 then
			errors := errors + 1; say("FAIL detail: 48k aux block error not corrected by FEC");
		end if;
		check_payload(4, '1', "48k aux FEC");

		-- 5. 48 kHz error in parity block 15 and global parity block 31
		c0 := n_corr; u0 := n_uncorr; ok0 := n_fok; b0 := n_blk_ok;
		send_block(5, '0', x"55", pay_dib(2, 15, 3), pay_dib(2, 15, 3), "01", pay_dib(9, 31, 10), pay_dib(9, 31, 10), "10");
		if n_fok /= ok0 + 1 or n_corr /= c0 + 1 or n_uncorr /= u0 or n_blk_ok /= b0 + 1 then
			errors := errors + 1; say("FAIL detail: 48k parity block error not corrected by FEC");
		end if;
		check_payload(5, '1', "48k parity FEC");

		-- 6. 48 kHz UNCORRECTABLE double-bit error (same bit column in two blocks of row 4)
		c0 := n_corr; u0 := n_uncorr; e0 := n_ferr; b0 := n_blk_ok;
		send_block(6, '0', x"66", pay_dib(4, 2, 6), pay_dib(4, 2, 6), "01", pay_dib(4, 9, 6), pay_dib(4, 9, 6), "01");
		if n_ferr /= e0 + 1 or n_uncorr /= u0 + 1 or n_corr /= c0 or n_blk_ok /= b0 or last_ok /= '0' then
			errors := errors + 1; say("FAIL detail: 48k double-bit error was not flagged uncorrectable");
		end if;

		-- 7. 48 kHz header octet 17 corruption (not 0x01/0x11) must be rejected with fmt_bad
		fb0 := n_fb; b0 := n_blk;
		send_block(7, '0', x"77", 4 * 17, 4 * 17, "10", -1, -1, "00");
		if n_fb /= fb0 + 1 or n_blk /= b0 then
			errors := errors + 1; say("FAIL detail: corrupted header octet 17 was not rejected");
		end if;

		-- 8. 48 kHz recovery after uncorrectable + bad header
		ok0 := n_fok; b0 := n_blk_ok;
		send_block(8, '0', x"88", -1, -1, "00", -1, -1, "00");
		if n_fok /= ok0 + 1 or n_blk_ok /= b0 + 1 or rx_user /= x"88" then
			errors := errors + 1; say("FAIL detail: 48k did not recover after uncorrectable/bad-header frames");
		end if;
		check_payload(8, '1', "48k post-fault recovery");

		-- 9. 44.1 kHz: burst error in second half of block, recovered by FEC
		rst <= '1'; fs48 <= '0';
		for i in 1 to 10 loop wait until rising_edge(clk); end loop;
		rst <= '0';
		for i in 1 to 5 loop wait until rising_edge(clk); end loop;
		c0 := n_corr; u0 := n_uncorr; b0 := n_blk_ok;
		send_block(9, '1', x"41", pay_dib(6, 18, 0), pay_dib(6, 18, 15), "11", -1, -1, "00", 1);
		if n_corr /= c0 + 1 or n_uncorr /= u0 or n_blk_ok /= b0 + 1 then
			errors := errors + 1; say("FAIL detail: 44.1k 32-bit burst error not corrected by FEC");
		end if;
		check_payload(9, '0', "44.1k 32-bit burst FEC");

		-- 10. 44.1 kHz: double-bit error in the FIRST half (known only ~420 clocks after that frame): no good block
		u0 := n_uncorr; b0 := n_blk_ok;
		send_block(10, '0', x"42", pay_dib(4, 2, 6), pay_dib(4, 2, 6), "01", pay_dib(4, 9, 6), pay_dib(4, 9, 6), "01", 0);
		if n_uncorr /= u0 + 1 or n_blk_ok /= b0 or last_ok /= '0' then
			errors := errors + 1; say("FAIL detail: 44.1k uncorrectable first half gave a good block");
		end if;

		if errors = 0 then
			say("PASS tb_fec: AES50-2011 SECDED FEC corrects 1-bit, 32-bit burst, aux, and parity errors at 48k/44.1k, rejects double-bit errors (also in a 44.1k first half) and bad headers");
		else
			say("FAIL tb_fec: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
