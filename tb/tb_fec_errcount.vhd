-- tb_fec_errcount.vhd: aes50_rx_deframer(G_FEC_ENABLE) with ping-pong row buffering at 48k and 44.1k.
-- 1) At 48k, Frame A has an uncorrectable row error, Frame B is good and follows A after carrier gaps swept
--    down to minimum IEEE 802.3 IFG (~48 clocks). No frame is skipped (ok = 1 and err = 1 for every gap).
-- 2) At 44.1k with G_HALF_GAP => 48 on aes50_tx_framer, back-to-back frame pairs arrive at 48-clock IFG and
--    deliver bit-exact audio and aux blocks through G_FEC_ENABLE => true.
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
	type gap_arr_t is array (natural range <>) of natural;
	constant GAPS		: gap_arr_t := (47, 48, 49, 50, 51, 52, 100, 200, 280, 284, 285, 286, 290,
										395, 400, 404, 405, 406, 407, 408, 410, 415, 420, 425, 480);
	signal clk			: std_logic := '0';
	signal rst			: std_logic := '1';
	signal start		: std_logic := '0';
	signal busy, txen	: std_logic;
	signal txd, txd_w	: std_logic_vector(1 downto 0);
	signal replay_mode	: boolean := false;
	signal r_dv			: std_logic := '0';
	signal r_rd			: std_logic_vector(1 downto 0) := "00";
	signal rx_dv_in		: std_logic;
	signal rx_rd_in		: std_logic_vector(1 downto 0);
	type cap_t is array (0 to 8191) of std_logic_vector(1 downto 0);
	signal cap_a, cap_b	: cap_t := (others => "00");
	signal len_a, len_b	: natural := 0;
	signal corrupt		: boolean := false;
	signal dib			: integer := 0;
	signal frame_ok, frame_err : std_logic;
	signal prev_err		: std_logic := '0';
	signal n_ok, n_err	: natural := 0;
	signal b2b_errs		: natural := 0;
	signal len, gap		: natural := 0;

	-- 44.1k back-to-back FEC signals
	signal tx44_start, tx44_assm, tx44_busy, tx44_en : std_logic := '0';
	signal tx44_d		: std_logic_vector(1 downto 0);
	signal tx44_raddr, rx44_raddr : unsigned(AW - 1 downto 0);
	signal tx44_rdata, rx44_rdata : std_logic_vector(23 downto 0) := (others => '0');
	signal tx44_aaddr	: unsigned(6 downto 0);
	signal rx44_aaddr	: unsigned(7 downto 0);
	signal tx44_adata, rx44_adata : std_logic_vector(15 downto 0) := (others => '0');
	signal rx44_rwe, rx44_awe, b44_done, b44_ok, b44_page : std_logic;
	signal b44_base		: unsigned(AW - 1 downto 0);
	signal b44_id		: natural := 1;
	signal n44_done		: natural := 0;
	signal last44_ok	: std_logic := '0';
	signal last44_base	: unsigned(AW - 1 downto 0) := (others => '0');
	signal last44_page	: std_logic := '0';
	type sram_t is array (0 to 2 ** AW - 1) of std_logic_vector(23 downto 0);
	type aram_t is array (0 to 255) of std_logic_vector(15 downto 0);
	signal rx44_sram	: sram_t := (others => (others => '0'));
	signal rx44_aram	: aram_t := (others => (others => '0'));

	function pay_dib(r, b, d : natural) return integer is begin return 88 + r * 512 + b * 16 + d; end;

	function pat44(b, a : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned((b * 73 + a * 19 + 3) mod 16777216, 24));
	end function;

	function apat44(b, j : natural) return std_logic_vector is
	begin
		return std_logic_vector(to_unsigned((b * 41 + j * 257 + 5) mod 65536, 16));
	end function;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk <= not clk after 10 ns;

	u_tx : entity work.aes50_tx_framer
		generic map (G_AW => AW, G_HALF_GAP => 48)
		port map (clk_i => clk, rst_i => rst, fs48_i => '1', i2s_i => '0', start_i => start,
				  base_i => (others => '0'), assm_i => '1', aux_valid_i => '1', busy_o => busy, frame_o => open,
				  ram_addr_o => open, ram_data_i => x"123456", aux_addr_o => open, aux_data_i => x"9ABC",
				  rmii_txd_o => txd, rmii_tx_en_o => txen);

	txd_w <= txd xor "01" when corrupt and (dib - 32 = pay_dib(4, 2, 6) or dib - 32 = pay_dib(4, 9, 6)) else txd;
	rx_dv_in <= r_dv when replay_mode else txen;
	rx_rd_in <= r_rd when replay_mode else txd_w;

	u_rx : entity work.aes50_rx_deframer
		generic map (G_AW => AW, G_FEC_ENABLE => true)
		port map (clk_i => clk, rst_i => rst, fs48_i => '1', rmii_crs_dv_i => rx_dv_in, rmii_rxd_i => rx_rd_in,
				  ram_we_o => open, ram_addr_o => open, ram_data_o => open,
				  aux_we_o => open, aux_addr_o => open, aux_data_o => open,
				  blk_done_o => open, blk_base_o => open, blk_page_o => open, blk_ok_o => open, blk_assm_o => open,
				  frame_ok_o => frame_ok, frame_err_o => frame_err, fmt_valid_o => open, fmt_bad_o => open,
				  fmt_o => open, sync_o => open);

	-- 44.1k minimum-IFG loopback
	process (clk) begin
		if rising_edge(clk) then
			tx44_rdata <= pat44(b44_id, to_integer(tx44_raddr));
			tx44_adata <= apat44(b44_id, to_integer(tx44_aaddr));
			if rx44_rwe = '1' then rx44_sram(to_integer(rx44_raddr)) <= rx44_rdata; end if;
			if rx44_awe = '1' then rx44_aram(to_integer(rx44_aaddr)) <= rx44_adata; end if;
			if b44_done = '1' then
				n44_done <= n44_done + 1;
				last44_ok <= b44_ok;
				last44_base <= b44_base;
				last44_page <= b44_page;
			end if;
		end if;
	end process;

	u_tx44 : entity work.aes50_tx_framer
		generic map (G_AW => AW, G_HALF_GAP => 48)
		port map (clk_i => clk, rst_i => rst, fs48_i => '0', i2s_i => '0', start_i => tx44_start,
				  base_i => (others => '0'), assm_i => tx44_assm, aux_valid_i => '1', busy_o => tx44_busy, frame_o => open,
				  ram_addr_o => tx44_raddr, ram_data_i => tx44_rdata, aux_addr_o => tx44_aaddr, aux_data_i => tx44_adata,
				  rmii_txd_o => tx44_d, rmii_tx_en_o => tx44_en);

	u_rx44 : entity work.aes50_rx_deframer
		generic map (G_AW => AW, G_FEC_ENABLE => true)
		port map (clk_i => clk, rst_i => rst, fs48_i => '0', rmii_crs_dv_i => tx44_en, rmii_rxd_i => tx44_d,
				  ram_we_o => rx44_rwe, ram_addr_o => rx44_raddr, ram_data_o => rx44_rdata,
				  aux_we_o => rx44_awe, aux_addr_o => rx44_aaddr, aux_data_o => rx44_adata,
				  blk_done_o => b44_done, blk_base_o => b44_base, blk_page_o => b44_page, blk_ok_o => b44_ok, blk_assm_o => open,
				  frame_ok_o => open, frame_err_o => open, fmt_valid_o => open, fmt_bad_o => open,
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
			if frame_err = '1' then
				n_err <= n_err + 1;
				if prev_err = '1' then b2b_errs <= b2b_errs + 1; end if;
			end if;
			prev_err <= frame_err;
		end if;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until rising_edge(clk); end loop; end;
		procedure send(c : boolean) is
		begin
			corrupt <= c; start <= '1'; clocks(1); start <= '0';
			wait until txen = '1'; wait until txen = '0';
		end;
		procedure send_cap_uncorr is
			variable n : natural := 0;
		begin
			corrupt <= true; start <= '1'; clocks(1); start <= '0';
			wait until txen = '1';
			while txen = '1' loop
				cap_a(n) <= txd_w;
				n := n + 1;
				wait until rising_edge(clk);
			end loop;
			len_a <= n;
			corrupt <= false;
		end procedure;
		procedure send_cap_good is
			variable n : natural := 0;
		begin
			corrupt <= false; start <= '1'; clocks(1); start <= '0';
			wait until txen = '1';
			while txen = '1' loop
				cap_b(n) <= txd_w;
				n := n + 1;
				wait until rising_edge(clk);
			end loop;
			len_b <= n;
		end procedure;
		variable cap_badhdr : cap_t;
		variable errors, ok0, err0, d0 : natural := 0;
		variable gap_min, gap_max, gap_first : integer := -1;
	begin
		clocks(10); rst <= '0'; clocks(10);
		send(false); clocks(1000);		-- sync on a clean frame
		-- Exact 48-clock IEEE 802.3 minimum carrier gap test (uncorrectable A followed 48 clocks later by good B)
		send_cap_uncorr; clocks(200);
		send_cap_good; clocks(600);
		ok0 := n_ok; err0 := n_err;
		replay_mode <= true;
		for i in 0 to len_a - 1 loop r_dv <= '1'; r_rd <= cap_a(i); clocks(1); end loop;
		r_dv <= '0'; r_rd <= "00"; clocks(48);
		for i in 0 to len_b - 1 loop r_dv <= '1'; r_rd <= cap_b(i); clocks(1); end loop;
		r_dv <= '0'; r_rd <= "00"; clocks(600);
		replay_mode <= false;
		if n_ok - ok0 /= 1 or n_err - err0 /= 1 then
			errors := errors + 1;
			say("FAIL detail: exact 48-clock IFG test gave " & integer'image(n_ok - ok0) & " ok + " &
				integer'image(n_err - err0) & " err (want 1 + 1)");
		end if;
		for idx in GAPS'range loop
			ok0 := n_ok; err0 := n_err;
			send(true);
			clocks(GAPS(idx));
			send(false);
			clocks(600);
			if idx = GAPS'low then gap_first := gap; end if;
			if n_ok - ok0 /= 1 or n_err - err0 /= 1 then
				errors := errors + 1;
				if errors <= 5 then
					say("FAIL detail: start gap " & integer'image(GAPS(idx)) & " (carrier gap " & integer'image(gap) & "): " &
						integer'image(n_ok - ok0) & " ok + " & integer'image(n_err - err0) & " err (want 1 + 1)");
				end if;
			end if;
			if gap_min < 0 or gap < gap_min then gap_min := gap; end if;
			if gap > gap_max then gap_max := gap; end if;
		end loop;
		if gap_min > 55 then
			errors := errors + 1;
			say("FAIL detail: minimum tested carrier gap was " & integer'image(gap_min) & ", expected <= 55");
		end if;

		-- Simultaneous error arbitration (err_pending): collide uncorrectable FEC frame A drain end with bad header frame B
		cap_badhdr := cap_b;
		cap_badhdr(32 + 87) := cap_badhdr(32 + 87) xor "01";	-- corrupt header octet 21 CRC-8
		for g in 275 to 305 loop
			ok0 := n_ok; err0 := n_err;
			replay_mode <= true;
			for i in 0 to len_a - 1 loop r_dv <= '1'; r_rd <= cap_a(i); clocks(1); end loop;
			r_dv <= '0'; r_rd <= "00"; clocks(g);
			for i in 0 to len_b - 1 loop r_dv <= '1'; r_rd <= cap_badhdr(i); clocks(1); end loop;
			r_dv <= '0'; r_rd <= "00"; clocks(600);
			replay_mode <= false;
			if n_ok - ok0 /= 0 or n_err - err0 /= 2 then
				errors := errors + 1;
				if errors <= 5 then
					say("FAIL detail: err_pending collision gap " & integer'image(g) & " gave " &
						integer'image(n_ok - ok0) & " ok + " & integer'image(n_err - err0) & " err (want 0 + 2)");
				end if;
			end if;
		end loop;
		if b2b_errs = 0 then
			errors := errors + 1;
			say("FAIL detail: err_pending back-to-back frame_err_o arbitration never triggered in 275..305 sweep");
		end if;

		-- 44.1 kHz back-to-back blocks at G_HALF_GAP = 48 clocks with G_FEC_ENABLE = true
		for b in 1 to 3 loop
			b44_id <= b;
			d0 := n44_done;
			if b = 1 then tx44_assm <= '1'; else tx44_assm <= '0'; end if;
			tx44_start <= '1'; clocks(1); tx44_start <= '0';
			wait until tx44_busy = '0';
			clocks(600);
			if n44_done /= d0 + 1 or last44_ok /= '1' then
				errors := errors + 1;
				say("FAIL detail: 44.1k FEC back-to-back block " & integer'image(b) & " dropped or not reported");
			else
				for i in 0 to block_words('0') - 1 loop
					if rx44_sram(to_integer(last44_base + to_unsigned(i, AW))) /= pat44(b, i) then
						errors := errors + 1;
						say("FAIL detail: 44.1k FEC sample mismatch in block " & integer'image(b));
						exit;
					end if;
				end loop;
				for j in 0 to to_integer(aux_words('0')) - 1 loop
					if rx44_aram(to_integer(unsigned'(last44_page & to_unsigned(j, 7)))) /= apat44(b, j) then
						errors := errors + 1;
						say("FAIL detail: 44.1k FEC aux mismatch in block " & integer'image(b));
						exit;
					end if;
				end loop;
			end if;
		end loop;

		if errors = 0 then
			say("PASS tb_fec_errcount: 0 frames skipped across boundary carrier gaps " & integer'image(gap_first) &
				".." & integer'image(gap_max) & " (min " & integer'image(gap_min) & " clks), err_pending (" &
				integer'image(b2b_errs) & " back-to-back hits), and 44.1k G_HALF_GAP=48 back-to-back FEC bit-exact");
		else
			say("FAIL tb_fec_errcount: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
