-- tb_par_loop.vhd: aes50_par_core end to end. Core A (AES50 master) and core B (AES50 slave) over a
-- modelled cable (RMII crossed, sync pairs crossed, half-duplex: a pair carries whichever side drives it).
-- Each side writes a counting pattern into its parallel input at every sample tick (sample = side marker, period
-- number, channel); the other side's parallel output must show complete periods in order, every word bit-exact,
-- channel numbers right, consecutive periods. Aux: each side fills every requested page with a 16-bit counter; the
-- other side must receive consecutive words. Runs: 48 kHz, cable cut 3 ms, far-end reset, then 96 kHz (24
-- channels, both cores restarted at the new rate). After every event both directions must come back and play
-- 120 consecutive periods bit-exact (aux: 10 blocks). The ASSM period is shortened to 64 samples for both cores
-- (G_ASSM_FRAMES) and the clock-ok time to 0.1 ms to keep the bench short (GHDL mcode).
-- Relink deadline (scaled, not a hardware recovery time): two consecutive bit-exact periods both ways within 2.5 ms
-- of each event (5 ms for the far-end reset).
-- aux_rx_gap_o: a block whose aux words do not follow the last received ones must carry it (unless the sender's idle
-- pattern is on either side of the jump); every event's relink must show one or two such blocks (not more: the flag is not stuck on).
-- par_out_phase_o: '0' at 48k; at 96k it alternates between consecutive periods.
-- ASSM: every frame with the ASSM flag (header octet 17 = 0x11; one per 1024 blocks, so here one per relink) must sit
-- on an ASSM (the long sync pulse that A, the
-- master, drives on l1): A's flagged frame starts at most 5 us before the pulse ends; B (slave) anchors on the
-- received ASSM, its flagged frame starts at most 5 us before and at most 26 us (one 48k period + margin) after it.
-- Neither side may transmit while the cable is cut (no healthy sync clocks).
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_par_loop is
end entity;

architecture sim of tb_par_loop is
	constant ASSM_FR	: natural := 64;
	signal clk			: std_logic := '0';
	signal clka			: std_logic := '0';
	signal rst_a, rst_b	: std_logic := '1';
	signal fs96			: std_logic := '0';
	signal cut			: std_logic := '0';
	signal clear		: std_logic := '0';		-- the checkers start counting again (after each event)

	type side_t is record
		txen			: std_logic;
		txd				: std_logic_vector(1 downto 0);
		a_tx, a_en		: std_logic;
		b_tx, b_en		: std_logic;
		tick			: std_logic;
		ov				: std_logic;
		och				: std_logic_vector(5 downto 0);
		oph				: std_logic;
		os				: std_logic_vector(23 downto 0);
		areq			: std_logic;
		acnt			: unsigned(5 downto 0);
		arf				: std_logic;
		agap			: std_logic;
		ard				: std_logic_vector(15 downto 0);
		ok, rxok, txst	: std_logic;
	end record;
	signal A, B			: side_t;
	signal l1, l2		: std_logic;
	signal a_crs, b_crs	: std_logic;
	signal a_rxd, b_rxd	: std_logic_vector(1 downto 0);
	-- producer outputs, one element per side (a process drives every signal it assigns anywhere)
	type s6_t is array (0 to 1) of std_logic_vector(5 downto 0);
	type s24_t is array (0 to 1) of std_logic_vector(23 downto 0);
	type s16_t is array (0 to 1) of std_logic_vector(15 downto 0);
	signal pwe, pawe	: std_logic_vector(0 to 1) := "00";
	-- aux readers (like the aux decoder: pull a word, take it two clocks later), one element per side
	signal prd, rv, rf, rg : std_logic_vector(0 to 1) := "00";
	signal rdw			: s16_t := (others => (others => '0'));
	signal pch			: s6_t := (others => (others => '0'));
	signal ps			: s24_t := (others => (others => '0'));
	signal pad			: s16_t := (others => (others => '0'));
	-- consecutive good periods / aux blocks seen by A (from B) and by B (from A)
	type nat2_t is array (0 to 1) of natural;
	signal runs, aruns		: nat2_t := (0, 0);
	signal gaps, gap_miss	: nat2_t := (0, 0);		-- blocks flagged by aux_rx_gap_o (since clear); unflagged jumps
	alias run_a	: natural is runs(0);
	alias run_b	: natural is runs(1);
	alias arun_a : natural is aruns(0);
	alias arun_b : natural is aruns(1);
	signal t_long		: time := 0 ns;			-- end of the last long (ASSM) pulse on l1
	signal n_long		: natural := 0;
	type time2_t is array (0 to 1) of time;
	signal t_flag		: time2_t := (0 ns, 0 ns);	-- SFD of the last ASSM-flagged frame per side
	signal n_flag		: nat2_t := (0, 0);
	signal n_aok, n_abad : nat2_t := (0, 0);		-- flagged frames on / off an ASSM

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	clk  <= not clk after 10 ns;			-- 50 MHz
	clka <= not clka after 10.1725 ns;		-- 49.152 MHz

	-- cable
	l1 <= '0' when cut = '1' else A.a_tx when A.a_en = '1' else B.b_tx when B.b_en = '1' else '0';
	l2 <= '0' when cut = '1' else A.b_tx when A.b_en = '1' else B.a_tx when B.a_en = '1' else '0';
	b_crs <= A.txen and not cut;  b_rxd <= A.txd when cut = '0' else "00";
	a_crs <= B.txen and not cut;  a_rxd <= B.txd when cut = '0' else "00";

	u_a : entity work.aes50_par_core
		generic map (G_ASSM_INIT => (ASSM_FR - 20) * 64, G_ASSM_FRAMES => ASSM_FR, G_CLK_OK_REF => 5000)
		port map (clk50_i => clk, rst_i => rst_a, fs96_i => fs96, sys_mode_i => "01",
				  rmii_crs_dv_i => a_crs, rmii_rxd_i => a_rxd, rmii_tx_en_o => A.txen, rmii_txd_o => A.txd, phy_rst_n_o => open,
				  aes50_clk_a_rx_i => l1, aes50_clk_a_tx_o => A.a_tx, aes50_clk_a_tx_en_o => A.a_en,
				  aes50_clk_b_rx_i => l2, aes50_clk_b_tx_o => A.b_tx, aes50_clk_b_tx_en_o => A.b_en,
				  clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open,
				  sample_tick_o => A.tick, par_in_we_i => pwe(0), par_in_ch_i => pch(0), par_in_sample_i => ps(0),
				  par_out_valid_o => A.ov, par_out_ch_o => A.och, par_out_phase_o => A.oph, par_out_sample_o => A.os,
				  aux_tx_req_o => A.areq, aux_tx_we_i => pawe(0), aux_tx_data_i => pad(0),
				  aux_rx_count_o => A.acnt, aux_rx_rd_i => prd(0), aux_rx_first_o => A.arf, aux_rx_data_o => A.ard, aux_rx_gap_o => A.agap,
				  aes_ok_o => A.ok, rx_ok_o => A.rxok, tx_started_o => A.txst, tx_frame_o => open, rx_frame_ok_o => open,
				  rx_frame_err_o => open, rx_block_o => open, rx_block_drop_o => open, rx_assm_o => open,
				  fmt_valid_o => open, fmt_bad_o => open, fmt_o => open);
	u_b : entity work.aes50_par_core
		generic map (G_ASSM_FRAMES => ASSM_FR, G_CLK_OK_REF => 5000)
		port map (clk50_i => clk, rst_i => rst_b, fs96_i => fs96, sys_mode_i => "00",
				  rmii_crs_dv_i => b_crs, rmii_rxd_i => b_rxd, rmii_tx_en_o => B.txen, rmii_txd_o => B.txd, phy_rst_n_o => open,
				  aes50_clk_a_rx_i => l2, aes50_clk_a_tx_o => B.a_tx, aes50_clk_a_tx_en_o => B.a_en,
				  aes50_clk_b_rx_i => l1, aes50_clk_b_tx_o => B.b_tx, aes50_clk_b_tx_en_o => B.b_en,
				  clk_1024xfs_from_pll_i => clka, pll_lock_n_i => '0', clk_to_pll_o => open,
				  sample_tick_o => B.tick, par_in_we_i => pwe(1), par_in_ch_i => pch(1), par_in_sample_i => ps(1),
				  par_out_valid_o => B.ov, par_out_ch_o => B.och, par_out_phase_o => B.oph, par_out_sample_o => B.os,
				  aux_tx_req_o => B.areq, aux_tx_we_i => pawe(1), aux_tx_data_i => pad(1),
				  aux_rx_count_o => B.acnt, aux_rx_rd_i => prd(1), aux_rx_first_o => B.arf, aux_rx_data_o => B.ard, aux_rx_gap_o => B.agap,
				  aes_ok_o => B.ok, rx_ok_o => B.rxok, tx_started_o => B.txst, tx_frame_o => open, rx_frame_ok_o => open,
				  rx_frame_err_o => open, rx_block_o => open, rx_block_drop_o => open, rx_assm_o => open,
				  fmt_valid_o => open, fmt_bad_o => open, fmt_o => open);

	-- producers: one period per tick (marker bit 23: '0' from A, '1' from B), 44 aux words per request
	gen_prod : for side in 0 to 1 generate
		process (clk)
			variable k		: natural := 0;
			variable ch		: natural := 0;
			variable busy	: boolean := false;
			variable n		: natural;
			variable ac		: natural := 0;
			variable aleft	: natural := 0;
			variable tick, req : std_logic;
			variable w		: std_logic_vector(23 downto 0);
		begin
			if rising_edge(clk) then
				if side = 0 then tick := A.tick; req := A.areq; else tick := B.tick; req := B.areq; end if;
				if fs96 = '1' then n := 24; else n := 48; end if;
				if tick = '1' then busy := true; ch := 0; k := (k + 1) mod 2 ** 17; end if;
				w := std_logic_vector(to_unsigned(side, 1)) & std_logic_vector(to_unsigned(k, 17)) & std_logic_vector(to_unsigned(ch, 6));
				pwe(side) <= '0';
				if busy then
					pwe(side) <= '1'; pch(side) <= std_logic_vector(to_unsigned(ch, 6)); ps(side) <= w;
					if ch = n - 1 then busy := false; else ch := ch + 1; end if;
				end if;
				if req = '1' then aleft := 44; end if;
				pawe(side) <= '0';
				if aleft > 0 then
					pawe(side) <= '1'; pad(side) <= std_logic_vector(to_unsigned(ac, 16));
					ac := (ac + 1) mod 2 ** 16; aleft := aleft - 1;
				end if;
			end if;
		end process;
	end generate;

	gen_rd : for side in 0 to 1 generate
		process (clk)
			variable ph : natural := 0;
			variable cnt : unsigned(5 downto 0);
		begin
			if rising_edge(clk) then
				if side = 0 then cnt := A.acnt; else cnt := B.acnt; end if;
				prd(side) <= '0'; rv(side) <= '0';
				case ph is
					when 0 => if cnt /= 0 then prd(side) <= '1'; ph := 1; end if;
					when 1 => ph := 2;
					when 2 =>
						rv(side) <= '1';
						if side = 0 then rf(side) <= A.arf; rdw(side) <= A.ard; rg(side) <= A.agap;
						else rf(side) <= B.arf; rdw(side) <= B.ard; rg(side) <= B.agap; end if;
						ph := 3;
					when others => ph := 0;
				end case;
			end if;
		end process;
	end generate;

	-- ASSM: long pulses (> 9.5 of 16 PLL clocks high) on l1, the master's sync line
	process (l1)
		variable tr : time := 0 ns;
	begin
		if rising_edge(l1) then
			tr := now;
		elsif falling_edge(l1) and now - tr > 9.5 * 20.345 ns then
			t_long <= now;
			n_long <= n_long + 1;
		end if;
	end process;
	-- ASSM-flagged frames on each side's RMII TX (header octet 17 after the SFD)
	gen_flag : for side in 0 to 1 generate
		process (clk)
			variable n		: natural := 0;
			variable o		: std_logic_vector(7 downto 0);
			variable insfd	: boolean := false;
			variable t0		: time;
			variable en		: std_logic;
			variable d		: std_logic_vector(1 downto 0);
		begin
			if rising_edge(clk) then
				if side = 0 then en := A.txen; d := A.txd; else en := B.txen; d := B.txd; end if;
				if en = '0' then
					n := 0; insfd := false;
				elsif not insfd then
					if d = "11" then insfd := true; n := 0; t0 := now; end if;
				else
					o(2 * (n mod 4) + 1 downto 2 * (n mod 4)) := d;
					n := n + 1;
					if n = 18 * 4 and o = x"11" then
						t_flag(side) <= t0;
						n_flag(side) <= n_flag(side) + 1;
					end if;
				end if;
			end if;
		end process;
		-- match: the pulse ends at most 5 us after the frame starts, or (B) ended at most 26 us before it (the flag is
		-- seen 1.4 us after the SFD, so a pulse just after the SFD may already be in t_long)
		process
			constant T_POST	: time := 1 us + side * 25 us;
			variable pend	: boolean := false;
		begin
			wait on n_flag(side), n_long;
			if n_flag(side)'event then
				if pend then n_abad(side) <= n_abad(side) + 1; end if;		-- the previous one found no pulse
				pend := not (t_long > 0 ns and t_long >= t_flag(side) - T_POST);
				if not pend then n_aok(side) <= n_aok(side) + 1; end if;
			elsif pend then
				if now - t_flag(side) <= 5 us then n_aok(side) <= n_aok(side) + 1; else n_abad(side) <= n_abad(side) + 1; end if;
				pend := false;
			end if;
		end process;
	end generate;

	-- checkers: side 0 checks what A receives (from B, marker '1'), side 1 what B receives
	gen_chk : for side in 0 to 1 generate
		process (clk)
			variable v, arv, arf : std_logic;
			variable och	: std_logic_vector(5 downto 0);
			variable oph, last_oph, cur_oph : std_logic := '0';
			variable os		: std_logic_vector(23 downto 0);
			variable ard	: std_logic_vector(15 downto 0);
			variable k, last_k, cnt, n, wch : natural := 0;
			variable okp	: boolean := true;
			variable run	: natural := 0;
			variable alast, arun : natural := 0;
			variable afirst	: boolean := true;
			variable aseen	: boolean := false;		-- a word was received (not reset by clear)
			variable pidle, cidle : boolean := false;	-- previous / this block is the sender's idle pattern
			variable ngap, nmiss : natural := 0;
		begin
			if rising_edge(clk) then
				if side = 0 then v := A.ov; och := A.och; oph := A.oph; os := A.os;
				else v := B.ov; och := B.och; oph := B.oph; os := B.os; end if;
				arv := rv(side); arf := rf(side); ard := rdw(side);
				if fs96 = '1' then n := 24; else n := 48; end if;
				if v = '1' then
					wch := to_integer(unsigned(och));
					if wch = 0 then
						-- a new period: was the previous one complete, good and the successor of the one before?
						if cnt = n and okp and k = (last_k + 1) mod 2 ** 17 then run := run + 1; else run := 0; end if;
						-- phase: '0' at 48k, at 96k the other one than the previous period's if this one follows it
						if fs96 = '1' and to_integer(unsigned(os(22 downto 6))) = (k + 1) mod 2 ** 17 then
							cur_oph := not last_oph;
						elsif fs96 = '1' then
							cur_oph := oph;
						else
							cur_oph := '0';
						end if;
						last_oph := oph;
						last_k := k; cnt := 0; okp := true;
						k := to_integer(unsigned(os(22 downto 6)));
					end if;
					if os(23) /= std_logic(to_unsigned(1 - side, 1)(0)) or to_integer(unsigned(os(5 downto 0))) /= wch or
					   to_integer(unsigned(os(22 downto 6))) /= k or wch /= cnt or oph /= cur_oph then
						okp := false;
					end if;
					cnt := cnt + 1;
				end if;
				if arv = '1' then
					if arf = '1' then
						-- an empty page goes out as the idle pattern (first word x"F3FE"): a jump from or to it is
						-- the sender's, not a loss
						cidle := ard = x"F3FE";
						if rg(side) = '1' then ngap := ngap + 1;
						elsif aseen and not pidle and not cidle and to_integer(unsigned(ard)) /= (alast + 1) mod 2 ** 16 then
							nmiss := nmiss + 1;
						end if;
						aseen := true; pidle := cidle;
						if not afirst and to_integer(unsigned(ard)) = (alast + 1) mod 2 ** 16 then arun := arun + 1; else arun := 0; end if;
						afirst := false;
					elsif to_integer(unsigned(ard)) /= (alast + 1) mod 2 ** 16 then
						arun := 0; afirst := true;
					end if;
					alast := to_integer(unsigned(ard));
				end if;
				if clear = '1' then run := 0; arun := 0; afirst := true; ngap := 0; end if;
				runs(side) <= run; aruns(side) <= arun; gaps(side) <= ngap; gap_miss(side) <= nmiss;
			end if;
		end process;
	end generate;

	process
		variable errors : natural := 0;
		variable t0 : time;
		procedure await(name : string; tfast, tmax : time) is
			variable tf : time;
		begin
			clear <= '1'; wait for 1 us; clear <= '0';
			t0 := now;
			while not (run_a >= 2 and run_b >= 2) and now - t0 < tfast loop
				wait for 20 us;
			end loop;
			tf := now - t0;
			if not (run_a >= 2 and run_b >= 2) then
				errors := errors + 1;
				say("FAIL detail " & name & ": not two periods both ways within " & integer'image(tfast / 1 us) & " us");
			end if;
			while not (run_a >= 120 and run_b >= 120 and arun_a >= 10 and arun_b >= 10) and now - t0 < tmax loop
				wait for 100 us;
			end loop;
			if run_a >= 120 and run_b >= 120 and arun_a >= 10 and arun_b >= 10 then
				say("tb_par_loop: " & name & ": two periods both ways after " & integer'image(tf / 1 us) & " us, 120 periods and 10 aux blocks after " &
					integer'image((now - t0) / 1 us) & " us; aux_rx_gap_o blocks A " & integer'image(gaps(0)) & " B " & integer'image(gaps(1)));
			else
				errors := errors + 1;
				say("FAIL detail " & name & ": runs A " & integer'image(run_a) & " B " & integer'image(run_b) &
					" aux A " & integer'image(arun_a) & " B " & integer'image(arun_b));
			end if;
			if gaps(0) = 0 or gaps(1) = 0 or gaps(0) > 2 or gaps(1) > 2 then
				errors := errors + 1;
				say("FAIL detail " & name & ": want 1..2 aux_rx_gap_o blocks on relink (A " & integer'image(gaps(0)) & ", B " & integer'image(gaps(1)) & ")");
			end if;
		end procedure;
	begin
		wait for 100 ns;
		rst_a <= '0'; rst_b <= '0';
		await("48k start", 2500 us, 20 ms);
		cut <= '1'; wait for 1 ms;
		for i in 1 to 100 loop
			wait for 20 us;
			if A.txen = '1' or B.txen = '1' then
				errors := errors + 1;
				say("FAIL detail: a side transmits 1..3 ms into the cable cut");
				exit;
			end if;
		end loop;
		cut <= '0';
		await("48k cable cut 3 ms", 2500 us, 20 ms);
		rst_b <= '1'; wait for 10 us; rst_b <= '0';
		await("48k far-end reset", 5 ms, 20 ms);
		rst_a <= '1'; rst_b <= '1'; wait for 10 us; fs96 <= '1'; wait for 10 us; rst_a <= '0'; rst_b <= '0';
		await("switch to 96k", 2500 us, 20 ms);
		if gap_miss(0) /= 0 or gap_miss(1) /= 0 then
			errors := errors + 1;
			say("FAIL detail: aux blocks that jump without aux_rx_gap_o: A " & integer'image(gap_miss(0)) & " B " & integer'image(gap_miss(1)));
		end if;
		for side in 0 to 1 loop
			say("tb_par_loop: side " & integer'image(side) & ": " & integer'image(n_aok(side)) & " ASSM-flagged frames on the ASSM, " &
				integer'image(n_abad(side)) & " off it (" & integer'image(n_long) & " ASSM pulses)");
			if n_abad(side) /= 0 or n_aok(side) < 4 then
				errors := errors + 1;
				say("FAIL detail: side " & integer'image(side) & ": want >= 4 ASSM-flagged frames (one per relink), all on the ASSM");
			end if;
		end loop;
		if errors = 0 then
			say("PASS tb_par_loop: master <-> slave over the parallel interface, 48k (48 ch) and 96k (24 ch): every period bit-exact and in order both ways, aux words both ways, 96k phase bit alternating; back after a 3 ms cable cut (no TX during it), a far-end reset and a rate switch, two periods within the scaled deadlines; aux_rx_gap_o marks every aux jump; every ASSM-flagged frame on the ASSM on both sides");
		else
			say("FAIL tb_par_loop: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
