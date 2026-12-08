-- tb_tdm_rx_jitter.vhd: verifies aes50_tdm_serdes RX playout under:
--   1) 1-frame startup delay + arrival jitter wandering +-120 BCLKs across cap_pos = last_pos - 16
--      (0 dropped blocks, 0 underrun zero-frames, every block played bit-exact in order),
--   2) a push in every phase of the frame (so also the exact cycle cap_pos = last_pos - 16) while one block pops,
--      and an arrival exactly as the last frame of a block ends with nothing queued (bypass): no block dropped,
--   3) a full queue (oldest block dropped) and a push in every phase while one of two queued blocks pops.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_tdm_rx_jitter is
end entity;

architecture sim of tb_tdm_rx_jitter is
	constant AW				: natural := 10;
	signal bclk, wclk		: std_logic := '0';
	signal rst				: std_logic := '1';
	signal rx_ram_addr		: unsigned(AW - 1 downto 0);
	signal rx_ram_data		: std_logic_vector(23 downto 0) := (others => '0');
	signal tdm_o			: std_logic_vector(6 downto 0);
	signal rx_blk_tgl		: std_logic := '0';
	signal rx_base			: unsigned(AW - 1 downto 0) := (others => '0');
	signal rx_page			: std_logic := '0';

	-- Modeled RX sample RAM (registered read, 1 BCLK latency)
	type ram_t is array (0 to 2 ** AW - 1) of std_logic_vector(23 downto 0);
	signal ram				: ram_t := (others => (others => '0'));

	-- Captured TDM frame samples (line 0, slot 0 = channel 0 of each frame)
	type cap_arr_t is array (0 to 255) of std_logic_vector(23 downto 0);
	signal cap_ch0			: cap_arr_t := (others => (others => '0'));
	signal cap_cnt			: natural := 0;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;

	-- Encode block id (1..63) and frame-in-block (0..5) into ch0 sample
	function mk_sample(blk_id : natural; frm : natural; ch : natural) return std_logic_vector is
	begin
		return x"5" & std_logic_vector(to_unsigned(blk_id mod 256, 8)) &
			   std_logic_vector(to_unsigned(frm mod 16, 4)) & std_logic_vector(to_unsigned(ch mod 256, 8));
	end function;
begin
	-- Registered RAM read
	process (bclk) begin
		if rising_edge(bclk) then
			rx_ram_data <= ram(to_integer(rx_ram_addr));
		end if;
	end process;

	u_dut : entity work.aes50_tdm_serdes
		generic map (G_AW => AW, G_FSYNC_DELAY => 0, G_TX_LEAD_ADJ => 0, G_ASSM_FRAMES => 64)
		port map (
			bclk_i => bclk, wclk_i => wclk, rst_i => rst,
			fs48_i => '1', i2s_i => '0',
			tdm_i => (others => '0'), tdm_o => tdm_o,
			tx_ram_we_o => open, tx_ram_addr_o => open, tx_ram_data_o => open,
			tx_aux_we_o => open, tx_aux_addr_o => open, tx_aux_data_o => open,
			rx_ram_addr_o => rx_ram_addr, rx_ram_data_i => rx_ram_data,
			rx_aux_addr_o => open, rx_aux_data_i => (others => '0'),
			tx_en_i => '0', assm_tgl_i => '0',
			tx_blk_tgl_o => open, tx_base_o => open, tx_assm_o => open,
			tx_aux_tgl_o => open, tx_aux_page_o => open,
			rx_blk_tgl_i => rx_blk_tgl, rx_base_i => rx_base, rx_page_i => rx_page
		);

	process
		variable errors		: natural := 0;
		variable bclk_in_frm: natural := 0;
		variable sh0		: std_logic_vector(23 downto 0) := (others => '0');
		variable base_cur	: natural := 0;
		variable page_cur	: std_logic := '0';
		variable started	: boolean := false;
		variable got_blks	: natural := 0;
		variable exp_blk	: natural := 1;
		variable exp_frm	: natural := 0;
		variable gaps_after_start : natural := 0;
		type nat5_t is array (1 to 4) of natural;
		variable ids, gp	: nat5_t;
		variable nb, pend, n_early : natural;
		variable bad, early, late, seen_late : boolean;

		procedure step_bclk is
		begin
			if bclk_in_frm < 32 then wclk <= '1'; else wclk <= '0'; end if;
			bclk <= '0'; wait for 40 ns;
			bclk <= '1'; wait for 40 ns;
			-- Sample tdm_o(0) on rising edge (it was updated on previous falling edge)
			if bclk_in_frm >= 0 and bclk_in_frm <= 23 then
				sh0 := sh0(22 downto 0) & tdm_o(0);
			end if;
			if bclk_in_frm = 23 then
				if cap_cnt < 256 then
					cap_ch0(cap_cnt) <= sh0;
					cap_cnt <= cap_cnt + 1;
				end if;
			end if;
			if bclk_in_frm = 255 then
				bclk_in_frm := 0;
			else
				bclk_in_frm := bclk_in_frm + 1;
			end if;
		end procedure;

		procedure fill_block(blk_id : natural; base_addr : natural) is
		begin
			for f in 0 to 5 loop
				for ch in 0 to 47 loop
					ram((base_addr + 48 * f + ch) mod (2 ** AW)) <= mk_sample(blk_id, f, ch);
				end loop;
			end loop;
		end procedure;

		procedure push_block(blk_id : natural) is
		begin
			fill_block(blk_id, base_cur);
			rx_base <= to_unsigned(base_cur, AW);
			rx_page <= page_cur;
			rx_blk_tgl <= not rx_blk_tgl;
			base_cur := (base_cur + 288) mod (2 ** AW);
			page_cur := not page_cur;
		end procedure;

		-- Arrival offsets (in BCLKs from nominal 6*256 = 1536 BCLKs/block) wandering across last_pos - 16 (239)
		type int_arr_t is array (1 to 12) of integer;
		constant JIT_BCLK : int_arr_t := (0, -80, +160, -140, +120, -100, +100, -60, +60, -40, +40, 0);
	begin
		-- Reset
		rst <= '1';
		for i in 1 to 10 loop step_bclk; end loop;
		rst <= '0';
		-- Run 2 idle frames so framed = '1', then clear capture
		for i in 1 to 2 * 256 loop step_bclk; end loop;
		cap_cnt <= 0;

		-- Test 1: Start right before cap_pos = last_pos - 16 (239), then push 12 blocks with heavy jitter
		-- Align so first block's rx_blk_sync edge lands at bclk_in_frm = 238 (1 BCLK before 239)
		while bclk_in_frm /= 236 loop step_bclk; end loop;
		for b in 1 to 12 loop
			push_block(b);
			if b < 12 then
				for k in 1 to 1536 + JIT_BCLK(b + 1) loop step_bclk; end loop;
			end if;
		end loop;

		-- Wait 20 frames for all 12 blocks to drain
		for i in 1 to 20 * 256 loop step_bclk; end loop;

		-- Verify all 12 blocks (72 consecutive frames) played bit-exact with zero gaps once started
		started := false; exp_blk := 1; exp_frm := 0; gaps_after_start := 0;
		for i in 0 to cap_cnt - 1 loop
			if cap_ch0(i) /= x"000000" then
				started := true;
				if cap_ch0(i) /= mk_sample(exp_blk, exp_frm, 0) then
					errors := errors + 1;
					if errors <= 6 then
						say("FAIL detail (jitter): frame " & integer'image(i) &
							" got blk=" & integer'image(to_integer(unsigned(cap_ch0(i)(19 downto 12)))) &
							" frm=" & integer'image(to_integer(unsigned(cap_ch0(i)(11 downto 8)))) &
							" exp blk=" & integer'image(exp_blk) & " frm=" & integer'image(exp_frm));
					end if;
				end if;
				if exp_frm = 5 then
					exp_frm := 0;
					exp_blk := exp_blk + 1;
					got_blks := got_blks + 1;
				else
					exp_frm := exp_frm + 1;
				end if;
			elsif started and exp_blk <= 12 then
				gaps_after_start := gaps_after_start + 1;
			end if;
		end loop;
		if got_blks /= 12 or gaps_after_start /= 0 then
			errors := errors + 1;
			say("FAIL detail (jitter): got_blks=" & integer'image(got_blks) & " gaps=" & integer'image(gaps_after_start));
		end if;

		-- Tests 2 and 3: sweep the arrival phase o of the colliding push across the frame, so one trial lands on the
		-- exact cycle cap_pos = last_pos - 16 whatever the capture latency. Each trial restarts the DUT. Every trial must
		-- play whole blocks bit-exact and give one of two outcomes, "early" for every o up to the collision cycle and
		-- "late" after it (both must occur, so the sweep covers the collision):
		--   2) A queued from idle; B arrives as A pops (push + pop, 1 queued); C 12 frames after B, which on the
		--      collision cycle is exactly as the last frame of B ends with nothing queued (bypass).
		--      early: A B C, no gap.  late: A B, one zero frame (two once B has ended: idle restart hold), C.
		--   3) A B C in one frame (queue full: A dropped); D arrives as B pops (push + pop, 2 queued).
		--      early (D before the pop: queue full again, B dropped): C D.  late (on or after the pop): B C D.
		for scen in 2 to 3 loop
			seen_late := false;
			n_early := 0;
			for o in 192 to 255 loop
				rst <= '1';
				rx_blk_tgl <= '0';								-- the block source restarts with the DUT
				for i in 1 to 10 loop step_bclk; end loop;
				rst <= '0';
				for i in 1 to 2 * 256 loop step_bclk; end loop;
				cap_cnt <= 0;
				while bclk_in_frm /= 100 loop step_bclk; end loop;
				push_block(20);
				if scen = 3 then
					for i in 1 to 10 loop step_bclk; end loop;
					push_block(21);
					for i in 1 to 10 loop step_bclk; end loop;
					push_block(22);
				end if;
				for i in 1 to 256 loop step_bclk; end loop;
				while bclk_in_frm /= o loop step_bclk; end loop;
				if scen = 2 then push_block(21); else push_block(23); end if;
				if scen = 2 then
					for i in 1 to 12 * 256 loop step_bclk; end loop;
					push_block(22);
				end if;
				for i in 1 to 20 * 256 loop step_bclk; end loop;

				-- played blocks in order, with the zero frames before each
				nb := 0; exp_frm := 0; pend := 0; bad := false;
				ids := (others => 0); gp := (others => 0);
				for i in 0 to cap_cnt - 1 loop
					if cap_ch0(i) = x"000000" then
						if exp_frm /= 0 then bad := true; end if;		-- a block cut short
						if nb > 0 then pend := pend + 1; end if;
					else
						if exp_frm = 0 then
							if nb = 4 then bad := true; else nb := nb + 1; end if;
							ids(nb) := to_integer(unsigned(cap_ch0(i)(19 downto 12)));
							gp(nb) := pend;
							pend := 0;
						end if;
						if cap_ch0(i) /= mk_sample(ids(nb), exp_frm, 0) then bad := true; end if;
						exp_frm := (exp_frm + 1) mod 6;
					end if;
				end loop;
				if exp_frm /= 0 then bad := true; end if;
				if scen = 2 then
					early := nb = 3 and ids(1 to 3) = (20, 21, 22) and gp(2) = 0 and gp(3) = 0;
					late := nb = 3 and ids(1 to 3) = (20, 21, 22) and gp(2) = 0 and (gp(3) = 1 or gp(3) = 2);
				else
					early := nb = 2 and ids(1 to 2) = (22, 23) and gp(2) = 0;
					late := nb = 3 and ids(1 to 3) = (21, 22, 23) and gp(2) = 0 and gp(3) = 0;
				end if;
				if bad or not (early or late) or (early and seen_late) then
					errors := errors + 1;
					say("FAIL detail (test " & integer'image(scen) & ", push at " & integer'image(o) & "): blocks=" &
						integer'image(nb) & " ids " & integer'image(ids(1)) & " " & integer'image(ids(2)) & " " &
						integer'image(ids(3)) & " gaps " & integer'image(gp(2)) & " " & integer'image(gp(3)) &
						" bad=" & boolean'image(bad) & " after late=" & boolean'image(seen_late));
				end if;
				if late then seen_late := true; end if;
				if early then n_early := n_early + 1; end if;
			end loop;
			if n_early = 0 or not seen_late then
				errors := errors + 1;
				say("FAIL detail (test " & integer'image(scen) & "): the sweep missed the collision cycle (early=" &
					integer'image(n_early) & ")");
			end if;
		end loop;

		if errors = 0 then
			say("PASS tb_tdm_rx_jitter: 12 jittered blocks (+-160 BCLKs across last_pos-16) ; push+pop with 1 and 2 queued, bypass and full-queue drop swept over arrival phases 192..255 (collision cycle included), whole blocks bit-exact in order");
		else
			say("FAIL tb_tdm_rx_jitter: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
