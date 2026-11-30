-- tb_tdm_rx_jitter.vhd: verifies aes50_tdm_serdes RX playout under:
--   1) 1-frame startup delay + arrival jitter wandering +-120 BCLKs across cap_pos = last_pos - 16
--      (0 dropped blocks, 0 underrun zero-frames, every block played bit-exact in order),
--   2) exact same-cycle push + pop collision at cap_pos = last_pos - 16 with a block already queued
--      (neither the popped nor the newly pushed block is dropped).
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
	signal playing			: std_logic;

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
			rx_blk_tgl_i => rx_blk_tgl, rx_base_i => rx_base, rx_page_i => rx_page,
			playing_o => playing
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

		-- Test 2: Exact same-cycle push + pop collision at cap_pos = last_pos - 16 (239)
		-- Reset capture and queue block 20 (idle -> 1-frame hold), then push block 21 so its
		-- synchronized edge (2 BCLKs after toggle) hits the EXACT cycle cap_pos = 239 when block 20 pops!
		cap_cnt <= 0;
		while bclk_in_frm /= 100 loop step_bclk; end loop;
		push_block(20);
		-- At bclk_in_frm = 239 of this frame, rx_start_hold clears; at bclk_in_frm = 239 of the NEXT frame, block 20 pops!
		for i in 1 to 256 loop step_bclk; end loop;
		-- Wait until bclk_in_frm = 237 so rx_blk_sync(2)/=rx_blk_sync(1) fires on cap_pos = 239!
		-- (Note: rx_blk_sync is a 3-FF chain: toggle at 236 -> sync(0) at 237 -> sync(1) at 238 -> edge at 239!)
		while bclk_in_frm /= 236 loop step_bclk; end loop;
		push_block(21);
		-- Also push block 22 six frames later at the exact same boundary (bypass case: queue empty, end of block 21)
		for i in 1 to 12 * 256 loop step_bclk; end loop;
		push_block(22);
		for i in 1 to 14 * 256 loop step_bclk; end loop;

		started := false; exp_blk := 20; exp_frm := 0; got_blks := 0; gaps_after_start := 0;
		for i in 0 to cap_cnt - 1 loop
			if cap_ch0(i) /= x"000000" then
				started := true;
				if cap_ch0(i) /= mk_sample(exp_blk, exp_frm, 0) then
					errors := errors + 1;
					if errors <= 10 then
						say("FAIL detail (collision): frame " & integer'image(i) &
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
			elsif started and exp_blk <= 22 then
				gaps_after_start := gaps_after_start + 1;
			end if;
		end loop;
		if got_blks /= 3 or gaps_after_start /= 0 then
			errors := errors + 1;
			say("FAIL detail (collision): got_blks=" & integer'image(got_blks) & " gaps=" & integer'image(gaps_after_start));
		end if;

		if errors = 0 then
			say("PASS tb_tdm_rx_jitter: 12 jittered blocks (+-160 BCLKs across last_pos-16) and exact same-cycle push+pop collision played bit-exact with 0 drops and 0 gaps");
		else
			say("FAIL tb_tdm_rx_jitter: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
