-- ===========================================================================
-- Project      : AES50 VHDL IP-CORE (v2)
-- File         : <aes50_clk_audio.vhd>
-- Author       : Markus Noll (YetAnotherElectronicsChannel)
--
-- Description  : Everything clocked by the 1024*fs audio clock: AES50 sync
--                signal generator (64*fs with ASSM phase indicator), ASSM
--                detection on the received sync signal, MCLK/BCLK/WCLK
--                generation for TDM8/I2S master mode.
--
-- License      : GNU General Public License v3.0 or later (GPL-3.0-or-later)
--
-- This file is part of the AES50 VHDL IP-CORE.
--
-- The AES50 VHDL IP-CORE is free software: you can redistribute it and/or
-- modify it under the terms of the GNU General Public License as published
-- by the Free Software Foundation, either version 3 of the License, or
-- (at your option) any later version.
--
-- The AES50 VHDL IP-CORE is distributed in the hope that it will be useful,
-- but WITHOUT ANY WARRANTY; without even the implied warranty of
-- MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
-- GNU General Public License for more details.
--
-- You should have received a copy of the GNU General Public License
-- along with this program. If not, see <https://www.gnu.org/licenses/>.
-- ===========================================================================

-- Same behaviour as the PLL-clock process of the v1 aes50_clockmanager:
--   sync output: 16 clocks per 64*fs period, high for 8 clocks; every 2048
--   samples one short (6/16) and one long (10/16) pulse mark the ASSM.
--   sys_mode "10" (TDM slave): the ASSM is aligned to the rising WCLK edge
--   (re-aligned on the first G_WCLK_ALIGN WCLK edges after reset, and again
--   whenever a WCLK edge lands more than one 64*fs period off; no ASSM and
--   wclk_aligned_o = '0' while re-aligning).
--   assm_*_tgl_o toggle once per ASSM (self generated / received).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity aes50_clk_audio is
	generic (
		G_ASSM_SAMPLES		: natural := 2048;		-- samples between two ASSM (only reduced for simulation)
		-- 64*fs periods counted at reset (the first ASSM comes G_ASSM_SAMPLES*64 - G_ASSM_INIT
		-- periods after it). 2 = v1 / v2 behaviour; simulations set it near the end to get the first ASSM early
		-- without changing the ASSM period
		G_ASSM_INIT			: natural := 2;
		-- When true, require an adjacent AES50-2011 short/long ASSM pulse pair (polarity-agnostic: 6/16->10/16
		-- or inverted 10/16->6/16) to trigger assm_remote_tgl_o; default false also accepts a single long pulse.
		G_STRICT_ASSM_PAIR	: boolean := false;
		G_WCLK_ALIGN		: natural range 1 to 1023 := 1023	-- sys_mode "10": WCLK edges per (re-)alignment
	);
	port (
		clk_i				: in  std_logic;		-- 1024 * fs from the PLL
		rst_i				: in  std_logic;		-- asynchronous

		sys_mode_i			: in  std_logic_vector(1 downto 0);
		i2s_i				: in  std_logic;

		aes_clk_in_i		: in  std_logic;		-- received sync signal (after MDI/MDI-X selection)
		aes_clk_gen_o		: out std_logic;		-- generated sync signal
		assm_self_tgl_o		: out std_logic;
		assm_remote_tgl_o	: out std_logic;

		wclk_readback_i		: in  std_logic;
		wclk_aligned_o		: out std_logic;		-- '0' while sys_mode "10" (re-)aligns to WCLK (no ASSM then)
		mclk_o				: out std_logic;		-- 256 * fs
		bclk_o				: out std_logic;
		wclk_o				: out std_logic
	);
end entity;

architecture rtl of aes50_clk_audio is

	-- sync signal generator: 16 PLL clocks per 64*fs period
	signal sync_period_cnt		: unsigned(16 downto 0);	-- 64*fs periods, wraps every 2048 samples
	signal assm_armed			: std_logic;				-- ASSM requested, pulses not finished yet
	signal assm_pulse			: unsigned(1 downto 0);		-- 0 normal, 1 short pulse, 2 long pulse
	signal assm_self_toggle		: std_logic;

	-- ASSM detection on the received sync signal (adjacent short/long pair or long high time)
	signal sync_in_samples		: std_logic_vector(2 downto 0);	-- last 3 samples: synchronizer + edge detector
	signal sync_in_high_cnt		: unsigned(6 downto 0);		-- length of the current high phase
	signal sync_in_low_cnt		: unsigned(6 downto 0);		-- length of the preceding low phase
	signal sync_in_high			: std_logic;
	signal prev_high_cnt		: unsigned(6 downto 0);		-- high length of the preceding pulse
	signal prev_valid			: std_logic;				-- preceding pulse period was within nominal 64*fs
	signal assm_remote_toggle	: std_logic;

	-- sys_mode "10": alignment of the ASSM to the external WCLK
	signal wclk_samples			: std_logic_vector(2 downto 0);	-- last 3 samples: synchronizer + edge detector
	signal wclk_edge_seen		: std_logic;					-- rising edge latched at 1024*fs, consumed at 64*fs
	signal wclk_align_left		: unsigned(9 downto 0);		-- remaining re-alignments after reset

	-- MCLK / BCLK / WCLK generator (master mode): BCLK runs off sync_phase (TDM: 4, I2S: 16 PLL clocks per BCLK)
	signal wclk_phase			: unsigned(9 downto 0);		-- 1024 PLL clocks per frame
	alias sync_phase is wclk_phase(3 downto 0);				-- position inside the 64*fs period (16 PLL clocks)

begin

	assm_self_tgl_o		<= assm_self_toggle;
	assm_remote_tgl_o	<= assm_remote_toggle;

	process (clk_i, rst_i)
		variable prev_period	: unsigned(7 downto 0);
		variable pair_hit		: boolean;
	begin
		if rst_i = '1' then
			sync_period_cnt		<= to_unsigned(G_ASSM_INIT, 17);
			assm_armed			<= '0';
			assm_pulse			<= "00";
			assm_self_toggle	<= '0';
			assm_remote_toggle	<= '0';
			sync_in_high_cnt	<= (others => '0');
			sync_in_low_cnt		<= (others => '0');
			sync_in_high		<= '0';
			prev_high_cnt		<= (others => '0');
			prev_valid			<= '0';
			wclk_edge_seen		<= '0';
			wclk_align_left		<= to_unsigned(G_WCLK_ALIGN, 10);
			wclk_aligned_o		<= '0';
			aes_clk_gen_o		<= '0';
			wclk_phase			<= (others => '0');
			mclk_o				<= '0';
			bclk_o				<= '0';
			wclk_o				<= '0';

		elsif rising_edge(clk_i) then
			-- (the input synchronizers sync_in_samples / wclk_samples are not reset, like v1)

			-- -------------------------------------------- received ASSM: polarity-agnostic pair or high > 8/16
			sync_in_samples <= sync_in_samples(1 downto 0) & aes_clk_in_i;
			if sync_in_samples(2 downto 1) = "01" then			-- rising edge
				prev_period := resize(prev_high_cnt, 8) + resize(sync_in_low_cnt, 8) + 2;
				if prev_period < 13 or prev_period > 19 then
					prev_valid <= '0';
				end if;
				sync_in_high_cnt	<= (others => '0');
				sync_in_high		<= '1';
			elsif sync_in_samples(2 downto 1) = "10" then		-- falling edge
				pair_hit := (prev_valid = '1') and (
					(prev_high_cnt >= 2 and prev_high_cnt <= 6 and
					 sync_in_high_cnt >= 8 and sync_in_high_cnt <= 13 and
					 resize(sync_in_high_cnt, 8) >= resize(prev_high_cnt, 8) + 3) or
					(prev_high_cnt >= 8 and prev_high_cnt <= 13 and
					 sync_in_high_cnt >= 2 and sync_in_high_cnt <= 6 and
					 resize(prev_high_cnt, 8) >= resize(sync_in_high_cnt, 8) + 3));
				if pair_hit or (not G_STRICT_ASSM_PAIR and sync_in_high_cnt > 8) then
					assm_remote_toggle <= not assm_remote_toggle;
					prev_valid <= '0';
				else
					prev_high_cnt <= sync_in_high_cnt;
					prev_valid <= '1';
				end if;
				sync_in_high	<= '0';
				sync_in_low_cnt	<= (others => '0');
			elsif sync_in_high = '1' then
				if sync_in_high_cnt /= 127 then
					sync_in_high_cnt <= sync_in_high_cnt + 1;
				end if;
			else
				if sync_in_low_cnt /= 127 then
					sync_in_low_cnt <= sync_in_low_cnt + 1;
				end if;
			end if;

			-- -------------------------------------------- self generated ASSM
			-- sample WCLK at full 1024*fs so 1-BCLK (4 PLL clock) frame-sync pulses are never missed
			if i2s_i = '0' then
				wclk_samples <= wclk_samples(1 downto 0) & wclk_readback_i;
			else										-- I2S: left channel starts with WCLK low
				wclk_samples <= wclk_samples(1 downto 0) & not wclk_readback_i;
			end if;
			if wclk_samples(2 downto 1) = "01" then
				wclk_edge_seen <= '1';
			end if;

			-- once per 64*fs period: count periods, align to WCLK in TDM slave mode
			if sync_phase = 15 then
				wclk_edge_seen <= '0';
				if sys_mode_i(1) = '0' or wclk_align_left = 0 then
					wclk_aligned_o <= '1';
				else
					wclk_aligned_o <= '0';
				end if;
				if sys_mode_i(1) = '1' and wclk_align_left /= 0 and
				   (wclk_edge_seen = '1' or wclk_samples(2 downto 1) = "01") then
					-- the edge is seen 3..18 clocks late: count 3 periods ahead so the ASSM falls before the frame
					-- start as in master mode, not into the next frame
					sync_period_cnt	<= to_unsigned(3, 17);
					wclk_align_left	<= wclk_align_left - 1;
				elsif sys_mode_i(1) = '1' and (wclk_edge_seen = '1' or wclk_samples(2 downto 1) = "01") and
					  (sync_period_cnt(5 downto 0) < 1 or sync_period_cnt(5 downto 0) > 3) then
					-- aligned, but the edge is more than one period off the expected 2 (WCLK master restarted or
					-- the PLL relocked at a new phase): align again
					sync_period_cnt	<= to_unsigned(3, 17);
					wclk_align_left	<= to_unsigned(G_WCLK_ALIGN - 1, 10);
					wclk_aligned_o	<= '0';
				else
					if sync_period_cnt = G_ASSM_SAMPLES * 64 - 1 then
						sync_period_cnt <= (others => '0');
					else
						sync_period_cnt	<= sync_period_cnt + 1;
					end if;
				end if;
			end if;

			-- ASSM every 2048 samples: request one short and one long pulse
			if (sys_mode_i = "01" or (sys_mode_i(1) = '1' and wclk_align_left = 0)) and
			   sync_period_cnt = 0 and sync_phase = 0 then
				assm_armed		<= '1';				-- the pulses start at the next sync_phase 0, as v1
			elsif assm_pulse = 2 and assm_armed = '1' and sync_phase = 15 then
				assm_armed		<= '0';
			end if;

			-- the toggle for the TDM/I2S side 8 clocks earlier, off the I2S BCLK rising edge (phase 0)
			if (sys_mode_i = "01" or (sys_mode_i(1) = '1' and wclk_align_left = 0)) and
			   sync_period_cnt = G_ASSM_SAMPLES * 64 - 1 and sync_phase = 8 then
				assm_self_toggle	<= not assm_self_toggle;
			end if;

			-- pulse sequence: normal -> short -> long -> normal
			if sync_phase = 0 and assm_armed = '1' and assm_pulse = 0 then
				assm_pulse <= "01";
			elsif sync_phase = 0 and assm_armed = '1' and assm_pulse = 1 then
				assm_pulse <= "10";
			elsif sync_phase = 15 and assm_pulse = 2 then
				assm_pulse <= "00";
			end if;

			-- short pulse 6/16, long pulse 10/16, normal 8/16
			if assm_pulse = 1 then
				if sync_phase < 6 then aes_clk_gen_o <= '1'; else aes_clk_gen_o <= '0'; end if;
			elsif assm_pulse = 2 then
				if sync_phase < 10 then aes_clk_gen_o <= '1'; else aes_clk_gen_o <= '0'; end if;
			else
				if sync_phase < 8 then aes_clk_gen_o <= '1'; else aes_clk_gen_o <= '0'; end if;
			end if;

			-- -------------------------------------------- MCLK / BCLK / WCLK
			-- WCLK phases as in v1: TDM frame from wclk_phase 1022 (32 clocks high), I2S left channel from 1016
			wclk_phase <= wclk_phase + 1;
			if sync_phase(1 downto 0) < 2 then mclk_o <= '1'; else mclk_o <= '0'; end if;
			if i2s_i = '0' then
				if wclk_phase < 30 or wclk_phase >= 1022 then wclk_o <= '1'; else wclk_o <= '0'; end if;
				if sync_phase(1 downto 0) < 2 then bclk_o <= '1'; else bclk_o <= '0'; end if;
			else
				if wclk_phase < 504 or wclk_phase >= 1016 then wclk_o <= '0'; else wclk_o <= '1'; end if;
				if sync_phase < 8 then bclk_o <= '1'; else bclk_o <= '0'; end if;
			end if;
		end if;
	end process;

end architecture;
