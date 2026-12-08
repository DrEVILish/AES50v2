-- ===========================================================================
-- Project      : AES50 VHDL IP-CORE (v2)
-- File         : <aes50_rx_deframer.vhd>
-- Author       : Markus Noll (YetAnotherElectronicsChannel)
--
-- Description  : AES50 receive deframer.  Decodes the RMII stream on the fly
--                (one dibit per 50 MHz clock) and writes the received samples
--                directly into the sample RAM and the aux words into the aux
--                RAM.  Partly received sample pairs of a logical channel are
--                kept in a small context RAM between rows.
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

-- A block (6 samples at 48k = 1 frame, 11 samples at 44.1k = 2 frames) is
-- written to sample RAM address blk_base_o + 48*s + ch.  blk_done_o pulses
-- when a block is complete; blocks are only reported after the first frame
-- with ASSM flag has been seen (sync_o = '1').  Aux word j of a block is
-- written to aux address (block number mod 2) & j.
-- Parity blocks are ignored when G_FEC_ENABLE = false (like v1); when true,
-- row-level SECDED FEC recovers single-bit / 32-bit burst errors per row.
--
-- Decoding is the mirror image of aes50_tx_framer: the position inside the
-- sample-pair chunk is tracked once per row, the received bits are shifted
-- into the channel a / channel b registers of the current LC.  A row ends in
-- the middle of a sample pair, so at the end of each block the partly
-- received pair is saved in the context RAM (one entry per LC) and restored
-- when the same LC comes again in the next row.  When the last bit of a pair
-- (b0) has been received, both samples are written to the sample RAM.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.aes50_pkg.all;

entity aes50_rx_deframer is
	generic (
		G_AW			: natural := 10;		-- sample RAM address width
		G_FEC_ENABLE	: boolean := false;		-- true: AES50-2011 row-level SECDED FEC (1-bit/32-bit burst correction per row)
		G_STRICT_HEADER	: boolean := false		-- true: require exact v3.1 / 0x01|0x11 / 0x00 / 0x00 header octets
	);
	port (
		clk_i			: in  std_logic;		-- 50 MHz RMII clock
		rst_i			: in  std_logic;

		fs48_i			: in  std_logic;		-- '1' 48k, '0' 44.1k; a change resets the receiver
		fs96_i			: in  std_logic := '0';	-- '1' (with fs48_i = '1') 96k: the 48k frame, format 0x56; ditto

		rmii_crs_dv_i	: in  std_logic;
		rmii_rxd_i		: in  std_logic_vector(1 downto 0);

		ram_we_o		: out std_logic;
		ram_addr_o		: out unsigned(G_AW - 1 downto 0);
		ram_data_o		: out std_logic_vector(23 downto 0);

		aux_we_o		: out std_logic;
		aux_addr_o		: out unsigned(7 downto 0);		-- page & word
		aux_data_o		: out std_logic_vector(15 downto 0);

		blk_done_o		: out std_logic;
		blk_base_o		: out unsigned(G_AW - 1 downto 0);
		blk_page_o		: out std_logic;				-- aux page of the block
		blk_ok_o		: out std_logic;				-- all frames of the block had a good FCS (or FEC-recovered)
		blk_assm_o		: out std_logic;				-- block started with an ASSM frame
		blk_gap_o		: out std_logic;				-- at least one frame/block was lost before this block

		frame_ok_o		: out std_logic;				-- pulse per frame with good FCS (or FEC-recovered)
		-- pulse per lost frame: bad header, bad FCS (not FEC-recovered), or cut short.
		-- Only a frame that reached its FCS completes a block (blk_done_o with blk_ok_o = '0'); the others leave no block.
		frame_err_o		: out std_logic;
		-- pulse per good frame that ended one 32-bit word early (the frames of the AES50 v1 IP and
		-- its forks: row 10's global parity block missing, its FCS right after row 10 block 30; 1430 bytes after
		-- the SFD instead of 1434). Such a frame is accepted (frame_ok_o too): the receiver never uses parity.
		frame_short_o	: out std_logic;
		-- AES50-2011 FEC status pulses (active only when G_FEC_ENABLE = true):
		-- frame_fec_corr_o pulses when a bad-FCS frame was recovered by SECDED FEC;
		-- frame_fec_uncorr_o pulses when a bad-FCS frame had an uncorrectable row error.
		frame_fec_corr_o	: out std_logic;
		frame_fec_uncorr_o	: out std_logic;
		-- format detection. At the end of every header with the AES50 EtherType and protocol
		-- id: fmt_valid_o pulses when octet 18 is a known format (0x06 / 0x46 / 0x56) and octet 21 is its
		-- CRC-8 (for the frame's ASSM flag), whatever fs48_i / fs96_i select; fmt_o holds octet 18 until the
		-- next header. fmt_bad_o pulses instead for an unknown format or a wrong CRC-8.
		fmt_valid_o		: out std_logic;
		fmt_bad_o		: out std_logic;
		fmt_o			: out std_logic_vector(7 downto 0);
		-- header octet 15 (the user octet) of the last frame with a good FCS; 0x00 after reset.
		-- Frames with a bad FCS, cut short or with a header that does not match never change it.
		user_o			: out std_logic_vector(7 downto 0);
		sync_o			: out std_logic
	);
end entity;

architecture rtl of aes50_rx_deframer is

	type state_t is (S_IDLE, S_PREAMBLE, S_HEADER, S_PAYLOAD, S_FCS, S_SKIP);
	type pair_ctx_ram_t is array (0 to 31) of std_logic_vector(47 downto 0);
	type syn_arr_t is array (0 to 4) of std_logic_vector(31 downto 0);
	type row_buf_t is array (0 to 63) of std_logic_vector(31 downto 0);

	-- RMII inputs registered (IO register)
	signal rx_dv_r				: std_logic;
	signal rx_dv_prev			: std_logic;
	signal rxd_r				: std_logic_vector(1 downto 0);

	signal state				: state_t;
	signal step_cnt				: unsigned(6 downto 0);		-- dibit counter in header / FCS
	signal hdr_shift			: std_logic_vector(7 downto 0);	-- header octet being received
	signal header_ok			: std_logic;				-- EtherType, protocol, version, type and audio format match
	signal frame_assm			: std_logic;				-- ASSM flag of the current frame
	signal eth_ok				: std_logic;				-- EtherType and protocol id match
	signal hdr_meta_ok			: std_logic;				-- octets 16, 17, 19, 20 are valid AES50 audio values
	signal hdr_crc8				: std_logic_vector(7 downto 0);	-- running CRC-8 over octets 16..20
	signal hdr_fmt				: std_logic_vector(7 downto 0);	-- octet 18
	signal hdr_user				: std_logic_vector(7 downto 0);	-- octet 15, to user_o if the FCS is good
	signal fcs_crc				: std_logic_vector(31 downto 0);
	signal fcs_ok				: std_logic;
	-- the CRC after row 10 block 30 and whether row 10 block 31 matched it as an FCS
	signal crc30				: std_logic_vector(31 downto 0);
	signal short_ok				: std_logic;

	-- block bookkeeping
	signal synced				: std_logic;				-- an ASSM frame has been seen
	signal second_half			: std_logic;				-- 44.1k: second frame of the block
	signal fs_q					: std_logic_vector(1 downto 0);	-- fs96_i & fs48_i one clock ago
	signal block_base			: unsigned(G_AW - 1 downto 0);	-- RAM address of the block being received
	signal aux_page				: std_logic;				-- aux RAM page of the block being received
	signal block_ok				: std_logic;
	signal block_assm			: std_logic;

	-- payload position (same meaning as in aes50_tx_framer)
	signal dibit_idx			: unsigned(3 downto 0);
	signal block_idx			: unsigned(4 downto 0);
	signal row_idx				: unsigned(3 downto 0);
	signal row_sample			: unsigned(3 downto 0);
	signal row_bit				: unsigned(5 downto 0);
	signal next_row_sample		: unsigned(3 downto 0);
	signal next_row_bit			: unsigned(5 downto 0);
	signal chunk_bit			: unsigned(5 downto 0);
	signal use_pair1			: std_logic;
	signal bit0_idx				: unsigned(5 downto 0);
	signal bit1_idx				: unsigned(5 downto 0);
	signal row_addr				: unsigned(G_AW - 1 downto 0);	-- block_base + 48*row_sample (registered)
	signal ch_ofs				: unsigned(G_AW - 1 downto 0);	-- 2 * LC of the current block

	-- sample pair being assembled (channel a / b of the current LC) and the
	-- context RAM holding the partly received pair of every LC
	signal pair_a, pair_b		: std_logic_vector(23 downto 0);
	signal pair_ctx_ram			: pair_ctx_ram_t;
	attribute ram_style : string;
	attribute ram_style of pair_ctx_ram : signal is "distributed";
	signal ctx_rd_lc			: unsigned(4 downto 0);
	signal ctx_rd_data			: std_logic_vector(47 downto 0);

	-- sample RAM write sequence (channel a, then channel b)
	signal wr_step				: unsigned(1 downto 0);
	signal wr_addr				: unsigned(G_AW - 1 downto 0);
	signal wr_b_data			: std_logic_vector(23 downto 0);

	-- aux: LC24/LC25 bits of the row and the write sequence of 4 words
	signal aux_lc24				: std_logic_vector(31 downto 0);
	signal aux_lc25				: std_logic_vector(31 downto 0);
	signal aux_wr_left			: unsigned(2 downto 0);
	signal aux_word_addr		: unsigned(6 downto 0);
	signal aux_words			: std_logic_vector(63 downto 0);

	-- AES50-2011 row-level SECDED FEC (only synthesized when G_FEC_ENABLE = true)
	signal fec_cur_word			: std_logic_vector(31 downto 0);
	signal syn_p				: syn_arr_t;
	signal syn_g				: std_logic_vector(31 downto 0);
	signal row_buf_we			: std_logic;
	signal row_buf_waddr		: unsigned(5 downto 0);
	signal row_buf_wdata		: std_logic_vector(31 downto 0);
	signal row_buf_raddr		: unsigned(5 downto 0);
	signal row_buf_rdata		: std_logic_vector(31 downto 0);

	signal drain_active			: std_logic;
	signal drain_prefetch		: std_logic;
	signal drain_finishing		: std_logic;
	signal wr_bank				: std_logic;
	signal drain_bank			: std_logic;
	signal drain_aux_page		: std_logic;
	signal drain_last_row		: std_logic;
	signal drain_blk			: unsigned(4 downto 0);
	signal drain_dibit			: unsigned(3 downto 0);
	signal drain_word			: std_logic_vector(31 downto 0);
	signal drain_syn_p			: syn_arr_t;
	signal drain_syn_g			: std_logic_vector(31 downto 0);
	signal drain_row_bit		: unsigned(5 downto 0);
	signal drain_row_addr		: unsigned(G_AW - 1 downto 0);
	signal drain_ch_ofs			: unsigned(G_AW - 1 downto 0);
	signal drain_synced			: std_logic;
	signal frame_aux_start		: unsigned(6 downto 0);
	signal frame_fec_uncorr		: std_logic;
	signal drain_fcs_full_ok	: std_logic;
	signal drain_fcs_short_ok	: std_logic;
	signal fcs_dv_seen			: std_logic;		-- carrier seen during the full-length FCS word
	signal drain_fcs_dv_seen	: std_logic;		-- a full-length frame: only then can FEC repair it
	signal drain_short_bypass	: std_logic;
	signal drain_blk_complete	: std_logic;
	signal drain_blk_ok			: std_logic;
	signal drain_blk_assm		: std_logic;
	signal rx_gap				: std_logic := '1';		-- frame/block lost since the last good block reached S_FCS
	signal drain_blk_gap		: std_logic := '1';
	signal drain_blk_synced		: std_logic;
	signal drain_blk_base		: unsigned(G_AW - 1 downto 0);
	signal drain_blk_page		: std_logic;
	signal drain_hdr_user		: std_logic_vector(7 downto 0);
	signal err_pending			: std_logic := '0';		-- queued second frame_err_o if two errors coincide

	function next_data_block(blk : unsigned(4 downto 0)) return unsigned is
		variable b : natural := to_integer(blk);
	begin
		case b is
			when 14 => return to_unsigned(16, 5);
			when 22 => return to_unsigned(24, 5);
			when 26 => return to_unsigned(28, 5);
			when others => return blk + 1;
		end case;
	end function;


	-- shift one received bit into the sample pair if it is an audio bit
	-- (stream index n: even = channel a, odd = channel b, >= 48 = U/C/M/pad)
	procedure shift_in_bit(n : in unsigned(5 downto 0); bitv : in std_logic;
						   a, b : inout std_logic_vector(23 downto 0)) is
	begin
		if n < 48 then
			if n(0) = '0' then
				a := a(22 downto 0) & bitv;
			else
				b := b(22 downto 0) & bitv;
			end if;
		end if;
	end procedure;

begin

	sync_o <= synced;

	-- context RAM read port (registered)
	process (clk_i)
	begin
		if rising_edge(clk_i) then
			ctx_rd_data <= pair_ctx_ram(to_integer(ctx_rd_lc));
		end if;
	end process;

	-- ping-pong 2-row buffer for SECDED FEC (not inferred when G_FEC_ENABLE = false)
	gen_fec_buf : if G_FEC_ENABLE generate
		signal row_buf : row_buf_t := (others => (others => '0'));
		attribute ram_style of row_buf : signal is "distributed";
	begin
		process (clk_i)
		begin
			if rising_edge(clk_i) then
				if row_buf_we = '1' then
					row_buf(to_integer(row_buf_waddr)) <= row_buf_wdata;
				end if;
				row_buf_rdata <= row_buf(to_integer(row_buf_raddr));
			end if;
		end process;
	end generate;
	gen_no_fec_buf : if not G_FEC_ENABLE generate
		row_buf_rdata <= (others => '0');
	end generate;

	process (clk_i)
		variable new_chunk_bit	: unsigned(5 downto 0);
		variable bit_sum		: unsigned(6 downto 0);
		variable new_a, new_b	: std_logic_vector(23 downto 0);
		variable blk_kind		: natural range 0 to 4;
		variable next_block		: unsigned(4 downto 0);
		variable block_complete	: boolean;
		variable frame_good		: boolean;
		variable rx_err_now		: boolean;
		variable fec_err_now	: boolean;
		variable aux64			: std_logic_vector(63 downto 0);
		variable new_lc25		: std_logic_vector(31 downto 0);
		variable hdr_octet		: std_logic_vector(7 downto 0);
		variable hdr_crc_ok		: boolean;
		variable v_syn_p		: syn_arr_t;
		variable v_syn_g		: std_logic_vector(31 downto 0);
		variable d_word			: std_logic_vector(31 downto 0);
		variable d_raw			: std_logic_vector(1 downto 0);
		variable d_corr			: std_logic_vector(1 downto 0);
		variable s0, s1			: unsigned(4 downto 0);
		variable g0, g1			: std_logic;
		variable c0, c1			: std_logic;
		variable d_next_blk		: unsigned(4 downto 0);
		variable fec_recovered	: boolean;
		variable upk_en			: boolean;
		variable upk_blk		: unsigned(4 downto 0);
		variable upk_dibit		: unsigned(3 downto 0);
		variable upk_data		: std_logic_vector(1 downto 0);
		variable upk_synced		: std_logic;
		variable upk_row_addr	: unsigned(G_AW - 1 downto 0);
		variable upk_ch_ofs		: unsigned(G_AW - 1 downto 0);
		variable upk_row_bit	: unsigned(5 downto 0);
		variable upk_end_row	: boolean;
		variable upk_next_rbit	: unsigned(5 downto 0);
	begin
		if rising_edge(clk_i) then

			rx_dv_r		<= rmii_crs_dv_i;
			rx_dv_prev	<= rx_dv_r;
			rxd_r		<= rmii_rxd_i;

			ram_we_o			<= '0';
			aux_we_o			<= '0';
			row_buf_we			<= '0';
			blk_done_o			<= '0';
			frame_ok_o			<= '0';
			frame_short_o		<= '0';
			frame_err_o			<= '0';
			frame_fec_corr_o	<= '0';
			frame_fec_uncorr_o	<= '0';
			fmt_valid_o			<= '0';
			fmt_bad_o			<= '0';
			block_complete		:= false;
			frame_good			:= false;
			rx_err_now			:= false;
			fec_err_now			:= false;
			upk_en				:= false;

			case state is

				-- ------------------------------------------------------------
				when S_IDLE =>
					if rx_dv_r = '1' and rxd_r = "01" then
						state <= S_PREAMBLE;
					end if;

				when S_PREAMBLE =>
					if rx_dv_r = '0' then
						state <= S_IDLE;
					elsif rxd_r = "11" then					-- SFD
						state		<= S_HEADER;
						step_cnt	<= (others => '0');
						fcs_crc		<= (others => '1');
						hdr_crc8	<= x"FF";
						header_ok	<= '1';
						eth_ok		<= '1';
						hdr_meta_ok	<= '1';
						frame_assm	<= '0';
					elsif rxd_r /= "01" then
						state <= S_IDLE;
					end if;

				-- ------------------------------------------------------------
				when S_HEADER =>							-- 22 octets = 88 dibits
					if rx_dv_r = '0' then
						state		<= S_IDLE;
						rx_err_now	:= true;
						block_ok	<= '0';
						if fs48_i = '0' then
							synced		<= '0';
							second_half	<= '0';
						end if;
					else
						fcs_crc <= crc32_d2(fcs_crc, rxd_r);
						if step_cnt >= 64 and step_cnt <= 83 then	-- octets 16..20 covered by header CRC-8
							hdr_crc8 <= crc8_d2(hdr_crc8, rxd_r);
						end if;
						hdr_shift	<= rxd_r & hdr_shift(7 downto 2);
						step_cnt	<= step_cnt + 1;
						if step_cnt(1 downto 0) = "11" then		-- octet complete: rxd_r & hdr_shift(7..2)
							hdr_octet := rxd_r & hdr_shift(7 downto 2);
							case to_integer(step_cnt(6 downto 2)) is
								when 12 => if hdr_octet /= x"88" then header_ok <= '0'; eth_ok <= '0'; end if;
								when 13 => if hdr_octet /= x"DD" then header_ok <= '0'; eth_ok <= '0'; end if;
								when 14 => if hdr_octet /= x"01" then header_ok <= '0'; eth_ok <= '0'; end if;
								when 15 => hdr_user <= hdr_octet;
								when 16 =>						-- protocol version (strict: 3.1 only)
									if G_STRICT_HEADER and hdr_octet /= x"31" then
										header_ok	<= '0';
										hdr_meta_ok	<= '0';
									end if;
								when 17 =>						-- frame type / flags: bit 0 audio, bit 4 ASSM
									frame_assm <= hdr_octet(4);
									if hdr_octet(0) = '0' or
									   (G_STRICT_HEADER and hdr_octet /= x"01" and hdr_octet /= x"11") then
										header_ok	<= '0';
										hdr_meta_ok	<= '0';
									end if;
								when 18 =>						-- audio format must match fs_mode
									hdr_fmt <= hdr_octet;
									if (fs96_i = '1' and hdr_octet /= FMT_96K) or
									   (fs96_i = '0' and fs48_i = '1' and hdr_octet /= FMT_48K) or
									   (fs48_i = '0' and hdr_octet /= FMT_44K1) then
										header_ok <= '0';
									end if;
								when 19 | 20 =>					-- structure / reserved octets
									if G_STRICT_HEADER and hdr_octet /= x"00" then
										header_ok	<= '0';
										hdr_meta_ok	<= '0';
									end if;
								when others => null;
							end case;
						end if;

						if step_cnt = 85 then					-- start position of rows 0 and 1
							row_idx		<= (others => '0');
							block_idx	<= (others => '0');
							dibit_idx	<= (others => '0');
							-- 44.1k: second frame of a block (row 11 = chunk 5, bit 32) unless this is an ASSM frame
							if fs48_i = '0' and second_half = '1' and frame_assm = '0' then
								row_sample	<= to_unsigned(5, 4);
								row_bit		<= to_unsigned(32, 6);
								bit_sum		:= to_unsigned(64, 7);
							else
								row_sample	<= (others => '0');
								row_bit		<= (others => '0');
								bit_sum		:= to_unsigned(32, 7);
							end if;
							if bit_sum >= chunk_len(fs48_i) then
								next_row_bit <= resize(bit_sum - chunk_len(fs48_i), 6);
								if fs48_i = '0' and second_half = '1' and frame_assm = '0' then
									next_row_sample <= to_unsigned(6, 4);
								else
									next_row_sample <= to_unsigned(1, 4);
								end if;
							else
								next_row_bit	<= resize(bit_sum, 6);
								next_row_sample	<= (others => '0');
							end if;
							if not G_FEC_ENABLE then
								ctx_rd_lc <= (others => '0');	-- context of LC0
							end if;
						end if;

						if step_cnt = 87 then
							step_cnt <= (others => '0');
							hdr_crc_ok := (hdr_crc8 = (rxd_r & hdr_shift(7 downto 2)));
							if eth_ok = '1' then
								fmt_o <= hdr_fmt;
								-- step 87 completes octet 21 (the header CRC-8 over octets 16..20)
								if hdr_crc_ok and hdr_meta_ok = '1' and
								   (hdr_fmt = FMT_44K1 or hdr_fmt = FMT_48K or hdr_fmt = FMT_96K) then
									fmt_valid_o <= '1';
								else
									fmt_bad_o <= '1';
								end if;
							end if;
							if header_ok = '0' or not hdr_crc_ok then
								state		<= S_SKIP;
								rx_err_now	:= true;
								block_ok	<= '0';
								if fs48_i = '0' then			-- a lost half loses the two-frame phase; wait for ASSM
									synced		<= '0';
									second_half	<= '0';
								end if;
							else
								state <= S_PAYLOAD;
								if frame_assm = '1' then			-- an ASSM frame starts a block
									synced		<= '1';
									second_half	<= '0';
								end if;
								if fs48_i = '1' then				-- 48k / 96k: every frame is a whole block, no ASSM needed
									synced		<= '1';
								end if;
								if frame_assm = '1' or fs48_i = '1' or second_half = '0' then
									block_ok	<= '1';
									block_assm	<= frame_assm;
								end if;
								ch_ofs <= (others => '0');
								if G_FEC_ENABLE then
									if fs48_i = '0' and second_half = '1' and frame_assm = '0' then
										frame_aux_start <= to_unsigned(C_AUX_WORDS_PER_FRAME, 7);
									else
										frame_aux_start <= (others => '0');
									end if;
								else
									new_chunk_bit	:= row_bit;
									chunk_bit		<= new_chunk_bit;
									bit0_idx		<= chunk_index(new_chunk_bit, fs48_i);
									bit1_idx		<= chunk_index(new_chunk_bit + 1, fs48_i);
									use_pair1		<= '0';
									if fs48_i = '0' and second_half = '1' and frame_assm = '0' then
										aux_word_addr <= to_unsigned(C_AUX_WORDS_PER_FRAME, 7);
									else
										aux_word_addr <= (others => '0');
									end if;
								end if;
							end if;
						end if;
					end if;

				-- ------------------------------------------------------------
				when S_PAYLOAD =>
					fcs_crc <= crc32_d2(fcs_crc, rxd_r);

					if not G_FEC_ENABLE then
						upk_en			:= true;
						upk_blk			:= block_idx;
						upk_dibit		:= dibit_idx;
						upk_data		:= rxd_r;
						upk_synced		:= synced;
						upk_row_addr	:= row_addr;
						upk_ch_ofs		:= ch_ofs;
						upk_row_bit		:= row_bit;
						upk_end_row		:= (block_idx = 31 and dibit_idx = 15 and row_idx /= C_ROWS_PER_FRAME - 1);
						upk_next_rbit	:= next_row_bit;

						-- read the context of the next block's LC
						if dibit_idx = 14 then
							if block_idx = 31 then
								next_block := (others => '0');
							else
								next_block := block_idx + 1;
							end if;
							ctx_rd_lc <= block_lc(next_block);
						end if;
					else
						-- FEC frontend: shift 32-bit block word and update 6x32-bit SECDED syndromes
						fec_cur_word <= rxd_r & fec_cur_word(31 downto 2);
						for k in 0 to 4 loop
							if block_idx(k) = '0' then
								if block_idx = 0 then
									v_syn_p(k) := rxd_r & syn_p(k)(31 downto 2);
								else
									v_syn_p(k) := (syn_p(k)(1 downto 0) xor rxd_r) & syn_p(k)(31 downto 2);
								end if;
							else
								v_syn_p(k) := syn_p(k)(1 downto 0) & syn_p(k)(31 downto 2);
							end if;
							syn_p(k) <= v_syn_p(k);
						end loop;
						if block_idx = 0 then
							v_syn_g := rxd_r & syn_g(31 downto 2);
						else
							v_syn_g := (syn_g(1 downto 0) xor rxd_r) & syn_g(31 downto 2);
						end if;
						syn_g <= v_syn_g;
						if dibit_idx = 15 then
							row_buf_we		<= '1';
							row_buf_waddr	<= wr_bank & block_idx;
							row_buf_wdata	<= rxd_r & fec_cur_word(31 downto 2);
						end if;
					end if;

					-- end of block
					dibit_idx <= dibit_idx + 1;
					if dibit_idx = 15 then
						if block_idx = 31 then
							if G_FEC_ENABLE then
								-- launch SECDED correction & unpack drain for the completed row.
								-- On a v1-style short frame, row 10 block 31 is the Ethernet FCS (not global parity),
								-- so zero the syndromes for row 10 when the short-frame FCS already matched.
								if row_idx = C_ROWS_PER_FRAME - 1 and short_ok = '1' and rxd_r = not crc30(1 downto 0) then
									for k in 0 to 4 loop
										drain_syn_p(k) <= (others => '0');
									end loop;
									drain_syn_g			<= (others => '0');
									drain_short_bypass	<= '1';
								else
									for k in 0 to 4 loop
										drain_syn_p(k) <= not v_syn_p(k);
									end loop;
									drain_syn_g			<= not v_syn_g;
									drain_short_bypass	<= '0';
								end if;
								drain_active	<= '1';
								drain_prefetch	<= '1';
								drain_bank		<= wr_bank;
								wr_bank			<= not wr_bank;
								drain_blk		<= (others => '0');
								drain_dibit		<= (others => '0');
								drain_row_bit	<= row_bit;
								chunk_bit		<= row_bit;
								bit0_idx		<= chunk_index(row_bit, fs48_i);
								bit1_idx		<= chunk_index(row_bit + 1, fs48_i);
								use_pair1		<= '0';
								drain_row_addr	<= row_addr;
								drain_ch_ofs	<= (others => '0');
								drain_synced	<= synced;
								drain_aux_page	<= aux_page;
								row_buf_raddr	<= wr_bank & "00000";
								ctx_rd_lc		<= (others => '0');
								if row_idx = 0 then
									aux_word_addr		<= frame_aux_start;
									frame_fec_uncorr	<= '0';
								end if;
								if row_idx = C_ROWS_PER_FRAME - 1 then
									drain_last_row <= '1';
								else
									drain_last_row <= '0';
								end if;
							end if;
							block_idx <= (others => '0');
							if row_idx = C_ROWS_PER_FRAME - 1 then
								state		<= S_FCS;
								step_cnt	<= (others => '0');
								fcs_ok		<= '1';
							else
								row_idx			<= row_idx + 1;
								row_sample		<= next_row_sample;
								row_bit			<= next_row_bit;
								bit_sum := resize(next_row_bit, 7) + 32;
								if bit_sum >= chunk_len(fs48_i) then
									next_row_bit	<= resize(bit_sum - chunk_len(fs48_i), 6);
									next_row_sample	<= next_row_sample + 1;
								else
									next_row_bit	<= resize(bit_sum, 6);
								end if;
							end if;
							ch_ofs <= (others => '0');
						else
							block_idx	<= block_idx + 1;
							ch_ofs		<= resize(block_lc(block_idx + 1) & '0', G_AW);
						end if;
					end if;

					-- a frame one word short sends its FCS where row 10 block 31 would be
					if row_idx = C_ROWS_PER_FRAME - 1 and block_idx = 30 and dibit_idx = 15 then
						crc30		<= crc32_d2(fcs_crc, rxd_r);
						short_ok	<= '1';
					elsif row_idx = C_ROWS_PER_FRAME - 1 and block_idx = 31 then
						if rxd_r /= not crc30(1 downto 0) then
							short_ok <= '0';
						end if;
						crc30 <= "00" & crc30(31 downto 2);
					end if;

					-- carrier lost inside the frame (2 consecutive low RMII CRS_DV clocks to ride out PHY elastic-FIFO
					-- toggling at EOF; row 10 block 31 is skipped so a short frame's FCS finishes in S_FCS)
					if rx_dv_r = '0' and rx_dv_prev = '0' and not (row_idx = C_ROWS_PER_FRAME - 1 and block_idx = 31) then
						state		<= S_IDLE;
						rx_err_now	:= true;
						block_ok	<= '0';
						if G_FEC_ENABLE then
							if row_idx /= 0 then
								drain_active	<= '0';
								drain_finishing	<= '0';
							end if;
						end if;
						-- A cut frame loses the two-frame phase at 44.1k; wait for ASSM.
						if fs48_i = '0' then
							synced		<= '0';
							second_half	<= '0';
						end if;
					end if;

				-- ------------------------------------------------------------
				when S_FCS =>								-- compare with the computed CRC
					-- A short frame must have ended before this word, even when CRS_DV toggles over an FCS.
					if rx_dv_r = '1' then
						short_ok <= '0';
					end if;
					if rxd_r /= not fcs_crc(1 downto 0) then
						fcs_ok <= '0';
					end if;
					fcs_crc  <= "00" & fcs_crc(31 downto 2);
					step_cnt <= step_cnt + 1;
					-- CRS_DV may toggle over a full frame's FCS, but a frame that ended before it shows none
					if step_cnt = 0 then fcs_dv_seen <= rx_dv_r; else fcs_dv_seen <= fcs_dv_seen or rx_dv_r; end if;
					if step_cnt = 15 then
						state <= S_SKIP;
						if G_FEC_ENABLE then
							drain_fcs_dv_seen <= fcs_dv_seen or rx_dv_r;
							if rxd_r = not fcs_crc(1 downto 0) and fcs_ok = '1' then
								drain_fcs_full_ok <= '1';
							else
								drain_fcs_full_ok <= '0';
							end if;
							if short_ok = '1' and rx_dv_r = '0' then
								drain_fcs_short_ok <= '1';
							else
								drain_fcs_short_ok <= '0';
							end if;
							if fs48_i = '1' or second_half = '1' then
								drain_blk_complete <= '1';
							else
								drain_blk_complete <= '0';
							end if;
							drain_blk_ok		<= block_ok;
							drain_blk_assm		<= block_assm;
							drain_blk_gap		<= rx_gap;
							drain_blk_synced	<= synced;
							drain_blk_base		<= block_base;
							drain_blk_page		<= aux_page;
							drain_hdr_user		<= hdr_user;
							if (fs48_i = '1' or second_half = '1') and synced = '1' then
								block_base	<= block_base + to_unsigned(block_words(fs48_i) mod 2 ** G_AW, G_AW);
								aux_page	<= not aux_page;
								if block_ok = '1' then
									rx_gap <= '0';
								end if;
							end if;
						else
							frame_good := (rxd_r = not fcs_crc(1 downto 0) and fcs_ok = '1') or
								(short_ok = '1' and rx_dv_r = '0');
							if frame_good then
								frame_ok_o	<= '1';
								user_o		<= hdr_user;
								if not (rxd_r = not fcs_crc(1 downto 0) and fcs_ok = '1') then
									frame_short_o <= '1';
								end if;
							else
								rx_err_now	:= true;
								block_ok	<= '0';
							end if;
							if fs48_i = '1' or second_half = '1' then
								block_complete := true;
							end if;
						end if;
						second_half <= not second_half;
					end if;

				-- ------------------------------------------------------------
				when S_SKIP =>								-- wait for the end of the carrier
					if rx_dv_r = '0' and rx_dv_prev = '0' then
						state <= S_IDLE;
					end if;

			end case;

			-- ----------------------------------------------------------------
			-- AES50-2011 SECDED FEC row drain (G_FEC_ENABLE = true)
			if G_FEC_ENABLE and drain_active = '1' then
				if drain_prefetch = '1' then
					drain_prefetch <= '0';
				else
					if drain_dibit = 0 then
						d_word := row_buf_rdata;
					else
						d_word := drain_word;
					end if;
					d_raw := d_word(1 downto 0);
					drain_word <= "00" & d_word(31 downto 2);

					-- inspect syndromes for the current dibit (bit 0 and bit 1)
					s0 := drain_syn_p(4)(0) & drain_syn_p(3)(0) & drain_syn_p(2)(0) & drain_syn_p(1)(0) & drain_syn_p(0)(0);
					g0 := drain_syn_g(0);
					s1 := drain_syn_p(4)(1) & drain_syn_p(3)(1) & drain_syn_p(2)(1) & drain_syn_p(1)(1) & drain_syn_p(0)(1);
					g1 := drain_syn_g(1);

					-- classify row errors once across all 32 bit columns (during block 0)
					if drain_blk = 0 then
						if (g0 = '0' and s0 /= 0) or (g1 = '0' and s1 /= 0) then
							frame_fec_uncorr <= '1';
						end if;
					end if;

					-- apply single-bit correction if syndrome points to this block
					if g0 = '1' and s0 /= 0 and (not s0) = drain_blk then c0 := '1'; else c0 := '0'; end if;
					if g1 = '1' and s1 /= 0 and (not s1) = drain_blk then c1 := '1'; else c1 := '0'; end if;
					d_corr := (d_raw(1) xor c1) & (d_raw(0) xor c0);

					-- rotate syndromes right by 2 bits so next dibit is at (1 downto 0)
					for k in 0 to 4 loop
						drain_syn_p(k) <= drain_syn_p(k)(1 downto 0) & drain_syn_p(k)(31 downto 2);
					end loop;
					drain_syn_g <= drain_syn_g(1 downto 0) & drain_syn_g(31 downto 2);

					upk_en			:= true;
					upk_blk			:= drain_blk;
					upk_dibit		:= drain_dibit;
					upk_data		:= d_corr;
					upk_synced		:= drain_synced;
					upk_row_addr	:= drain_row_addr;
					upk_ch_ofs		:= drain_ch_ofs;
					upk_row_bit		:= drain_row_bit;
					upk_end_row		:= false;
					upk_next_rbit	:= drain_row_bit;

					if drain_dibit = 14 and drain_blk /= 28 then
						d_next_blk		:= next_data_block(drain_blk);
						row_buf_raddr	<= drain_bank & d_next_blk;
						ctx_rd_lc		<= block_lc(d_next_blk);
					end if;

					drain_dibit <= drain_dibit + 1;
					if drain_dibit = 15 then
						if drain_blk = 28 then
							drain_active <= '0';
							if drain_last_row = '1' then
								-- wait for the final 4 aux words of row 10 to finish writing before reporting
								drain_finishing <= '1';
							end if;
						else
							d_next_blk		:= next_data_block(drain_blk);
							drain_blk		<= d_next_blk;
							drain_ch_ofs	<= resize(block_lc(d_next_blk) & '0', G_AW);
						end if;
					end if;
				end if;
			end if;

			-- ----------------------------------------------------------------
			-- unified sample-pair and aux unpacker (shared between direct RX and FEC drain)
			if upk_en then
				blk_kind := block_kind(upk_blk);
				if upk_dibit = 0 and blk_kind = K_AUDIO then		-- continue the LC's sample pair
					new_a := ctx_rd_data(47 downto 24);
					new_b := ctx_rd_data(23 downto 0);
				else
					new_a := pair_a;
					new_b := pair_b;
				end if;

				if blk_kind = K_AUDIO then
					shift_in_bit(bit0_idx, upk_data(0), new_a, new_b);
					shift_in_bit(bit1_idx, upk_data(1), new_a, new_b);
					-- sample pair complete (b0 received): start the two writes
					if (bit0_idx = 47 or bit1_idx = 47) and upk_synced = '1' then
						wr_step <= "01";
						if use_pair1 = '1' then
							wr_addr <= upk_row_addr + C_AUDIO_CHANNELS + upk_ch_ofs;
						else
							wr_addr <= upk_row_addr + upk_ch_ofs;
						end if;
						ram_data_o	<= new_a;
						wr_b_data	<= new_b;
					end if;
				end if;
				pair_a <= new_a;
				pair_b <= new_b;

				if blk_kind = K_AUX_EVEN then
					aux_lc24 <= upk_data & aux_lc24(31 downto 2);
				end if;
				new_lc25 := upk_data & aux_lc25(31 downto 2);
				if blk_kind = K_AUX_ODD then
					aux_lc25 <= new_lc25;
				end if;

				-- advance the position inside the sample-pair chunk
				if resize(chunk_bit, 7) + 2 = chunk_len(fs48_i) then
					new_chunk_bit	:= (others => '0');
					use_pair1		<= '1';
				else
					new_chunk_bit	:= chunk_bit + 2;
				end if;

				if upk_dibit = 15 then
					if blk_kind = K_AUDIO then					-- save the partly received pair
						pair_ctx_ram(to_integer(block_lc(upk_blk))) <= new_a & new_b;
					end if;
					if blk_kind = K_AUX_ODD then				-- 4 aux words of this row are complete
						for i in 0 to 31 loop
							aux64(2 * i)		:= aux_lc24(i);
							aux64(2 * i + 1)	:= new_lc25(i);
						end loop;
						aux_words	<= aux64;
						aux_wr_left	<= "100";
					end if;
					if upk_end_row then
						new_chunk_bit := upk_next_rbit;
					else
						new_chunk_bit := upk_row_bit;
					end if;
					use_pair1 <= '0';
				end if;
				chunk_bit	<= new_chunk_bit;
				bit0_idx	<= chunk_index(new_chunk_bit, fs48_i);
				bit1_idx	<= chunk_index(new_chunk_bit + 1, fs48_i);
			end if;

			-- complete the FEC frame once row 10's final aux writes have drained
			if G_FEC_ENABLE and drain_finishing = '1' and aux_wr_left = 0 then
				drain_finishing <= '0';
				-- a short frame or one cut before its FCS has the FCS (or nothing) in place of row 10's global parity:
				-- FEC cannot check row 10 there, so only a full-length frame may be repaired
				fec_recovered := (drain_fcs_full_ok = '0') and (drain_fcs_short_ok = '0') and
								 (frame_fec_uncorr = '0') and (drain_short_bypass = '0') and (drain_fcs_dv_seen = '1');
				frame_good := (drain_fcs_full_ok = '1') or (drain_fcs_short_ok = '1') or fec_recovered;
				if frame_good then
					frame_ok_o <= '1';
					if drain_fcs_full_ok = '1' or drain_fcs_short_ok = '1' then
						user_o <= drain_hdr_user;
					end if;
					if drain_fcs_short_ok = '1' and drain_fcs_full_ok = '0' then
						frame_short_o <= '1';
					end if;
					if fec_recovered then
						frame_fec_corr_o <= '1';
					end if;
				else
					fec_err_now			:= true;
					frame_fec_uncorr_o	<= '1';
					rx_gap				<= '1';
					if drain_blk_complete = '0' and second_half = '1' then
						block_ok <= '0';
					end if;
				end if;
				if drain_blk_complete = '1' and drain_blk_synced = '1' then
					blk_done_o	<= '1';
					blk_base_o	<= drain_blk_base;
					blk_page_o	<= drain_blk_page;
					blk_assm_o	<= drain_blk_assm;
					blk_gap_o	<= drain_blk_gap;
					if not frame_good or drain_blk_ok = '0' then
						blk_ok_o <= '0';
						rx_gap	 <= '1';
					else
						blk_ok_o <= drain_blk_ok;
					end if;
				end if;
			end if;

			if rx_err_now then
				rx_gap <= '1';
			end if;

			-- emit frame_err_o (arbitrating simultaneous frontend + FEC completion errors)
			if rx_err_now and fec_err_now then
				frame_err_o <= '1';
				err_pending <= '1';
			elsif rx_err_now or fec_err_now then
				frame_err_o <= '1';
			elsif err_pending = '1' then
				frame_err_o <= '1';
				err_pending <= '0';
			end if;

			-- non-FEC mode: report a complete block, then continue in the ring / next aux page
			if not G_FEC_ENABLE and block_complete and synced = '1' then
				blk_done_o	<= '1';
				blk_base_o	<= block_base;
				blk_page_o	<= aux_page;
				blk_assm_o	<= block_assm;
				blk_gap_o	<= rx_gap;
				if not frame_good or block_ok = '0' then
					blk_ok_o <= '0';
					rx_gap	 <= '1';
				else
					blk_ok_o <= block_ok;
					rx_gap	 <= '0';
				end if;
				block_base	<= block_base + to_unsigned(block_words(fs48_i) mod 2 ** G_AW, G_AW);
				aux_page	<= not aux_page;
			end if;

			-- sample RAM writes: channel a at wr_addr, channel b at wr_addr + 1
			case wr_step is
				when "01" =>
					ram_we_o	<= '1';
					ram_addr_o	<= wr_addr;
					wr_step		<= "10";
				when "10" =>
					ram_we_o	<= '1';
					ram_addr_o	<= wr_addr + 1;
					ram_data_o	<= wr_b_data;
					wr_step		<= "00";
				when others => null;
			end case;

			-- aux RAM writes: 4 words per row
			if aux_wr_left /= 0 then
				if (not G_FEC_ENABLE and synced = '1') or (G_FEC_ENABLE and drain_synced = '1') then
					aux_we_o <= '1';
				end if;
				if G_FEC_ENABLE then
					aux_addr_o <= drain_aux_page & aux_word_addr;
				else
					aux_addr_o <= aux_page & aux_word_addr;
				end if;
				aux_data_o		<= aux_words(15 downto 0);
				aux_words		<= x"0000" & aux_words(63 downto 16);
				aux_word_addr	<= aux_word_addr + 1;
				aux_wr_left		<= aux_wr_left - 1;
			end if;

			row_addr <= block_base + mul48(row_sample, G_AW);

			-- A rate change resets the receiver: the 44.1k two-frame phase and any frame or drain in flight were
			-- decoded with the old layout.
			fs_q <= fs96_i & fs48_i;
			if rst_i = '1' or fs_q /= (fs96_i & fs48_i) then
				rx_dv_prev			<= '0';
				err_pending			<= '0';
				wr_bank				<= '0';
				rx_gap				<= '1';
				drain_blk_gap		<= '1';
				blk_gap_o			<= '1';
				state				<= S_IDLE;
				synced				<= '0';
				second_half			<= '0';
				block_base			<= (others => '0');
				aux_page			<= '0';
				wr_step				<= "00";
				aux_wr_left			<= "000";
				user_o				<= x"00";
				fmt_o				<= x"00";
				drain_active		<= '0';
				drain_prefetch		<= '0';
				drain_finishing		<= '0';
				drain_short_bypass	<= '0';
				frame_fec_uncorr	<= '0';
			end if;
		end if;
	end process;

end architecture;
