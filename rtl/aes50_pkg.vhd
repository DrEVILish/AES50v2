-- ===========================================================================
-- Project      : AES50 VHDL IP-CORE (v2)
-- File         : <aes50_pkg.vhd>
-- Author       : Markus Noll (YetAnotherElectronicsChannel)
--
-- Description  : Shared constants and helper functions of the AES50 v2 core:
--                frame header, block/LC mapping, payload bit layout, CRC32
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

-- Payload organisation (one Ethernet frame):
--   11 rows x 32 blocks x 32 bit, sent row by row, block by block, LSB first.
--   Blocks 15/23/27/29/30 are parity (XNOR of all earlier blocks of the row
--   whose block number has a '0' at the parity's single '0' bit position),
--   block 31 is the XNOR of blocks 0..30.  The others carry logical channels
--   LC0..LC25 in ascending order (LC0..23 audio, LC24/25 aux).
--   One RMII dibit = 2 consecutive bits of the 32-bit block word.
--
-- Bit layout of one audio LC (pair of channels a = 2*lc, b = 2*lc+1):
--   interleaved stream I(n): a23 b23 a22 b22 ... a0 b0 ua0 ub0 ua1 ub1 ua2 ub2
--   split in two 27-bit sub-segments; each sub-segment is sent as its first
--   26 bits, then the pad bits, then its 27th bit (layout of X32/DL32/Wing
--   devices, verified against captures).  Pad = 2 bits at 48k (58-bit chunk
--   per sample pair, 6 pairs + 4 pad bits per 352-bit LC segment) and 5 bits
--   at 44.1k (64-bit chunk, 11 pairs per two Ethernet frames).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package aes50_pkg is

	constant C_AUDIO_CHANNELS : positive := 48;
	constant C_ROWS_PER_FRAME : positive := 11;
	constant C_AUX_WORDS_PER_FRAME : positive := C_ROWS_PER_FRAME * 4;
	function block_frames(fs48 : std_logic) return positive;
	function block_words(fs48 : std_logic) return positive;
	function last_frame_idx(fs48 : std_logic) return unsigned;
	function aux_words(fs48 : std_logic) return unsigned;
	function chunk_len(fs48 : std_logic) return unsigned;

	-- block kinds
	constant K_AUDIO		: natural := 0;
	constant K_AUX_EVEN		: natural := 1;		-- block 26 (LC24)
	constant K_AUX_ODD		: natural := 2;		-- block 28 (LC25)
	constant K_PARITY		: natural := 3;
	constant K_GLOBAL		: natural := 4;

	function block_kind(blk : unsigned(4 downto 0)) return natural;
	-- logical channel carried by a data block (only valid for K_AUDIO)
	function block_lc(blk : unsigned(4 downto 0)) return unsigned;

	-- header octet i (0..21: dest, src, ethertype, protocol id, user octet, format id)
	function hdr_byte(i : natural; fs48 : std_logic; assm : std_logic; fs96 : std_logic := '0') return std_logic_vector;

	-- audio-format octet (18) per rate and the CRC-8 octet (21) a format / ASSM flag pair must carry
	-- (CRC-8 over octets 16..20; 0x56 = 96 kHz, 24-bit, proven against the PRO1 io image)
	constant FMT_44K1		: std_logic_vector(7 downto 0) := x"06";
	constant FMT_48K		: std_logic_vector(7 downto 0) := x"46";
	constant FMT_96K		: std_logic_vector(7 downto 0) := x"56";
	function fmt_crc(fmt : std_logic_vector(7 downto 0); assm : std_logic) return std_logic_vector;

	-- position q inside a sample-pair chunk -> index n of the interleaved
	-- stream (0..53), or 63 for pad bits
	function chunk_index(q : unsigned(5 downto 0); fs48 : std_logic) return unsigned;

	-- one bit of a sample pair, selected by interleaved stream index n
	-- (n >= 48 are the U/C/M bits which are always sent as '0')
	function pair_bit(a, b : std_logic_vector(23 downto 0); n : unsigned(5 downto 0)) return std_logic;

	-- Ethernet CRC32 (reflected, poly 0xEDB88320), two bits per call, d(0) first
	function crc32_d2(crc : std_logic_vector(31 downto 0); d : std_logic_vector(1 downto 0)) return std_logic_vector;

	-- AES50 header CRC-8 over octets 16..20 (poly 0x07, init 0xFF, LSB-first dibit input)
	function crc8_d2(crc : std_logic_vector(7 downto 0); d : std_logic_vector(1 downto 0)) return std_logic_vector;

	-- idle pattern of the aux channel: delimiters "0 111111111 0", bit phase 0..10
	function aux_idle_bit(ph : unsigned(3 downto 0)) return std_logic;

	-- 48 * s, address arithmetic modulo 2**aw
	function mul48(s : unsigned(3 downto 0); aw : natural) return unsigned;

end package;

package body aes50_pkg is

	function block_frames(fs48 : std_logic) return positive is
	begin
		if fs48 = '1' then return 6; else return 11; end if;
	end function;

	function block_words(fs48 : std_logic) return positive is
	begin
		return C_AUDIO_CHANNELS * block_frames(fs48);
	end function;

	function last_frame_idx(fs48 : std_logic) return unsigned is
	begin
		return to_unsigned(block_frames(fs48) - 1, 4);
	end function;

	function aux_words(fs48 : std_logic) return unsigned is
	begin
		if fs48 = '1' then return to_unsigned(C_AUX_WORDS_PER_FRAME, 7);
		else return to_unsigned(2 * C_AUX_WORDS_PER_FRAME, 7); end if;
	end function;

	function chunk_len(fs48 : std_logic) return unsigned is
	begin
		if fs48 = '1' then return to_unsigned(58, 7); else return to_unsigned(64, 7); end if;
	end function;

	function block_kind(blk : unsigned(4 downto 0)) return natural is
	begin
		case to_integer(blk) is
			when 15 | 23 | 27 | 29 | 30	=> return K_PARITY;
			when 31						=> return K_GLOBAL;
			when 26						=> return K_AUX_EVEN;
			when 28						=> return K_AUX_ODD;
			when others					=> return K_AUDIO;
		end case;
	end function;

	function block_lc(blk : unsigned(4 downto 0)) return unsigned is
		variable b : natural := to_integer(blk);
	begin
		case b is
			when 0 to 14	=> return to_unsigned(b, 5);
			when 16 to 22	=> return to_unsigned(b - 1, 5);
			when 24 | 25	=> return to_unsigned(b - 2, 5);
			when others		=> return to_unsigned(0, 5);
		end case;
	end function;

	function fmt_crc(fmt : std_logic_vector(7 downto 0); assm : std_logic) return std_logic_vector is
		variable c : std_logic_vector(7 downto 0) := x"FF";
		type oct5_t is array (0 to 4) of std_logic_vector(7 downto 0);
		variable hdr : oct5_t := (x"31", x"01", fmt, x"00", x"00");
	begin
		if assm = '1' then hdr(1) := x"11"; end if;
		for o in 0 to 4 loop
			for d in 0 to 3 loop
				c := crc8_d2(c, hdr(o)(2 * d + 1 downto 2 * d));
			end loop;
		end loop;
		return c;
	end function;

	function hdr_byte(i : natural; fs48 : std_logic; assm : std_logic; fs96 : std_logic := '0') return std_logic_vector is
		variable fmt : std_logic_vector(7 downto 0);
	begin
		if fs96 = '1' then fmt := FMT_96K; elsif fs48 = '1' then fmt := FMT_48K; else fmt := FMT_44K1; end if;
		case i is
			when 0		=> return x"02";			-- destination MAC 02:00:00:00:00:00
			when 12		=> return x"88";			-- EtherType 0x88DD (AES)
			when 13		=> return x"DD";
			when 14		=> return x"01";			-- protocol identifier
			when 16		=> return x"31";			-- protocol version 3.1
			when 17		=> if assm = '1' then return x"11"; else return x"01"; end if;	-- frame type / ASSM flag
			when 18		=> return fmt;				-- 24 bit PCM, 48k / 44.1k / 96k
			when 21		=> return fmt_crc(fmt, assm);	-- CRC-8 over octets 16..20
			when others	=> return x"00";			-- source MAC, user octet, structure, reserved
		end case;
	end function;

	function chunk_index(q : unsigned(5 downto 0); fs48 : std_logic) return unsigned is
		variable v : natural := to_integer(q);
	begin
		if fs48 = '1' then							-- 58-bit chunk, 2 pad bits
			case v is
				when 0 to 25	=> return to_unsigned(v, 6);
				when 28			=> return to_unsigned(26, 6);
				when 29 to 54	=> return to_unsigned(v - 2, 6);
				when 57			=> return to_unsigned(53, 6);
				when others		=> return to_unsigned(63, 6);
			end case;
		else										-- 64-bit chunk, 5 pad bits
			case v is
				when 0 to 25	=> return to_unsigned(v, 6);
				when 31			=> return to_unsigned(26, 6);
				when 32 to 57	=> return to_unsigned(v - 5, 6);
				when 63			=> return to_unsigned(53, 6);
				when others		=> return to_unsigned(63, 6);
			end case;
		end if;
	end function;

	function pair_bit(a, b : std_logic_vector(23 downto 0); n : unsigned(5 downto 0)) return std_logic is
		variable idx : natural;
	begin
		if n >= 48 then
			return '0';
		end if;
		idx := 23 - to_integer(n(5 downto 1));
		if n(0) = '0' then
			return a(idx);
		else
			return b(idx);
		end if;
	end function;

	function crc32_d2(crc : std_logic_vector(31 downto 0); d : std_logic_vector(1 downto 0)) return std_logic_vector is
		constant POLY	: std_logic_vector(31 downto 0) := x"EDB88320";
		variable c		: std_logic_vector(31 downto 0) := crc;
		variable fb		: std_logic;
	begin
		for i in 0 to 1 loop
			fb := c(0) xor d(i);
			c  := '0' & c(31 downto 1);
			if fb = '1' then
				c := c xor POLY;
			end if;
		end loop;
		return c;
	end function;

	function crc8_d2(crc : std_logic_vector(7 downto 0); d : std_logic_vector(1 downto 0)) return std_logic_vector is
		constant POLY	: std_logic_vector(7 downto 0) := x"07";
		variable c		: std_logic_vector(7 downto 0) := crc;
		variable fb		: std_logic;
	begin
		for i in 0 to 1 loop
			fb := c(7) xor d(i);
			c  := c(6 downto 0) & '0';
			if fb = '1' then
				c := c xor POLY;
			end if;
		end loop;
		return c;
	end function;

	function aux_idle_bit(ph : unsigned(3 downto 0)) return std_logic is
	begin
		if ph = 0 or ph = 10 then
			return '0';
		else
			return '1';
		end if;
	end function;

	function mul48(s : unsigned(3 downto 0); aw : natural) return unsigned is
		variable v : unsigned(aw + 5 downto 0) := resize(s, aw + 6);
	begin
		return resize(shift_left(v, 5) + shift_left(v, 4), aw);
	end function;

end package body;
