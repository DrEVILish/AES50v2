-- tb_tdm_fast_relink.vhd: verifies fast TX block startup on aes50_tdm_serdes with the full
-- 2048-frame ASSM period at 48 kHz and 44.1 kHz, and checks that the ASSM-flagged block still
-- lands on frame 2047 after the ASSM.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_tdm_fast_relink is
end entity;

architecture sim of tb_tdm_fast_relink is
	signal bclk, wclk	: std_logic := '0';
	signal rst			: std_logic := '1';
	signal fs48			: std_logic := '1';
	signal tx_en		: std_logic := '0';
	signal assm_tgl		: std_logic := '0';
	signal tx_blk_tgl	: std_logic;
	signal tx_assm		: std_logic;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	u_dut : entity work.aes50_tdm_serdes
		generic map (G_AW => 10, G_FSYNC_DELAY => 0, G_TX_LEAD_ADJ => 0, G_ASSM_FRAMES => 2048)
		port map (
			bclk_i => bclk, wclk_i => wclk, rst_i => rst,
			fs48_i => fs48, i2s_i => '0',
			tdm_i => (others => '0'), tdm_o => open,
			tx_ram_we_o => open, tx_ram_addr_o => open, tx_ram_data_o => open,
			tx_aux_we_o => open, tx_aux_addr_o => open, tx_aux_data_o => open,
			rx_ram_addr_o => open, rx_ram_data_i => (others => '0'),
			rx_aux_addr_o => open, rx_aux_data_i => (others => '0'),
			tx_en_i => tx_en, assm_tgl_i => assm_tgl,
			tx_blk_tgl_o => tx_blk_tgl, tx_base_o => open, tx_assm_o => tx_assm,
			tx_aux_tgl_o => open, tx_aux_page_o => open,
			rx_blk_tgl_i => '0', rx_base_i => (others => '0'), rx_page_i => '0',
			playing_o => open
		);

	process
		variable errors : natural := 0;

		procedure run_rate(r48 : std_logic; label_s : string) is
			variable prev_tgl		: std_logic;
			variable first_blk_frm	: integer := -1;
			variable assm_blk_frm	: integer := -1;
			variable blk_cnt		: natural := 0;
		begin
			fs48 <= r48;
			rst <= '1'; tx_en <= '0'; wclk <= '0'; assm_tgl <= '0';
			for i in 1 to 10 loop
				bclk <= '0'; wait for 5 ns; bclk <= '1'; wait for 5 ns;
			end loop;
			rst <= '0'; tx_en <= '1';
			prev_tgl := tx_blk_tgl;

			-- Run 2060 TDM frames (256 BCLKs each); fire ASSM during frame 4 so frame 5 is the ASSM frame
			for f in 0 to 2060 loop
				if f = 4 then
					assm_tgl <= not assm_tgl;
				end if;
				for b in 0 to 255 loop
					if b < 8 then wclk <= '1'; else wclk <= '0'; end if;
					bclk <= '0'; wait for 5 ns;
					bclk <= '1'; wait for 5 ns;
					if tx_blk_tgl /= prev_tgl then
						prev_tgl := tx_blk_tgl;
						blk_cnt := blk_cnt + 1;
						if first_blk_frm < 0 then
							first_blk_frm := f - 5;
						end if;
						if tx_assm = '1' and assm_blk_frm < 0 then
							assm_blk_frm := f - 5;
						end if;
					end if;
				end loop;
			end loop;

			if first_blk_frm < 0 or first_blk_frm > 15 then
				errors := errors + 1;
				say("FAIL detail (" & label_s & "): first block after ASSM took " & integer'image(first_blk_frm) & " frames (want <= 15)");
			end if;
			if assm_blk_frm /= 2047 then
				errors := errors + 1;
				say("FAIL detail (" & label_s & "): ASSM-flagged block ended at frame " & integer'image(assm_blk_frm) & " after ASSM (want 2047)");
			end if;
		end procedure;
	begin
		run_rate('1', "48k");
		run_rate('0', "44.1k");
		if errors = 0 then
			say("PASS tb_tdm_fast_relink: TDM TX starts on the next aligned block after ASSM (<= 15 frames) and still puts the ASSM flag on frame 2047 at 48k and 44.1k");
		else
			say("FAIL tb_tdm_fast_relink: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
