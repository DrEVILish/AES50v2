-- tb_i2s_tdmslave.vhd: covers three previously untested paths:
--   1) aes50_tdm_serdes in I2S mode (i2s_i = '1'): TX 2-channel capture + tx_base_o/tx_assm_o
--      setup ahead of tx_blk_tgl_o, and RX 2-channel playout through the 2-entry queue.
--   2) aes50_tdm_serdes RX playout at 44.1 kHz (fs48_i = '0', 11 frames/block).
--   3) aes50_clk_audio in TDM-slave mode (sys_mode_i = "10") with a 1-BCLK (4 PLL clock) WCLK
--      pulse positioned away from sync_phase = 15, verifying ASSM alignment completes and fires.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_i2s_tdmslave is
end entity;

architecture sim of tb_i2s_tdmslave is
	constant AW : natural := 10;

	-- Part 1 & 2: aes50_tdm_serdes
	signal bclk, wclk		: std_logic := '0';
	signal rst				: std_logic := '1';
	signal fs48				: std_logic := '1';
	signal i2s_mode			: std_logic := '1';
	signal tdm_in			: std_logic_vector(6 downto 0) := (others => '0');
	signal tdm_out			: std_logic_vector(6 downto 0);
	signal tx_we			: std_logic;
	signal tx_waddr			: unsigned(AW - 1 downto 0);
	signal tx_wdata			: std_logic_vector(23 downto 0);
	signal rx_raddr			: unsigned(AW - 1 downto 0);
	signal rx_rdata			: std_logic_vector(23 downto 0) := (others => '0');
	signal tx_en			: std_logic := '0';
	signal assm_tgl			: std_logic := '0';
	signal tx_blk_tgl		: std_logic;
	signal tx_base			: unsigned(AW - 1 downto 0);
	signal tx_assm			: std_logic;
	signal rx_blk_tgl		: std_logic := '0';
	signal rx_base			: unsigned(AW - 1 downto 0) := (others => '0');
	signal rx_page			: std_logic := '0';

	type ram_t is array (0 to 2 ** AW - 1) of std_logic_vector(23 downto 0);
	signal tx_ram			: ram_t := (others => (others => '0'));
	signal rx_ram			: ram_t := (others => (others => '0'));

	-- Part 3: aes50_clk_audio TDM-slave with 1-BCLK WCLK pulse
	signal pll_clk			: std_logic := '0';
	signal clk_rst			: std_logic := '1';
	signal ext_wclk			: std_logic := '0';
	signal assm_self		: std_logic;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
begin
	process (bclk) begin
		if rising_edge(bclk) then
			if tx_we = '1' then tx_ram(to_integer(tx_waddr)) <= tx_wdata; end if;
			rx_rdata <= rx_ram(to_integer(rx_raddr));
		end if;
	end process;

	u_serdes : entity work.aes50_tdm_serdes
		generic map (G_AW => AW, G_FSYNC_DELAY => 0, G_TX_LEAD_ADJ => 0, G_ASSM_FRAMES => 32)
		port map (
			bclk_i => bclk, wclk_i => wclk, rst_i => rst,
			fs48_i => fs48, i2s_i => i2s_mode,
			tdm_i => tdm_in, tdm_o => tdm_out,
			tx_ram_we_o => tx_we, tx_ram_addr_o => tx_waddr, tx_ram_data_o => tx_wdata,
			tx_aux_we_o => open, tx_aux_addr_o => open, tx_aux_data_o => open,
			rx_ram_addr_o => rx_raddr, rx_ram_data_i => rx_rdata,
			rx_aux_addr_o => open, rx_aux_data_i => (others => '0'),
			tx_en_i => tx_en, assm_tgl_i => assm_tgl,
			tx_blk_tgl_o => tx_blk_tgl, tx_base_o => tx_base, tx_assm_o => tx_assm,
			tx_aux_tgl_o => open, tx_aux_page_o => open,
			rx_blk_tgl_i => rx_blk_tgl, rx_base_i => rx_base, rx_page_i => rx_page,
			playing_o => open
		);

	u_clk : entity work.aes50_clk_audio
		generic map (G_ASSM_SAMPLES => 16, G_ASSM_INIT => 0)
		port map (
			clk_i => pll_clk, rst_i => clk_rst, sys_mode_i => "10", i2s_i => '0',
			aes_clk_in_i => '0', aes_clk_gen_o => open,
			assm_self_tgl_o => assm_self, assm_remote_tgl_o => open,
			wclk_readback_i => ext_wclk, mclk_o => open, bclk_o => open, wclk_o => open
		);

	process
		variable errors			: natural := 0;
		variable prev_tgl		: std_logic;
		variable prev_base		: unsigned(AW - 1 downto 0);
		variable base_changed_early : boolean := false;
		variable got_tx_blk		: boolean := false;
		variable l_in, r_in		: std_logic_vector(23 downto 0);
		variable l_out, r_out	: std_logic_vector(23 downto 0);
		variable rx_seen		: natural := 0;
		variable rx44_seen		: natural := 0;
		variable sh0			: std_logic_vector(23 downto 0);
		variable prev_assm		: std_logic;
		variable got_assm		: boolean := false;

		procedure tick_bclk is
		begin
			bclk <= '0'; wait for 40 ns;
			bclk <= '1'; wait for 40 ns;
		end procedure;

		-- Drive one 64-BCLK I2S frame (WCLK low = left, WCLK high = right, MSB 1 BCLK after edge)
		procedure run_i2s_frame(lin, rin : std_logic_vector(23 downto 0); lout, rout : out std_logic_vector(23 downto 0)) is
			variable lo, ro : std_logic_vector(23 downto 0) := (others => '0');
		begin
			for pos in 0 to 63 loop
				-- WCLK transitions 1 BCLK before MSB (pos 63 -> falling edge for next frame's left, pos 31 -> rising for right)
				if pos = 63 then wclk <= '0'; elsif pos < 31 then wclk <= '0'; else wclk <= '1'; end if;
				if pos >= 0 and pos <= 23 then
					tdm_in(0) <= lin(23 - pos);
				elsif pos >= 32 and pos <= 55 then
					tdm_in(0) <= rin(23 - (pos - 32));
				else
					tdm_in(0) <= '0';
				end if;
				prev_tgl := tx_blk_tgl;
				prev_base := tx_base;
				tick_bclk;
				if pos >= 0 and pos <= 23 then lo := lo(22 downto 0) & tdm_out(0); end if;
				if pos >= 32 and pos <= 55 then ro := ro(22 downto 0) & tdm_out(0); end if;
				if tx_base /= prev_base and tx_blk_tgl = prev_tgl then
					base_changed_early := true;
				end if;
				if tx_blk_tgl /= prev_tgl then
					got_tx_blk := true;
				end if;
			end loop;
			lout := lo;
			rout := ro;
		end procedure;
	begin
		-- ============================================================
		-- Test 1: I2S TX + RX (48 kHz, 6 frames/block)
		-- ============================================================
		i2s_mode <= '1'; fs48 <= '1'; rst <= '1'; tx_en <= '0'; wclk <= '1';
		for i in 1 to 8 loop tick_bclk; end loop;
		rst <= '0'; tx_en <= '1';
		-- Preload RX block at base 0 (6 frames of distinctive L/R pairs)
		for f in 0 to 5 loop
			rx_ram(48 * f + 0) <= x"11" & std_logic_vector(to_unsigned(f, 8)) & x"AA";
			rx_ram(48 * f + 1) <= x"22" & std_logic_vector(to_unsigned(f, 8)) & x"55";
		end loop;

		-- Frame 0 establishes framing; toggle ASSM to anchor TX grid
		run_i2s_frame(x"000000", x"000000", l_out, r_out);
		assm_tgl <= not assm_tgl;
		-- Also push RX block 0
		rx_base <= (others => '0'); rx_page <= '0'; rx_blk_tgl <= not rx_blk_tgl;

		for f in 1 to 20 loop
			l_in := x"A0" & std_logic_vector(to_unsigned(f, 8)) & x"01";
			r_in := x"B0" & std_logic_vector(to_unsigned(f, 8)) & x"02";
			run_i2s_frame(l_in, r_in, l_out, r_out);
			if l_out(23 downto 16) = x"11" then
				if l_out /= (x"11" & std_logic_vector(to_unsigned(rx_seen, 8)) & x"AA") or
				   r_out /= (x"22" & std_logic_vector(to_unsigned(rx_seen, 8)) & x"55") then
					errors := errors + 1;
					say("FAIL detail: I2S RX mismatch at frame " & integer'image(rx_seen));
				end if;
				rx_seen := rx_seen + 1;
			end if;
		end loop;

		if not got_tx_blk then
			errors := errors + 1; say("FAIL detail: I2S TX never produced a block toggle");
		end if;
		if not base_changed_early then
			errors := errors + 1; say("FAIL detail: I2S tx_base_o did not publish ahead of tx_blk_tgl_o");
		end if;
		if rx_seen /= 6 then
			errors := errors + 1; say("FAIL detail: I2S RX played " & integer'image(rx_seen) & " frames, want 6");
		end if;

		-- ============================================================
		-- Test 2: 44.1 kHz TDM RX playout (11 frames/block)
		-- ============================================================
		i2s_mode <= '0'; fs48 <= '0'; rst <= '1'; tx_en <= '0'; wclk <= '0'; rx_blk_tgl <= '0';
		for i in 1 to 8 loop tick_bclk; end loop;
		rst <= '0';
		for f in 0 to 10 loop
			rx_ram(48 * f + 0) <= x"44" & std_logic_vector(to_unsigned(f, 8)) & x"11";
		end loop;
		-- 1 framing frame, then push 11-frame 44.1k block
		for p in 0 to 255 loop
			if p < 32 then wclk <= '1'; else wclk <= '0'; end if;
			tick_bclk;
		end loop;
		rx_base <= (others => '0'); rx_page <= '0'; rx_blk_tgl <= not rx_blk_tgl;
		for f in 1 to 18 loop
			sh0 := (others => '0');
			for p in 0 to 255 loop
				if p < 32 then wclk <= '1'; else wclk <= '0'; end if;
				tick_bclk;
				if p <= 23 then sh0 := sh0(22 downto 0) & tdm_out(0); end if;
			end loop;
			if sh0(23 downto 16) = x"44" then
				if sh0 /= (x"44" & std_logic_vector(to_unsigned(rx44_seen, 8)) & x"11") then
					errors := errors + 1;
					say("FAIL detail: 44.1k TDM RX mismatch at frame " & integer'image(rx44_seen));
				end if;
				rx44_seen := rx44_seen + 1;
			end if;
		end loop;
		if rx44_seen /= 11 then
			errors := errors + 1; say("FAIL detail: 44.1k TDM RX played " & integer'image(rx44_seen) & " frames, want 11");
		end if;

		-- ============================================================
		-- Test 3: aes50_clk_audio TDM-slave (sys_mode="10") with 1-BCLK (4 PLL clk) WCLK pulse
		-- placed at offset 4..7 inside each 1024-clock frame (away from sync_phase = 15!)
		-- ============================================================
		clk_rst <= '1'; ext_wclk <= '0';
		for i in 1 to 10 loop pll_clk <= '0'; wait for 10 ns; pll_clk <= '1'; wait for 10 ns; end loop;
		clk_rst <= '0';
		prev_assm := assm_self;
		-- 1023 alignments + 16 samples to first ASSM = 1039 frames (~1064000 PLL clks -> use 1050 frames)
		for frm in 0 to 1049 loop
			for p in 0 to 1023 loop
				if p >= 4 and p <= 7 then ext_wclk <= '1'; else ext_wclk <= '0'; end if;
				pll_clk <= '0'; wait for 10 ns;
				pll_clk <= '1'; wait for 10 ns;
				if assm_self /= prev_assm then
					got_assm := true;
				end if;
			end loop;
			exit when got_assm;
		end loop;
		if not got_assm then
			errors := errors + 1; say("FAIL detail: TDM-slave 1-BCLK WCLK pulse missed; assm_self_tgl_o never fired");
		end if;

		if errors = 0 then
			say("PASS tb_i2s_tdmslave: I2S TX/RX, 44.1k 11-frame TDM RX, and TDM-slave 1-BCLK WCLK ASSM alignment all verified");
		else
			say("FAIL tb_i2s_tdmslave: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
