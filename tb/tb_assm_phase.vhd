-- tb_assm_phase.vhd: aes50_clk_audio + aes50_tdm_serdes, the block with the ASSM flag must end just after the ASSM
-- (assm_self_tgl_o), never one frame (1024 PLL clocks) later: in master mode "01" and TDM-slave mode "10", TDM and
-- I2S, with 0 and 5 ns extra delay on the ASSM toggle path (the clocks are asynchronous in the SDC). G_ASSM_SAMPLES = 16 keeps the run short.
-- Mode "10" with an external TDM/I2S master whose clocks jump 300 PLL clocks in phase at 10 ms (master restart):
-- the same must hold before and after the jump (clk_audio re-aligns, wclk_aligned_o re-anchors the serdes).
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;

entity tb_assm_phase is
end entity;

architecture sim of tb_assm_phase is
	constant N_CFG	: natural := 8;
	signal clk		: std_logic := '0';
	signal rst		: std_logic := '1';
	type nat_arr_t is array (0 to N_CFG - 1) of natural;
	signal lo, hi, cnt : nat_arr_t := (others => 0);
	type nat4_t is array (0 to 3) of natural;			-- jump cases: 0/1 TDM before/after, 2/3 I2S before/after
	signal jlo, jhi, jcnt : nat4_t := (others => 0);
	constant T_JUMP	: time := 10 ms;

	procedure say(s : string) is
		variable l : line;
	begin
		write(l, s); writeline(output, l);
	end procedure;
	function cfg_name(i : natural) return string is
	begin
		if i / 4 = 0 then
			if (i / 2) mod 2 = 0 then return "mode 01 TDM, toggle skew " & integer'image((i mod 2) * 5) & " ns";
			else return "mode 01 I2S, toggle skew " & integer'image((i mod 2) * 5) & " ns"; end if;
		else
			if (i / 2) mod 2 = 0 then return "mode 10 TDM, toggle skew " & integer'image((i mod 2) * 5) & " ns";
			else return "mode 10 I2S, toggle skew " & integer'image((i mod 2) * 5) & " ns"; end if;
		end if;
	end function;
begin
	clk <= not clk after 10 ns;		-- stands for the 1024*fs PLL clock

	gen : for i in 0 to N_CFG - 1 generate
		constant SM		: std_logic_vector(1 downto 0) := std_logic_vector(to_unsigned(1 + i / 4, 2));	-- "01" / "10"
		constant I2S	: std_logic := to_unsigned((i / 2) mod 2, 1)(0);
		constant DLY	: time := ((i mod 2) * 5) * 1 ns + 1 fs;
		signal bclk_o, wclk_o, bclk_rb, wclk_rb, stgl, stgl_d, blk, assm : std_logic;
		signal brs		: std_logic_vector(1 downto 0) := "11";
	begin
		u_clk : entity work.aes50_clk_audio
			generic map (G_ASSM_SAMPLES => 16)
			port map (clk_i => clk, rst_i => rst, sys_mode_i => SM, i2s_i => I2S, aes_clk_in_i => '0',
					  aes_clk_gen_o => open, assm_self_tgl_o => stgl, assm_remote_tgl_o => open, wclk_readback_i => wclk_rb,
					  mclk_o => open, bclk_o => bclk_o, wclk_o => wclk_o);
		bclk_rb <= bclk_o after 1 fs;
		wclk_rb <= wclk_o after 1 fs;
		stgl_d	<= stgl after DLY;
		u_ser : entity work.aes50_tdm_serdes
			generic map (G_AW => 10, G_ASSM_FRAMES => 16)
			port map (bclk_i => bclk_rb, wclk_i => wclk_rb, rst_i => brs(1), fs48_i => '1', i2s_i => I2S,
					  tdm_i => (others => '0'), tdm_o => open, tx_ram_we_o => open, tx_ram_addr_o => open,
					  tx_ram_data_o => open, tx_aux_we_o => open, tx_aux_addr_o => open, tx_aux_data_o => open,
					  rx_ram_addr_o => open, rx_ram_data_i => (others => '0'), rx_aux_addr_o => open,
					  rx_aux_data_i => (others => '0'), tx_en_i => '1', assm_tgl_i => stgl_d, tx_blk_tgl_o => blk,
					  tx_base_o => open, tx_assm_o => assm, tx_aux_tgl_o => open, tx_aux_page_o => open,
					  rx_blk_tgl_i => '0', rx_base_i => (others => '0'), rx_page_i => '0');
		process (bclk_rb, rst) begin
			if rst = '1' then brs <= "11"; elsif rising_edge(bclk_rb) then brs <= brs(0) & '0'; end if;
		end process;
		-- PLL clocks from each ASSM toggle to the end of the block that carries the ASSM flag
		process
			variable t_assm : time := 0 ns;
			variable d : natural;
		begin
			wait until rst = '0';
			loop
				wait on stgl, blk;
				if stgl'event then t_assm := now; end if;
				if blk'event and assm = '1' and t_assm > 0 ns then
					d := (now - t_assm) / 20 ns;
					if cnt(i) = 0 or d < lo(i) then lo(i) <= d; end if;
					if d > hi(i) then hi(i) <= d; end if;
					cnt(i) <= cnt(i) + 1;
				end if;
			end loop;
		end process;
	end generate;

	gen_jump : for k in 0 to 1 generate
		constant I2S	: std_logic := to_unsigned(k, 1)(0);
		signal ext		: unsigned(9 downto 0) := to_unsigned(500, 10);		-- external master's frame position
		signal bclk, wclk, aligned, stgl, blk, assm : std_logic;
		signal brs		: std_logic_vector(1 downto 0) := "11";
	begin
		process (clk) begin
			if rising_edge(clk) then
				if now >= T_JUMP and now < T_JUMP + 20 ns then ext <= ext + 301; else ext <= ext + 1; end if;
			end if;
		end process;
		bclk <= '1' when (I2S = '0' and ext(1 downto 0) < 2) or (I2S = '1' and ext(3 downto 0) < 8) else '0';
		wclk <= '1' when (I2S = '0' and (ext < 30 or ext >= 1022)) or (I2S = '1' and ext >= 504 and ext < 1016) else '0';
		u_clk : entity work.aes50_clk_audio
			generic map (G_ASSM_SAMPLES => 16, G_WCLK_ALIGN => 32)
			port map (clk_i => clk, rst_i => rst, sys_mode_i => "10", i2s_i => I2S, aes_clk_in_i => '0',
					  aes_clk_gen_o => open, assm_self_tgl_o => stgl, assm_remote_tgl_o => open, wclk_readback_i => wclk,
					  wclk_aligned_o => aligned, mclk_o => open, bclk_o => open, wclk_o => open);
		u_ser : entity work.aes50_tdm_serdes
			generic map (G_AW => 10, G_ASSM_FRAMES => 16)
			port map (bclk_i => bclk, wclk_i => wclk, rst_i => brs(1), fs48_i => '1', i2s_i => I2S,
					  tdm_i => (others => '0'), tdm_o => open, tx_ram_we_o => open, tx_ram_addr_o => open,
					  tx_ram_data_o => open, tx_aux_we_o => open, tx_aux_addr_o => open, tx_aux_data_o => open,
					  rx_ram_addr_o => open, rx_ram_data_i => (others => '0'), rx_aux_addr_o => open,
					  rx_aux_data_i => (others => '0'), tx_en_i => aligned, assm_tgl_i => stgl, tx_blk_tgl_o => blk,
					  tx_base_o => open, tx_assm_o => assm, tx_aux_tgl_o => open, tx_aux_page_o => open,
					  rx_blk_tgl_i => '0', rx_base_i => (others => '0'), rx_page_i => '0');
		process (bclk, rst) begin
			if rst = '1' then brs <= "11"; elsif rising_edge(bclk) then brs <= brs(0) & '0'; end if;
		end process;
		process
			variable t_assm : time := 0 ns;
			variable d : natural;
		begin
			wait until rst = '0';
			loop
				wait on stgl, blk;
				if stgl'event then t_assm := now; end if;
				if blk'event and assm = '1' and t_assm > 0 ns then
					d := (now - t_assm) / 20 ns;
					if now < T_JUMP then
						if jcnt(2 * k) = 0 or d < jlo(2 * k) then jlo(2 * k) <= d; end if;
						if d > jhi(2 * k) then jhi(2 * k) <= d; end if;
						jcnt(2 * k) <= jcnt(2 * k) + 1;
					else
						if jcnt(2 * k + 1) = 0 or d < jlo(2 * k + 1) then jlo(2 * k + 1) <= d; end if;
						if d > jhi(2 * k + 1) then jhi(2 * k + 1) <= d; end if;
						jcnt(2 * k + 1) <= jcnt(2 * k + 1) + 1;
					end if;
				end if;
			end loop;
		end process;
	end generate;

	process
		variable errors : natural := 0;
	begin
		wait for 200 ns;
		rst <= '0';
		wait for 23 ms;			-- mode "10": 1023 WCLK re-alignments first, then several ASSMs
		for i in 0 to N_CFG - 1 loop
			if cnt(i) < 1 or hi(i) >= 256 or lo(i) < 8 then
				errors := errors + 1;
				say("FAIL detail: " & cfg_name(i) & ": " & integer'image(cnt(i)) & " ASSM blocks, block end " &
					integer'image(lo(i)) & ".." & integer'image(hi(i)) & " PLL clocks after the ASSM (want 8..255)");
			end if;
		end loop;
		for j in 0 to 3 loop
			if jcnt(j) < 1 or jhi(j) >= 256 or jlo(j) < 8 then
				errors := errors + 1;
				say("FAIL detail: mode 10 external master (case " & integer'image(j) &
					": 0/1 TDM, 2/3 I2S, before/after the WCLK jump): " &
					integer'image(jcnt(j)) & " ASSM blocks, block end " & integer'image(jlo(j)) & ".." &
					integer'image(jhi(j)) & " PLL clocks after the ASSM (want >= 1 block, 8..255)");
			end if;
		end loop;
		if errors = 0 then
			say("PASS tb_assm_phase: the ASSM-flagged block ends 8..255 PLL clocks after the ASSM in modes 01 and 10, TDM and I2S, with 0 and 5 ns toggle skew, and before and after an external WCLK phase jump");
		else
			say("FAIL tb_assm_phase: " & integer'image(errors) & " errors");
		end if;
		std.env.stop;
		wait;
	end process;
end architecture;
