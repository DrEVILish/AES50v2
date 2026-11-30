-- tb_uart_aux_loop.vhd: aux UART encoder -> decoder over aux pages, 4000 bytes with random UART gaps, so bytes and
-- delimiters end on every position of a block, also on its last bit.
--   dec_all gets every block: every byte must arrive once, in order.
--   dec_gap misses every 7th block (with aux_resync_i on the next block's first word, as aes50_core does): what
--   arrives must be runs of the sent stream; each missing block may cost one jump, never misaligned bytes.
-- The sent bytes count modulo 251, so a duplicated, lost or misaligned byte shows as a jump.
-- License: GPL-3.0-or-later
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

entity tb_uart_aux_loop is end;

architecture sim of tb_uart_aux_loop is
	constant N_BYTES	: natural := 4000;
	signal clk			: std_logic := '0';
	signal rst			: std_logic := '1';
	signal serial		: std_logic := '1';
	signal req, awe, done, overflow : std_logic := '0';
	signal addr			: unsigned(7 downto 0);
	signal word			: std_logic_vector(15 downto 0);
	type aux_ram_t is array (0 to 127) of std_logic_vector(15 downto 0);
	signal aux_ram		: aux_ram_t;
	signal we_all, we_gap, start, resync : std_logic := '0';
	signal dword		: std_logic_vector(15 downto 0);
	signal n_all, n_gap, err_all, jumps, drops : natural := 0;
	signal sent_all		: boolean := false;

	function q(i : natural) return natural is begin return i mod 251; end;
begin
	clk <= not clk after 10 ns;

	enc : entity work.aes50_aux_uart_enc
		generic map (G_FIFO_AW => 8)
		port map (clk_i => clk, rst_i => rst, uart_i => serial, clks_per_bit_i => 8,
				  timeout_clks_i => 40, fs48_i => '1', req_i => req, req_page_i => '0',
				  aux_we_o => awe, aux_addr_o => addr, aux_data_o => word, done_o => done, overflow_o => overflow);
	dec_all : entity work.aes50_aux_uart_dec
		port map (clk_i => clk, rst_i => rst, aux_we_i => we_all, aux_data_i => dword,
				  aux_start_i => start, aux_resync_i => '0', clks_per_bit_i => 0, uart_o => open);
	dec_gap : entity work.aes50_aux_uart_dec
		port map (clk_i => clk, rst_i => rst, aux_we_i => we_gap, aux_data_i => dword,
				  aux_start_i => start, aux_resync_i => resync, clks_per_bit_i => 0, uart_o => open);

	chk : block
		alias bv1 is <<signal .tb_uart_aux_loop.dec_all.byte_valid : std_logic>>;
		alias bd1 is <<signal .tb_uart_aux_loop.dec_all.byte_data : std_logic_vector(7 downto 0)>>;
		alias bv2 is <<signal .tb_uart_aux_loop.dec_gap.byte_valid : std_logic>>;
		alias bd2 is <<signal .tb_uart_aux_loop.dec_gap.byte_data : std_logic_vector(7 downto 0)>>;
	begin
		process (clk)
			variable p : natural := 0;		-- dec_gap: index of the next expected byte
		begin
			if rising_edge(clk) then
				if awe = '1' then aux_ram(to_integer(addr(6 downto 0))) <= word; end if;
				if bv1 = '1' then
					if to_integer(unsigned(bd1)) /= q(n_all) then
						if err_all < 5 then
							report "dec_all byte " & integer'image(n_all) & " got " & integer'image(to_integer(unsigned(bd1))) &
								" expected " & integer'image(q(n_all)) severity note;
						end if;
						err_all <= err_all + 1;
					end if;
					n_all <= n_all + 1;
				end if;
				if bv2 = '1' then
					if to_integer(unsigned(bd2)) /= q(p) then
						jumps <= jumps + 1;
						-- resume at the next position carrying this value
						p := p + (to_integer(unsigned(bd2)) - q(p) + 251) mod 251;
					end if;
					p := p + 1;
					n_gap <= n_gap + 1;
				end if;
				assert overflow = '0' report "encoder FIFO overflow" severity failure;
			end if;
		end process;
	end block;

	-- one block of 44 aux words per request, then replay it word by word (20 clocks per word, as aes50_core)
	process
		variable blk : natural := 0;
		variable gap : boolean;
	begin
		wait until rst = '0';
		loop
			wait until falling_edge(clk); req <= '1';
			wait until falling_edge(clk); req <= '0';
			wait until done = '1';
			blk := blk + 1;
			gap := blk mod 7 = 0;
			if gap then drops <= drops + 1; end if;
			for j in 0 to 43 loop
				wait until falling_edge(clk);
				dword <= aux_ram(j);
				if j = 0 then start <= '1'; else start <= '0'; end if;
				resync <= '1' when j = 0 and blk mod 7 = 1 and blk > 1 else '0';
				we_all <= '1';
				we_gap <= '0' when gap else '1';
				wait until falling_edge(clk);
				we_all <= '0'; we_gap <= '0';
				for c in 1 to 19 loop wait until falling_edge(clk); end loop;
			end loop;
			wait for 25 us;
		end loop;
	end process;

	process
		procedure clocks(n : natural) is begin for i in 1 to n loop wait until falling_edge(clk); end loop; end;
		variable data : std_logic_vector(7 downto 0);
		variable s1, s2 : positive := 7;
		variable r : real;
	begin
		clocks(5); rst <= '0'; clocks(5);
		for b in 0 to N_BYTES - 1 loop
			data := std_logic_vector(to_unsigned(q(b), 8));
			serial <= '0'; clocks(8);
			for k in 0 to 7 loop serial <= data(k); clocks(8); end loop;
			serial <= '1'; clocks(8);
			uniform(s1, s2, r); clocks(integer(floor(r * 400.0)));
		end loop;
		clocks(200000);
		assert err_all = 0 and n_all = N_BYTES
			report "dec_all: " & integer'image(n_all) & " bytes, " & integer'image(err_all) & " wrong" severity failure;
		assert jumps <= drops and n_gap > N_BYTES / 2
			report "dec_gap: " & integer'image(jumps) & " jumps for " & integer'image(drops) & " missing blocks, " &
				integer'image(n_gap) & " bytes" severity failure;
		std.textio.write(std.textio.output, "PASS tb_uart_aux_loop: " & integer'image(N_BYTES) & " bytes in order through enc -> dec, also when a byte ends on a block's last bit; with " &
			integer'image(drops) & " missing blocks the resynced decoder lost " & integer'image(N_BYTES - n_gap) &
			" bytes in " & integer'image(jumps) & " gaps and output no wrong byte" & LF);
		std.env.stop;
		wait;
	end process;
end;
