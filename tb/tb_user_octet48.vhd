-- tb_user_octet48.vhd: thin wrapper running tb_user_octet at G_AUX_WORDS_PER_PAGE = 48.
-- License: GPL-3.0-or-later
entity tb_user_octet48 is
end entity;

architecture sim of tb_user_octet48 is
begin
	u_tb : entity work.tb_user_octet
		generic map (G_AUX_WORDS_PER_PAGE => 48, G_NAME => "tb_user_octet48");
end architecture;
