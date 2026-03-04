library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

entity i2c is
    Port (
        clk_50    : in  STD_LOGIC;
        rst       : in  STD_LOGIC;
        sda       : inout STD_LOGIC;
        scl       : out STD_LOGIC;
        uart_tx_o : out STD_LOGIC;
        error_led : out STD_LOGIC
    );
end i2c;

architecture Behavioral of i2c is

--================ I2C CLOCK =========================
constant I2C_DIV : integer := 250;
signal div_cnt   : integer range 0 to I2C_DIV := 0;
signal scl_reg   : STD_LOGIC := '1';
signal scl_prev  : STD_LOGIC := '1';

--================ UART ==============================
constant UART_DIV : integer := 434;
signal uart_cnt   : integer range 0 to UART_DIV := 0;
signal uart_bit   : integer range 0 to 9 := 0;
signal uart_busy  : STD_LOGIC := '0';
signal uart_reg   : STD_LOGIC := '1';
signal uart_shift : STD_LOGIC_VECTOR(9 downto 0);

--================ FSM ===============================
type state_type is (
    IDLE,
    SEND_ADDR_W, ACK1,
    SEND_REG, ACK2,
    RESTART,
    SEND_ADDR_R, ACK3,
    READ_BYTE, SEND_NACK,
    STOP,
    DONE,
    ERROR
);

signal state : state_type := IDLE;

signal bit_cnt   : integer range 0 to 7 := 0;
signal shift_reg : STD_LOGIC_VECTOR(7 downto 0);
signal data_read : STD_LOGIC_VECTOR(7 downto 0);

signal sda_out : STD_LOGIC := '1';
signal sda_dir : STD_LOGIC := '0';

signal scl_rising  : STD_LOGIC;
signal scl_falling : STD_LOGIC;

--================ ERROR CONTROL =====================
signal timeout_cnt : integer range 0 to 2000 := 0;
signal retry_cnt   : integer range 0 to 3 := 0;
signal error_flag  : STD_LOGIC := '0';

constant SLAVE_ADDR : STD_LOGIC_VECTOR(6 downto 0) := "1101000";
constant WHO_AM_I   : STD_LOGIC_VECTOR(7 downto 0) := x"75";

begin

error_led <= error_flag;

--================ OPEN DRAIN ========================
sda <= '0' when (sda_dir='0' and sda_out='0') else 'Z';

--================ I2C CLOCK =========================
process(clk_50)
begin
    if rising_edge(clk_50) then
        if div_cnt = I2C_DIV-1 then
            div_cnt <= 0;
            scl_reg <= not scl_reg;
        else
            div_cnt <= div_cnt + 1;
        end if;
        scl_prev <= scl_reg;
    end if;
end process;

scl <= scl_reg;

scl_rising  <= '1' when (scl_prev='0' and scl_reg='1') else '0';
scl_falling <= '1' when (scl_prev='1' and scl_reg='0') else '0';

--================ I2C FSM ===========================
process(clk_50)
begin
    if rising_edge(clk_50) then

        if rst='1' then
            state <= IDLE;
            error_flag <= '0';
        else

        case state is

        when IDLE =>
            timeout_cnt <= 0;
            if scl_reg='1' then
                sda_out <= '0';
                shift_reg <= SLAVE_ADDR & '0';
                bit_cnt <= 7;
                state <= SEND_ADDR_W;
            end if;

        when SEND_ADDR_W =>
            if scl_falling='1' then
                sda_out <= shift_reg(bit_cnt);
                if bit_cnt=0 then
                    sda_dir <= '1';
                    state <= ACK1;
                else
                    bit_cnt <= bit_cnt - 1;
                end if;
            end if;

        when ACK1 =>
            if scl_rising='1' then
                if sda='0' then
                    sda_dir <= '0';
                    shift_reg <= WHO_AM_I;
                    bit_cnt <= 7;
                    state <= SEND_REG;
                    timeout_cnt <= 0;
                else
                    timeout_cnt <= timeout_cnt + 1;
                    if timeout_cnt > 1000 then
                        state <= ERROR;
                    end if;
                end if;
            end if;

        when SEND_REG =>
            if scl_falling='1' then
                sda_out <= shift_reg(bit_cnt);
                if bit_cnt=0 then
                    sda_dir <= '1';
                    state <= ACK2;
                else
                    bit_cnt <= bit_cnt - 1;
                end if;
            end if;

        when ACK2 =>
            if scl_rising='1' then
                if sda='0' then
                    sda_dir <= '0';
                    state <= RESTART;
                    timeout_cnt <= 0;
                else
                    timeout_cnt <= timeout_cnt + 1;
                    if timeout_cnt > 1000 then
                        state <= ERROR;
                    end if;
                end if;
            end if;

        when RESTART =>
            if scl_reg='1' then
                sda_out <= '1';
                sda_out <= '0';
                shift_reg <= SLAVE_ADDR & '1';
                bit_cnt <= 7;
                state <= SEND_ADDR_R;
            end if;

        when SEND_ADDR_R =>
            if scl_falling='1' then
                sda_out <= shift_reg(bit_cnt);
                if bit_cnt=0 then
                    sda_dir <= '1';
                    state <= ACK3;
                else
                    bit_cnt <= bit_cnt - 1;
                end if;
            end if;

        when ACK3 =>
            if scl_rising='1' then
                if sda='0' then
                    bit_cnt <= 7;
                    state <= READ_BYTE;
                    timeout_cnt <= 0;
                else
                    timeout_cnt <= timeout_cnt + 1;
                    if timeout_cnt > 1000 then
                        state <= ERROR;
                    end if;
                end if;
            end if;

        when READ_BYTE =>
            if scl_rising='1' then
                data_read(bit_cnt) <= sda;
                if bit_cnt=0 then
                    state <= SEND_NACK;
                else
                    bit_cnt <= bit_cnt - 1;
                end if;
            end if;

        when SEND_NACK =>
            if scl_falling='1' then
                sda_dir <= '0';
                sda_out <= '1';
                state <= STOP;
            end if;

        when STOP =>
            if scl_reg='1' then
                sda_out <= '1';
                state <= DONE;
            end if;

        when DONE =>
            retry_cnt <= 0;
            error_flag <= '0';

        when ERROR =>
            error_flag <= '1';
            if retry_cnt < 3 then
                retry_cnt <= retry_cnt + 1;
                state <= IDLE;
            else
                state <= ERROR; -- stay error
            end if;

        end case;

        end if;
    end if;
end process;

--================ UART ==============================
process(clk_50)
begin
    if rising_edge(clk_50) then

        if uart_busy='0' and state=DONE then
            uart_shift <= '1' & data_read & '0';
            uart_busy <= '1';
            uart_bit <= 0;
        end if;

        if uart_busy='1' then
            if uart_cnt = UART_DIV-1 then
                uart_cnt <= 0;
                uart_reg <= uart_shift(uart_bit);

                if uart_bit=9 then
                    uart_busy <= '0';
                else
                    uart_bit <= uart_bit + 1;
                end if;
            else
                uart_cnt <= uart_cnt + 1;
            end if;
        end if;

    end if;
end process;

uart_tx_o <= uart_reg;

end Behavioral;