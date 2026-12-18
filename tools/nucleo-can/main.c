/* NUCLEO-F042K6 + MCP2515/TJA1050 module: CAN test node for The Apple (dsPIC33EV).
 *
 * - MCP2515 at 500 kbit/s (8 MHz crystal), Normal mode: acknowledges and receives every frame.
 * - Received frames are printed on the ST-LINK virtual COM port (115200 8N1, PuTTY), except the
 *   motor status (0x101, 10 Hz), which is decoded: printed when its flags change, on 'p', or twice
 *   a second with the monitor ('m') on.
 * - Typed commands send frames (see help()). The speed command is repeated every 100 ms until
 *   'x': the motor stops by itself if it hears nothing for 500 ms.
 * - Raw mode ('R 1', used by tools/can_ui.py): every received frame is printed as
 *   "F <id hex> <data hex>", with no echo, prompt or decoding.
 *
 * SPI is bit-banged at ~50 kHz on 5 V tolerant pins, open-drain outputs with external pull-ups to 5 V:
 *   D9  PA8  -> SCK   (47k to 5 V)
 *   D11 PB5  -> SI    (47k to 5 V)
 *   D10 PA11 -> CS    (47k to 5 V)
 *   D12 PB4  <- SO    (direct)
 * 47k with ~30 pF rises past the MCP2515's 0.7 VDD in ~2 us; the 10 us half clock leaves 5x margin
 * (25 us dropped capture frames: ~9 ms per received frame kept the node ~90% busy).
 * Clock: HSI 8 MHz, no PLL. LD3 (PB3) toggles on every received frame. */
#include <stdint.h>

#define REG(a) (*(volatile uint32_t*)(a))

/* RCC */
#define RCC_AHBENR REG(0x40021014)
#define RCC_APB1ENR REG(0x4002101C)
/* GPIO */
#define GPIOA 0x48000000u
#define GPIOB 0x48000400u
#define MODER(p) REG((p) + 0x00)
#define OTYPER(p) REG((p) + 0x04)
#define OSPEEDR(p) REG((p) + 0x08)
#define PUPDR(p) REG((p) + 0x0C)
#define IDR(p) REG((p) + 0x10)
#define ODR(p) REG((p) + 0x14)
#define BSRR(p) REG((p) + 0x18)
#define AFRL(p) REG((p) + 0x20)
#define AFRH(p) REG((p) + 0x24)
/* USART2 */
#define U2_CR1 REG(0x40004400)
#define U2_BRR REG(0x4000440C)
#define U2_ISR REG(0x4000441C)
#define U2_ICR REG(0x40004420)
#define U2_RDR REG(0x40004424)
#define U2_TDR REG(0x40004428)
#define NVIC_ISER REG(0xE000E100)
/* SysTick */
#define SYST_CSR REG(0xE000E010)
#define SYST_RVR REG(0xE000E014)
#define SYST_CVR REG(0xE000E018)

/* Pins */
#define SCK_PORT GPIOA
#define SCK_PIN 8
#define CS_PORT GPIOA
#define CS_PIN 11
#define SI_PORT GPIOB
#define SI_PIN 5
#define SO_PORT GPIOB
#define SO_PIN 4
#define LED_PIN 3 /* PB3, LD3 */

/* MCP2515 */
#define MCP_RESET 0xC0
#define MCP_READ 0x03
#define MCP_WRITE 0x02
#define MCP_READ_RX0 0x90
#define MCP_READ_RX1 0x94
#define MCP_LOAD_TX0 0x40
#define MCP_RTS_TX0 0x81
#define MCP_READ_STATUS 0xA0
#define CANSTAT 0x0E
#define CANCTRL 0x0F
#define TEC 0x1C
#define REC 0x1D
#define CNF3 0x28
#define CNF2 0x29
#define CNF1 0x2A
#define CANINTE 0x2B
#define CANINTF 0x2C
#define EFLG 0x2D
#define TXB0CTRL 0x30
#define RXB0CTRL 0x60
#define RXB1CTRL 0x70

/* 500 kbit/s from 8 MHz: TQ 250 ns, 8 TQ = sync 1 + prop 2 + PS1 3 + PS2 2, sample at 75% */
#define CNF1_500K 0x00
#define CNF2_500K 0x91
#define CNF3_500K 0x01

#define SPEED_CMD_ID 0x200 /* speed command: int16 real rpm, little-endian */
#define STATUS_ID 0x101    /* motor status: int16 rpm, int16 target, int16 iq 0.01 A, flags, counter */
#define SPEED_REPEAT_MS 100
#define CAPTURE_ID 0x201   /* capture request: uint8 decimation */
#define TEST_ID 0x321

/* ---------- time ---------- */
static volatile uint32_t ms;

void SysTick_Handler(void)
{
	ms++;
}

static void delay_ms(uint32_t n)
{
	uint32_t t0 = ms;
	while (ms - t0 < n)
		;
}

static void delay_us(uint32_t n) /* SysTick counts down from 7999 at 8 MHz */
{
	uint32_t el = 0, prev = SYST_CVR;
	n *= 8;
	while (el < n) {
		uint32_t now = SYST_CVR;
		el += (prev >= now) ? prev - now : prev + 8000 - now;
		prev = now;
	}
}

/* ---------- UART ---------- */
static void uart_putc(char c)
{
	while (!(U2_ISR & (1u << 7))) /* TXE */
		;
	U2_TDR = (uint8_t)c;
}

static void uart_puts(const char* s)
{
	while (*s) {
		if (*s == '\n')
			uart_putc('\r');
		uart_putc(*s++);
	}
}

static void put_hex(uint32_t v, int digits)
{
	while (digits--)
		uart_putc("0123456789ABCDEF"[(v >> (4 * digits)) & 0xF]);
}

static void put_dec(int32_t v)
{
	char b[12];
	int i = 0;
	uint32_t u = v < 0 ? (uint32_t)(-v) : (uint32_t)v;
	if (v < 0)
		uart_putc('-');
	do {
		b[i++] = (char)('0' + u % 10);
		u /= 10;
	} while (u);
	while (i)
		uart_putc(b[--i]);
}

/* Received characters are buffered by the interrupt, so the slow SPI polling cannot drop them */
static volatile uint8_t rx_buf[64];
static volatile uint8_t rx_head, rx_tail;

void USART2_IRQHandler(void)
{
	if (U2_ISR & (1u << 3)) /* overrun */
		U2_ICR = 1u << 3;
	while (U2_ISR & (1u << 5)) { /* RXNE */
		uint8_t c = (uint8_t)U2_RDR, h = (uint8_t)((rx_head + 1) % sizeof(rx_buf));
		if (h != rx_tail) {
			rx_buf[rx_head] = c;
			rx_head = h;
		}
	}
}

static int uart_getc(void) /* -1 if nothing */
{
	int c;
	if (rx_tail == rx_head)
		return -1;
	c = rx_buf[rx_tail];
	rx_tail = (uint8_t)((rx_tail + 1) % sizeof(rx_buf));
	return c;
}

/* ---------- bit-banged SPI, mode 0 ---------- */
#define SPI_HALF_US (10) /* half SCK period: ~50 kHz, for the 47k pull-ups */

static void spi_delay(void)
{
	delay_us(SPI_HALF_US);
}

static void pin_set(uint32_t port, int pin, int v)
{
	BSRR(port) = v ? (1u << pin) : (1u << (pin + 16));
}

static uint8_t spi_xfer(uint8_t out)
{
	uint8_t in = 0;
	for (int b = 7; b >= 0; b--) {
		pin_set(SI_PORT, SI_PIN, (out >> b) & 1);
		spi_delay();
		pin_set(SCK_PORT, SCK_PIN, 1); /* MCP2515 samples SI on the rising edge */
		spi_delay();
		in = (uint8_t)((in << 1) | ((IDR(SO_PORT) >> SO_PIN) & 1));
		pin_set(SCK_PORT, SCK_PIN, 0);
	}
	return in;
}

static void cs(int active)
{
	spi_delay();
	pin_set(CS_PORT, CS_PIN, !active);
	spi_delay();
}

/* ---------- MCP2515 ---------- */
static uint8_t mcp_read(uint8_t addr)
{
	uint8_t v;
	cs(1);
	spi_xfer(MCP_READ);
	spi_xfer(addr);
	v = spi_xfer(0);
	cs(0);
	return v;
}

static void mcp_write(uint8_t addr, uint8_t v)
{
	cs(1);
	spi_xfer(MCP_WRITE);
	spi_xfer(addr);
	spi_xfer(v);
	cs(0);
}

static uint8_t mcp_status(void)
{
	uint8_t v;
	cs(1);
	spi_xfer(MCP_READ_STATUS);
	v = spi_xfer(0);
	cs(0);
	return v;
}

static int mcp_init(void)
{
	uint8_t st;

	cs(1);
	spi_xfer(MCP_RESET);
	cs(0);
	delay_ms(5);

	st = mcp_read(CANSTAT);
	uart_puts("MCP2515 CANSTAT after reset: 0x");
	put_hex(st, 2);
	if ((st & 0xE0) != 0x80) {
		uart_puts("  (expected 0x80: check SPI wiring, pull-ups and 5 V)\n");
		return 0;
	}
	uart_puts("  OK, configuration mode\n");

	mcp_write(CNF1, CNF1_500K);
	mcp_write(CNF2, CNF2_500K);
	mcp_write(CNF3, CNF3_500K);
	mcp_write(RXB0CTRL, 0x64); /* receive any frame, roll over into RXB1 */
	mcp_write(RXB1CTRL, 0x60); /* receive any frame */
	mcp_write(CANINTE, 0x00);  /* polled */
	mcp_write(CANINTF, 0x00);
	mcp_write(CANCTRL, 0x00);  /* Normal mode, CLKOUT off */
	delay_ms(2);

	st = mcp_read(CANSTAT);
	uart_puts("CANSTAT: 0x");
	put_hex(st, 2);
	if (st & 0xE0) {
		uart_puts("  (did not enter Normal mode)\n");
		return 0;
	}
	uart_puts("  Normal mode, 500 kbit/s\n");
	return 1;
}

static void print_frame(const uint8_t* b) /* SIDH SIDL EID8 EID0 DLC D0..D7 */
{
	uint8_t dlc = b[4] & 0x0F, n = dlc > 8 ? 8 : dlc;
	uint32_t id = ((uint32_t)b[0] << 3) | (b[1] >> 5);
	int ext = b[1] & 0x08;

	if (ext)
		id = (id << 18) | ((uint32_t)(b[1] & 3) << 16) | ((uint32_t)b[2] << 8) | b[3];
	uart_puts("[");
	put_dec((int32_t)ms);
	uart_puts(" ms] RX id 0x");
	put_hex(id, ext ? 8 : 3);
	if (b[4] & 0x40)
		uart_puts(" RTR");
	uart_puts(" dlc ");
	put_dec(dlc);
	uart_puts(" :");
	for (int i = 0; i < n; i++) {
		uart_putc(' ');
		put_hex(b[5 + i], 2);
	}
	uart_puts("  \"");
	for (int i = 0; i < n; i++)
		uart_putc(b[5 + i] >= 32 && b[5 + i] < 127 ? (char)b[5 + i] : '.');
	uart_puts("\"\n");
}

static uint8_t raw_mode;

static void print_raw(const uint8_t* b)
{
	uint8_t n = b[4] & 0x0F;
	if (n > 8)
		n = 8;
	uart_puts("F ");
	put_hex(((uint32_t)b[0] << 3) | (b[1] >> 5), 3);
	uart_putc(' ');
	for (int i = 0; i < n; i++)
		put_hex(b[5 + i], 2);
	uart_puts("\n");
}

/* ---------- motor status ---------- */
static uint8_t st_data[8], st_valid, st_flags_shown = 0xFF, monitor;
static uint32_t st_ms, st_print_ms;

static void print_status(void)
{
	static const char* const names[] = {"OVERCURRENT", "TIMEOUT", "NO_HALL", "ISR_OVERRUN", "LEARNING"};
	int16_t rpm = (int16_t)(st_data[0] | (st_data[1] << 8));
	int16_t tgt = (int16_t)(st_data[2] | (st_data[3] << 8));
	int16_t iq = (int16_t)(st_data[4] | (st_data[5] << 8));
	uint8_t f = st_data[6];

	if (!st_valid) {
		uart_puts("no status received yet\n");
		return;
	}
	uart_puts("[");
	put_dec((int32_t)st_ms);
	uart_puts(" ms] motor ");
	put_dec(rpm);
	uart_puts(" rpm (target ");
	put_dec(tgt);
	uart_puts(")  iq ");
	if (iq < 0) {
		uart_putc('-');
		iq = (int16_t)-iq;
	}
	put_dec(iq / 100);
	uart_putc('.');
	uart_putc((char)('0' + (iq / 10) % 10));
	uart_putc((char)('0' + iq % 10));
	uart_puts(" A  flags");
	if (!f)
		uart_puts(" none");
	for (int i = 0; i < 5; i++)
		if (f & (1u << i)) {
			uart_putc(' ');
			uart_puts(names[i]);
		}
	uart_puts("\n");
}

static void status_frame(const uint8_t* b)
{
	volatile uint8_t* d = st_data;

	for (int i = 0; i < 8; i++)
		d[i] = b[5 + i];
	st_valid = 1;
	st_ms = ms;
	if (st_data[6] != st_flags_shown || (monitor && ms - st_print_ms >= 500)) {
		st_flags_shown = st_data[6];
		st_print_ms = ms;
		print_status();
	}
}

static void mcp_poll_rx(void)
{
	uint8_t st = mcp_status();

	for (int k = 0; k < 2; k++) {
		if (st & (1u << k)) { /* RX0IF / RX1IF */
			uint8_t b[13];
			cs(1);
			spi_xfer(k ? MCP_READ_RX1 : MCP_READ_RX0); /* the flag clears when CS rises */
			for (int i = 0; i < 13; i++)
				b[i] = spi_xfer(0);
			cs(0);
			if (raw_mode)
				print_raw(b);
			else if ((((uint16_t)b[0] << 3) | (b[1] >> 5)) == STATUS_ID && !(b[1] & 0x08) && (b[4] & 0x0F) == 8)
				status_frame(b);
			else
				print_frame(b);
			BSRR(GPIOB) = (ODR(GPIOB) & (1u << LED_PIN)) ? (1u << (LED_PIN + 16)) : (1u << LED_PIN);
		}
	}
}

static void mcp_send_q(uint16_t id, const uint8_t* data, uint8_t len, int quiet)
{
	if (mcp_read(TXB0CTRL) & 0x08) {
		if (!quiet)
			uart_puts("TX busy: previous frame not acknowledged, aborting it\n");
		mcp_write(TXB0CTRL, 0x00);
	}
	cs(1);
	spi_xfer(MCP_LOAD_TX0);
	spi_xfer((uint8_t)(id >> 3));
	spi_xfer((uint8_t)((id & 7) << 5)); /* standard ID */
	spi_xfer(0);
	spi_xfer(0);
	spi_xfer(len);
	for (int i = 0; i < len; i++)
		spi_xfer(data[i]);
	cs(0);
	cs(1);
	spi_xfer(MCP_RTS_TX0);
	cs(0);
	if (quiet)
		return;
	uart_puts("TX id 0x");
	put_hex(id, 3);
	uart_puts(" dlc ");
	put_dec(len);
	uart_puts(" :");
	for (int i = 0; i < len; i++) {
		uart_putc(' ');
		put_hex(data[i], 2);
	}
	uart_puts("\n");
}

static void mcp_send(uint16_t id, const uint8_t* data, uint8_t len)
{
	mcp_send_q(id, data, len, 0);
}

/* ---------- commands ---------- */
static int speed_repeat;
static uint8_t speed_data[4], speed_len = 2;
static uint32_t speed_ms;
static void help(void)
{
	uart_puts("Commands:\n"
		  "  s <rpm> [ramp]  speed in real rpm (id 0x200), optional ramp in rpm/s,\n"
		  "           repeated every 100 ms\n"
		  "  x        stop repeating it (the motor stops itself after 500 ms)\n"
		  "  p        print the latest motor status (id 0x101)\n"
		  "  m        status monitor on/off (twice a second)\n"
		  "  c <n>    capture 256 current samples, every n-th at 10 kHz (id 0x201)\n"
		  "  R <0|1>  raw mode for tools/can_ui.py: frames as hex, no echo\n"
		  "  t        send a test frame (id 0x321, \"NucleoOK\")\n"
		  "  e        show MCP2515 error counters and flags\n"
		  "  r        re-initialise the MCP2515\n"
		  "  h        this help\n");
}

static int parse_int(const char* s, int32_t* out)
{
	int32_t v = 0;
	int neg = 0, any = 0;
	while (*s == ' ')
		s++;
	if (*s == '-' || *s == '+')
		neg = *s++ == '-';
	while (*s >= '0' && *s <= '9') {
		v = v * 10 + (*s++ - '0');
		any = 1;
	}
	*out = neg ? -v : v;
	return any;
}

static void command(const char* line)
{
	int32_t v;

	switch (line[0]) {
	case 's': {
		const char* p = line + 1;
		int32_t ramp;
		if (!parse_int(p, &v) || v < -32768 || v > 32767) {
			uart_puts("usage: s <rpm> [ramp rpm/s]\n");
			break;
		}
		while (*p == ' ')
			p++;
		while (*p && *p != ' ') /* skip the rpm */
			p++;
		speed_data[0] = (uint8_t)(v & 0xFF);
		speed_data[1] = (uint8_t)((v >> 8) & 0xFF);
		speed_len = 2;
		if (parse_int(p, &ramp)) {
			if (ramp < 1 || ramp > 65535) {
				uart_puts("ramp must be 1..65535 rpm/s\n");
				break;
			}
			speed_data[2] = (uint8_t)(ramp & 0xFF);
			speed_data[3] = (uint8_t)(ramp >> 8);
			speed_len = 4;
		}
		mcp_send(SPEED_CMD_ID, speed_data, speed_len);
		speed_repeat = 1;
		speed_ms = ms;
		break;
	}
	case 'x':
		speed_repeat = 0;
		uart_puts("speed command no longer repeated\n");
		break;
	case 'p':
		print_status();
		break;
	case 'c': {
		uint8_t d[1];
		if (!parse_int(line + 1, &v))
			v = 1;
		if (v < 1 || v > 255) {
			uart_puts("usage: c <1..255>\n");
			break;
		}
		d[0] = (uint8_t)v;
		mcp_send(CAPTURE_ID, d, 1);
		break;
	}
	case 'R':
		if (!parse_int(line + 1, &v))
			v = 1;
		raw_mode = v != 0;
		uart_puts(raw_mode ? "raw mode on\n" : "raw mode off\n");
		break;
	case 'm':
		monitor = !monitor;
		uart_puts(monitor ? "monitor on\n" : "monitor off\n");
		break;
	case 't': {
		static const uint8_t d[8] = {'N', 'u', 'c', 'l', 'e', 'o', 'O', 'K'};
		mcp_send(TEST_ID, d, 8);
		break;
	}
	case 'e':
		uart_puts("TEC ");
		put_dec(mcp_read(TEC));
		uart_puts("  REC ");
		put_dec(mcp_read(REC));
		uart_puts("  EFLG 0x");
		put_hex(mcp_read(EFLG), 2);
		uart_puts("  CANSTAT 0x");
		put_hex(mcp_read(CANSTAT), 2);
		uart_puts("\n");
		break;
	case 'r':
		mcp_init();
		break;
	case 'h':
	case '?':
		help();
		break;
	case 0:
		break;
	default:
		uart_puts("unknown command, h for help\n");
	}
}

/* ---------- init ---------- */
static void hw_init(void)
{
	RCC_AHBENR |= (1u << 17) | (1u << 18); /* GPIOA, GPIOB */
	RCC_APB1ENR |= 1u << 17;               /* USART2 */

	/* SPI outputs: released (high) before they become outputs, open-drain, no internal pulls
	 * (5 V tolerant pins must not have the internal pull-ups on with 5 V applied) */
	BSRR(GPIOA) = (1u << CS_PIN) | (1u << (SCK_PIN + 16)); /* CS high, SCK low (mode 0 idle) */
	BSRR(GPIOB) = 1u << SI_PIN;
	OTYPER(GPIOA) |= (1u << SCK_PIN) | (1u << CS_PIN);
	OTYPER(GPIOB) |= 1u << SI_PIN;
	PUPDR(GPIOA) &= ~((3u << (2 * SCK_PIN)) | (3u << (2 * CS_PIN)));
	PUPDR(GPIOB) &= ~((3u << (2 * SI_PIN)) | (3u << (2 * SO_PIN)));
	MODER(GPIOA) = (MODER(GPIOA) & ~((3u << (2 * SCK_PIN)) | (3u << (2 * CS_PIN)))) |
		       (1u << (2 * SCK_PIN)) | (1u << (2 * CS_PIN));
	MODER(GPIOB) = (MODER(GPIOB) & ~((3u << (2 * SI_PIN)) | (3u << (2 * SO_PIN)) | (3u << (2 * LED_PIN)))) |
		       (1u << (2 * SI_PIN)) | (1u << (2 * LED_PIN)); /* SO input, LED push-pull */

	/* USART2: PA2 TX, PA15 RX (AF1), wired to the ST-LINK virtual COM port */
	AFRL(GPIOA) = (AFRL(GPIOA) & ~(0xFu << 8)) | (1u << 8);
	AFRH(GPIOA) = (AFRH(GPIOA) & ~(0xFu << 28)) | (1u << 28);
	MODER(GPIOA) = (MODER(GPIOA) & ~((3u << 4) | (3u << 30))) | (2u << 4) | (2u << 30);
	PUPDR(GPIOA) = (PUPDR(GPIOA) & ~(3u << 30)) | (1u << 30); /* RX pull-up */
	U2_BRR = 69;                                              /* 8 MHz / 115200 */
	U2_CR1 = (1u << 5) | (1u << 3) | (1u << 2) | 1u;          /* RXNEIE, TE, RE, UE */
	NVIC_ISER = 1u << 28;                                     /* USART2 */

	/* SysTick: 1 ms interrupt at 8 MHz */
	SYST_RVR = 8000 - 1;
	SYST_CVR = 0;
	SYST_CSR = 7; /* processor clock, interrupt, enabled */
}

int main(void)
{
	char line[32];
	int n = 0;

	hw_init();
	delay_ms(20); /* MCP2515 power-up */
	uart_puts("\n\nNucleo-F042K6 CAN node (MCP2515, 500 kbit/s)\n");
	mcp_init();
	help();
	uart_puts("> ");

	for (;;) {
		int c;
		mcp_poll_rx();
		if (speed_repeat && ms - speed_ms >= SPEED_REPEAT_MS) {
			speed_ms = ms;
			mcp_send_q(SPEED_CMD_ID, speed_data, speed_len, 1);
		}
		c = uart_getc();
		if (c < 0)
			continue;
		if (c == '\r' || c == '\n') {
			if (!raw_mode)
				uart_puts("\n");
			line[n] = 0;
			command(line);
			n = 0;
			if (!raw_mode)
				uart_puts("> ");
		} else if ((c == 8 || c == 127) && n) {
			n--;
			if (!raw_mode)
				uart_puts("\b \b");
		} else if (c >= 32 && n < (int)sizeof(line) - 1) {
			line[n++] = (char)c;
			if (!raw_mode)
				uart_putc((char)c);
		}
	}
}
