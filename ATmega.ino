/*
 * ATmega32A - Bluetooth + Keypad + LCD + Active Buzzer
 * Atmel / Microchip Studio, AVR-GCC
 *
 * Actual MCU clock: Internal 8 MHz
 * HC-05: 9600 baud, 8N1
 *
 * No servo or motor control.
 *
 * CONNECTIONS:
 * HC-05 TXD -> PD0 / RXD
 * HC-05 RXD <- PD1 / TXD through voltage divider
 *
 * LCD SCL -> PC0
 * LCD SDA -> PC1
 *
 * Active buzzer control -> PB0, HIGH = ON
 *
 * Keypad R1..R4 -> PA0..PA3
 * Keypad C1..C4 -> PA4..PA7
 *
 * AVCC -> +5V
 * All grounds connected together.
 *
 * KEYPAD:
 * A = OPEN
 * B = CLOSE
 *
 * OPEN:  LCD OPEN   + 1000 ms beep
 * CLOSE: LCD CLOSED + 150 ms beep
 */

#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#if F_CPU != 8000000UL
#error "This code requires an actual 8 MHz MCU clock."
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <stdint.h>
#include <string.h>

/* ================= SETTINGS ================= */

#define LCD_ADDRESS       0x27
#define LCD_RS            0x01
#define LCD_EN            0x04
#define LCD_BL            0x08

#define BUZZER_PIN        PB0
#define OPEN_BEEP_MS      1000U
#define CLOSE_BEEP_MS     150U

#define RX_SIZE           128
#define COMMAND_SIZE      48
#define COMMAND_IDLE_MS   250UL
#define KEY_DEBOUNCE_MS   25UL

static volatile uint32_t system_ms = 0;

static volatile uint8_t rx_buffer[RX_SIZE];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;
static volatile uint8_t rx_error = 0;

static uint8_t buzzer_active = 0;
static uint32_t buzzer_started_at = 0;
static uint16_t buzzer_duration_ms = 0;

/* ================= INTERRUPTS ================= */

ISR(TIMER0_COMP_vect)
{
    system_ms++;
}

ISR(USART_RXC_vect)
{
    uint8_t status = UCSRA;
    uint8_t data = UDR;
    uint8_t next =
        (uint8_t)((rx_head + 1U) & (RX_SIZE - 1U));

    if ((status & ((1 << FE) |
                   (1 << DOR) |
                   (1 << UPE))) ||
        next == rx_tail) {
        rx_error = 1;
        return;
    }

    rx_buffer[rx_head] = data;
    rx_head = next;
}

/* ================= TIMER ================= */

static void Timer0_Init(void)
{
    /* 8 MHz / 64 / 125 = 1000 Hz */
    TCCR0 = 0;
    TCNT0 = 0;
    OCR0 = 124;

    TIMSK |= (1 << OCIE0);

    TCCR0 = (1 << WGM01) |
            (1 << CS01) |
            (1 << CS00);
}

static uint32_t Millis(void)
{
    uint32_t value;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        value = system_ms;
    }

    return value;
}

/* ================= ACTIVE BUZZER ================= */

static void Buzzer_Init(void)
{
    PORTB &= ~(1 << BUZZER_PIN);
    DDRB |= (1 << BUZZER_PIN);
}

static void Buzzer_Start(uint16_t duration_ms)
{
    buzzer_started_at = Millis();
    buzzer_duration_ms = duration_ms;
    buzzer_active = 1;

    PORTB |= (1 << BUZZER_PIN);
}

static void Buzzer_Task(void)
{
    if (buzzer_active &&
        (uint32_t)(Millis() - buzzer_started_at) >=
        buzzer_duration_ms) {

        PORTB &= ~(1 << BUZZER_PIN);
        buzzer_active = 0;
    }
}

/* ================= UART ================= */

static void UART_Init(void)
{
    UCSRA = 0;
    UBRRH = 0;
    UBRRL = 51;

    UCSRB = (1 << RXEN) |
            (1 << TXEN) |
            (1 << RXCIE);

    UCSRC = (1 << URSEL) |
            (1 << UCSZ1) |
            (1 << UCSZ0);
}

static void UART_Print(const char *text)
{
    while (*text) {
        while (!(UCSRA & (1 << UDRE))) {}
        UDR = (uint8_t)*text++;
    }
}

/* ================= I2C ================= */

static uint8_t I2C_Wait(void)
{
    uint16_t timeout = 10000;

    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0)
            return 0;
    }

    return 1;
}

static void I2C_Stop(void)
{
    TWCR = (1 << TWINT) |
           (1 << TWEN) |
           (1 << TWSTO);
}

static uint8_t I2C_Write(uint8_t value, uint8_t expected)
{
    TWDR = value;
    TWCR = (1 << TWINT) | (1 << TWEN);

    if (!I2C_Wait())
        return 0;

    return (TWSR & 0xF8) == expected;
}

/* ================= LCD ================= */

/*
 * PCF8574 mapping:
 * P0=RS, P1=RW, P2=EN, P3=Backlight
 * P4..P7=LCD D4..D7
 */
static void LCD_Expander(uint8_t value)
{
    uint8_t status;

    TWCR = (1 << TWINT) |
           (1 << TWSTA) |
           (1 << TWEN);

    if (I2C_Wait()) {
        status = TWSR & 0xF8;

        if (status == 0x08 || status == 0x10) {
            if (I2C_Write(
                    (uint8_t)(LCD_ADDRESS << 1),
                    0x18)) {
                I2C_Write(value | LCD_BL, 0x28);
            }
        }
    }

    I2C_Stop();
}

static void LCD_Nibble(uint8_t value)
{
    LCD_Expander(value & (uint8_t)~LCD_EN);
    LCD_Expander(value | LCD_EN);
    _delay_us(2);

    LCD_Expander(value & (uint8_t)~LCD_EN);
    _delay_us(50);
}

static void LCD_Byte(uint8_t value, uint8_t rs)
{
    LCD_Nibble((value & 0xF0) | rs);
    LCD_Nibble(
        (uint8_t)(((value << 4) & 0xF0) | rs));
}

static void LCD_Command(uint8_t command)
{
    LCD_Byte(command, 0);

    if (command == 0x01 || command == 0x02)
        _delay_ms(2);
}

static void LCD_Line(uint8_t row, const char *text)
{
    uint8_t i;

    LCD_Command(row ? 0xC0 : 0x80);

    for (i = 0; i < 16; i++) {
        if (*text)
            LCD_Byte((uint8_t)*text++, LCD_RS);
        else
            LCD_Byte(' ', LCD_RS);
    }
}

static void LCD_Init(void)
{
    DDRC &= ~((1 << PC0) | (1 << PC1));
    PORTC |= (1 << PC0) | (1 << PC1);

    TWSR = 0;
    TWBR = 32;
    TWCR = (1 << TWEN);

    _delay_ms(50);

    LCD_Nibble(0x30);
    _delay_ms(5);

    LCD_Nibble(0x30);
    _delay_ms(1);

    LCD_Nibble(0x30);
    LCD_Nibble(0x20);

    LCD_Command(0x28);
    LCD_Command(0x0C);
    LCD_Command(0x06);
    LCD_Command(0x01);
}

/* ================= OPEN / CLOSE INDICATION ================= */

static void Set_State(uint8_t open, const char *source)
{
    LCD_Line(0, source);

    if (open) {
        LCD_Line(1, "State: OPEN");
        UART_Print("STATE:OPEN\r\n");
        Buzzer_Start(OPEN_BEEP_MS);
    } else {
        LCD_Line(1, "State: CLOSED");
        UART_Print("STATE:CLOSED\r\n");
        Buzzer_Start(CLOSE_BEEP_MS);
    }
}

/* ================= KEYPAD ================= */

static void Keypad_Init(void)
{
    /* Rows released; column pull-ups enabled. */
    DDRA = 0x00;
    PORTA = 0xF0;
}

static char Keypad_Raw(void)
{
    static const char keys[4][4] = {
        {'1', '2', '3', 'A'},
        {'4', '5', '6', 'B'},
        {'7', '8', '9', 'C'},
        {'*', '0', '#', 'D'}
    };

    uint8_t row;
    uint8_t col;
    uint8_t columns;
    uint8_t count = 0;
    char found = 0;

    for (row = 0; row < 4; row++) {
        /* Selected row LOW; other rows high impedance. */
        DDRA = (uint8_t)(1U << row);
        _delay_us(5);

        columns = (uint8_t)((~PINA >> 4) & 0x0F);

        for (col = 0; col < 4; col++) {
            if (columns & (1U << col)) {
                found = keys[row][col];
                count++;
            }
        }
    }

    DDRA = 0x00;

    return (count == 1) ? found : 0;
}

static char Keypad_Event(void)
{
    static char candidate = 0;
    static char stable = 0;
    static uint32_t changed_at = 0;

    char raw = Keypad_Raw();
    uint32_t now = Millis();

    if (raw != candidate) {
        candidate = raw;
        changed_at = now;
    }

    if ((uint32_t)(now - changed_at) >=
        KEY_DEBOUNCE_MS) {

        if (stable != candidate) {
            stable = candidate;

            if (stable)
                return stable;
        }
    }

    return 0;
}

/* ================= BLUETOOTH COMMANDS ================= */

static void Normalize_Command(char *text)
{
    uint8_t read_pos = 0;
    uint8_t write_pos = 0;
    uint8_t pending_space = 0;

    while (text[read_pos]) {
        char c = text[read_pos++];

        if (c >= 'a' && c <= 'z')
            c = (char)(c - ('a' - 'A'));

        if (c == ' ' || c == '\t') {
            if (write_pos)
                pending_space = 1;
            continue;
        }

        if (pending_space) {
            text[write_pos++] = ' ';
            pending_space = 0;
        }

        text[write_pos++] = c;
    }

    text[write_pos] = '\0';
}

static void Process_Command(char *command)
{
    Normalize_Command(command);

    if (!command[0])
        return;

    /* Retain the command formats used by previous firmware. */
    if (strcmp(command, "OPEN") == 0 ||
        strcmp(command, "OPEN SERVO") == 0 ||
        strcmp(command, "OPEN THE SERVO") == 0 ||
        strcmp(command, "O") == 0 ||
        strcmp(command, "1") == 0) {

        Set_State(1, "Bluetooth");

    } else if (
        strcmp(command, "CLOSE") == 0 ||
        strcmp(command, "CLOSE SERVO") == 0 ||
        strcmp(command, "CLOSE THE SERVO") == 0 ||
        strcmp(command, "C") == 0 ||
        strcmp(command, "0") == 0) {

        Set_State(0, "Bluetooth");

    } else {
        LCD_Line(0, "Unknown command");
        LCD_Line(1, command);

        UART_Print("UNKNOWN:");
        UART_Print(command);
        UART_Print("\r\n");
    }
}

static void Bluetooth_Task(void)
{
    static char command[COMMAND_SIZE];
    static uint8_t length = 0;
    static uint8_t discard = 0;
    static uint32_t last_byte_at = 0;

    if (rx_error) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            rx_tail = rx_head;
            rx_error = 0;
        }

        length = 0;
        discard = 1;
        last_byte_at = Millis();

        UART_Print("ERROR:RX\r\n");
    }

    while (rx_tail != rx_head) {
        char c = (char)rx_buffer[rx_tail];

        rx_tail = (uint8_t)(
            (rx_tail + 1U) & (RX_SIZE - 1U));

        last_byte_at = Millis();

        if (c == '\r' || c == '\n' || c == '\0') {
            if (!discard && length) {
                command[length] = '\0';
                Process_Command(command);
            }

            length = 0;
            discard = 0;

        } else if (!discard) {
            if ((c >= 32 && c <= 126) || c == '\t') {
                if (length < COMMAND_SIZE - 1) {
                    command[length++] = c;
                } else {
                    length = 0;
                    discard = 1;
                }
            } else {
                length = 0;
                discard = 1;
            }
        }

        Buzzer_Task();
    }

    /* Handle apps sending commands without a newline. */
    if ((length || discard) &&
        (uint32_t)(Millis() - last_byte_at) >=
        COMMAND_IDLE_MS) {

        if (!discard && length) {
            command[length] = '\0';
            Process_Command(command);
        }

        length = 0;
        discard = 0;
    }
}

/* ================= MAIN ================= */

int main(void)
{
    char key;

    Keypad_Init();
    Buzzer_Init();
    UART_Init();
    Timer0_Init();

    sei();

    LCD_Init();

    LCD_Line(0, "A:OPEN B:CLOSE");
    LCD_Line(1, "Waiting command");

    UART_Print("READY:OPEN/CLOSE\r\n");

    while (1) {
        Buzzer_Task();
        Bluetooth_Task();

        key = Keypad_Event();

        if (key == 'A') {
            Set_State(1, "Keypad");
        } else if (key == 'B') {
            Set_State(0, "Keypad");
        }

        Buzzer_Task();
    }
}