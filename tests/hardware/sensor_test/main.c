/* Drop-sensor test - PIC16F887, XC8, 4 MHz internal oscillator
 *
 * Reads the HW-201 OUT pin on RB0 and shows the beam state on the LCD:
 *   Line 1: "BEAM CLEAR" or "BEAM BLOCKED"
 *   Line 2: number of times the beam was blocked, and the raw pin level
 * Green LED (RE0) = clear, red LED (RE2) = blocked, short beep on every block.
 *
 * Same wiring as the main project:
 *   RB0 = HW-201 OUT, RE0/RE2 = green/red LED, RC2 = buzzer transistor,
 *   RD2 = LCD RS, RD3 = LCD E, RD4-RD7 = LCD D4-D7, LCD R/W to ground.
 *
 * If the messages come out the wrong way round, change BLOCKED_LEVEL to 0.
 */

#pragma config FOSC = INTRC_NOCLKOUT
#pragma config WDTE = OFF
#pragma config PWRTE = OFF
#pragma config MCLRE = OFF
#pragma config CP = OFF
#pragma config CPD = OFF
#pragma config BOREN = OFF
#pragma config IESO = OFF
#pragma config FCMEN = OFF
#pragma config LVP = OFF
#pragma config BOR4V = BOR40V
#pragma config WRT = OFF

#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 4000000

#define BLOCKED_LEVEL 1         /* HW-201 OUT is normally high when the beam is blocked */
#define SENSOR     RB0
#define LED_GREEN  RE0
#define LED_RED    RE2
#define LCD_RS     RD2
#define LCD_EN     RD3

static void lcd_nibble(uint8_t n) {
    PORTD = (PORTD & 0x0F) | (n & 0xF0);
    LCD_EN = 1;
    NOP();
    LCD_EN = 0;
}

static void lcd_byte(uint8_t b, uint8_t is_data) {
    LCD_RS = (is_data != 0);
    lcd_nibble(b);
    lcd_nibble((uint8_t)(b << 4));
    __delay_us(50);
}

static void lcd_cmd(uint8_t c) {
    lcd_byte(c, 0);
    if (c < 4) __delay_ms(2);   /* clear and home need about 1.6 ms */
}

static void lcd_init(void) {
    __delay_ms(20);
    LCD_RS = 0;
    lcd_nibble(0x30); __delay_ms(5);
    lcd_nibble(0x30); __delay_ms(1);
    lcd_nibble(0x30); __delay_ms(1);
    lcd_nibble(0x20); __delay_ms(1);
    lcd_cmd(0x28);              /* 4-bit, 2 lines, 5x8 */
    lcd_cmd(0x0C);              /* display on, cursor off */
    lcd_cmd(0x06);              /* increment, no shift */
    lcd_cmd(0x01);              /* clear */
}

/* Write a 16-character line, padding with spaces so old text is overwritten */
static void lcd_line(uint8_t row, const char *s) {
    uint8_t i;
    lcd_cmd(row ? 0xC0 : 0x80);
    for (i = 0; i < 16; i++) lcd_byte(*s ? (uint8_t)*s++ : ' ', 1);
}

static void beep(void) {
    uint8_t i;
    for (i = 0; i < 100; i++) {     /* 100 cycles of 1 kHz = 0.1 s */
        RC2 = 1; __delay_us(500);
        RC2 = 0; __delay_us(500);
    }
}

void main(void) {
    char line2[17];
    uint16_t blocks = 0;
    uint16_t n;
    uint8_t i, now, last = 2;       /* 2 forces the first screen update */

    OSCCON = 0b01100000;            /* 4 MHz */
    ANSEL = 0; ANSELH = 0;          /* all digital */
    TRISB = 0b00000001;             /* RB0 input */
    TRISC = 0; PORTC = 0;           /* RC2 buzzer output */
    TRISD = 0; PORTD = 0;           /* LCD */
    TRISE = 0; PORTE = 0;           /* LEDs */

    lcd_init();
    lcd_line(0, "Sensor test");
    lcd_line(1, "Starting...");
    __delay_ms(1000);

    for (;;) {
        now = SENSOR;
        if (now != last) {
            __delay_ms(20);                 /* ignore a short glitch */
            if (SENSOR != now) continue;
            if (now == BLOCKED_LEVEL && last != 2) { blocks++; beep(); }
            last = now;

            LED_RED   = (now == BLOCKED_LEVEL);
            LED_GREEN = (now != BLOCKED_LEVEL);
            lcd_line(0, now == BLOCKED_LEVEL ? "BEAM BLOCKED" : "BEAM CLEAR");

            /* "Blocks:00012 RB0=1" built by hand, no printf needed */
            const char *head = "Blocks:";
            for (i = 0; i < 7; i++) line2[i] = head[i];
            n = blocks;
            for (i = 11; i >= 7; i--) { line2[i] = (char)('0' + n % 10); n /= 10; }
            line2[12] = ' '; line2[13] = 'R'; line2[14] = '='; line2[15] = (char)('0' + now);
            line2[16] = 0;
            lcd_line(1, line2);
        }
    }
}
