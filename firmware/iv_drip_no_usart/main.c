/* IV Drip Rate Monitor - PIC16F887, XC8, 4 MHz internal oscillator
 * Version without the USART link (the serial version is in ../backup/main_with_usart.c)
 *
 * RB0/INT  drop sensor, HW-201 OUT (rising edge = one drop)   external interrupt
 * RA0/AN0  potentiometer: Set = target flow 20-300 mL/h        ADC
 * RC2/CCP1 buzzer, pitch depends on alarm type                PWM (Timer2)
 * RB4      MUTE button       (active low)
 * RB5      START/STOP button (active low)
 * RE0/RE1/RE2  green / yellow / red LED
 * RD2 = RS, RD3 = E, RD4-RD7 = D4-D7   16x2 HD44780 LCD, 4-bit mode, R/W grounded
 *
 * Rate and Set are both in mL/h, the unit on the prescription (DROP_FACTOR drops = 1 mL).
 *
 * Timer0 interrupt gives a 1 ms tick; everything in main() is timed from it.
 * The only delays are in lcd_init(), before the system starts running.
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

/* ---- tuning knobs ---- */
#define TMR0_RELOAD      6      /* 250 counts x 4 us = 1 ms. Raise by 1 if the clock runs slow on real hardware */
#define DROP_QUIET_MS    300    /* a drop counts only after 300 ms with no edge: a toggling sensor gives one count */
#define STOP_TIMEOUT_MS  10000  /* no drop for this long = bag empty or line blocked */
#define BAND_PERCENT     10     /* allowed deviation from target */
#define SETUP_MS         10000  /* no alarms for this long after START, while you set the pot and clamp */
#define RATE_DROPS       5      /* Rate = median of the last 5 drop gaps: steady, ignores one missed or extra drop */
#define DROP_FACTOR      20     /* drops per mL, printed on the giving set's packet */
#define SET_MIN          20     /* pot range for Set, mL/h. Slowest measurable drip = 1 drop per STOP_TIMEOUT = 18 mL/h */
#define SET_STEP         5
#define SET_MAX          (6000 / DROP_FACTOR)   /* = 100 drops/min (300 mL/h for 20 drops/mL), see read_target() */

#define _XTAL_FREQ 4000000      /* for __delay_ms() in lcd_init() only */

#define LED_GREEN  RE0
#define LED_YELLOW RE1
#define LED_RED    RE2
#define LCD_RS     RD2
#define LCD_EN     RD3          /* data lines D4-D7 are RD4-RD7 */
#define BTN_MUTE   RB4
#define BTN_START  RB5

/* PR2 values for Timer2 prescaler 1:16 at 4 MHz: f = 62500 / (PR2 + 1) */
#define TONE_FAST 30    /* ~2 kHz */
#define TONE_STOP 61    /* ~1 kHz */
#define TONE_SLOW 124   /* 500 Hz */

enum { ST_IDLE, ST_SYNC, ST_OK, ST_FAST, ST_SLOW, ST_STOP };

/* shared with the ISR */
static volatile uint16_t ms;            /* wraps every 65.5 s; only differences are used */
static volatile uint16_t last_drop_ms;
static volatile uint16_t last_edge_ms;   /* last rising edge of any kind, for the quiet-time check */
static volatile uint8_t  lock32;         /* ignore edges this soon after a drop, in 32 ms units (3/8 of the typical gap) */
static volatile uint16_t interval_ms;
static volatile uint16_t drops;

/* main-loop state */
static uint8_t  state = ST_IDLE;
static uint8_t  synced;                 /* 1 once two drops have been seen, so interval is valid */
static uint16_t rate;                   /* measured flow, mL/h; 0 = not known yet */
static uint16_t target = 100;           /* Set from the pot, mL/h */
static uint8_t  mute;
static uint8_t  setup;                  /* 1 for SETUP_MS after START: buzzer quiet while you adjust */
static uint16_t start_ms;
static uint16_t seen_drops;             /* drops already processed by main */
static uint16_t gaps[RATE_DROPS];       /* last drop-to-drop times in ms, newest first */
static uint8_t  n_gaps;                 /* how many of gaps[] are valid */
static uint16_t vol_base;               /* drop count at START, for the mL display */

void __interrupt() isr(void) {
    if (T0IF) {                         /* 1 ms system tick */
        T0IF = 0;
        TMR0 += TMR0_RELOAD;
        ms++;
    }
    if (INTE && INTF) {                 /* rising edge on the sensor line */
        INTF = 0;
        uint16_t quiet = ms - last_edge_ms;
        if (!RB0) quiet = 0;            /* already low again: a spike (e.g. from the buzzer), not a drop */
        else last_edge_ms = ms;         /* every real edge, even chatter, restarts the quiet time */
        if (quiet >= DROP_QUIET_MS &&   /* not the same drop toggling */
            (uint16_t)(ms - last_drop_ms) >= ((uint16_t)lock32 << 5)) {   /* nor a stray edge early in the gap */
            interval_ms = ms - last_drop_ms;
            last_drop_ms = ms;
            drops++;
        }
    }
}

/* ---- HD44780 LCD, 4-bit mode ---- */
static char lcd_buf[32];                /* line 1 then line 2; main fills it, lcd_task sends it */

static void lcd_nibble(uint8_t n) {     /* n in the upper four bits */
    PORTD = (PORTD & 0x0F) | (n & 0xF0);
    LCD_EN = 1;                         /* E pulse: 1 us per instruction at 4 MHz, 450 ns needed */
    NOP();
    LCD_EN = 0;
}

static void lcd_byte(uint8_t b, uint8_t is_data) {
    LCD_RS = (is_data != 0);
    lcd_nibble(b);                      /* high nibble first */
    lcd_nibble((uint8_t)(b << 4));
}

static void lcd_init(void) {            /* Hitachi power-up sequence for 4-bit mode */
    __delay_ms(100);                    /* 1602 modules need up to 40 ms after power-up */
    LCD_RS = 0;
    lcd_nibble(0x30); __delay_ms(5);
    lcd_nibble(0x30); __delay_ms(1);
    lcd_nibble(0x30); __delay_ms(1);
    lcd_nibble(0x20); __delay_ms(1);    /* switch to 4-bit */
    lcd_byte(0x28, 0); __delay_ms(1);   /* function set: 4-bit, 2 lines, 5x8 font */
    lcd_byte(0x0C, 0); __delay_ms(1);   /* display on, cursor off */
    lcd_byte(0x06, 0); __delay_ms(1);   /* entry mode: increment, no shift */
    lcd_byte(0x01, 0); __delay_ms(2);   /* clear */
}

/* Called once per millisecond: sends one byte, so the LCD always has > 37 us to finish
 * the previous one and the main loop never waits. The whole screen refreshes every 34 ms. */
static void lcd_task(void) {
    static uint8_t pos;
    if (pos == 0)       lcd_byte(0x80, 0);              /* cursor to line 1 */
    else if (pos <= 16) lcd_byte((uint8_t)lcd_buf[pos - 1], 1);
    else if (pos == 17) lcd_byte(0xC0, 0);              /* cursor to line 2 */
    else                lcd_byte((uint8_t)lcd_buf[pos - 2], 1);
    if (++pos == 34) pos = 0;
}

static void lcd_text(uint8_t at, const char *s) { while (*s) lcd_buf[at++] = *s++; }

static void lcd_num(uint8_t at, uint16_t n, uint8_t width) {   /* right aligned */
    uint8_t first = 1;                  /* always print at least one digit */
    while (width--) {
        lcd_buf[at + width] = (n || first) ? (char)('0' + n % 10) : ' ';
        n /= 10;
        first = 0;
    }
}

/* Shared 16-bit values are read twice until they agree instead of switching GIE off:
 * bcf/bsf on INTCON is a read-modify-write that also holds T0IF and INTF, and doing it
 * every loop lost about 3 % of the 1 ms ticks in simulation. */
static uint16_t now(void) {
    uint16_t t;
    do t = ms; while (t != ms);
    return t;
}

static void init(void) {
    OSCCON = 0b01100000;        /* 4 MHz internal oscillator */

    ANSEL  = 0b00000001;        /* only RA0/AN0 is analogue */
    ANSELH = 0;                 /* PORTB all digital */
    PORTC = 0; PORTD = 0;
    TRISA = 0b00000001;         /* RA0 input (pot) */
    TRISB = 0b00110001;         /* RB0 sensor, RB4/RB5 buttons */
    TRISC = 0b10000000;         /* RC2 PWM out; RC7 stays an input for a serial module later */
    TRISD = 0b00000011;         /* RD2-RD7 LCD */
    PORTE = 0;
    TRISE = 0b00001000;         /* RE0-RE2 LEDs */

    /* Timer0: Fosc/4 = 1 MHz, prescaler 1:4 -> 250 kHz. INT0 on rising edge.
     * Internal weak pull-ups on the two buttons, so they work with or without the 10k resistors. */
    WPUB = 0b00110000;          /* RB4, RB5 */
    OPTION_REG = 0b01000001;    /* nRBPU=0, INTEDG=1, T0CS=0, PSA=0, PS=001 */
    TMR0 = TMR0_RELOAD;

    /* ADC: channel AN0, Fosc/8 (TAD = 2 us), right justified, Vref = VDD/VSS */
    ADCON1 = 0b10000000;
    ADCON0 = 0b01000001;

    /* PWM on CCP1: Timer2 prescaler 1:16, duty 0 = silent */
    PR2 = TONE_STOP;
    CCPR1L = 0;
    CCP1CON = 0b00001100;
    T2CON = 0b00000111;

    lcd_init();

    T0IE = 1;                   /* tick */
    INTF = 0; INTE = 1;         /* drop sensor: measures all the time, also in IDLE */
    GIE = 1;
}

static uint16_t read_target(void) {
    GO = 1;
    while (GO) ;                /* about 25 us */
    uint16_t adc = ((uint16_t)ADRESH << 8) | ADRESL;
    /* 0-1023 -> SET_MIN..SET_MAX in SET_STEP steps. SET_MAX is 100 drops/min because the sensor counts
     * up to 200 drops/min: a drip too fast to count gives TOO FAST or merges into STOPPED, both alarms. */
    return SET_MIN + SET_STEP * (uint16_t)(((uint32_t)adc * ((SET_MAX - SET_MIN) / SET_STEP + 1)) >> 10);
}

static void start_stop(void) {          /* the sensor measures all the time; START only arms the alarms */
    if (state == ST_IDLE) {
        do vol_base = drops; while (vol_base != drops);   /* mL count starts at START */
        mute = 0;
        setup = 1; start_ms = now();    /* no alarms for SETUP_MS */
        state = ST_SYNC;
    } else {
        state = ST_IDLE;
        setup = 0;
    }
}

/* called every 10 ms: a press = high followed by two low samples (20 ms stable) */
static void buttons(void) {
    static uint8_t h_mute = 0xFF, h_start = 0xFF;
    h_mute  = (uint8_t)(h_mute  << 1) | BTN_MUTE;
    h_start = (uint8_t)(h_start << 1) | BTN_START;
    if ((h_mute  & 0x07) == 0x04) mute = 1;
    if ((h_start & 0x07) == 0x04) start_stop();
}

static uint16_t median_gap(void) {      /* insertion-sort a copy of gaps[], take the middle */
    uint16_t s[RATE_DROPS], x;
    uint8_t i, j;
    for (i = 0; i < n_gaps; i++) {
        x = gaps[i];
        for (j = i; j && s[j - 1] > x; j--) s[j] = s[j - 1];
        s[j] = x;
    }
    return s[n_gaps / 2];
}

static void update_rate(void) {
    uint8_t nd, s;
    uint16_t d, iv, since, t;
    do {                                /* consistent snapshot without disabling interrupts */
        t = ms; d = drops; iv = interval_ms;
        since = t - last_drop_ms;
    } while (t != ms || d != drops);
    nd = (d != seen_drops);
    seen_drops = d;

    if (nd) {
        if (synced) {
            for (uint8_t i = RATE_DROPS - 1; i; i--) gaps[i] = gaps[i - 1];
            gaps[0] = iv;               /* iv >= DROP_QUIET_MS, never 0 */
            if (n_gaps < RATE_DROPS) n_gaps++;
            if (n_gaps >= 4) {          /* stay in SYNC until the median can reject a bad drop */
                uint16_t m = median_gap();
                rate = (uint16_t)((3600000UL / DROP_FACTOR + m / 2) / m);   /* mL/h, rounded */
                /* 3/8 of the gap, not more: if the drip doubles, its new gaps (1/2) must still be counted */
                lock32 = (uint8_t)(((uint32_t)m * 3) >> 8);
            }
        } else {
            synced = 1;                 /* first drop only starts the stopwatch */
            n_gaps = 0; lock32 = 0;
        }
    }

    if (since > STOP_TIMEOUT_MS) { synced = 0; rate = 0; }  /* no drip: forget the rate */

    if (state == ST_IDLE || setup) return;  /* no alarms before START or during the setup time */
    if (state == ST_STOP && !nd) return;    /* latched until the next drop */

    if (since > STOP_TIMEOUT_MS)                             s = ST_STOP;
    else if (rate == 0)                                      s = ST_SYNC;
    else if ((uint32_t)rate * 100 > (uint32_t)target * (100 + BAND_PERCENT)) s = ST_FAST;
    else if ((uint32_t)rate * 100 < (uint32_t)target * (100 - BAND_PERCENT)) s = ST_SLOW;
    else                                                     s = ST_OK;

    if (s != state) {
        state = s;
        mute = 0;                       /* a new condition re-arms the buzzer */
    }
}

static void outputs(uint16_t t) {
    uint8_t pr = TONE_STOP, on = 0;
    LED_GREEN  = (state == ST_OK || state == ST_SYNC);
    LED_YELLOW = (state == ST_FAST || state == ST_SLOW);
    LED_RED    = (state == ST_STOP);

    if (!mute && !setup) {              /* quiet during the setup time after START */
        if (state == ST_FAST)      { pr = TONE_FAST; on = (t & 0x80)  != 0; }  /* quick high beeps */
        else if (state == ST_SLOW) { pr = TONE_SLOW; on = (t & 0x200) != 0; }  /* slow low beeps */
        else if (state == ST_STOP) { pr = TONE_STOP; on = 1; }                 /* continuous */
    }
    if (PR2 != pr) PR2 = pr;
    CCPR1L = on ? (pr + 1) / 2 : 0;     /* 50 % duty or silent */
}

/* Line 1: "Rate 126 Set 125" (both mL/h)   Line 2: "TOO FAST   12 mL" */
static void lcd_format(void) {
    static const char *const text[] = { "IDLE Press START", "CHECKING ", "OK       ",
                                        "TOO FAST ", "TOO SLOW ", "STOPPED! " };
    uint16_t d;
    do d = drops; while (d != drops);
    lcd_text(0, "Rate     Set    ");
    if (rate) lcd_num(5, rate > 999 ? 999 : rate, 3);
    else      lcd_text(5, "---");       /* not measured yet */
    lcd_num(13, target, 3);
    lcd_text(16, text[state]);
    if (setup) {                        /* countdown of the no-alarm time after START */
        lcd_text(16, "CHECKING     s  ");
        lcd_num(26, (uint16_t)(SETUP_MS - (uint16_t)(now() - start_ms) + 999) / 1000, 2);
    } else if (state != ST_IDLE) {
        lcd_num(25, (d - vol_base) / DROP_FACTOR, 4);
        lcd_text(29, " mL");
    }
}

void main(void) {
    uint16_t t, t_btn = 0, t_adc = 0, t_lcd = 0, t_fmt = 0;

    init();
    lcd_format();

    for (;;) {
        t = now();
        if (setup && (uint16_t)(t - start_ms) >= SETUP_MS) setup = 0;
        if ((uint16_t)(t - t_btn) >= 10)  { t_btn = t; buttons(); }
        if ((uint16_t)(t - t_adc) >= 100) { t_adc = t; target = read_target(); }
        update_rate();
        outputs(t);
        if ((uint16_t)(t - t_fmt) >= 250) { t_fmt = t; lcd_format(); }
        if (t != t_lcd) { t_lcd = t; lcd_task(); }
    }
}
