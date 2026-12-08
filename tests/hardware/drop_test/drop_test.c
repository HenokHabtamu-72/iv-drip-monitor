/* Drop sensor test for PIC16F887: short beep + red LED flash on every drop.
 * Same counting rule as the monitor: a rising edge counts only after 300 ms with no edge,
 * so a sensor that toggles during one drop still gives one beep.
 * HW-201 OUT -> RB0 (pin 33), buzzer transistor -> RC2 (pin 17), red LED -> RE2 (pin 10). */
#include <xc.h>
#define _XTAL_FREQ 4000000
#pragma config FOSC=INTRC_NOCLKOUT, WDTE=OFF, PWRTE=ON, MCLRE=OFF, BOREN=OFF, LVP=OFF

#define QUIET_MS 300

static void tone_1ms(void)                  /* 2 cycles of ~2 kHz */
{
    for (unsigned char i = 0; i < 2; i++) {
        RC2 = 1; __delay_us(250);
        RC2 = 0; __delay_us(250);
    }
}

void main(void)
{
    OSCCON = 0b01100000;                    /* 4 MHz internal */
    ANSEL = 0; ANSELH = 0;                  /* all digital */
    TRISB0 = 1; TRISC2 = 0; TRISE2 = 0;
    RC2 = 0; RE2 = 0;

    for (unsigned char i = 0; i < 200; i++) tone_1ms();     /* power-on beep: PIC is running */

    unsigned char last = RB0, now;
    unsigned int quiet = QUIET_MS, beep_left = 0;
    for (;;) {                              /* one pass = about 1 ms */
        now = RB0;
        if (now && !last) {                 /* rising edge */
            if (quiet >= QUIET_MS) beep_left = 40;          /* new drop */
            quiet = 0;                      /* any edge restarts the quiet time */
        } else if (quiet < 60000) quiet++;
        last = now;

        if (beep_left) { beep_left--; RE2 = 1; tone_1ms(); }
        else           { RE2 = 0; __delay_ms(1); }
    }
}
