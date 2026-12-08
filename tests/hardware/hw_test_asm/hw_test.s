; =====================================================================
;  IV DRIP MONITOR - HARDWARE TEST PROGRAM (assembly, pic-as)
;  PIC16F887, 4 MHz internal oscillator
;
;  Checks everything already wired WITHOUT the drop sensor (HW-201) and
;  WITHOUT the USB-serial adapter: LCD, the three LEDs, the buzzer and its
;  BC108 driver, the START/STOP and MUTE buttons, and the target pot (ADC).
;  Pin 33 (sensor) and pins 25/26 (serial) are not used by this program.
;
;  WHAT YOU SHOULD SEE
;   1. Power-up self-test (about 3.5 s). Line 1 shows "IV DRIP HW TEST";
;      line 2 names each step while it happens:
;        green LED, yellow LED, red LED (0.6 s each),
;        then the buzzer at 2000 Hz, 1000 Hz and 500 Hz (0.5 s each).
;   2. Test screen, refreshed every 100 ms:
;        POT 0279  T=040   raw ADC reading 0000-1023, and the target rate
;                          it gives (010-120 drops/min). Turn the pot.
;        START 00 MUTE 00  how many times each button has been pressed.
;      START : count + 1, LEDs step green > yellow > red > all three,
;              short 1000 Hz beep.
;      MUTE  : count + 1, plays the next alarm tone (2000/1000/500 Hz).
;      One press must add exactly 1.
;
;  IF SOMETHING IS WRONG
;   Screen blank or one row of boxes : turn the LCD contrast pot (V0), then
;                                      check RS, E and D4-D7 wiring.
;   A count never changes            : the button uses two legs that are
;                                      always joined; use diagonal legs.
;                                      Check the 10k pull-up to 5 V.
;   A count jumps by more than 1     : loose wire at the button.
;   A count goes up by itself        : the 10k pull-up is missing (this
;                                      program, like the final one, does
;                                      not use the PIC internal pull-ups).
;   LED or buzzer silent             : LED backwards, or the BC108 base
;                                      resistor / buzzer wiring.
;   POT stuck at 0000 or 1023        : wiper not on RA0 (pin 2), or one
;                                      end of the pot not on 5 V / GND.
;
;  PINS (same as the final firmware)
;   RA0/AN0  pot wiper            RB4 MUTE, RB5 START (active low, 10k pull-ups)
;   RC2/CCP1 buzzer (via BC108)   RE0/RE1/RE2 green/yellow/red LED
;   RD2 LCD RS, RD3 LCD E, RD4-RD7 LCD D4-D7, LCD R/W to GND
;
;  TIMING
;   Timer0 interrupts every 1 ms. Every 10th interrupt sets FLAGS,0;
;   the main loop waits for that flag and then debounces the buttons,
;   times the beeps and, every 10th time (100 ms), redraws the screen.
; =====================================================================

#include <xc.inc>

; CONFIG1
  CONFIG  FOSC = INTRC_NOCLKOUT ; internal oscillator, RA6/RA7 as I/O
  CONFIG  WDTE = OFF            ; watchdog off
  CONFIG  PWRTE = OFF           ; power-up timer off
  CONFIG  MCLRE = OFF           ; RE3/MCLR is a digital input
  CONFIG  CP = OFF              ; code protection off
  CONFIG  CPD = OFF             ; data protection off
  CONFIG  BOREN = OFF           ; brown-out reset off
  CONFIG  IESO = OFF            ; internal/external switchover off
  CONFIG  FCMEN = OFF           ; fail-safe clock monitor off
  CONFIG  LVP = OFF             ; RB3 is I/O, high-voltage programming
; CONFIG2
  CONFIG  BOR4V = BOR40V        ; brown-out reset at 4.0 V
  CONFIG  WRT = OFF             ; flash write protection off

; ---------------- pins ----------------
#define LCD_RS     PORTD,2
#define LCD_E      PORTD,3
#define BTN_MUTE   PORTB,4
#define BTN_START  PORTB,5

; ---------------- RAM ----------------
; Common RAM 0x70-0x7F can be reached from every bank, so the interrupt
; routine keeps everything it touches there.
W_TEMP      EQU 0x70            ; ISR: saved W
STATUS_TEMP EQU 0x71            ; ISR: saved STATUS
PCLATH_TEMP EQU 0x72            ; ISR: saved PCLATH
FLAGS       EQU 0x73            ; bit 0 = "10 ms passed" (set by ISR)
CNT10       EQU 0x74            ; ISR: counts 10 ticks of 1 ms

; Bank 0 general-purpose RAM
TMP         EQU 0x20
LCDBYTE     EQU 0x21
DCNT        EQU 0x22            ; delay counters
DCNT2       EQU 0x23
SIDX        EQU 0x24            ; index into the text table
WCOUNT      EQU 0x25
HIST_START  EQU 0x26            ; last button samples, newest in bit 0
HIST_MUTE   EQU 0x27
CNT_START   EQU 0x28            ; press counters 0-99
CNT_MUTE    EQU 0x29
LEDSTEP     EQU 0x2A            ; 0-3: green, yellow, red, all
TONESTEP    EQU 0x2B            ; 0-2: 2000, 1000, 500 Hz
BEEP_T      EQU 0x2C            ; beep time left, in 10 ms steps
CNT100      EQU 0x2D            ; counts 10 x 10 ms = 100 ms
ADC_L       EQU 0x2E            ; last pot reading (10 bits)
ADC_H       EQU 0x2F
NUM_L       EQU 0x30            ; number being turned into digits
NUM_H       EQU 0x31
K_L         EQU 0x32            ; power of ten being subtracted
K_H         EQU 0x33
T_L         EQU 0x34
DIGIT       EQU 0x35
DIG_TH      EQU 0x36            ; thousands digit
DIG_HU      EQU 0x37            ; hundreds digit
DIG_TE      EQU 0x38            ; tens digit (ones are left in NUM_L)
TARGET      EQU 0x39            ; 10-120 drops/min
MULT        EQU 0x3A            ; 8-bit multiplier
MC0         EQU 0x3B            ; 24-bit multiplicand
MC1         EQU 0x3C
MC2         EQU 0x3D
BCNT        EQU 0x3E            ; bit counter for multiply/divide
Q0          EQU 0x3F            ; 24-bit product / dividend / quotient
Q1          EQU 0x40
Q2          EQU 0x41
DV0         EQU 0x42            ; 16-bit divisor
DV1         EQU 0x43
RM0         EQU 0x44            ; 17-bit remainder
RM1         EQU 0x45
RM2         EQU 0x46
TT0         EQU 0x47            ; trial subtraction
TT1         EQU 0x48

; ---------------- text table indexes (generated) ----------------
S_TITLE    EQU   0          ; "IV DRIP HW TEST "
S_GREEN    EQU  17          ; "LED: GREEN      "
S_YELLOW   EQU  34          ; "LED: YELLOW     "
S_RED      EQU  51          ; "LED: RED        "
S_TONE2K   EQU  68          ; "BUZZER 2000 Hz  "
S_TONE1K   EQU  85          ; "BUZZER 1000 Hz  "
S_TONE500  EQU 102          ; "BUZZER  500 Hz  "
S_POT      EQU 119          ; "POT "
S_T        EQU 124          ; "  T="
S_START    EQU 129          ; "START "
S_MUTE     EQU 136          ; " MUTE "

PSECT code_abs,CLASS=CODE,DELTA=2,ABS   ; required by the pic-as assembler

    ORG     0x000               ; reset vector
RESET_VEC:
    GOTO    MAIN

; =====================================================================
;  INTERRUPT: Timer0 overflow every 1 ms
; =====================================================================
    ORG     0x004               ; interrupt vector
ISR:
    MOVWF   W_TEMP              ; save W, STATUS and PCLATH
    SWAPF   STATUS,W            ; (SWAPF does not change the flags)
    CLRF    STATUS              ; bank 0
    MOVWF   STATUS_TEMP
    MOVF    PCLATH,W
    MOVWF   PCLATH_TEMP
    CLRF    PCLATH
    BTFSS   T0IF                ; Timer0 overflow?
    GOTO    ISR_EXIT
    BCF     T0IF                ; clear the flag
    MOVLW   6                   ; reload: 256 - 250 = 6, 250 x 4 us = 1 ms
    ADDWF   TMR0,F              ; (adding keeps the time already counted)
    DECFSZ  CNT10,F             ; every 10th tick ...
    GOTO    ISR_EXIT
    MOVLW   10
    MOVWF   CNT10
    BSF     FLAGS,0             ; ... tell the main loop 10 ms have passed
ISR_EXIT:
    MOVF    PCLATH_TEMP,W       ; restore PCLATH, STATUS and W
    MOVWF   PCLATH
    SWAPF   STATUS_TEMP,W
    MOVWF   STATUS
    SWAPF   W_TEMP,F
    SWAPF   W_TEMP,W
    RETFIE

; =====================================================================
;  LOOK-UP TABLES. They must stay below address 0x100 because PCLATH is 0
;  when "ADDWF PCL,F" jumps into them.
; =====================================================================
STRTAB:                         ; W = index -> character (0 = end of text)
    ADDWF   PCL,F
    RETLW   0x49            ; 'I'
    RETLW   0x56            ; 'V'
    RETLW   0x20            ; ' '
    RETLW   0x44            ; 'D'
    RETLW   0x52            ; 'R'
    RETLW   0x49            ; 'I'
    RETLW   0x50            ; 'P'
    RETLW   0x20            ; ' '
    RETLW   0x48            ; 'H'
    RETLW   0x57            ; 'W'
    RETLW   0x20            ; ' '
    RETLW   0x54            ; 'T'
    RETLW   0x45            ; 'E'
    RETLW   0x53            ; 'S'
    RETLW   0x54            ; 'T'
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x4C            ; 'L'
    RETLW   0x45            ; 'E'
    RETLW   0x44            ; 'D'
    RETLW   0x3A            ; ':'
    RETLW   0x20            ; ' '
    RETLW   0x47            ; 'G'
    RETLW   0x52            ; 'R'
    RETLW   0x45            ; 'E'
    RETLW   0x45            ; 'E'
    RETLW   0x4E            ; 'N'
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x4C            ; 'L'
    RETLW   0x45            ; 'E'
    RETLW   0x44            ; 'D'
    RETLW   0x3A            ; ':'
    RETLW   0x20            ; ' '
    RETLW   0x59            ; 'Y'
    RETLW   0x45            ; 'E'
    RETLW   0x4C            ; 'L'
    RETLW   0x4C            ; 'L'
    RETLW   0x4F            ; 'O'
    RETLW   0x57            ; 'W'
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x4C            ; 'L'
    RETLW   0x45            ; 'E'
    RETLW   0x44            ; 'D'
    RETLW   0x3A            ; ':'
    RETLW   0x20            ; ' '
    RETLW   0x52            ; 'R'
    RETLW   0x45            ; 'E'
    RETLW   0x44            ; 'D'
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x42            ; 'B'
    RETLW   0x55            ; 'U'
    RETLW   0x5A            ; 'Z'
    RETLW   0x5A            ; 'Z'
    RETLW   0x45            ; 'E'
    RETLW   0x52            ; 'R'
    RETLW   0x20            ; ' '
    RETLW   0x32            ; '2'
    RETLW   0x30            ; '0'
    RETLW   0x30            ; '0'
    RETLW   0x30            ; '0'
    RETLW   0x20            ; ' '
    RETLW   0x48            ; 'H'
    RETLW   0x7A            ; 'z'
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x42            ; 'B'
    RETLW   0x55            ; 'U'
    RETLW   0x5A            ; 'Z'
    RETLW   0x5A            ; 'Z'
    RETLW   0x45            ; 'E'
    RETLW   0x52            ; 'R'
    RETLW   0x20            ; ' '
    RETLW   0x31            ; '1'
    RETLW   0x30            ; '0'
    RETLW   0x30            ; '0'
    RETLW   0x30            ; '0'
    RETLW   0x20            ; ' '
    RETLW   0x48            ; 'H'
    RETLW   0x7A            ; 'z'
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x42            ; 'B'
    RETLW   0x55            ; 'U'
    RETLW   0x5A            ; 'Z'
    RETLW   0x5A            ; 'Z'
    RETLW   0x45            ; 'E'
    RETLW   0x52            ; 'R'
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x35            ; '5'
    RETLW   0x30            ; '0'
    RETLW   0x30            ; '0'
    RETLW   0x20            ; ' '
    RETLW   0x48            ; 'H'
    RETLW   0x7A            ; 'z'
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x50            ; 'P'
    RETLW   0x4F            ; 'O'
    RETLW   0x54            ; 'T'
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x20            ; ' '
    RETLW   0x20            ; ' '
    RETLW   0x54            ; 'T'
    RETLW   0x3D            ; '='
    RETLW   0x00            ; end of text
    RETLW   0x53            ; 'S'
    RETLW   0x54            ; 'T'
    RETLW   0x41            ; 'A'
    RETLW   0x52            ; 'R'
    RETLW   0x54            ; 'T'
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text
    RETLW   0x20            ; ' '
    RETLW   0x4D            ; 'M'
    RETLW   0x55            ; 'U'
    RETLW   0x54            ; 'T'
    RETLW   0x45            ; 'E'
    RETLW   0x20            ; ' '
    RETLW   0x00            ; end of text

LEDTAB:                         ; W = 0-3 -> PORTE pattern
    ADDWF   PCL,F
    RETLW   00000001B           ; green  (RE0)
    RETLW   00000010B           ; yellow (RE1)
    RETLW   00000100B           ; red    (RE2)
    RETLW   00000111B           ; all three

TONE_PR2:                       ; W = 0-2 -> Timer2 period: f = 62500 / (PR2 + 1)
    ADDWF   PCL,F
    RETLW   30                  ; 2016 Hz
    RETLW   61                  ; 1008 Hz
    RETLW   124                 ; 500 Hz
TABLES_END:                     ; must be below 0x100 (checked after building)

; =====================================================================
;  MAIN PROGRAM
; =====================================================================
MAIN:
    CALL    SETUP               ; ports, ADC, PWM, Timer0 interrupt
    CALL    LCD_INIT
    CALL    SELF_TEST           ; LEDs and buzzer one by one
    MOVLW   0xFF                ; buttons start as "released" (high)
    MOVWF   HIST_START
    MOVWF   HIST_MUTE
    CLRF    CNT_START
    CLRF    CNT_MUTE
    MOVLW   3                   ; first START press shows green
    MOVWF   LEDSTEP
    MOVLW   2                   ; first MUTE press plays 2000 Hz
    MOVWF   TONESTEP
    CLRF    BEEP_T
    CLRF    PORTE               ; LEDs off
    MOVLW   1                   ; draw the screen on the first tick
    MOVWF   CNT100

LOOP:
    BTFSS   FLAGS,0             ; wait for the 10 ms flag from the ISR
    GOTO    LOOP
    BCF     FLAGS,0
    CALL    BUTTONS             ; debounce START and MUTE, act on presses
    CALL    BEEP_TICK           ; switch the buzzer off when a beep ends
    DECFSZ  CNT100,F            ; every 10th time (100 ms) ...
    GOTO    LOOP
    MOVLW   10
    MOVWF   CNT100
    CALL    READ_POT            ; ... read the pot and redraw the screen
    CALL    SHOW_SCREEN
    GOTO    LOOP

; =====================================================================
;  SETUP
; =====================================================================
SETUP:
    BANKSEL PORTD               ; bank 0: outputs low before they are enabled
    CLRF    PORTD
    CLRF    PORTE
    CLRF    PORTC
    BANKSEL OSCCON              ; bank 1
    MOVLW   01100000B           ; IRCF = 110: 4 MHz internal oscillator
    MOVWF   BANKMASK(OSCCON)
    MOVLW   00000001B           ; RA0 input (pot)
    MOVWF   BANKMASK(TRISA)
    MOVLW   00110001B           ; RB0 (sensor, unused here), RB4, RB5 inputs
    MOVWF   BANKMASK(TRISB)
    MOVLW   10000000B           ; RC2 PWM output, RC6 output, RC7 input
    MOVWF   BANKMASK(TRISC)
    MOVLW   00000011B           ; RD2-RD7 LCD outputs
    MOVWF   BANKMASK(TRISD)
    MOVLW   00001000B           ; RE0-RE2 LED outputs, RE3 input
    MOVWF   BANKMASK(TRISE)
    MOVLW   11000001B           ; PORTB pull-ups off, INT rising edge,
    MOVWF   BANKMASK(OPTION_REG) ; Timer0 from Fosc/4, prescaler 1:4
    MOVLW   10000000B           ; ADC result right justified, Vref = VDD/VSS
    MOVWF   BANKMASK(ADCON1)
    MOVLW   124                 ; Timer2 period (500 Hz) until a tone is chosen
    MOVWF   BANKMASK(PR2)
    BANKSEL ANSEL               ; bank 3
    MOVLW   00000001B           ; only AN0 analogue; RE0-RE2 must be digital
    MOVWF   BANKMASK(ANSEL)
    CLRF    BANKMASK(ANSELH)    ; PORTB all digital
    BANKSEL ADCON0              ; bank 0
    MOVLW   01000001B           ; ADC clock Fosc/8, channel AN0, ADC on
    MOVWF   ADCON0
    CLRF    CCPR1L              ; PWM duty 0 = buzzer silent
    MOVLW   00001100B           ; CCP1 in PWM mode
    MOVWF   CCP1CON
    MOVLW   00000111B           ; Timer2 on, prescaler 1:16
    MOVWF   T2CON
    MOVLW   6                   ; first Timer0 period
    MOVWF   TMR0
    MOVLW   10
    MOVWF   CNT10
    CLRF    FLAGS
    BSF     T0IE                ; Timer0 interrupt on
    BSF     GIE                 ; interrupts on
    RETURN

; =====================================================================
;  POWER-UP SELF-TEST
; =====================================================================
SELF_TEST:
    MOVLW   S_TITLE
    CALL    LCD_LINE1
    MOVLW   S_GREEN
    CALL    LCD_LINE2
    MOVLW   00000001B           ; green LED
    MOVWF   PORTE
    MOVLW   60                  ; 0.6 s
    CALL    WAIT_10MS
    MOVLW   S_YELLOW
    CALL    LCD_LINE2
    MOVLW   00000010B           ; yellow LED
    MOVWF   PORTE
    MOVLW   60
    CALL    WAIT_10MS
    MOVLW   S_RED
    CALL    LCD_LINE2
    MOVLW   00000100B           ; red LED
    MOVWF   PORTE
    MOVLW   60
    CALL    WAIT_10MS
    CLRF    PORTE
    MOVLW   S_TONE2K
    CALL    LCD_LINE2
    MOVLW   0                   ; 2000 Hz
    CALL    START_TONE
    MOVLW   50                  ; 0.5 s
    CALL    WAIT_10MS
    MOVLW   S_TONE1K
    CALL    LCD_LINE2
    MOVLW   1                   ; 1000 Hz
    CALL    START_TONE
    MOVLW   50
    CALL    WAIT_10MS
    MOVLW   S_TONE500
    CALL    LCD_LINE2
    MOVLW   2                   ; 500 Hz
    CALL    START_TONE
    MOVLW   50
    CALL    WAIT_10MS
    CLRF    CCPR1L              ; buzzer off
    GOTO    LCD_CLEAR

WAIT_10MS:                      ; W = number of 10 ms periods to wait
    MOVWF   WCOUNT
    BCF     FLAGS,0
W10_LOOP:
    BTFSS   FLAGS,0
    GOTO    W10_LOOP
    BCF     FLAGS,0
    DECFSZ  WCOUNT,F
    GOTO    W10_LOOP
    RETURN

; =====================================================================
;  BUTTONS (called every 10 ms)
;  The level of each button pin is shifted into a history byte. A press is
;  "up, up, down, down" in the last four samples (bits 3-0 = 1100): the
;  button must be released for 20 ms and then held for 20 ms, so contact
;  bounce is ignored and a long hold still counts only once.
; =====================================================================
BUTTONS:
    BCF     CARRY               ; START pin level -> CARRY
    BTFSC   BTN_START
    BSF     CARRY
    RLF     HIST_START,F        ; shift it into the history
    MOVF    HIST_START,W
    ANDLW   00001111B
    XORLW   00001100B
    BTFSC   ZERO
    CALL    ON_START
    BCF     CARRY               ; same for MUTE
    BTFSC   BTN_MUTE
    BSF     CARRY
    RLF     HIST_MUTE,F
    MOVF    HIST_MUTE,W
    ANDLW   00001111B
    XORLW   00001100B
    BTFSC   ZERO
    CALL    ON_MUTE
    RETURN

ON_START:
    INCF    CNT_START,F         ; count 0-99
    MOVLW   100
    XORWF   CNT_START,W
    BTFSC   ZERO
    CLRF    CNT_START
    INCF    LEDSTEP,F           ; next LED pattern 0-3
    MOVLW   4
    XORWF   LEDSTEP,W
    BTFSC   ZERO
    CLRF    LEDSTEP
    MOVF    LEDSTEP,W
    CALL    LEDTAB
    MOVWF   PORTE
    MOVLW   1                   ; short 1000 Hz beep
    CALL    START_TONE
    MOVLW   10                  ; 10 x 10 ms = 100 ms
    MOVWF   BEEP_T
    RETURN

ON_MUTE:
    INCF    CNT_MUTE,F          ; count 0-99
    MOVLW   100
    XORWF   CNT_MUTE,W
    BTFSC   ZERO
    CLRF    CNT_MUTE
    INCF    TONESTEP,F          ; next alarm tone 0-2
    MOVLW   3
    XORWF   TONESTEP,W
    BTFSC   ZERO
    CLRF    TONESTEP
    MOVF    TONESTEP,W
    CALL    START_TONE
    MOVLW   30                  ; 300 ms
    MOVWF   BEEP_T
    RETURN

; =====================================================================
;  BUZZER (PWM on CCP1)
; =====================================================================
START_TONE:                     ; W = 0 (2000 Hz), 1 (1000 Hz) or 2 (500 Hz)
    CALL    TONE_PR2            ; W = Timer2 period
    MOVWF   TMP
    BANKSEL PR2                 ; bank 1
    MOVWF   BANKMASK(PR2)
    BANKSEL CCPR1L              ; bank 0
    INCF    TMP,F               ; duty = (PR2 + 1) / 2, about 50 %
    BCF     CARRY
    RRF     TMP,W
    MOVWF   CCPR1L
    RETURN

BEEP_TICK:                      ; called every 10 ms
    MOVF    BEEP_T,F
    BTFSC   ZERO
    RETURN                      ; no beep running
    DECFSZ  BEEP_T,F
    RETURN
    CLRF    CCPR1L              ; time is up: silence
    RETURN

; =====================================================================
;  POT: ADC reading and target rate
; =====================================================================
READ_POT:
    BSF     GO                  ; start a conversion on AN0
RP_WAIT:
    BTFSC   GO                  ; GO clears itself when done (about 25 us)
    GOTO    RP_WAIT
    MOVF    ADRESH,W            ; bank 0
    MOVWF   ADC_H
    BANKSEL ADRESL              ; bank 1
    MOVF    BANKMASK(ADRESL),W
    BANKSEL ADRESH              ; back to bank 0
    MOVWF   ADC_L
    MOVLW   110                 ; TARGET = 10 + ADC * 110 / 1023
    MOVWF   MULT
    CALL    MUL16X8             ; Q = ADC * 110 (up to 112530, 17 bits)
    MOVLW   0x03                ; divisor 1023 = 0x03FF
    MOVWF   DV1
    MOVLW   0xFF
    MOVWF   DV0
    CALL    DIV24X16            ; Q = Q / 1023 (0-110)
    MOVF    Q0,W
    ADDLW   10
    MOVWF   TARGET
    RETURN

; =====================================================================
;  SCREEN
;   line 1: "POT 0279  T=040 "    line 2: "START 00 MUTE 00"
; =====================================================================
SHOW_SCREEN:
    MOVLW   0x80                ; cursor to line 1
    CALL    LCD_CMD
    MOVLW   S_POT
    CALL    LCD_STR
    MOVF    ADC_H,W             ; 4-digit ADC reading
    MOVWF   NUM_H
    MOVF    ADC_L,W
    MOVWF   NUM_L
    CALL    DEC16
    MOVF    DIG_TH,W
    CALL    PUT_DIGIT
    MOVF    DIG_HU,W
    CALL    PUT_DIGIT
    MOVF    DIG_TE,W
    CALL    PUT_DIGIT
    MOVF    NUM_L,W
    CALL    PUT_DIGIT
    MOVLW   S_T
    CALL    LCD_STR
    CLRF    NUM_H               ; 3-digit target
    MOVF    TARGET,W
    MOVWF   NUM_L
    CALL    DEC16
    MOVF    DIG_HU,W
    CALL    PUT_DIGIT
    MOVF    DIG_TE,W
    CALL    PUT_DIGIT
    MOVF    NUM_L,W
    CALL    PUT_DIGIT
    MOVLW   ' '
    CALL    LCD_CHAR
    MOVLW   0xC0                ; cursor to line 2
    CALL    LCD_CMD
    MOVLW   S_START
    CALL    LCD_STR
    MOVF    CNT_START,W
    CALL    PUT_2DIGITS
    MOVLW   S_MUTE
    CALL    LCD_STR
    MOVF    CNT_MUTE,W
    GOTO    PUT_2DIGITS

PUT_2DIGITS:                    ; W = 0-99 -> two digits on the LCD
    MOVWF   NUM_L
    CLRF    NUM_H
    CALL    DEC16
    MOVF    DIG_TE,W
    CALL    PUT_DIGIT
    MOVF    NUM_L,W
    GOTO    PUT_DIGIT

PUT_DIGIT:                      ; W = 0-9 -> '0'-'9' on the LCD
    ADDLW   '0'
    GOTO    LCD_CHAR

; =====================================================================
;  ARITHMETIC
; =====================================================================
; NUM_H:NUM_L (below 10000) -> DIG_TH, DIG_HU, DIG_TE; ones are left in NUM_L
DEC16:
    MOVLW   0x03                ; 1000 = 0x03E8
    MOVWF   K_H
    MOVLW   0xE8
    MOVWF   K_L
    CALL    DIGIT_SUB
    MOVF    DIGIT,W
    MOVWF   DIG_TH
    CLRF    K_H                 ; 100
    MOVLW   100
    MOVWF   K_L
    CALL    DIGIT_SUB
    MOVF    DIGIT,W
    MOVWF   DIG_HU
    MOVLW   10                  ; 10
    MOVWF   K_L
    CALL    DIGIT_SUB
    MOVF    DIGIT,W
    MOVWF   DIG_TE
    RETURN

; DIGIT = how many times K_H:K_L fits into NUM_H:NUM_L; that many K are subtracted
DIGIT_SUB:
    CLRF    DIGIT
DS_LOOP:
    MOVF    K_L,W
    SUBWF   NUM_L,W             ; W = NUM_L - K_L (CARRY = 0 means borrow)
    MOVWF   T_L
    MOVF    K_H,W
    BTFSS   CARRY
    INCF    K_H,W               ; borrow: take one more from the high byte
    SUBWF   NUM_H,W             ; W = NUM_H - K_H - borrow
    BTFSS   CARRY
    RETURN                      ; would go negative: finished
    MOVWF   NUM_H
    MOVF    T_L,W
    MOVWF   NUM_L
    INCF    DIGIT,F
    GOTO    DS_LOOP

; Q2:Q1:Q0 = (ADC_H:ADC_L) x MULT, by shift-and-add (MULT is destroyed)
MUL16X8:
    CLRF    Q0
    CLRF    Q1
    CLRF    Q2
    MOVF    ADC_L,W
    MOVWF   MC0
    MOVF    ADC_H,W
    MOVWF   MC1
    CLRF    MC2
    MOVLW   8
    MOVWF   BCNT
MUL_LOOP:
    BCF     CARRY
    RRF     MULT,F              ; next multiplier bit -> CARRY
    BTFSS   CARRY
    GOTO    MUL_SHIFT
    MOVF    MC0,W               ; Q = Q + MC (24-bit add)
    ADDWF   Q0,F
    MOVF    MC1,W
    BTFSC   CARRY
    INCFSZ  MC1,W
    ADDWF   Q1,F
    MOVF    MC2,W
    BTFSC   CARRY
    INCFSZ  MC2,W
    ADDWF   Q2,F
MUL_SHIFT:
    BCF     CARRY               ; MC = MC x 2
    RLF     MC0,F
    RLF     MC1,F
    RLF     MC2,F
    DECFSZ  BCNT,F
    GOTO    MUL_LOOP
    RETURN

; Q2:Q1:Q0 / DV1:DV0 -> quotient in Q2:Q1:Q0, remainder in RM1:RM0
; (restoring division, one quotient bit per pass)
DIV24X16:
    CLRF    RM0
    CLRF    RM1
    CLRF    RM2
    MOVLW   24
    MOVWF   BCNT
DIV_LOOP:
    BCF     CARRY               ; shift the next dividend bit into RM
    RLF     Q0,F
    RLF     Q1,F
    RLF     Q2,F
    RLF     RM0,F
    RLF     RM1,F
    RLF     RM2,F
    MOVF    DV0,W               ; TT = RM - DV
    SUBWF   RM0,W
    MOVWF   TT0
    MOVF    DV1,W
    BTFSS   CARRY
    INCFSZ  DV1,W               ; borrow: subtract one more from the high byte
    GOTO    DIV_SUBHI
    MOVF    RM1,W               ; DV1 + 1 overflowed to 0: high byte unchanged,
    MOVWF   TT1                 ; and the borrow (CARRY = 0) still stands
    GOTO    DIV_CHECK
DIV_SUBHI:
    SUBWF   RM1,W
    MOVWF   TT1
DIV_CHECK:
    BTFSC   CARRY               ; no borrow: RM >= DV
    GOTO    DIV_TAKE
    MOVF    RM2,F               ; borrow, but a 17th bit in RM still means RM >= DV
    BTFSC   ZERO
    GOTO    DIV_NEXT
DIV_TAKE:
    MOVF    TT0,W               ; RM = RM - DV and set this quotient bit
    MOVWF   RM0
    MOVF    TT1,W
    MOVWF   RM1
    CLRF    RM2
    BSF     Q0,0
DIV_NEXT:
    DECFSZ  BCNT,F
    GOTO    DIV_LOOP
    RETURN

; =====================================================================
;  LCD, 4-bit mode (RS = RD2, E = RD3, D4-D7 = RD4-RD7, R/W to GND)
; =====================================================================
LCD_NIBBLE:                     ; send the upper 4 bits of W, then pulse E
    ANDLW   0xF0
    MOVWF   TMP
    MOVF    PORTD,W
    ANDLW   0x0F                ; keep RD0-RD3 (RS and E) as they are
    IORWF   TMP,W
    MOVWF   PORTD
    BSF     LCD_E               ; E pulse: 1 us high (450 ns needed)
    NOP
    BCF     LCD_E
    RETURN

LCD_CMD:                        ; W = command
    BCF     LCD_RS
    GOTO    LCD_BYTE
LCD_CHAR:                       ; W = character
    BSF     LCD_RS
LCD_BYTE:
    MOVWF   LCDBYTE
    CALL    LCD_NIBBLE          ; high half first
    SWAPF   LCDBYTE,W
    CALL    LCD_NIBBLE          ; then the low half
    GOTO    DELAY_50US          ; let the LCD finish (needs 37 us)

LCD_INIT:                       ; Hitachi start-up sequence for 4-bit mode
    MOVLW   100                 ; let the LCD power up first (it needs 40 ms)
    CALL    DELAY_MS
    BCF     LCD_RS
    MOVLW   0x30
    CALL    LCD_NIBBLE
    MOVLW   5
    CALL    DELAY_MS
    MOVLW   0x30
    CALL    LCD_NIBBLE
    MOVLW   1
    CALL    DELAY_MS
    MOVLW   0x30
    CALL    LCD_NIBBLE
    MOVLW   1
    CALL    DELAY_MS
    MOVLW   0x20                ; switch to 4-bit
    CALL    LCD_NIBBLE
    MOVLW   1
    CALL    DELAY_MS
    MOVLW   0x28                ; 4-bit, 2 lines, 5x8 dots
    CALL    LCD_CMD
    MOVLW   0x0C                ; display on, cursor off
    CALL    LCD_CMD
    MOVLW   0x06                ; entry mode: move right
    CALL    LCD_CMD
LCD_CLEAR:
    MOVLW   0x01                ; clear the display (takes 1.5 ms)
    CALL    LCD_CMD
    MOVLW   2
    GOTO    DELAY_MS

LCD_LINE1:                      ; W = text index: print it on line 1
    MOVWF   SIDX
    MOVLW   0x80
    CALL    LCD_CMD
    GOTO    LCD_PRINT
LCD_LINE2:                      ; W = text index: print it on line 2
    MOVWF   SIDX
    MOVLW   0xC0
    CALL    LCD_CMD
    GOTO    LCD_PRINT
LCD_STR:                        ; W = text index: print it at the cursor
    MOVWF   SIDX
LCD_PRINT:
    MOVF    SIDX,W
    CALL    STRTAB
    IORLW   0                   ; sets ZERO on the end marker
    BTFSC   ZERO
    RETURN
    CALL    LCD_CHAR
    INCF    SIDX,F
    GOTO    LCD_PRINT

; =====================================================================
;  DELAYS (4 MHz: one instruction = 1 us). Used only by the LCD.
; =====================================================================
DELAY_50US:
    MOVLW   16
    MOVWF   DCNT
D50_LOOP:
    DECFSZ  DCNT,F
    GOTO    D50_LOOP
    RETURN

DELAY_MS:                       ; W = number of milliseconds (1-255)
    MOVWF   DCNT2
DMS_OUTER:
    MOVLW   249                 ; 249 x 4 us + loop overhead = about 1 ms
    MOVWF   DCNT
DMS_INNER:
    NOP
    DECFSZ  DCNT,F
    GOTO    DMS_INNER
    DECFSZ  DCNT2,F
    GOTO    DMS_OUTER
    RETURN

    END     RESET_VEC           ; program starts at the reset vector
