# IV Drip Rate Monitor (PIC16F887)

Measures the flow of a gravity IV drip in mL/h with an infrared drop sensor, compares it with the prescribed rate and alarms when it is too fast, too slow or stopped. Reports to a PC over UART at 9600 baud.

ELE3614 Microcontroller Systems project.

## Contents
- `firmware/main_with_usart.c`: final firmware (XC8, 4 MHz internal clock)
- `firmware/iv_drip_no_usart/`: earlier build used for the hardware tests
- `tests/hardware/`: sensor and drop-count test programs
- `tests/simulation/`: SimulIDE circuits, recorded serial logs and the accuracy sweep
- `tests/models/`: Python models of the rate logic, Timer0 tick and ISR timing

## Build
MPLAB X with XC8, target PIC16F887, programmed with a PICkit 4.
