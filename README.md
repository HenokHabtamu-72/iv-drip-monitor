# IV drip rate monitor

An infrared sensor sends a pulse to a PIC16F887 as each drop falls. The firmware uses the time between pulses to estimate flow in mL/h, displays the reading on a 16×2 LCD and sends status updates over a 9600-baud serial link.

This ELE3614 Microcontroller Systems project is a classroom prototype for bench tests and simulation only.

## Run the simulation

1. Download the [SimulIDE circuit](simulide/iv_drip.sim1) and its [compiled firmware](simulide/iv_drip.hex) into the same folder.
2. Open `iv_drip.sim1` in SimulIDE. The PIC is configured to load `iv_drip.hex` automatically at 4 MHz.
3. Start the simulation and press **START** in the circuit. Watch the measured rate and target on the display.

The [recorded serial session](tests/simulation/serial_logs/func_120_serial_in.txt) shows how the state changes when the target changes. In these two lines, the measured rate stays at 120 mL/h.

```text
RATE=120mL/h SET=95mL/h VOL=0mL STATE=FAST
RATE=120mL/h SET=120mL/h VOL=0mL STATE=OK
```

## Firmware

Build [main_with_usart.c](firmware/main_with_usart.c) in MPLAB X with XC8 targeting the PIC16F887. The project uses the internal 4 MHz oscillator and a PICkit 4 for programming. The [earlier build](firmware/iv_drip_no_usart/) covers the hardware tests without serial communication.

| Function | PIC pins |
| --- | --- |
| Drop sensor and target potentiometer | RB0/INT and RA0/AN0 |
| Mute and start/stop buttons | RB4 and RB5 |
| Buzzer and status LEDs | RC2 and RE0–RE2 |
| LCD in 4-bit mode | RD2–RD7 |
| Serial transmit and receive | RC6 and RC7 |

## Test evidence

- [Simulation sweep](tests/simulation/sweep_results.jsonl) records 14 input rates from 20 to 650 mL/h. The [circuits](tests/simulation/circuits/) and [serial logs](tests/simulation/serial_logs/) are grouped by test name.
- [Hardware checks](tests/hardware/) isolate the sensor, drop counter and board connections.
- [Python models](tests/models/) exercise the rate calculation and timing. Run the two standalone checks below from the repository root with Python 3.

```sh
python tests/models/model.py
python tests/models/tick_model.py
```

The separate [interrupt cycle counter](tests/models/isr_cycles.py) needs `iv.hex` and `iv.sym` from the same XC8 build in `tests/models/`.
