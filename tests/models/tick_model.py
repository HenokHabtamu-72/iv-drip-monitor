"""Real Timer0 tick of main_with_usart.c (PIC16F887 @ 4 MHz, PS 1:4, TMR0 += 6) and its effect on the rate.

Datasheet DS41291F: Sec. 5.1.1 (p.73) TMR0 write inhibits the increment for 2 Tcy;
Sec. 5.1.3 (p.74) any TMR0 write clears the prescaler; Fig. 14-8 note 2 (p.222) synchronous
interrupt latency = 3 Tcy. isr_cycles.py: 'addwf TMR0,f' (0x053A) completes 20 Tcy after the vector.
The datasheet does not say whether the 2-Tcy inhibit comes after the cleared prescaler's first
count (A) or overlaps it (B), so both are computed.
"""
LAT, VEC_TO_WRITE, PRESCALE = 3, 20, 4


def tick_period(reload, d=LAT + VEC_TO_WRITE, model='A'):
    """Tcy from one overflow to the next. TMR0 is read in the write's own cycle (after d-1 Tcy):
    whole counts are kept by '+=', the prescaler remainder is lost, then (256 - new) counts."""
    new = (d - 1) // PRESCALE + reload
    return d + (2 if model == 'A' else 0) + PRESCALE * (256 - new)


def shown_rate(true_ml_h, tick_us, df=20, phase=0.0):
    """Integer rate the firmware shows for a steady drip: (3600000/DF + m/2)/m, m = gap in ticks."""
    m = int(3600000 / df / true_ml_h * 1000 / tick_us + phase)
    return (3600000 // df + m // 2) // m


if __name__ == '__main__':
    assert PRESCALE * (256 - 6) == 1000                                  # ideal tick
    a6, b6, a7, b7 = tick_period(6), tick_period(6, model='B'), tick_period(7), tick_period(7, model='B')
    assert (a6, b6, a7, b7) == (1005, 1003, 1001, 999), (a6, b6, a7, b7)
    d = LAT + VEC_TO_WRITE
    print(f"write {d} Tcy after overflow: TMR0 read = {(d-1)//4}, written = {(d-1)//4 + 6}, prescaler residue lost = {d - 4*((d-1)//4)} Tcy")
    print(f"TMR0_RELOAD=6: tick {b6}-{a6} us -> {100*(b6-1000)/1000:+.1f} .. {100*(a6-1000)/1000:+.1f} %")
    print(f"TMR0_RELOAD=7: tick {b7}-{a7} us -> {100*(b7-1000)/1000:+.1f} .. {100*(a7-1000)/1000:+.1f} %")
    for r in (20, 60, 120, 200, 300):
        print(f"true {r:3d} mL/h -> ideal {sorted({shown_rate(r, 1000, phase=p) for p in (0, .999)})}"
              f"  1003us {sorted({shown_rate(r, b6, phase=p) for p in (0, .999)})}"
              f"  1005us {sorted({shown_rate(r, a6, phase=p) for p in (0, .999)})}")
