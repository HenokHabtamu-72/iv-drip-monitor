"""Cycle-count the PIC16F887 ISR of main_with_usart.c by executing the real machine code.

Reads iv.hex/iv.sym (fresh xc8-cc v3.10 -O1 build of main_with_usart.c), runs from the 0x0004 vector to RETFIE
for each scenario, counts instruction cycles (1 Tcy each; GOTO/CALL/RETURN/RETLW/RETFIE
and taken skips = 2 Tcy), then brute-forces every flag/data combination for the worst case.
Usage: python isr_cycles.py   (asserts check the hand count of the Timer0-only path)
"""
import itertools, json, os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- program memory from the Intel HEX ----
def load_hex(path):
    mem = {}
    base = 0
    for line in open(path):
        line = line.strip()
        if not line.startswith(':'):
            continue
        n, addr, typ = int(line[1:3], 16), int(line[3:7], 16), int(line[7:9], 16)
        data = bytes.fromhex(line[9:9 + 2 * n])
        if typ == 4:
            base = int.from_bytes(data, 'big') << 16
        elif typ == 0:
            for i in range(0, n, 2):
                mem[(base + addr + i) // 2] = data[i] | (data[i + 1] << 8)
    return mem

PROG = load_hex(os.path.join(HERE, 'iv.hex'))

# ---- symbols (from iv_drip_usart.sym) ----
SYM = {}
for line in open(os.path.join(HERE, 'iv.sym')):
    p = line.split()
    if len(p) >= 2:
        try:
            SYM[p[0]] = int(p[1], 16)
        except ValueError:
            pass

# SFRs (PIC16F887 datasheet register file map)
INDF, TMR0, PCL, STATUS, FSR, PORTB, PCLATH, INTCON, PIR1 = 0, 1, 2, 3, 4, 6, 0x0A, 0x0B, 0x0C
RCSTA, TXREG, RCREG, PIE1 = 0x18, 0x19, 0x1A, 0x8C
C, DC, Z = 0, 1, 2


def phys(a):
    """Fold banked addresses onto one physical byte (core SFRs and 0x70-0x7F are common)."""
    lo = a & 0x7F
    if lo in (INDF, PCL, STATUS, FSR, PCLATH, INTCON):
        return lo
    if lo >= 0x70:
        return 0x70 | (lo & 0x0F)
    return a & 0x1FF


class Core:
    def __init__(self, ram):
        self.ram = ram
        self.w = 0
        self.pc = 4
        self.cycles = 0
        self.trace = []

    def addr(self, f):
        if f == INDF:
            return phys(((self.ram[STATUS] >> 7) & 1) << 8 | self.ram[FSR])
        return phys(((self.ram[STATUS] >> 5) & 3) << 7 | f)

    def rd(self, f):
        return self.ram[self.addr(f)]

    def wr(self, f, v):
        self.ram[self.addr(f)] = v & 0xFF

    def flag(self, bit, on):
        s = self.ram[STATUS]
        self.ram[STATUS] = (s | (1 << bit)) if on else (s & ~(1 << bit) & 0xFF)

    def run(self, stop_at_retfie=True, limit=5000):
        while limit:
            limit -= 1
            op = PROG[self.pc]
            pc = self.pc
            self.pc += 1
            cyc = 1
            top = op >> 12
            if top == 0b00:
                f, d, sub = op & 0x7F, (op >> 7) & 1, (op >> 8) & 0xF
                if sub == 0:
                    if op == 0x0009:          # RETFIE
                        self.cycles += 2
                        self.trace.append((pc, 2))
                        return
                    if op in (0x0008,):       # RETURN
                        raise RuntimeError('RETURN inside ISR at %04X' % pc)
                    if d:                     # MOVWF
                        self.wr(f, self.w)
                    # else NOP / CLRWDT etc.
                else:
                    x = self.rd(f)
                    res = None
                    if sub == 0x1:            # CLRF / CLRW
                        res = 0; self.flag(Z, 1)
                    elif sub == 0x2:          # SUBWF  f - W
                        r = x - self.w
                        self.flag(C, r >= 0); self.flag(DC, (x & 0xF) - (self.w & 0xF) >= 0)
                        res = r & 0xFF; self.flag(Z, res == 0)
                    elif sub == 0x3:          # DECF
                        res = (x - 1) & 0xFF; self.flag(Z, res == 0)
                    elif sub == 0x4:          # IORWF
                        res = x | self.w; self.flag(Z, res == 0)
                    elif sub == 0x5:          # ANDWF
                        res = x & self.w; self.flag(Z, res == 0)
                    elif sub == 0x6:          # XORWF
                        res = x ^ self.w; self.flag(Z, res == 0)
                    elif sub == 0x7:          # ADDWF
                        r = x + self.w
                        self.flag(C, r > 0xFF); self.flag(DC, (x & 0xF) + (self.w & 0xF) > 0xF)
                        res = r & 0xFF; self.flag(Z, res == 0)
                    elif sub == 0x8:          # MOVF
                        res = x; self.flag(Z, res == 0)
                    elif sub == 0x9:          # COMF
                        res = (~x) & 0xFF; self.flag(Z, res == 0)
                    elif sub == 0xA:          # INCF
                        res = (x + 1) & 0xFF; self.flag(Z, res == 0)
                    elif sub == 0xB:          # DECFSZ
                        res = (x - 1) & 0xFF
                        if res == 0:
                            self.pc += 1; cyc = 2
                    elif sub == 0xC:          # RRF
                        c = self.ram[STATUS] & 1
                        res = (x >> 1) | (c << 7); self.flag(C, x & 1)
                    elif sub == 0xD:          # RLF
                        c = self.ram[STATUS] & 1
                        res = ((x << 1) | c) & 0xFF; self.flag(C, x & 0x80)
                    elif sub == 0xE:          # SWAPF
                        res = ((x << 4) | (x >> 4)) & 0xFF
                    elif sub == 0xF:          # INCFSZ
                        res = (x + 1) & 0xFF
                        if res == 0:
                            self.pc += 1; cyc = 2
                    if d:
                        if f == PCL:
                            raise RuntimeError('computed jump in ISR')
                        self.wr(f, res)
                    else:
                        self.w = res
            elif top == 0b01:
                b, f, kind = (op >> 7) & 7, op & 0x7F, (op >> 10) & 3
                a = self.addr(f)
                if kind == 0:   self.ram[a] &= ~(1 << b) & 0xFF        # BCF
                elif kind == 1: self.ram[a] |= 1 << b                  # BSF
                else:
                    bit = (self.ram[a] >> b) & 1
                    if (kind == 2 and bit == 0) or (kind == 3 and bit == 1):   # BTFSC / BTFSS skip
                        self.pc += 1; cyc = 2
            elif top == 0b10:
                if op & 0x0800:       # GOTO
                    self.pc = (((self.ram[PCLATH] >> 3) & 3) << 11) | (op & 0x7FF); cyc = 2
                else:
                    raise RuntimeError('CALL inside ISR at %04X' % pc)
            else:
                k, sub = op & 0xFF, (op >> 8) & 0x3F
                if sub >> 2 == 0b1100: self.w = k                          # MOVLW (11 00xx)
                elif sub >> 1 == 0b11111 or sub >> 1 == 0b11110:
                    if sub >> 1 == 0b11111:                                 # ADDLW
                        r = k + self.w
                        self.flag(C, r > 0xFF); self.flag(DC, (k & 0xF) + (self.w & 0xF) > 0xF)
                    else:                                                   # SUBLW  k - W
                        r = k - self.w
                        self.flag(C, r >= 0); self.flag(DC, (k & 0xF) - (self.w & 0xF) >= 0)
                    self.w = r & 0xFF; self.flag(Z, self.w == 0)
                elif sub == 0b111001: self.w &= k; self.flag(Z, self.w == 0)  # ANDLW
                elif sub == 0b111000: self.w |= k; self.flag(Z, self.w == 0)  # IORLW
                elif sub == 0b111010: self.w ^= k; self.flag(Z, self.w == 0)  # XORLW
                else:
                    raise RuntimeError('unhandled %04X at %04X' % (op, pc))
            self.cycles += cyc
            self.trace.append((pc, cyc))
        raise RuntimeError('no RETFIE')


ISR_START = SYM['_isr']                 # 0x0534
RESTORE = 0x061F                        # i1l177: context restore + RETFIE


def put16(ram, name, v):
    a = SYM[name]
    ram[phys(a)] = v & 0xFF
    ram[phys(a + 1)] = (v >> 8) & 0xFF


def scenario(t0if=0, intf=0, rb0=1, quiet=400, since_drop=2000, lock32=17,
             rx_idle=0, rx_len=0, cmd_ready=0, rcif=0, oerr=0, ch=ord('A'),
             txie=0, txif=0, queued=0, ms=10000):
    ram = [0] * 512
    ram[STATUS] = 0x00
    ram[INTCON] = (1 << 6) | (1 << 5) | (1 << 4) | (t0if << 2) | (intf << 1)   # GIE cleared by HW
    ram[PIR1] = (rcif << 5) | (txif << 4)
    ram[phys(PIE1)] = (1 << 5) | (txie << 4)
    ram[RCSTA] = 0x90 | (oerr << 1)
    ram[RCREG] = ch
    ram[PORTB] = rb0
    put16(ram, '_ms', ms)
    put16(ram, '_last_edge_ms', (ms + t0if - quiet) & 0xFFFF)   # quiet measured after ms++
    put16(ram, '_last_drop_ms', (ms + t0if - since_drop) & 0xFFFF)
    ram[phys(SYM['_lock32'])] = lock32
    put16(ram, '_rx_idle', rx_idle)
    ram[phys(SYM['_rx_len'])] = rx_len
    ram[phys(SYM['_cmd_ready'])] = cmd_ready
    ram[phys(SYM['_tx_tail'])] = 5
    ram[phys(SYM['_tx_head'])] = (5 + queued) & 63
    core = Core(ram)
    core.run()
    return core, ram


def split(core):
    """Return (save, body, restore) cycles using the fixed stub lengths."""
    return SAVE, core.cycles - SAVE - RESTORE_CY, RESTORE_CY


# Section boundaries in the listing (labels of each "if" block)
SECTIONS = [('save', 0x0004, ISR_START), ('T0', ISR_START, 0x0560), ('INT0', 0x0560, 0x05D2),
            ('RX', 0x05D2, 0x0604), ('TX', 0x0604, RESTORE), ('restore', RESTORE, 0x062A)]


def breakdown(core):
    out = {}
    for name, lo, hi in SECTIONS:
        out[name] = sum(c for pc, c in core.trace if lo <= pc < hi)
    return out


# Fixed stub lengths, read straight off the code: 9 single-cycle moves + ljmp (bcf, bcf, goto)
SAVE = 9 + 1 + 1 + 2
RESTORE_CY = 10 + 2          # 8 moves/swaps + 2 swapf + RETFIE (2)

assert PROG[4] == 0x00FE and PROG[0x0F] == 0x2D34, 'vector stub changed: re-check SAVE'
assert PROG[0x0629] == 0x0009, 'RETFIE moved: re-check RESTORE'

# DS41291F Fig. 14-8 note 2: synchronous latency = 3 Tcy (Timer0, EUSART); asynchronous (INT pin) = 3-4 Tcy
LAT_SYNC, LAT_ASYNC = (3, 3), (3, 4)
def lat(kw):
    return LAT_SYNC if (kw.get('t0if') or kw.get('rcif') or (kw.get('txie') and kw.get('txif'))) else LAT_ASYNC

cases = {
    'T0 only (rx_idle = 0, TXIE = 0)': dict(t0if=1),
    'T0 only, rx_idle counting down': dict(t0if=1, rx_idle=200, rx_len=3),
    'T0 only, rx_idle reaches 0 -> closes command': dict(t0if=1, rx_idle=1, rx_len=3),
    'T0 only, TX busy (TXIE = 1, TXIF = 0)': dict(t0if=1, txie=1, queued=4),
    'T0 + INT0 drop accepted': dict(t0if=1, intf=1, rb0=1, quiet=400, since_drop=1500, lock32=17),
    'INT0 only, drop accepted': dict(intf=1, rb0=1, quiet=400, since_drop=1500, lock32=17),
    'INT0 rejected: spike (RB0 already low)': dict(intf=1, rb0=0, quiet=400),
    'INT0 rejected: chatter (quiet < 300 ms)': dict(intf=1, rb0=1, quiet=20),
    'INT0 rejected: adaptive lockout': dict(intf=1, rb0=1, quiet=400, since_drop=400, lock32=17),
    'RX char stored': dict(rcif=1, rx_len=2),
    'RX CR/LF ends command': dict(rcif=1, rx_len=4, ch=13),
    'RX LF ends command': dict(rcif=1, rx_len=4, ch=10),
    'RX char with overrun (OERR) recovery': dict(rcif=1, oerr=1, rx_len=2),
    'RX char ignored (command pending)': dict(rcif=1, cmd_ready=1),
    'RX char dropped (line buffer full)': dict(rcif=1, rx_len=11),
    'TX byte sent': dict(txie=1, txif=1, queued=3),
    'TX queue empty -> TXIE cleared': dict(txie=1, txif=1, queued=0),
}

results = {}
for name, kw in cases.items():
    core, _ = scenario(**kw)
    s, b, r = split(core)
    results[name] = dict(vector_to_retfie=core.cycles, save=s, body=b, restore=r,
                         total_min=core.cycles + lat(kw)[0], total_max=core.cycles + lat(kw)[1],
                         sections=breakdown(core))

# hand count (see notes): T0-only = 13 save + 20 T0 + 4 INT test + 5 RCIF test + 5 TXIE test + 12 restore
assert results['T0 only (rx_idle = 0, TXIE = 0)']['vector_to_retfie'] == 59, results['T0 only (rx_idle = 0, TXIE = 0)']

# ---- brute force: worst case over every flag/data combination ----
grid = dict(
    t0if=[0, 1], intf=[0, 1], rb0=[0, 1], quiet=[20, 300, 400], since_drop=[300, 400, 600, 1500],
    lock32=[0, 9, 17], rx_idle=[0, 1, 200], rx_len=[0, 2, 11], cmd_ready=[0, 1], rcif=[0, 1],
    oerr=[0, 1], ch=[ord('A'), 13, 10], txie=[0, 1], txif=[0, 1], queued=[0, 3])
keys = list(grid)
worst, worst_kw, worst_core, n = -1, None, None, 0
for vals in itertools.product(*(grid[k] for k in keys)):
    kw = dict(zip(keys, vals))
    core, _ = scenario(**kw)
    n += 1
    if core.cycles > worst:
        worst, worst_kw, worst_core = core.cycles, kw, core

results['WORST CASE (all flags, brute force over %d states)' % n] = dict(
    vector_to_retfie=worst, save=SAVE, body=worst - SAVE - RESTORE_CY, restore=RESTORE_CY,
    total_min=worst + 3, total_max=worst + 4, state=worst_kw,
    sections=breakdown(worst_core))

# ---- TMR0 write position relative to the vector (T0-only path) ----
def cycles_until(kw, stop_pc):
    """Tcy from the first instruction at 0x0004 to the END of the instruction at stop_pc."""
    core, _ = scenario(**kw)
    cyc = 0
    for pc, c in core.trace:
        cyc += c
        if pc == stop_pc:
            return cyc

pcs = [pc for pc, _ in scenario(t0if=1)[0].trace]
assert pcs[:12] == list(range(4, 0x0F)) + [0x0F] and pcs[12] == ISR_START
results['save stub check (Tcy to reach _isr)'] = sum(c for _, c in scenario(t0if=1)[0].trace[:12])
assert results['save stub check (Tcy to reach _isr)'] == SAVE
results['TMR0 write (end of addwf TMR0,f @0x053A) after vector, Tcy'] = cycles_until(dict(t0if=1), 0x053A)

print(json.dumps(results, indent=1))
json.dump(results, open(os.path.join(HERE, 'isr_cycles.json'), 'w'), indent=1)
