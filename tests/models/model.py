# Bit-exact model of main.c ISR + update_rate (1 ms steps), to check arithmetic claims.
IDLE, SYNC, OK, FAST, SLOW, STOP = range(6)
NAMES = "IDLE SYNC OK FAST SLOW STOP".split()
M = 0xFFFF

def run(drop_times, target, t_end, start_at=0, ms0=0):
    ms = ms0 & M
    last = drops = iv = 0
    state, synced, rate, seen = IDLE, 0, 0, 0
    inte = 0
    drop_set = set(drop_times)
    log = []
    for step in range(t_end):
        ms = (ms + 1) & M
        if step == start_at:               # START pressed
            drops = 0; last = ms; seen = 0; synced = 0; rate = 0
            state = SYNC; inte = 1
        if inte and step in drop_set:      # ISR edge
            dt = (ms - last) & M
            if dt >= 250:
                iv = dt; last = ms; drops = (drops + 1) & M
            else:
                log.append((step, "edge rejected dt=%d" % dt))
        if state == IDLE:
            continue
        d = drops; since = (ms - last) & M
        nd = d != seen; seen = d
        if nd:
            if synced: rate = (60000 + iv // 2) // iv
            else: synced = 1
        if state == STOP and not nd:
            continue
        if since > 10000: s = STOP; synced = 0; rate = 0
        elif not synced or rate == 0: s = SYNC
        elif rate * 100 > target * 110: s = FAST
        elif rate * 100 < target * 90: s = SLOW
        else: s = OK
        if s != state:
            log.append((step, NAMES[s] + " rate=%d" % rate))
            state = s
    return NAMES[state], rate, log

def periodic(p, first, n):
    return [first + i * p for i in range(n)]

# normal operation
for p, tgt in [(1500, 40), (1000, 40), (2000, 40), (500, 120), (6000, 10)]:
    st, r, _ = run(periodic(p, 1000, 30), tgt, 1000 + 30 * p)
    print("period %5d ms target %3d -> %s rate %d" % (p, tgt, st, r))

# lockout aliasing: true rate ~250/min, target 120
for p, tgt in [(240, 120), (249, 110), (249, 109), (230, 120)]:
    st, r, _ = run(periodic(p, 1000, 60), tgt, 1000 + 60 * p)
    print("ALIAS period %d ms (true %d/min) target %d -> %s rate %d" % (p, 60000 // p, tgt, st, r))

# long silence then resume: gap = 65536+100 ms -> first drop after STOP rejected?
drops = periodic(1500, 1000, 5)
resume = drops[-1] + 65536 + 100
drops += periodic(1500, resume, 5)
st, r, log = run(drops, 40, resume + 8000)
print("WRAP gap 65636 ms:", [e for e in log if e[0] >= resume])

# START after long IDLE (ms wrapped several times) -> no false STOP
st, r, log = run(periodic(1500, 200000 + 1000, 10), 40, 200000 + 20000, start_at=200000)
print("START after 200 s idle:", log[:4], "->", st, r)
