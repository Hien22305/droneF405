"""Software model of Dshot4F405 old (Tune RTOS / Tune Kalman 19) vs new (src) buildFrame + DMA double buffer.
Not a physical waveform proof. Run: python drone_dshot_sim.py"""
import random, collections, time
random.seed(405)
FRAME, ACTIVE = 300, 128
P = [9, 7, 8, 6]                      # M1..M4 pins
HIGH = sum(1 << p for p in P)
R = [1 << (p + 16) for p in P]
ALLR = sum(R)

def make_packet(v, tel=False):
    v = min(v, 2047)
    pay = (v << 1) | (1 if tel else 0)
    c, d = 0, pay
    for _ in range(3):
        c ^= d & 0xFF; d >>= 4
    return ((pay << 4) | (c & 0xF)) & 0xFFFF

def build_old(vals):
    pk = [make_packet(v) for v in vals]
    b = [0] * FRAME                         # memset
    for bit in range(16):
        base = bit * 8; pb = 15 - bit
        b[base] = HIGH
        for m in range(4):
            one = (pk[m] >> pb) & 1
            b[base + (6 if one else 3)] |= R[m]
    b[ACTIVE - 1] |= ALLR
    return b

def build_new(vals):
    pk = [make_packet(v) for v in vals]
    b = [0] * FRAME
    for bit in range(16):
        mask = 0x8000 >> bit
        late = 0
        for m in range(4):
            if pk[m] & mask: late |= R[m]
        s = bit * 8
        b[s:s + 8] = [HIGH, 0, 0, ALLR ^ late, 0, 0, late, 0]
    b[ACTIVE - 1] = ALLR
    for s in range(ACTIVE, FRAME): b[s] = 0
    return b

def levels(words, pin, start_level=0):
    lv, out = start_level, []
    for w in words:
        if w & (1 << pin): lv = 1          # BSx has priority over BRx
        elif w & (1 << (pin + 16)): lv = 0
        out.append(lv)
    return out

def decode(lv, thr=5):
    """ESC-like decode: 16 rising edges, high width >= thr slots -> 1. Returns (packet or None)."""
    bits, i, n = [], 0, len(lv)
    prev = 0
    while i < n and len(bits) < 16:
        if lv[i] == 1 and prev == 0:
            j = i
            while j < n and lv[j] == 1: j += 1
            w = j - i
            bits.append(1 if w >= thr else 0)
            prev = 1; i = j; continue
        prev = lv[i]; i += 1
    if len(bits) < 16: return None
    p = 0
    for b in bits: p = (p << 1) | b
    return p

def crc_ok(p):
    pay = p >> 4
    return ((pay ^ (pay >> 4) ^ (pay >> 8)) & 0xF) == (p & 0xF)

def frame_values(words):
    out = []
    for pin in P:
        p = decode(levels(words, pin))
        out.append(None if p is None or not crc_ok(p) else (p >> 5))
    return out

t0 = time.time()
res = collections.OrderedDict()
# 1) Exhaustive per-motor equivalence + decode check for all 2048 values
bad = 0
for v in range(2048):
    for m in range(4):
        vals = [0, 0, 0, 0]; vals[m] = v
        o, n = build_old(vals), build_new(vals)
        if o != n or frame_values(n) != vals: bad += 1
res['all 2048 values x 4 motors: old!=new or decode!=value'] = bad
# 2) 100k random 4-motor combos
bad = 0
for _ in range(100000):
    vals = [random.randrange(2048) for _ in range(4)]
    o, n = build_old(vals), build_new(vals)
    if o != n: bad += 1
res['100k random combos: old!=new words'] = bad
bad = 0
for _ in range(20000):
    vals = [random.randrange(2048) for _ in range(4)]
    if frame_values(build_new(vals)) != vals: bad += 1
res['20k random combos: decode mismatch (new)'] = bad
# 3) throttle mapping sweep (EscDshot::motorUsToDshot + throttleToDshot)
def us_to_dshot(us):
    if us != us or us < 1050: return 0
    t = int(round(min(max(us, 1120), 2000)))
    t = min(max(t, 1120), 2000)
    return min(max((t - 1000) * (2047 - 48) // 1000 + 48, 0), 2047)
res['map 1049.9/1050/1100/1120/2000 us'] = [us_to_dshot(x) for x in (1049.9, 1050, 1100, 1120, 2000)]
res['packet(287)'] = hex(make_packet(287))
# 4) Mixer around ARM idle: random base 1120..1140 & PID corrections in logged ranges
stop_any = 0; N = 100000
for _ in range(N):
    base = random.uniform(1120, 1140)
    r, p, y = random.uniform(-60, 60), random.uniform(-120, 120), random.uniform(-25, 65)
    ms = [base + p - r + y, base - p - r - y, base + p + r - y, base - p + r + y]
    d = [us_to_dshot(min(max(x, 1000), 2000)) for x in ms]
    if 0 in d and any(d): stop_any += 1
res['mixer base1120-1140 random PID: some motor STOP while others run (%)'] = round(100 * stop_any / N, 1)

# 5) DMA double-buffer model: request changes at random times, ISR latency, CT read
def run_stream(new_build, n_frames, req_fn, isr_lat_slots, ct_lag_slots=0, isr_write_rate=1.0):
    """Simulate DMA consuming buffers slot by slot. At TC (start of frame k), ISR begins after isr_lat_slots,
    reads CT (stale if ct_lag_slots > latency) and rebuilds chosen buffer progressively (isr_write_rate slots/slot).
    Returns list of emitted frames (as word lists)."""
    build = build_new if new_build else build_old
    bufs = [build([0] * 4), build([0] * 4)]
    ct = 0; emitted = []
    pending = []
    for k in range(n_frames):
        cur = []
        # ISR for this TC
        t_isr = isr_lat_slots
        vals = req_fn(k)
        target = (1 - ct) if t_isr >= ct_lag_slots else ct   # stale CT -> writes active buffer
        newbuf = build(vals)
        if new_build:
            order = list(range(FRAME))
        else:  # old: memset everything first (zeros), then fill slots
            order = None
        for s in range(FRAME):
            # ISR writes progressively starting at t_isr
            if target == ct:
                written = int((s - t_isr) * isr_write_rate * 20) if s >= t_isr else -1
                if new_build:
                    idx = written  # slots [0..written] already new
                    cur.append(newbuf[s] if s <= idx else bufs[ct][s])
                else:
                    # old: first pass memset (FRAME words), second pass fills
                    if written < 0: cur.append(bufs[ct][s])
                    elif written < FRAME: cur.append(0 if s <= written else bufs[ct][s])
                    else: cur.append(newbuf[s] if s <= written - FRAME else 0)
            else:
                cur.append(bufs[ct][s])
        bufs[target] = newbuf
        emitted.append(cur)
        ct = 1 - ct
    return emitted

def check_stream(frames, allowed_fn):
    wrong = invalid = 0
    for k, f in enumerate(frames):
        fv = frame_values(f)
        for m, v in enumerate(fv):
            if v is None: invalid += 1
            elif v not in allowed_fn(k, m): wrong += 1
    return wrong, invalid

# 5a) DISARM continuous, both drivers, random ISR latency up to 20 us (48 slots)
for nb in (False, True):
    w = i = 0
    for trial in range(200):
        fr = run_stream(nb, 50, lambda k: [0, 0, 0, 0], random.randrange(0, 48))
        a, b = check_stream(fr, lambda k, m: {0}); w += a; i += b
    res[f"DISARM 10k frames {'new' if nb else 'old'}: wrong/invalid"] = (w, i)
# 5b) fast ARM/DISARM toggles (0 <-> 287) and random mixer values, normal ISR latency
for nb in (False, True):
    w = i = 0
    for trial in range(200):
        seq = [random.choice([[0] * 4, [287] * 4, [random.randrange(48, 900) for _ in range(4)]]) for _ in range(50)]
        fr = run_stream(nb, 50, lambda k: seq[k], random.randrange(0, 20))
        # frame k emits values requested at ISR k-1 (or initial zeros)
        a, b = check_stream(fr, lambda k, m: {seq[k - 2][m] if k >= 2 else 0, seq[k - 1][m] if k >= 1 else 0, 0})
        w += a; i += b
    res[f"ARM/DISARM fast 10k frames {'new' if nb else 'old'}: wrong/invalid"] = (w, i)
# 5c) Pathological: stale CT -> ISR writes the ACTIVE bank while DMA reads it (bank switch mid-write)
for nb in (False, True):
    w = i = 0; tot = 0
    for trial in range(400):
        seq = [[random.randrange(2048) for _ in range(4)] for _ in range(20)]
        fr = run_stream(nb, 20, lambda k: seq[k], random.randrange(0, 30), ct_lag_slots=999,
                        isr_write_rate=random.choice([0.05, 0.2, 1.0]))
        for k, f in enumerate(fr):
            fv = frame_values(f)
            for m, v in enumerate(fv):
                tot += 1
                if v is None: i += 1
                elif v not in (seq[k][m], seq[k - 1][m] if k else 0, seq[k - 2][m] if k > 1 else 0, 0): w += 1
    res[f"STALE-CT torn frames {'new' if nb else 'old'} ({tot} motor-frames): CRC-valid WRONG / invalid"] = (w, i)
# 5d) DISARM + stale CT (writes identical content into active bank)
for nb in (False, True):
    w = i = 0
    for trial in range(200):
        fr = run_stream(nb, 50, lambda k: [0] * 4, random.randrange(0, 30), ct_lag_slots=999,
                        isr_write_rate=random.choice([0.05, 0.2, 1.0]))
        a, b = check_stream(fr, lambda k, m: {0}); w += a; i += b
    res[f"DISARM + stale CT {'new' if nb else 'old'}: wrong/invalid"] = (w, i)

# 6) Physical-layer hypothesis: zero frame with lost/late DMA requests (each lost request shifts later words +1 slot)
def zero_frame_with_slips(p_slip, thr=5):
    words = build_new([0] * 4)[:ACTIVE + 8]
    out = []; s = 0
    for w in words:
        out.append(w)
        if random.random() < p_slip: out.append(0)   # previous level held one extra slot
    lv = levels(out, P[0])
    return decode(lv, thr)
for p_slip in (0.002, 0.01, 0.05):
    cnt = collections.Counter(); tot = 50000; corrupt = 0
    for _ in range(tot):
        pk = zero_frame_with_slips(p_slip)
        if pk is None or pk == 0: continue
        corrupt += 1
        if crc_ok(pk): cnt[pk >> 5 if (pk >> 4) & 1 == 0 else f"tlm:{pk >> 5}"] += 1
    res[f"slip p={p_slip}: corrupted zero frames / CRC-valid nonzero (top)"] = (corrupt, sum(cnt.values()), cnt.most_common(6))
for k, v in res.items(): print(f"- {k}: {v}")
print(f"elapsed {time.time() - t0:.1f}s")
