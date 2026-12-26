import csv, sys
D = r"c:\Users\Admin\Documents\PlatformIO\Projects\droneF405\data"
files = ["RTOS-COM4-20261218-184524.csv", "RTOS-COM4-20261213-125626.csv", "RTOS-COM4-20261213-131345.csv",
         "RTOS-COM4-20261218-185232.csv"]

def crc_ok(h):
    try:
        p = int(h, 16)
    except Exception:
        return None
    pay = p >> 4
    c = (pay ^ (pay >> 4) ^ (pay >> 8)) & 0xF
    return c == (p & 0xF), pay >> 1

for fn in files:
    rows = list(csv.DictReader(open(f"{D}\\{fn}", encoding="utf-8", errors="replace")))
    cols = rows[0].keys()
    mcols = [c for c in cols if c.startswith("motor_m") or "packet" in c or c.startswith("last_stop") or c in
             ("armed", "flight_phase", "base_throttle_us", "roll_correction_us", "pitch_correction_us", "yaw_correction_us", "disarm_events")]
    print("=====", fn, "rows", len(rows))
    us = ["motor_m1_pb9_us", "motor_m2_pb7_us", "motor_m3_pb8_us", "motor_m4_pb6_us"]
    mins = ["motor_m1_min_us", "motor_m2_min_us", "motor_m3_min_us", "motor_m4_min_us"]
    stp = ["motor_m1_stop_events", "motor_m2_stop_events", "motor_m3_stop_events", "motor_m4_stop_events"]
    pk = ["dshot_m1_packet_hex", "dshot_m2_packet_hex", "dshot_m3_packet_hex", "dshot_m4_packet_hex"]
    prev = None
    for i, r in enumerate(rows, start=2):  # line 1 = header
        def g(c):
            return r.get(c, "")
        flags = []
        def num(c):
            try: return float(g(c))
            except: return None
        a = g("armed")
        for k in range(4):
            v = num(us[k]); mn = num(mins[k])
            if v is not None and a == "1" and v < 1050: flags.append(f"M{k+1}us={v:g}")
            if mn is not None and a == "1" and 0 < mn < 1050: flags.append(f"M{k+1}min={mn:g}")
            if a == "1" and g(pk[k]) == "0000": flags.append(f"M{k+1}pkt=0000")
            ck = crc_ok(g(pk[k]))
            if ck and not ck[0]: flags.append(f"M{k+1}badCRC")
            if a == "0" and g(pk[k]) not in ("0000", ""): flags.append(f"M{k+1}pkt={g(pk[k])}@disarm")
        if prev:
            for k in range(4):
                if g(stp[k]) != prev.get(stp[k], ""): flags.append(f"stopEvt{k+1}:{prev.get(stp[k])}->{g(stp[k])}")
            if g("armed") != prev.get("armed"): flags.append(f"armed:{prev.get('armed')}->{a}")
            if g("disarm_events") != prev.get("disarm_events"): flags.append(f"disarmEvt:{prev.get('disarm_events')}->{g('disarm_events')}")
        if flags or i == len(rows) + 1:
            print(f"L{i} armed={a} ph={g('flight_phase')} base={g('base_throttle_us')} rpy={g('roll_correction_us')}/{g('pitch_correction_us')}/{g('yaw_correction_us')} "
                  f"us={'/'.join(g(c) for c in us)} min={'/'.join(g(c) for c in mins)} stp={'/'.join(g(c) for c in stp)} "
                  f"pkt={'/'.join(g(c) for c in pk)} pb9={g('pb9_buffer0_packet_hex')}/{g('pb9_buffer1_packet_hex')} lastStop={g('last_stop_mask')}/{g('last_stop_age_ms')}/{g('last_stop_base_us')}/{g('last_stop_roll_us')}/{g('last_stop_pitch_us')}/{g('last_stop_yaw_us')} rt={g('record_type')} | {' '.join(flags)}")
        prev = r
