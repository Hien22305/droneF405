#!/usr/bin/env python3
"""Stationary BZ251 test. Requires pyserial; firmware: main_gps_constellation.cpp.

Examples:
  python tools/gps_constellation_test.py --port COM4 --profile a --duration 600 --output-dir data BeiDou
  python tools/gps_constellation_test.py --port COM4 --profile b --duration 600 --output-dir data GLONASS
  python tools/gps_constellation_test.py --port COM4 --profile inspect --duration 60 --output-dir data

Profiles A/B must be READ BACK successfully before measurement starts. Timing
starts at the first valid 3D PVT after configuration. WAIT_FIX is also recorded.
No HOME, ARM, attitude estimator or motor is involved. No flight filters added.
Satellite detail is diagnostic; NAV-SAT support is NOT assumed from a PVT ACK.
"""
from __future__ import annotations

import argparse
import binascii
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import statistics
import sys
import time

SYSTEM_NAMES = {0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou", 4: "IMES", 5: "QZSS", 6: "GLONASS", 7: "NavIC"}
WEEK_MS = 604800000
FIELDS = [
    "pc_elapsed_s", "fc_ms", "seq", "type", "phase", "profile", "profile_status",
    "gps_seq", "itow_ms", "interval_ms", "lat_deg", "lon_deg", "h_msl_m", "h_ellipsoid_m",
    "z_from_start_m", "north_from_start_m", "east_from_start_m", "vn_mps", "ve_mps", "vz_mps", "speed_mps",
    "hacc_m", "vacc_m", "sacc_mps", "pdop", "hdop", "vdop", "fix_type", "fix_ok", "llh_valid", "sats_used",
    "gnss_id", "system", "sv_id", "cno_dbhz", "elev_deg", "azim_deg", "sv_used", "quality", "health",
    "orbit_source", "eph_available", "alm_available", "pr_res_m", "flags", "declared_sv", "actual_sv",
    "stage", "method", "enabled", "reserved_channels", "max_channels", "key", "value", "supported", "units",
    "uart_baud", "gps_frames", "gps_crc_errors", "usb_drop", "pvt_count", "sat_epoch_count", "pvt_age_ms",
    "pvt_duplicates", "configured", "rate_meas_ms", "rate_nav", "raw_fields",
]


def decode_line(raw: bytes) -> tuple[int, int, str, list[str]]:
    """CRC covers exactly $GC,... before the LAST '*'. NMEA may contain '*'."""
    if len(raw) > 1024 or not raw.endswith(b"\n"):
        raise ValueError("oversize or incomplete line")
    raw = raw.rstrip(b"\r\n")
    body, sep, checksum = raw.rpartition(b"*")
    if not sep or len(checksum) != 4 or not body.startswith(b"$GC,1,"):
        raise ValueError("not the GPS constellation test protocol")
    try:
        received = int(checksum, 16)
    except ValueError as exc:
        raise ValueError("bad CRC syntax") from exc
    if binascii.crc_hqx(body, 0xFFFF) != received:
        raise ValueError("CRC mismatch")
    parts = body.decode("ascii").split(",")
    return int(parts[2]), int(parts[3]), parts[4], parts[5:]


class Analyzer:
    def __init__(self) -> None:
        self.status = "WAIT_DEVICE"
        self.phase = "CONFIGURING"
        self.last_seq: int | None = None
        self.missing = self.bad = self.duplicates = 0
        self.last_fc: int | None = None
        self.device_seen = False
        self.profile = "I"
        self.measure_start: float | None = None
        self.first_fix: float | None = None
        self.last_pvt: dict = {}
        self.stat: dict = {}
        self.origin: tuple[float, float, float] | None = None
        self.tow_last: int | None = None
        self.tow_elapsed = 0.0
        self.first_measure_tow: float | None = None
        self.measure_n = 0
        self.pvt_times: list[tuple[float, float, int]] = []
        self.measure_first: tuple[float, float, int] | None = None
        self.measure_last: tuple[float, float, int] | None = None
        self.samples: list[dict] = []
        self.constellations: dict[int, bool] = {}
        self.sat_pending: dict | None = None
        self.sat_rows: dict[tuple[int, int], dict] = {}
        self.sat_completed_pc: float | None = None
        self.sat_incomplete = 0
        self.last_gsv_pc: float | None = None
        self.rate_readback: tuple[int, int] | None = None

    def consume(self, packet: tuple[int, int, str, list[str]], now: float) -> dict:
        seq, fc, kind, f = packet
        if self.last_seq is not None:
            delta = (seq - self.last_seq) & 0xFFFFFFFF
            if delta == 0:
                self.duplicates += 1
            elif delta < 0x80000000:
                self.missing += delta - 1
            else:
                raise RuntimeError("FC restarted or serial sequence went backwards; restart this test")
        self.last_seq, self.last_fc = seq, fc
        row = {"pc_elapsed_s": f"{now:.6f}", "fc_ms": fc, "seq": seq, "type": kind,
               "phase": self.phase, "profile": self.profile, "profile_status": self.status,
               "raw_fields": json.dumps(f, separators=(",", ":"), ensure_ascii=True)}
        if kind == "BOOT":
            if self.device_seen:
                raise RuntimeError("FC rebooted during capture; this is a new session")
            self.device_seen = True
        elif kind == "PROFILE":
            self.profile, self.status = f[0], f[1]
            if self.status in ("VERIFIED", "READ_ONLY"):
                self.phase = "WAIT_FIX"
            row.update(profile=self.profile, profile_status=self.status, phase=self.phase)
        elif kind == "GNSS":
            stage, method, gnss, enabled, reserved, maximum, flags = f
            gi = int(gnss)
            row.update(stage=stage, method=method, gnss_id=gi, system=SYSTEM_NAMES.get(gi, f"ID{gi}"),
                       enabled=int(enabled), reserved_channels=int(reserved), max_channels=int(maximum), flags=int(flags))
            if stage == "AFTER" or self.profile == "I":
                self.constellations[gi] = bool(int(enabled))
        elif kind == "KEY":
            row.update(stage=f[0], key=f[1], supported=int(f[2]), value=f[3])
        elif kind == "FILTER":
            row.update(key=f[0], value=f[1], units=f[2], method=f[3])
        elif kind == "RATE_CONFIG":
            self.rate_readback = int(f[0]), int(f[1])
            row.update(rate_meas_ms=int(f[0]), rate_nav=int(f[1]))
        elif kind == "PVT":
            if len(f) != 19:
                raise ValueError(f"PVT has {len(f)} fields, expected 19")
            v = list(map(int, f))
            p = dict(gps_seq=v[0], itow_ms=v[1], interval_ms=v[2], lat_deg=v[3]*1e-7, lon_deg=v[4]*1e-7,
                     h_msl_m=v[5]*.001, h_ellipsoid_m=v[6]*.001, vn_mps=v[7]*.001, ve_mps=v[8]*.001,
                     vz_mps=-v[9]*.001, speed_mps=v[10]*.001, hacc_m=v[11]*.001, vacc_m=v[12]*.001,
                     sacc_mps=v[13]*.001, pdop=v[14]*.01, fix_type=v[15], fix_ok=v[16], llh_valid=v[17], sats_used=v[18])
            if self.tow_last is not None:
                dt = (v[1] - self.tow_last) % WEEK_MS
                if dt > 20000:
                    # Receiver time may jump while first acquiring time/fix.
                    if self.measure_start is not None:
                        raise RuntimeError("GPS iTOW discontinuity during measurement; save this run and start a new capture")
                    self.pvt_times.clear()
                    self.tow_elapsed = 0.
                else:
                    self.tow_elapsed += dt*.001
            self.tow_last = v[1]
            point = (now, self.tow_elapsed, v[0])
            self.pvt_times.append(point)
            if len(self.pvt_times) > 300:
                self.pvt_times = self.pvt_times[-200:]
            qualified = p["fix_type"] in (3, 4) and p["fix_ok"] == 1 and p["llh_valid"] == 1
            if qualified and self.first_fix is None:
                self.first_fix = now
            if qualified and self.status in ("VERIFIED", "READ_ONLY") and self.measure_start is None:
                self.measure_start = now
                self.first_measure_tow = self.tow_elapsed
                self.origin = p["lat_deg"], p["lon_deg"], p["h_msl_m"]
                self.phase = "MEASURE"
            if self.origin is not None and qualified:
                lat0, lon0, z0 = self.origin
                earth = 6378137.0
                dlon = (p["lon_deg"]-lon0+180) % 360 - 180
                p["north_from_start_m"] = math.radians(p["lat_deg"]-lat0)*earth
                p["east_from_start_m"] = math.radians(dlon)*earth*math.cos(math.radians(lat0))
                p["z_from_start_m"] = p["h_msl_m"]-z0
            if self.measure_start is not None:
                if self.measure_first is None:
                    self.measure_first = point
                self.measure_last = point
                self.measure_n += 1
                if qualified:
                    self.samples.append(p.copy())
            self.last_pvt = p
            row.update(p, phase=self.phase)
        elif kind == "DOP":
            row.update(itow_ms=int(f[0]), pdop=int(f[1])*.01, hdop=int(f[2])*.01, vdop=int(f[3])*.01)
        elif kind == "SAT_BEGIN":
            if self.sat_pending is not None:
                self.sat_incomplete += 1
            self.sat_pending = {"tow": int(f[0]), "expected": int(f[1]), "items": {}}
            row.update(itow_ms=int(f[0]), declared_sv=int(f[1]))
        elif kind == "SAT":
            if len(f) != 14:
                raise ValueError("invalid SAT field count")
            v = list(map(int, f)); gi = v[1]
            sat = dict(itow_ms=v[0], gnss_id=gi, system=SYSTEM_NAMES.get(gi, f"ID{gi}"), sv_id=v[2], cno_dbhz=v[3],
                       elev_deg=v[4], azim_deg=v[5], sv_used=v[6], quality=v[7], health=v[8], orbit_source=v[9],
                       eph_available=v[10], alm_available=v[11], pr_res_m=v[12]*.1, flags=v[13])
            row.update(sat)
            if self.sat_pending is not None and v[0] == self.sat_pending["tow"]:
                self.sat_pending["items"][(gi, v[2])] = sat
        elif kind == "SAT_END":
            tow, count = map(int, f)
            pending = self.sat_pending
            valid = (pending is not None and tow == pending["tow"] and count == pending["expected"]
                     and count == len(pending["items"]))
            if valid:
                self.sat_rows = pending["items"]
                self.sat_completed_pc = now
            else:
                self.sat_incomplete += 1
            row.update(itow_ms=tow, declared_sv=count, actual_sv=len(pending["items"]) if pending else 0,
                       value="COMPLETE" if valid else "INCOMPLETE")
            self.sat_pending = None
        elif kind == "STAT":
            if len(f) != 12:
                raise ValueError("invalid STAT field count")
            v = list(map(int, f))
            names = ["uart_baud", "gps_frames", "gps_crc_errors", "usb_drop", "pvt_count", "sat_epoch_count",
                     "sats_used", "fix_type", "fix_ok", "pvt_age_ms", "pvt_duplicates", "configured"]
            self.stat = dict(zip(names, v))
            row.update(self.stat)
        elif kind == "NMEA":
            if len(f) and len(f[0]) >= 6 and f[0][3:6] == "GSV":
                self.last_gsv_pc = now
        return row

    def rate(self, now: float) -> tuple[float, float]:
        points = [p for p in self.pvt_times if p[0] >= now-10]
        if len(points) < 2:
            return 0., 0.
        pc_span = points[-1][0]-points[0][0]
        gps_span = points[-1][1]-points[0][1]
        return ((len(points)-1)/pc_span if pc_span > 0 else 0.,
                ((points[-1][2]-points[0][2]) & 0xFFFFFFFF)/gps_span if gps_span > 0 else 0.)

    def print_status(self, now: float, duration: float) -> None:
        p = self.last_pvt
        pc_hz, tow_hz = self.rate(now)
        elapsed = now-self.measure_start if self.measure_start is not None else 0.
        print(f"[RATE] {self.phase} {elapsed:.0f}/{duration:.0f}s PROFILE={self.profile}/{self.status} "
              f"SAT_USED={p.get('sats_used', '?')} FIX={p.get('fix_type', '?')} "
              f"PVT={pc_hz:.2f}Hz iTOW={tow_hz:.2f}Hz "
              f"hAcc={p.get('hacc_m', float('nan')):.2f}m vAcc={p.get('vacc_m', float('nan')):.2f}m "
              f"sAcc={p.get('sacc_mps', float('nan')):.3f}m/s "
              f"GPS_CRC={self.stat.get('gps_crc_errors', '?')} USB_DROP={self.stat.get('usb_drop', '?')} "
              f"MISSING={self.missing} BAD={self.bad}", flush=True)
        if self.constellations:
            print("  ENABLED: " + ", ".join(SYSTEM_NAMES.get(k, str(k)) for k, v in sorted(self.constellations.items()) if v), flush=True)
        if self.sat_completed_pc is not None and now-self.sat_completed_pc < 3.5:
            parts = []
            for gi in sorted({s[0] for s in self.sat_rows}):
                items = [s for (g, _), s in self.sat_rows.items() if g == gi]
                tracked = sum(s["cno_dbhz"] > 0 and s["quality"] >= 2 for s in items)
                used = sum(s["sv_used"] for s in items)
                cn = [s["cno_dbhz"] for s in items if s["cno_dbhz"] > 0]
                median = statistics.median(cn) if cn else float("nan")
                parts.append(f"{SYSTEM_NAMES.get(gi, gi)} used/tracked/listed={used}/{tracked}/{len(items)} CNOmed={median:.0f}")
            print("  NAV-SAT: " + " | ".join(parts), flush=True)
        else:
            fallback = "GSV raw available in CSV" if self.last_gsv_pc is not None else "no satellite detail received"
            print(f"  NAV-SAT: NOT CONFIRMED / stale; {fallback}. Used-per-system is unavailable.", flush=True)

    def summary(self) -> None:
        print(f"[SUMMARY] valid measurement PVT={len(self.samples)} missing USB records={self.missing} "
              f"bad={self.bad} incomplete SAT epochs={self.sat_incomplete}")
        if self.measure_n:
            print(f"  3D valid epochs={len(self.samples)}/{self.measure_n} ({100*len(self.samples)/self.measure_n:.2f}%)")
        if self.measure_first is not None and self.measure_last is not None:
            gps_span = self.measure_last[1]-self.measure_first[1]
            if gps_span > 0:
                parsed = (self.measure_last[2]-self.measure_first[2]) & 0xFFFFFFFF
                print(f"  Source parsed/iTOW={parsed/gps_span:.3f} Hz; CSV/iTOW={(self.measure_n-1)/gps_span:.3f} Hz")
        if len(self.samples) < 2:
            return
        print("Stationary test only: scatter includes slow drift; this is not absolute surveyed accuracy or a Kalman R.")
        for key, label in [("north_from_start_m", "North [m]"), ("east_from_start_m", "East [m]"),
                           ("z_from_start_m", "Z [m]"), ("vn_mps", "Vnorth [m/s]"),
                           ("ve_mps", "Veast [m/s]"), ("vz_mps", "Vz-up [m/s]")]:
            values = [s[key] for s in self.samples if key in s]
            if len(values) >= 2:
                print(f"  {label}: mean={statistics.mean(values):+.5f} std={statistics.stdev(values):.5f} "
                      f"span={max(values)-min(values):.5f} end-start={values[-1]-values[0]:+.5f}")
        for key in ("hacc_m", "vacc_m", "sacc_mps", "pdop"):
            print(f"  {key} median={statistics.median(s[key] for s in self.samples):.5f}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=230400, help="USB serial baud, not GPS UART baud")
    ap.add_argument("--profile", choices=["a", "b", "inspect"], required=True)
    ap.add_argument("--duration", type=float, default=600, help="measurement seconds after configuration and 3D fix")
    ap.add_argument("--output-dir", type=Path, default=Path("data"))
    ap.add_argument("--config-timeout", type=float, default=120)
    ap.add_argument("--fix-timeout", type=float, default=600)
    args = ap.parse_args(argv)
    if args.duration <= 0 or args.config_timeout <= 0 or args.fix_timeout <= 0:
        ap.error("durations must be positive")
    try:
        import serial
    except ImportError:
        print("Install pyserial: python -m pip install pyserial", file=sys.stderr)
        return 2
    args.output_dir.mkdir(parents=True, exist_ok=True)
    selected = {"a": "A", "b": "B", "inspect": "I"}[args.profile]
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = args.output_dir / f"GPS_CONST_{selected}_{stamp}.csv"
    analyzer = Analyzer()
    start = time.monotonic()
    hello = sent = False
    configured_at: float | None = None
    last_hello = -10.
    last_report = -10.
    last_flush = 0.
    pending = bytearray()
    exit_code = 0
    print(f"GPS ONLY | profile={selected} | {args.port} | USB baud={args.baud}")
    print("De yen NGOAI TROI, anten huong len. Khong ARM, khong motor. Khong can HOME READY.")
    print("Duration chi tinh sau khi doc lai cau hinh thanh cong va co fix 3D; WAIT_FIX van duoc ghi.")
    print(f"[START] {path.resolve()}")
    try:
        with serial.Serial(args.port, args.baud, timeout=.1, write_timeout=2) as port, path.open("x", newline="", encoding="utf-8") as output:
            writer = csv.DictWriter(output, fieldnames=FIELDS)
            writer.writeheader()
            while True:
                now = time.monotonic()-start
                if not hello and now-last_hello >= 1:
                    port.write(b"HELLO\n"); last_hello = now
                if hello and not sent:
                    port.write(f"START {selected}\n".encode("ascii")); sent = True
                block = port.read(min(port.in_waiting or 1, 4096))
                pending.extend(block)
                while b"\n" in pending:
                    raw, _, rest = pending.partition(b"\n")
                    pending = bytearray(rest)
                    try:
                        packet = decode_line(bytes(raw)+b"\n")
                        row = analyzer.consume(packet, now)
                    except (ValueError, UnicodeError, IndexError) as exc:
                        analyzer.bad += 1
                        if analyzer.bad <= 5:
                            print(f"[BAD] {exc}", file=sys.stderr)
                        continue
                    writer.writerow(row)
                    _, _, kind, f = packet
                    if kind == "HELLO":
                        if not f or f[0] != "BZ251_GNSS_TEST":
                            raise RuntimeError("Wrong firmware")
                        hello = True
                    if kind in {"PROFILE", "PHASE", "VERSION", "UART", "WARN", "ERROR", "FILTER", "RATE_CONFIG"}:
                        print(f"[{kind}] " + " | ".join(f), flush=True)
                    if kind == "PROFILE" and f[1] in ("VERIFIED", "READ_ONLY"):
                        configured_at = now
                    if kind == "PROFILE" and f[1].startswith("FAILED"):
                        raise RuntimeError("Profile NOT verified. CSV contains diagnostic responses; do not compare it as a successful A/B run.")
                if len(pending) > 8192:
                    pending.clear(); analyzer.bad += 1
                if not hello and now > 15:
                    raise RuntimeError("No test HELLO. Check COM port, USB Serial build flags, close VSCode serial monitor, and flash the test main.")
                if configured_at is None and now > args.config_timeout:
                    raise RuntimeError("Configuration timeout. Inspect the saved PHASE/WARN/ERROR rows.")
                if configured_at is not None and analyzer.measure_start is None and now-configured_at > args.fix_timeout:
                    raise RuntimeError("No valid 3D fix within fix-timeout. Diagnostic CSV was saved.")
                if now-last_report >= 3:
                    analyzer.print_status(now, args.duration); last_report = now
                if now-last_flush >= 1:
                    output.flush(); last_flush = now
                if analyzer.measure_start is not None and now-analyzer.measure_start >= args.duration:
                    port.write(b"STOP\n")
                    break
    except KeyboardInterrupt:
        print("\n[STOP] Ctrl+C; saved received data.")
    except (OSError, RuntimeError, serial.SerialException) as exc:
        print(f"[ERROR] {exc}", file=sys.stderr); exit_code = 2
    finally:
        analyzer.summary()
        print(f"[SAVED] {path.resolve()}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
