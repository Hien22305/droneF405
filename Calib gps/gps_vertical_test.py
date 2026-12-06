#!/usr/bin/env python3
"""GPSV2 wired logger. Put this file in tools/ and run from the project root.

python tools/gps_vertical_test.py --port COM4 --mode gps --output-dir Data --duration 600
python tools/gps_vertical_test.py --port COM4 --mode indoor --output-dir Data --duration 600
Requires pyserial: python -m pip install pyserial
The companion main_tune_gps.cpp replaces the flight main for this bench test.
GPS mode logs WAIT_HOME immediately, then latches H0 and starts the requested
measurement duration only after HOME READY. Indoor mode starts immediately,
records IMU/laser and reports HOME=N/A. New START explicitly resets the origin;
GPS outages during a session never reset H0. Keep raw MSL as well as relative Z.
No columns contain fused ESKF values or a pre-applied GPS delay. GPS/laser/IMU
are separate rows, sharing STM32 time_us. Empty cells mean not in this row.
Laser time_us is post-parser capture; laser_driver_ms has 1-ms resolution.
IMU values are calibrated/filtered by the existing driver, NOT raw registers.
CSV is flushed periodically, not once per row. Ctrl+C sends STOP and drains.
pc_missing_frames includes FC queue drops and damaged/missing USB lines; do
not add it to fc_drop_* as if they were independent losses. pc_missing_gps
is a gap in the GPS parser sequence; use iTOW to assess native epoch timing.
"""
from __future__ import annotations

import argparse
from collections import Counter, deque
import csv
from datetime import datetime
import math
from pathlib import Path
import sys
import time

VERSION = 2
SENTINEL = -(2**31)
RATE_WINDOW_US = 2000000
SOURCE_STALE_S = 1.0
STAT_STALE_S = 3.0
PAYLOAD_FIELDS = {
    "GPS": ["gps_itow_ms", "gps_alt_msl_mm", "gps_vz_up_mm_s", "gps_vn_mm_s",
            "gps_ve_mm_s", "gps_hacc_mm", "gps_vacc_mm", "gps_sacc_mm_s",
            "gps_fix", "gps_sats", "gps_valid_flags", "gps_interval_ms",
            "gps_parsed_ms", "gps_uart_baud", "gps_checksum_errors", "gps_uart_bytes",
            "gps_protocol", "gps_pdop100", "gps_hdop100", "gps_lat_e7", "gps_lon_e7",
            "gps_position_valid", "gps_velocity_valid", "gps_altitude_valid",
            "gps_z_relative_mm", "gps_home_ready", "gps_sample_qualified", "gps_measurement_start_us"],
    "LASER": ["laser_distance_mm", "laser_quality", "laser_healthy",
              "laser_driver_ms", "laser_capture_age_ms"],
    "IMU": ["imu_fx_um_s2", "imu_fy_um_s2", "imu_fz_um_s2", "imu_gx_urad_s",
            "imu_gy_urad_s", "imu_gz_urad_s", "imu_raw_healthy", "imu_driver_us32",
            "imu_read_dt_us", "imu_read_index"],
    "STAT": ["fc_gps_records", "fc_laser_records", "fc_imu_records", "fc_imu_reads",
             "fc_imu_missed_periods", "fc_imu_max_dt_us", "fc_queue_depth", "fc_queue_peak",
             "fc_drop_gps", "fc_drop_laser", "fc_drop_imu", "fc_drop_stat",
             "fc_format_errors", "fc_usb_bytes", "fc_gps_baud", "fc_gps_config_phase",
             "fc_gps_protocol", "fc_gps_age_ms", "fc_laser_age_ms", "fc_imu_initialized",
             "fc_loop_max_gap_us", "fc_gps_checksum_errors", "fc_gps_uart_bytes", "fc_recording", "fc_drop_home"],
    "CONFIG": ["schema_version", "serial_baud", "gps_target_baud", "gps_target_period_ms",
               "imu_read_period_us", "imu_log_period_us", "laser_expected_hz", "fc_queue_capacity",
               "imu_driver_filtered", "imu_acc_lpf_millihz", "imu_gyro_lpf_millihz",
               "imu_roll_mount_millideg", "imu_pitch_mount_millideg", "imu_initialized",
               "config_mode", "config_measurement_start_us"],
    "HOME": ["home_mode", "home_phase", "home_ready", "home_progress", "home_nav_flags",
             "home_h0_msl_mm", "home_measurement_start_us", "home_gps_fix", "home_gps_sats",
             "home_gps_hacc_mm", "home_gps_vacc_mm", "home_gps_sacc_mm_s", "home_gps_age_ms",
             "home_gps_qualified", "home_imu_raw_healthy", "home_stationary", "home_wait_reasons",
             "home_gps_z_relative_mm"],
}
DERIVED_FIELDS = ["gps_z_msl_m", "gps_vz_up_mps", "gps_vn_mps", "gps_ve_mps",
                  "gps_hacc_m", "gps_vacc_m", "gps_sacc_mps", "laser_slant_m",
                  "imu_fx_mps2", "imu_fy_mps2", "imu_fz_mps2",
                  "imu_gx_rad_s", "imu_gy_rad_s", "imu_gz_rad_s", "gps_z_relative_m",
                  "home_h0_msl_m", "home_gps_z_relative_m"]
CSV_FIELDS = ["pc_time_iso", "pc_elapsed_s", "session", "record_type", "tx_seq", "time_us",
              "source_seq", "pc_missing_frames", "pc_missing_gps", "pc_missing_laser",
              "pc_missing_imu", "pc_crc_errors", "pc_malformed", "pc_duplicates",
              "mode", "measurement_phase", "measurement_time_s"]
for _fields in PAYLOAD_FIELDS.values():
    CSV_FIELDS.extend(_fields)
CSV_FIELDS.extend(DERIVED_FIELDS)


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class ProtocolError(ValueError):
    pass


class ChecksumError(ProtocolError):
    pass


def decode_record(raw: bytes) -> dict:
    """Strict decoder; no use of PC arrival time to replace sensor time."""
    line = raw.rstrip(b"\r\n")
    try:
        payload, checksum = line.rsplit(b"*", 1)
        if len(checksum) != 4:
            raise ProtocolError("missing four-digit CRC")
        expected = int(checksum, 16)
    except (ValueError, TypeError) as exc:
        raise ProtocolError("invalid checksum field") from exc
    if crc16(payload) != expected:
        raise ChecksumError("CRC mismatch")
    try:
        values = payload.decode("ascii").split(",")
        kind = values[0]
        fields = PAYLOAD_FIELDS[kind]
        if len(values) != len(fields) + 4:
            raise ProtocolError(f"{kind}: wrong field count")
        integers = [int(value) for value in values[1:]]
    except (UnicodeDecodeError, KeyError, ValueError) as exc:
        raise ProtocolError("invalid type/number/field count") from exc
    sequence, stamp, source = integers[:3]
    if not 0 <= sequence <= 0xFFFFFFFF or not 0 <= stamp < 2**64 or not 0 <= source <= 0xFFFFFFFF:
        raise ProtocolError("invalid sequence/timestamp")
    row = dict(zip(fields, integers[3:]))
    row.update(record_type=kind, tx_seq=sequence, time_us=stamp, source_seq=source)
    if kind == "CONFIG" and row["schema_version"] != VERSION:
        raise ProtocolError(f"unsupported schema {row['schema_version']}")
    if kind == "CONFIG" and row["config_mode"] not in (0, 1):
        raise ProtocolError("invalid mode")
    scale_fields = {
        "GPS": [("gps_alt_msl_mm", "gps_z_msl_m", 1000), ("gps_vz_up_mm_s", "gps_vz_up_mps", 1000),
                ("gps_vn_mm_s", "gps_vn_mps", 1000), ("gps_ve_mm_s", "gps_ve_mps", 1000),
                ("gps_hacc_mm", "gps_hacc_m", 1000), ("gps_vacc_mm", "gps_vacc_m", 1000),
                ("gps_sacc_mm_s", "gps_sacc_mps", 1000),
                ("gps_z_relative_mm", "gps_z_relative_m", 1000)],
        "LASER": [("laser_distance_mm", "laser_slant_m", 1000)],
        "IMU": [(f"imu_f{axis}_um_s2", f"imu_f{axis}_mps2", 1000000) for axis in "xyz"]
               + [(f"imu_g{axis}_urad_s", f"imu_g{axis}_rad_s", 1000000) for axis in "xyz"],
        "HOME": [("home_h0_msl_mm", "home_h0_msl_m", 1000),
                 ("home_gps_z_relative_mm", "home_gps_z_relative_m", 1000)],
    }
    for original, target, scale in scale_fields.get(kind, []):
        optional = kind == "IMU" or original in ("gps_z_relative_mm", "home_h0_msl_mm", "home_gps_z_relative_mm")
        row[target] = "" if optional and row[original] == SENTINEL else row[original] / scale
        if kind in ("GPS", "HOME") and optional and row[original] == SENTINEL:
            row[original] = ""  # no origin/valid sample yet, not a huge negative height
    return row


class Tracker:
    def __init__(self):
        self.counts = Counter()
        self.missing = Counter()
        self.last_tx = None
        self.last_source = {}
        self.times = {kind: deque(maxlen=501) for kind in ("GPS", "LASER", "IMU")}
        self.max_gap_us = Counter()
        self.last_itow = None
        self.gps_epoch_intervals = deque(maxlen=100)
        self.session = 0
        self.last_stat = {}
        self.last_gps = {}
        self.last_home = {}
        self.mode = None
        self.home_ready = False
        self.measurement_start_us = None
        self.latest_time_us = 0
        self.last_packet_pc = None
        self.imu_reads = deque(maxlen=501)

    def accept(self, row: dict) -> bool:
        kind, seq, source = row["record_type"], row["tx_seq"], row["source_seq"]
        if kind == "CONFIG":
            self.session += 1
            self.last_tx = None
            self.last_source.clear()
            for times in self.times.values():
                times.clear()
            self.last_itow = None
            self.gps_epoch_intervals.clear()
            self.last_gps = {}
            self.last_home = {}
            self.last_stat = {}
            self.imu_reads.clear()
            self.mode = "indoor" if row["config_mode"] == 0 else "gps"
            self.home_ready = False
            self.measurement_start_us = None
            self.latest_time_us = row["time_us"]
        elif not self.session:
            return False  # ignore tail of a previous capture before fresh CONFIG
        if self.last_tx is not None:
            delta = (seq - self.last_tx) & 0xFFFFFFFF
            if delta == 0 or delta > 0x7FFFFFFF:
                self.counts["duplicates"] += 1
                return False
            self.missing["frames"] += delta - 1
        self.last_tx = seq
        previous = self.last_source.get(kind)
        if previous is not None:
            delta = (source - previous) & 0xFFFFFFFF
            if 0 < delta <= 0x7FFFFFFF:
                self.missing[kind] += delta - 1
        self.last_source[kind] = source
        self.counts[kind] += 1
        self.latest_time_us = max(self.latest_time_us, row["time_us"])
        self.last_packet_pc = time.perf_counter()
        if kind in self.times:
            times = self.times[kind]
            if times:
                dt = row["time_us"] - times[-1]
                if dt > 0:
                    self.max_gap_us[kind] = max(self.max_gap_us[kind], dt)
            times.append(row["time_us"])
        if kind == "IMU":
            self.imu_reads.append((row["time_us"], row["imu_read_index"]))
        if kind == "GPS":
            self.last_gps = row.copy()
            itow = row["gps_itow_ms"]
            if self.last_itow is not None:
                dt = (itow - self.last_itow) % 604800000
                if 0 < dt < 10000:
                    self.gps_epoch_intervals.append(dt)
            self.last_itow = itow
        if kind == "STAT":
            self.last_stat = row.copy()
        start = 0
        if kind == "CONFIG":
            start = row["config_measurement_start_us"]
        elif kind == "HOME":
            self.last_home = row.copy()
            self.home_ready = bool(row["home_ready"])
            start = row["home_measurement_start_us"]
        elif kind == "GPS" and row["gps_home_ready"]:
            self.home_ready = True
            start = row["gps_measurement_start_us"]
        if start and self.measurement_start_us is None:
            self.measurement_start_us = start
        measuring = self.measurement_start_us is not None and row["time_us"] >= self.measurement_start_us
        row.update(mode=self.mode, measurement_phase="MEASURE" if measuring else "WAIT_HOME",
                   measurement_time_s=f"{(row['time_us']-self.measurement_start_us)/1e6:.6f}" if measuring else "")
        row.update(session=self.session, pc_missing_frames=self.missing["frames"],
                   pc_missing_gps=self.missing["GPS"], pc_missing_laser=self.missing["LASER"],
                   pc_missing_imu=self.missing["IMU"], pc_crc_errors=self.counts["crc_errors"],
                   pc_malformed=self.counts["malformed"], pc_duplicates=self.counts["duplicates"])
        return True

    def age(self, stamp) -> float:
        """Age within received FC data, plus silence of the entire USB stream.

        This is a freshness check, not a measurement of one-way USB latency.
        """
        if stamp is None or self.last_packet_pc is None:
            return math.inf
        return (max(0, self.latest_time_us - stamp) / 1e6 +
                max(0.0, time.perf_counter() - self.last_packet_pc))

    def source_age(self, kind: str) -> float:
        times = self.times[kind]
        return self.age(times[-1] if times else None)

    def rate(self, kind: str) -> float:
        times = self.times[kind]
        if len(times) < 2 or self.source_age(kind) > SOURCE_STALE_S:
            return 0.0
        # Anchor to the latest received FC time, not this source's last sample.
        window = [t for t in times if t >= self.latest_time_us - RATE_WINDOW_US]
        dt = window[-1] - window[0] if len(window) > 1 else 0
        return (len(window) - 1) * 1e6 / dt if dt > 0 else 0.0

    def imu_read_rate(self) -> float:
        if self.source_age("IMU") > SOURCE_STALE_S:
            return 0.0
        window = [(stamp, index) for stamp, index in self.imu_reads
                  if stamp >= self.latest_time_us - RATE_WINDOW_US]
        if len(window) < 2:
            return 0.0
        dt = window[-1][0] - window[0][0]
        reads = (window[-1][1] - window[0][1]) & 0xFFFFFFFF
        return reads * 1e6 / dt if dt > 0 and reads <= 0x7FFFFFFF else 0.0

    def stream_text(self, kind: str) -> str:
        age = self.source_age(kind)
        if not math.isfinite(age):
            return f"{kind} WAIT"
        if age > SOURCE_STALE_S:
            return f"{kind} STALE(age={age:.2f}s)"
        if kind == "IMU":
            return f"IMU log={self.rate(kind):.1f}Hz read={self.imu_read_rate():.1f}Hz"
        return f"{kind} {self.rate(kind):.1f} Hz"

    def report(self) -> str:
        epoch_rate = (1000 * len(self.gps_epoch_intervals) / sum(self.gps_epoch_intervals)
                      if self.gps_epoch_intervals and self.source_age("GPS") <= SOURCE_STALE_S else 0)
        stat = self.last_stat
        drops = sum(stat.get(f"fc_drop_{name}", 0) for name in ("gps", "laser", "imu", "stat", "home"))
        stat_age = self.age(stat.get("time_us"))
        stat_fresh = bool(stat) and stat_age <= STAT_STALE_S
        drop_text = str(drops) if stat_fresh else f"STALE(last={drops})" if stat else "?"
        stat_text = f"{stat_age:.2f}s" if stat else "?"
        missed_text = str(stat["fc_imu_missed_periods"]) if stat_fresh else "?"
        gps_age_text = str(stat["fc_gps_age_ms"]) if stat_fresh else "STALE" if stat else "?"
        home = self.last_home
        use_gps = self.last_gps.get("time_us", -1) >= home.get("time_us", -1)
        fix = self.last_gps.get("gps_fix", "?") if use_gps else home.get("home_gps_fix", "?")
        sats = self.last_gps.get("gps_sats", "?") if use_gps else home.get("home_gps_sats", "?")
        fix_text = {0: "NONE", 1: "DR", 2: "2D", 3: "3D", 4: "GNSS+DR"}.get(fix, str(fix))
        qualified = self.last_gps.get("gps_sample_qualified", 0) if use_gps else home.get("home_gps_qualified", 0)
        z = self.last_gps.get("gps_z_relative_m", "") if use_gps else home.get("home_gps_z_relative_m", "")
        if self.mode == "indoor":
            home_text = "N/A"
        elif self.home_ready:
            home_text = "READY"
        else:
            labels = ("IMU", "PVT", "FIX", "SATS", "AGE", "ACCURACY", "STILL", "WINDOW")
            reasons = home.get("home_wait_reasons", 0)
            detail = "+".join(name for bit, name in enumerate(labels) if reasons & (1 << bit))
            home_text = f"WAIT {home.get('home_progress', 0)}%" + (f" ({detail})" if detail else "")
        z_text = ("N/A" if self.mode == "indoor" else
                  f"{z:.3f}m" if self.home_ready and qualified and z != "" else "INVALID")
        if self.mode != "indoor" and self.age((self.last_gps if use_gps else home).get("time_us")) > STAT_STALE_S:
            fix_text = "STALE"
            sats = "?"
            z_text = "STALE"
        return (f"MODE={(self.mode or '?').upper()} SAT={sats} FIX={fix_text} HOME={home_text} "
                f"Z_REL={z_text} | {self.stream_text('GPS')} (iTOW {epoch_rate:.1f}) | "
                f"{self.stream_text('LASER')} | {self.stream_text('IMU')} | "
                f"FC drop={drop_text} missed={missed_text} STAT age={stat_text} | missing={self.missing['frames']} | "
                f"CRC={self.counts['crc_errors']} bad={self.counts['malformed']} | "
                f"GPS age={gps_age_text} ms "
                f"baud={stat.get('fc_gps_baud', '?')}")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="GPS + laser + IMU wired characterization logger")
    parser.add_argument("--port", required=True, help="STM32 USB COM port, e.g. COM4")
    parser.add_argument("--baud", type=int, default=230400)
    parser.add_argument("--mode", choices=("indoor", "gps"), default="gps",
                        help="indoor: IMU/laser immediately; gps: wait for Home then zero relative Z")
    parser.add_argument("--output-dir", type=Path, default=Path("Data"))
    parser.add_argument("--duration", type=float, default=600.0,
                        help="Measurement seconds AFTER Home Ready (GPS) or CONFIG (indoor); 0 = until Ctrl+C")
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration < 0 or args.baud <= 0:
        parser.error("duration must be finite and >=0; baud >0")
    return args


def output_path(directory: Path) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    name = f"GPS_ZVZ_{datetime.now():%Y%m%d_%H%M%S}"
    path = directory / f"{name}.csv"
    suffix = 1
    while path.exists():
        path = directory / f"{name}_{suffix:02d}.csv"
        suffix += 1
    return path


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        import serial
    except ImportError:
        print("Chua co pyserial. Chay: python -m pip install pyserial", file=sys.stderr)
        return 1
    tracker = Tracker()
    path = None
    csv_file = writer = None
    started = None
    measurement_started = None
    stopping = False
    stop_requested = 0.0
    next_start = next_report = next_flush = 0.0
    wait_report = time.perf_counter() + 5.0
    pending = bytearray()
    exit_code = 0
    print(f"Mode: {args.mode.upper()} | Port: {args.port} | Baud: {args.baud} | Folder: {args.output_dir.resolve()}")
    print("Giu drone yen ~5 giay de IMU calib. Cho CONFIG moi; Ctrl+C de dung.")
    print("CSV co cac dong nguon rieng va phase WAIT_HOME/MEASURE; dung time_us de can thoi gian.")
    if args.mode == "gps":
        print("GPS: de yen tren nen, cho HOME READY. Chi sau do moi tinh duration va nang-ha.")
    else:
        print("INDOOR: ghi IMU/laser ngay, HOME=N/A, khong cho GPS.")
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1, write_timeout=0.5,
                           rtscts=False, dsrdtr=False) as ser:
            ser.reset_input_buffer()
            while True:
                try:
                    now = time.perf_counter()
                    if started is None and now >= next_start:
                        ser.write(f"START {args.mode.upper()}\n".encode("ascii"))
                        next_start = now + 1.0
                    measured_fc = ((tracker.latest_time_us - tracker.measurement_start_us) / 1e6
                                   if tracker.measurement_start_us is not None else 0)
                    duration_done = (measurement_started is not None and args.duration and
                                     (measured_fc >= args.duration or now - measurement_started >= args.duration))
                    if duration_done and not stopping:
                        ser.write(b"STOP\n")
                        stopping, stop_requested = True, now
                    chunk = ser.read(min(max(ser.in_waiting, 1), 8192))
                    if chunk:
                        pending.extend(chunk)
                    stopped = False
                    while b"\n" in pending:
                        line, _, tail = pending.partition(b"\n")
                        pending = bytearray(tail)
                        if not line:
                            continue
                        if line.startswith(b"#"):
                            if stopping and line.rstrip() == b"#STOPPED":
                                stopped = True
                            continue
                        try:
                            row = decode_record(bytes(line))
                        except ChecksumError:
                            tracker.counts["crc_errors"] += 1
                            continue
                        except ProtocolError:
                            tracker.counts["malformed"] += 1
                            continue
                        if not tracker.accept(row):
                            continue
                        now = time.perf_counter()
                        if started is None:
                            started = now
                            path = output_path(args.output_dir)
                            csv_file = path.open("x", newline="", encoding="utf-8", buffering=65536)
                            writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
                            writer.writeheader()
                            next_report, next_flush = now + 2.0, now + 1.0
                            print(f"[START] {path.resolve()}")
                        row.update(pc_time_iso=datetime.now().isoformat(timespec="milliseconds"),
                                   pc_elapsed_s=f"{now-started:.6f}")
                        writer.writerow(row)
                        if row["record_type"] == "CONFIG":
                            measurement_started = None
                            print(f"[CONFIG] GPS target={row['gps_target_baud']} baud / "
                                  f"{row['gps_target_period_ms']} ms; "
                                  f"IMU read={row['imu_read_period_us']} us, "
                                  f"log={row['imu_log_period_us']} us")
                            if not row["imu_initialized"]:
                                print("[ERROR] IMU init failed; GPS/laser are still recorded.", file=sys.stderr)
                        if measurement_started is None and tracker.measurement_start_us is not None:
                            measurement_started = now
                            if tracker.mode == "gps":
                                print("[MEASURE] HOME READY: da chot GPS Z tuong doi = 0 m. Bat dau tinh duration.")
                            else:
                                print("[MEASURE] INDOOR: bat dau tinh duration; HOME=N/A.")
                    if len(pending) > 4096:
                        tracker.counts["malformed"] += 1
                        pending.clear()
                    now = time.perf_counter()
                    if csv_file and now >= next_flush:
                        csv_file.flush()
                        next_flush = now + 1.0
                    if started is not None and now >= next_report:
                        print("[RATE] " + tracker.report())
                        next_report = now + 2.0
                    if started is None and now >= wait_report:
                        print("[WAIT] Chua co CONFIG GPSV2; doi IMU calib / kiem tra cong COM va thay DU HAI file moi.")
                        wait_report = now + 5.0
                    if stopped or (stopping and now - stop_requested >= 2.0):
                        if not stopped:
                            print("[STOP] No STOP acknowledgement; saved all received complete rows.")
                        break
                except KeyboardInterrupt:
                    if started is None or stopping:
                        ser.write(b"STOP\n")
                        break
                    print("\n[STOP] Draining buffered data...")
                    ser.write(b"STOP\n")
                    stopping, stop_requested = True, time.perf_counter()
    except serial.SerialException as exc:
        print(f"[ERROR] Serial: {exc}", file=sys.stderr)
        exit_code = 2
    except OSError as exc:
        print(f"[ERROR] File/port: {exc}", file=sys.stderr)
        exit_code = 3
    finally:
        if csv_file is not None:
            csv_file.flush()
            csv_file.close()
    print("[DONE] " + tracker.report())
    print("[ROWS] " + ", ".join(f"{kind}={tracker.counts[kind]}" for kind in PAYLOAD_FIELDS))
    print("[MAX GAP ms] " + ", ".join(f"{kind}={tracker.max_gap_us[kind]/1000:.1f}" for kind in tracker.times))
    if path is not None:
        print(f"[FILE] {path.resolve()}")
    else:
        print("Chua nhan CONFIG GPSV2 hop le; chua tao CSV. Kiem tra main test va cong COM.")
    if args.mode == "gps" and tracker.measurement_start_us is None:
        print("[WAIT_HOME] Chua bat dau bai do GPS: chua dat HOME READY.")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
