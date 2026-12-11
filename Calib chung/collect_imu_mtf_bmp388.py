#!/usr/bin/env python3
"""Record the companion main.cpp's post-driver data into project_root/data/.

Run from the project root:
    python tools/collect_imu_mtf_bmp388.py --port COM4
Requires pyserial (the same package used by the previous BMP logger).
Ctrl+C stops; --duration 600 optionally records 600 seconds from first sample.
Default is continuous recording. The board keeps its driver calibration/filter
settings; only binary streaming is started/stopped by this program.

One CSV holds asynchronous IMU/BMP/MTF rows and one STATS row per second.
Blank columns belong to a different sensor; never forward-fill them for noise
analysis. IMU force includes gravity and is POST-PT1. There is no EKF output.

time_us: IMU driver's pre-read micros; BMP/MTF update() return time.
call_start_us/call_end_us: bracket the original driver call.
driver_time_ms: original BMP/MTF publication timestamp (1 ms resolution).
These are host-MCU timestamps, NOT exact internal conversion timestamps.
Laser valid reproduces rangeHealthy; range_quality is retained separately.
IMU rate is a driver read rate, not a DRDY-verified conversion rate.

CRC and sequence gaps detect serial/logging loss. MCU dropped_* counters mean
TX queue overflow. The unchanged MTF driver cannot count intermediate range
packets overwritten within one update() call; the logger cannot certify zero
UART packet loss from this interface alone.
"""

from __future__ import annotations

import argparse
import binascii
import csv
import math
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

MAGIC = b"\xa5\x5a"
HEADER = struct.Struct("<BBHI")
CONFIG = struct.Struct("<IQ4I3H8B3f")
COMMON = struct.Struct("<IQQQIIB")
IMU_VALUES = struct.Struct("<6f")
BMP_VALUES = struct.Struct("<4f")
MTF_VALUES = struct.Struct("<IfB")
STATS = struct.Struct("<Q16I")
SIZES = {1: CONFIG.size, 2: COMMON.size + IMU_VALUES.size,
         3: COMMON.size + BMP_VALUES.size, 4: COMMON.size + MTF_VALUES.size,
         5: STATS.size}
NAMES = {2: "IMU", 3: "BMP", 4: "MTF"}
CONFIG_KEYS = (
    "session", "uptime_us", "baud", "imu_period_us", "bmp_poll_ms",
    "bmp_odr_millihz", "bmp_pressure_osr", "bmp_temperature_osr", "bmp_iir",
    "bmp_mode", "bmp_osr_reg", "bmp_odr_reg", "bmp_config_reg", "bmp_error_reg",
    "initialized_mask", "config_read_ok", "streaming", "ground_pressure_hpa",
    "imu_accel_pt1_hz", "imu_gyro_pt1_hz",
)
CONFIG_COLUMNS = (
    "session", "bmp_pressure_osr", "bmp_temperature_osr", "bmp_iir", "bmp_odr_hz",
    "bmp_mode", "bmp_osr_reg", "bmp_odr_reg", "bmp_config_reg", "bmp_error_reg",
    "config_read_ok", "initialized_mask", "imu_period_us", "bmp_poll_ms",
    "imu_accel_pt1_hz", "imu_gyro_pt1_hz",
)
SENSOR_FIELDS = {
    2: ("force_x_mps2", "force_y_mps2", "force_z_mps2",
        "gyro_x_rads", "gyro_y_rads", "gyro_z_rads"),
    3: ("pressure_hpa", "temperature_c", "altitude_cm", "ground_pressure_hpa"),
    4: ("range_mm", "range_height_cm", "range_quality"),
}
STATS_COLUMNS = tuple(
    f"{prefix}_{sensor}" for prefix in ("samples", "dropped", "invalid", "max_call_us")
    for sensor in ("imu", "bmp", "mtf")
) + ("missed_imu_slots", "queue_high_water_bytes", "bmp_read_fail_total",
     "tx_dropped_frames")
CSV_FIELDS = (
    "pc_time_iso", "pc_elapsed_s", "sensor", "frame_sequence", "sequence",
    "time_us", "device_elapsed_s", "dt_us", "timestamp_kind",
    "call_start_us", "call_end_us", "driver_call_us", "driver_time_ms", "valid",
    *SENSOR_FIELDS[2], *SENSOR_FIELDS[3], *SENSOR_FIELDS[4],
    *CONFIG_COLUMNS, *STATS_COLUMNS,
)


class FrameParser:
    """Incremental parser; survives partial reads, junk, and corrupt frames."""

    def __init__(self):
        self.buffer = bytearray()
        self.crc_errors = 0
        self.discarded_bytes = 0

    def feed(self, chunk):
        self.buffer.extend(chunk)
        while True:
            position = self.buffer.find(MAGIC)
            if position < 0:
                keep = 1 if self.buffer.endswith(MAGIC[:1]) else 0
                discard = len(self.buffer) - keep
                self.discarded_bytes += discard
                del self.buffer[:discard]
                return
            if position:
                self.discarded_bytes += position
                del self.buffer[:position]
            if len(self.buffer) < 10:
                return
            version, kind, length, sequence = HEADER.unpack_from(self.buffer, 2)
            if version != 1 or SIZES.get(kind) != length:
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            total = 12 + length
            if len(self.buffer) < total:
                return
            expected = struct.unpack_from("<H", self.buffer, total - 2)[0]
            actual = binascii.crc_hqx(self.buffer[2:total - 2], 0xFFFF)
            if actual != expected:
                self.crc_errors += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            payload = bytes(self.buffer[10:total - 2])
            del self.buffer[:total]
            yield kind, sequence, payload


def arguments(argv=None):
    p = argparse.ArgumentParser(description="IMU + MTF laser + BMP388 driver logger")
    p.add_argument("--port", required=True, help="COM port, e.g. COM4")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--output-dir", type=Path,
                   default=Path(__file__).resolve().parents[1] / "data")
    p.add_argument("--duration", type=float, default=0,
                   help="Seconds from first sample; 0 = until Ctrl+C")
    p.add_argument("--startup-timeout", type=float, default=30,
                   help="Seconds allowed for driver calibration / start handshake")
    a = p.parse_args(argv)
    if a.baud <= 0 or not math.isfinite(a.duration) or a.duration < 0:
        p.error("baud must be positive and duration must be finite and >= 0")
    if not math.isfinite(a.startup_timeout) or a.startup_timeout <= 0:
        p.error("startup-timeout must be positive and finite")
    return a


def decode_config(payload):
    c = dict(zip(CONFIG_KEYS, CONFIG.unpack(payload)))
    c["bmp_odr_hz"] = c["bmp_odr_millihz"] / 1000
    return c


def config_signature(c):
    return tuple(c[k] for k in ("session", "config_read_ok", "bmp_pressure_osr",
                               "bmp_temperature_osr", "bmp_iir", "bmp_odr_millihz",
                               "bmp_mode", "imu_period_us", "bmp_poll_ms",
                               "imu_accel_pt1_hz", "imu_gyro_pt1_hz"))


def filename_stem(c, now=None):
    stamp = (now or datetime.now()).strftime("%Y%m%d_%H%M%S")
    if c["config_read_ok"]:
        p, t, iir = c["bmp_pressure_osr"], c["bmp_temperature_osr"], c["bmp_iir"]
        odr = f"{c['bmp_odr_hz']:g}"
        settings = f"P{p}_T{t}_IIR{iir}_ODR{odr}Hz"
    else:
        settings = "BMP_CONFIG_UNKNOWN"
    return f"IMU_MTF_BMP388_{settings}_{stamp}"


def open_csv(directory, config):
    directory.mkdir(parents=True, exist_ok=True)
    stem = filename_stem(config)
    for suffix in range(10000):
        name = stem if suffix == 0 else f"{stem}_{suffix:02d}"
        path = directory / f"{name}.csv"
        try:
            handle = path.open("x", newline="", encoding="utf-8", buffering=65536)
        except FileExistsError:
            continue
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
        writer.writeheader()
        handle.flush()
        return path, handle, writer
    raise RuntimeError("Too many existing files with the same creation time")


def sample_row(kind, payload):
    seq, stamp, start, end, driver_ms, dt, valid = COMMON.unpack_from(payload)
    if end < start or stamp > end:
        raise ValueError("invalid MCU timestamps")
    row = dict(sensor=NAMES[kind], sequence=seq, time_us=stamp, dt_us=dt,
               call_start_us=start, call_end_us=end, driver_call_us=end - start,
               driver_time_ms=driver_ms if kind != 2 else "", valid=valid,
               timestamp_kind="driver_pre_read" if kind == 2 else "driver_return")
    decoder = {2: IMU_VALUES, 3: BMP_VALUES, 4: MTF_VALUES}[kind]
    values = decoder.unpack_from(payload, COMMON.size)
    for key, value in zip(SENSOR_FIELDS[kind], values):
        # Keep invalid numbers as NaN; never replace them with plausible zeros.
        row[key] = f"{value:.9g}" if isinstance(value, float) else value
    return row


def run(args, serial_module):
    parser = FrameParser()
    config = None
    path = handle = writer = None
    first_pc = first_device = None
    start_config_us = None
    opened = time.perf_counter()
    last_request = opened - 1
    last_report = last_flush = opened
    last_frame = None
    frame_gaps = 0
    previous = {}
    received = {2: 0, 3: 0, 4: 0}
    source_gaps = {2: 0, 3: 0, 4: 0}
    rates = [0.0, 0.0, 0.0]
    previous_stats = None
    last_stats = None
    rows = 0
    transport = None
    result = 0
    print(f"Port: {args.port} | baud: {args.baud} | folder: {args.output_dir}")
    print("Keep board still for calibration. Waiting for MCU configuration...")
    try:
        transport = serial_module.Serial(port=args.port, baudrate=args.baud, timeout=0.1,
                                         write_timeout=1, rtscts=False, dsrdtr=False)
        ser = transport
        ser.reset_input_buffer()
        done = False
        while not done:
            now = time.perf_counter()
            if config is None:
                if now - opened > args.startup_timeout:
                    raise RuntimeError("No streaming CONFIG. Check COM/baud and the flashed main.cpp.")
                if now - last_request >= 1:
                    ser.write(b"S\n")  # repeated START does not reset an active session
                    last_request = now
            chunk = ser.read(min(max(ser.in_waiting, 1), 65536))
            for kind, frame_seq, payload in parser.feed(chunk):
                if kind == 1:
                    candidate = decode_config(payload)
                    if not candidate["streaming"]:
                        if config is not None:
                            raise RuntimeError("MCU stopped/reset. Current CSV was preserved; restart logger.")
                        continue
                    if config is None:
                        config = candidate
                        start_config_us = config["uptime_us"]
                        path, handle, writer = open_csv(args.output_dir, config)
                        print(f"[FILE] {path}")
                        print(f"[BMP] P x{config['bmp_pressure_osr']} | T x{config['bmp_temperature_osr']} | "
                              f"IIR {config['bmp_iir']} | ODR {config['bmp_odr_hz']:g} Hz")
                        print("[TIME] IMU: driver pre-read. BMP/laser: driver return (not conversion time).")
                        print("[RATE] IMU is driver reads; BMP/laser are observed new driver outputs.")
                        if config["baud"] != args.baud:
                            print(f"[WARN] Firmware baud={config['baud']}, command baud={args.baud}")
                        if config["initialized_mask"] != 7:
                            print(f"[WARN] Initialization mask={config['initialized_mask']} (IMU=1 BMP=2 MTF=4)")
                        if not config["config_read_ok"]:
                            print("[WARN] BMP register readback failed; filename says CONFIG_UNKNOWN.")
                        elif config["bmp_error_reg"]:
                            print(f"[WARN] BMP ERR_REG=0x{config['bmp_error_reg']:02X}; check sensor configuration.")
                    elif config_signature(candidate) != config_signature(config):
                        raise RuntimeError("MCU session/configuration changed. Current CSV preserved; restart logger.")
                if config is None:
                    continue
                if last_frame is not None:
                    gap = (frame_seq - last_frame) & 0xFFFFFFFF
                    if gap == 0 or gap > 0x80000000:
                        raise RuntimeError("MCU frame counter reset/repeated. Current CSV preserved.")
                    frame_gaps += gap - 1
                last_frame = frame_seq
                if kind == 1:
                    continue
                now = time.perf_counter()
                if kind == 5:
                    values = STATS.unpack(payload)
                    row = dict(zip(STATS_COLUMNS, values[1:]))
                    row.update(sensor="STATS", time_us=values[0])
                    last_stats = values
                    if previous_stats is None:
                        seconds = (values[0] - start_config_us) / 1e6
                        counts = values[1:4]
                    else:
                        seconds = (values[0] - previous_stats[0]) / 1e6
                        counts = [values[i] - previous_stats[i] for i in range(1, 4)]
                    if seconds > 0:
                        rates = [count / seconds for count in counts]
                    previous_stats = values
                else:
                    row = sample_row(kind, payload)
                    seq = row["sequence"]
                    if kind in previous:
                        prev_seq, prev_time = previous[kind]
                        advance = (seq - prev_seq) & 0xFFFFFFFF
                        if advance == 0 or advance > 0x80000000 or row["time_us"] < prev_time:
                            raise RuntimeError("MCU sample counter/time reset. Current CSV preserved.")
                        source_gaps[kind] += advance - 1
                    else:
                        source_gaps[kind] += max(seq - 1, 0)
                    previous[kind] = seq, row["time_us"]
                    received[kind] += 1
                    if first_pc is None:
                        first_pc = now
                        # Session origin keeps all asynchronous source times positive.
                        first_device = start_config_us
                row.update({key: config[key] for key in CONFIG_COLUMNS})
                row.update(pc_time_iso=datetime.now().isoformat(timespec="milliseconds"),
                           pc_elapsed_s=f"{now - first_pc:.6f}" if first_pc is not None else "",
                           frame_sequence=frame_seq,
                           device_elapsed_s=f"{(row['time_us'] - first_device) / 1e6:.6f}"
                           if first_device is not None else "")
                writer.writerow(row)
                rows += 1
                if args.duration and first_pc is not None and now - first_pc >= args.duration:
                    done = True
                    break
            now = time.perf_counter()
            if handle is not None and now - last_flush >= 0.25:
                handle.flush()
                last_flush = now
            if config is not None and now - last_report >= 2:
                drops = last_stats[4:7] if last_stats else (0, 0, 0)
                missed = last_stats[13] if last_stats else 0
                max_calls = last_stats[10:13] if last_stats else (0, 0, 0)
                print(f"[RATE] IMU(read)={rates[0]:.2f} | BMP={rates[1]:.2f} | LASER={rates[2]:.2f} Hz | "
                      f"MCU-drop I/B/L={drops} | RX-gap={sum(source_gaps.values())} | "
                      f"CRC={parser.crc_errors} | IMU-missed={missed} | max-call-us={max_calls}")
                if first_pc is None:
                    print("[WAIT] Configuration received, but no sensor samples yet.")
                last_report = now
    except KeyboardInterrupt:
        print("\n[STOP] Ctrl+C")
    except (OSError, RuntimeError, ValueError, serial_module.SerialException) as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        result = 1
    finally:
        if transport is not None:
            try:
                transport.write(b"X\n")
            except (OSError, serial_module.SerialException):
                pass
            finally:
                transport.close()
        if handle is not None:
            handle.flush()
            handle.close()
        if path is not None:
            print(f"[SAVED] {path}")
            print(f"[TOTAL] IMU={received[2]} BMP={received[3]} LASER={received[4]} | rows={rows}")
            print(f"[CHECK] sample-gaps I/B/L={tuple(source_gaps.values())} | "
                  f"frame-gaps={frame_gaps} | CRC-errors={parser.crc_errors}")
            if last_stats:
                print(f"[MCU] dropped I/B/L={last_stats[4:7]} | IMU-missed={last_stats[13]} | "
                      f"queue-high={last_stats[14]}/8192 bytes | BMP-read-fails={last_stats[15]}")
        else:
            print("No streaming configuration received; no CSV created.")
    return result


def main(argv=None):
    args = arguments(argv)
    try:
        import serial
    except ImportError:
        print("Missing pyserial. Install it with: python -m pip install pyserial", file=sys.stderr)
        return 2
    return run(args, serial)


if __name__ == "__main__":
    raise SystemExit(main())
