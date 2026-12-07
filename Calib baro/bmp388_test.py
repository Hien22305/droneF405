#!/usr/bin/env python3
"""BMP388 10-minute characterization logger.

- Clears old serial data when launched.
- Waits for the first valid fresh DATA sample.
- Starts the 10-minute timer at that first sample.
- Saves every valid sample immediately to CSV and flushes it.
- Automatically stops after 600 s by default.
- Ctrl+C can stop early.
"""


from __future__ import annotations

import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
    from serial import SerialException
except ImportError:
    print("ERROR: Chua cai pyserial. Chay: pip install pyserial", file=sys.stderr)
    raise SystemExit(1)


CSV_FIELDS = [
    "pc_time_iso", "pc_time_s", "index", "time_us", "dt_us",
    "pressure_hpa", "temperature_c", "altitude_cm", "status", "new_sample",
    "osr_x", "iir_coef", "odr_hz", "ground_pressure_hpa",
    "mtf_height_cm", "mtf_range_quality", "mtf_range_age_ms", "mtf_fresh",
]


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="BMP388 10-minute serial logger")
    p.add_argument("--port", required=True, help="Serial port, e.g. COM4")
    p.add_argument("--baud", type=int, default=230400)
    p.add_argument("--output-dir", default="bmp388_logs")
    p.add_argument("--duration", type=float, default=600.0,
                   help="Recording duration in seconds (default: 600)")
    return p.parse_args()


def clean_name(s: str) -> str:
    allowed = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-"
    return "".join(ch for ch in s if ch in allowed) or "unknown"


def make_output_path(output_dir: Path, osr: str, iir: str) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return output_dir / f"BMP388_OSR{clean_name(osr)}_IIR{clean_name(iir)}_{stamp}.csv"


def parse_config(line: str, osr: str, iir: str, odr: str):
    for part in line.split(",")[1:]:
        if "=" not in part:
            continue
        key, value = [x.strip() for x in part.split("=", 1)]
        if key == "osr_x":
            osr = value
        elif key == "iir_coef":
            iir = value
        elif key == "odr_hz":
            odr = value
    return osr, iir, odr


def main() -> int:
    args = parse_args()
    if args.duration <= 0:
        print("ERROR: duration phai > 0", file=sys.stderr)
        return 1

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    config_osr = ""
    config_iir = ""
    config_odr = ""
    ground_pressure = ""

    output_path = None
    csv_file = None
    writer = None

    sample_count = 0
    invalid_count = 0
    start_time = None
    report_time = None
    report_count = 0

    print("============================================================")
    print("BMP388 CHARACTERIZATION LOGGER")
    print("============================================================")
    print(f"Port       : {args.port}")
    print(f"Baud       : {args.baud}")
    print(f"Duration   : {args.duration:.1f} s")
    print(f"Output dir : {output_dir}")
    print("------------------------------------------------------------")
    print("Khoi dong logger -> xoa du lieu cu tren COM -> cho DATA moi.")
    print("10 phut bat dau tinh tu DATA hop le dau tien.")
    print("CSV duoc luu va flush lien tuc trong luc do.")
    print("============================================================")

    try:
        with serial.Serial(
            port=args.port,
            baudrate=args.baud,
            timeout=1,
            write_timeout=1,
            rtscts=False,
            dsrdtr=False,
        ) as ser:
            time.sleep(0.5)
            ser.reset_input_buffer()
            print("[WAIT] Waiting for fresh BMP388 DATA sample...")

            while True:
                raw = ser.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if line.startswith("#"):
                    print(line)
                    continue

                if line.startswith("CONFIG,"):
                    config_osr, config_iir, config_odr = parse_config(
                        line, config_osr, config_iir, config_odr
                    )
                    print(
                        f"[CONFIG] OSR={config_osr}x  "
                        f"IIR={config_iir}  ODR={config_odr}Hz"
                    )
                    continue

                if line.startswith("CALIB_DONE,"):
                    token = line.split("ground_pressure_hpa=", 1)
                    if len(token) == 2:
                        ground_pressure = token[1].strip()
                    print(f"[CALIB] Ground pressure = {ground_pressure} hPa")
                    continue

                if line.startswith("ERROR,"):
                    print(f"[ERROR] {line}", file=sys.stderr)
                    continue

                if not line.startswith("DATA,"):
                    continue

                values = line.split(",")
                if len(values) != 17:
                    invalid_count += 1
                    print(f"[WARN] Bỏ DATA lỗi ({len(values)} cột, cần 17): {line}")
                    continue

                # DATA contains config too, so use it as fallback if CONFIG was missed.
                config_osr = config_osr or values[9]
                config_iir = config_iir or values[10]
                config_odr = config_odr or values[11]
                ground_pressure = ground_pressure or values[12]

                now = time.perf_counter()

                # First valid sample = START of the requested 10-minute recording.
                if start_time is None:
                    start_time = now
                    report_time = now
                    report_count = 0

                    output_path = make_output_path(
                        output_dir, config_osr, config_iir
                    )
                    csv_file = output_path.open(
                        "w", newline="", encoding="utf-8", buffering=1
                    )
                    writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
                    writer.writeheader()
                    csv_file.flush()

                    print("------------------------------------------------------------")
                    print("[START] First valid DATA received.")
                    print("[START] 10-minute recording started.")
                    print(
                        f"[CONFIG] OSR={config_osr}x  "
                        f"IIR={config_iir}  ODR={config_odr}Hz"
                    )
                    print(f"[FILE] {output_path}")
                    print("------------------------------------------------------------")

                elapsed = now - start_time
                row = {
                    "pc_time_iso": datetime.now().isoformat(timespec="milliseconds"),
                    "pc_time_s": f"{elapsed:.6f}",
                    "index": values[1],
                    "time_us": values[2],
                    "dt_us": values[3],
                    "pressure_hpa": values[4],
                    "temperature_c": values[5],
                    "altitude_cm": values[6],
                    "status": values[7],
                    "new_sample": values[8],
                    "osr_x": values[9],
                    "iir_coef": values[10],
                    "odr_hz": values[11],
                    "ground_pressure_hpa": values[12],
                    "mtf_height_cm": values[13],
                    "mtf_range_quality": values[14],
                    "mtf_range_age_ms": values[15],
                    "mtf_fresh": values[16],
                }

                writer.writerow(row)
                csv_file.flush()
                sample_count += 1
                report_count += 1

                if report_time is not None and now - report_time >= 2.0:
                    dt_report = now - report_time
                    rate = report_count / dt_report if dt_report > 0 else 0.0
                    print(
                        f"[RATE] {rate:6.2f} Hz | samples={sample_count:5d} | "
                        f"elapsed={elapsed:7.1f}s | P={values[4]} hPa | "
                        f"T={values[5]} °C | Alt={values[6]} cm"
                    )
                    report_time = now
                    report_count = 0

                if elapsed >= args.duration:
                    print("------------------------------------------------------------")
                    print("[DONE] 10-minute test completed automatically.")
                    print("------------------------------------------------------------")
                    break

    except KeyboardInterrupt:
        print("\n[STOP] Test stopped manually by Ctrl+C.")
    except SerialException as exc:
        print(f"[ERROR] Serial error: {exc}", file=sys.stderr)
        return 2
    finally:
        if csv_file is not None:
            try:
                csv_file.flush()
                csv_file.close()
            except Exception:
                pass

    print("============================================================")
    print("BMP388 TEST FINISHED")
    print("============================================================")
    if output_path is not None:
        print(f"CSV      : {output_path}")
        print(f"Samples  : {sample_count}")
        print(f"Invalid  : {invalid_count}")
        if start_time is not None:
            print(f"Duration : {time.perf_counter() - start_time:.2f} s")
        print(f"Config   : OSR={config_osr}x  IIR={config_iir}  ODR={config_odr}Hz")
    else:
        print("Khong nhan duoc DATA hop le, chua tao CSV.")
    print("============================================================")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
