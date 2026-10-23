import csv
import datetime as dt
import sys
import time
from pathlib import Path

import serial

# ============================================================
# LOGGER ICM20602 + DSHOT VIBRATION TEST
# Firmware output:
# time_us,throttle_us,ax_raw,ay_raw,az_raw,temp_raw,gx_raw,gy_raw,gz_raw
# ============================================================

PORT = "COM4"
BAUD = 921600
OUT_DIR = Path("data")

HEADER = [
    "time_us",
    "throttle_us",
    "ax_raw",
    "ay_raw",
    "az_raw",
    "temp_raw",
    "gx_raw",
    "gy_raw",
    "gz_raw",
]


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = OUT_DIR / f"ICM20602_VIBRATION_{stamp}.csv"

    print(f"Opening {PORT} @ {BAUD}...")

    try:
        ser = serial.Serial(
            port=PORT,
            baudrate=BAUD,
            timeout=1,
            write_timeout=1,
        )
    except serial.SerialException as exc:
        print(f"Cannot open {PORT}: {exc}")
        return 1

    # Cho STM32 reset xong ổn định trước khi đọc.
    time.sleep(1.0)
    ser.reset_input_buffer()

    samples = 0
    last_report = time.monotonic()
    report_samples = 0

    try:
        with out_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(HEADER)
            f.flush()

            print(f"Logging to: {out_path}")
            print("Do NOT open Serial Monitor on the same COM port.")
            print("Press Ctrl+C to stop logger; firmware test itself is automatic.")

            while True:
                raw = ser.readline()
                if not raw:
                    continue

                line = raw.decode("ascii", errors="ignore").strip()

                if not line:
                    continue

                # Firmware comment/status lines.
                if line.startswith("#"):
                    print(line)

                    # Firmware đã chạy xong toàn bộ bài test.
                    # Cho logger tự đóng file và thoát.
                    if line == "# TEST_FINISHED":
                        break

                    continue

                parts = [p.strip() for p in line.split(",")]

                if len(parts) != 9:
                    continue

                try:
                    values = [int(x) for x in parts]
                except ValueError:
                    # Bỏ header hoặc dòng lỗi.
                    continue

                writer.writerow(values)
                samples += 1
                report_samples += 1

                now = time.monotonic()
                if now - last_report >= 1.0:
                    rate = report_samples / (now - last_report)
                    print(
                        f"samples={samples}  rate={rate:.2f} Hz  "
                        f"last_throttle={values[1]}"
                    )
                    report_samples = 0
                    last_report = now
                    f.flush()

    except KeyboardInterrupt:
        print("\nLogger stopped by user.")
    finally:
        try:
            ser.close()
        except Exception:
            pass

    print(f"Saved: {out_path}")
    print(f"Samples: {samples}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
