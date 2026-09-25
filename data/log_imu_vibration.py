import csv
import datetime as dt
import time
from pathlib import Path

import serial

# ============================================================
# LOGGER - FULL IMU CHAIN + DSHOT VIBRATION TEST
# ============================================================

PORT = "COM4"
BAUD = 921600
OUT_DIR = Path("data")

# Header của firmware full-chain hiện tại.
EXPECTED_HEADER = [
    "time_us", "throttle_us", "raw_read_offset_us",
    "ax_raw", "ay_raw", "az_raw", "temp_raw", "temp_C",
    "gx_raw", "gy_raw", "gz_raw",
    "filtered_ax_g", "filtered_ay_g", "filtered_az_g",
    "filtered_gx_dps", "filtered_gy_dps", "filtered_gz_dps",
    "acc_roll_deg", "acc_pitch_deg",
    "roll_deg", "pitch_deg", "yaw_deg",
    "acc_z_mps2", "acc_z_kalman_cms2",
]


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = OUT_DIR / f"ICM20602_IMU_CHAIN_{stamp}.csv"

    print(f"Opening {PORT} @ {BAUD}...")

    try:
        ser = serial.Serial(
            port=PORT,
            baudrate=BAUD,
            timeout=1,
            write_timeout=1,
            rtscts=False,
            dsrdtr=False,
        )
    except serial.SerialException as exc:
        print(f"Cannot open {PORT}: {exc}")
        return 1

    # KHÔNG reset_input_buffer() ở đây.
    # Header của firmware được in trong setup(); reset buffer sau khi mở COM
    # có thể xóa mất header, khiến logger bỏ qua toàn bộ CSV.

    header = None
    throttle_index = None
    samples = 0
    last_report = time.monotonic()
    report_samples = 0

    try:
        with out_path.open("w", newline="", encoding="utf-8", buffering=1) as f:
            writer = None

            print(f"Logging to: {out_path}")
            print("Do NOT open Serial Monitor on COM4.")
            print("Firmware test is automatic.")

            while True:
                raw = ser.readline()

                if not raw:
                    continue

                line = raw.decode("ascii", errors="ignore").strip()

                if not line:
                    continue

                if line.startswith("#"):
                    print(line)

                    # Nếu logger bắt đầu giữa lúc firmware đã qua setup,
                    # header có thể đã trôi mất. Khi thấy TEST_START, dùng
                    # đúng header của firmware full-chain hiện tại.
                    if line == "# TEST_START" and header is None:
                        header = EXPECTED_HEADER.copy()
                        throttle_index = header.index("throttle_us")
                        writer = csv.writer(f)
                        writer.writerow(header)
                        f.flush()
                        print(
                            f"Header not received; using expected full-chain "
                            f"header ({len(header)} columns)."
                        )

                    if line == "# TEST_FINISHED" or line == "# TEST_ABORTED":
                        break

                    continue

                # Nhận header CSV từ firmware nếu nó còn trong stream.
                if header is None:
                    parts = [p.strip() for p in line.split(",")]

                    if "time_us" not in parts or "throttle_us" not in parts:
                        continue

                    header = parts
                    throttle_index = header.index("throttle_us")

                    writer = csv.writer(f)
                    writer.writerow(header)
                    f.flush()

                    print(f"Detected {len(header)} CSV columns.")
                    continue

                parts = [p.strip() for p in line.split(",")]

                if len(parts) != len(header):
                    continue

                writer.writerow(parts)

                samples += 1
                report_samples += 1

                now = time.monotonic()

                if now - last_report >= 1.0:
                    throttle = parts[throttle_index]
                    rate = report_samples / (now - last_report)

                    print(
                        f"samples={samples}  "
                        f"rate={rate:.2f} Hz  "
                        f"last_throttle={throttle}"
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
