#!/usr/bin/env python3

import argparse
import csv
import socket
import time
from pathlib import Path

import serial
from serial import SerialException


HEADER = [
    "time_us",
    "ax_raw",
    "ay_raw",
    "az_raw",
    "temp_raw",
    "gx_raw",
    "gy_raw",
    "gz_raw",
]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Log ICM20602 RAW data from STM32 serial into CSV "
            "and forward a low-rate view to Teleplot via UDP."
        )
    )
    parser.add_argument("port", help="Serial port, e.g. COM4")
    parser.add_argument("-b", "--baud", type=int, default=921600)
    parser.add_argument(
        "-d",
        "--duration",
        type=float,
        default=600.0,
        help="Recording duration in seconds (default: 600)",
    )
    parser.add_argument(
        "--teleplot-hz",
        type=float,
        default=20.0,
        help="Teleplot forwarding rate (default: 20 Hz)",
    )
    parser.add_argument(
        "--no-teleplot",
        action="store_true",
        help="Disable Teleplot forwarding",
    )
    parser.add_argument(
        "--reconnect-delay",
        type=float,
        default=1.0,
        help="Seconds before reconnecting if COM disappears",
    )
    return parser


def make_output_path() -> Path:
    project_root = Path(__file__).resolve().parents[1]
    data_dir = project_root / "data"
    data_dir.mkdir(parents=True, exist_ok=True)

    stamp = time.strftime("%Y%m%d_%H%M%S")
    return data_dir / f"ICM20602_RAW_{stamp}.csv"


def parse_sample(line: str):
    parts = [item.strip() for item in line.split(",")]

    if len(parts) != len(HEADER):
        return None

    try:
        values = [int(item) for item in parts]
    except ValueError:
        return None

    return values


def build_teleplot_packet(values: list[int]) -> bytes:
    time_us, ax, ay, az, temp, gx, gy, gz = values
    timestamp_ms = int(time_us / 1000)

    messages = [
        f"imu_ax:{timestamp_ms}:{ax}|g",
        f"imu_ay:{timestamp_ms}:{ay}|g",
        f"imu_az:{timestamp_ms}:{az}|g",
        f"imu_temp:{timestamp_ms}:{temp}|g",
        f"imu_gx:{timestamp_ms}:{gx}|g",
        f"imu_gy:{timestamp_ms}:{gy}|g",
        f"imu_gz:{timestamp_ms}:{gz}|g",
    ]

    return "\n".join(messages).encode("ascii")


def open_serial(port: str, baud: int):
    print(f"Opening {port} ...")
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        timeout=0.2,
        write_timeout=0.2,
    )
    # Give the USB/serial interface a moment to settle.
    time.sleep(0.2)
    ser.reset_input_buffer()
    print(f"Connected to {port}.")
    return ser


def main() -> None:
    args = build_parser().parse_args()

    if args.duration <= 0:
        raise SystemExit("Duration must be > 0 seconds.")
    if args.teleplot_hz <= 0:
        raise SystemExit("Teleplot rate must be > 0 Hz.")
    if args.reconnect_delay <= 0:
        raise SystemExit("Reconnect delay must be > 0 seconds.")

    output_path = make_output_path()

    print("==============================================")
    print("ICM20602 RAW LOGGER")
    print("==============================================")
    print(f"Port       : {args.port}")
    print(f"Baud       : {args.baud}")
    print(f"Duration   : {args.duration:.1f} s")
    print(f"CSV file   : {output_path}")
    print(
        f"Teleplot   : {'OFF' if args.no_teleplot else f'{args.teleplot_hz:g} Hz via UDP'}"
    )
    print("Waiting for first valid STM32 sample...")
    print("(Header is not required.)")

    teleplot_socket = None
    if not args.no_teleplot:
        teleplot_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    sample_count = 0
    invalid_count = 0
    start_time = None
    last_status_time = None
    next_teleplot_time = 0.0
    ser = None

    try:
        with output_path.open("w", newline="", encoding="utf-8") as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(HEADER)
            csv_file.flush()

            while True:
                # Connect/reconnect loop.
                if ser is None or not ser.is_open:
                    try:
                        ser = open_serial(args.port, args.baud)
                    except (SerialException, OSError) as exc:
                        print(
                            f"COM unavailable: {exc}. "
                            f"Retrying in {args.reconnect_delay:.1f}s..."
                        )
                        time.sleep(args.reconnect_delay)
                        continue

                try:
                    raw_line = ser.readline()
                except (SerialException, OSError) as exc:
                    print(f"Serial disconnected: {exc}")
                    try:
                        ser.close()
                    except Exception:
                        pass
                    ser = None
                    print(
                        f"Reconnecting in {args.reconnect_delay:.1f}s..."
                    )
                    time.sleep(args.reconnect_delay)
                    continue

                if not raw_line:
                    continue

                line = raw_line.decode("utf-8", errors="ignore").strip()

                if not line:
                    continue

                # Ignore comments and firmware header.
                if line.startswith("#") or line == ",".join(HEADER):
                    continue

                values = parse_sample(line)
                if values is None:
                    invalid_count += 1
                    continue

                # The first valid sample starts the requested recording time.
                if start_time is None:
                    start_time = time.monotonic()
                    last_status_time = start_time
                    next_teleplot_time = start_time
                    print("First valid sample received. Recording started.")

                writer.writerow(values)
                sample_count += 1

                if sample_count % 100 == 0:
                    csv_file.flush()

                now = time.monotonic()

                if (
                    teleplot_socket is not None
                    and now >= next_teleplot_time
                ):
                    try:
                        teleplot_socket.sendto(
                            build_teleplot_packet(values),
                            ("127.0.0.1", 47269),
                        )
                    except OSError:
                        pass
                    next_teleplot_time = now + 1.0 / args.teleplot_hz

                if now - last_status_time >= 1.0:
                    elapsed = now - start_time
                    rate = sample_count / elapsed if elapsed > 0 else 0.0
                    print(
                        f"samples={sample_count:7d}  "
                        f"elapsed={elapsed:7.1f}s  "
                        f"rate={rate:7.2f}Hz  "
                        f"invalid={invalid_count}"
                    )
                    last_status_time = now

                if now - start_time >= args.duration:
                    break

    except KeyboardInterrupt:
        print("\nStopped by user (Ctrl+C).")

    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

        if teleplot_socket is not None:
            teleplot_socket.close()

    print("==============================================")
    print(f"Finished. Samples saved: {sample_count}")
    print(f"Invalid lines skipped : {invalid_count}")
    print(f"CSV                   : {output_path}")
    print("==============================================")


if __name__ == "__main__":
    main()
