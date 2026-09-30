"""Automatic stationary IMU test for the supplied main.cpp (protocol v1).

Windows: py -m pip install pyserial
         py log_imu_vibration3.py --port COM4
Keep the board stationary; close Serial Monitor. No motor power is required
if the IMU/board can be powered separately. The firmware never sends throttle.
The host keeps the run number across MCU software resets and acknowledges
each run only after validating and flushing its CSV data to disk.
Requires Python 3.9+. Completed output: one ZIP containing CSV + metadata.
"""

import argparse
import csv
import datetime as dt
import json
import math
import os
from pathlib import Path
import re
import sys
import time
import zipfile

HEADER = (
    "run_id,sample_index,elapsed_us,time_us,throttle_us,raw_read_offset_us,"
    "ax_raw,ay_raw,az_raw,temp_raw,temp_C,gx_raw,gy_raw,gz_raw,"
    "filtered_ax_g,filtered_ay_g,filtered_az_g,"
    "filtered_gx_dps,filtered_gy_dps,filtered_gz_dps,"
    "acc_roll_deg,acc_pitch_deg,roll_deg,pitch_deg,yaw_deg,"
    "acc_z_mps2,acc_z_kalman_cms2"
).split(",")
CAPTURE_US = 60_000_000
INTEGER_COLUMNS = set(range(10)) | {11, 12, 13}


class ProtocolError(RuntimeError):
    pass


def fields(line):
    return {key: int(value) for key, value in re.findall(r"(\w+)=(\d+)", line)}


class RunData:
    """Validate serial framing, sample sequence, timing and motor-off state."""

    def __init__(self, run_id):
        self.run_id = run_id
        self.rows = 0
        self.header_seen = False
        self.first_us = None
        self.last_us = None
        self.boot_offset_us = None
        self.max_gap_us = 0
        self.temp_first = None
        self.temp_last = None

    def add(self, line, writer):
        parts = line.split(",")
        if parts == HEADER:
            if self.header_seen:
                raise ProtocolError("Repeated CSV header during a run")
            self.header_seen = True
            return
        if not self.header_seen or len(parts) != len(HEADER):
            raise ProtocolError(f"Missing header or malformed row: {line[:100]}")
        try:
            values = [int(p) if i in INTEGER_COLUMNS else float(p)
                      for i, p in enumerate(parts)]
        except ValueError as exc:
            raise ProtocolError(f"Non-numeric row: {line[:100]}") from exc
        if not all(math.isfinite(v) for v in values):
            raise ProtocolError("Non-finite IMU data (NaN/Inf)")
        run, seq, elapsed, boot_time, throttle = values[:5]
        if run != self.run_id or seq != self.rows:
            raise ProtocolError(f"Run/sequence mismatch: run={run}, seq={seq}, expected={self.rows}")
        if throttle != 0:
            raise ProtocolError("Nonzero throttle in stationary test")
        if not 0 <= elapsed <= CAPTURE_US + 20_000:
            raise ProtocolError("Invalid sample elapsed_us")
        if self.last_us is not None:
            gap = elapsed - self.last_us
            if gap <= 0:
                raise ProtocolError("Timestamp did not increase; unexpected MCU reset?")
            self.max_gap_us = max(self.max_gap_us, gap)
        else:
            self.first_us = elapsed
            self.boot_offset_us = boot_time - elapsed
            self.temp_first = values[10]
        if boot_time - elapsed != self.boot_offset_us:
            raise ProtocolError("Inconsistent boot timestamp within a run")
        self.last_us = elapsed
        self.temp_last = values[10]
        writer.writerow(parts)  # Preserve firmware's exact decimal text.
        self.rows += 1

    def finish(self, end):
        if end.get("run") != self.run_id or end.get("samples") != self.rows:
            raise ProtocolError("RUN_END count differs from received rows; data was lost")
        elapsed = end.get("elapsed_us", 0)
        if not CAPTURE_US <= elapsed <= CAPTURE_US + 1_000_000:
            raise ProtocolError("Firmware did not record a full 60-second run")
        if (not self.header_seen or self.rows < 27_000 or self.rows > 33_000
                or self.first_us is None or self.first_us > 20_000
                or self.last_us < CAPTURE_US - 20_000 or self.max_gap_us > 20_000):
            raise ProtocolError("Incomplete/slow recording; check serial throughput and timing")
        return dict(run_id=self.run_id, samples=self.rows, elapsed_us=elapsed,
                    first_sample_us=self.first_us, last_sample_us=self.last_us,
                    max_gap_us=self.max_gap_us, temp_first_C=self.temp_first,
                    temp_last_C=self.temp_last, status="complete")


def save_manifest(path, manifest):
    temp = path.with_suffix(".tmp")
    with temp.open("w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
        f.flush()
        os.fsync(f.fileno())
    temp.replace(path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="COM4", help="Serial port (default: COM4)")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--runs", type=int, default=20, help="1..20; default 20")
    parser.add_argument("--out-dir", type=Path, default=Path("data"))
    args = parser.parse_args(argv)
    if not 1 <= args.runs <= 20:
        parser.error("--runs must be 1..20")
    if args.baud != 921600:
        parser.error("This firmware requires --baud 921600")
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        print("Install dependency first: py -m pip install pyserial", file=sys.stderr)
        return 1

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder = args.out_dir / f"ICM20602_BIAS_{stamp}"
    folder.mkdir(parents=True, exist_ok=False)
    csv_path = folder / "imu_bias_all_runs.csv"
    manifest_path = folder / "manifest.json"
    manifest = dict(protocol_version=1, status="running", port=args.port, baud=args.baud,
                    requested_runs=args.runs, capture_seconds_per_run=60,
                    reset_type="MCU software reset; IMU stays powered",
                    started_at=dt.datetime.now().astimezone().isoformat(), runs=[])
    save_manifest(manifest_path, manifest)
    ser = None
    port = args.port
    identity = None
    buffer = bytearray()
    run = None
    completed = 0
    state = "waiting_ready"
    wait_since = time.monotonic()
    last_rx = wait_since
    last_report = wait_since
    last_sync = wait_since
    deadline = wait_since + args.runs * 120 + 120
    success = False

    def send(command):
        if ser is None:
            raise ProtocolError("Serial disconnected before command could be sent")
        ser.write((command + "\n").encode("ascii"))
        ser.flush()

    def connect():
        nonlocal ser, port, identity, buffer
        ports = list(list_ports.comports())
        # Follow USB CDC port renumbering using serial number, or physical location.
        # Never choose an arbitrary different board.
        if identity is not None:
            serial_number, location, vid, pid = identity
            matches = [p for p in ports if p.vid == vid and p.pid == pid and
                       ((serial_number and p.serial_number == serial_number) or
                        (not serial_number and location and p.location == location))]
            if len(matches) == 1:
                port = matches[0].device
        s = serial.Serial(port=None, baudrate=args.baud, timeout=0.2, write_timeout=2)
        # Assert DTR for native USB CDC. Any adapter-induced reset is harmless
        # here: firmware still waits for START before calibration/recording.
        s.dtr = True
        s.rts = False
        s.port = port
        s.open()
        ser = s
        if identity is None:
            for p in ports:
                if p.device.casefold() == port.casefold():
                    identity = (p.serial_number, p.location, p.vid, p.pid)
                    break
        buffer.clear()
        # No reset_input_buffer(): never discard the beginning of a run.
        print(f"Connected: {port} @ {args.baud}")

    def disconnect():
        nonlocal ser
        if ser is not None:
            try:
                ser.close()
            except (OSError, serial.SerialException):
                pass
        ser = None
        buffer.clear()

    print(f"Output: {folder.resolve()}")
    print(f"{args.runs} runs x 60 s, motors OFF. Keep the board stationary.")
    print("Close Serial Monitor. Ctrl+C stops the test and preserves partial data.")
    try:
        with csv_path.open("w", newline="", encoding="utf-8") as csv_file, \
                (folder / "events.log").open("w", encoding="utf-8") as events:
            writer = csv.writer(csv_file)
            writer.writerow(HEADER)
            csv_file.flush()
            while not success:
                now = time.monotonic()
                if now > deadline:
                    raise ProtocolError("Overall test timeout")
                if state != "recording" and now - wait_since > 45:
                    raise ProtocolError(f"Timed out in {state}; check COM port / supplied firmware")
                if state == "recording" and now - last_rx > 8:
                    raise ProtocolError("Serial data stopped during recording")
                if ser is None:
                    try:
                        connect()
                    except (OSError, serial.SerialException):
                        disconnect()
                        time.sleep(0.5)
                        continue
                try:
                    chunk = ser.read(min(max(ser.in_waiting, 1), 16384))
                except (OSError, serial.SerialException) as exc:
                    if state not in ("waiting_ready", "waiting_reset", "finishing"):
                        raise ProtocolError(f"Disconnected during {state}; partial run kept: {exc}") from exc
                    disconnect()
                    continue
                if chunk:
                    buffer.extend(chunk)
                    last_rx = now
                if len(buffer) > 131072:
                    raise ProtocolError("No valid line terminators in serial stream")
                while b"\n" in buffer:
                    raw, _, rest = buffer.partition(b"\n")
                    buffer[:] = rest
                    try:
                        line = raw.decode("ascii").strip()
                    except UnicodeDecodeError as exc:
                        raise ProtocolError("Non-ASCII serial data; wrong baud or corrupted stream") from exc
                    if not line:
                        continue
                    if line.startswith("#"):
                        events.write(f"{dt.datetime.now().astimezone().isoformat()} {line}\n")
                        events.flush()
                        print(line)
                    if line == "# BIAS_READY v=1":
                        if state in ("waiting_ready", "waiting_reset"):
                            if completed >= args.runs:
                                raise ProtocolError("Unexpected reboot after final run")
                            send(f"START {completed + 1} {args.runs}")
                            state = "starting"
                            wait_since = time.monotonic()
                        elif state == "recording":
                            raise ProtocolError("Unexpected MCU reboot during recording")
                    elif line.startswith("# CALIBRATING "):
                        if state != "starting" or fields(line).get("run") != completed + 1:
                            raise ProtocolError("Unexpected calibration/run number")
                    elif line.startswith("# RUN_BEGIN "):
                        begin = fields(line)
                        if (state != "starting" or begin.get("run") != completed + 1
                                or begin.get("total") != args.runs
                                or begin.get("duration_us") != CAPTURE_US):
                            raise ProtocolError("Unexpected RUN_BEGIN")
                        run = RunData(completed + 1)
                        state = "recording"
                    elif line.startswith("# RUN_END "):
                        end = fields(line)
                        if state == "recording":
                            metadata = run.finish(end)
                            csv_file.flush()
                            os.fsync(csv_file.fileno())
                            manifest["runs"].append(metadata)
                            completed += 1
                            save_manifest(manifest_path, manifest)
                            print(f"Saved run {completed}/{args.runs}: {run.rows} samples")
                            state = "finishing" if completed == args.runs else "waiting_reset"
                            wait_since = time.monotonic()
                        elif state not in ("waiting_reset", "finishing") or end.get("run") != completed:
                            raise ProtocolError("Unexpected RUN_END")
                        # Repeated RUN_END retries an acknowledgement lost during reconnect.
                        send(f"FINISH {completed}" if completed == args.runs else f"NEXT {completed}")
                    elif line == "# ALL_DONE":
                        if state != "finishing" or completed != args.runs:
                            raise ProtocolError("Board is already finished or wrong run count; reset it and retry")
                        success = True
                    elif line.startswith("# ERROR") or line == "# TEST_ABORTED":
                        raise ProtocolError(line)
                    elif line.startswith("#"):
                        if line != "# RESETTING":
                            raise ProtocolError(f"Unknown firmware status: {line}")
                    elif state == "recording":
                        run.add(line, writer)
                    else:
                        raise ProtocolError("Data arrived before handshake; use the supplied main.cpp")
                if now - last_sync >= 1:
                    csv_file.flush()
                    last_sync = now
                if state == "recording" and now - last_report >= 5:
                    print(f"Run {run.run_id}/{args.runs}: {(run.last_us or 0)/1e6:.1f}/60 s, {run.rows} samples")
                    last_report = now
        manifest["status"] = "complete"
        manifest["finished_at"] = dt.datetime.now().astimezone().isoformat()
        save_manifest(manifest_path, manifest)
        zip_path = folder.with_suffix(".zip")
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for name in ("imu_bias_all_runs.csv", "manifest.json", "events.log"):
                archive.write(folder / name, arcname=f"{folder.name}/{name}")
        print(f"DONE: {completed}/{args.runs} complete runs.")
        print(f"Send this ZIP: {zip_path.resolve()}")
        return 0
    except (KeyboardInterrupt, ProtocolError, OSError, serial.SerialException) as exc:
        manifest["status"] = "interrupted" if isinstance(exc, KeyboardInterrupt) else "failed"
        manifest["error"] = str(exc) or "Ctrl+C"
        if run is not None and state == "recording":
            manifest["partial_run"] = dict(run_id=run.run_id, samples=run.rows)
        try:
            save_manifest(manifest_path, manifest)
        except OSError:
            pass
        try:
            if ser is not None:
                send("STOP")
        except (OSError, serial.SerialException, ProtocolError):
            pass
        print(f"STOPPED: {manifest['error']}\nData preserved: {folder.resolve()}", file=sys.stderr)
        return 130 if isinstance(exc, KeyboardInterrupt) else 1
    finally:
        disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
