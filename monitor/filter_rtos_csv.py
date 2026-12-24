"""PlatformIO RTOS CSV logger. Live capture is compact by default.

From droneF405:
  pio device monitor -p COM4 -b 115200 --dtr 1 -f rtos_csv

Set RTOS_CSV_FULL=1 on the PC for all debug columns and complete raw lines.
Sensor count includes all update calls. Samples count fresh results only.
Times exclude other tasks, but include interrupts during the measured calls.

Existing logs can also be converted without opening a serial port:
  python "monitor/filter_rtos_csv.py" logs/device-monitor-....log
"""

import argparse
import atexit
import csv
import os
import re
from datetime import datetime, timedelta, timezone
from pathlib import Path

from platformio.device.monitor.filters.base import DeviceMonitorFilterBase


DATA_DIR = Path(__file__).resolve().parents[1] / "data"
LOCAL_TIMEZONE = timezone(timedelta(hours=7))

# Each slash-separated item gets its own column; all time units are explicit.
GROUPS = {
    "n": ("window_samples",),
    "win": ("window_us",),
    "dt": ("dt_min_us", "dt_max_us"),
    "workMax": ("work_max_us",),
    "late": ("late_cycles",),
    "imuDrop": ("imu_dropped_total",),
    "stackW": ("stack_rate_words", "stack_eskf_words", "stack_radio_words",
               "stack_uart_words", "stack_i2c_words"),
    "io": ("i2c_cycles_total", "uart_cycles_total", "eskf_samples_total"),
    "imu": ("imu_initialized", "imu_raw_healthy", "imu_attitude_healthy"),
    "est": ("est_ready", "est_healthy", "est_fault_mask"),
    "adc": ("voltage_adc_raw", "current_adc_raw"),
    "pAge": ("power_age_ms",),
    "baro": ("baro_initialized", "baro_healthy", "baro_read_fail_total"),
    "mtf": ("mtf_initialized", "mtf_range_healthy"),
    "rx": ("radio_initialized", "rc_packets_per_second"),
    "ack": ("ack_enqueue_attempts_total", "ack_queued_total"),
    "spi": ("spi_init_stage", "spi_who_hex", "spi_timeouts_total",
            "spi_last_wait", "spi_status_hex", "spi_control_hex"),
    "cpu": ("cpu_rate_percent", "cpu_eskf_percent", "cpu_radio_percent",
            "cpu_uart_percent", "cpu_i2c_percent", "cpu_idle_percent"),
    "irq": ("dshot_irq_percent", "dshot_irq_hz", "dshot_irq_max_us"),
    "cycUs": ("observed_cycles_per_us",),
    "rJobs": ("radio_jobs",),
    "rp": ("radio_poll_max_us", "radio_exchange_max_us",
           "radio_telemetry_max_us", "radio_debug_max_us"),
    "rate": ("rate_imu_max_us", "rate_exchange_max_us",
             "rate_predictor_max_us", "rate_control_max_us"),
    "estAge": ("eskf_input_age_us",),
    "arm": ("motor_block_mask",),
    "z": ("height_valid", "height_invalid_mask"),
    "armed": ("armed",),
    "motorUs": ("motor_m1_pb9_us", "motor_m2_pb7_us",
                "motor_m3_pb8_us", "motor_m4_pb6_us"),
    "ms": ("uptime_ms",),
    "phase": ("flight_phase",),
    "baseUs": ("base_throttle_us",),
    "mixUs": ("roll_correction_us", "pitch_correction_us", "yaw_correction_us"),
    "minUs": ("motor_m1_min_us", "motor_m2_min_us", "motor_m3_min_us", "motor_m4_min_us"),
    "stopEvt": ("motor_m1_stop_events", "motor_m2_stop_events",
                "motor_m3_stop_events", "motor_m4_stop_events"),
    "disarmEvt": ("disarm_events",),
    "lastStop": ("last_stop_mask", "last_stop_age_ms", "last_stop_phase",
                 "last_stop_base_us", "last_stop_roll_us", "last_stop_pitch_us", "last_stop_yaw_us"),
    "pkt": ("dshot_m1_packet_hex", "dshot_m2_packet_hex",
            "dshot_m3_packet_hex", "dshot_m4_packet_hex"),
    "pb9": ("pb9_buffer0_packet_hex", "pb9_buffer1_packet_hex"),
    "dma": ("dshot_timer_enabled", "dshot_dma_enabled", "dshot_dma_active_buffer",
            "dshot_dma_remaining_words", "dshot_dma_error_flags_hex"),
    "sw": ("arm_switch_enabled",),
    "rf": ("rf_rc_received_total", "rf_rc_lost_total", "rf_rc_age_ms",
           "rf_rc_gap_max_ms", "rf_power_level", "rf_power_target"),
    "ui": ("ui_queued_total", "ui_queue_age_ms", "ui_queue_gap_max_ms", "ui_flags_hex"),
    "reject": ("predictor_reject_reason", "predictor_reject_age_us",
               "predictor_reject_raw_delta_us", "predictor_reject_replay_dt_us",
               "predictor_reject_history_gap_us", "predictor_latch_reason",
               "predictor_latched", "predictor_reject_armed", "predictor_reject_at_us",
               "predictor_last_good_age_us"),
    "bg": ("cpu_background_percent", "stack_background_words"),
    "sd": ("sd_state", "sd_error", "sd_file", "sd_bytes", "sd_dropped",
           "sd_ring_peak", "sd_write_max_us", "cpu_sd_percent", "stack_sd_words",
           "sd_copy_max_cycles"),
    "pa8": ("sd_pa8",),
    "profUs": ("sensor_window_us",),
    "sync": ("predictor_aligned_reports", "predictor_replayed_samples", "predictor_rejected_reports",
             "predictor_report_age_us", "predictor_report_age_max_us", "predictor_angle_error_mdeg",
             "predictor_velocity_error_mmps", "predictor_position_error_mm"),
}

SENSORS = ("adc", "baro", "mag")
for sensor in SENSORS:
    GROUPS[sensor + "T"] = tuple(sensor + suffix for suffix in
                                 ("_count", "_samples", "_total_us", "_max_us"))

FIELDNAMES = ["received_at", "source", "line_number", "record_type"]
FIELDNAMES += [column for columns in GROUPS.values() for column in columns]
FIELDNAMES += [s + suffix for s in SENSORS for suffix in ("_avg_us", "_cpu_pct")]
FIELDNAMES += ["parse_errors", "raw_line"]
DEBUG_GROUPS = ("motorUs", "baseUs", "mixUs", "minUs", "lastStop", "pkt", "pb9",
                "rp", "rJobs", "ack", "ui", "sync", "reject")
DEBUG_COLUMNS = {c for key in DEBUG_GROUPS for c in GROUPS[key]}
DEBUG_COLUMNS -= {"predictor_rejected_reports", "predictor_latched"}
COMPACT_FIELDS = [c for c in FIELDNAMES if c not in DEBUG_COLUMNS]
TOKEN = re.compile(r"\b([A-Za-z_]\w*)=(\S+)")


def parse_line(line, source="", line_number=0, received_at="", complete=True, compact=False):
    """Parse one complete record; retain raw text and errors for partial/bad rows."""
    row = {"received_at": received_at, "source": source,
           "line_number": line_number, "raw_line": line}
    errors = []
    row["record_type"] = "rtos" if line.startswith("RTOS ") else "text"
    if row["record_type"] == "rtos":
        seen = set()
        extras = []
        for token in line.split()[1:]:
            match = TOKEN.fullmatch(token)
            if not match:
                if complete:
                    errors.append("invalid token: " + token)
                continue
            key, value = match.groups()
            if key in seen:
                errors.append("duplicate field: " + key)
            seen.add(key)
            if key not in GROUPS:
                if key not in ("down", "turn"):
                    extras.append(token)
                continue
            columns = GROUPS[key]
            values = value.split(".." if key == "dt" else "/")
            if len(values) != len(columns):
                errors.append("%s: expected %d values, got %d" % (key, len(columns), len(values)))
                continue
            for column, item in zip(columns, values):
                try:
                    if column.endswith("_hex"):
                        int(item, 16)  # Validate; keep original hex notation.
                        row[column] = item.upper()
                    else:
                        row[column] = int(item, 10)
                except ValueError:
                    row[column] = item
                    errors.append("invalid value: " + column)
        if complete and seen.intersection(("profUs", "adcT", "baroT", "magT")) and not errors:
            window = row.get("sensor_window_us", 0)
            for sensor in SENSORS:
                calls = row.get(sensor + "_count")
                if window <= 0 or calls is None or not 0 <= row[sensor + "_samples"] <= calls:
                    errors.append("invalid timing: " + sensor)
                    continue
                total = row[sensor + "_total_us"]
                if calls:
                    row[sensor + "_avg_us"] = round(total / calls, 2)
                row[sensor + "_cpu_pct"] = round(100 * total / window, 3)
        if compact:
            row = {k: v for k, v in row.items() if k not in DEBUG_COLUMNS}
            if complete and not errors:
                row["raw_line"] = " ".join(extras)
    if not complete:
        row["record_type"] = "partial"
        errors.append("serial capture ended before newline")
    row["parse_errors"] = "; ".join(errors)
    return row


def open_csv(stem, directory=DATA_DIR, compact=False):
    """Create a new UTF-8 CSV, never overwrite an earlier capture."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    number = 0
    while True:
        suffix = "" if number == 0 else "-%03d" % number
        path = directory / (stem + suffix + ".csv")
        try:
            handle = path.open("x", encoding="utf-8-sig", newline="")
            break
        except FileExistsError:
            number += 1
    writer = csv.DictWriter(handle, fieldnames=COMPACT_FIELDS if compact else FIELDNAMES)
    writer.writeheader()
    handle.flush()
    return path, handle, writer


class RtosCsv(DeviceMonitorFilterBase):
    NAME = "rtos_csv"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.csv_path = None
        self._file = self._writer = None
        self._pending = ""
        self._line_number = 0

    def __call__(self):
        if self._file is None:
            port = str(self.options.get("port") or "serial")
            safe_port = re.sub(r"[^A-Za-z0-9_.-]", "_", port)
            stamp = datetime.now(LOCAL_TIMEZONE).strftime("%Y%m%d-%H%M%S")
            self._compact = os.environ.get("RTOS_CSV_FULL") != "1"
            self.csv_path, self._file, self._writer = open_csv(
                "RTOS-%s-%s" % (safe_port, stamp), compact=self._compact)
            atexit.register(self.close)
            print("--- CSV logging to %s" % self.csv_path)
        return self

    def _write_line(self, line, complete=True):
        self._line_number += 1
        if not line:
            return
        stamp = datetime.now(LOCAL_TIMEZONE).isoformat(timespec="milliseconds")
        self._writer.writerow(parse_line(line, str(self.options.get("port") or ""),
                                        self._line_number, stamp, complete, self._compact))
        self._file.flush()

    def rx(self, text):
        self._pending += text
        while "\n" in self._pending:
            line, self._pending = self._pending.split("\n", 1)
            self._write_line(line.rstrip("\r"))
        # Retain even malformed streams without an unbounded pending buffer.
        if len(self._pending) > 65536:
            self._write_line(self._pending, complete=False)
            self._pending = ""
        return text  # Keep the familiar human-readable Serial Monitor display.

    def close(self):
        if self._file is None:
            return
        try:
            if self._pending:
                self._write_line(self._pending.rstrip("\r"), complete=False)
        finally:
            self._pending = ""
            self._file.close()
            self._file = self._writer = None


def convert_log(filename, directory=DATA_DIR):
    """Convert an old log; its original PC receipt times are unknown (blank)."""
    source = Path(filename)
    with source.open(encoding="utf-8-sig", errors="replace") as incoming:
        path, handle, writer = open_csv(source.stem, directory)
        try:
            for number, line in enumerate(incoming, 1):
                complete = line.endswith("\n")
                line = line.rstrip("\r\n")
                if line:
                    writer.writerow(parse_line(line, source.name, number, complete=complete))
        finally:
            handle.close()
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Convert RTOS Serial logs to column-based CSV.")
    parser.add_argument("logs", nargs="+", help="Existing .log files; this command never opens COM.")
    parser.add_argument("--output-dir", type=Path, default=DATA_DIR)
    args = parser.parse_args()
    for filename in args.logs:
        print(convert_log(filename, args.output_dir))
