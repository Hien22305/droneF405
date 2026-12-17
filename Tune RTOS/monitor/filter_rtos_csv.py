"""PlatformIO RTOS CSV logger; firmware Serial output remains unchanged.

From droneF405:
  pio device monitor -d "Tune RTOS" -p COM4 -b 115200 --dtr 1 -f rtos_csv

Existing logs can also be converted without opening a serial port:
  python "Tune RTOS/monitor/filter_rtos_csv.py" logs/device-monitor-....log
"""

import argparse
import atexit
import csv
import re
from datetime import datetime, timedelta, timezone
from pathlib import Path

from platformio.device.monitor.filters.base import DeviceMonitorFilterBase


DATA_DIR = Path(__file__).resolve().parents[2] / "data"
LOCAL_TIMEZONE = timezone(timedelta(hours=7))

# Each slash-separated item gets its own column; all time units are explicit.
GROUPS = {
    "cut": ("disarm_count", "disarm_time_ms", "disarm_reason", "disarm_phase",
            "disarm_flags", "disarm_imu_age_us", "disarm_report_age_us",
            "disarm_fault_mask", "disarm_rejects_total", "disarm_rc_age_ms"),
    # Transfers confirmed on time by the IRQ despite a Wire timeout.
    "i2cDone": ("bmp_confirmed_on_time", "mag_confirmed_on_time",
                "i2c_confirmed_irq_max_us", "i2c_confirmed_return_max_us"),
    # Bits are 1 << STM32duino i2c_status_e: 2 too long, 4/8 NACK,
    # 16 generic error, 32 timeout, 64 busy. Only present on failure.
    "i2c": ("i2c_bmp_status_mask", "i2c_mag_status_mask", "i2c_write_failures",
            "i2c_read_failures", "i2c_failure_max_us", "i2c_hal_error_mask"),
    "slot": ("nav_max_us", "cycle_before_log_max_us", "missed_release_windows"),
    "imuErr": ("imu_no_new_sample", "imu_rejected_sample", "nav_fault_mask_seen"),
    "over": ("work_over_2ms",),
    "pidGap": ("pid_updates", "pid_sample_gap_max_us", "pid_sample_gaps_over_6ms"),
    "pos": ("pos_requested", "pos_active"),
    "rcMax": ("rc_window_peak_ms",),
    # Failure bits 1/2 late first poll/late after busy, 4/8/16/32 I2C
    # drain/trigger/status/data, 64/128 invalid compensation/altitude.
    # Reset-only bits 256 stale, 512 no sample, 1024 unhealthy without cause.
    "bmp": ("bmp_age_ms", "bmp_service_gap_max_us", "bmp_poll_elapsed_max_us",
            "bmp_not_ready_total", "bmp_failure_mask_window"),
    "bReset": ("bmp_arm_resets_window", "bmp_reset_reason_mask", "bmp_reset_age_max_ms"),
    "poll": ("radio_task_max_gap_us", "radio_service_max_gap_us"),
    "rc": ("rc_link_active", "rc_age_ms", "rc_max_age_ms", "rc_sequence"),
    "gate": ("arm_block_now", "arm_block_seen", "gesture_axes_seen", "est_block_seen"),
    "hold": ("gesture_peak_ms", "gesture_resets", "gesture_resets_total",
             "gesture_reset_block_mask", "gesture_reset_axes_mask"),
    "n": ("window_samples",),
    "win": ("window_us",),
    "dt": ("dt_min_us", "dt_max_us"),
    "workMax": ("work_max_us",),
    "late": ("late_cycles",),
    "acq": ("imu_produced", "imu_acquisition_gap_max_us", "imu_acquisition_max_us"),
    "fifo": ("imu_received", "imu_fifo_peak", "imu_dequeue_age_max_us",
             "imu_stale", "imu_wait_timeouts", "eskf_backlog_yields"),
    "navWall": ("nav_elapsed_total_us",),
    # DWT cycles per thousand, including IRQs charged to the interrupted task.
    "taskPm": ("rate_incl_irq_permille", "eskf_incl_irq_permille", "radio_incl_irq_permille",
               "uart_incl_irq_permille", "i2c_incl_irq_permille", "idle_incl_irq_permille"),
    "cmdGap": ("output_call_gap_min_us", "output_call_gap_max_us",
               "output_call_late", "sample_to_output_max_us"),
    "pred": ("predictor_max_us", "report_age_window_max_us",
             "aligned_total", "replayed_samples_total", "alignment_rejects_total"),
    "align": ("align_peak_mdeg", "align_peak_mmps", "align_peak_mm", "eskf_lag_max_us"),
    "imuDrop": ("imu_dropped_total",),
    "mem": ("stack_idle_words", "sram_uncommitted_bytes", "memory_sample_age_ms"),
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
    "sync": ("predictor_aligned_reports", "predictor_replayed_samples", "predictor_rejected_reports",
             "predictor_report_age_us", "predictor_report_age_max_us", "predictor_angle_error_mdeg",
             "predictor_velocity_error_mmps", "predictor_position_error_mm"),
}

FIELDNAMES = ["received_at", "source", "line_number", "record_type"]
FIELDNAMES += [column for columns in GROUPS.values() for column in columns]
FIELDNAMES += ["parse_errors", "raw_line"]
TOKEN = re.compile(r"\b([A-Za-z_]\w*)=(\S+)")


def parse_line(line, source="", line_number=0, received_at="", complete=True):
    """Parse one complete record; retain raw text and errors for partial/bad rows."""
    row = {"received_at": received_at, "source": source,
           "line_number": line_number, "raw_line": line}
    errors = []
    row["record_type"] = "rtos" if line.startswith("RTOS ") else "text"
    if row["record_type"] == "rtos":
        seen = set()
        for key, value in TOKEN.findall(line):
            if key in seen:
                errors.append("duplicate field: " + key)
            seen.add(key)
            if key not in GROUPS:
                continue  # Future fields are still preserved in raw_line.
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
    if not complete:
        row["record_type"] = "partial"
        errors.append("serial capture ended before newline")
    row["parse_errors"] = "; ".join(errors)
    return row


def open_csv(stem, directory=DATA_DIR):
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
    writer = csv.DictWriter(handle, fieldnames=FIELDNAMES)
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
            self.csv_path, self._file, self._writer = open_csv("RTOS-%s-%s" % (safe_port, stamp))
            atexit.register(self.close)
            print("--- CSV logging to %s" % self.csv_path)
        return self

    def _write_line(self, line, complete=True):
        self._line_number += 1
        if not line:
            return
        stamp = datetime.now(LOCAL_TIMEZONE).isoformat(timespec="milliseconds")
        self._writer.writerow(parse_line(line, str(self.options.get("port") or ""),
                                        self._line_number, stamp, complete))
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
