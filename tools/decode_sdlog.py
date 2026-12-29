r"""Decode droneF405 DataFlash BIN logs without external dependencies.

Auto-decode all new flights from SD card (skips already decoded indices):
  python -B tools/decode_sdlog.py

Re-decode a specific flight by number/prefix (auto-finds F026_*.BIN on SD):
  python -B tools/decode_sdlog.py F026

Explicit file decode (legacy compatible):
  python tools/decode_sdlog.py F000.BIN
  python -B tools/decode_sdlog.py F:\F020.BIN --split -o data\F020

One row per sample/event in capture order. No interpolation. Integer columns
retain firmware scaling and sentinels (INT_MIN / UINT_MAX for unavailable
scaled fields, 4095 for invalid motor output). t_us extends micros() wraps.
BARO, WIND, WVAR and GVZ use measurement epochs. Other *_us sensor clocks are raw uint32.
GPS/range sample times are estimates from receipt and configured delay.
ALT holds Z, RC and state flags at 100 Hz in split-rate logs. PERF is separate.
GVZ uses up-positive GPS minus prior Vz in m/s. Result 0 skipped (NaN),
1 accepted, 2 rejected. Join with SLOW by gps_seq. Empty GVZ is possible.
NAV clip_mask combines X/Y/Z bits since the previous NAV. Applied gains use
base * (1 + gain_blend1000/1000 * (scale - 1)), with D scale only for Kd.
"""
import argparse
import csv
import re
import struct
import sys
from collections import Counter
from contextlib import ExitStack
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_DATA_DIR = PROJECT_ROOT / "data"
WATERMARK_FILE = ".last_decoded"
LOG_NAME_RE = re.compile(r"^[Ff](\d+)(?:_.*)?\.bin$", re.IGNORECASE)
DIR_INDEX_RE = re.compile(r"^[Ff](\d+)(?:_.*)?$")

SYNC = b"\xa3\x95"
FMT = struct.Struct("<BB4s16s64s")
# FMT names in firmware order. Check field names as well as binary lengths
# so that an incompatible layout cannot silently shift the CSV columns.
FIELDS = {
    "FAST": ("R P Y Gx Gy Gz Ax Ay Az Alt TAlt Vz TVz Out Cmd",
             "roll_cd pitch_cd yaw_cd gyro_x_dps10 gyro_y_dps10 gyro_z_dps10 "
             "acc_x_mg acc_y_mg acc_z_mg alt_mm target_alt_mm vz_mm_s target_vz_mm_s "
             "throttle_us m1_us m2_us m3_us m4_us rc_throttle_cm_s rc_roll_cd "
             "rc_pitch_cd rc_yaw_dps10 state_flags"),
    "NAV": ("X Y TX TY VX VY TVX TVY FX FY CX CY Range FQ RQ",
            "x_cm y_cm target_x_cm target_y_cm vx_mm_s vy_mm_s target_vx_mm_s target_vy_mm_s "
            "flow_raw_x flow_raw_y flow_corr_x flow_corr_y range_mm flow_q range_q"),
    "NFUS": ("HPa BAlt Temp BX BY BZ PS VS FR GR GV Fus Why AP PP",
             "pressure_hpa baro_alt_mm temp_cd bias_x_cm_s2 bias_y_cm_s2 bias_z_cm_s2 "
             "pos_sigma_cm vel_sigma_cm_s flow_ratio100 gps_pos_ratio100 gps_vel_ratio100 "
             "fusion_flags fusion_reasons alt_phase pos_phase"),
    "SLOW": ("Lat Lon GAlt VN VE VD HAcc SAcc Fix Sat GFlg mV mA Lost",
             "lat_e7 lon_e7 gps_alt_mm vn_mm_s ve_mm_s vd_mm_s hacc_mm sacc_mm_s "
             "fix sats gps_flags vbat_mv current_ma rc_lost"),
    "PERF": ("PPS Gap Work Dt Idle SDcpu Late Drop Peak Wr10",
             "rc_pps rc_max_gap_ms work_max_us dt_max_us cpu_idle_pct cpu_sd_pct rate_late "
             "dropped ring_peak_bytes write_max_10us"),
    "EVT": ("Code Arm AP PP StopUS Mask Base CR CP CY",
            "event_code armed alt_phase pos_phase stop_us stop_mask stop_base_us "
            "stop_roll_us stop_pitch_us stop_yaw_us"),
    "WAIT": ("WaitMS Word Age Drop Range FQ RQ Phase Ctrl",
             "wait_ms wait_word wait_flow_age_ms input_drop_mask range_mm flow_q range_q "
             "wait_phase wait_control_flags"),
    "FDRP": ("Input RecvUS Mask Mm Age Skew FQ RQ Phase Ctrl",
             "input_seq receipt_us input_drop_mask range_mm range_age_ms skew_ms "
             "flow_q range_q input_phase input_control_flags"),
    "FLOW": ("Seq Sample Core MX MY PX PY VX VY RX RY Mm Skew Q St",
             "flow_seq sample_us core_us meas_x_rad_s meas_y_rad_s pred_x_rad_s pred_y_rad_s "
             "variance_x variance_y ratio_x ratio_y event_range_mm skew_ms event_q event_status"),
    "ZACC": ("AZ", "vertical_accel_cm_s2"),
    "ZCTL": ("BarUS RxUS RngUS Hov Int Tilt Corr Mix Src Clip",
             "baro_sample_us range_rx_us range_sample_us hover_us integral_us10 tilt_boost_us10 "
             "z_correction_us10 gain_blend1000 altitude_source_flags clip_mask"),
    "GTIM": ("RxUS GpsUS Seq", "gps_rx_us gps_sample_us gps_seq"),
    "ZPID": ("Rev KP VP VI VD PI D", "revision kp_pos_z kp_vel_z ki_vel_z kd_vel_z pi_scale d_scale"),
    "BARO": ("Core Z Comp Bias Inn S R Ratio Status",
             "core_us measurement_m pressure_correction_m baro_bias_m innovation_m "
             "innovation_variance_m2 measurement_variance_m2 test_ratio baro_status"),
    "WIND": ("Bar Seq Flg VX VY VZ FX FY BX BY Rng BA RA VA",
             "raw_baro_m wind_seq wind_flags body_vx_mm_s body_vy_mm_s body_vz_mm_s "
             "force_x_mm_s2 force_y_mm_s2 bias_x_mm_s2 bias_y_mm_s2 vertical_range_mm "
             "baro_age_100us range_age_100us velocity_age_100us"),
    "DRAG": ("WX WY R P Y IX IY TX TY Gyr Rho SA Win Sess",
             "wind_x_mm_s wind_y_mm_s roll_cd pitch_cd yaw_cd drag_innov_x_mm_s2 "
             "drag_innov_y_mm_s2 drag_ratio_x1000 drag_ratio_y1000 gyro_norm_mrad_s "
             "density_g_m3 sacc_mm_s imu_window_us session"),
    "WVAR": ("VarX VarY", "wind_var_x_m2_s2 wind_var_y_m2_s2"),
    "MAG": ("MX MY MZ Err Norm ErrCd YSig St Flg Rej",
            "mag_x mag_y mag_z mag_err mag_norm hdg_err_cd yaw_sig_cd mag_status mag_flags hdg_rej"),
}
GROUPS = {"FAST": ("FAST", "ZACC"), "NAV": ("NAV", "NFUS", "ZCTL", "MAG"),
          "SLOW": ("SLOW", "PERF", "GTIM"), "EVT": ("EVT", "WAIT", "FLOW", "FDRP"),
          "ZPID": ("ZPID",), "BARO": ("BARO",), "WIND": ("WIND", "DRAG"), "WVAR": ("WVAR",)}
# ALT replaces ZACC and moves the packed RC word out of FAST.
SPLIT_FIELDS = {k: v for k, v in FIELDS.items() if k != "ZACC"}
SPLIT_FIELDS.update({
    "FAST": ("R P Y Gx Gy Gz Ax Ay Az Out",
             "roll_cd pitch_cd yaw_cd gyro_x_dps10 gyro_y_dps10 gyro_z_dps10 "
             "acc_x_mg acc_y_mg acc_z_mg throttle_us m1_us m2_us m3_us m4_us"),
    "ALT": ("Alt TAlt Vz TVz AZ Cmd",
            "alt_mm target_alt_mm vz_mm_s target_vz_mm_s vertical_accel_cm_s2 "
            "rc_throttle_cm_s rc_roll_cd rc_pitch_cd rc_yaw_dps10 state_flags"),
    "POS": ("Roll Pitch IX IY", "pos_roll_cmd_cd pos_pitch_cmd_cd pos_integral_x_cd pos_integral_y_cd"),
    "ZSIG": ("Z VZ", "z_sigma_cm vz_sigma_cm_s"),
    "GVZ": ("Seq Inn Ratio Result", "gps_seq gps_vz_innovation_m_s gps_vz_test_ratio gps_vz_result"),
    "BARO": ("Core Z Comp Bias Inn S R Ratio KZ KV Status",
             "core_us measurement_m pressure_correction_m baro_bias_m innovation_m "
             "innovation_variance_m2 measurement_variance_m2 test_ratio baro_gain_z baro_gain_vz baro_status"),
    "GQL": ("VAcc PDOP QFail QStr HFlg HPrg",
            "vacc_mm pdop100 gps_q_fail gps_q_strict home_flags home_prog"),
})
SPLIT_GROUPS = {**GROUPS, "FAST": ("FAST",), "ALT": ("ALT",),
                "NAV": GROUPS["NAV"] + ("POS",), "SLOW": ("SLOW", "GTIM", "GQL"),
                "PERF": ("PERF",), "ZSIG": ("ZSIG",), "GVZ": ("GVZ",)}
LEGACY = {"FAST", "NAV", "NFUS", "SLOW", "PERF", "EVT", "WAIT", "FDRP", "FLOW"}
NO_MAG = set(FIELDS) - {"MAG"}
NO_GQL = set(SPLIT_FIELDS) - {"GQL"}
WIND_FLAGS = ("armed eskf_ready imu_att_ok velocity_ok baro_ok range_ok imu_raw_ok wind_valid "
              "velocity_gps velocity_flow_ekf drag_enabled terrain_uncertain bias_ok clipped "
              "rotation_fast saturated").split()
SOURCE_FLAGS = ("range_owns_z terrain_candidate terrain_mode range_fresh baro_bias_only "
                "alt_baro_test last_gps_vz_accepted").split()
EVENTS = {1: "ARM", 2: "DISARM", 3: "MOTOR_STOP", 4: "MANUAL_START", 5: "MANUAL_STOP"}
FLAGS = ("armed arm_switch pos_requested pos_active alt_hold alt_braking auto_land "
         "alt_degraded laser_healthy laser_aid imu_raw_ok imu_att_ok eskf_ready "
         "eskf_healthy height_valid xy_valid").split()


def read_formats(stream):
    formats = {}
    columns = {}
    for _ in range(len(SPLIT_FIELDS) + 1):
        start = stream.tell()
        if stream.read(3) != SYNC + b"\x80":
            stream.seek(start)
            break
        kind, size, name, fmt, labels = FMT.unpack(stream.read(FMT.size))
        name, fmt, labels = [x.rstrip(b"\0").decode("ascii") for x in (name, fmt, labels)]
        if kind == 128 and (size, name, fmt) == (89, "FMT", "BBnNZ"):
            continue
        columns[name] = labels.split(",")
        if name == "MAG" and fmt == "IhhhHhHBBB":
            fmt = "IhhhHHhHBBB"  # tolerate typo in first MAG diagnostic build
        if not fmt.startswith("I") or set(fmt) - set("IBhHiQf") or len(fmt) != len(labels.split(",")):
            raise ValueError(f"Unsupported FMT types for {name}")
        body = struct.Struct("<" + fmt)
        if size != 3 + body.size or kind in formats:
            raise ValueError(f"Invalid length or duplicate ID for {name}")
        formats[kind] = name, body
    names = {name for name, _ in formats.values()}
    if len(names) != len(formats) or names not in (LEGACY, NO_MAG, set(FIELDS), NO_GQL, set(SPLIT_FIELDS)):
        raise ValueError("Incomplete FMT table")
    schema = SPLIT_FIELDS if "ALT" in names else FIELDS
    for name in names:
        if columns[name] != ["TimeUS"] + schema[name][0].split():
            raise ValueError(f"Unexpected FMT columns for {name!r}")
    return formats


def packets(stream, formats):
    split_rate = any(name == "ALT" for name, _ in formats.values())
    schema = SPLIT_FIELDS if split_rate else FIELDS
    while True:
        offset = stream.tell()
        header = stream.read(3)
        if not header:
            return
        if len(header) < 3:
            raise ValueError(f"Incomplete header at byte {offset}")
        if header[:2] != SYNC or header[2] not in formats:
            raise ValueError(f"Invalid packet at byte {offset}")
        name, body = formats[header[2]]
        data = stream.read(body.size)
        if len(data) != body.size:
            raise ValueError(f"Incomplete {name} at byte {offset}")
        stamp, *values = body.unpack(data)
        commands = values.pop() if name == ("ALT" if split_rate else "FAST") else None
        if name == "FAST":
            outputs = values.pop()
            values.extend((outputs >> shift) & 4095 for shift in range(0, 60, 12))
        if commands is not None:
            values.extend((((commands >> shift) & 4095) ^ 2048) - 2048 for shift in range(0, 48, 12))
            values.append(commands >> 48)
        yield name, stamp, dict(zip(schema[name][1].split(), values))


def rows(stream, formats):
    records = packets(stream, formats)
    present = {name for name, _ in formats.values()}
    groups = SPLIT_GROUPS if "ALT" in present else GROUPS
    last = None
    for name, stamp, fields in records:
        if name not in groups and name not in ("WAIT", "FLOW", "FDRP"):
            raise ValueError(f"Unexpected {name} at {stamp}")
        paired = groups[name][1:] if name in ("FAST", "NAV", "SLOW", "WIND") else ()
        for expected in paired:
            if expected not in present:
                continue
            extra, time, values = next(records, (None, None, None))
            if extra != expected or time != stamp:
                raise ValueError(f"Missing {expected} for {name} at {stamp}")
            fields.update(values)
        if "state_flags" in fields:
            fields.update({key: (fields["state_flags"] >> i) & 1 for i, key in enumerate(FLAGS)})
        if name == "WIND":
            fields.update({key: (fields["wind_flags"] >> i) & 1 for i, key in enumerate(WIND_FLAGS)})
        if name == "NAV" and "ZCTL" in present:
            fields.update({key: (fields["altitude_source_flags"] >> i) & 1 for i, key in enumerate(SOURCE_FLAGS)})
        if name == "BARO":
            fields["fusion_result"] = fields["baro_status"] >> 4
        if name == "EVT":
            fields["event"] = EVENTS.get(fields["event_code"], "UNKNOWN")
        if name in ("WAIT", "FLOW", "FDRP"):
            fields["event"] = {"WAIT": "POS_WAIT", "FLOW": "FLOW_REJECT", "FDRP": "FLOW_INPUT_DROP"}[name]
            name = "EVT"
        # Different tasks may publish adjacent samples slightly out of order.
        if last is None:
            last = stamp
        last += ((stamp - last + 2**31) % 2**32) - 2**31
        yield {"type": name, "t_us": last, **fields}


def decode(source, directory, split):
    if source.suffix.lower() != ".bin":
        raise ValueError("Expected a .BIN file")
    counts = Counter()
    with source.open("rb") as stream, ExitStack() as stack:
        formats = read_formats(stream)
        present = {name for name, _ in formats.values()}
        schema, layout = (SPLIT_FIELDS, SPLIT_GROUPS) if "ALT" in present else (FIELDS, GROUPS)
        groups = [name for name in layout if name in present]
        directory.mkdir(parents=True, exist_ok=True)
        writers = {}
        for group in groups if split else ["ALL"]:
            path = directory / (source.stem + (f"_{group}" if split else "") + ".csv")
            target = stack.enter_context(path.open("w", newline="", encoding="utf-8"))
            columns = ["type", "t_us"]
            for key in groups if not split else [group]:
                if key == "EVT":
                    columns.append("event")
                for name in layout[key]:
                    if name in present:
                        columns.extend(schema[name][1].split())
                if key == ("ALT" if "ALT" in present else "FAST"):
                    columns.extend(FLAGS)
                if key == "WIND":
                    columns.extend(WIND_FLAGS)
                if key == "NAV" and "ZCTL" in present:
                    columns.extend(SOURCE_FLAGS)
                if key == "BARO":
                    columns.append("fusion_result")
            writers[group] = csv.DictWriter(target, list(dict.fromkeys(columns)))
            writers[group].writeheader()
        for row in rows(stream, formats):
            writers[row["type"] if split else "ALL"].writerow(row)
            counts[row["type"]] += 1
    return counts


def parse_log_index(name):
    match = LOG_NAME_RE.match(name)
    return int(match.group(1)) if match else None


def list_sd_logs(folder):
    items = []
    try:
        entries = list(folder.iterdir())
    except OSError:
        return items
    for entry in entries:
        if entry.is_file():
            idx = parse_log_index(entry.name)
            if idx is not None:
                items.append((idx, entry))
    items.sort(key=lambda pair: (pair[0], pair[1].name))
    return items


def find_sd_drive(preferred="F:\\"):
    pref = Path(preferred)
    if pref.exists():
        return pref
    for letter in "DEFGHIJKLMNOPQRSTUVWXYZ":
        root = Path(f"{letter}:\\")
        if root != pref and root.exists() and list_sd_logs(root):
            return root
    return pref


def read_watermark(data_dir):
    marker = data_dir / WATERMARK_FILE
    if marker.is_file():
        try:
            return int(marker.read_text(encoding="utf-8").strip())
        except ValueError:
            pass
    # First run without marker: seed from highest existing Fxxx* folder in data_dir.
    highest = -1
    if data_dir.is_dir():
        for entry in data_dir.iterdir():
            if entry.is_dir():
                match = DIR_INDEX_RE.match(entry.name)
                if match:
                    highest = max(highest, int(match.group(1)))
    return highest


def write_watermark(data_dir, index):
    data_dir.mkdir(parents=True, exist_ok=True)
    (data_dir / WATERMARK_FILE).write_text(f"{index}\n", encoding="utf-8")


def resolve_single_target(raw_target, sd_root):
    candidate = Path(raw_target)
    if candidate.is_file():
        return candidate, False
    text = raw_target.strip()
    # Shorthand like "F026" or "26" -> search SD card root (and data_dir fallback).
    short = re.match(r"^[Ff]?(\d+)$", text)
    if short:
        want = int(short.group(1))
        for idx, path in list_sd_logs(sd_root):
            if idx == want:
                return path, True
        raise FileNotFoundError(f"Could not find F{want:03d}*.BIN on {sd_root}")
    # Path like "F:\F026" or "F:\F026.BIN" when actual file on card is "F:\F026_YYYYMMDD_HHMMSS.BIN".
    parent = candidate.parent if str(candidate.parent) not in ("", ".") else sd_root
    stem = candidate.stem if candidate.suffix.lower() == ".bin" else candidate.name
    prefix_match = DIR_INDEX_RE.match(stem)
    if prefix_match and parent.exists():
        want = int(prefix_match.group(1))
        for idx, path in list_sd_logs(parent):
            if idx == want:
                return path, candidate.suffix == ""
    raise FileNotFoundError(f"Log file not found: {raw_target}")


def format_counts(totals):
    shown = [f"{key}={totals[key]}" for key in SPLIT_GROUPS if totals.get(key)]
    if not shown:
        shown = [f"{key}={totals[key]}" for key in GROUPS]
    return " ".join(shown)


def auto_decode_new(sd_root, data_dir):
    if not sd_root.exists():
        sys.exit(f"SD card drive not found ({sd_root}). Plug in the SD card or pass --drive E:\\")
    logs = list_sd_logs(sd_root)
    if not logs:
        print(f"No F*.BIN log files found on {sd_root}")
        return
    last_idx = read_watermark(data_dir)
    max_sd_idx = logs[-1][0]
    if last_idx >= 0 and max_sd_idx < last_idx:
        print(f"Card index reset detected (max on SD is F{max_sd_idx:03d} < previous F{last_idx:03d}); resetting watermark.")
        last_idx = -1
    pending = [(idx, path) for idx, path in logs if idx > last_idx]
    if not pending:
        print(f"No new logs on {sd_root} (latest is {logs[-1][1].name}, watermark=F{last_idx:03d}).")
        return
    print(f"Found {len(pending)} new flight log(s) on {sd_root} (after F{max(last_idx, 0):03d}):")
    for idx, src in pending:
        out_dir = data_dir / src.stem
        print(f"  -> Decoding {src.name} -> {out_dir.relative_to(PROJECT_ROOT) if out_dir.is_relative_to(PROJECT_ROOT) else out_dir} ...")
        totals = decode(src, out_dir, split=True)
        write_watermark(data_dir, idx)
        print(f"     OK: {format_counts(totals)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", nargs="?", help="BIN path or flight ID (e.g. F026). Omit to auto-decode new logs from SD.")
    parser.add_argument("--split", action="store_true", help="Write one CSV per group, including tuning data when present")
    parser.add_argument("-o", "--output", type=Path, help="Output directory (default: data/<full_stem> in auto/short mode, or next to BIN)")
    parser.add_argument("--drive", default="F:\\", help="SD card drive root for auto/shorthand mode (default: F:\\)")
    args = parser.parse_args()
    sd_drive = find_sd_drive(args.drive)
    try:
        if not args.source:
            auto_decode_new(sd_drive, args.output or DEFAULT_DATA_DIR)
        else:
            src_path, shorthand = resolve_single_target(args.source, sd_drive)
            do_split = args.split or shorthand
            out_dir = args.output or ((DEFAULT_DATA_DIR / src_path.stem) if shorthand else src_path.parent)
            totals = decode(src_path, out_dir, do_split)
            print(f"{src_path.name} -> {out_dir}: {format_counts(totals)}")
    except (OSError, ValueError, struct.error) as exc:
        sys.exit(f"Decode failed: {exc}. Only complete rows before this error may have been saved.")
