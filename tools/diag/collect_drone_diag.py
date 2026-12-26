# -*- coding: utf-8 -*-
"""
Raw diagnostic data collector for droneF405.
Writes ONLY to %TEMP%\\drone_diag_pack.md.
Does NOT modify any file inside droneF405/.
"""
import csv
import datetime as dt
import hashlib
import os
import re
import statistics
import subprocess
import sys
from collections import Counter, defaultdict

REPO = r"C:\Users\Admin\Documents\PlatformIO\Projects\droneF405"
TEMP = os.environ.get("TEMP", r"C:\Users\Admin\AppData\Local\Temp")
OUT_PATH = os.path.join(TEMP, "drone_diag_pack.md")

PRIORITY_FILES = [
    ("Dshot4F405.cpp", "src/Dshot4F405.cpp"),
    ("Dshot4F405.h", "include/Dshot4F405.h"),
    ("EscDshot.cpp", "src/EscDshot.cpp"),
    ("EscDshot.h", "include/EscDshot.h"),
    ("MotorMixer.cpp", "src/MotorMixer.cpp"),
    ("AttitudeController.cpp", "src/AttitudeController.cpp"),
    ("FlightManager.cpp", "src/FlightManager.cpp"),
    ("AppTasks.cpp", "src/AppTasks.cpp"),
    ("main.cpp", "src/main.cpp"),
    ("AppConfig.h", "include/AppConfig.h"),
    ("AltitudeControlConfig.h", "include/AltitudeControlConfig.h"),
    ("STM32FreeRTOSConfig.h", "include/STM32FreeRTOSConfig.h"),
    ("Pins.h", "include/Pins.h"),
    ("platformio.ini", "platformio.ini"),
    ("ldscript_ccm.ld", "ldscript_ccm.ld"),
]

CSV_FILES = [
    "RTOS-COM4-20261213-093740.csv",
    "RTOS-COM4-20261213-095326.csv",
    "RTOS-COM4-20261213-125626.csv",
    "RTOS-COM4-20261213-131345.csv",
    "RTOS-COM4-20261218-184524.csv",
    "RTOS-COM4-20261218-185232.csv",
    "RTOS-COM4-20261218-202617.csv",
]


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def run_cmd(args, cwd=REPO):
    p = subprocess.run(
        args,
        cwd=cwd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    return p.returncode, p.stdout, p.stderr


def backup_path_for(backup_name, fname):
    if backup_name == "Tune Kalman 19":
        if fname.endswith(".h"):
            return os.path.join(REPO, "Tune Kalman 19", "Tune Kalman 19 h", fname)
        return os.path.join(REPO, "Tune Kalman 19", fname)
    if backup_name == "Tune RTOS":
        if fname.endswith(".h"):
            return os.path.join(REPO, "Tune RTOS", "Tune RTOS h", fname)
        return os.path.join(REPO, "Tune RTOS", fname)
    if backup_name == "Dshot RTOS":
        return os.path.join(REPO, "Dshot RTOS", fname)
    raise ValueError(backup_name)


def collect_task1(out):
    out.append("# 1. SHA-256 & `diff -u` so sánh file ưu tiên")
    out.append("")
    out.append(f"- Repo: `{REPO}`")
    out.append("- So sánh hướng: `<backup>` -> `<current>` (bỏ qua khác biệt CRLF/LF và dòng trống khi hiển thị diff).")
    out.append("")

    # Table overview
    backups = ["Tune Kalman 19", "Tune RTOS", "Dshot RTOS"]
    out.append("## 1.1 Bảng tóm tắt SHA-256")
    out.append("")
    out.append("| File | Current SHA-256 (12) | Tune Kalman 19 | Tune RTOS | Dshot RTOS |")
    out.append("|---|---|---|---|---|")

    diffs_to_emit = []

    for fname, rel_cur in PRIORITY_FILES:
        cur_path = os.path.join(REPO, rel_cur.replace("/", os.sep))
        cur_exists = os.path.isfile(cur_path)
        cur_sha = sha256_file(cur_path) if cur_exists else None
        row = [f"`{rel_cur}`", f"`{cur_sha[:12]}`" if cur_sha else "MISSING"]

        for bname in backups:
            bpath = backup_path_for(bname, fname)
            if not os.path.isfile(bpath):
                row.append("MISSING")
                continue
            b_sha = sha256_file(bpath)
            if cur_sha and b_sha == cur_sha:
                row.append("IDENTICAL")
                continue
            # Check line-ending-only or blank-line-only difference
            with open(cur_path, "rb") as fc, open(bpath, "rb") as fb:
                bc, bb = fc.read(), fb.read()
            if bc.replace(b"\r\n", b"\n") == bb.replace(b"\r\n", b"\n"):
                row.append(f"CRLF/LF only (`{b_sha[:12]}`)")
                continue
            # Blank-line ignoring diff via git diff --no-index
            rc, stdout, stderr = run_cmd(
                [
                    "git",
                    "-c",
                    "core.safecrlf=false",
                    "diff",
                    "--no-index",
                    "-u",
                    "--ignore-blank-lines",
                    "--ignore-cr-at-eol",
                    bpath,
                    cur_path,
                ]
            )
            if stdout.strip() == "":
                row.append(f"BLANK-LINE/EOL only (`{b_sha[:12]}`)")
                continue
            plus_cnt = sum(1 for ln in stdout.splitlines() if ln.startswith("+") and not ln.startswith("+++"))
            minus_cnt = sum(1 for ln in stdout.splitlines() if ln.startswith("-") and not ln.startswith("---"))
            row.append(f"DIFF (+{plus_cnt}/-{minus_cnt}, `{b_sha[:12]}`)")
            rel_bak = os.path.relpath(bpath, REPO).replace("\\", "/")
            diffs_to_emit.append((bname, fname, rel_bak, rel_cur, b_sha, cur_sha, stdout))

        out.append("| " + " | ".join(row) + " |")

    out.append("")
    out.append("## 1.2 Chi tiết SHA-256 đầy đủ & `diff -u` (chỉ các file khác nhau)")
    out.append("")

    # Also list identical explicitly per instruction: "File trùng SHA-256 chỉ ghi tên + trạng thái trùng"
    for bname in backups:
        out.append(f"### So sánh với `{bname}/`")
        out.append("")
        ident_list = []
        missing_list = []
        eol_list = []
        for fname, rel_cur in PRIORITY_FILES:
            cur_path = os.path.join(REPO, rel_cur.replace("/", os.sep))
            bpath = backup_path_for(bname, fname)
            if not os.path.isfile(bpath):
                missing_list.append(fname)
                continue
            cur_sha = sha256_file(cur_path)
            b_sha = sha256_file(bpath)
            if cur_sha == b_sha:
                ident_list.append((fname, cur_sha))
            else:
                with open(cur_path, "rb") as fc, open(bpath, "rb") as fb:
                    bc, bb = fc.read(), fb.read()
                if bc.replace(b"\r\n", b"\n") == bb.replace(b"\r\n", b"\n"):
                    eol_list.append((fname, b_sha, cur_sha, "CRLF/LF only"))
                else:
                    rc, stdout, _ = run_cmd(
                        [
                            "git",
                            "-c",
                            "core.safecrlf=false",
                            "diff",
                            "--no-index",
                            "-u",
                            "--ignore-blank-lines",
                            "--ignore-cr-at-eol",
                            bpath,
                            cur_path,
                        ]
                    )
                    if stdout.strip() == "":
                        eol_list.append((fname, b_sha, cur_sha, "blank-line/EOL only"))
        if ident_list:
            out.append("- Trùng SHA-256 (IDENTICAL): " + ", ".join(f"`{f}`" for f, _ in ident_list))
        if eol_list:
            out.append("- Chỉ khác CRLF/LF hoặc dòng trống: " + ", ".join(f"`{f}` ({note})" for f, _, _, note in eol_list))
        if missing_list:
            out.append("- Không có trong backup: " + ", ".join(f"`{f}`" for f in missing_list))
        out.append("")

        b_diffs = [d for d in diffs_to_emit if d[0] == bname]
        if not b_diffs:
            out.append("_Không có file nào khác nội dung thực tế._")
            out.append("")
            continue
        for _, fname, rel_bak, rel_cur, b_sha, cur_sha, diff_txt in b_diffs:
            out.append(f"#### `{rel_bak}` vs `{rel_cur}`")
            out.append(f"- Backup SHA-256: `{b_sha}`")
            out.append(f"- Current SHA-256: `{cur_sha}`")
            out.append("")
            # Clean absolute paths in diff header for readability
            cleaned_lines = []
            for ln in diff_txt.splitlines():
                if ln.startswith("diff --git "):
                    cleaned_lines.append(f"diff --git a/{rel_bak} b/{rel_cur}")
                elif ln.startswith("--- "):
                    cleaned_lines.append(f"--- a/{rel_bak}")
                elif ln.startswith("+++ "):
                    cleaned_lines.append(f"+++ b/{rel_cur}")
                elif ln.startswith("index "):
                    continue
                else:
                    cleaned_lines.append(ln)
            out.append("```diff")
            out.extend(cleaned_lines)
            out.append("```")
            out.append("")


def collect_task2(out):
    out.append("# 2. Git log & commit liên quan DShot, RTOS, CPU load, compiler flag/`-O3`, CCMRAM, linker")
    out.append("")

    _, total_commits, _ = run_cmd(["git", "rev-list", "--count", "HEAD"])
    out.append(f"- Tổng số commit: `{total_commits.strip()}`")
    out.append("")

    out.append("## 2.1 `git status --short` (trạng thái working tree hiện tại)")
    out.append("```text")
    _, st, _ = run_cmd(["git", "status", "--short"])
    out.append(st.rstrip() if st.strip() else "(clean)")
    out.append("```")
    out.append("")

    out.append("## 2.2 `git diff --stat` (thay đổi chưa commit)")
    out.append("```text")
    _, dst, _ = run_cmd(["git", "diff", "--stat"])
    out.append(dst.rstrip() if dst.strip() else "(none)")
    out.append("```")
    out.append("")

    out.append("## 2.3 `git log --oneline -n 30`")
    out.append("```text")
    _, gl, _ = run_cmd(["git", "log", "--oneline", "-n", "30"])
    out.append(gl.rstrip())
    out.append("```")
    out.append("")

    out.append("## 2.4 `git show --stat` và dòng diff khớp từ khóa cho các commit liên quan")
    out.append("")

    kw_groups = {
        "DSHOT": re.compile(r"(dshot|Dshot4F405|EscDshot|DMA2_Stream5|TIM1\b)", re.I),
        "RTOS": re.compile(r"(rtos|freertos|STM32FreeRTOSConfig|AppTasks|vTask|xTask|uxTask)", re.I),
        "CPU_LOAD": re.compile(r"(cpu[_\s]?load|cpu_idle|cpu_rate|cpu_background|dshot_irq_percent|observed_cycles|vApplicationIdleHook)", re.I),
        "COMPILER_OPT": re.compile(r"(-O3\b|-O2\b|-Os\b|-O1\b|-Ofast\b|build_flags|build_unflags|platformio\.ini|optimize)", re.I),
        "CCMRAM_LINKER": re.compile(r"(ccmram|ccm_ram|CcmRam|\.ccmram|ldscript|\.ld\b|linker|-Wl,-T)", re.I),
    }

    _, hashes_txt, _ = run_cmd(["git", "log", "--format=%H|%ad|%s", "--date=short", "-n", "30"])
    commit_lines = [ln for ln in hashes_txt.splitlines() if ln.strip()]

    for ln in commit_lines:
        h, date_s, subj = ln.split("|", 2)
        short_h = h[:7]
        _, files_txt, _ = run_cmd(["git", "show", "--name-only", "--format=", h])
        files_list = [f.strip() for f in files_txt.splitlines() if f.strip()]
        _, patch_txt, _ = run_cmd(["git", "show", "--unified=0", "--format=", h])

        matched_cats = set()
        # Check subject
        for cat, rx in kw_groups.items():
            if rx.search(subj):
                matched_cats.add(cat)
        # Check filenames (avoid matching backup folders that just contain "RTOS" in folder name unless it's a priority file)
        for fp in files_list:
            norm_fp = fp.replace("\\", "/")
            if norm_fp.startswith("src/") or norm_fp.startswith("include/") or "/" not in norm_fp:
                for cat, rx in kw_groups.items():
                    if rx.search(norm_fp):
                        matched_cats.add(cat)
        # Check diff lines ONLY for repo active files (src/, include/, root)
        in_active_file = None
        matched_diff_samples = []
        for pln in patch_txt.splitlines():
            if pln.startswith("diff --git "):
                m = re.search(r" b/(.+)$", pln)
                f = m.group(1) if m else ""
                if f.startswith("src/") or f.startswith("include/") or "/" not in f:
                    in_active_file = f
                else:
                    in_active_file = None
                continue
            if in_active_file is None:
                continue
            if (pln.startswith("+") and not pln.startswith("+++")) or (pln.startswith("-") and not pln.startswith("---")):
                for cat, rx in kw_groups.items():
                    if rx.search(pln):
                        matched_cats.add(cat)
                        if len(matched_diff_samples) < 40:
                            matched_diff_samples.append(f"[{cat}] {in_active_file}: {pln[:180]}")
                        break

        if not matched_cats:
            continue

        cats_str = ", ".join(sorted(matched_cats))
        out.append(f"### `{short_h}` ({date_s}) — {subj}")
        out.append(f"- Nhóm khớp: `{cats_str}`")
        _, stat_txt, _ = run_cmd(["git", "show", "--stat", "--format=", h])
        out.append("```text")
        stat_lines = stat_txt.rstrip().splitlines()
        if len(stat_lines) > 45:
            out.extend(stat_lines[:40])
            out.append(f"... ({len(stat_lines) - 41} file khác) ...")
            out.append(stat_lines[-1])
        else:
            out.extend(stat_lines)
        out.append("```")
        if matched_diff_samples:
            out.append("<details><summary>Dòng diff tiêu biểu khớp từ khóa (tối đa 40 dòng)</summary>")
            out.append("")
            out.append("```diff")
            out.extend(matched_diff_samples)
            out.append("```")
            out.append("</details>")
            out.append("")
        else:
            out.append("")

    # Also emit concise diff for uncommitted working tree changes to src/AppTasks.cpp if any
    _, app_diff, _ = run_cmd(["git", "diff", "-u", "--", "src/AppTasks.cpp", "src/RadioLink.cpp", "include/RadioLink.h"])
    if app_diff.strip():
        out.append("### Working tree (chưa commit): `src/AppTasks.cpp`, `src/RadioLink.cpp`, `include/RadioLink.h`")
        out.append("```diff")
        lines = app_diff.splitlines()
        if len(lines) > 200:
            out.extend(lines[:200])
            out.append(f"... (cắt bớt, tổng {len(lines)} dòng) ...")
        else:
            out.extend(lines)
        out.append("```")
        out.append("")


def parse_iso(ts):
    if not ts:
        return None
    try:
        return dt.datetime.fromisoformat(ts)
    except Exception:
        return None


def to_int(v):
    if v is None or v == "":
        return None
    try:
        return int(v)
    except Exception:
        try:
            return int(float(v))
        except Exception:
            return None


def to_float(v):
    if v is None or v == "":
        return None
    try:
        return float(v)
    except Exception:
        return None


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    idx = min(len(s) - 1, max(0, int(round((p / 100.0) * (len(s) - 1)))))
    return s[idx]


def fmt_stats_int(vals):
    if not vals:
        return "n=0"
    nz = sum(1 for x in vals if x != 0)
    return f"n={len(vals)}, min={min(vals)}, med={statistics.median(vals):.1f}, max={max(vals)}, nz={nz}"


def is_nonzero_hex(v):
    if v is None:
        return False
    s = v.strip()
    if s == "" or s.lower() == "0x0":
        return False
    try:
        return int(s, 16) != 0
    except Exception:
        return s.strip("0") != ""


def parse_raw_extras(raw_line):
    """Extract only structured telemetry counters from raw_line; NEVER return raw_line verbatim."""
    res = {}
    if not raw_line:
        return res
    for key in ("pollMaxUs", "rxFull", "staleDrain", "ackReject"):
        m = re.search(rf"\b{key}=(-?\d+)\b", raw_line)
        if m:
            res[key] = int(m.group(1))
    return res


def collect_task3(out):
    out.append("# 3. Thống kê 7 file CSV trong `data/` (không in nguyên văn CSV thô)")
    out.append("")

    # Compare schemas across all 7 files
    headers = {}
    for fname in CSV_FILES:
        p = os.path.join(REPO, "data", fname)
        with open(p, "r", encoding="utf-8-sig", errors="replace", newline="") as f:
            r = csv.reader(f)
            headers[fname] = next(r)

    out.append("## 3.1 Tổng quan schema 7 CSV")
    out.append("")
    base_name = CSV_FILES[0]
    base_hdr = headers[base_name]
    out.append(f"- Baseline: `{base_name}` ({len(base_hdr)} cột)")
    for fname in CSV_FILES[1:]:
        h = headers[fname]
        added = [c for c in h if c not in base_hdr]
        removed = [c for c in base_hdr if c not in h]
        out.append(f"- `{fname}`: {len(h)} cột | +`{added}` | -`{removed}`")
    out.append("")

    # Relevant columns
    rel_rx = re.compile(
        r"(armed|arm_switch|motor|pkt|packet|pb9|dshot|dma|stop|disarm|error|fault|late|drop|timeout|fail|reject|latch|parse|irq|cpu|block_mask|phase|base_throttle|correction_us|rf_rc_lost|rf_rc_gap)",
        re.I,
    )
    all_cols_union = []
    for fname in CSV_FILES:
        for c in headers[fname]:
            if c not in all_cols_union and c != "raw_line":
                all_cols_union.append(c)
    rel_cols = [c for c in all_cols_union if rel_rx.search(c)]
    out.append("- Các cột liên quan armed/motorUs/packet/DMA/lỗi có mặt trong bộ CSV:")
    out.append("  " + ", ".join(f"`{c}`" for c in rel_cols))
    out.append("")

    # Process each CSV
    for csv_idx, fname in enumerate(CSV_FILES, start=2):
        p = os.path.join(REPO, "data", fname)
        fsize = os.path.getsize(p)
        with open(p, "r", encoding="utf-8-sig", errors="replace", newline="") as f:
            r = csv.DictReader(f)
            cols = list(r.fieldnames or [])
            rows = list(r)

        out.append(f"## 3.{csv_idx} `{fname}`")
        out.append(f"- Kích thước file: `{fsize}` bytes | Tổng số dòng dữ liệu: `{len(rows)}` | Số cột: `{len(cols)}`")
        if not rows:
            out.append("_File không có dữ liệu._")
            out.append("")
            continue

        # record_type counts
        rt_cnt = Counter((row.get("record_type") or "").strip() for row in rows)
        out.append("- Phân bố `record_type`: " + ", ".join(f"`{k}`={v}" for k, v in rt_cnt.items()))

        # Time range
        ts_list = [parse_iso(row.get("received_at", "")) for row in rows]
        ts_valid = [t for t in ts_list if t is not None]
        if ts_valid:
            elapsed_s = (ts_valid[-1] - ts_valid[0]).total_seconds()
            rx_deltas_ms = [(ts_valid[i] - ts_valid[i - 1]).total_seconds() * 1000.0 for i in range(1, len(ts_valid))]
            out.append(
                f"- `received_at`: `{ts_valid[0].isoformat()}` -> `{ts_valid[-1].isoformat()}` "
                f"(elapsed={elapsed_s:.3f}s)"
            )
            if rx_deltas_ms:
                out.append(
                    f"- Chu kỳ `received_at` (ms): min={min(rx_deltas_ms):.1f}, "
                    f"med={statistics.median(rx_deltas_ms):.1f}, p95={pct(rx_deltas_ms, 95):.1f}, "
                    f"max={max(rx_deltas_ms):.1f}"
                )
        uptimes = [to_int(row.get("uptime_ms")) for row in rows]
        up_valid = [u for u in uptimes if u is not None]
        if up_valid:
            up_deltas = [up_valid[i] - up_valid[i - 1] for i in range(1, len(up_valid))]
            neg_up = sum(1 for d in up_deltas if d < 0)
            out.append(f"- `uptime_ms`: `{up_valid[0]}` -> `{up_valid[-1]}` (delta={up_valid[-1]-up_valid[0]} ms, reset/negative_deltas={neg_up})")
            if up_deltas:
                pos_deltas = [d for d in up_deltas if d >= 0]
                if pos_deltas:
                    out.append(
                        f"- Chu kỳ `uptime_ms` (ms): min={min(pos_deltas)}, "
                        f"med={statistics.median(pos_deltas):.1f}, p95={pct(pos_deltas, 95)}, "
                        f"max={max(pos_deltas)}"
                    )
        win_vals = [to_int(row.get("window_us")) for row in rows if to_int(row.get("window_us")) is not None]
        dt_min_vals = [to_int(row.get("dt_min_us")) for row in rows if to_int(row.get("dt_min_us")) is not None]
        dt_max_vals = [to_int(row.get("dt_max_us")) for row in rows if to_int(row.get("dt_max_us")) is not None]
        work_vals = [to_int(row.get("work_max_us")) for row in rows if to_int(row.get("work_max_us")) is not None]
        if win_vals:
            out.append(
                f"- `window_us`: {fmt_stats_int(win_vals)} | "
                f"`dt_min_us`: min={min(dt_min_vals) if dt_min_vals else 'n/a'} | "
                f"`dt_max_us`: max={max(dt_max_vals) if dt_max_vals else 'n/a'} | "
                f"`work_max_us`: max={max(work_vals) if work_vals else 'n/a'}"
            )

        # Armed distribution and transitions
        armed_vals = [row.get("armed", "").strip() for row in rows]
        armed_cnt = Counter(armed_vals)
        out.append("- Phân bố `armed`: " + ", ".join(f"`{k}`={v}" for k, v in sorted(armed_cnt.items())))
        transitions = []
        for i in range(1, len(rows)):
            prev_a = (rows[i - 1].get("armed") or "").strip()
            cur_a = (rows[i].get("armed") or "").strip()
            if prev_a != cur_a:
                transitions.append(
                    f"row {i+1} (line {rows[i].get('line_number','')}, {rows[i].get('received_at','')}, up={rows[i].get('uptime_ms','')}ms): {prev_a}->{cur_a}"
                )
        out.append(f"- Chuyển trạng thái `armed` ({len(transitions)} lần): " + ("; ".join(transitions) if transitions else "không có"))

        # Check key numeric/error/motor/dma columns summary
        motor_cols = ["motor_m1_pb9_us", "motor_m2_pb7_us", "motor_m3_pb8_us", "motor_m4_pb6_us"]
        pkt_cols = ["dshot_m1_packet_hex", "dshot_m2_packet_hex", "dshot_m3_packet_hex", "dshot_m4_packet_hex", "pb9_buffer0_packet_hex", "pb9_buffer1_packet_hex"]

        # Summary table for armed=0 and armed=1 motorUs
        out.append("")
        out.append("| Cột motorUs | armed=0 (min/max/count!=1000) | armed=1 (min/med/max/count<1050) |")
        out.append("|---|---|---|")
        for mc in motor_cols:
            if mc not in cols:
                out.append(f"| `{mc}` | N/A | N/A |")
                continue
            v0 = [to_int(row.get(mc)) for row in rows if (row.get("armed") or "").strip() == "0" and to_int(row.get(mc)) is not None]
            v1 = [to_int(row.get(mc)) for row in rows if (row.get("armed") or "").strip() == "1" and to_int(row.get(mc)) is not None]
            s0 = f"{min(v0)}/{max(v0)}/{sum(1 for x in v0 if x != 1000)}" if v0 else "n=0"
            s1 = f"{min(v1)}/{statistics.median(v1):.0f}/{max(v1)}/{sum(1 for x in v1 if x < 1050)}" if v1 else "n=0"
            out.append(f"| `{mc}` | {s0} | {s1} |")

        # Summary of key error / DMA / stop / CPU / IRQ / radio / predictor columns
        out.append("")
        summary_cols = [
            "late_cycles", "imu_dropped_total", "baro_read_fail_total",
            "spi_timeouts_total", "est_fault_mask", "motor_block_mask",
            "arm_switch_enabled", "flight_phase", "base_throttle_us",
            "roll_correction_us", "pitch_correction_us", "yaw_correction_us",
            "motor_m1_min_us", "motor_m2_min_us", "motor_m3_min_us", "motor_m4_min_us",
            "motor_m1_stop_events", "motor_m2_stop_events", "motor_m3_stop_events", "motor_m4_stop_events",
            "disarm_events", "last_stop_mask", "last_stop_age_ms", "last_stop_phase",
            "dshot_timer_enabled", "dshot_dma_enabled", "dshot_dma_active_buffer",
            "dshot_dma_remaining_words", "dshot_irq_percent", "dshot_irq_hz", "dshot_irq_max_us",
            "cpu_rate_percent", "cpu_eskf_percent", "cpu_radio_percent", "cpu_uart_percent",
            "cpu_i2c_percent", "cpu_idle_percent", "cpu_background_percent",
            "observed_cycles_per_us", "rf_rc_lost_total", "rf_rc_gap_max_ms",
            "predictor_reject_reason", "predictor_latched", "predictor_rejected_reports",
            "parse_errors",
        ]
        out.append("| Cột | Tóm tắt (min/med/max/nz) |")
        out.append("|---|---|")
        for sc in summary_cols:
            if sc not in cols:
                continue
            vals = [to_int(row.get(sc)) for row in rows if to_int(row.get(sc)) is not None]
            if vals:
                out.append(f"| `{sc}` | {fmt_stats_int(vals)} |")
            else:
                non_empty = [row.get(sc, "") for row in rows if (row.get(sc) or "").strip() != ""]
                if non_empty:
                    out.append(f"| `{sc}` | non_numeric_cnt={len(non_empty)}, unique={dict(Counter(non_empty).most_common(5))} |")

        # Hex columns summary
        if "dshot_dma_error_flags_hex" in cols:
            c_err = Counter((row.get("dshot_dma_error_flags_hex") or "").strip() for row in rows)
            out.append(f"- `dshot_dma_error_flags_hex`: {dict(c_err)}")
        if "est_fault_mask" in cols:
            c_ef = Counter((row.get("est_fault_mask") or "").strip() for row in rows)
            if any(k not in ("", "0") for k in c_ef):
                out.append(f"- `est_fault_mask` unique: {dict(c_ef)}")

        # Raw extras (parsed numbers only, NEVER raw_line text)
        extras = defaultdict(list)
        for row in rows:
            ex = parse_raw_extras(row.get("raw_line", ""))
            for k, v in ex.items():
                extras[k].append(v)
        if extras:
            out.append("- Các trường số tách từ `raw_line` (không in raw): " + "; ".join(f"`{k}`: {fmt_stats_int(v)}" for k, v in extras.items()))

        # All armed==1 AND any motorUs < 1050
        low_motor_events = []
        for idx, row in enumerate(rows, start=1):
            if (row.get("armed") or "").strip() != "1":
                continue
            mvals = {mc: to_int(row.get(mc)) for mc in motor_cols if mc in cols}
            if any(v is not None and v < 1050 for v in mvals.values()):
                low_motor_events.append((idx, row, mvals))

        out.append("")
        out.append(f"### Sự kiện `motorUs < 1050` khi `armed=1`: **{len(low_motor_events)} dòng**")
        if low_motor_events:
            out.append("")
            out.append("| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | baseUs | mixUs (r/p/y) | minUs | stopEvt | disarmEvt | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | irq (%/Hz/max) | cpu (r/e/ra/u/i/id/bg) | sw | blk |")
            out.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
            for idx, row, mvals in low_motor_events:
                mus = "/".join(str(mvals.get(mc, "")) for mc in motor_cols)
                mix = f"{row.get('roll_correction_us','')}/{row.get('pitch_correction_us','')}/{row.get('yaw_correction_us','')}"
                minu = f"{row.get('motor_m1_min_us','')}/{row.get('motor_m2_min_us','')}/{row.get('motor_m3_min_us','')}/{row.get('motor_m4_min_us','')}"
                sevt = f"{row.get('motor_m1_stop_events','')}/{row.get('motor_m2_stop_events','')}/{row.get('motor_m3_stop_events','')}/{row.get('motor_m4_stop_events','')}"
                pkt = "/".join(row.get(c, "") for c in pkt_cols[:4])
                pb9 = f"{row.get('pb9_buffer0_packet_hex','')}/{row.get('pb9_buffer1_packet_hex','')}"
                dma = f"{row.get('dshot_dma_enabled','')}/{row.get('dshot_timer_enabled','')}/{row.get('dshot_dma_active_buffer','')}/{row.get('dshot_dma_remaining_words','')}/{row.get('dshot_dma_error_flags_hex','')}"
                irq = f"{row.get('dshot_irq_percent','')}/{row.get('dshot_irq_hz','')}/{row.get('dshot_irq_max_us','')}"
                cpu = f"{row.get('cpu_rate_percent','')}/{row.get('cpu_eskf_percent','')}/{row.get('cpu_radio_percent','')}/{row.get('cpu_uart_percent','')}/{row.get('cpu_i2c_percent','')}/{row.get('cpu_idle_percent','')}/{row.get('cpu_background_percent','')}"
                out.append(
                    f"| {idx} | {row.get('line_number','')} | {row.get('received_at','')} | {row.get('uptime_ms','')} | "
                    f"{row.get('flight_phase','')} | {mus} | {row.get('base_throttle_us','')} | {mix} | {minu} | {sevt} | "
                    f"{row.get('disarm_events','')} | {pkt} | {pb9} | {dma} | {irq} | {cpu} | {row.get('arm_switch_enabled','')} | {row.get('motor_block_mask','')} |"
                )

        # All armed==0 anomalies (packet != 0000, motorUs != 1000, dma_err != 0, timer/dma disabled, stopEvt/disarmEvt changes)
        disarm_anom = []
        prev_sevt = None
        prev_disarm = None
        for idx, row in enumerate(rows, start=1):
            is_armed0 = (row.get("armed") or "").strip() == "0"
            reasons = []
            if is_armed0:
                for mc in motor_cols:
                    if mc in cols:
                        mv = to_int(row.get(mc))
                        if mv is None or mv != 1000:
                            reasons.append(f"{mc}={row.get(mc,'')}")
                for pc in pkt_cols:
                    if pc in cols:
                        pv = (row.get(pc) or "").strip()
                        if pv == "" or is_nonzero_hex(pv):
                            reasons.append(f"{pc}={pv}")
                if "dshot_dma_error_flags_hex" in cols and is_nonzero_hex(row.get("dshot_dma_error_flags_hex")):
                    reasons.append(f"dma_err={row.get('dshot_dma_error_flags_hex')}")
                if "dshot_timer_enabled" in cols and (row.get("dshot_timer_enabled") or "").strip() != "1":
                    reasons.append(f"timer_en={row.get('dshot_timer_enabled')}")
                if "dshot_dma_enabled" in cols and (row.get("dshot_dma_enabled") or "").strip() != "1":
                    reasons.append(f"dma_en={row.get('dshot_dma_enabled')}")
                sevt_cur = tuple(to_int(row.get(f"motor_m{i}_stop_events")) for i in range(1, 5))
                if prev_sevt is not None and sevt_cur != prev_sevt:
                    reasons.append(f"stopEvt_chg={prev_sevt}->{sevt_cur}")
                de_cur = to_int(row.get("disarm_events"))
                if prev_disarm is not None and de_cur != prev_disarm:
                    # note if previous row was armed=1 -> normal transition
                    pa = (rows[idx - 2].get("armed") or "").strip() if idx >= 2 else ""
                    reasons.append(f"disarmEvt_chg={prev_disarm}->{de_cur}(prevArmed={pa})")
                if reasons:
                    disarm_anom.append((idx, row, reasons))
            prev_sevt = tuple(to_int(row.get(f"motor_m{i}_stop_events")) for i in range(1, 5))
            prev_disarm = to_int(row.get("disarm_events"))

        out.append("")
        out.append(f"### Bất thường packet/motorUs/DMA khi `armed=0`: **{len(disarm_anom)} dòng**")
        if disarm_anom:
            out.append("")
            out.append("| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | lý do |")
            out.append("|---|---|---|---|---|---|---|---|---|---|")
            cap = 120
            for idx, row, reasons in disarm_anom[:cap]:
                mus = "/".join(row.get(mc, "") for mc in motor_cols)
                pkt = "/".join(row.get(c, "") for c in pkt_cols[:4])
                pb9 = f"{row.get('pb9_buffer0_packet_hex','')}/{row.get('pb9_buffer1_packet_hex','')}"
                dma = f"{row.get('dshot_dma_enabled','')}/{row.get('dshot_timer_enabled','')}/{row.get('dshot_dma_active_buffer','')}/{row.get('dshot_dma_remaining_words','')}/{row.get('dshot_dma_error_flags_hex','')}"
                out.append(
                    f"| {idx} | {row.get('line_number','')} | {row.get('received_at','')} | {row.get('uptime_ms','')} | "
                    f"{row.get('flight_phase','')} | {mus} | {pkt} | {pb9} | {dma} | `{'; '.join(reasons)}` |"
                )
            if len(disarm_anom) > cap:
                out.append(f"\n_... (cắt bớt, còn {len(disarm_anom) - cap} dòng nữa; xem tóm tắt bên dưới)_\n")

        # Also check any non-zero packet OR dma_err OR timer/dma disabled when armed==1
        arm1_dma_anom = []
        for idx, row in enumerate(rows, start=1):
            if (row.get("armed") or "").strip() != "1":
                continue
            reasons = []
            if "dshot_dma_error_flags_hex" in cols and is_nonzero_hex(row.get("dshot_dma_error_flags_hex")):
                reasons.append(f"dma_err={row.get('dshot_dma_error_flags_hex')}")
            if "dshot_timer_enabled" in cols and (row.get("dshot_timer_enabled") or "").strip() != "1":
                reasons.append(f"timer_en={row.get('dshot_timer_enabled')}")
            if "dshot_dma_enabled" in cols and (row.get("dshot_dma_enabled") or "").strip() != "1":
                reasons.append(f"dma_en={row.get('dshot_dma_enabled')}")
            for pc in pkt_cols:
                if pc in cols and (row.get(pc) or "").strip() in ("", "0000"):
                    reasons.append(f"{pc}={row.get(pc,'')}")
            if reasons:
                arm1_dma_anom.append((idx, row, reasons))
        out.append("")
        out.append(f"### Ghi nhận bổ sung khi `armed=1` (pkt=0000/rỗng, dma_err!=0, timer/dma!=1): **{len(arm1_dma_anom)} dòng**")
        if arm1_dma_anom:
            out.append("")
            out.append("| row | line | received_at | uptime_ms | phase | M1/M2/M3/M4 us | pkt M1/M2/M3/M4 | pb9 b0/b1 | dma (en/t/buf/rem/err) | ghi nhận |")
            out.append("|---|---|---|---|---|---|---|---|---|---|")
            cap = 80
            for idx, row, reasons in arm1_dma_anom[:cap]:
                mus = "/".join(row.get(mc, "") for mc in motor_cols)
                pkt = "/".join(row.get(c, "") for c in pkt_cols[:4])
                pb9 = f"{row.get('pb9_buffer0_packet_hex','')}/{row.get('pb9_buffer1_packet_hex','')}"
                dma = f"{row.get('dshot_dma_enabled','')}/{row.get('dshot_timer_enabled','')}/{row.get('dshot_dma_active_buffer','')}/{row.get('dshot_dma_remaining_words','')}/{row.get('dshot_dma_error_flags_hex','')}"
                out.append(
                    f"| {idx} | {row.get('line_number','')} | {row.get('received_at','')} | {row.get('uptime_ms','')} | "
                    f"{row.get('flight_phase','')} | {mus} | {pkt} | {pb9} | {dma} | `{'; '.join(reasons)}` |"
                )
            if len(arm1_dma_anom) > cap:
                out.append(f"\n_... (cắt bớt, còn {len(arm1_dma_anom) - cap} dòng nữa)_\n")

        # Note last_stop_* non-zero summary
        if "last_stop_mask" in cols:
            non0_ls = []
            prev_ls = None
            for idx, row in enumerate(rows, start=1):
                cur_ls = (
                    row.get("last_stop_mask", ""),
                    row.get("last_stop_phase", ""),
                    row.get("last_stop_base_us", ""),
                    row.get("last_stop_roll_us", ""),
                    row.get("last_stop_pitch_us", ""),
                    row.get("last_stop_yaw_us", ""),
                )
                if cur_ls[0] not in ("", "0") and cur_ls != prev_ls:
                    non0_ls.append((idx, row.get("received_at", ""), row.get("uptime_ms", ""), row.get("last_stop_age_ms", ""), cur_ls))
                prev_ls = cur_ls
            if non0_ls:
                out.append("")
                out.append(f"### Thay đổi `last_stop_*` khác 0: **{len(non0_ls)} lần**")
                for idx, ra, up, age, ls in non0_ls:
                    out.append(f"- row {idx} ({ra}, up={up}ms, age={age}ms): mask={ls[0]}, phase={ls[1]}, base={ls[2]}, r/p/y={ls[3]}/{ls[4]}/{ls[5]}")

        out.append("")


def scan_files_for_patterns():
    targets = []
    for sub in ("src", "include"):
        d = os.path.join(REPO, sub)
        if not os.path.isdir(d):
            continue
        for fn in sorted(os.listdir(d)):
            if fn.endswith((".cpp", ".c", ".h", ".hpp")):
                targets.append((f"{sub}/{fn}", os.path.join(d, fn)))
    for fn in ("platformio.ini", "ldscript_ccm.ld"):
        p = os.path.join(REPO, fn)
        if os.path.isfile(p):
            targets.append((fn, p))
    return targets


def collect_task4(out):
    out.append("# 4. Danh sách `file:dòng` cấu hình phần cứng, IRQ, mapping us và CCMRAM")
    out.append("")
    out.append("Phạm vi quét: `src/`, `include/`, `platformio.ini`, `ldscript_ccm.ld`.")
    out.append("")

    categories = [
        ("4.1 Cấu hình TIM1", re.compile(r"\bTIM1\b|__HAL_RCC_TIM1|TIM1_")),
        ("4.2 Cấu hình DMA2 Stream5 / Channel6", re.compile(r"DMA2_Stream5|DMA_CHANNEL_6|__HAL_RCC_DMA2|DMA2_S5|STREAM5|CHANNEL_6", re.I)),
        ("4.3 Cấu hình GPIOB (PB6-PB9)", re.compile(r"\bGPIOB\b|\bPB[6-9]\b|GPIO_PIN_[6-9]\b|__HAL_RCC_GPIOB")),
        ("4.4 DMA IRQ & ưu tiên ngắt (NVIC / FreeRTOS syscall priority)", re.compile(r"NVIC_SetPriority|DMA2_Stream5_IRQ|configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY|configMAX_SYSCALL_INTERRUPT_PRIORITY|configKERNEL_INTERRUPT_PRIORITY|configLIBRARY_LOWEST_INTERRUPT_PRIORITY|DSHOT_DMA_IRQ|__set_BASEPRI|IRQn|IRQHandler")),
        ("4.5 Mapping 1050 / 1100 / 1120 us", re.compile(r"\b(1050|1100|1120)\b|MOTOR_STOP_THRESHOLD_US|MOTOR_MIN_RUNNING_US|RAW_THROTTLE_MIN_US")),
        ("4.6 Đặt biến / stack vào CCMRAM", re.compile(r"CCMRAM|CCM_RAM|CCM_DATA|CCM_BSS|CCM_ZERO|\.ccmram|CcmRam|ldscript_ccm|0x10000000|LENGTH\s*=\s*64K", re.I)),
    ]

    targets = scan_files_for_patterns()
    file_lines = {}
    for rel, path in targets:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            file_lines[rel] = f.read().splitlines()

    for title, rx in categories:
        out.append(f"## {title}")
        out.append("")
        hits = []
        for rel, lines in file_lines.items():
            for i, ln in enumerate(lines, start=1):
                if rx.search(ln):
                    # Filter generic unrelated GPIO_PIN_6..9 matches outside GPIOB/Pins/Dshot/Esc/Motor unless PB/GPIOB is mentioned
                    if title.startswith("4.3") and not ("GPIOB" in ln or "PB6" in ln or "PB7" in ln or "PB8" in ln or "PB9" in ln or "Dshot" in rel or "Pins" in rel or "Esc" in rel or "Motor" in rel):
                        continue
                    # Filter noisy IRQn/IRQHandler matches unrelated to DMA/TIM/DSHOT/FreeRTOS/SysTick unless in Dshot/STM32FreeRTOSConfig/AppTasks/main
                    if title.startswith("4.4") and re.search(r"IRQn|IRQHandler", ln) and not re.search(r"DMA|TIM|DSHOT|NVIC_SetPriority|configLIBRARY|configMAX_SYSCALL", ln, re.I):
                        if rel not in ("src/Dshot4F405.cpp", "include/Dshot4F405.h", "include/STM32FreeRTOSConfig.h", "src/main.cpp"):
                            continue
                    hits.append((rel, i, ln.strip()))
        if not hits:
            out.append("_Không tìm thấy dòng khớp._")
        else:
            out.append(f"Tổng: **{len(hits)} dòng**")
            out.append("")
            out.append("```text")
            for rel, i, txt in hits:
                out.append(f"{rel}:{i}: {txt[:200]}")
            out.append("```")
        out.append("")


def main():
    out = []
    out.append("# DroneF405 Raw Diagnostic Pack")
    out.append("")
    out.append(f"- Thời gian thu thập: `{dt.datetime.now().astimezone().isoformat()}`")
    out.append(f"- Repo: `{REPO}`")
    out.append(f"- Output: `{OUT_PATH}`")
    out.append("- Tính chất: Chỉ chứa dữ liệu thô đã trích xuất (không suy đoán nguyên nhân, không đề xuất sửa code).")
    out.append("")

    collect_task1(out)
    collect_task2(out)
    collect_task3(out)
    collect_task4(out)

    content = "\n".join(out) + "\n"
    with open(OUT_PATH, "w", encoding="utf-8", newline="\n") as f:
        f.write(content)
    print(f"WROTE {OUT_PATH} ({len(content)} chars, {content.count(chr(10))} lines)")


if __name__ == "__main__":
    main()
