"""Compile pure line firmware for the host and export the first driving trial."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

PROJECT = Path(__file__).resolve().parents[1]
COURSES = {
    "map": "比赛示意路线",
    "straight": "直线",
    "l120": "左转 · R120 mm",
    "r120": "右转 · R120 mm",
    "l240": "左转 · R240 mm",
    "r240": "右转 · R240 mm",
    "s": "S 弯 · R160 mm",
}
TIGHT_COURSES = {
    "l55": "急左弯 · R55 mm",
    "r55": "急右弯 · R55 mm",
    "l80": "急左弯 · R80 mm",
    "r80": "急右弯 · R80 mm",
    "sl80": "连续急弯 · 先左 R80 mm",
    "sr80": "连续急弯 · 先右 R80 mm",
    "sl65": "连续反向弯 · 先左 R100 / R65 mm",
    "sr65": "连续反向弯 · 先右 R100 / R65 mm",
    "sl130": "先左 90° 接急右 130° · R100 / R65 mm",
    "sr130": "先右 90° 接急左 130° · R100 / R65 mm",
}
SHALLOW_COURSES = {
    "shallowl": "浅左弯 · 30° / R320 mm",
    "shallowr": "浅右弯 · 30° / R320 mm",
    "shallow-s": "连续浅弯 · R240 mm",
    "shadow-s": "连续浅弯 · 数字灰度干扰",
}
SPEEDS = ("0.34", "0.38", "0.45", "0.55", "0.70")
GAINS = ("0.88", "1.00", "1.12")
SOURCES = ("algo/line_pos.cpp", "algo/tracker.cpp", "app/fsm.cpp",
           "app/avoider.cpp", "bsp/gray8.cpp", "bsp/motor.cpp")
METRICS = ("state", "finish", "progress_pct", "finish_s", "rms_mm",
           "peak_mm", "lost_count", "lost_s", "stop_distance_mm", "course_mm", "base")


def compile_trial(source, binary):
    command = [*shlex.split(os.environ.get("CXX", "g++")), "-O2", "-std=c++17", "-Wall",
               "-Wextra", "-DLINE_FOLLOW_ONLY=1", "-Itests/native_app", "-Itests/native",
               f"-I{source}", "sim/line_trial.cpp", *(str(source / name) for name in SOURCES),
               "-o", str(binary)]
    subprocess.run(command, cwd=PROJECT, check=True)


def simulate(binary, *arguments):
    output = subprocess.check_output([binary, *arguments], text=True)
    trace = []
    path = []
    for kind, *values in csv.reader(output.splitlines()):
        if kind == "p":
            path.append([float(value) for value in values])
        elif kind == "stripe":
            stripes = [float(value) for value in values]
        elif kind == "s":
            trace.append([float(value) for value in values])
        elif kind == "result":
            if len(values) != len(METRICS):
                raise ValueError(f"Invalid simulation summary: {values}")
            summary = dict(zip(METRICS, [values[0], *map(float, values[1:])]))
    return {"path": path, "stripes": stripes}, {"trace": trace, "summary": summary}


def check_launch(binary, version):
    rows = []
    for offset in (-10, 0, 10):
        for yaw in (-12, -6, 0, 6, 12):
            for gain in GAINS:
                _, result = simulate(binary, "--launch", gain, str(offset), str(yaw))
                summary = result["summary"]
                # Sample columns: t,x,y,heading,mask,pos,state,targetL,targetR,pwmL,pwmR,...
                trace = result["trace"]
                start = next((s[0] for s in trace if s[6] == 2), None)
                track = next((s[0] for s in trace if s[6] == 3), None)
                cruising = None
                for s in trace:
                    if s[6] != 3 or min(s[9:11]) < 320:
                        cruising = None
                    elif cruising is None:
                        cruising = s[0]
                    elif s[0] - cruising >= 0.1:
                        break
                else:
                    cruising = None
                if (start is None or track is None or cruising is None or track - start > 1.0
                        or cruising - start > 1.5 or summary["base"] != 0.34
                        or not summary["finish"] or summary["lost_count"]):
                    raise SystemExit(f"{version} skewed launch failed: {offset=} {yaw=} {gain=} "
                                     f"{start=} {track=} {cruising=} {summary=}")
                rows.append(dict(version=version, offset_mm=offset, yaw_deg=yaw, right_gain=gain,
                                 track_ms=round(1000 * (track - start)),
                                 cruise_ms=round(1000 * (cruising - start)), finish_s=summary["finish_s"]))
    print(f"{version}: {len(rows)} skewed launch checks passed; "
          f"max TRACK {max(r['track_ms'] for r in rows)} ms, "
          f"max cruise {max(r['cruise_ms'] for r in rows)} ms")
    return rows


def check_disturbance(binary, version, large=False):
    rows = []
    cases = [(0, -12), (0, -10), (0, 10), (0, 12), (-15, 0), (15, 0), (-10, 0), (10, 0)]
    if large:
        cases = [(0, -25), (0, 25)]
    for offset, yaw in cases:
        for gain in GAINS:
            _, result = simulate(binary, "--disturb", gain, str(offset), str(yaw))
            # At t=4 s displace the moving car once. Observe six seconds, over four reported cycles.
            window = [s for s in result["trace"] if 4 <= s[0] <= 10]
            late = [math.degrees(s[3]) for s in window if s[0] >= 6]
            if not late or window[-1][0] < 10:
                raise SystemExit(f"Incomplete disturbance trace: {version} {offset=} {yaw=} {gain=}")
            outside = [s[0] for s in window if abs(math.degrees(s[3])) > 5 or abs(s[5]) > 10 or s[6] != 3]
            settle = round(max(outside) - 4 + window[1][0] - window[0][0], 3) if outside else 0.0
            summary = result["summary"]
            rows.append(dict(version=version, offset_mm=offset, yaw_deg=yaw, right_gain=gain,
                             settle_s=settle, late_yaw_pp_deg=round(max(late)-min(late), 2),
                             lost_count=summary["lost_count"], lost_ms=round(1000 * summary["lost_s"]),
                             finish=summary["finish"]))
    # A 25-degree kick can take the entire line out of view. Require clean recovery, not a second search.
    failures = [r for r in rows if r["settle_s"] > 1.5 or r["lost_count"] > int(large) or not r["finish"]]
    print(f"{version}: {len(rows)-len(failures)}/{len(rows)} disturbance cases settled, "
          f"max settle {max(r['settle_s'] for r in rows)} s, "
          f"max late peak-to-peak yaw {max(r['late_yaw_pp_deg'] for r in rows)} deg, "
          f"LOST {sum(r['lost_ms'] for r in rows)} ms")
    if failures and version == "current":
        raise SystemExit(f"Disturbance failures: {failures}")
    return rows


def check_recovery(binary, version):
    rows = []
    for course, sign in (("l55", -1), ("r55", 1)):
        for gain in GAINS:
            for gap in (50, 55, 60, 80, 110, 130, 150, 180, 210, 230, 250, 270):
                _, result = simulate(binary, "--gap", course, gain, str(gap))
                trace, summary = result["trace"], result["summary"]
                index = next((i for i in range(1, len(trace))
                              if trace[i-1][6] == 5 and trace[i][6] == 3), None)
                # Quantized opposite-side peak over the first 300 ms after reacquisition.
                peak = None
                if index is not None:
                    peak = max([0] + [-sign * s[5] for s in trace[index:index+60] if s[4] and s[6] == 3])
                rows.append(dict(version=version, course=course, right_gain=gain, gap_ms=gap,
                                 lost_count=summary["lost_count"], lost_ms=round(summary["lost_s"]*1000),
                                 return_ms=None if index is None else round(trace[index][0]*1000),
                                 opposite_peak_mm=peak, finish=summary["finish"]))
    for short in (True, False):
        group = [r for r in rows if (r["gap_ms"] <= 60) == short]
        failures = [r for r in group if not r["finish"] or r["lost_count"] != int(not short)
                    or (not short and r["return_ms"] is None)]
        peaks = [r["opposite_peak_mm"] for r in group if r["opposite_peak_mm"] is not None]
        print(f"{version} {'brief gap' if short else 'sweep'}: {sum(r['finish'] for r in group):g}/"
              f"{len(group)} finished, {sum(r['lost_count'] for r in group):g} searches, "
              f"LOST {sum(r['lost_ms'] for r in group)} ms, "
              f"mean opposite peak {sum(peaks)/len(peaks) if peaks else 0:.2f} mm")
        if failures and version == "current":
            raise SystemExit(f"Recovery failures: {failures}")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=PROJECT / ".pio" / "line-trial")
    parser.add_argument("--baseline-src", type=Path, help="Optional pre-trial firmware src snapshot")
    parser.add_argument("--tight", action="store_true", help="Include mirrored tight bends and compact S bends")
    parser.add_argument("--shallow", action="store_true", help="Include shallow bends and shallow S bends")
    parser.add_argument("--pd", nargs=2, metavar=("KP", "KD"),
                        help="Override the current firmware's simulated gains")
    parser.add_argument("--steady", action="store_true", help="Print and export steady UART PWM at eight offsets")
    parser.add_argument("--disturb", action="store_true", help="Check straight-line settling at firmware defaults")
    parser.add_argument("--recovery", action="store_true", help="Check +/-25 deg settling and R55 dropout recovery")
    parser.add_argument("--launch", action="store_true", help="Check launch offsets and yaw at firmware defaults")
    parser.add_argument("--check", action="store_true", help="Require selected current default-speed runs to pass")
    args = parser.parse_args()
    courses = COURSES.copy()
    if args.tight:
        courses.update(TIGHT_COURSES)
    if args.shallow:
        courses.update(SHALLOW_COURSES)
    sources = {"current": PROJECT / "src"}
    if args.baseline_src:
        sources["baseline"] = args.baseline_src.resolve()

    data = {"labels": courses, "speeds": SPEEDS, "gains": GAINS, "paths": {}, "runs": {}}
    steady_rows = []
    launch_rows = []
    disturbance_rows = []
    recovery_rows = []
    with tempfile.TemporaryDirectory(prefix="line-trial-") as build:
        for version, source in sources.items():
            binary = Path(build) / (f"{version}.exe" if os.name == "nt" else version)
            compile_trial(source, binary)
            if args.launch:
                launch_rows.extend(check_launch(binary, version))
            if args.disturb:
                disturbance_rows.extend(check_disturbance(binary, version))
            if args.recovery:
                disturbance_rows.extend(check_disturbance(binary, version, large=True))
                recovery_rows.extend(check_recovery(binary, version))
            pd = args.pd if args.pd and version == "current" else ()
            if args.steady:
                output = subprocess.check_output([binary, "--steady", *pd], text=True)
                print(f"{version} steady PWM (per mille)\n{output.rstrip()}")
                steady_rows.extend({"version": version, **row} for row in csv.DictReader(output.splitlines()))
            version_runs = data["runs"][version] = {}
            for course in courses:
                for speed in SPEEDS:
                    for gain in GAINS:
                        path, result = simulate(binary, course, speed, gain, *pd)
                        data["paths"][course] = path
                        version_runs[course, speed, gain] = result
            verified = []
            for course in courses:
                for gain in GAINS:
                    _, result = simulate(binary, course, "-1", gain, *pd)
                    verified.append((course, gain, result["summary"]))
            defaults = {result["base"] for _, _, result in verified}
            assert len(defaults) == 1, defaults
            default = defaults.pop()
            passing = sum(result["finish"] == 1 and result["lost_count"] == 0
                          for _, _, result in verified)
            tuning = f" (Kp={pd[0]}, Kd={pd[1]})" if pd else ""
            print(f"{version}{tuning}: at default {default:.0%}, {passing}/{len(verified)} reached finish without LOST")
            if args.check and version == "current":
                failures = [(course, gain) for course, gain, result in verified
                            if result["finish"] != 1 or result["lost_count"] != 0]
                if failures:
                    raise SystemExit(f"Current default-speed trial failed: {failures}")

    args.output.mkdir(parents=True, exist_ok=True)
    if recovery_rows:
        with (args.output / "急弯回线.csv").open("w", newline="", encoding="utf-8-sig") as file:
            writer = csv.DictWriter(file, recovery_rows[0].keys())
            writer.writeheader()
            writer.writerows(recovery_rows)
    if disturbance_rows:
        with (args.output / "直道扰动.csv").open("w", newline="", encoding="utf-8-sig") as file:
            writer = csv.DictWriter(file, disturbance_rows[0].keys())
            writer.writeheader()
            writer.writerows(disturbance_rows)
    if launch_rows:
        with (args.output / "偏斜发车.csv").open("w", newline="", encoding="utf-8-sig") as file:
            writer = csv.DictWriter(file, launch_rows[0].keys())
            writer.writeheader()
            writer.writerows(launch_rows)
    if steady_rows:
        with (args.output / "稳态PWM.csv").open("w", newline="", encoding="utf-8-sig") as file:
            writer = csv.DictWriter(file, steady_rows[0].keys())
            writer.writeheader()
            writer.writerows(steady_rows)
    with (args.output / "结果.csv").open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.DictWriter(file, ("version", "course", "requested_base", "right_gain", *METRICS))
        writer.writeheader()
        for version, runs in data["runs"].items():
            for (course, speed, gain), result in runs.items():
                writer.writerow({"version": version, "course": course, "requested_base": speed,
                                 "right_gain": gain, **result["summary"]})
    data["runs"] = {version: {"|".join(key): result for key, result in runs.items()}
                    for version, runs in data["runs"].items()}
    template = (PROJECT / "sim" / "line_trial.html").read_text(encoding="utf-8")
    payload = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
    (args.output / "巡线仿真.html").write_text(template.replace("__TRIAL_DATA__", payload), encoding="utf-8")
    print(args.output.resolve())


if __name__ == "__main__":
    main()
