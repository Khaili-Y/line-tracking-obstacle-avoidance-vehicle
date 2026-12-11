"""Compile pure line firmware for the host and export the first driving trial."""

import argparse
import csv
import json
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


def simulate(binary, course, speed, gain, pd=()):
    output = subprocess.check_output([binary, course, speed, gain, *pd], text=True)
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=PROJECT / ".pio" / "line-trial")
    parser.add_argument("--baseline-src", type=Path, help="Optional pre-trial firmware src snapshot")
    parser.add_argument("--tight", action="store_true", help="Include mirrored tight bends and compact S bends")
    parser.add_argument("--shallow", action="store_true", help="Include shallow bends and shallow S bends")
    parser.add_argument("--pd", nargs=2, metavar=("KP", "KD"),
                        help="Override the current firmware's simulated gains")
    parser.add_argument("--steady", action="store_true", help="Print and export steady UART PWM at six offsets")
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
    with tempfile.TemporaryDirectory(prefix="line-trial-") as build:
        for version, source in sources.items():
            binary = Path(build) / (f"{version}.exe" if os.name == "nt" else version)
            compile_trial(source, binary)
            pd = args.pd if args.pd and version == "current" else ()
            if args.steady:
                output = subprocess.check_output([binary, "--steady", *pd], text=True)
                print(f"{version} steady PWM (per mille)\n{output.rstrip()}")
                steady_rows.extend({"version": version, **row} for row in csv.DictReader(output.splitlines()))
            version_runs = data["runs"][version] = {}
            for course in courses:
                for speed in SPEEDS:
                    for gain in GAINS:
                        path, result = simulate(binary, course, speed, gain, pd)
                        data["paths"][course] = path
                        version_runs[course, speed, gain] = result
            verified = []
            for course in courses:
                for gain in GAINS:
                    _, result = simulate(binary, course, "-1", gain, pd)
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
