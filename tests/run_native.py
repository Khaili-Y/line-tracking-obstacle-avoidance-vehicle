"""Run the firmware regression tests without connecting the car."""

from pathlib import Path
import shutil
import subprocess
import sys


def main():
    root = Path(__file__).resolve().parents[1]
    compiler = shutil.which("g++")
    if compiler is None:
        raise SystemExit("Native tests need g++ on PATH; firmware builds use PlatformIO.")
    output = root / ".pio" / "native-tests"
    output.mkdir(parents=True, exist_ok=True)
    groups = {"test_fsm": [
        "tests/native/test_fsm.cpp",
        "src/algo/line_pos.cpp",
        "src/algo/tracker.cpp",
        "src/app/avoider.cpp",
        "src/app/fsm.cpp",
    ], "test_gray8": ["tests/native/test_gray8.cpp", "src/bsp/gray8.cpp"],
    "test_motor_bench": [
        "tests/native_app/test_motor_bench.cpp", "src/algo/line_pos.cpp",
        "src/algo/tracker.cpp", "src/app/avoider.cpp", "src/app/fsm.cpp",
        "src/bsp/gray8.cpp", "src/bsp/motor.cpp", "src/bsp/range_sensor.cpp",
        "src/bsp/battery.cpp",
    ]}
    groups["test_motor_release"] = groups["test_motor_bench"]
    groups["test_line_follow"] = ["tests/native_app/test_line_follow.cpp", *groups["test_motor_bench"][1:]]
    groups["test_exam_finish"] = ["tests/native_app/test_exam_finish.cpp", *groups["test_motor_bench"][1:]]
    groups["test_ultrasonic"] = ["tests/native_app/test_ultrasonic.cpp", *groups["test_motor_bench"][1:]]
    groups["parity_line"] = ["tests/native_app/test_line_parity.cpp", *groups["test_motor_bench"][1:]]
    groups["parity_sonar"] = groups["parity_line"]
    traces = {}
    flags = ["-std=c++11", "-Wall", "-Wextra", "-Itests/native", "-Isrc"]
    if sys.platform == "win32":
        flags += ["-static-libgcc", "-static-libstdc++"]
    for name, sources in groups.items():
        executable = output / (name + (".exe" if sys.platform == "win32" else ""))
        # The full-app Arduino fixture uses C++17 inline variables.
        options = ["-Itests/native_app", *flags, "-std=c++17"] if sources[0].startswith("tests/native_app/") else flags
        if name == "test_motor_release":
            options += ["-DDEBUG_CMDS=0"]
        if name in ("test_line_follow", "test_exam_finish", "parity_line"):
            options += ["-DLINE_FOLLOW_ONLY=1"]
        if name in ("test_ultrasonic", "parity_sonar"):
            options += ["-DUSE_ULTRASONIC=1"]
        subprocess.run([compiler, *options, *sources, "-o", str(executable)], cwd=root, check=True)
        if name.startswith("parity_"):
            traces[name] = subprocess.check_output([str(executable)], cwd=root).splitlines()
        else:
            subprocess.run([str(executable)], cwd=root, check=True)
    if traces["parity_line"] != traces["parity_sonar"]:
        for tick, (line, sonar) in enumerate(zip(traces["parity_line"], traces["parity_sonar"])):
            if line != sonar:
                raise SystemExit(f"Mismatch at tick {tick}: line={line}, ultrasonic={sonar}")
        raise SystemExit("Line and sonar traces have different lengths")
    print(f'PASS: same unobstructed states and motor outputs for {len(traces["parity_line"])} ticks')


if __name__ == "__main__":
    main()
