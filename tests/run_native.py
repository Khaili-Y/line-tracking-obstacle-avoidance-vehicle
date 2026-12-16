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
    groups["test_line_forward"] = ["tests/native_app/test_line_forward.cpp", *groups["test_motor_bench"][1:]]
    groups["test_exam_finish"] = ["tests/native_app/test_exam_finish.cpp", *groups["test_motor_bench"][1:]]
    groups["test_ultrasonic"] = ["tests/native_app/test_ultrasonic.cpp", *groups["test_motor_bench"][1:]]
    groups["test_forward_sonar"] = ["tests/native_app/test_forward_sonar.cpp", *groups["test_motor_bench"][1:]]
    groups["test_forward_sonar_line"] = groups["test_line_forward"]
    groups["parity_line"] = ["tests/native_app/test_line_parity.cpp", *groups["test_motor_bench"][1:]]
    groups["parity_sonar"] = groups["parity_line"]
    groups["parity_forward_line"] = groups["parity_line"]
    groups["parity_forward_sonar"] = groups["parity_line"]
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
        if name in ("test_line_follow", "test_exam_finish", "parity_line", "test_line_forward", "parity_forward_line"):
            options += ["-DLINE_FOLLOW_ONLY=1"]
        if "forward" in name:
            options += ["-DLINE_FORWARD=1"]
        if name == "test_ultrasonic" or "sonar" in name:
            options += ["-DUSE_ULTRASONIC=1"]
        subprocess.run([compiler, *options, *sources, "-o", str(executable)], cwd=root, check=True)
        if name.startswith("parity_"):
            traces[name] = subprocess.check_output([str(executable)], cwd=root).splitlines()
        else:
            subprocess.run([str(executable)], cwd=root, check=True)
    for prefix in ("parity_", "parity_forward_"):
        line_trace, sonar_trace = traces[prefix + "line"], traces[prefix + "sonar"]
        if len(line_trace) != len(sonar_trace):
            raise SystemExit(f"{prefix}line and sonar traces have different lengths")
        launch_diffs = 0
        for tick, (line, sonar) in enumerate(zip(line_trace, sonar_trace)):
            if line != sonar:
                # Only the forward-sonar race build carries a 340/1000 command
                # through the white gap at launch. Check that ramp explicitly.
                a, b = list(map(int, line.split())), list(map(int, sonar.split()))
                if prefix == "parity_forward_" and launch_diffs < 10 and a[-1] == b[-1]:
                    # 276 + 6 on white versus 276 - 32 on the legacy ramp.
                    # Last tick enters TRACK with a 24-unit slew. The last
                    # sent values are held until the following 10 ms frame.
                    def launch_frame(initial):
                        entered = launch_diffs == 9
                        target = min(340, initial + (72 if entered else launch_diffs * 6))
                        sent = initial + (launch_diffs // 2) * 12
                        return [3 if entered else 2, target, target, sent, sent]
                    if a[:5] == launch_frame(244) and b[:5] == launch_frame(282):
                        launch_diffs += 1
                        continue
                raise SystemExit(f"{prefix}mismatch at tick {tick}: line={line}, ultrasonic={sonar}")
        if prefix == "parity_forward_" and launch_diffs != 10:
            raise SystemExit(f"unexpected race start ramp length: {launch_diffs}")
        print(f"PASS: {len(line_trace) - launch_diffs} identical ticks, {launch_diffs} verified launch ticks ({prefix}sonar)")


if __name__ == "__main__":
    main()
