"""Compare symmetric obstacle-sensor yaw angles with a 2D visibility model."""

import argparse
import csv
from itertools import product
from pathlib import Path

import numpy as np


ANGLES = range(-20, 26, 5)  # negative: both sensors point inward
WIDTH, LENGTH = 152, 143  # wheel envelope; replace if the mounts protrude
STEP = 2  # mm along the reference path
DISTANCE = np.arange(-450, 122, STEP)
OBSTACLES = [(150, 100), (60, 60), (120, 70), (110, 100)]
MARKER = (120, 50)
NOSE_RESERVE = 100  # comparison target, not a measured braking/avoidance distance
SPEED = 350  # mm/s, assumed approach speed


def layouts(radius):
    """Right-hand obstacles only; symmetric sensor layouts mirror these results."""
    scenes = [
        (depth, width, inner, offset, heading, False)
        for (depth, width), inner, offset, heading in product(
            OBSTACLES, (10, 30, 50, 65), (-8, 0, 8), (-5, 0, 5)
        )
    ] + [
        (*MARKER, inner, offset, heading, True)
        for inner, offset, heading in product((95, 120, 150, 180), (-8, 0, 8), (-5, 0, 5))
    ]
    depth, width, inner, offset, heading_error, marker = np.asarray(scenes).T[:, :, None]
    s = DISTANCE[None, :]
    if radius:
        arc_s = np.maximum(s, -min(150, abs(radius) * np.pi / 3))
        h = arc_s / radius
        x = radius * np.sin(h) + (s - arc_s) * np.cos(h)
        y = radius * (1 - np.cos(h)) + (s - arc_s) * np.sin(h)
    else:
        x, y, h = s, 0, 0 * s

    x, y = x - offset * np.sin(h), y + offset * np.cos(h)
    h = h + np.deg2rad(heading_error)
    cos, sin = np.cos(h), np.sin(h)

    # Separating-axis test: obstacle rectangle at x=[0, depth] and y=[inner, inner+width].
    dx = depth / 2 - (x - LENGTH / 2 * cos)
    dy = inner + width / 2 - (y - LENGTH / 2 * sin)
    ac, ab = abs(cos), abs(sin)
    collision = (
        (abs(dx) <= depth / 2 + LENGTH / 2 * ac + WIDTH / 2 * ab)
        & (abs(dy) <= width / 2 + LENGTH / 2 * ab + WIDTH / 2 * ac)
        & (abs(dx * cos + dy * sin) <= LENGTH / 2 + depth / 2 * ac + width / 2 * ab)
        & (abs(-dx * sin + dy * cos) <= WIDTH / 2 + depth / 2 * ab + width / 2 * ac)
    )
    end = np.where(collision.any(axis=1), collision.argmax(axis=1), len(DISTANCE))
    return (x, y, h, cos, sin), (depth, width, inner), marker[:, 0].astype(bool), end


def first_visible(pose, box, side, half_spacing, yaw, half_beam, reach, minimum):
    x, y, heading, cos, sin = pose
    depth, width, inner = box
    # Module centers are 10 mm behind the front edge of the modeled envelope.
    sx = x - 10 * cos - side * half_spacing * sin
    sy = y - 10 * sin + side * half_spacing * cos
    axis = heading + side * np.deg2rad(yaw)

    # The minimum distance in a sector occurs at the closest rectangle point,
    # a vertex, or the intersection of a boundary ray with the rectangle.
    best = np.full_like(x, np.inf, dtype=float)
    for tx, ty in (
        (np.clip(sx, 0, depth), np.clip(sy, inner, inner + width)),
        (0, inner), (0, inner + width), (depth, inner), (depth, inner + width),
    ):
        dx, dy = tx - sx, ty - sy
        dist = np.hypot(dx, dy)
        forward = dx * np.cos(axis) + dy * np.sin(axis)
        best = np.minimum(best, np.where(forward >= dist * np.cos(np.deg2rad(half_beam)) - 1e-9, dist, np.inf))

    for edge in (-half_beam, half_beam):
        ux, uy = np.cos(axis + np.deg2rad(edge)), np.sin(axis + np.deg2rad(edge))
        with np.errstate(divide="ignore", invalid="ignore"):
            for value in (0, depth):
                distance = (value - sx) / ux
                hit_y = sy + distance * uy
                best = np.minimum(best, np.where((distance >= 0) & (hit_y >= inner) & (hit_y <= inner + width), distance, np.inf))
            for value in (inner, inner + width):
                distance = (value - sy) / uy
                hit_x = sx + distance * ux
                best = np.minimum(best, np.where((distance >= 0) & (hit_x >= 0) & (hit_x <= depth), distance, np.inf))
    return np.where((best >= minimum) & (best <= reach), best, np.inf)


def evaluate(layout, yaw, gap, beam, reach, mode, ultrasound_delay_ms=120):
    pose, box, marker, collision = layout
    ultrasound = mode == "ultrasound"
    left, right = [
        first_visible(pose, box, side, gap / 2, yaw, beam, reach, 20 if ultrasound else 0)
        for side in (-1, 1)
    ]
    lhit, rhit = np.isfinite(left), np.isfinite(right)
    triggered = lhit | rhit
    # Reserve a measurement window before accepting a hit. Digital IR has three
    # 5 ms firmware confirmations. Neither window includes steering.
    settle = int(np.ceil(SPEED * (ultrasound_delay_ms if ultrasound else 15) / (1000 * STEP)))
    stable = triggered.copy()
    for i in range(1, settle + 1):
        stable[:, i:] &= triggered[:, :-i]
    stable[:, :settle] = False
    stable &= np.arange(len(DISTANCE)) < collision[:, None]
    hit = stable.any(axis=1)
    rows = np.arange(len(collision))
    first = stable.argmax(axis=1)
    a, b = left[rows, first], right[rows, first]
    both_hit = np.isfinite(a) & np.isfinite(b)
    both = both_hit.copy()
    if ultrasound:
        both[both_hit] = abs(a[both_hit] - b[both_hit]) < 60  # existing ambiguity threshold
    correct = hit & ~both & (b < a)
    hazard = ~marker & (collision < len(DISTANCE))
    nuisance = marker & (collision == len(DISTANCE))  # marker would not contact this path
    lead = (collision - first) * STEP
    return dict(hazard=int(hazard.sum()), correct=int((hazard & correct).sum()),
                early=int((hazard & correct & (lead >= NOSE_RESERVE)).sum()),
                wrong=int((hazard & hit & ~correct & ~both).sum()),
                ambiguous=int((hazard & hit & both).sum()),
                marker_cases=int(nuisance.sum()), marker_hits=int((nuisance & hit).sum()),
                leads=lead[hazard & correct].tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path(".pio/angle-trial/angles.csv"))
    parser.add_argument("--gap-mm", type=int, nargs="+", default=(100, 130, 160),
                        help="Sensor module center spacings in mm")
    parser.add_argument("--v2020", action="store_true",
                        help="Compare the documented 2020 HC-SR04 beam angles with a 205 ms delay")
    args = parser.parse_args()
    if any(gap <= 0 for gap in args.gap_mm):
        parser.error("--gap-mm requires positive spacings")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    layouts_by_path = {"straight": [layouts(0)], "curves": [layouts(r) for r in (-240, 240, -120, 120)]}
    rows = []
    profiles = [("ultrasound", 7.5, 260), ("ultrasound", 12, 260),
                ("ultrasound", 7.5, 220), ("ultrasound", 7.5, 320),
                ("digital_ir", 17.5, 180)]
    ultrasound_delay = 120
    if args.v2020:
        profiles = [("ultrasound", beam, reach) for beam, reach in product((15, 20), (220, 260))]
        ultrasound_delay = 205
    for mode, beam, reach in profiles:
        for path, layouts_ in layouts_by_path.items():
            for gap, yaw in product(dict.fromkeys(args.gap_mm), ANGLES):
                results = [evaluate(layout, yaw, gap, beam, reach, mode, ultrasound_delay)
                           for layout in layouts_]
                summary = {key: sum(result[key] for result in results) for key in results[0] if key != "leads"}
                leads = [lead for result in results for lead in result["leads"]]
                rows.append(dict(mode=mode, path=path, gap_mm=gap, half_beam_deg=beam,
                                 range_mm=reach, outward_deg=yaw,
                                 confirmation_ms=ultrasound_delay if mode == "ultrasound" else 15,
                                 **summary,
                                 p10_lead_mm=round(float(np.percentile(leads, 10))) if leads else ""))
    with args.out.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(rows)} angle/settings rows -> {args.out}")


if __name__ == "__main__":
    main()
