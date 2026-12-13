"""Audit one archived or freshly recorded run using only Python's standard library."""
import argparse
import csv
import math
from pathlib import Path

STAGES = ("fixed_hits", "random_fixed_hits", "small_hits", "big_hits")
ROOT = Path(__file__).resolve().parents[1]


def read_rows(folder, name):
    path = folder / (name + ".csv")
    if not path.exists():
        path = folder / name / (name + ".csv")
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows or any(None in row or None in row.values() for row in rows):
        raise ValueError(f"{path}: empty or incomplete CSV")
    return rows


def audit(folder):
    score = read_rows(folder, "score")
    vision = read_rows(folder, "vision")
    first = {}
    last = [0] * 5
    last_t = -1
    for row in score:
        t = float(row["sim_s"])
        counts = [int(row[key]) for key in (*STAGES, "shots")]
        if not math.isfinite(t) or t < last_t or any(a < b for a, b in zip(counts, last)):
            raise ValueError("Nonmonotonic score log. Check whether runs were mixed.")
        if sum(counts[:4]) > counts[4]:
            raise ValueError("More valid hits than shots")
        for key, count in zip(STAGES, counts):
            if count >= 5:
                first.setdefault(key, t)
        last, last_t = counts, t
    fields = ("sim_s", "tx_m", "ty_m", "tz_m", "rx_rad", "ry_rad", "rz_rad",
              "reproj_px", "yaw_abs_rad", "pitch_abs_rad", "delta_yaw_rad", "delta_pitch_rad")
    for i, row in enumerate(vision, 2):
        if not all(math.isfinite(float(row[name])) for name in fields):
            raise ValueError(f"vision.csv row {i} contains a non-finite reading")
    print(f"{folder.name}   completed={len(first)}/4   hits={last[:4]}   shots={last[4]}")
    print("First 5 hits (sim s):", " / ".join(f"{first[k]:.3f}" if k in first else "-" for k in STAGES))
    print(f"Simulator score={score[-1]['sim_score']}   penalty={score[-1]['penalty']}   vision rows={len(vision)}")
    return len(first) == 4


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path, nargs="?", default=ROOT / "结果" / "原实测")
    args = parser.parse_args()
    try:
        raise SystemExit(0 if audit(args.folder) else 1)
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))
