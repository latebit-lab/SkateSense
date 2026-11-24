#!/usr/bin/env python3
"""
Convert a SkateSense export (GET /api/export, "skatesense-dataset.json") into
Edge Impulse CSV files, one per sample:

    <out>/<trick>.<id>.csv
        timestamp,accX,accY,accZ,gyrX,gyrY,gyrZ
        0,0.1234,-0.0479,9.8113,0.427,-1.220,0.061
        5,...

timestamp is in ms from the start of the window (200 Hz -> 5 ms steps),
acceleration in m/s^2 and angular rate in deg/s. The Edge Impulse class is
the trick (taken from the file name); landing quality, stance, obstacle,
rider etc. stay metadata and are written to:

    <out>/samples.csv    one row per exported sample (for your own analysis)
    <out>/info.labels    Edge Impulse uploader manifest (label + metadata)

Usage:
    python3 tools/export_to_edge_impulse.py skatesense-dataset.json
    python3 tools/export_to_edge_impulse.py dataset.json --qualities clean,sketchy,fail,bail --out ei_all
    python3 tools/export_to_edge_impulse.py dataset.json --tricks ollie,kickflip,no_trick
    python3 tools/export_to_edge_impulse.py dataset.json --obstacles flat

Stance (regular / goofy). A goofy kickflip is the mirror image of a regular
one, so the signals differ in sign on some axes. Three ways to handle it:
    (default)          label = trick, stance only in the metadata
    --stance-label     label = <trick>_<stance>, e.g. kickflip_goofy
    --mirror-goofy     goofy samples are mirrored into regular ones (label =
                       trick, one class for both stances). Needs the sensor
                       axis along the board: --nose-axis x|y|z (default x);
                       the up axis comes from the export's calibration.
    --stances goofy    only these stances

Standard library only (Python 3.8+).
"""

import argparse
import csv
import json
import sys
from collections import Counter
from pathlib import Path

EXPECTED_AXES = ["accX", "accY", "accZ", "gyrX", "gyrY", "gyrZ"]
# Samples recorded before the firmware stored obstacles were all on flat ground,
# samples from before the stance field count as regular.
LEGACY_OBSTACLE = "flat"
LEGACY_STANCE = "regular"
STANCES = ("regular", "goofy")
AXIS_INDEX = {"x": 0, "y": 1, "z": 2}


def mirror_axes(up, nose):
    """Sign flips that turn a goofy sample into a regular one.

    Goofy vs regular is a reflection across the board's vertical plane along
    its length, i.e. the lateral axis is negated: acceleration (a vector) flips
    on the lateral axis, angular rate (a pseudo-vector) on the other two.
    """
    lateral = 3 - up - nose
    signs = [1] * 6
    signs[lateral] = -1
    signs[3 + up] = -1
    signs[3 + nose] = -1
    return signs


def parse_list(value):
    return [v.strip().lower() for v in value.split(",") if v.strip()] if value else []


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input", type=Path, help="JSON file downloaded from the device (Dataset -> Export)")
    ap.add_argument("--qualities", default="clean,sketchy",
                    help="comma-separated landing qualities to export (default: clean,sketchy)")
    ap.add_argument("--tricks", default="", help="only these tricks (comma-separated; default: all)")
    ap.add_argument("--obstacles", default="", help="only these obstacles (comma-separated; default: all)")
    ap.add_argument("--stances", default="", help="only these stances: regular, goofy (default: both)")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--stance-label", action="store_true", help="label = <trick>_<stance> (e.g. kickflip_goofy)")
    mode.add_argument("--mirror-goofy", action="store_true", help="mirror goofy samples into regular ones")
    ap.add_argument("--nose-axis", default="x", choices=sorted(AXIS_INDEX),
                    help="sensor axis along the board (nose-tail), for --mirror-goofy (default: x)")
    ap.add_argument("--out", type=Path, default=Path("ei_csv"), help="output directory (default: ei_csv)")
    args = ap.parse_args(argv)

    with args.input.open(encoding="utf-8") as f:
        doc = json.load(f)

    if doc.get("version") != 1:
        sys.exit(f"Unsupported export version {doc.get('version')!r} (expected 1)")
    axes = doc.get("axes")
    if axes != EXPECTED_AXES:
        sys.exit(f"Unexpected axes {axes!r}, expected {EXPECTED_AXES}")

    rate = float(doc["sample_rate_hz"])
    acc_scale = float(doc["acc_scale_to_ms2"])
    gyro_scale = float(doc["gyro_scale_to_dps"])
    period_ms = 1000.0 / rate

    qualities = set(parse_list(args.qualities))
    tricks = set(parse_list(args.tricks))
    obstacles = set(parse_list(args.obstacles))
    stances = set(parse_list(args.stances))
    if stances - set(STANCES):
        sys.exit(f"--stances: unknown {', '.join(sorted(stances - set(STANCES)))} (use regular, goofy)")

    signs = None
    if args.mirror_goofy:
        mount = str((doc.get("calibration") or {}).get("mount", "")).lower()
        if len(mount) != 2 or mount[1] not in AXIS_INDEX:
            sys.exit("--mirror-goofy needs a calibrated device (export has no calibration mount axis)")
        up, nose = AXIS_INDEX[mount[1]], AXIS_INDEX[args.nose_axis]
        if up == nose:
            sys.exit(f"--nose-axis {args.nose_axis} is the up axis ({mount.upper()}); pick the axis along the board")
        signs = mirror_axes(up, nose)
    args.out.mkdir(parents=True, exist_ok=True)

    written, skipped = Counter(), Counter()
    rows, manifest = [], []

    for s in doc.get("samples", []):
        trick, quality, sid = s.get("trick", ""), s.get("quality", ""), s.get("id")
        s.setdefault("obstacle", LEGACY_OBSTACLE)
        s.setdefault("stance", LEGACY_STANCE)
        if quality not in qualities:
            skipped[f"quality={quality}"] += 1
            continue
        if tricks and trick not in tricks:
            skipped[f"trick={trick}"] += 1
            continue
        if obstacles and s["obstacle"] not in obstacles:
            skipped[f"obstacle={s['obstacle']}"] += 1
            continue
        if stances and s["stance"] not in stances:
            skipped[f"stance={s['stance']}"] += 1
            continue
        data = s.get("data") or []
        if not data or any(len(r) != 6 for r in data):
            skipped["malformed"] += 1
            print(f"warning: sample {sid} has malformed data, skipped", file=sys.stderr)
            continue

        label = f"{trick}_{s['stance']}" if args.stance_label else trick
        mirrored = bool(signs) and s["stance"] == "goofy"
        if mirrored:
            data = [[v * k for v, k in zip(r, signs)] for r in data]

        name = f"{label}.{sid}.csv"
        with (args.out / name).open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["timestamp"] + EXPECTED_AXES)
            for i, r in enumerate(data):
                w.writerow([round(i * period_ms)]
                           + [f"{v * acc_scale:.4f}" for v in r[:3]]
                           + [f"{v * gyro_scale:.3f}" for v in r[3:]])

        meta = {k: s.get(k) for k in ("id", "quality", "stance", "obstacle", "rider", "t_unix_ms", "trigger_index",
                                       "peak_gyro_dps", "peak_acc_g") if s.get(k) is not None}
        if mirrored:
            meta["mirrored"] = True
        rows.append({"file": name, "label": label, "trick": trick, **meta})
        manifest.append({
            "path": name,
            "category": "split",            # let Edge Impulse split train/test
            "label": {"type": "label", "label": label},
            "metadata": {k: str(v) for k, v in meta.items()},
        })
        written[label] += 1

    if rows:
        fields = ["file", "label", "trick", "id", "quality", "stance", "mirrored", "obstacle", "rider", "t_unix_ms",
                  "trigger_index", "peak_gyro_dps", "peak_acc_g"]
        with (args.out / "samples.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
        with (args.out / "info.labels").open("w", encoding="utf-8") as f:
            json.dump({"version": 1, "files": manifest}, f, indent=1)

    total = sum(written.values())
    print(f"Wrote {total} CSV files to {args.out}/ ({len(data) if total else 0} samples x 6 axes each, "
          f"{rate:g} Hz, qualities: {','.join(sorted(qualities))})")
    if signs:
        print(f"Goofy samples mirrored (sign flips {signs})")
    for label, n in sorted(written.items()):
        print(f"  {label:24s} {n}")
    if skipped:
        print("Skipped: " + ", ".join(f"{k} x{n}" for k, n in sorted(skipped.items())))
    if total == 0:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
