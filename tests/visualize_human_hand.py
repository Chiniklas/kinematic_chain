#!/usr/bin/env python3
"""Visualize assets/human_hand.xml in MuJoCo; use --render for saved views."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/analysis"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--render", action="store_true", help="save the 3D hand demonstration without opening a window")
    modes.add_argument("--check", action="store_true", help="compile XML and check all segment lengths without a renderer")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "designs/mechanism_3/nominal/human_measurement")
    parser.add_argument("--curl", type=float, default=0., help="initial reference-curl progress, from 0 to 1")
    parser.add_argument("--smoke-seconds", type=float, default=0, help="close the interactive viewer after N seconds")
    args = parser.parse_args()
    if not 0 <= args.curl <= 1:
        parser.error("--curl must be between 0 and 1")
    if args.render:
        os.environ.setdefault("MUJOCO_GL", "egl")
        os.environ.setdefault("MPLBACKEND", "Agg")
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/kinematic-chain-matplotlib")
    import mujoco
    from human_hand import apply_pose, build_asset, check_geometry, render_report
    path, records, hand, layout = build_asset(ROOT)
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    print(f"Loaded {path}")
    print(check_geometry(model, records))
    apply_pose(model, data, args.curl)
    if args.check:
        return
    if args.render:
        output = render_report(model, data, args.output_dir.resolve(), records, hand, args.curl)
        print(f"Rendered right-hand demonstration to {output}")
        return
    from hand_controls import run_human_viewer
    run_human_viewer(model, data, layout, args.smoke_seconds)


if __name__ == "__main__":
    main()
