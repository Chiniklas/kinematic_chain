"""Local control validation and visualization for the vendored LEAP Hand."""
from __future__ import annotations

import argparse
import os
from pathlib import Path

import numpy as np
import yaml

from robot_hand_viewer import neutral, camera_for, visual_options, render_preview, run_viewer

ROOT = Path(__file__).resolve().parents[2]


def load_model(side):
    import mujoco
    path = ROOT / f"assets/leap_hand/scene_{side}.xml"
    model = mujoco.MjModel.from_xml_path(str(path))
    return model, mujoco.MjData(model)


def check_controls(model, side):
    """Step every actual position actuator in both directions under gravity."""
    import mujoco
    if model.nq != 16 or model.nu != 16:
        raise ValueError(f"Expected 16 joints/actuators; got {model.nq}/{model.nu}")
    rows = []
    for actuator in range(model.nu):
        joint = model.actuator_trnid[actuator, 0]
        for target in (-.15, .15):
            target = float(np.clip(target, *model.actuator_ctrlrange[actuator]))
            data = mujoco.MjData(model)
            neutral(model, data)
            data.ctrl[actuator] = target
            for _ in range(500):
                mujoco.mj_step(model, data)
            actual = float(data.qpos[model.jnt_qposadr[joint]])
            error = abs(target - actual)
            finite = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all())
            passed = finite and actual * target > 0 and error < .045
            rows.append({"actuator": model.actuator(actuator).name, "joint": model.joint(joint).name,
                         "target_rad": target, "actual_rad": actual, "absolute_error_rad": error,
                         "finite_state": finite, "contact_count": int(data.ncon), "passed": passed})
    report = {"asset": "LEAP Hand", "side": side, "status": "passed" if all(row["passed"] for row in rows) else "failed",
              "actuators": model.nu, "joints": model.nq, "test": "isolated +/-0.15 rad steps around neutral; original model physics/gravity",
              "gravity_m_s2": model.opt.gravity.tolist(), "steps_per_command": 500, "timestep_s": model.opt.timestep,
              "tracking_tolerance_rad": .045, "scope": "small-signal actuator smoke test; not full workspace/contact validation", "responses": rows}
    if report["status"] != "passed":
        failed = [row for row in rows if not row["passed"]]
        raise RuntimeError(f"LEAP actuator validation failed: {failed}")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("right", "left"), default="right")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="test all sixteen position actuators")
    mode.add_argument("--render", action="store_true", help="save an offscreen model preview")
    parser.add_argument("--smoke-seconds", type=float, default=0)
    args = parser.parse_args()
    if args.render:
        os.environ.setdefault("MUJOCO_GL", "egl")
    model, data = load_model(args.side)
    neutral(model, data)
    output = ROOT / "assets/leap_hand/analysis"
    if args.check:
        report = check_controls(model, args.side)
        output.mkdir(exist_ok=True)
        (output / f"control_report_{args.side}.yaml").write_text(yaml.safe_dump(report, sort_keys=False))
        print(f"LEAP {args.side}: all 16 actuator controls passed 32 stepped commands under gravity.")
    elif args.render:
        output.mkdir(exist_ok=True)
        render_preview(model, data, output / f"preview_{args.side}.png")
        print(f"Saved {output / f'preview_{args.side}.png'}")
    else:
        run_viewer(model, data, args.smoke_seconds, title="LEAP Hand")
