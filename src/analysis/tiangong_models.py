"""Load the existing Tiangong upper-body MJCF or its extracted Inspire hand."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import mujoco
import numpy as np
import yaml

from robot_hand_viewer import neutral, coupling_rows, render_preview, run_viewer

ROOT = Path(__file__).resolve().parents[2]
MODELS = {"hand": ROOT / "assets/inspire_hand/right_hand.xml",
          "upperbody": ROOT / "assets/tiangong_upperbody/upperbody.xml"}
HAND_FLEXION = {"index_joint_0", "middle_joint_0", "ring_joint_0", "little_joint_0", "thumb_joint_1"}


def load_model(kind):
    model = mujoco.MjModel.from_xml_path(str(MODELS[kind]))
    data = mujoco.MjData(model)
    neutral(model, data)
    return model, data


def check_controls(model, kind):
    rows = []
    for index in range(model.nu):
        for fraction in (.25, .75):
            data = mujoco.MjData(model)
            neutral(model, data)
            lower, upper = model.actuator_ctrlrange[index]
            target = float(lower + fraction * (upper - lower))
            data.ctrl[index] = target
            for _ in range(round(2.5 / model.opt.timestep)):
                mujoco.mj_step(model, data)
            joint = model.actuator_trnid[index, 0]
            actual = float(data.qpos[model.jnt_qposadr[joint]])
            mimic_errors = []
            for child, parent, coefficients in coupling_rows(model):
                c, p = model.jnt_qposadr[[child, parent]]
                expected = model.qpos0[c] + np.polynomial.polynomial.polyval(data.qpos[p] - model.qpos0[p], coefficients)
                mimic_errors.append(abs(float(data.qpos[c] - expected)))
            error = abs(target - actual)
            passed = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all() and error < .05 and max(mimic_errors, default=0) < .02)
            rows.append({"control":model.actuator(index).name,"target_rad":target,"actual_rad":actual,
                         "tracking_error_rad":error,"mimic_error_rad":max(mimic_errors,default=0),"passed":passed})
    return {"status":"passed" if all(row['passed'] for row in rows) else "failed", "asset":kind,
            "source":"existing tiangong_infra_ws half-body MJCF", "physical_hinges":model.njnt,
            "independent_controls":model.nu,"couplings":model.neq,"gravity_m_s2":model.opt.gravity.tolist(),
            "scope":"source settings preserved; isolated target/coupling smoke test, not contact/grasp certification", "responses":rows}


def main(kind="hand"):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check',action='store_true')
    mode.add_argument('--render',action='store_true')
    parser.add_argument('--smoke-seconds',type=float,default=0)
    args = parser.parse_args()
    model,data = load_model(kind)
    path = MODELS[kind]
    print(f'Loaded existing MJCF: {path}',flush=True)
    output = path.parent/'analysis'
    if args.check:
        output.mkdir(exist_ok=True)
        report = check_controls(model,kind)
        (output/'control_report.yaml').write_text(yaml.safe_dump(report,sort_keys=False))
        print(f"{kind}: {report['status']}; {model.nu} control channels, {len(report['responses'])} stepped commands.")
        if report['status'] != 'passed':raise SystemExit('Control check failed; see control_report.yaml')
    elif args.render:
        output.mkdir(exist_ok=True)
        render_preview(model,data,output/'preview.png')
        print(f'Saved {output / "preview.png"}')
    else:
        title = 'Inspire hand' if kind=='hand' else 'Tiangong upper body'
        run_viewer(model,data,args.smoke_seconds,title=title,closure_controls=HAND_FLEXION)
