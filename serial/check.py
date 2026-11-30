"""Load each Dropbear serial model, stand it on the floor with its position servos at the standing pose, and report.

    pip install mujoco
    python serial/check.py                  every version: mass, joints, actuators, 2 s standing (held by the pelvis)
    python serial/check.py --render         also writes serial/dropbear_v2.png (offscreen render)
    python -m mujoco.viewer --mjcf serial/scene_v2.xml      look at it
"""
from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
VERSIONS = {"v1": "the 2025 CAD's motors (X10-S2 1:35 legs)", "v1_1": "Build A: CEM-60 legs (the robot today)",
            "v2": "the final actuators (X8-120, X10-200, X6-60)"}


def main() -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--render", action="store_true")
    a = ap.parse_args()
    for v, what in VERSIONS.items():
        m = mujoco.MjModel.from_xml_path(str(HERE / f"scene_{v}.xml"))
        d = mujoco.MjData(m)
        key = 0 if m.nkey else -1
        if key >= 0:
            mujoco.mj_resetDataKeyframe(m, d, key)
        mujoco.mj_forward(m, d)
        q0 = d.qpos.copy()
        if m.nu:
            d.ctrl[:] = [q0[m.jnt_qposadr[m.actuator_trnid[i, 0]]] for i in range(m.nu)]
        steps = int(2.0 / m.opt.timestep)
        for _ in range(steps):
            if m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE:           # hold the pelvis: a check, not a balance test
                d.qpos[:7] = q0[:7]
                d.qvel[:6] = 0
            mujoco.mj_step(m, d)
        mass = float(m.body_subtreemass[0])
        drift = float(np.abs(d.qpos[7:] - q0[7:]).max()) if m.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE else float(np.abs(d.qpos - q0).max())
        frc = np.abs(m.actuator_forcerange).max(1) if m.nu else []
        print(f"{v:5s} {what:46s} mass {mass:5.1f} kg  dof {m.nv:2d}  actuators {m.nu:2d}  "
              f"max servo force {max(frc) if len(frc) else 0:6.1f}  joint drift after 2 s {np.degrees(drift):5.2f} deg  "
              f"{'ok' if np.isfinite(d.qpos).all() else 'NaN'}")
        if a.render and v == "v2":
            r = mujoco.Renderer(m, 480, 640)
            cam = mujoco.MjvCamera()
            cam.lookat[:] = [0, 0, 0.9]
            cam.distance, cam.azimuth, cam.elevation = 3.2, 135, -12
            r.update_scene(d, cam)
            from PIL import Image
            Image.fromarray(r.render()).save(HERE / "dropbear_v2.png")
            print("wrote", HERE / "dropbear_v2.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
