#!/usr/bin/env python3
"""
Generator for a CLEAN, RL/web-ready Dropbear humanoid MJCF, draped with the real
Dropbear CAD meshes for visual fidelity.

The canonical sources (dropbear_mjcf.xml / *.urdf / *.usd) are a Fusion-360 CAD-export
tangle: ~100 bodies, motor stator/rotor pairs, dead tie-rod "linkages", scrambled joint
labels (the knee actuator moves the foot 0 mm), and a 12-DOF Stewart head. There is no
clean source to convert. So we AUTHOR a clean 23-DOF direct-joint tree (Menagerie/G1
style) sized to Dropbear's real dimensions, and DRAPE the real meshes onto it:

  * skeleton joints sit at the real anatomical positions (knee/ankle/elbow/wrist found by
    clustering where the CAD meshes actually live, in pelvis-frame coords);
  * each mesh is a VISUAL geom (no collision) placed by its pelvis-frame pose
    (see extract_mesh_map.py -> mesh_map.json);
  * physics uses simple primitive COLLIDERS (capsules/boxes) -> fast + stable for
    MuJoCo Warp / mjlab batched RL.

DOF (23): per leg hip_pitch/roll/yaw + knee + ankle_pitch/roll; per arm
shoulder_pitch/roll/yaw + elbow + wrist_roll; waist_yaw. Fixed head for v1.

Run:  python gen_dropbear.py   ->  writes dropbear.xml + validates (compile + stand).
"""
import os, json

HERE = os.path.dirname(os.path.abspath(__file__))
MAP  = json.load(open(os.path.join(HERE, "mesh_map.json")))

# ---- anatomical positions (pelvis frame) -- MUST match extract_mesh_map.py SEG_ORIGIN
HIP_Y, SH_Y = 0.061, 0.175
THIGH, SHANK = 0.47, 0.41            # knee @ -0.47, ankle @ -0.88
SHO_Z, UARM, FARM = 0.42, 0.20, 0.20 # elbow @ +0.22, wrist @ +0.02
HEAD_Z = 0.59
BASE_Z = 1.02                        # pelvis(=hip center) height so soles touch ground
FOOT_FWD, FOOT_DZ = 0.04, -0.11

M = dict(pelvis=9.0, torso=15.0, head=3.0,
         hipx=0.7, thigh=4.0, shank=2.6, anklex=0.4, foot=1.05,
         shx=0.7, uarm=1.8, farm=1.2, hand=0.45)

def ind(s, n):
    pad = "  " * n
    return "\n".join(pad + ln if ln.strip() else ln for ln in s.split("\n"))

def drape(seg, cls="visual"):
    """visual mesh geoms for a segment."""
    out = []
    for it in MAP["segments"].get(seg, []):
        p = " ".join(f"{x:.5g}" for x in it["pos"])
        q = " ".join(f"{x:.6g}" for x in it["quat"])
        out.append(f'<geom class="{cls}" mesh="{it["mesh"]}" pos="{p}" quat="{q}"/>')
    return "\n".join(out)

def leg(side):
    s = "left" if side > 0 else "right"; sy = side
    roll_lo, roll_hi = -0.6, 0.6
    return f'''<body name="{s}_hip_pitch_link" pos="0 {sy*HIP_Y:.4f} 0">
  <inertial pos="0 0 0" mass="{M['hipx']}" diaginertia="0.001 0.001 0.001"/>
  <joint name="{s}_hip_pitch_joint" class="leg" axis="0 1 0" range="-2.0 2.0"/>
  <body name="{s}_hip_roll_link" pos="0 0 0">
    <inertial pos="0 0 0" mass="{M['hipx']}" diaginertia="0.001 0.001 0.001"/>
    <joint name="{s}_hip_roll_joint" class="leg" axis="1 0 0" range="{roll_lo} {roll_hi}"/>
    <body name="{s}_thigh_link" pos="0 0 0">
      <inertial pos="0 0 {-THIGH/2:.3f}" mass="{M['thigh']}" diaginertia="0.06 0.06 0.012"/>
      <joint name="{s}_hip_yaw_joint" class="leg" axis="0 0 1" range="-0.6 0.6"/>
      <geom class="col" type="capsule" fromto="0 0 -0.03 0 0 {-THIGH:.3f}" size="0.06"/>
{ind(drape(f"{s[0].upper()}_thigh"),3)}
      <body name="{s}_shank_link" pos="0 0 {-THIGH:.3f}">
        <inertial pos="0 0 {-SHANK/2:.3f}" mass="{M['shank']}" diaginertia="0.045 0.045 0.008"/>
        <joint name="{s}_knee_joint" class="leg" axis="0 1 0" range="0 2.3"/>
        <geom class="col" type="capsule" fromto="0 0 -0.02 0 0 {-SHANK:.3f}" size="0.05"/>
{ind(drape(f"{s[0].upper()}_shank"),4)}
        <body name="{s}_ankle_pitch_link" pos="0 0 {-SHANK:.3f}">
          <inertial pos="0 0 0" mass="{M['anklex']}" diaginertia="0.0006 0.0006 0.0006"/>
          <joint name="{s}_ankle_pitch_joint" class="ankle" axis="0 1 0" range="-0.9 0.6"/>
          <body name="{s}_foot_link" pos="0 0 0">
            <inertial pos="{FOOT_FWD} 0 {FOOT_DZ}" mass="{M['foot']}" diaginertia="0.003 0.006 0.006"/>
            <joint name="{s}_ankle_roll_joint" class="ankle" axis="1 0 0" range="-0.5 0.5"/>
            <geom class="foot" name="{s}_foot_col" type="box" pos="{FOOT_FWD} 0 {FOOT_DZ}" size="0.12 0.06 0.03"/>
{ind(drape(f"{s[0].upper()}_foot"),6)}
            <site name="{s}_foot" pos="{FOOT_FWD} 0 {FOOT_DZ-0.03}"/>
            <site name="imu_{s}_foot" pos="0 0 0" group="5"/>
          </body>
        </body>
      </body>
    </body>
  </body>
</body>'''

def arm(side):
    s = "left" if side > 0 else "right"; sy = side
    roll_lo, roll_hi = (-0.4, 1.8) if side > 0 else (-1.8, 0.4)
    return f'''<body name="{s}_shoulder_pitch_link" pos="0 {sy*SH_Y:.4f} {SHO_Z}">
  <inertial pos="0 0 0" mass="{M['shx']}" diaginertia="0.0008 0.0008 0.0008"/>
  <joint name="{s}_shoulder_pitch_joint" class="arm" axis="0 1 0" range="-3.0 1.8"/>
  <body name="{s}_shoulder_roll_link" pos="0 0 0">
    <inertial pos="0 0 0" mass="{M['shx']}" diaginertia="0.0008 0.0008 0.0008"/>
    <joint name="{s}_shoulder_roll_joint" class="arm" axis="1 0 0" range="{roll_lo} {roll_hi}"/>
    <body name="{s}_upper_arm_link" pos="0 0 0">
      <inertial pos="0 0 {-UARM/2:.3f}" mass="{M['uarm']}" diaginertia="0.006 0.006 0.002"/>
      <joint name="{s}_shoulder_yaw_joint" class="arm" axis="0 0 1" range="-1.6 1.6"/>
      <geom class="col" type="capsule" fromto="0 0 -0.02 0 0 {-UARM:.3f}" size="0.045"/>
{ind(drape(f"{s[0].upper()}_uarm"),3)}
      <body name="{s}_forearm_link" pos="0 0 {-UARM:.3f}">
        <inertial pos="0 0 {-FARM/2:.3f}" mass="{M['farm']}" diaginertia="0.004 0.004 0.0012"/>
        <joint name="{s}_elbow_joint" class="arm" axis="0 1 0" range="0 2.5"/>
        <geom class="col" type="capsule" fromto="0 0 -0.02 0 0 {-FARM:.3f}" size="0.035"/>
{ind(drape(f"{s[0].upper()}_farm"),4)}
        <body name="{s}_hand_link" pos="0 0 {-FARM:.3f}">
          <inertial pos="0 0 -0.04" mass="{M['hand']}" diaginertia="0.0004 0.0004 0.0004"/>
          <joint name="{s}_wrist_roll_joint" class="arm" axis="0 0 1" range="-1.6 1.6"/>
          <geom class="col" type="box" pos="0 0 -0.05" size="0.03 0.05 0.06"/>
{ind(drape(f"{s[0].upper()}_hand"),5)}
          <site name="{s}_palm" pos="0 0 -0.10"/>
        </body>
      </body>
    </body>
  </body>
</body>'''

LEG_J = ["hip_pitch","hip_roll","hip_yaw","knee","ankle_pitch","ankle_roll"]
ARM_J = ["shoulder_pitch","shoulder_roll","shoulder_yaw","elbow","wrist_roll"]
def all_joints():
    js = []
    for s in ("left","right"): js += [f"{s}_{j}_joint" for j in LEG_J]
    js += ["waist_yaw_joint"]
    for s in ("left","right"): js += [f"{s}_{j}_joint" for j in ARM_J]
    return js

def actuators():
    cls = {"hip_pitch":"leg","hip_roll":"leg","hip_yaw":"leg","knee":"leg",
           "ankle_pitch":"ankle","ankle_roll":"ankle","waist_yaw":"waist"}
    out = []
    for j in all_joints():
        base = j[:-6]
        key = base.split("_",1)[1] if base.startswith(("left_","right_")) else base
        out.append(f'<position name="{j}" joint="{j}" class="{cls.get(key,"arm")}"/>')
    return "\n".join(out)

def sensors():
    out = ['<framequat   name="imu_pelvis_quat" objtype="site" objname="imu_pelvis"/>',
           '<gyro        name="imu_pelvis_gyro" site="imu_pelvis" noise="5e-4" cutoff="35"/>',
           '<accelerometer name="imu_pelvis_acc" site="imu_pelvis" noise="1e-2" cutoff="157"/>',
           '<velocimeter name="imu_pelvis_vel"  site="imu_pelvis"/>',
           '<framepos    name="base_pos" objtype="site" objname="imu_pelvis"/>']
    for site in ["imu_torso","imu_head","imu_left_foot","imu_right_foot"]:
        out.append(f'<gyro name="{site}_gyro" site="{site}" noise="5e-4" cutoff="35"/>')
        out.append(f'<accelerometer name="{site}_acc" site="{site}" noise="1e-2" cutoff="157"/>')
    for j in all_joints():
        out += [f'<jointpos name="{j}_pos" joint="{j}"/>', f'<jointvel name="{j}_vel" joint="{j}"/>']
    for j in all_joints():
        out.append(f'<actuatorfrc name="{j}_frc" actuator="{j}"/>')
    for s in ("left","right"):
        out.append(f'<touch name="{s}_foot_touch" site="{s}_foot"/>')
    return "\n".join(out)

def assets_block():
    mats = '''<material name="robot"  rgba="0.62 0.64 0.67 1"/>
<material name="metal"  rgba="0.6 0.6 0.62 1"/>'''
    meshes = "\n".join(
        f'<mesh name="{n}" file="{i["file"]}" scale="{i["scale"]}"/>'
        for n, i in sorted(MAP["assets"].items()))
    return mats + "\n" + meshes

def keyframe():
    qpos = [0,0,BASE_Z, 1,0,0,0] + [0.0]*len(all_joints())
    return (f'<key name="stand" qpos="{" ".join(str(x) for x in qpos)}" '
            f'ctrl="{" ".join("0" for _ in all_joints())}"/>')

def build():
    legs = "\n".join([ind(leg(+1),3), ind(leg(-1),3)])
    arms = "\n".join([ind(arm(+1),4), ind(arm(-1),4)])
    return f'''<mujoco model="dropbear">
  <compiler angle="radian" autolimits="true" meshdir="../meshes"/>
  <option timestep="0.005" integrator="implicitfast"/>

  <default>
    <default class="dropbear">
      <joint armature="0.01" frictionloss="0.2" damping="0.3"/>
      <site size="0.012" rgba="1 0 0 1" group="5"/>
      <default class="leg">   <position kp="450" dampratio="1" inheritrange="1" forcerange="-200 200"/></default>
      <default class="ankle"> <position kp="220" dampratio="1" inheritrange="1" forcerange="-90 90"/></default>
      <default class="arm">   <position kp="90"  dampratio="1" inheritrange="1" forcerange="-45 45"/></default>
      <default class="waist"> <position kp="200" dampratio="1" inheritrange="1" forcerange="-120 120"/></default>
      <default class="visual"> <geom group="2" type="mesh" contype="0" conaffinity="0" density="0" material="robot"/></default>
      <default class="col">    <geom group="3" rgba="0.3 0.5 0.9 0.3"/></default>
      <default class="foot">
        <geom group="3" condim="6" friction="0.9 0.02 0.01" priority="1" solref="0.005 1" rgba="0.3 0.5 0.9 0.3"/>
      </default>
    </default>
  </default>

  <asset>
{ind(assets_block(),2)}
  </asset>

  <worldbody>
    <body name="pelvis" pos="0 0 {BASE_Z}" childclass="dropbear">
      <inertial pos="0 0 0" mass="{M['pelvis']}" diaginertia="0.08 0.06 0.06"/>
      <freejoint name="floating_base"/>
      <geom class="col" type="box" size="0.10 0.11 0.09"/>
{ind(drape("pelvis"),3)}
      <site name="imu_pelvis" pos="0 0 0"/>
      <camera name="track" pos="0 -2.6 0.4" xyaxes="1 0 0 0 0.3 1" mode="trackcom"/>

{legs}

      <body name="torso_link" pos="0 0 0">
        <inertial pos="0 0 0.28" mass="{M['torso']}" diaginertia="0.18 0.15 0.08"/>
        <joint name="waist_yaw_joint" class="waist" axis="0 0 1" range="-1.0 1.0"/>
        <geom class="col" type="box" pos="0 0 0.30" size="0.11 0.13 0.22"/>
{ind(drape("torso"),3)}
        <site name="imu_torso" pos="0 0 0.30"/>
        <body name="head_link" pos="0 0 {HEAD_Z}">
          <inertial pos="0 0 0" mass="{M['head']}" diaginertia="0.012 0.012 0.010"/>
          <geom class="col" type="sphere" size="0.12"/>
{ind(drape("head"),5)}
          <site name="imu_head" pos="0 0 0"/>
          <camera name="head_cam" pos="0.12 0 0.05" xyaxes="0 -1 0 0 0 1" fovy="70"/>
        </body>

{arms}
      </body>
    </body>
  </worldbody>

  <actuator>
{ind(actuators(),2)}
  </actuator>

  <sensor>
{ind(sensors(),2)}
  </sensor>

  <keyframe>
    {keyframe()}
  </keyframe>
</mujoco>
'''

if __name__ == "__main__":
    out = os.path.join(HERE, "dropbear.xml")
    xml = build()
    open(out, "w").write(xml)
    print("wrote", out, f"({len(xml)//1024} KB)")
    import mujoco, numpy as np
    m = mujoco.MjModel.from_xml_path(out)
    print(f"OK compile: nq={m.nq} nv={m.nv} nu={m.nu} nbody={m.nbody} ngeom={m.ngeom} "
          f"nmesh={m.nmesh} nsensor={m.nsensor} mass={sum(m.body_mass):.1f}kg")
    d = mujoco.MjData(m)
    # stand test needs a floor -> use scene.xml
    ms = mujoco.MjModel.from_xml_path(os.path.join(HERE,"scene.xml")); ds = mujoco.MjData(ms)
    mujoco.mj_resetDataKeyframe(ms, ds, 0); ds.ctrl[:] = ms.key_ctrl[0]
    for _ in range(400): mujoco.mj_step(ms, ds)
    print(f"stand 2s: base_z={ds.qpos[2]:.3f} (start {ms.key_qpos[0][2]:.3f})  "
          f"upright={'yes' if ds.qpos[2]>0.6 else 'NO'}  finite={np.all(np.isfinite(ds.qpos))}")
