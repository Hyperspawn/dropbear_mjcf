#!/usr/bin/env python3
"""
Extract every visual mesh from the messy CAD-export MJCF and map it onto the clean
skeleton's segments, in PELVIS-FRAME coordinates (where the CAD asymmetry cancels).

Output: mesh_map.json  =>  { "assets": {name:{file,scale}},
                             "segments": {seg: [{mesh,pos[3],quat[4]}, ...]} }
The generator drapes these as VISUAL geoms (group 2, no collision) on the matching
clean bodies; clean primitive geoms remain the colliders.
"""
import os, json, xml.etree.ElementTree as ET
import numpy as np, mujoco

SRC = r"H:\hyperspawn\sim\mjcf\dropbear_mjcf.xml"
HERE = os.path.dirname(os.path.abspath(__file__))

# anatomical joint positions in pelvis frame (from mesh-distribution analysis)
KNEE_Z, ANKLE_Z = -0.47, -0.88
SHO_Z, ELB_Z, WRI_Z = 0.42, 0.22, 0.02
HEAD_Z = 0.59
HIP_Y, SH_Y = 0.061, 0.175

SEG_ORIGIN = {
    "pelvis": (0,0,0), "torso": (0,0,0), "head": (0,0,HEAD_Z),
    "R_thigh": (0,-HIP_Y,0),   "R_shank": (0,-HIP_Y,KNEE_Z),  "R_foot": (0,-HIP_Y,ANKLE_Z),
    "L_thigh": (0, HIP_Y,0),   "L_shank": (0, HIP_Y,KNEE_Z),  "L_foot": (0, HIP_Y,ANKLE_Z),
    "R_uarm": (0,-SH_Y,SHO_Z), "R_farm": (0,-SH_Y,ELB_Z),     "R_hand": (0,-SH_Y,WRI_Z),
    "L_uarm": (0, SH_Y,SHO_Z), "L_farm": (0, SH_Y,ELB_Z),     "L_hand": (0, SH_Y,WRI_Z),
}

def limb(name):
    if name is None: return "other"
    if name.startswith("LH_"): return "L_arm"
    if name.startswith("RH_"): return "R_arm"
    if name.startswith("LL_"): return "L_leg"
    if name.startswith("RL_"): return "R_leg"
    if name.startswith("head"): return "head"
    if name.startswith(("PG_RMD-X10-S2_MIR4__1","PG_RMD-X10-V3__1")): return "R_leg"
    if name.startswith(("PG_RMD-X10-S2_MIR4__2","PG_RMD-X10-V3Rot")): return "L_leg"
    if name.startswith(("PG_","torso","root")): return "trunk"
    return "other"

def segment(lb, z):
    if lb == "trunk": return "pelvis" if z < 0.08 else "torso"
    if lb == "head":  return "head"
    if lb in ("R_leg","L_leg"):
        s = lb[0]
        return f"{s}_thigh" if z > KNEE_Z else (f"{s}_shank" if z > ANKLE_Z else f"{s}_foot")
    if lb in ("R_arm","L_arm"):
        s = lb[0]
        return f"{s}_uarm" if z > ELB_Z else (f"{s}_farm" if z > WRI_Z else f"{s}_hand")
    return None

# --- parse old asset for mesh file + scale
tree = ET.parse(SRC); root = tree.getroot()
asset_info = {}   # mesh name -> (file, scale)
for me in root.findall("./asset/mesh"):
    f = me.get("file"); nm = me.get("name") or os.path.splitext(os.path.basename(f))[0]
    asset_info[nm] = (f, me.get("scale", "0.001 0.001 0.001"))

m = mujoco.MjModel.from_xml_path(SRC)
d = mujoco.MjData(m); mujoco.mj_forward(m, d)
bn = lambda i: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i)
mn = lambda i: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, i)
hipR = d.xpos[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,"PG_RMD-X10-S2_MIR4__1_Rotor_1")]
hipL = d.xpos[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,"PG_RMD-X10-S2_MIR4__2_Rotor_1")]
H = (hipR + hipL) / 2.0

segments, assets, seen = {}, {}, set()
quat = np.zeros(4)
for g in range(m.ngeom):
    did = m.geom_dataid[g]
    if did < 0: continue
    name = bn(m.geom_bodyid[g]); lb = limb(name); z = float(d.geom_xpos[g][2] - H[2])
    seg = segment(lb, z)
    if seg is None: continue
    mesh_name = mn(did)
    if mesh_name not in asset_info:        # fall back to geom's own mesh file ref
        continue
    # MuJoCo recenters each mesh to its CoM/principal axes (mesh_pos/mesh_quat) and bakes
    # that into geom_pos/quat on load. geom_xpos/xmat is the ALREADY-baked world frame, so
    # we must PRE-compensate: solve for the written frame R0,p0 such that after MuJoCo
    # re-applies (mesh_pos,mesh_quat) the world frame equals the old one (translated).
    Rw = d.geom_xmat[g].reshape(3, 3)            # baked world rotation
    mqmat = np.zeros(9); mujoco.mju_quat2Mat(mqmat, m.mesh_quat[did]); mqmat = mqmat.reshape(3, 3)
    R0 = Rw @ mqmat.T                            # pre-bake rotation
    p = (d.geom_xpos[g] - H - R0 @ m.mesh_pos[did]) - np.array(SEG_ORIGIN[seg])
    mujoco.mju_mat2Quat(quat, R0.flatten())
    key = (seg, mesh_name, round(float(p[0]),3), round(float(p[1]),3), round(float(p[2]),3))
    if key in seen: continue
    seen.add(key)
    mid = m.geom_matid[g]
    col = m.mat_rgba[mid] if mid >= 0 else m.geom_rgba[g]
    segments.setdefault(seg, []).append(dict(
        mesh=mesh_name, pos=[round(float(x),5) for x in p],
        quat=[round(float(x),6) for x in quat],
        color=[round(float(x),3) for x in col]))
    f, sc = asset_info[mesh_name]; assets[mesh_name] = dict(file=f, scale=sc)

out = dict(assets=assets, segments=segments)
with open(os.path.join(HERE, "mesh_map.json"), "w") as fp: json.dump(out, fp)
print(f"unique mesh-geoms: {len(seen)}   unique mesh files: {len(assets)}")
print("per-segment mesh counts:")
for s in ["pelvis","torso","head","R_thigh","R_shank","R_foot","L_thigh","L_shank","L_foot",
          "R_uarm","R_farm","R_hand","L_uarm","L_farm","L_hand"]:
    print(f"  {s:8} {len(segments.get(s,[]))}")
