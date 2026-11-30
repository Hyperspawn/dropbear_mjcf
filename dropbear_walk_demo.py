import time
import numpy as np
import mujoco
import mujoco.viewer

# === CONFIG ===
MODEL_PATH = "dropbear_mjcf.xml"  # <-- put your MJCF file path here

# PD gains
KP = 150.0
KD = 5.0

# Gait parameters
STEP_FREQ = 0.8        # steps per second
W = 2.0 * np.pi * STEP_FREQ

HIP_AMP   = 0.3        # rad
KNEE_AMP  = 0.6
PELVIS_ROLL_AMP = 0.08

HIP_OFFSET   = 0.0
KNEE_OFFSET  = -0.8    # slightly bent knees
PELVIS_ROLL_OFFSET = 0.0


def joint_id(model, name):
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
        raise RuntimeError(f"Joint '{name}' not found in model.")
    return jid

def actuator_id(model, name):
    aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    if aid < 0:
        raise RuntimeError(f"Actuator '{name}' not found in model.")
    return aid


def main():
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data = mujoco.MjData(model)

    # --- map actuators to joints (using your names) ---
    # Right leg
    act_PG_r_pitch = actuator_id(model, "PG_right_leg_pitch")
    act_PG_r_roll  = actuator_id(model, "PG_right_leg_roll")
    act_RL_hip     = actuator_id(model, "RL_hip_joint")
    act_RL_knee    = actuator_id(model, "RL_knee_actuator_joint")

    # Left leg
    act_PG_l_pitch = actuator_id(model, "PG_left_leg_pitch")
    act_PG_l_roll  = actuator_id(model, "PG_left_leg_roll")
    act_LL_hip     = actuator_id(model, "LL_hip_joint")
    act_LL_knee    = actuator_id(model, "LL_knee_actuator_joint")

    # Get joint indices for reading q and qdot
    j_PG_r_pitch = joint_id(model, "PG_right_leg_pitch")
    j_PG_r_roll  = joint_id(model, "PG_right_leg_roll")
    j_RL_hip     = joint_id(model, "RL_hip_joint")
    j_RL_knee    = joint_id(model, "RL_knee_actuator_joint")

    j_PG_l_pitch = joint_id(model, "PG_left_leg_pitch")
    j_PG_l_roll  = joint_id(model, "PG_left_leg_roll")
    j_LL_hip     = joint_id(model, "LL_hip_joint")
    j_LL_knee    = joint_id(model, "LL_knee_actuator_joint")

    # helper: get (q, qd) for a joint index
    def get_q_qd(jid):
        addr = model.jnt_qposadr[jid]
        q = data.qpos[addr]
        addr_v = model.jnt_dofadr[jid]
        qd = data.qvel[addr_v]
        return q, qd

    # PD torque helper
    def pd_torque(jid, q_des, qd_des=0.0, kp=KP, kd=KD):
        q, qd = get_q_qd(jid)
        return kp * (q_des - q) + kd * (qd_des - qd)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        t0 = time.time()
        while viewer.is_running():
            t = time.time() - t0
            phase_L = W * t
            phase_R = phase_L + np.pi  # right leg out of phase

            # --- desired angles for left leg (sagittal) ---
            hip_L_des  = HIP_OFFSET  + HIP_AMP  * np.sin(phase_L)
            knee_L_des = KNEE_OFFSET + KNEE_AMP * np.sin(phase_L + np.pi / 2.0)

            # pelvis roll for left (support / lateral sway)
            pelvis_roll_L_des = PELVIS_ROLL_OFFSET + PELVIS_ROLL_AMP * np.sin(phase_L)

            # --- desired angles for right leg ---
            hip_R_des  = HIP_OFFSET  + HIP_AMP  * np.sin(phase_R)
            knee_R_des = KNEE_OFFSET + KNEE_AMP * np.sin(phase_R + np.pi / 2.0)

            pelvis_roll_R_des = PELVIS_ROLL_OFFSET + PELVIS_ROLL_AMP * np.sin(phase_R)

            # --- compute torques via PD and write to actuators ---

            # Pelvis pitch (fore-aft) – here we drive both left/right pitch joints similarly
            tau_PG_l_pitch = pd_torque(j_PG_l_pitch, hip_L_des * 0.5)
            tau_PG_r_pitch = pd_torque(j_PG_r_pitch, hip_R_des * 0.5)

            # Pelvis roll (lateral sway)
            tau_PG_l_roll = pd_torque(j_PG_l_roll, pelvis_roll_L_des)
            tau_PG_r_roll = pd_torque(j_PG_r_roll, pelvis_roll_R_des)

            # Hip joints
            tau_LL_hip = pd_torque(j_LL_hip, hip_L_des)
            tau_RL_hip = pd_torque(j_RL_hip, hip_R_des)

            # Knee joints
            tau_LL_knee = pd_torque(j_LL_knee, knee_L_des)
            tau_RL_knee = pd_torque(j_RL_knee, knee_R_des)

            # Write torques into data.ctrl for each actuator
            data.ctrl[act_PG_l_pitch] = tau_PG_l_pitch
            data.ctrl[act_PG_r_pitch] = tau_PG_r_pitch

            data.ctrl[act_PG_l_roll]  = tau_PG_l_roll
            data.ctrl[act_PG_r_roll]  = tau_PG_r_roll

            data.ctrl[act_LL_hip]     = tau_LL_hip
            data.ctrl[act_RL_hip]     = tau_RL_hip

            data.ctrl[act_LL_knee]    = tau_LL_knee
            data.ctrl[act_RL_knee]    = tau_RL_knee

            # step sim
            mujoco.mj_step(model, data)
            viewer.sync()


if __name__ == "__main__":
    main()
