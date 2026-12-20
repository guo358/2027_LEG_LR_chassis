"""MuJoCo 仿真对照。仅底盘平衡与运动，不包含实机接口。"""
import json
from pathlib import Path
import mujoco as mj
import numpy as np
import torch
import torch.nn as nn
HERE = Path(__file__).resolve().parent
FLAT_XML = HERE / "wheel_leg_stand.xml"
ARENA_XML = HERE / "wheel_leg_arena.xml"
TARGET_TOTAL_MASS = 10.0
REST_ANGLE = -0.32033
DM8009_ARMATURE = 1.95e-04 * 9.0 * 9.0
WHEEL_ARMATURE = 0.001
WHEEL_GEAR_RATIO = 268.0 / 17.0

CONTROL_DT = 0.02
# Nominal points from P5 training (4–16 ms sensors, 4–10 ms actuators).
# These are simulation assumptions, not measured hardware latencies.
OBS_DELAY_MS = 10
ACT_DELAY_MS = 8
OBS_DIM = 35
ACT_DIM = 6
LEG_ACTION_SCALE = 0.5
WHEEL_VEL_ACTION_SCALE = 10.0
MAX_WHEEL_VEL = 150.0
DEFAULT_HEIGHT_CMD = 0.265
DEFAULT_LEG_KP = 60.0
DEFAULT_LEG_KD = 2.0

# Exact Isaac Lab action/observation joint order:
#   left_front1, left_rear1, right_front1, right_rear1, left_wheel, right_wheel
POLICY_JOINTS = (
    "left_crank_joint",
    "left_thigh_joint",
    "right_crank_joint",
    "right_thigh_joint",
    "left_wheel_joint",
    "right_wheel_joint",
)
MOTOR_NAMES = (
    "left_crank_sprocket_motor",
    "left_thigh_sprocket_motor",
    "right_crank_sprocket_motor",
    "right_thigh_sprocket_motor",
    "left_wheel_motor",
    "right_wheel_motor",
)
DRIVE_SPROCKET_JOINTS = (
    "left_crank_sprocket_joint",
    "left_thigh_sprocket_joint",
    "right_crank_sprocket_joint",
    "right_thigh_sprocket_joint",
)
DEFAULT_JOINT_POS = np.array(
    [REST_ANGLE, REST_ANGLE, REST_ANGLE, REST_ANGLE, 0.0, 0.0],
    dtype=np.float64,
)

DEADZONE = 0.12
MAX_VX = 2.5
MAX_YAW = float(2.0 * np.pi)
SPIN_YAW = 10.0
HEIGHT_MIN = 0.20
HEIGHT_MAX = 0.37
HEIGHT_RATE = 0.25
BASE_HEIGHT_BOUND = 0.17
TERMINATION_PITCH_DEG = 25.0
TERMINATION_ROLL_DEG = 30.0


def _load_wheel_curve():
    # Output-side knots exported from Isaac Lab. Gear reduction is already applied.
    curve = json.loads((HERE / "scut_m3508_268_17.json").read_text())
    speed = np.asarray(curve["speed_rad_s"], dtype=np.float64)
    limit = np.asarray(curve["limit_nm"], dtype=np.float64)
    if (curve["gear_ratio"] != WHEEL_GEAR_RATIO or curve["stall_nm"] != 5.5
            or speed.ndim != 1 or speed.size < 2 or limit.shape != speed.shape
            or not np.isfinite(speed).all() or not np.isfinite(limit).all()
            or speed[0] != 0 or not (np.diff(speed) > 0).all()
            or limit[-1] != 0 or limit.min() < 0 or limit.max() > 5.5):
        raise ValueError("Invalid SCUT M3508 wheel torque envelope")
    return speed, limit, curve["stall_nm"]
_WHEEL_SPEED, _WHEEL_TORQUE, _STALL_NM = _load_wheel_curve()
def wheel_torque_limit(joint_vel):
    speed = np.abs(joint_vel)
    if not np.isfinite(speed).all():
        raise ValueError("Non-finite wheel velocity")
    # SCUT's low-speed extension has duplicate zero knots. At rest use the first.
    return np.where(speed == 0, _STALL_NM, np.interp(speed, _WHEEL_SPEED, _WHEEL_TORQUE, right=0.0))
class Custom10kgSim2Sim:
    """10.0 kg no-spring MuJoCo runner matching Isaac Lab SCUT V14 obs/actuators."""

    def __init__(
        self,
        leg_kp: float = DEFAULT_LEG_KP,
        leg_kd: float = DEFAULT_LEG_KD,
        xml_path: Path = ARENA_XML,
    ) -> None:
        if not xml_path.exists():
            xml_path = FLAT_XML
        if not xml_path.exists():
            raise FileNotFoundError(f"Missing MuJoCo model: {xml_path}")
        self.xml_path = xml_path
        self.model = mj.MjModel.from_xml_path(str(xml_path))
        self.data = mj.MjData(self.model)
        self.leg_kp = float(leg_kp)
        self.leg_kd = float(leg_kd)

        self.base_id = self.model.body("base_link").id
        self.wheel_geom_ids = [self.model.geom("part_102_03").id, self.model.geom("part_217_03").id]
        self.wheel_body_ids = {self.model.body("left_wheel").id, self.model.body("right_wheel").id}

        # Scale base_link mass & inertia to match TARGET_TOTAL_MASS = 10.0 kg
        old_total = float(self.model.body_mass.sum())
        old_base = float(self.model.body_mass[self.base_id])
        new_base = old_base + (TARGET_TOTAL_MASS - old_total)
        scale = new_base / old_base
        self.model.body_mass[self.base_id] = new_base
        self.model.body_inertia[self.base_id] *= scale
        total_mass = float(self.model.body_mass.sum())
        assert abs(total_mass - TARGET_TOTAL_MASS) < 1e-4, f"Mass mismatch: {total_mass}"
        print(f"[Sim2Sim] Total model mass: {total_mass:.4f} kg (base_link={new_base:.4f} kg)", flush=True)

        # Match Isaac Lab passive joint damping & actuator armature
        self.model.dof_damping[6:] = 0.01
        self.model.dof_armature[6:] = 0.0001
        for jname in DRIVE_SPROCKET_JOINTS:
            dof = int(self.model.joint(jname).dofadr[0])
            self.model.dof_armature[dof] = DM8009_ARMATURE
        for jname in ("left_wheel_joint", "right_wheel_joint"):
            dof = int(self.model.joint(jname).dofadr[0])
            self.model.dof_armature[dof] = WHEEL_ARMATURE
            self.model.dof_damping[dof] = 0.0

        self.motor_ids = np.array([self.model.actuator(n).id for n in MOTOR_NAMES], dtype=np.int32)
        for idx in self.motor_ids[:4]:
            self.model.actuator_ctrlrange[idx] = [-40.0, 40.0]
        for idx in self.motor_ids[4:]:
            self.model.actuator_ctrlrange[idx] = [-5.5, 5.5]

        self.q_adr = np.array([self.model.joint(n).qposadr[0] for n in POLICY_JOINTS], dtype=np.int32)
        self.qd_adr = np.array([self.model.joint(n).dofadr[0] for n in POLICY_JOINTS], dtype=np.int32)
        self.sprocket_q_adr = np.array(
            [self.model.joint(n).qposadr[0] for n in DRIVE_SPROCKET_JOINTS], dtype=np.int32
        )
        self.sprocket_qd_adr = np.array(
            [self.model.joint(n).dofadr[0] for n in DRIVE_SPROCKET_JOINTS], dtype=np.int32
        )
        self.substeps = max(1, int(round(CONTROL_DT / float(self.model.opt.timestep))))
        self.last_raw_action = np.zeros(ACT_DIM, dtype=np.float64)
        mj.mj_setConst(self.model, self.data)
        self.stand_qpos = self._build_stand_qpos()
        self.reset()
        print(f"[Sim2Sim] sensor={OBS_DELAY_MS}ms actuator={ACT_DELAY_MS}ms "
              f"control={CONTROL_DT * 1000:g}ms", flush=True)

    def _build_stand_qpos(self) -> np.ndarray:
        self.data.qpos[:] = self.model.qpos0
        for side in ("left", "right"):
            for limb in ("thigh", "thigh_sprocket", "crank", "crank_sprocket"):
                adr = int(self.model.joint(f"{side}_{limb}_joint").qposadr[0])
                self.data.qpos[adr] = REST_ANGLE
        mj.mj_kinematics(self.model, self.data)
        # Lower base z so wheel tires just kiss ground z = 0
        wheel_centers_z = self.data.geom_xpos[self.wheel_geom_ids, 2]
        wheel_radius = 0.0635
        dz = float(np.min(wheel_centers_z) - wheel_radius)
        self.data.qpos[2] -= dz
        mj.mj_forward(self.model, self.data)
        return self.data.qpos.copy()

    def reset(self) -> None:
        mj.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self.stand_qpos
        self.data.qvel[:] = 0.0
        self.data.ctrl[:] = 0.0
        self.last_raw_action.fill(0.0)
        self._sensor_sample = None
        mj.mj_forward(self.model, self.data)

    def get_obs(
        self,
        vx_cmd: float,
        yaw_cmd: float,
        height_cmd: float,
        ctrl_mode_obs: np.ndarray | None = None,
    ) -> np.ndarray:
        # mj_step integrates qpos after computing xmat. Read the same sample time
        # for the IMU, joint positions and velocities.
        rot = np.empty(9)
        mj.mju_quat2Mat(rot, self.data.qpos[3:7])
        R_base = rot.reshape(3, 3)
        # In MuJoCo freejoint, qvel[3:6] is angular velocity in body frame
        root_ang_vel_b = self.data.qvel[3:6]
        projected_gravity_b = R_base.T @ np.array([0.0, 0.0, -1.0], dtype=np.float64)

        q_6 = self.data.qpos[self.q_adr]
        qd_6 = self.data.qvel[self.qd_adr]
        q_obs = q_6 - DEFAULT_JOINT_POS
        q_obs[4:6] = 0.0  # mute_wheel_pos_obs = True

        obs = np.zeros(OBS_DIM, dtype=np.float32)
        obs[0:3] = np.clip([vx_cmd, 0.0, yaw_cmd], -100.0, 100.0)
        obs[3] = np.clip(height_cmd, 0.0, 1.0) * 5.0
        obs[4:7] = np.clip(root_ang_vel_b, -100.0, 100.0) * 0.5
        obs[7:10] = np.clip(projected_gravity_b, -100.0, 100.0)
        obs[10:16] = np.clip(q_obs, -100.0, 100.0)
        obs[16:22] = np.clip(qd_6, -200.0, 200.0) * 0.1
        obs[22:28] = np.clip(self.last_raw_action, -100.0, 100.0)
        # ctrl_mode_obs: normal=1 or [0,0,0,0,1, peak*5, phase] during ballistic jump
        if ctrl_mode_obs is None:
            obs[28:35] = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
        else:
            obs[28:35] = np.asarray(ctrl_mode_obs, dtype=np.float32)
        return obs

    def step_policy(
        self,
        actor: nn.Module,
        vx_cmd: float,
        yaw_cmd: float,
        height_cmd: float,
        ctrl_mode_obs: np.ndarray | None = None,
    ) -> dict:
        if not np.isfinite((vx_cmd, yaw_cmd, height_cmd)).all():
            raise ValueError("Non-finite policy command")
        dt_ms = float(self.model.opt.timestep) * 1000
        if not np.isclose(self.substeps * dt_ms, CONTROL_DT * 1000):
            raise ValueError("Physics steps must span one control period")
        # Never apply a command early. E.g. 8 ms becomes 10 ms at a 5 ms step.
        sample_at = self.substeps - int(np.ceil(OBS_DELAY_MS / dt_ms))
        apply_at = int(np.ceil(ACT_DELAY_MS / dt_ms))
        if not (0 < sample_at < self.substeps and 0 < apply_at < self.substeps):
            raise ValueError("Delays must fit inside a control period")
        obs = self.get_obs(vx_cmd, yaw_cmd, height_cmd, ctrl_mode_obs=ctrl_mode_obs)
        # On reset the robot is already at rest. Never replay the previous episode.
        if self._sensor_sample is not None:
            obs[4:22] = self._sensor_sample
        if not np.isfinite(obs).all():
            raise ValueError("Non-finite policy observation")
        with torch.no_grad():
            raw = actor(torch.from_numpy(obs).unsqueeze(0)).squeeze(0).numpy().astype(np.float64)
        if raw.shape != (ACT_DIM,) or not np.isfinite(raw).all():
            raise ValueError("Expected six finite policy actions")
        raw = np.clip(raw, -100.0, 100.0)
        # Keep the previous target until the new packet arrives. The actor still
        # observes its most recently issued action, as in SCUT.
        targets = np.stack((self.last_raw_action, raw))
        q_targets = np.clip(DEFAULT_JOINT_POS[:4] + LEG_ACTION_SCALE * targets[:, :4], -0.95, 0.55)
        v_targets = np.clip(WHEEL_VEL_ACTION_SCALE * targets[:, 4:6], -MAX_WHEEL_VEL, MAX_WHEEL_VEL)
        self.last_raw_action[:] = raw

        ground_hit_body = ""
        for substep in range(self.substeps):
            if substep == sample_at:
                self._sensor_sample = self.get_obs(vx_cmd, yaw_cmd, height_cmd)[4:22].copy()
            idx = int(substep >= apply_at)
            q_target, v_target = q_targets[idx], v_targets[idx]
            # Collocated leg PD on the driven sprocket joints avoids MuJoCo equality constraint phase lag
            q_leg = self.data.qpos[self.sprocket_q_adr]
            qd_leg = self.data.qvel[self.sprocket_qd_adr]
            # DM8009P DCMotor model
            tau_pd_leg = self.leg_kp * (q_target - q_leg) - self.leg_kd * qd_leg
            tau_max_leg = np.minimum(80.0 * (1.0 - qd_leg / 19.0), 40.0)
            tau_min_leg = np.maximum(80.0 * (-1.0 - qd_leg / 19.0), -40.0)
            tau_leg = np.clip(tau_pd_leg, tau_min_leg, tau_max_leg)

            qd_wheel = self.data.qvel[self.qd_adr[4:6]]
            # M3508 + C620 with the SCUT V14_2 wheel velocity controller.
            tau_pd_wheel = 0.2 * (v_target - qd_wheel)
            tau_lim_wheel = wheel_torque_limit(qd_wheel)
            tau_wheel = np.clip(tau_pd_wheel, -tau_lim_wheel, tau_lim_wheel)

            self.data.ctrl[self.motor_ids[:4]] = tau_leg
            self.data.ctrl[self.motor_ids[4:6]] = tau_wheel
            mj.mj_step(self.model, self.data)
            if not ground_hit_body:
                for ci in range(self.data.ncon):
                    con = self.data.contact[ci]
                    b1 = int(self.model.geom_bodyid[con.geom1])
                    b2 = int(self.model.geom_bodyid[con.geom2])
                    if b1 == 0 and b2 not in self.wheel_body_ids:
                        ground_hit_body = mj.mj_id2name(self.model, mj.mjtObj.mjOBJ_BODY, b2) or f"body_{b2}"
                        break
                    if b2 == 0 and b1 not in self.wheel_body_ids:
                        ground_hit_body = mj.mj_id2name(self.model, mj.mjtObj.mjOBJ_BODY, b1) or f"body_{b1}"
                        break

        R_base = self.data.xmat[self.base_id].reshape(3, 3)
        up_z = float(np.clip(R_base[2, 2], -1.0, 1.0))
        tilt_deg = float(np.rad2deg(np.arccos(up_z)))
        roll_deg = float(np.rad2deg(np.arctan2(R_base[2, 1], R_base[2, 2])))
        pitch_deg = float(np.rad2deg(np.arcsin(np.clip(-R_base[2, 0], -1.0, 1.0))))
        base_z = float(self.data.xpos[self.base_id, 2])
        wheel_bottom_z = float(np.min(self.data.geom_xpos[self.wheel_geom_ids, 2]) - 0.0635)
        rel_base_z = base_z - wheel_bottom_z
        vel_b = R_base.T @ self.data.qvel[0:3]
        yaw_rate = float(self.data.qvel[5])
        fall_reason = ""
        if (not np.isfinite(base_z)) or (not np.isfinite(tilt_deg)):
            fall_reason = "nonfinite"
        elif ground_hit_body:
            fall_reason = f"contact:{ground_hit_body}"
        elif rel_base_z < BASE_HEIGHT_BOUND:
            fall_reason = f"low_height:{rel_base_z:.3f}m"
        elif abs(pitch_deg) > TERMINATION_PITCH_DEG:
            fall_reason = f"pitch:{pitch_deg:+.1f}deg"
        elif abs(roll_deg) > TERMINATION_ROLL_DEG:
            fall_reason = f"roll:{roll_deg:+.1f}deg"
        fallen = bool(fall_reason)
        return {
            "base_z": base_z,
            "tilt_deg": tilt_deg,
            "vx_b": float(vel_b[0]),
            "yaw_rate": yaw_rate,
            "fallen": fallen,
            "fall_reason": fall_reason,
        }
