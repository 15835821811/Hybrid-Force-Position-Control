"""Pre-registered physical, timing and measurement contracts for the new layout."""

import numpy as np

from v6_mujoco.full_chain.acceleration import JOINT_ACCELERATION_LIMIT
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS, G5

from .book import ROOT, load, sha


PUBLIC_SOURCE = ROOT/"output/dual_arm_v1/runs/DUAL_V1_13_geometric_public_60s/config.json"
PURE_SOURCE = ROOT/"output/dual_arm_v1/runs/DUAL_V1_12_geometric_pure_60s/config.json"
TIMESTEP = .002
CONFIRMATION = .04
ABSOLUTE_RATE = float(np.deg2rad(.005))
ABSOLUTE_POSE = float(np.deg2rad(.05))
P_DRIFT = 1e-4
H_DRIFT = 1e-5
ACTUAL_LOAD = 1.
PREDICTED_LOAD = .8
SETTLE_SECONDS = 12.
WINDOWS = {"nominal20": (18.,20.), "long60": (20.,80.), "relative20": (18.,20.)}
LOAD_POSITION_LIMIT = .0005
LOAD_ROTATION_LIMIT = float(np.deg2rad(.1))
SPATIAL_TARGET_LINEAR_W = np.array([.004,.001,-.002])
SPATIAL_TARGET_OMEGA_BODY = np.array([.020,np.sqrt(.080**2-.020**2-.015**2),-.015])


def public_settings():
    saved = load(PUBLIC_SOURCE)
    return dict(sensors=saved["sensors"], estimator=saved["estimator"], config_sha256=sha(PUBLIC_SOURCE))


def description():
    pure = load(PURE_SOURCE)
    return dict(frame=dict(W="fixed inertial frame",B="+x forward, +y left, +z up",T="target COM/body frame"),
                target_spin_Body_rad_s=pure["target_omega_body_rad_s"], dt_s=TIMESTEP,
                capture_limits_si=CAPTURE_LIMITS, capture_confirmation_s=CONFIRMATION,
                actual_joint_accel_rad_s2=JOINT_ACCELERATION_LIMIT, predicted_rho_max=PREDICTED_LOAD,
                actual_rho_max=ACTUAL_LOAD, closed_port_limits_si=[LOAD_POSITION_LIMIT,LOAD_ROTATION_LIMIT],
                maximum_momentum_drift_si=dict(linear=P_DRIFT,angular=H_DRIFT),
                absolute_rate_rad_s=ABSOLUTE_RATE, fixed_inertial_pose_evaluation_rad=ABSOLUTE_POSE,
                inertia_pose_gate_scope="Additional fixed-reference attitude tracking check for the new mode",
                absolute_control_transition_s_after_second_latch=SETTLE_SECONDS,
                fixed_windows_s_after_second_latch=WINDOWS, relative_limits=G5,
                public=public_settings(),
                relative_mode="Relative pose and speed with locked construct reference and possible co-rotation",
                absolute_mode="Target inertial angular velocity and fixed attitude, internal motion allowed",
                convergence_deadline_s_after_second_latch=20., pure_config_sha256=sha(PURE_SOURCE))
