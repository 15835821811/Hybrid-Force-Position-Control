"""Compare event-conditioned impulse predictions with finite-contact observations."""

import numpy as np

from v6_mujoco.dual_chain.dynamics import mass_matrix
from v6_mujoco.dual_opt_capture.evaluate import DT, integrate_pair

from .configuration import double_lock_configuration
from .impact_dynamics import predict
from .kinematics import capture_geometry
from .postcapture_cost import capture_motion, fixed_policy_return
from .readback import AnalysisState


IMPACT_WINDOW_S = .010


def finite_contact_impulse(trace, port, start, stop):
    n = trace["contact_normal_N"][start:stop+1, port]
    return float(np.trapz(n, trace["time_s"][start:stop+1]))


def impact_evidence(result, trace, plant):
    geometry = AnalysisState(plant)
    origin_W = geometry.sample(trace, 0).subtree_com[0].copy()
    predictions = []
    tick_ports = {}
    latch_tick = {
        event["port"]: int(round(event["time_s"] / DT))
        for event in result["qualification"]["latches"]
    }
    for event in result["events"]:
        first = event["first_contact_s"]
        if first is not None:
            tick_ports.setdefault(round(first / DT), []).append(event["port"])
    finite = np.zeros((2, 3))
    totals = np.zeros(2)
    angular = np.zeros(3)
    for tick, ports in sorted(tick_ports.items()):
        data = geometry.sample(trace, max(tick - 1, 0))
        locked = data.eq_active[plant.welds].astype(bool)
        row = predict(plant, data, mass_matrix(plant.model, data), ports, locked, origin_W)
        row["first_contact_s"] = trace["time_s"][tick]
        row["prediction_time_s"] = data.time
        row["other_contact_at_prediction"] = trace["precontact"][max(tick-1, 0)]
        row["first_contact_si"] = trace["capture_si"][tick, ports]
        row["measured_normal_impulse_first_10ms_Ns"] = read = []
        row["measured_normal_impulse_to_lock_Ns"] = integrated = []
        row["actual_window_s"] = windows = []
        for port in ports:
            end = latch_tick.get(port, len(trace["time_s"])-1)
            window_end = min(end, tick + round(IMPACT_WINDOW_S / DT))
            read.append(finite_contact_impulse(trace, port, tick, window_end))
            integrated.append(finite_contact_impulse(trace, port, max(0, tick-1), end))
            windows.append(trace["time_s"][window_end] - trace["time_s"][tick])
            interval = slice(tick, end + 1)
            rotation = trace["goal_rotation_W"][interval, port]
            point = trace["goal_position_W"][interval, port] - origin_W
            # Stored wrenches act on target; transform to the opposite robot
            # wrench at the same station and transport to the fixed origin.
            for field, output in (("load_left_local", "left"), ("load_local", "right")):
                local = trace[field][interval, port]
                force = -(rotation @ local[:, :3, None]).squeeze(axis=-1)
                moment = -(rotation @ local[:, 3:, None]).squeeze(axis=-1)
                values = moment + np.cross(point, force)
                if output == "left":
                    incoming = values
                else:
                    outgoing = values
            finite[port] = integrate_pair(outgoing, incoming, trace["time_s"][interval])
        row["normal_impulse_error_first_10ms_Ns"] = row["normal_impulse_Ns"] - read
        totals[ports] = row["normal_impulse_Ns"]
        angular += np.sum(row["angular_impulse_on_robot_W_Nms"], axis=0)
        predictions.append(row)
    return dict(predictions=predictions, common_origin_W_m=origin_W,
                normal_impulse_predicted_Ns=totals,
                angular_impulse_predicted_net_W_Nms=angular,
                angular_impulse_actual_to_lock_W_Nms_by_port=finite,
                angular_impulse_actual_to_lock_net_W_Nms=np.sum(finite, axis=0))


def summarize(result, trace, plant):
    left, right = trace["load_left_local"], trace["load_local"]
    peak = np.maximum(np.linalg.norm(left[:, :, :3], axis=-1), np.linalg.norm(right[:, :, :3], axis=-1))
    moment = np.maximum(np.linalg.norm(left[:, :, 3:], axis=-1), np.linalg.norm(right[:, :, 3:], axis=-1))
    post = fixed_policy_return(result, trace)
    latches = result["qualification"]["latches"]
    added = dict(
        impact=impact_evidence(result, trace, plant),
        postcapture=post,
        observed=dict(force_peak_N_by_port=np.max(peak, axis=0),
                      moment_peak_Nm_by_port=np.max(moment, axis=0),
                      joint_position_peak_abs_rad=np.max(abs(trace["joint_q_rad"]), axis=0),
                      joint_speed_peak_rad_s=np.max(abs(trace["joint_dq_rad_s"]), axis=0),
                      joint_acceleration_peak_rad_s2=np.max(np.maximum(abs(trace["qacc_left_rad_s2"]),
                                                                    abs(trace["joint_ddq_rad_s2"])), axis=0),
                      joint_torque_peak_abs_Nm=np.max(abs(trace["actuator_torque_nm"]), axis=0)),
    )
    if len(latches) == 2:
        second = latches[-1]["time_s"]
        state = AnalysisState(plant).sample(trace, round(second / DT))
        added["double_lock"] = double_lock_configuration(plant, state, mass_matrix(plant.model, state))
        added["capture_motion"] = capture_motion(trace, second)
        times = trace["time_s"]
        before = times <= second + 1.e-9
        q = trace["capture_si"][before].max(axis=0)
        added["observed"].update(relative_pose_and_speed_peak_capture_si=q)
    return added
