"""Common physical scales and Pareto objectives for P0 through P4."""

from math import sqrt

import numpy as np

from .constraints import qualified


METHODS = ("P1", "P2", "P3", "P4")


def components(row):
    measured = row["capture"]
    evidence = row["observed"]
    post = evidence["postcapture"]
    movement = evidence["capture_motion"]
    impact = evidence["impact"]
    return dict(
        base_rate=measured["B_omega_rad_s"], base_angle=measured["B_R_rad"],
        impulse=measured["C_normal_Ns"], capture_load=measured["L"],
        capture_time=post["second_lock_s"], smoothness=movement["capture_joint_acceleration_rms_rad_s2"],
        capture_work=movement["capture_motor_absolute_work_J"],
        predicted_impulse=impact["normal_impulse_predicted_Ns"],
        predicted_angular_impulse=float(np.linalg.norm(impact["angular_impulse_predicted_net_W_Nms"])),
        lock_energy=post["relative_energy_at_lock_J"],
        post_energy=post["relative_energy_integral_Js"], post_time=post["stable_from_dual_lock_s"],
        post_load=max(post["load_fraction_by_port"]), post_work=post["absolute_motor_work_J"],
        task_time=post["task_time_s"],
    )


FLOORS = dict(base_rate=.001, base_angle=.002, impulse=.0002, capture_load=.05,
              capture_time=1., smoothness=.02, capture_work=.01, predicted_impulse=.0002,
              predicted_angular_impulse=.00001, lock_energy=.00005, post_energy=.00001,
              post_time=.5, post_load=.05, post_work=.0001, task_time=1.)


def normalization(p0):
    return {key: np.maximum(value, FLOORS[key]).tolist() for key, value in components(p0).items()}


def objective(row, scales):
    if not qualified(row):
        return None
    n = {name: np.asarray(value) / scales[name] for name, value in components(row).items()}
    base = sqrt(.5 * float(n["base_rate"]**2 + n["base_angle"]**2))
    arrival_impulse = float(np.linalg.norm(n["impulse"]) / sqrt(2.))
    motion = sqrt(.5 * float(n["smoothness"]**2 + n["capture_work"]**2))
    capture = float(.30*base + .25*arrival_impulse + .20*n["capture_load"] + .15*n["capture_time"] + .10*motion)
    impact = float(.8*np.linalg.norm(n["predicted_impulse"])/sqrt(2.) + .2*n["predicted_angular_impulse"])
    post = float(.50*n["post_energy"] + .25*n["post_time"] + .15*n["post_load"] + .10*n["post_work"])
    energy = float(n["lock_energy"])
    task = float(n["task_time"])
    return dict(base=base, arrival_impulse=arrival_impulse, load=float(n["capture_load"]),
                capture_time=float(n["capture_time"]), motion=motion, capture=capture,
                impact=impact, lock_energy=energy, post=post, task=task,
                scores=dict(P1=capture, P2=capture+.30*impact,
                            P3=capture+.12*energy+.55*post,
                            P4=capture+.30*impact+.12*energy+.55*post),
                measured_axes=[base, *map(float, n["impulse"]), float(n["capture_load"]),
                               float(n["post_energy"]), task])


def method_axes(method, values):
    axes = [values[key] for key in ("base", "arrival_impulse", "load", "capture_time", "motion")]
    if method in ("P2", "P4"):
        axes.append(values["impact"])
    if method in ("P3", "P4"):
        axes.extend([values["lock_energy"], values["post"]])
    return axes


def nondominated(rows, axes):
    """Return the finite sampled front, retaining tied and distinct qualified plans."""
    vectors = np.asarray([axes(row) for row in rows])
    return [row for row, boundary in zip(rows, vectors) if not np.any(
        np.all(vectors <= boundary, axis=1) & np.any(vectors < boundary, axis=1))]
