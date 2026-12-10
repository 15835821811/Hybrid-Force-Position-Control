"""Six-parameter references and capture/post-capture metrics for Stage 1."""

from dataclasses import dataclass
from math import isfinite

import numpy as np
from numpy.polynomial import Polynomial
from scipy.spatial.transform import Rotation

from . import evaluate as physical
from .synchronized import OptimalSettings


OUTPUT = physical.PROJECT_ROOT / "output/dual_opt_capture_stage1_codesign"
BASELINE = "7654797f5dd051eaade6d20aebb86966914d801e"
NOMINAL_RUN = "coordinated_1-a7b3651180"
NOMINAL_Z = (3.7, 0., 0., 0., 0., 0.)
LABELS = ("T_ref", "delta_t", "a_L", "b_L", "a_R", "b_R")
BOUNDS = ((2.6, 5.), (-.10, .10), *((-.25, .25),) * 4)
# Round up the analytic envelopes over the entire registered domain.
SHAPE_LIMITS = (.25, .55, 1.2)  # rad, rad/s, rad/s²
H = Polynomial([0., 0., 0., 10., -15., 6.])
G = Polynomial([0., 0., 0., 64., -192., 192., -64.])
METRICS = ("B_omega_rad_s", "B_R_rad", "L_left", "L_right",
           "C_left_Ns", "C_right_Ns", "E_integral_Js")
FLOORS = (.001, .002, .05, .05, .001, .001, .00001)
WEIGHTS = (.30, .30, .15, .25)
COST_TOLERANCE = 1.e-6
SOURCES = ("goal_position_W", "goal_rotation_W", "detumble_torque_increment_Nm")


def extrema(polynomial):
    critical = polynomial.deriv().roots()
    interior = [float(root.real) for root in critical if abs(root.imag) < 1e-12 and 0. < root.real < 1.]
    return float(np.max(np.abs(polynomial(np.array([0., *interior, 1.])))))


@dataclass(frozen=True)
class Stage1Settings(OptimalSettings):
    delta_t: float = 0.
    shape_midpoints_rad: tuple = (0., 0.)
    shape_coefficient_limit = .25

    def __post_init__(self):
        super().__post_init__()
        middle = tuple(self.shape_midpoints_rad)
        if len(middle) != 2 or any(not isfinite(x) or abs(x) > self.shape_coefficient_limit for x in middle):
            raise ValueError("Expected two midpoint coefficients within ±0.25 rad")
        object.__setattr__(self, "shape_midpoints_rad", middle)

    def validate_timing(self):
        lo, hi = BOUNDS[0]
        if not lo - 1e-12 <= self.terminal_s <= hi + 1e-12 or not abs(self.delta_t) <= BOUNDS[1][1]:
            raise ValueError("Stage 1 reference timing outside the registered domain")
        expected = self.terminal_s * (2. / 3.7)
        if abs(self.alignment_s - expected) > 1e-12 or min(self.port_approach_s(i) for i in range(2)) <= 0.:
            raise ValueError("Invalid Stage 1 alignment split")

    def port_terminal_s(self, port):
        return self.terminal_s + (1 - 2 * port) * self.delta_t / 2.

    def port_approach_s(self, port):
        return self.approach_s + (1 - 2 * port) * self.delta_t / 2.

    def shape_motion(self, time):
        if self.delta_t == 0. and not any(self.shape_midpoints_rad):
            return super().shape_motion(time)
        end = np.array([self.port_terminal_s(i) for i in range(2)])
        s = np.clip(time / end, 0., 1.)
        a = np.asarray(self.shape_offsets_rad)
        b = np.asarray(self.shape_midpoints_rad)
        h = s**3 * (10. + s * (-15. + 6. * s))
        g = 64. * (s * (1. - s))**3
        dh = 30. * s**2 * (1. - s)**2
        dg = 192. * s**2 * (1. - s)**2 * (1. - 2. * s)
        return a * h + b * g, (a * dh + b * dg) / end

    def shape_peaks(self):
        peaks = []
        for i, (a, b) in enumerate(zip(self.shape_offsets_rad, self.shape_midpoints_rad)):
            trajectory = a * H + b * G
            end = self.port_terminal_s(i)
            peaks.append([extrema(trajectory.deriv(order)) / end**order for order in range(3)])
        return peaks


def settings_for(z):
    t_ref, delta, a_l, b_l, a_r, b_r = z
    alignment = 2. if t_ref == 3.7 else (2. / 3.7) * t_ref
    approach = 1.7 if t_ref == 3.7 else t_ref - alignment
    knobs = stage1_controller()
    knobs.update(alignment_s=alignment, approach_s=approach, delta_t=delta, detumble=True,
                 shape_offsets_rad=(a_l, a_r), shape_midpoints_rad=(b_l, b_r))
    return Stage1Settings(**knobs)


def stage1_controller():
    path = physical.PROJECT_ROOT / "configs/dual_opt_capture/optimal_sync_detumbling.json"
    return physical.load_json(path)["controller"]


def scenario_spins(scene):
    initial = np.asarray(scene["effective_config"]["target_omega_body_rad_s"])
    return dict(S1_nominal=initial, S2_skew_axis=np.full(3, .08 / np.sqrt(3.)),
                S3_faster_tumble=.12 * initial / np.linalg.norm(initial))


def base_motion(trace, base_q, stop):
    t = trace["time_s"][:stop + 1]
    omega = np.linalg.norm(trace["twist_B_W"][:stop + 1, 3:], axis=1)
    indices = np.asarray(base_q)[[4, 5, 6, 3]]
    attitude = Rotation.from_quat(trace["qpos"][:stop + 1, indices])
    return (float(np.sqrt(np.trapz(omega**2, t) / (t[-1] - t[0]))),
            float(np.max((attitude[0].inv() * attitude).magnitude())))


def angular_impulse(trace, first, second):
    """Signed target-side angular impulse about the fixed world origin."""
    window = slice(first, second + 1)
    r = trace["goal_rotation_W"][window]
    p = trace["goal_position_W"][window]

    def moment(key):
        local = trace[key][window]
        force = np.einsum("tpij,tpj->tpi", r, local[:, :, :3])
        couple = np.einsum("tpij,tpj->tpi", r, local[:, :, 3:])
        return np.cross(p, force) + couple

    port = physical.integrate_pair(moment("load_local"), moment("load_left_local"), trace["time_s"][window])
    net = port.sum(axis=0)
    return dict(reference_W_m=[0., 0., 0.], by_port_Nms=port, net_Nms=net,
                by_port_squared_Nms2=np.sum(port**2, axis=1), net_squared_Nms2=float(net @ net))


def measure(trace, plant, result):
    if not result["physical_pass"]:
        return None
    events = result["events"]
    t = trace["time_s"]
    locks = [event["actual_latch_s"] for event in events]
    second, first = max(locks), min(locks)
    k = int(round(second / physical.DT))
    end = k + int(round(2. / physical.DT))
    first_touch = int(round(min(event["first_contact_s"] for event in events) / physical.DT))
    # A reported load at a latch tick includes both the incoming and outgoing values.
    # The next control tick is the earliest time at which the new controller can act.
    if np.max(np.abs(trace["detumble_torque_increment_Nm"][:k + 1])) > 1.e-14:
        raise ValueError("The capture peak window overlaps the supplemental controller")
    b_rate, b_angle = base_motion(trace, plant.bq, k)
    low, high = trace["rho_left"], trace["rho_ports"]
    peak = np.maximum(low[:k + 1], high[:k + 1]).max(axis=0)
    extended_peak = np.vstack((low[:end + 1], high[:end])).max(axis=0)
    c_left, c_right = result["metrics"]["C_normal_Ns"]
    energy = trace["K_relative_J"]
    stable = result["diagnostics"]["stable_after_latch_s"]
    b6_rate, b6_angle = base_motion(trace, plant.bq, int(round(6. / physical.DT)))
    return dict(
        raw=dict(zip(METRICS, (b_rate, b_angle, *peak, c_left, c_right,
                               float(np.trapz(energy[k:end + 1], t[k:end + 1]))))),
        first_contact_s=[event["first_contact_s"] for event in events],
        lock_s=locks, lock_delay_left_minus_right_s=locks[0] - locks[1],
        single_lock_duration_s=second - first, capture_window_s=[0., second],
        energy_window_s=[second, t[end]], E_at_lock2_J=energy[k], E_at_2s_J=energy[end],
        stable_after_lock2_s=stable, stable_from_start_s=None if stable is None else second + stable,
        normal_peak_N=[event["pre_latch_normal_peak_N"] for event in events],
        normal_peak_all_N=[event["normal_peak_N"] for event in events],
        base_0_to_6=dict(B_omega_rad_s=b6_rate, B_R_rad=b6_angle),
        load_0_to_lock2_plus_2s=extended_peak,
        angular_impulse=angular_impulse(trace, first_touch, k),
    )


def objectives(metrics, scales):
    raw = metrics["raw"]
    x = np.square([raw[key] / scales[key] for key in METRICS])
    norm = np.array([np.mean(x[:2]), np.mean(x[2:4]), np.mean(x[4:6]), x[6]])
    pre = float(norm[:3] @ WEIGHTS[:3])
    return dict(zip(("B_norm", "L_norm", "C_norm", "E_norm"), norm),
                J_co=pre + WEIGHTS[3] * norm[3], J_pre=pre / .75)
