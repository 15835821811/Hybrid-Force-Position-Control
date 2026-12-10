"""Frozen approach and reproducible Stage 2 truth and sensor cases."""

from copy import deepcopy
from dataclasses import asdict, dataclass
from xml.etree import ElementTree

import numpy as np

from v6_mujoco.dual_opt_capture import evaluate as baseline
from v6_mujoco.dual_opt_capture.synchronized import OptimalSettings


NEWTON_TOLERANCE = 1e-12
BLIND_SEED = 2026121002
NOMINAL_OMEGA = (.02, .07599342076785331, -.015)
SENSOR_LEVELS = (
    # Force noise, force bias bound, moment noise, moment bias bound,
    # position noise, attitude noise in degrees.
    (0., 0., 0., 0., 0., 0.),
    (.005, .01, .0005, .001, 5e-6, .002),
    (.015, .03, .0015, .003, 15e-6, .005),
)


def precision_scene(xml):
    root = ElementTree.fromstring(xml)
    option = root.find("option")
    if (option.get("integrator"), option.get("iterations"), option.get("timestep")) != ("RK4", "50", "0.002"):
        raise ValueError("The input scene differs from the frozen integration contract")
    if option.get("solver", "Newton") != "Newton" or float(option.get("tolerance")) != 1e-10:
        raise ValueError("Expected the unmodified historical Newton solver configuration")
    option.set("tolerance", str(NEWTON_TOLERANCE))
    return ElementTree.tostring(root, encoding="unicode")


def settings():
    registered = baseline.load_json(baseline.PROJECT_ROOT / "configs/dual_opt_capture/optimal_sync_detumbling.json")
    return OptimalSettings(**dict(registered["controller"], detumble=True))


@dataclass(frozen=True)
class Scenario:
    label: str
    omega_body: tuple = NOMINAL_OMEGA
    pose_delay_s: float = 0.
    force_delay_s: float = 0.
    sensor_level: int = 0
    mass_scale: float = 1.
    inertia_scale: tuple = (1., 1., 1.)
    com_offset_m: tuple = (0., 0., 0.)
    seed: int = 61813

    def config(self, method):
        force_sigma, force_bias, moment_sigma, moment_bias, pos_sigma, angle_deg = SENSOR_LEVELS[self.sensor_level]
        sensors = deepcopy(baseline.case_config("nominal", baseline.Plan())["sensors"])
        sensors.update(delay_s=self.pose_delay_s, force_delay_s=self.force_delay_s,
                       force_sigma_n=force_sigma, force_bias_n=force_bias, force_resolution_n=.005 if force_sigma else 0.,
                       moment_sigma_nm=moment_sigma, moment_bias_nm=moment_bias,
                       moment_resolution_nm=.0001 if moment_sigma else 0.,
                       position_sigma_m=pos_sigma, rotation_sigma_rad=float(np.deg2rad(angle_deg)),
                       seed=self.seed)
        moments = .3 * np.asarray(self.inertia_scale)
        if not (self.mass_scale > 0. and np.all(moments > 0.) and 2. * max(moments) < sum(moments)):
            raise ValueError("Unphysical target")
        return dict(stage2_method=method, stage2_scenario=self.label, stage2_tolerance=NEWTON_TOLERANCE, sensors=sensors,
                    target_omega_body_rad_s=self.omega_body, truth_mass_factor=self.mass_scale,
                    truth_inertia_factor=self.inertia_scale, truth_com_offset_m=self.com_offset_m)


def formal_scenarios():
    skew = tuple(np.full(3, .08 / np.sqrt(3.)))
    fast = tuple(1.5 * np.asarray(NOMINAL_OMEGA))
    return [
        Scenario("T00"),
        Scenario("T01", pose_delay_s=.005),
        Scenario("T02", pose_delay_s=.010),
        Scenario("T03", pose_delay_s=.020),
        Scenario("T04", pose_delay_s=.010, force_delay_s=.010),
        Scenario("T05", sensor_level=1),
        Scenario("T06", sensor_level=2),
        Scenario("T07", mass_scale=.8),
        Scenario("T08", mass_scale=1.2),
        Scenario("T09", inertia_scale=(.75, .75, .75)),
        Scenario("T10", inertia_scale=(1.25, 1.25, 1.25)),
        Scenario("T11", com_offset_m=(.008, -.011, .006)),
        Scenario("T12", skew, .010, .004, 1, .90, (.86, 1.12, 1.18), (.010, .006, -.004), 92012),
        Scenario("T13", fast, .020, .010, 2, 1.22, (1.14, .85, 1.24), (-.009, .004, .014), 92013),
    ]


def blind_scenarios():
    rng = np.random.default_rng(BLIND_SEED)
    rows = []
    for index in range(32):
        direction = rng.normal(size=3)
        omega = rng.uniform(.06, .12) * direction / np.linalg.norm(direction)
        direction = rng.normal(size=3)
        com = rng.uniform(0., .020) * direction / np.linalg.norm(direction)
        # Sampling positive principal second moments automatically satisfies the inertia triangle inequalities.
        second = rng.uniform(.70, 1.30, 3)
        inertia = (second.sum() - second) / 2.
        rows.append(Scenario(
            f"B{index + 1:02d}", tuple(omega), float(rng.uniform(0., .020)), float(rng.uniform(0., .010)),
            int(rng.integers(3)), float(rng.uniform(.70, 1.30)), tuple(inertia), tuple(com),
            int(rng.integers(1, 2**31 - 1)),
        ))
    return rows


def registration():
    return dict(formal=[asdict(case) for case in formal_scenarios()],
                blind=[asdict(case) for case in blind_scenarios()], blind_seed=BLIND_SEED)
