"""Registered experiment overlays applied to the truth model or public frontend."""

from copy import deepcopy
import json

from v6_mujoco.dual_opt_capture.evaluate import case_config, PROJECT_ROOT


REGISTRATION = PROJECT_ROOT / "configs/dual_closed_chain_control/pressure.json"
TRUTH_FIELDS = {"truth_mass_factor", "truth_inertia_factor", "truth_com_offset_m", "target_omega_body_rad_s"}
SENSOR_FIELDS = {"force_sigma_n", "moment_sigma_nm"}


def registered_case(case, plan):
    cases = json.loads(REGISTRATION.read_text(encoding="utf-8"))
    if case not in cases:
        return case_config(case, plan)
    config = deepcopy(case_config("nominal", plan))
    values = cases[case]
    if set(values) - TRUTH_FIELDS - {"sensors", "post_lock_measurement"} or set(values.get("sensors", {})) - SENSOR_FIELDS:
        raise ValueError("A pressure overlay may vary only registered truth parameters and public sensor noise")
    config.update({key: value for key, value in values.items() if key in TRUTH_FIELDS})
    config["sensors"].update(values.get("sensors", {}))
    if "post_lock_measurement" in values:
        overlay = values["post_lock_measurement"]
        if set(overlay) - SENSOR_FIELDS - {"pose_delay_s", "seed"}:
            raise ValueError("Unregistered post-lock public channel")
        config["post_lock_measurement"] = overlay
    config["case"] = case
    return config
