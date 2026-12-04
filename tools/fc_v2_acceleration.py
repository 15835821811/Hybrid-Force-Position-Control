"""Recompute the original R01 weld spike without integrating or changing the archive."""

import mujoco
import numpy as np

from tools.g1_candidate_common import plant
from v6_mujoco.adaptive_capture.governor import BrakeGovernor
from v6_mujoco.adaptive_capture.controller import DAMPING
from v6_mujoco.full_chain.acceleration import WeldAccelerationGovernor, weld_torque_mapping
from v6_mujoco.full_chain.book import OUT, load, operation, sha, write
from v6_mujoco.full_chain.journal import read
from v6_mujoco.postgrasp.physics import interface_observation


def main():
    source = OUT / "runs/R01_V2_02_continuous_sync"
    config = load(source / "config.json")
    trace = read(source / "raw")
    latch = int(np.flatnonzero(trace["latch_request"]).item())
    with operation("004_frozen_weld_acceleration", "diagnostic"):
        governor = BrakeGovernor(config["prior"], DAMPING, config["mission"]["solver_tolerance"],
                                 physical_interface=True)
        limit = WeldAccelerationGovernor(governor.models, governor.spec, 3.7)
        real = plant(config)
        real.latch()
        model, data = real.model, real.data
        _, vj = governor.spec.joint_addresses(model)
        samples = []
        for i in (latch, latch + 1, latch + 7, latch + 13):
            data.qpos[:] = trace["qpos"][i]
            data.qvel[:] = trace["qvel"][i]
            data.time = trace["time_s"][i]
            data.ctrl[:] = trace["ctrl_nm"][i]
            nominal = data.ctrl.copy()
            mujoco.mj_forward(model, data)
            original = data.qacc[vj].copy()
            mapping = weld_torque_mapping(model, data, vj)
            before = interface_observation(model, data, "postgrasp_latch", governor.tool_site, "target_grasp_site")
            command = limit.project(data, nominal)
            assert command is not None
            data.ctrl[:] = command
            mujoco.mj_forward(model, data)
            measured = data.qacc[vj].copy()
            after = interface_observation(model, data, "postgrasp_latch", governor.tool_site, "target_grasp_site")
            error = float(np.max(abs(measured - (original + mapping @ (command - nominal)))))
            assert error < 1e-7 and np.max(abs(measured)) < 4.0 and after["load_fraction"] < 0.8
            samples.append(dict(time_s=float(data.time), qdd_original_rad_s2=original, qdd_projected_rad_s2=measured,
                                original_rho=before["load_fraction"], projected_rho=after["load_fraction"],
                                delta_torque_nm=command-nominal, independent_mapping_error=error))
        real.assert_frozen()
        write(OUT / "frozen_weld_acceleration_check.json", dict(status="PASS", integration_steps=0,
              raw_index_sha256=sha(source / "raw/index.json"), samples=samples,
              scope="Archived true state for local verification only. Online projection uses public estimates."))


if __name__ == "__main__":
    main()
