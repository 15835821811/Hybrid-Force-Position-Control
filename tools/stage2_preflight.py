"""Verify physical model isolation and inertial regression before formal runs."""

import argparse
from pathlib import Path

import mujoco
import numpy as np

from v6_mujoco.dual_robust_capture.adapter import Stage2Adapter
from v6_mujoco.dual_robust_capture.inertial import (
    InertiaEstimator, PRIOR, impulse_terms, physical_projection, spatial_inertia, target_parameters,
)
from v6_mujoco.dual_robust_capture.scenes import Scenario, baseline, precision_scene, settings


def synthetic_identification():
    theta = physical_projection(np.array([22., .15, -.09, .2, .33, .28, .34, .007, -.008, .004]))
    seconds = np.linspace(0., 4., 2001)
    omega = np.array([1.3, 2.3, 3.3, 2.6, 3.9, 5.3])
    amplitude = np.array([.09, .07, .055, .5, .65, .40])
    phase = np.linspace(.2, 1., 6)
    motion = amplitude * np.sin(omega * seconds[:, None] + phase)
    derivative = omega * amplitude * np.cos(omega * seconds[:, None] + phase)
    terms = [impulse_terms(vector) for vector in motion]
    mass, first = theta[0], theta[1:4]
    tensor = spatial_inertia(theta)[3:, 3:]
    linear, angular = motion[:, :3], motion[:, 3:]
    dlinear, dangular = derivative[:, :3], derivative[:, 3:]
    p = mass * linear + np.cross(angular, first)
    h = np.cross(first, linear) + angular @ tensor.T
    load = np.column_stack((mass * dlinear + np.cross(dangular, first) + np.cross(angular, p),
                            np.cross(first, dlinear) + dangular @ tensor.T
                            + np.cross(linear, p) + np.cross(angular, h)))
    residual = []
    estimator = InertiaEstimator(np.zeros((2, 3)))
    for end in range(80, len(seconds), 20):
        start = end - 80
        t = seconds[start:end + 1]
        Y = terms[end][0] - terms[start][0] + np.trapz([term[1] for term in terms[start:end + 1]], t, axis=0)
        y = np.trapz(load[start:end + 1], t, axis=0)
        residual.append(float(np.max(abs(y - Y @ theta))))
        estimator.regressions.append((Y / .025, y / .025))
        estimator.fit()
    assert max(residual) < 1e-5, max(residual)
    assert estimator.applied > 0 and np.linalg.norm(estimator.theta - theta) < np.linalg.norm(PRIOR - theta)
    projected = physical_projection(np.array([35., 3., 4., 5., -.1, .9, .01, .3, .2, .4]))
    mass, center, inertia = target_parameters(projected)
    principal = np.linalg.eigvalsh(inertia)
    assert 14. <= mass <= 26. and np.linalg.norm(center) <= .020 + 1e-12 and 2. * principal.max() < principal.sum()
    return dict(maximum_impulse_residual_SI=max(residual), projected_spatial_inertia_positive=True,
                estimated_theta=estimator.theta, reference_theta=theta,
                prior_error=float(np.linalg.norm(PRIOR - theta)), final_error=float(np.linalg.norm(estimator.theta - theta)),
                parameter_updates=estimator.applied, last_effective_rank=estimator.rank)


def isolation():
    xml = precision_scene(baseline.SCENE.read_text(encoding="utf-8"))
    plant_rows = []
    for case in (Scenario("proof_A"), Scenario("proof_B", mass_scale=.78, inertia_scale=(.82, 1.14, 1.09),
                                           com_offset_m=(.01, 0., -.01))):
        config = baseline.case_config("nominal", baseline.Plan())
        config.update(case.config("R3"), first_port=None, stagger_s=0., alignment_s=2., approach_s=1.7)
        adapter = Stage2Adapter(baseline.Plan(), config, settings())
        truth = adapter.truth_plant(xml)
        public = adapter.policy_factory(xml, truth.data.qpos[truth.qj[:7]].copy(), None)
        assert truth.model is not public.plant.model
        assert not np.shares_memory(truth.model.body_mass, public.plant.model.body_mass)
        assert all(not key.startswith("truth_") and not key.startswith("stage2_") for key in public.cfg)
        assert truth.model.opt.tolerance == public.plant.model.opt.tolerance == 1e-12
        assert truth.model.opt.solver == public.plant.model.opt.solver == mujoco.mjtSolver.mjSOL_NEWTON
        assert np.all(public.plant.data.qvel[public.plant.tv] == 0.)
        for tested in (truth, public.plant):
            node = tested.target
            assert tested.model.opt.timestep == .002 and tested.model.nu == 14
            assert np.all(tested.model.body_inertia[node] > 0.)
        node = truth.target
        plant_rows.append(dict(truth_mass_kg=truth.model.body_mass[node], public_mass_kg=public.plant.model.body_mass[node],
                               truth_com_m=truth.model.body_ipos[node].copy(),
                               public_com_m=public.plant.model.body_ipos[node].copy()))
    assert plant_rows[0]["truth_mass_kg"] != plant_rows[1]["truth_mass_kg"]
    assert plant_rows[0]["public_mass_kg"] == plant_rows[1]["public_mass_kg"] == 20.
    np.testing.assert_array_equal(plant_rows[0]["public_com_m"], plant_rows[1]["public_com_m"])
    return dict(rows=plant_rows, exclusive_model_objects=True, initialized_from_truth_target_velocity=False,
                controller_receives_truth_case_or_parameters=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    baseline.environment()
    baseline.scene_contract()
    evidence = dict(isolation=isolation(), synthetic_identification=synthetic_identification())
    baseline.write_atomic(args.destination, evidence)
    print(args.destination)


if __name__ == "__main__":
    main()
