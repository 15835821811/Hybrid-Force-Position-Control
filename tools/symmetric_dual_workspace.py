"""Measure both arms' usable workspace around the frozen side-midpoint layout."""

import argparse
from itertools import product

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from v6_mujoco.dual_chain.dynamics import generalized_velocity, interfaces, mass_matrix
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.mission_audit.common import CAPTURE_LIMITS
from v6_mujoco.symmetric_dual.book import CUBE_OUT, load, operation, write
from v6_mujoco.symmetric_dual.engine import load_frozen_scene
from v6_mujoco.symmetric_dual.model import JOINT_SIGNS, TARGET_SPIN_BODY, Plant


POSITION_HALF_WIDTH_M = .05
ATTITUDE_ANGLE_DEG = 8.
SAMPLE_TIMES = (0.,.93,1.86)


def measure_pose(plant,center,attitude,observer,bus_pair):
    m,d = plant.model,plant.data
    lower,upper = plant.range.T
    q_previous = d.qpos[plant.qj].copy()
    travel,singular,shell_gap,clearance_margin = np.inf,np.inf,np.inf,np.inf
    fit = np.zeros((2,2))
    speed_fraction = 0.
    closest_pair = None

    for time in SAMPLE_TIMES:
        target_R = Rotation.from_rotvec(attitude).as_matrix()@Rotation.from_rotvec(time*TARGET_SPIN_BODY).as_matrix()
        d.qpos[plant.tq] = np.r_[center,np.roll(Rotation.from_matrix(target_R).as_quat(),1)]
        mujoco.mj_kinematics(m,d)
        sites = d.site_xpos[plant.goal].copy()
        axes = d.site_xmat[plant.goal].reshape(2,3,3).copy()
        u = np.clip((time-.16*np.arange(2))/1.7,0.,1.)
        gap = .035-(.035-.0002)*u*u*(3.-2.*u)
        gap_rate = -(.035-.0002)*6.*u*(1.-u)/1.7
        desired = sites - gap[:,None]*axes[:,:,2]

        def port_residual(q):
            d.qpos[plant.qj] = q
            mujoco.mj_kinematics(m,d)
            ep = d.site_xpos[plant.tool]-desired
            er = Rotation.from_matrix(d.site_xmat[plant.tool].reshape(2,3,3)@axes.transpose(0,2,1)).as_rotvec()
            return ep,er

        def residual(q):
            ep,er = port_residual(q)
            return np.r_[4.*ep.ravel(),er.ravel(),.001*(q-q_previous)]

        solution = least_squares(residual,q_previous,bounds=(lower+.025,upper-.025),max_nfev=50,ftol=1e-6)
        ep,er = port_residual(solution.x)
        q_previous = solution.x
        fit = np.maximum(fit,np.column_stack((np.linalg.norm(ep,axis=1),np.linalg.norm(er,axis=1))))
        d.qvel[:] = 0.
        d.qvel[plant.tv[3:]] = TARGET_SPIN_BODY
        mujoco.mj_forward(m,d)
        distances = plant.clearance(d)
        margins = distances - observer.minimum_clearance
        if np.min(margins) < clearance_margin:
            k = int(np.argmin(margins))
            clearance_margin,closest_pair = float(margins[k]),plant.collision_pairs[k].name
        shell_gap = min(shell_gap,float(distances[bus_pair]))
        travel = min(travel,float(min(np.min(solution.x-lower),np.min(upper-solution.x))))
        ports = interfaces(plant,d)
        G,drift = generalized_velocity(plant,mass_matrix(m,d),ports,d)
        singular = min(singular,float(np.linalg.svd(G,compute_uv=False)[-1]))
        task_speed = np.concatenate([np.r_[-g*port.target_R[:,2] - s*np.cross(port.target_J[3:]@d.qvel,port.target_R[:,2]),
                                            np.zeros(3)] for g,s,port in zip(gap_rate,gap,ports)])
        command = np.linalg.lstsq(G,task_speed-drift,rcond=None)[0]
        speed_fraction = max(speed_fraction,float(np.max(abs(command)/plant.speed)))

    checks = dict(both_interfaces=bool(np.all(fit<=CAPTURE_LIMITS[:2])),body_shell_and_arm_clearances=clearance_margin>=0.,
                  joint_travel=travel>=.025,task_independent=singular>1e-4,coupled_speed=speed_fraction<=1.)
    return dict(center_B_m=center,initial_rotation_vector_B_rad=attitude,checks=checks,passed=all(checks.values()),
                maximum_port_position_and_orientation_error_si=fit,minimum_joint_remaining_travel_rad=travel,
                min_generalized_task_singular_value=singular,maximum_velocity_limit_fraction=speed_fraction,
                minimum_cube_to_cube_distance_m=shell_gap,minimum_nonplanned_margin_m=clearance_margin,nearest_constraint=closest_pair)


def aggregate(trials):
    return dict(cases=len(trials),passed=sum(t["passed"] for t in trials),
        minimum_cube_to_cube_distance_m=min(t["minimum_cube_to_cube_distance_m"] for t in trials),
        minimum_joint_remaining_travel_rad=min(t["minimum_joint_remaining_travel_rad"] for t in trials),
        minimum_task_singular_value=min(t["min_generalized_task_singular_value"] for t in trials),
        worst_clearance_case=min(trials,key=lambda t:t["minimum_nonplanned_margin_m"]),
        failed=[t for t in trials if not t["passed"]])


def workspace_results():
    xml,manifest = load_frozen_scene()
    screen = load(CUBE_OUT/"layout_screening.json")
    selected = np.asarray(screen["selected"]["center_B_m"])
    home = np.asarray(manifest["left_start_joints_rad"])
    plant = Plant(xml,home)
    observer = Truth(plant)
    bus_pair = next(j for j,p in enumerate(plant.collision_pairs) if p.name=="bus__target")
    data = plant.data
    initial_q = np.r_[home,JOINT_SIGNS*home]
    translations = np.array(list(product((-1,0,1),repeat=3)))*POSITION_HALF_WIDTH_M
    angle = np.deg2rad(ATTITUDE_ANGLE_DEG)
    attitudes = np.vstack((np.zeros(3),angle*np.eye(3),-angle*np.eye(3)))
    trials = []
    for shift,orientation in product(translations,attitudes):
        data.qpos[plant.qj] = initial_q
        trials.append(measure_pose(plant,selected+shift,orientation,observer,bus_pair))
    nominal = next(row for row in trials if np.array_equal(row["center_B_m"],selected)
                   and not np.any(row["initial_rotation_vector_B_rad"]))
    return dict(model_id=manifest["model_id"],nominal=nominal,around_nominal=aggregate(trials),
          translation_grid_offset_m=translations,orientation_grid_rotation_vector_rad=attitudes,
          three_approach_times_s=SAMPLE_TIMES,scope="Coupled bilateral approach snapshots, all cases without integration",
          base_to_target_center_m=float(np.linalg.norm(selected)),target_center_B_m=selected,all_results=trials)


def check_workspace(report):
    summary = report["around_nominal"]
    print(f"{summary['passed']}/{summary['cases']} bilateral pose cases on {report['target_center_B_m']}",flush=True)
    print(f"Cube separation >= {summary['minimum_cube_to_cube_distance_m']:.6f} m, joint travel >= "
          f"{summary['minimum_joint_remaining_travel_rad']:.6f} rad",flush=True)
    if summary["failed"]:
        raise RuntimeError("Reachability failures in the local task volume; inspect the first violating constraints")


def verify_workspace():
    fresh = workspace_results()
    expected = load(CUBE_OUT/"workspace.json")
    assert fresh["model_id"]==expected["model_id"] and len(fresh["all_results"])==len(expected["all_results"])
    for a,b in zip(fresh["all_results"],expected["all_results"]):
        np.testing.assert_array_equal(a["center_B_m"],b["center_B_m"])
        np.testing.assert_array_equal(a["initial_rotation_vector_B_rad"],b["initial_rotation_vector_B_rad"])
        assert a["checks"]==b["checks"]
        for key in ("minimum_cube_to_cube_distance_m","minimum_joint_remaining_travel_rad",
                    "min_generalized_task_singular_value","maximum_velocity_limit_fraction"):
            np.testing.assert_allclose(a[key],b[key],rtol=1e-6,atol=1e-8)
    check_workspace(fresh)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--operation")
    mode.add_argument("--verify",action="store_true")
    args = parser.parse_args()
    if args.verify:
        verify_workspace()
    else:
        with operation(args.operation,"diagnostic"):
            report = workspace_results()
            write(CUBE_OUT/"workspace.json",report)
            check_workspace(report)
