"""Register the translating and three-axis spinning target at the frozen port layout."""

import argparse

import mujoco
import numpy as np

from tools.symmetric_dual_layout import dynamic_screen
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.symmetric_dual.book import CUBE_OUT, load, operation, sha, write
from v6_mujoco.symmetric_dual.contract import PURE_SOURCE, SPATIAL_TARGET_LINEAR_W, SPATIAL_TARGET_OMEGA_BODY
from v6_mujoco.symmetric_dual.engine import load_frozen_scene
from v6_mujoco.symmetric_dual.model import Plant


PATH = CUBE_OUT/"spatial_initial_state.json"


def initial_check():
    xml,manifest = load_frozen_scene()
    saved = load(CUBE_OUT/"layout_screening.json")["selected"]
    selected = {key:np.asarray(saved[key]) for key in ("center_B_m","tool_rotation_B","left_joints_rad")}
    linear,spin = SPATIAL_TARGET_LINEAR_W,SPATIAL_TARGET_OMEGA_BODY
    assert np.all(linear != 0.) and np.all(spin != 0.)
    np.testing.assert_allclose(np.linalg.norm(spin),.08,rtol=0.,atol=1e-14)
    plant = Plant(xml,manifest["left_start_joints_rad"],spin,linear_velocity_W=linear)
    m,d = plant.model,plant.data
    mass = float(m.body_mass[plant.target])
    inertia = m.body_inertia[plant.target]
    np.testing.assert_equal(mass,20.)
    np.testing.assert_allclose(inertia,[.30,.30,.30],rtol=0.,atol=1e-14)
    np.testing.assert_allclose(mass_matrix(m,d)[np.ix_(plant.tv[:3],plant.tv[:3])],mass*np.eye(3),atol=1e-12)
    np.testing.assert_equal(m.jnt_type[m.body_jntadr[plant.target]],int(mujoco.mjtJoint.mjJNT_FREE))
    np.testing.assert_array_equal(d.qvel[plant.bv],np.zeros(6))
    assert not np.any(d.eq_active) and not d.ncon
    truth = Truth(plant)
    kinetic = truth.observe(d,split_momentum=True)
    np.testing.assert_allclose(kinetic["twist_T_W"],np.r_[linear,spin],atol=1e-13)
    np.testing.assert_allclose(kinetic["P_W"],mass*linear,atol=1e-13)
    screen = dynamic_screen(selected,target_velocity_W=linear,target_omega_body=spin)
    timeout = float(load(PURE_SOURCE)["capture_deadline_s"])
    workspace = load(CUBE_OUT/"workspace.json")
    extents = np.max(np.abs(workspace["translation_grid_offset_m"]),axis=0)
    assert np.all(timeout*abs(linear)<extents)
    return dict(model_id=plant.model_id,geometry_workspace_sha256=sha(CUBE_OUT/"workspace.json"),
        target_mass_kg=mass,target_principal_inertia_kg_m2=inertia,target_initial_coordinate_frame="Target aligned with W and B at t=0",
        target_linear_velocity_W_m_s=linear,target_omega_body_rad_s=spin,initial_target_twist_W=kinetic["twist_T_W"],
        initial_base_twist_W=kinetic["twist_B_W"],target_initial_COM_B_m=d.xipos[plant.target],
        initial_P_W_kg_m_s=kinetic["P_W"],initial_H_C_W_kg_m2_s=kinetic["H_C_W"],
        initial_kinetic_energy_J=kinetic["K_total_J"],initial_port_gaps_m=truth.gaps(d,interfaces(plant,d)),
        capture_deadline_s=timeout,unforced_translation_bound_until_deadline_m=timeout*abs(linear),
        initial_target_linear_speed_m_s=float(np.linalg.norm(linear)),initial_target_spin_rate_rad_s=float(np.linalg.norm(spin)),
        screen=screen,stage_description="Thirteen kinematic and instantaneous force checks with full rigid-body transport")


def main(name,verify):
    if verify:
        report = initial_check()
        previous = load(PATH)
        assert report["model_id"]==previous["model_id"] and report["screen"]["gates"]==previous["screen"]["gates"]
        for key in ("initial_target_twist_W","initial_P_W_kg_m_s","initial_H_C_W_kg_m2_s","initial_port_gaps_m"):
            np.testing.assert_allclose(report[key],previous[key],atol=1e-12)
    else:
        with operation(name,"diagnostic"):
            report = initial_check()
            write(PATH,report)
            if not report["screen"]["eligible"]:
                raise RuntimeError("The translating three-axis target failed physical approach screening")
    assert report["screen"]["eligible"]
    print("Translating target with compiled 20 kg mass and nonzero XYZ velocity and spin:",report["screen"]["gates"],flush=True)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--operation")
    mode.add_argument("--verify",action="store_true")
    args = p.parse_args()
    main(args.operation,args.verify)
