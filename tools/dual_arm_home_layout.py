"""Generate and verify the dual-arm layout based on the archived single-arm home."""

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from tools.symmetric_dual_layout import mirror_evidence, verify_live_mirrored_dynamics
from tools.symmetric_dual_views import VIEWS, annotation, color_physical_geometry
from v6_mujoco.dual_chain.model import id_of
from v6_mujoco.model import HOME_JOINT_POSITION
from v6_mujoco.symmetric_dual.book import CUBE_OUT, ROOT, git, load, sha, write
from v6_mujoco.symmetric_dual.engine import load_frozen_scene
from v6_mujoco.symmetric_dual.home_layout import (FORWARD_CASES_M, HOME_CENTER_B_M, HOME_KEYFRAME, HOME_OUT, HOME_SCENE,
    describe_scene, load_home_plant, local_workspace, open_at_home, sample_approach)
from v6_mujoco.symmetric_dual.model import JOINT_SIGNS, SCENE


SINGLE_COMMIT = "63437563e894ec437ce4ce0f34032bbb2119c959"
DUAL_COMMIT = "1d1765bdbdeb9b4c638fbf868565c3f8cb69decb"
PREVIOUS_HOME_COMMIT = "de35b5b25057638312cdaa2ef6bfdf4fe25a7f9c"
RAW = ROOT / "output/full_chain_v2/runs/R01_V2_02_continuous_sync/raw"


def original_sample():
    index = RAW/"index.json"
    blob = index.relative_to(ROOT).as_posix()
    assert git(ROOT,"hash-object",blob)==git(ROOT,"rev-parse",f"{SINGLE_COMMIT}:{blob}")
    first = load(index)["blocks"][0]
    assert first["first"]==0
    digest = first["sha256"]
    source = RAW/first["file"]
    actual = source
    if sha(actual)!=digest:
        git_data = Path(git(ROOT,"rev-parse","--path-format=absolute","--git-common-dir"))
        actual = git_data/"lfs/objects"/digest[:2]/digest[2:4]/digest
    assert sha(actual)==digest
    with np.load(actual, allow_pickle=False) as saved:
        assert saved["time_s"][0]==0.
        q = saved["joint_q_rad"][0].copy()
    np.testing.assert_array_equal(q,HOME_JOINT_POSITION)
    return dict(commit=SINGLE_COMMIT,raw_block=source.relative_to(ROOT).as_posix(),sha256=digest,
                sample=0,time_s=0.,joints_rad=q)


def frozen_input():
    baseline,manifest = load_frozen_scene()
    initial = load(CUBE_OUT/"spatial_initial_state.json")
    assert initial["model_id"]==manifest["model_id"]==sha(SCENE)
    return (baseline,manifest,np.asarray(initial["target_linear_velocity_W_m_s"]),
            np.asarray(initial["target_omega_body_rad_s"]))


def compare_physical_descriptions(baseline, xml):
    previous, current = ET.fromstring(baseline), ET.fromstring(xml)
    current.set("model", previous.get("model"))
    query = "./worldbody/body[@name='tumbling_target']"
    current.find(query).set("pos", previous.find(query).get("pos"))
    current.remove(current.find("keyframe"))
    ET.indent(current, space="  ")
    ET.indent(previous, space="  ")
    assert ET.tostring(current)==ET.tostring(previous)


def measure():
    historical = original_sample()
    baseline, old, linear, omega = frozen_input()
    relative_manifest = (HOME_OUT/"layout.json").relative_to(ROOT).as_posix()
    previous_home = json.loads(git(ROOT,"show",f"{PREVIOUS_HOME_COMMIT}:{relative_manifest}"))
    previous_center = np.asarray(previous_home["initial"]["target_com_B_m"])
    candidates = []
    for x in FORWARD_CASES_M:
        center = np.array([x,0.,0.])
        candidate = open_at_home(describe_scene(baseline,center,linear,omega),linear,omega)
        result,_ = sample_approach(candidate,linear,omega,interval=.04)
        candidates.append(dict(center_B_m=center,**result))
    xml = describe_scene(baseline,HOME_CENTER_B_M,linear,omega)
    compare_physical_descriptions(baseline,xml)
    plant = open_at_home(xml,linear,omega)
    m,d = plant.model,plant.data
    assert d.time==0. and d.ncon==0
    actual_center = d.xipos[plant.target].copy()
    np.testing.assert_array_equal(actual_center,HOME_CENTER_B_M)
    mirror = mirror_evidence(plant)
    verify_live_mirrored_dynamics(plant)
    cube_pair = next(k for k, pair in enumerate(plant.collision_pairs) if pair.name=="bus__target")
    initial = dict(left_joints_deg=np.rad2deg(d.qpos[plant.qj[:7]]),right_joints_deg=np.rad2deg(d.qpos[plant.qj[7:]]),
        left_joints_rad=d.qpos[plant.qj[:7]].copy(),right_joints_rad=d.qpos[plant.qj[7:]].copy(),
        base_com_B_m=d.xipos[plant.base].copy(),target_com_B_m=actual_center,
        cube_to_cube_gap_m=float(plant.clearance(d)[cube_pair]),target_mass_kg=float(m.body_mass[plant.target]),
        target_inertia_kg_m2=m.body_inertia[plant.target],joint_mirror_signs=JOINT_SIGNS,
        target_linear_velocity_W_m_s=linear,target_omega_body_rad_s=omega,
        base_mount_positions_B_m=mirror["key_points"]["mount"]["points_B_m"],key_points=mirror["key_points"],
        mirror_fk_error_max_m=mirror["maximum_forward_kinematics_mirror_error_m"],
        native_contacts=int(d.ncon),fixture_port_centers_T_m=m.site_pos[plant.goal])
    nominal,path = sample_approach(plant,linear,omega,interval=.02)
    assert nominal["pass_all_gates"]
    workspace = local_workspace(plant,path,linear,omega)
    assert workspace["cases"]==189
    model_id = hashlib.sha256(xml.encode("utf-8")).hexdigest()
    report = dict(model_id=model_id,scene=HOME_SCENE.relative_to(ROOT).as_posix(),keyframe=HOME_KEYFRAME,
        parent_commit=DUAL_COMMIT,parent_model_id=old["model_id"],original_single_arm=historical,
        previous_home_commit=PREVIOUS_HOME_COMMIT,previous_home_model_id=previous_home["model_id"],
        previous_target_com_B_m=previous_center,forward_shift_m=float(actual_center[0]-previous_center[0]),
        initial=initial,forward_search=candidates,nominal_approach=nominal,workspace_at_approach_end=workspace,
        integration_steps=0,scope="Sampled geometric path and local free-base velocity and inverse-dynamics checks")
    return xml,report,path


def initial_views(xml, report, folder):
    root = ET.fromstring(xml)
    world = root.find("worldbody")
    for key,(_,position,axes,height,*_) in VIEWS.items():
        ET.SubElement(world,"camera",name="new_home_"+key,pos=position,xyaxes=axes,orthographic="true",fovy=height)
    initial = report["initial"]
    plant = open_at_home(ET.tostring(root,encoding="unicode"),initial["target_linear_velocity_W_m_s"],
                         initial["target_omega_body_rad_s"])
    plant.model.vis.global_.offwidth=900
    plant.model.vis.global_.offheight=560
    color_physical_geometry(plant.model)
    folder.mkdir(parents=True,exist_ok=True)
    renderer = mujoco.Renderer(plant.model,560,900)
    try:
        for key,view in VIEWS.items():
            renderer.update_scene(plant.data,camera="new_home_"+key)
            annotation(renderer.render(),view).save(folder/f"initial_{key}.png")
    finally:
        renderer.close()


def save_layout(xml, report, samples):
    manifest = HOME_OUT/"layout.json"
    if HOME_SCENE.exists() or manifest.exists():
        assert sha(HOME_SCENE)==load(manifest)["model_id"]
    HOME_OUT.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(prefix=".home-layout-",dir=HOME_OUT.parent) as temporary:
        stage = Path(temporary)
        scene = stage/HOME_SCENE.name
        scene.write_bytes(xml.encode("utf-8"))
        write(stage/"layout.json",report)
        write(stage/"approach_samples.json",samples)
        renderings = stage/"figures"
        initial_views(xml,report,renderings)
        delivered = HOME_OUT/"figures"
        delivered.mkdir(exist_ok=True)
        scene.replace(HOME_SCENE)
        for view in renderings.glob("initial_*.png"):
            view.replace(delivered/view.name)
        (stage/"approach_samples.json").replace(HOME_OUT/"approach_samples.json")
        (stage/"layout.json").replace(manifest)


def verify_xml_on_disk(report):
    plant = load_home_plant()
    m = mujoco.MjModel.from_xml_path(HOME_SCENE.relative_to(ROOT).as_posix())
    d = mujoco.MjData(m)
    key = id_of(m,"KEY",HOME_KEYFRAME)
    mujoco.mj_resetDataKeyframe(m,d,key)
    mujoco.mj_forward(m,d)
    for side in ("left","right"):
        joints = [id_of(m,"JOINT",f"{side}_joint{i}") for i in range(1,8)]
        np.testing.assert_array_equal(d.qpos[m.jnt_qposadr[joints]],report["initial"][side+"_joints_rad"])
    target = id_of(m,"BODY","tumbling_target")
    np.testing.assert_array_equal(d.xipos[target],report["initial"]["target_com_B_m"])
    np.testing.assert_array_equal(d.qpos,plant.data.qpos)
    np.testing.assert_array_equal(d.qvel,plant.data.qvel)
    assert m.nu==14 and not d.ncon and not np.any(d.eq_active)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--freeze",action="store_true")
    mode.add_argument("--verify",action="store_true")
    args = parser.parse_args()
    xml,report,path = measure()
    if args.freeze:
        save_layout(xml,report,path)
    else:
        assert HOME_SCENE.read_bytes()==xml.encode("utf-8")
        previous = load(HOME_OUT/"layout.json")
        assert report["model_id"]==previous["model_id"]
        assert len(report["forward_search"])==len(previous["forward_search"])
        for measured,saved in zip(report["forward_search"],previous["forward_search"]):
            np.testing.assert_array_equal(measured["center_B_m"],saved["center_B_m"])
            assert measured["gates"]==saved["gates"]
        np.testing.assert_allclose(report["nominal_approach"]["minimum_nonplanned_clearance_margin_m"],
                                   previous["nominal_approach"]["minimum_nonplanned_clearance_margin_m"],atol=1e-9)
        grid = report["workspace_at_approach_end"]
        old_grid = previous["workspace_at_approach_end"]
        assert grid["passed"]==old_grid["passed"] and grid["cases"]==old_grid["cases"]
        assert [row["pass_case"] for row in grid["rows"]]==[row["pass_case"] for row in old_grid["rows"]]
        for field in ("minimum_cube_distance_m","minimum_joint_travel_rad"):
            np.testing.assert_allclose(grid[field],old_grid[field],rtol=1e-7,atol=1e-10)
        for k, data in load(HOME_OUT/"approach_samples.json").items():
            np.testing.assert_allclose(path[k],data,rtol=1e-7,atol=1e-10)
    verify_xml_on_disk(report)
    print("Verified single-arm home and mirrored right arm;")
    grid = report["workspace_at_approach_end"]
    print("Target B",report["initial"]["target_com_B_m"],"workspace",f"{grid['passed']}/{grid['cases']} cases")


if __name__=="__main__":
    main()
