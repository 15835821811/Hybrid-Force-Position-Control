"""Cross-check the R01 pilot's late proximity rejection without plant integration."""

import copy

import mujoco
import numpy as np

from tools.g1_candidate_common import plant
from v6_mujoco.collision import signed_distance
from v6_mujoco.geometry_capture.design import extra_pairs
from v6_mujoco.full_chain.book import OUT, load, operation, sha, write
from v6_mujoco.full_chain.safety import PAIR_NAME, cylinder_front_interval


NAME="R01_V2_01_face_support"


def main():
    src=OUT/"engine/runs"/NAME
    cfg=load(src/"config.json")
    metrics=load(src/"metrics.json")
    assert metrics["status"]=="UNINTENDED_CONTACT_OR_COLLISION" and metrics["reason"]==PAIR_NAME
    with operation("002_r01_post_latch_geometry","diagnostic"):
        p=plant(cfg)
        m,d=p.model,p.data
        pairs=extra_pairs(m)
        idx,pair=next((i,v) for i,v in enumerate(pairs) if v.name==PAIR_NAME)
        trace=src/"trace.npz"
        out=[]
        with np.load(trace,allow_pickle=False) as z:
            times,states=z["time_s"],z["integration_state"]
            distances=z["extra_pair_distances_m"][:,idx]
            for i in (*range(len(times)-5,len(times)) ,):
                mujoco.mj_setState(m,d,states[i],mujoco.mjtState.mjSTATE_INTEGRATION)
                mujoco.mj_kinematics(m,d)
                native=signed_distance(m,d,pair)
                np.testing.assert_allclose(native,distances[i],atol=1e-12,rtol=0)
                gap,margin=cylinder_front_interval(m,d,pair)
                out.append(dict(time_s=times[i],native_m=native,support_gap_m=gap,lateral_margin_m=margin,
                                bound_site_pose_gap_m=z["bound_site_capture_values_si"][i,0],contact_count=z["intentional_contact_count"][i]))
            assert out[-1]["native_m"]<-.002<out[-1]["support_gap_m"]
            adr=m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,"base_free_joint")]
            sid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,"target_grasp_site")
            axes=d.site_xmat[sid].reshape(3,3)
            penetrated=copy.copy(d)
            penetrated.qpos[adr:adr+3]+=.003*axes[:,2]
            mujoco.mj_kinematics(m,penetrated)
            penetration_gap=cylinder_front_interval(m,penetrated,pair)[0]
            assert penetration_gap<-.002
            edge=copy.copy(d)
            edge.qpos[adr:adr+3]+=.30*axes[:,0]
            mujoco.mj_kinematics(m,edge)
            assert cylinder_front_interval(m,edge,pair) is None
        write(OUT/"r01_pilot_geometry_stop.json",dict(status="PASS",samples=out,firststop=metrics["end_time_s"],
            activated_at_s=metrics["latch_time_s"],history_status=metrics["status"],history_reason=metrics["reason"],
            actual_pilot_load_fraction=metrics["max_load_fraction"],physical_gap_limit_m=-.002,
            test_true_penetration_m=penetration_gap,edge_refalls_to_original=True,source_sha256=sha(trace)))
    print(out[-1],flush=True)


if __name__=="__main__":
    main()
