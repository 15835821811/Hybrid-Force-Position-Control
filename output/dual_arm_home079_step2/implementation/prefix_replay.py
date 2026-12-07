"""Independent replays of failed ablation prefixes, with the original stop retained."""
from unittest.mock import patch

from common import OUT, check_wall, load, mujoco, np, save_new, sha
from cases import controller_config
from controller import Step2Policy, truth_plant
from execute import budget, guarded_steps, load_trial, no_integration
from tools.symmetric_dual_replay import independently_sum_momentum
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix, port_loads
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.mission_audit.physics import constraint_jacobian
from v6_mujoco.symmetric_dual.book import operation
from v6_mujoco.symmetric_dual.sensing import Packet

def verify_failure(cfg,name):
    reg,registered_name,limit=budget(cfg,replay=True)
    assert registered_name==name
    folder,actual_config,q,z=load_trial(name)
    assert cfg==actual_config and load(folder/"case_result.json")["status"]=="FAIL"
    xml=(folder/"model.xml").read_bytes().decode("utf-8")
    p=truth_plant(xml,cfg)
    d,m=p.data,p.model
    bodies=Truth(p).bodies
    initial=independently_sum_momentum(m,d,bodies)[:2]
    err=np.zeros(5)
    momentum=np.zeros(2)
    residual=np.zeros(3)
    latches=[]
    op="replay_"+name
    path=folder/"replay"
    with guarded_steps(reg,limit),operation(op,"replay",output=OUT,registration=reg):
        for i,t in enumerate(z["time_s"]):
            mujoco.mj_forward(m,d)
            qacc_left=d.qacc[p.vj].copy()
            activation=int(z["latch_applied"][i])
            if activation>=0:
                p.latch(activation)
                latches.append(dict(port=activation,time_s=float(d.time)))
            if z["second_forward"][i]:
                d.ctrl[:]=z["ctrl_nm"][i]
                mujoco.mj_forward(m,d)
            residual0 = [np.max(abs(d.qpos-z["qpos"][i])),np.max(abs(d.qvel-z["qvel"][i])),abs(d.time-t),
                         np.max(abs(qacc_left-z["qacc_left_rad_s2"][i])),
                         np.max(abs(d.qacc[p.vj]-z["joint_ddq_rad_s2"][i]))]
            err=np.maximum(err,residual0)
            assert np.array_equal(d.eq_active,z["eq_active"][i])
            J=constraint_jacobian(m,d)
            w=port_loads(p,d,interfaces(p,d))
            P,H=independently_sum_momentum(m,d,bodies)[:2]
            momentum=np.maximum(momentum,[np.linalg.norm(value-start) for value,start in zip((P,H),initial)])
            dyn=mass_matrix(m,d)@d.qacc+d.qfrc_bias-d.qfrc_passive-d.qfrc_actuator-J.T@d.efc_force
            eq=d.efc_type==mujoco.mjtConstraint.mjCNSTR_EQUALITY
            equality=J[eq]@d.qacc+d.efc_R[eq]*d.efc_force[eq]-d.efc_aref[eq]
            residual=np.maximum(residual,[np.max(abs(dyn)),float(np.max(abs(equality))) if len(equality) else 0.,
                                          np.max(abs(w["wrench_local"]-z["load_local"][i]))])
            if z["command_executed"][i]:
                p.step(z["ctrl_nm"][i])
        assert np.all(err==0.) and residual[0]<1e-7 and residual[1]<1e-7 and residual[2]==0.
        assert latches==[dict(port=e["port"],time_s=e["time_s"]) for e in q["latches"]]
        actuator=dict(status="PASS_PREFIX",maximum_state_and_acceleration_error=err,
                      integration_steps=int(z["command_executed"].sum()),latches=latches)
        dynamics=dict(status="PASS_PREFIX", samples=len(z["time_s"]),maximum_generalized_residual=float(residual[0]),
                      maximum_regularized_weld_residual=float(residual[1]),maximum_wrench_difference=float(residual[2]),
                      momentum_max_drift_P_H=momentum)
        policy=Step2Policy(xml,z["joint_q_rad"][0,:7],controller_config(cfg))
        command_error=estimate_error=0.
        num=0
        with patch.object(mujoco,"mj_step",no_integration):
            for i in np.flatnonzero(z["control_decided"]):
                if num%500==0:
                    check_wall(reg)
                packet=Packet.from_record(z,i,True)
                decision=policy.decide(packet)
                assert (decision.request,decision.approved,int(decision.phase))==(
                    z["latch_requested"][i],z["latch_approved"][i],z["policy_phase"][i])
                if decision.command is not None:
                    command_error=max(command_error,float(np.max(abs(decision.command-z["proposed_ctrl_nm"][i]))))
                else:
                    assert np.isnan(z["proposed_ctrl_nm"][i]).all() and decision.reason==q["status"]
                for key,value in policy.prediction.estimate_record().items():
                    if key=="estimate_valid":
                        assert value==z[key][i]
                    else:
                        v=np.asarray(value)
                        observed=z[key][i]
                        assert np.array_equal(np.isnan(v),np.isnan(observed))
                        estimate_error=max(estimate_error,float(np.max(abs(np.nan_to_num(v)-np.nan_to_num(observed)))))
                num+=1
        assert command_error==estimate_error==0.
        control=dict(status="PASS_PREFIX",decisions=num,maximum_command_difference_nm=command_error,
                     maximum_estimate_element_difference=estimate_error)
        refs=dict(trial=name,raw_index_sha256=q["raw_index_sha256"], model_id=p.model_id)
        for file,data in (("replay_actuator",actuator),("closed_dynamics",dynamics),("replay_control_time",control)):
            save_new(path/(file+".json"),dict(**refs,**data))
        save_new(path/"replay_qualification.json",dict(status="PASS_PREFIX",**refs,
                 receipt_sha256={f.stem:sha(f) for f in sorted(path.glob("*.json"))}))
    print(name,"failed prefix replay PASS",flush=True)
