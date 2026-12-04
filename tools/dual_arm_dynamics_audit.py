"""Independently evaluate the dynamic equation and both closed port equations."""

import argparse

import mujoco
import numpy as np

from v6_mujoco.dual_chain.book import OUT, load, sha, write
from v6_mujoco.dual_chain.model import DualPlant
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix, port_loads
from v6_mujoco.full_chain.journal import read
from v6_mujoco.mission_audit.physics import constraint_jacobian


def differential_port(plant, data, site):
    m=plant.model
    jv,jw=np.empty((3,m.nv)),np.empty((3,m.nv))
    mujoco.mj_jacDot(m,data,jv,jw,data.site_xpos[site],int(m.site_bodyid[site]))
    return np.vstack((jv,jw))@data.qvel


def audit(name):
    folder=OUT/"runs"/name
    cfg=load(folder/"config.json")
    data=read(folder/"raw")
    scene=folder/"model.xml"
    assert sha(scene)==cfg["model_id"]
    real=DualPlant(scene.read_text(encoding="utf-8"),cfg["target_omega_body_rad_s"])
    m,d=real.model,real.data
    t=data["time_s"]
    both=np.flatnonzero(np.all(data["eq_active"],axis=1))
    assert len(both)
    rigid,weld,closure,wrench=np.zeros(4)
    last_closure=np.zeros((2,2))
    last_load=np.zeros(2)
    for i in both:
        d.qpos[:]=data["qpos"][i]
        d.qvel[:]=data["qvel"][i]
        d.ctrl[:]=data["ctrl_nm"][i]
        d.eq_active[:]=data["eq_active"][i]
        m.geom_contype[real.pads],m.geom_conaffinity[real.pads]=data["pad_masks"][i]
        d.time=t[i]
        mujoco.mj_forward(m,d)
        M=mass_matrix(m,d)
        equation=M@d.qacc+d.qfrc_bias-d.qfrc_passive-d.qfrc_actuator-d.qfrc_constraint
        rigid=max(rigid,float(np.max(abs(equation))))
        row=d.efc_type==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
        J=constraint_jacobian(m,d)[row]
        equality=J@d.qacc+d.efc_R[row]*d.efc_force[row]-d.efc_aref[row]
        weld=max(weld,float(np.max(abs(equality))))
        ports=interfaces(real,d)
        actual=port_loads(real,d,ports)
        measured=actual["wrench_local"]
        wrench=max(wrench,float(np.max(abs(measured-data["load_local"][i]))))
        for j,port in enumerate(ports):
            acceleration=(port.relative_J@d.qacc+differential_port(real,d,real.tool[j])-
                          differential_port(real,d,real.goal[j]))
            value=np.array([np.linalg.norm(acceleration[:3]),np.linalg.norm(acceleration[3:])])
            closure=max(closure,float(np.linalg.norm(acceleration)))
            if t[i]>=t[-1]-2.:
                last_closure[j]=np.maximum(last_closure[j],value)
                last_load[j]=max(last_load[j],float(actual["rho"][j]))
    assert rigid<1e-7 and weld<1e-7 and wrench<1e-5
    write(folder/"dynamics_audit.json",dict(status="PASS",sample_count=len(both),
        double_closed_start_s=float(t[both[0]]),last_time_s=float(t[-1]),model_id=cfg["model_id"],
        raw_index_sha256=sha(folder/"raw/index.json"),maximum_full_dynamics_force_residual=rigid,
        maximum_regularized_constraint_acceleration_residual=weld,maximum_wrench_readback_error=wrench,
        maximum_unregularized_closure_acceleration_norm=closure,
        last_2s_closure_acceleration_each_port_by_linear_angular=last_closure,last_2s_maximum_rho=last_load))
    print(name,"independent closed dynamics PASS",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name")
    audit(p.parse_args().name)
