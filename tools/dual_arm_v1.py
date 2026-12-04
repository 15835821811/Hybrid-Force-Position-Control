"""Register and execute a free-floating two-arm experiment."""

import argparse

import mujoco
import numpy as np

from v6_mujoco.dual_chain.book import OUT, load, operation, write
from v6_mujoco.dual_chain.dynamics import (closed_response, generalized_velocity, interfaces,
                                          mass_matrix, port_loads)
from v6_mujoco.dual_chain.engine import Truth, run
from v6_mujoco.dual_chain.model import DualPlant, symmetric_xml


GAP = .020
OMEGA = [0.,.08,0.]


def check():
    with operation("001_shared_base_and_closure","diagnostic"):
        real = DualPlant(symmetric_xml(GAP),OMEGA)
        m,d = real.model,real.data
        case = Truth(real)
        ports = interfaces(real,d)
        G,_ = generalized_velocity(real,mass_matrix(m,d),ports,d)
        safety = case.safety(d,port_loads(real,d,ports),real.clearance(d),case.gaps(d,ports),case.observe(d),case.observe(d))
        assert G.shape==(12,14) and np.linalg.matrix_rank(G)==12 and not safety
        initial_gaps = np.array([np.linalg.norm(x.p_error) for x in ports])
        # Solve a local initialization fixture at exact pairing, without integrating it.
        target_joint = int(m.body_jntadr[real.target])
        tq = int(m.jnt_qposadr[target_joint])
        d.qpos[tq:tq+3] -= ports[0].p_error
        d.qvel[:] = 0.
        real.latch(0)
        real.latch(1)
        mujoco.mj_forward(m,d)
        q0 = d.qacc.copy()
        A,_,J,_ = closed_response(real,d,mass_matrix(m,d))
        torque = np.linspace(-.005,.005,14)
        d.ctrl[:] = torque
        mujoco.mj_forward(m,d)
        error = float(np.max(abs(q0+A@torque-d.qacc)))
        load = port_loads(real,d,interfaces(real,d))
        assert error<1e-7 and np.linalg.matrix_rank(J)==12 and np.linalg.matrix_rank(load["grasp"])==6
        assert max(load["rho"])<.1
        write(OUT/"model_check.json",dict(status="PASS",model_id=real.model_id,dt=m.opt.timestep,
             actuators=m.nu,observables_shape=list(G.shape),generalized_rank=int(np.linalg.matrix_rank(G)),
             free_base_dofs=real.bv,free_target_dofs=real.tv,weld_constraint_rank=int(np.linalg.matrix_rank(J)),
             wrench_grasp_rank=int(np.linalg.matrix_rank(load["grasp"])),both_closed_acceleration_response_error=error,
             bus_inertia_kg_m2=m.body_inertia[real.base],target_inertia_kg_m2=m.body_inertia[real.target],
             nominal_initial_interface_gaps_m=initial_gaps,experimental_integration_steps=0,
             scope="Local unintegrated fixture; continuous evidence is filed under runs."))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=("check","run"))
    p.add_argument("--name")
    p.add_argument("--no-shape",action="store_true")
    args=p.parse_args()
    if args.action=="check":
        check()
        return
    assert args.name and args.name.replace("_","").isalnum()
    assert load(OUT/"model_check.json")["status"]=="PASS"
    result=run(args.name,dict(gap_m=GAP,target_omega_body_rad_s=OMEGA,capture_deadline_s=4.,
                            post_s=20.,shape_enabled=not args.no_shape))
    print(result["status"],result["qualified"],result["end_time_s"],flush=True)


if __name__=="__main__":
    main()
