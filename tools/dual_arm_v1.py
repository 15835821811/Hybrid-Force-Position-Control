"""Register and execute a free-floating two-arm experiment."""

import argparse

import mujoco
import numpy as np

from v6_mujoco.dual_chain.book import OUT, load, operation, write
from v6_mujoco.dual_chain.dynamics import (closed_response, generalized_velocity, interfaces,
                                          mass_matrix, port_loads)
from v6_mujoco.dual_chain.engine import Truth, run
from v6_mujoco.dual_chain.measurement import ESTIMATOR_SETTINGS, PUBLIC_SENSOR_SETTINGS
from v6_mujoco.dual_chain.model import DualPlant, symmetric_xml
from v6_mujoco.full_chain.journal import read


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
    p.add_argument("--shape-coordinate",choices=("geometric","posture"),default="geometric")
    p.add_argument("--position-only",action="store_true",help="Disable only normal force admittance")
    p.add_argument("--mode",choices=("relative","absolute","wheels"),default="relative")
    p.add_argument("--post",type=int,choices=(20,22,60))
    p.add_argument("--momentum-source",default="DUAL_V1_03_absolute")
    p.add_argument("--wheel-rate-only",action="store_true")
    p.add_argument("--sensing",choices=("ideal","public"),default="ideal")
    args=p.parse_args()
    if args.action=="check":
        check()
        return
    assert args.name and args.name.replace("_","").isalnum()
    assert load(OUT/"model_check.json")["status"]=="PASS"
    cfg=dict(gap_m=GAP,target_omega_body_rad_s=OMEGA,capture_deadline_s=4.,
             post_s=20.,shape_enabled=not args.no_shape,force_enabled=not args.position_only,
             shape_coordinate=args.shape_coordinate,mode=args.mode,sensing_mode=args.sensing)
    if args.sensing=="public":
        cfg.update(sensors=PUBLIC_SENSOR_SETTINGS,estimator=ESTIMATOR_SETTINGS)
    if args.mode!="relative":
        prior=load(OUT/"runs/DUAL_V1_01_relative/qualification.json")
        assert prior["qualified"],"dual relative detumbling must be verified first"
        cfg.update(relative_before_absolute_s=12.,post_s=22.)
    if args.mode=="wheels":
        name=args.momentum_source
        assert name.replace("_","").isalnum()
        source=OUT/"runs"/name
        assert load(source/"config.json")["mode"]=="absolute"
        assert (source/"qualification.json").is_file()
        H=float(np.linalg.norm(read(source/"raw")["H_C_W"][0]))
        max_speed=300.
        radius=.06
        inertia=1.5*H/max_speed
        cfg.update(momentum_sizing_source=name,measured_storage_requirement_kg_m2_s=H,
                   wheel_speed_limit_rad_s=max_speed,wheel_inertia_kg_m2=inertia,
                   wheel_ring_radius_m=radius,wheel_mass_kg=inertia/radius**2,
                   each_wheel_angular_capacity_kg_m2_s=inertia*max_speed,
                   wheel_hold_translation=not args.wheel_rate_only)
    if args.post is not None:
        cfg["post_s"]=float(args.post)
    result=run(args.name,cfg)
    print(result["status"],result["qualified"],result["qualified_absolute"],result["end_time_s"],flush=True)


if __name__=="__main__":
    main()
