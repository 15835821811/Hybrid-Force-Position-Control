"""Fixed-input reintegration, packet/time redecision and independent physical audit."""

import argparse

import mujoco
import numpy as np

from tools.dual_arm_dynamics_audit import differential_port
from v6_mujoco.dual_chain.dynamics import interfaces, mass_matrix, port_loads
from v6_mujoco.dual_chain.engine import Truth
from v6_mujoco.full_chain.journal import read
from v6_mujoco.mission_audit.physics import constraint_jacobian
from v6_mujoco.symmetric_dual.book import CUBE_OUT, OUT, load, operation, sha, write
from v6_mujoco.symmetric_dual.contract import CAPTURE_LIMITS, CONFIRMATION, H_DRIFT, P_DRIFT
from v6_mujoco.symmetric_dual.engine import safety
from v6_mujoco.symmetric_dual.model import Plant
from v6_mujoco.symmetric_dual.policy import Policy
from v6_mujoco.symmetric_dual.sensing import Packet


def independently_sum_momentum(m,d,body_ids):
    mass = m.body_mass[body_ids]
    center = np.average(d.xipos[body_ids],axis=0,weights=mass)
    linear_velocity,angular_velocity = [],[]
    jv,jw = np.zeros((3,m.nv)),np.zeros((3,m.nv))
    for body in body_ids:
        mujoco.mj_jacBodyCom(m,d,jv,jw,int(body))
        linear_velocity.append(jv@d.qvel)
        angular_velocity.append(jw@d.qvel)
    p = np.asarray(linear_velocity)*mass[:,None]
    P = p.sum(axis=0)
    orbital = np.cross(d.xipos[body_ids]-center,p-mass[:,None]*P/mass.sum())
    R = d.ximat[body_ids].reshape(-1,3,3)
    w_principal = np.einsum("nji,nj->ni",R,angular_velocity)
    spin = np.einsum("nij,nj->ni",R,m.body_inertia[body_ids]*w_principal)
    return P,(spin+orbital).sum(axis=0),spin,orbital


def reciprocal_wrench(plant,d,force):
    # Project the generalized force onto a common virtual rigid-body twist.
    twist = np.zeros((plant.model.nv,6))
    for body,dofs in ((plant.base,plant.bv),(plant.target,plant.tv)):
        twist[dofs[:3],:3] = np.eye(3)
        twist[dofs[:3],3:] = np.cross(np.eye(3),d.xpos[body]).T
        twist[dofs[3:],3:] = d.xmat[body].reshape(3,3).T
    return twist.T@force


def weld_offset_couple(plant,d,weld):
    # Native site weld takes a difference of linear Jacobians at two sites.
    # For a finite compliant gap, those opposite forces have a small lever arm.
    couple = np.zeros(3)
    for index in np.flatnonzero(d.eq_active[plant.welds]):
        active_rows = np.flatnonzero(weld & (d.efc_id==plant.welds[index]))
        assert len(active_rows)==6
        tool_to_target_offset = d.site_xpos[plant.tool[index]]-d.site_xpos[plant.goal[index]]
        couple += np.cross(tool_to_target_offset,d.efc_force[active_rows[:3]])
    return couple


def fixed_input(xml,cfg,trace,*,require_dual_lock=True,terminal_verdict=None):
    plant = Plant(xml,cfg["home_left_joints_rad"],cfg["target_omega_body_rad_s"],
                  linear_velocity_W=cfg.get("target_linear_velocity_W_m_s"))
    m,d = plant.model,plant.data
    observer = Truth(plant)
    initial = observer.observe(d,split_momentum=True)
    expected = trace["command_executed"]
    assert np.all(expected[:-1]) and not expected[-1]
    errors = np.zeros(5)
    residuals = np.zeros(7)
    momentum_delta = np.zeros(2)
    closure = np.zeros((2,2))
    left_couples = np.zeros((len(expected),3))
    right_couples = np.zeros_like(left_couples)
    dynamics_samples = 0
    first_both = None
    events = []
    observed_terminal_verdict = None
    for i,t in enumerate(trace["time_s"]):
        mujoco.mj_forward(m,d)
        left_acc = d.qacc[plant.vj].copy()
        left_ports = interfaces(plant,d)
        left_load = port_loads(plant,d,left_ports)
        left_capture = np.array([p.values() for p in left_ports])
        if (not np.array_equal(left_load["contacts"],trace["precontact"][i]) or
                np.max(abs(left_capture-trace["capture_si"][i]))>1e-10):
            raise ValueError(f"Physical contact or pre-latch gate readback differs at tick {i}")
        left_couples[i] = weld_offset_couple(plant,d,d.efc_type==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY))
        q_error = float(np.max(abs(d.qpos-trace["qpos"][i])))
        v_error = float(np.max(abs(d.qvel-trace["qvel"][i])))
        port = trace["latch_applied"][i]
        if port>=0:
            q,v = d.qpos.copy(),d.qvel.copy()
            plant.latch(port)
            assert np.array_equal(d.qpos,q) and np.array_equal(d.qvel,v)
            events.append(dict(port=int(port),time_s=float(d.time)))
            ids = (trace["time_s"]>=t-CONFIRMATION-1e-9)&(trace["time_s"]<=t+1e-9)
            assert ids.sum()==round(CONFIRMATION/m.opt.timestep)+1
            assert np.all(trace["precontact"][ids,port]) and np.all(trace["capture_si"][ids,port]<=CAPTURE_LIMITS)
        if trace["second_forward"][i]:
            d.ctrl[:] = trace["ctrl_nm"][i]
            mujoco.mj_forward(m,d)
        if not np.array_equal(d.eq_active,trace["eq_active"][i]):
            raise ValueError(f"Unexpected latch mask at tick {i}")
        current = np.array([q_error,v_error,abs(d.time-t),
            np.max(abs(left_acc-trace["qacc_left_rad_s2"][i])),
            np.max(abs(d.qacc[plant.vj]-trace["joint_ddq_rad_s2"][i]))])
        if np.any(current>np.array([1e-10,1e-9,1e-10,1e-7,1e-7])):
            raise ValueError(f"Fixed-input state or acceleration mismatch at tick {i}: {current}")
        errors = np.maximum(errors,current)

        P,H,spin,orbital = independently_sum_momentum(m,d,observer.bodies)
        momentum_delta = np.maximum(momentum_delta,[np.linalg.norm(P-initial["P_W"]),np.linalg.norm(H-initial["H_C_W"])])
        momentum_readback = max(np.linalg.norm(P-trace["P_W"][i]),np.linalg.norm(H-trace["H_C_W"][i]))
        group_error = 0.
        for group in range(4):
            ix = observer.groups==group
            group_error = max(group_error,np.max(abs(spin[ix].sum(axis=0)-trace["H_group_spin_W"][i,group])),
                         np.max(abs(orbital[ix].sum(axis=0)-trace["H_group_orbital_C_W"][i,group])))

        ports = interfaces(plant,d)
        loads = port_loads(plant,d,ports)
        clearance,pads = plant.clearance(d),observer.gaps(d,ports)
        verdict = safety(observer,d,ports,loads,clearance,pads,dict(P_W=P,H_C_W=H),initial)
        if verdict:
            if i != len(expected) - 1 or verdict != terminal_verdict:
                raise ValueError(f"Unsafe fixed input at tick {i}: {verdict}")
            observed_terminal_verdict = verdict
        rows = constraint_jacobian(m,d)
        generalized = rows.T@d.efc_force
        equation = mass_matrix(m,d)@d.qacc+d.qfrc_bias-d.qfrc_passive-d.qfrc_actuator-generalized
        hard_residual = float(np.max(abs(equation)))
        wrench_difference = float(np.max(abs(loads["wrench_local"]-trace["load_local"][i])))
        weld = d.efc_type==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
        absolute_wrench = reciprocal_wrench(plant,d,generalized)
        right_couples[i] = weld_offset_couple(plant,d,weld)
        net_force = float(np.max(abs(absolute_wrench[:3])))
        unexplained_torque = float(np.max(abs(absolute_wrench[3:]-right_couples[i])))
        non_weld = float(np.max(abs(reciprocal_wrench(plant,d,rows[~weld].T@d.efc_force[~weld]))))
        equality = rows[weld]@d.qacc+d.efc_R[weld]*d.efc_force[weld]-d.efc_aref[weld]
        weld_residual = float(np.max(abs(equality))) if np.any(weld) else 0.
        residuals = np.maximum(residuals,[hard_residual,weld_residual,wrench_difference,
                                         net_force,unexplained_torque,momentum_readback,group_error])
        if non_weld>=1e-7:
            raise ValueError(f"Reciprocity fails outside the site weld at tick {i}")
        if np.all(d.eq_active[plant.welds]):
            if first_both is None:
                first_both = float(t)
            dynamics_samples += 1
            for j,p in enumerate(ports):
                acceleration = p.relative_J@d.qacc+differential_port(plant,d,plant.tool[j])-differential_port(plant,d,plant.goal[j])
                closure[j] = np.maximum(closure[j],[np.linalg.norm(acceleration[:3]),np.linalg.norm(acceleration[3:])])
        if expected[i]:
            plant.step(trace["ctrl_nm"][i])

    if require_dual_lock:
        assert len(events)==2 and dynamics_samples > 0
    if terminal_verdict is not None:
        assert observed_terminal_verdict == terminal_verdict
    limits = np.array([1e-7,1e-7,1e-5,1e-7,1e-7,1e-10,1e-10])
    np.testing.assert_array_less(residuals,limits)
    np.testing.assert_array_less(momentum_delta,[P_DRIFT,H_DRIFT])
    fixed = dict(status="PASS",integration_steps=int(expected.sum()),terminal_time_s=float(d.time),
                 maximum_error=dict(zip(("qpos","qvel","time_s","qacc_left","qacc_right"),errors)),
                 activated_ports=events,from_registered_t0=True,terminal_command_applied=False)
    if terminal_verdict is not None:
        fixed["reproduced_terminal_safety_stop"] = observed_terminal_verdict
    time = trace["time_s"]
    accumulated = np.vstack((np.zeros(3),np.cumsum(.5*(right_couples[:-1]+left_couples[1:])*np.diff(time)[:,None],axis=0)))
    observed_delta = trace["H_C_W"]-trace["H_C_W"][0]
    peak = float(np.max(np.linalg.norm(np.concatenate((left_couples,right_couples)),axis=1)))
    dynamics = dict(status="PASS",samples=len(expected),double_closed_samples=dynamics_samples,
        double_closed_start_s=first_both,maximum_generalized_force_residual=residuals[0],
        maximum_regularized_weld_residual=residuals[1],maximum_interface_wrench_difference=residuals[2],
        global_constraint_net_force_max_N=residuals[3],global_unexplained_constraint_torque_max_Nm=residuals[4],
        maximum_native_site_weld_finite_gap_couple_norm_Nm=peak,
        maximum_native_weld_gap_angular_impulse_kg_m2_s=float(np.max(np.linalg.norm(accumulated,axis=1))),
        maximum_angular_impulse_vs_actual_H_residual_kg_m2_s=float(np.max(np.linalg.norm(observed_delta-accumulated,axis=1))),
        site_weld_couple_model="Sum over active ports of (tool site minus target site) cross first three weld reactions",
        momentum_readback_error=residuals[5],group_spin_orbit_readback_error=residuals[6],momentum_max_drift_P_H=momentum_delta,
        maximum_unregularized_port_acceleration_by_linear_angular=closure)
    return fixed,dynamics


def control_time(xml,cfg,trace):
    policy = Policy(xml,cfg["home_left_joints_rad"],cfg)
    public = cfg["sensing"]=="public"
    assert public and np.isnan(trace["sensor_ideal_pose"]).all() and np.isnan(trace["sensor_ideal_velocity"]).all()
    times = trace["time_s"]
    deliveries = trace["sensor_pose_present"]
    stamped = trace["sensor_pose_stamp_s"][deliveries]
    delays = times[deliveries]-stamped
    np.testing.assert_allclose(delays,cfg["sensors"]["delay_s"],atol=1e-9)
    np.testing.assert_allclose(np.diff(stamped),cfg["sensors"]["pose_period_s"],atol=1e-9)
    command_error = 0.
    estimate_error = 0.
    decisions = 0
    requests,approvals = [],[]
    for i,t in enumerate(times):
        if not trace["control_decided"][i]:
            assert i==len(times)-1
            continue
        observation = Packet.from_record(trace,i,public)
        decision = policy.decide(observation)
        if (decision.request,decision.approved,int(decision.phase))!=(trace["latch_requested"][i],
                         trace["latch_approved"][i],trace["policy_phase"][i]):
            raise ValueError(f"Order, timing or phase mismatch at tick {i}")
        assert decision.reason is None and decision.command is not None
        command_error = max(command_error,float(np.max(abs(decision.command-trace["proposed_ctrl_nm"][i]))))
        record = policy.prediction.estimate_record()
        for key,value in record.items():
            if key=="estimate_valid":
                assert value==trace[key][i]
            else:
                estimate_error = max(estimate_error,float(np.max(abs(value-trace[key][i]))))
        assert (policy.reference is not None)==trace["fixed_reference_active"][i]
        if policy.reference is not None:
            np.testing.assert_array_equal(policy.reference,trace["fixed_reference_W"][i])
        decisions += 1
        if decision.request>=0:
            requests.append([float(t),decision.request])
        if decision.approved>=0:
            approvals.append([float(t),decision.approved])
    assert command_error<1e-10 and estimate_error<1e-12
    return dict(status="PASS",integration_steps=0,telemetry_packets=len(times),decisions=decisions,
        maximum_command_difference_nm=command_error,maximum_estimate_element_difference=estimate_error,
        measured_delivery_span_s=[float(delays.min()),float(delays.max())],latch_requests=requests,
        latch_approvals=approvals,fixed_reference_time_s=policy.reference_time,
        physical_truth_fields_supplied=False,terminal_policy_called=False)


def verify(trial,receipt):
    source = CUBE_OUT/"runs"/trial
    config,qualification = load(source/"config.json"),load(source/"qualification.json")
    assert qualification["qualified_absolute"] and qualification["absolute"]["full_60s_window_pass"]
    raw_sha = sha(source/"raw/index.json")
    assert raw_sha==qualification["raw_index_sha256"]
    scene = source/"model.xml"
    assert sha(scene)==config["model_id"]
    xml = scene.read_bytes().decode("utf-8")
    trace = read(source/"raw")
    context = dict(trial=trial,model_id=config["model_id"],raw_index_sha256=raw_sha)
    with operation(receipt,"replay"):
        folder = OUT/"operations"/receipt
        actuator,dynamics = fixed_input(xml,config,trace)
        write(folder/"replay_actuator.json",dict(**context,**actuator))
        write(folder/"closed_dynamics.json",dict(**context,**dynamics))
        print(trial,"fixed-input and independent closed dynamics PASS",flush=True)
        decisions = control_time(xml,config,trace)
        write(folder/"replay_control_time.json",dict(**context,**decisions))
        print(trial,"public packet/control/time replay PASS",flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial")
    parser.add_argument("--receipt",required=True)
    args = parser.parse_args()
    verify(args.trial,args.receipt)
