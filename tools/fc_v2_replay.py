"""Independent plant-input and public-packet replay of a completed V2 trial."""

import argparse

import numpy as np

from tools.g1_candidate_common import plant
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.feasible_capture.controller_adapter import NoVerifiedControl
from v6_mujoco.full_chain.book import OUT, load, operation, sha, write
from v6_mujoco.full_chain.controller import FullChainController
from v6_mujoco.full_chain.engine import decode_packet
from v6_mujoco.full_chain.journal import read


def replay(name,kind,receipt_tag=None):
    folder=OUT/"runs"/name
    config=load(folder/"config.json")
    outcome=load(folder/"qualification.json")
    trace=read(folder/"raw")
    dt=config["dt"]
    times=trace["time_s"]
    applied=trace["command_executed"]
    assert len(times)>1 and not applied[-1] and np.all(applied[:-1])
    worst=np.zeros(3)
    suffix = "" if receipt_tag is None else f"_{receipt_tag}"
    with operation(f"replay_{name}_{kind}{suffix}","replay") as counter:
        if kind=="actuator":
            real=plant(config)
            m,d=real.model,real.data
            counter["model"]=m
            eq_events=[]
            for i,t in enumerate(times):
                if trace["eq_active"][i,0] and not d.eq_active[0]:
                    q,v=d.qpos.copy(),d.qvel.copy()
                    real.latch()
                    np.testing.assert_array_equal(d.qpos,q)
                    np.testing.assert_array_equal(d.qvel,v)
                    eq_events.append(t)
                np.testing.assert_array_equal(d.eq_active,trace["eq_active"][i])
                actual=np.stack((m.geom_contype[pads(m)],m.geom_conaffinity[pads(m)]))
                np.testing.assert_array_equal(actual,trace["pad_masks"][i])
                errors=np.array([np.max(abs(d.qpos-trace["qpos"][i])),np.max(abs(d.qvel-trace["qvel"][i])),abs(d.time-t)])
                worst=np.maximum(worst,errors)
                assert np.all(errors<[1e-10,1e-9,1e-10]),(i,t,errors)
                if applied[i]:
                    real.step(trace["ctrl_nm"][i])
            real.assert_frozen()
            expected=[] if outcome["latch_time_s"] is None else [outcome["latch_time_s"]]
            np.testing.assert_allclose(eq_events,expected,atol=1e-10,rtol=0)
            report=dict(qpos_qvel_time_error=worst,actual_input_steps=int(applied.sum()),
                        state_initializations=1,applied_eq_times_s=eq_events,alters_state_in_flight=False)
        else:
            c=FullChainController(config["prior"],config["mission"])
            stride=round(config["mission"]["task_s"]/dt)
            last_decision=None
            for i,t in enumerate(times):
                packet=decode_packet(trace,i)
                issued=True
                request=False
                last_decision=None
                try:
                    tau,request=c.update(packet,i%stride==0)
                except NoVerifiedControl as e:
                    issued=False
                    last_decision=str(e)
                assert (issued,request,int(c.stage))==(trace["has_proposal"][i],trace["latch_request"][i],trace["stage"][i])
                dq=float(np.max(abs(c.qref-trace["reference_joint_rad"][i])))
                cmd=float(np.max(abs(tau-trace["proposed_tau_nm"][i]))) if issued else 0.
                dv=float(np.max(abs(c.vel-trace["reference_joint_speed_rad_s"][i])))
                errors=np.array([cmd,dq,dv])
                worst=np.maximum(worst,errors)
                assert np.max(errors)<1e-10,(i,t,errors)
            elapsed=None if outcome["latch_time_s"] is None else times[-1]-outcome["latch_time_s"]
            terminal=outcome["status"]
            if terminal=="COMPLETED":
                assert last_decision is None and abs(elapsed-config["mission"]["post_duration_s"])<1e-8
            elif terminal in {"HQP_FAILED","BRAKE_PREDICTION_REJECTED","NO_VERIFIED_CONTROL","ESTIMATE_UNRELIABLE",
                              "ACCELERATION_PREDICTION_REJECTED"}:
                assert terminal==last_decision
            report=dict(command_qref_dqref_max_error=worst,packets=len(times),controller_only=True,
                        independent_elapsed_after_latch_s=elapsed,terminal_status=terminal,terminal_input_applied=False,
                        controller_terminal_decision=last_decision)
        write(folder/f"replay_{kind}{suffix}.json",dict(status="PASS",kind=kind,raw_index_sha256=sha(folder/"raw/index.json"),**report))
    print(f"{name} {kind} PASS",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name")
    p.add_argument("kind",choices=("actuator","decision"))
    p.add_argument("--receipt-tag",help="Append a separate receipt when repeating an archived replay")
    args=p.parse_args()
    if args.receipt_tag is not None and not args.receipt_tag.replace("_", "").isalnum():
        p.error("receipt tag must contain only letters, digits and underscores")
    replay(args.name,args.kind,args.receipt_tag)
