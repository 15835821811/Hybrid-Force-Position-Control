"""Reintegrate a dual trajectory from its registered state and applied inputs."""

import argparse

import mujoco
import numpy as np

from v6_mujoco.dual_chain.book import OUT, load, operation, sha, write
from v6_mujoco.dual_chain.model import DualPlant
from v6_mujoco.full_chain.journal import read


def replay(name,tag=None):
    path=OUT/"runs"/name
    config=load(path/"config.json")
    trace=read(path/"raw")
    source=path/"model.xml"
    assert sha(source)==config["model_id"]
    suffix="" if tag is None else f"_{tag}"
    with operation("replay_"+name+suffix,"replay"):
        p=DualPlant(source.read_text(encoding="utf-8"),config["target_omega_body_rad_s"])
        m,d=p.model,p.data
        errors=np.zeros(3)
        events=[]
        for i,t in enumerate(trace["time_s"]):
            # The source evaluates the preceding input at each tick before
            # activating a weld or selecting the next constant command.
            mujoco.mj_forward(m,d)
            for port,e in enumerate(p.welds):
                if trace["eq_active"][i,e] and not d.eq_active[e]:
                    p.latch(port)
                    events.append(dict(time_s=float(d.time),port=port))
            np.testing.assert_array_equal(d.eq_active,trace["eq_active"][i])
            masks=np.stack((m.geom_contype[p.pads],m.geom_conaffinity[p.pads]))
            np.testing.assert_array_equal(masks,trace["pad_masks"][i])
            at=np.array([np.max(abs(d.qpos-trace["qpos"][i])),np.max(abs(d.qvel-trace["qvel"][i])),abs(d.time-t)])
            errors=np.maximum(errors,at)
            if np.any(at>np.array([1e-10,1e-9,1e-10])):
                raise ValueError(f"Replay mismatch at tick {i}: {at}")
            if trace["command_executed"][i]:
                command=trace["ctrl_nm"][i]
                d.ctrl[:]=command
                mujoco.mj_forward(m,d)
                p.step(command)
        assert not trace["command_executed"][-1]
        write(path/f"replay_actuator{suffix}.json",dict(status="PASS",last_time_s=float(d.time),activated_ports=events,
              fixed_input_steps=int(trace["command_executed"].sum()),qpos_qvel_time_max_error=errors,
              raw_index_sha256=sha(path/"raw/index.json"),model_id=p.model_id,
              forward_schedule="prior input before the tick; new input before integration"))
    print(name,"actuator replay PASS",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name")
    p.add_argument("--receipt-tag")
    args=p.parse_args()
    if args.receipt_tag and not args.receipt_tag.replace("_","").isalnum():
        p.error("receipt tag must contain only letters, digits and underscores")
    replay(args.name,args.receipt_tag)
