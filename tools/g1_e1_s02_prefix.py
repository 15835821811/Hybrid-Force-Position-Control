"""Replay only committed S02 plant inputs while exercising the original codec path."""

import tempfile
from contextlib import ExitStack
from pathlib import Path

import numpy as np

from tools.g1_candidate_common import plant
from tools.g1_e1_common import OUT, S02, evidence, load, operation, write
from tools.g1_e1_serialization import archived_events, exact, exception_details, id_of
from tools.g1_online_run import policy
from v6_mujoco.adaptive_capture import evaluation
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.system_capture.adapters import PlantAdapter, SensorAdapter
from v6_mujoco.system_capture.contracts import encode
from v6_mujoco.system_capture.estimation.persistence import Journal, records
from v6_mujoco.system_capture.estimation.replay import deterministic
from v6_mujoco.system_capture.estimation.runner import controller, snapshot
from v6_mujoco.system_capture.scheduler import ClockSpec


def same_plant_state(row, seen):
    for k in ("qpos","qvel","eq_active","interface_geom_masks"):
        np.testing.assert_array_equal(row[k],seen[k],err_msg=k)
    assert row["time_s"]==seen["time_s"]


def probe(store,cfg,rows,counter):
    physical=plant(cfg)
    counter["plant_model"]=physical.model
    app=controller(cfg)
    front=SensorAdapter(SensorFrontend(cfg["sensors"]))
    actuator=PlantAdapter(physical)
    clock=ClockSpec(cfg["dt"],cfg["mission"]["servo_s"],cfg["mission"]["task_s"])
    journal=Journal(store,block_records=200)
    with ExitStack() as stack:
        policy(stack,evaluation)
        first=evaluation.observe(physical,app.legacy)
        same_plant_state(rows[0]["observation"],first)
        journal.append(dict(kind="initial_state",time=0.,observation=first))
        journal.commit()
        i,applied=1,0
        stage="sample"
        outcome=None
        while i<len(rows)-1:
            source=rows[i]
            assert source["kind"]=="packet_received"
            t,step=source["time"],source["step"]
            assert physical.data.time==t and step==applied
            try:
                stage="sample_and_encode_packet"
                p=front.sample(physical.model,physical.data)
                exact(source["packet"],encode(p),step)
                journal.append(dict(kind="packet_received",step=step,time=t,packet=encode(p)))
                stage="original_controller_snapshot_codec"
                proposal=app.update(p,clock.task_tick(t))
                if i==len(rows)-2:
                    # This comparison is at the original unacted terminal packet.
                    # A newly returned proposal is diagnostic data only.
                    outcome=dict(status="NOT_REPRODUCED",returned_proposal=encode(proposal))
                    break
                original_proposal,original_input,original_complete=rows[i+1:i+4]
                assert [r["kind"] for r in (original_proposal,original_input,original_complete)] == [
                    "proposal","input_applied","step_completed"]
                stage="evaluate_and_build_full_snapshot"
                obs=evaluation.observe(physical,app.legacy)
                same_plant_state(original_proposal["observation"],obs)
                assert evaluation.safety(obs,first,physical.model)==(None,None)
                exact(original_proposal["proposal"],encode(proposal),step)
                snap=snapshot(app)
                exact(deterministic(original_proposal["snapshot"]),deterministic(snap),step)
                assert proposal.actuation_valid and not proposal.latch_request and not original_input["latch"]
                stage="commit_proposal_and_original_input"
                journal.append(dict(kind="proposal",step=step,time=t,proposal=encode(proposal),
                    snapshot=snap,observation=obs,status="RUNNING",reason=None))
                command=np.asarray(original_input["tau"])
                np.testing.assert_array_equal(proposal.tau7,command)
                physical.data.ctrl[:]=command
                journal.append(dict(kind="input_applied",step=step,time=t,tau=command,latch=False))
                stage="actuator_replay_original_input_only"
                actuator.replay_step(command)
                applied+=1
                after=evaluation.observe(physical,app.legacy)
                same_plant_state(original_complete["observation"],after)
                journal.append(dict(kind="step_completed",step=step,time=float(physical.data.time),observation=after))
                i+=4
            except Exception as e:
                outcome=dict(status="REPLAY_EXCEPTION",exception=exception_details(e))
                journal.append(dict(kind="probe_exception",time=float(physical.data.time),stage=stage,
                                    reason=outcome["exception"]["traceback"]))
                break
        actuator.assert_frozen()
    readback=journal.close()
    tail=list(records(store))[-3:]
    assert readback["completed_steps"]==applied
    return dict(stage=stage,raw_evidence_sequence=rows[i]["sequence"],
        original_plant_inputs_executed=applied,prediction_steps=app.legacy.predictor.physics_steps,
        verified_replayed_time_s=physical.data.time,old_source_boundary_outcome=outcome,
        exact_proposals_snapshots_inputs_on_verified_prefix=True,independent_sensor_packets_match=True,
        generated_journal_index=evidence(store/"index.json"),new_journal_tail_digests=[id_of(r) for r in tail],
        scope="fixed archived inputs only; terminal packet has no outgoing integration",journal=readback)


def main():
    rows,done,checked=archived_events()
    cfg=load(S02/"config.json")
    with operation("07_s02_full_boundary_prefix_replay","prefix_replay",allowance=12500) as counter:
        scratch_parent=(OUT/"operations/07_s02_full_boundary_prefix_replay").resolve()
        # The generated temporary journal repeats the storage path to test its
        # semantics. The prior raw journal and the new summary remain immutable.
        with tempfile.TemporaryDirectory(prefix="fixed_prefix_",dir=scratch_parent) as temporary:
            directory=Path(temporary).resolve()
            assert directory.is_relative_to(scratch_parent)
            result=probe(directory/"raw",cfg,rows,counter)
        result["generated_journal_index"]["path"]="temporary generated fixture removed after validation"
        result["archived_frames_source"]=evidence(S02/"raw/index.json")
        result["original_validated_prefix"]=checked
        result["status"]="PASS" if result["original_plant_inputs_executed"]==done["physical_steps"] else "PARTIAL"
        write(OUT/"s02_fixed_input_boundary_replay.json",result)
    print(f"S02 actuator-only replay {result['original_plant_inputs_executed']} steps, "
          f"terminal reconstruction {result['old_source_boundary_outcome']['status']}",flush=True)


if __name__=="__main__":
    main()
