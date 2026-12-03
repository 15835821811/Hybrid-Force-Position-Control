"""Reconstruct the archived S02 application boundary and test its codec in isolation."""

import argparse
import dis
import gzip
import hashlib
import json
import sys
import traceback
from collections import Counter
from collections.abc import Mapping
from dataclasses import fields, is_dataclass
from unittest.mock import patch

import numpy as np

from tools.g1_e1_common import OUT, S02, digest_arrays, evidence, load, operation, write
from v6_mujoco.system_capture import adapters, contracts
from v6_mujoco.system_capture.common import clean
from v6_mujoco.system_capture.contracts import decode, plain
from v6_mujoco.system_capture.estimation.persistence import Journal, records, validate
from v6_mujoco.system_capture.estimation.replay import deterministic
from v6_mujoco.system_capture.estimation.runner import controller, snapshot
from v6_mujoco.system_capture.scheduler import ClockSpec


def json_bytes(x):
    return json.dumps(x, allow_nan=False, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode("utf-8")


def archived_events():
    rows = list(records(S02 / "raw"))
    fin = load(S02 / "completion.json")
    checked = validate(S02 / "raw")
    assert checked["completed_steps"] == fin["physical_steps"] == 1119
    a, b, c = rows[-3:]
    assert [(r["sequence"], r["kind"]) for r in (a,b,c)] == [
        (4476,"step_completed"),(4477,"packet_received"),(4478,"exception")]
    assert a["time"] == b["time"] == c["time"] == fin["end_time_s"]
    assert c["reason"] == fin["reason"]
    return rows,fin,checked


def type_tree(x, location, output):
    if isinstance(x, np.ndarray):
        assert np.isfinite(x).all(), location
        output[location] = dict(dtype=x.dtype.str, shape=x.shape, numeric_sha256=digest_arrays(x))
    elif is_dataclass(x):
        for f in fields(x):
            type_tree(getattr(x,f.name), f"{location}.{f.name}", output)
    elif isinstance(x, Mapping):
        for k,v in x.items():
            type_tree(v, f"{location}.{k}", output)
    elif isinstance(x, (list,tuple)):
        for i,v in enumerate(x):
            type_tree(v, f"{location}[{i}]", output)
    elif isinstance(x, (int,float,np.generic)):
        assert np.isfinite(x), location


def exception_details(exc):
    tb = exc.__traceback__
    details=[]
    while tb is not None:
        frame=tb.tb_frame
        code=frame.f_code
        instruction=next((i for i in dis.get_instructions(code) if i.offset == tb.tb_lasti),None)
        details.append(dict(file=code.co_filename, function=code.co_name, line=tb.tb_lineno,
                            offset=tb.tb_lasti, opcode=None if instruction is None else instruction.opname,
                            local_types={k:type(v).__name__ for k,v in frame.f_locals.items()},
                            loaded_global_plain_type=type(frame.f_globals.get("plain")).__name__))
        tb=tb.tb_next
    return dict(type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc(),frames=details)


def id_of(x):
    return hashlib.sha256(json_bytes(x)).hexdigest()


def exact(expected, actual, where):
    assert id_of(expected)==id_of(actual),where


def reconstruct():
    rows,fin,checked = archived_events()
    cfg = load(S02/"config.json")
    clock = ClockSpec(cfg["dt"],cfg["mission"]["servo_s"],cfg["mission"]["task_s"])
    nearby = {1117,1118,1119}
    last = {}
    type_inventory = {}
    pure_payloads = []
    captured = None
    snapshots = 0
    app = controller(cfg)
    original = adapters.clean
    pre_codec_step = None
    old_exception = None

    def observe_codec(p):
        nonlocal captured
        captured=p
        return original(p)

    with operation("01_s02_public_prefix_and_payload", "prefix_replay", allowance=12000):
        for event in rows[1:]:
            if event["kind"]=="packet_received":
                idx=event["step"]
                p=decode(event["packet"])
                pre_codec_step=idx
                try:
                    if idx in nearby:
                        with patch.object(adapters,"clean",observe_codec):
                            current=app.update(p,clock.task_tick(p.t_control))
                        # The observation retains the exact input object until the
                        # read-only verification finishes on this same tick.
                        types_before={}
                        type_tree(captured,"$",types_before)
                        converted=clean(captured)
                        readback=json.loads(json_bytes(converted))
                        exact(converted,readback,idx)
                        exact(plain(app.last_snapshot),readback,idx)
                        types_after={}
                        type_tree(captured,"$",types_after)
                        assert types_after==types_before
                        type_inventory[str(idx)]=types_before
                        last[str(idx)]=dict(time_s=p.t_control, payload=readback, proposal=plain(current),
                                             payload_sha256=id_of(readback), packet=event["packet"])
                        pure_payloads.append((idx,captured,readback))
                    else:
                        current=app.update(p,clock.task_tick(p.t_control))
                except Exception as e:
                    old_exception=exception_details(e)
                    break
            elif event["kind"]=="proposal":
                exact(plain(decode(event["proposal"])),plain(current),event["sequence"])
                exact(deterministic(event["snapshot"]),deterministic(snapshot(app)),event["sequence"])
                snapshots += 1

        # Repeat the literal old call on the live, typed input object. The
        # last packet remains a reconstruction, even if the calls agree.
        stress=[]
        for idx,payload,reference in pure_payloads[-1:]:
            before={}
            type_tree(payload,"$",before)
            failing_iteration=None
            try:
                for attempt in range(1024):
                    exact(reference,json.loads(json_bytes(clean(payload))),attempt)
            except Exception as e:
                failing_iteration=attempt
                old_exception=exception_details(e)
            after={}
            type_tree(payload,"$",after)
            assert before==after
            stress.append(dict(step_index=idx,attempts=attempt+1,first_failed_iteration=failing_iteration))

        dest=OUT/"s02_serialization_reconstructed_inputs.json.gz"
        with dest.open("xb") as f:
            f.write(gzip.compress(json_bytes(dict(rows=last,numeric_leaf_metadata=type_inventory)),mtime=0))
        write(OUT/"s02_boundary_reconstruction.json",dict(
            original_status=fin["status"], detected_during="ControllerAdapter.update, last_snapshot, clean -> plain",
            original_traceback=fin["reason"], original_events=rows[-3:],
            original_last_complete_proposal_sequence=rows[-5]["sequence"],
            original_failed_loader_payload_saved=False, original_terminal_proposal_saved=False,
            original_terminal_applied=False, original_terminal_integrated=False,
            original_source=evidence(S02/"raw/index.json"), source_completion=evidence(S02/"completion.json"),
            same_packet_reconstruction=evidence(dest), same_packet_reconstructable="1119" in last,
            unchanged_source_prefix_matches=snapshots, prefix_status="PASS" if snapshots==1119 else "PARTIAL",
            public_application_boundary_only=True, exact_bit_roundtrip_typed_inputs="PASS" if len(last)==3 else "PARTIAL",
            predict_steps=app.legacy.predictor.physics_steps, stress=stress, reproduced_exception=old_exception,
            python=sys.version, raw_validation=checked, completed_plant_steps_this_test=0))
    print(f"S02 reproduced {snapshots} committed application snapshots. Exception: {old_exception is not None}",flush=True)


def pure_probe():
    rows,_,_ = archived_events()
    old = [r for r in rows if r["kind"]=="proposal"]
    references=[(r["sequence"],r["snapshot"]["controller"]) for r in old[-12:]]
    tracked = Counter()
    failure = None
    with operation("02_old_codec_stress_and_journal_readback","diagnostic",allowance=0):
        # Touch all archived controller snapshots once, then stress the close
        # neighborhood using the original nested-list converter.
        try:
            for r in old:
                p=r["snapshot"]["controller"]
                exact(p,clean(p),r["sequence"])
                tracked["archived_snapshots"]+=1
            for k in range(5000):
                seq,ref=references[k%len(references)]
                exact(ref,json.loads(json_bytes(clean(ref))),seq)
                tracked["close_neighbor_roundtrips"]+=1
        except Exception as e:
            failure=exception_details(e)
        journal=Journal(OUT/"s02_codec_readback_fixture",block_records=2)
        legal=rows[:9]
        for event in legal:
            journal.append({k:v for k,v in event.items() if k!="sequence"})
        readback=journal.close()
        exact(legal,list(records(journal.path)),"journal roundtrip")
        assert readback["completed_steps"]==2
        # Fault injection exercises the untouched stop boundary only. No
        # command is returned by the adapter when its snapshot hook fails.
        cfg=load(S02/"config.json")
        app=controller(cfg)
        p=decode(rows[1]["packet"])
        old_p=plain(p)
        def injected(_):
            raise TypeError("intentional test-only codec failure")
        try:
            with patch.object(adapters,"clean",injected):
                app.update(p,True)
        except TypeError as e:
            assert str(e)=="intentional test-only codec failure"
        else:
            raise AssertionError("Codec failure was swallowed")
        exact(old_p,plain(p),"packet must stay read only")
        assert app.last_snapshot is None
        write(OUT/"s02_codec_stress_readback.json",dict(
            status="COMPLETED", comparisons=dict(tracked), natural_exception=failure, journal_readback=readback,
            injected_failure=dict(exception_propagated=True, proposal_returned=False, packet_unchanged=True),
            typed_original_error_reproduced=False if failure is None else None,
            old_codec_source=evidence(contracts.__file__), journal_encoding_source=evidence(Journal.__init__.__code__.co_filename)))
    print(f"Codec-only probe {dict(tracked)}. Natural exception: {failure is not None}",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action",choices=("prefix","codec"))
    {"prefix":reconstruct,"codec":pure_probe}[parser.parse_args().action]()
