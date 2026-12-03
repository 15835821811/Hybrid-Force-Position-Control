"""Isolated transition witnesses from the historical public and actuator streams."""

import argparse
import copy
import gzip
import hashlib
import json
from unittest.mock import patch

import mujoco
import numpy as np

from tools.g1_candidate_common import plant
from tools.g1_online_common import OUT, PRIOR, config, historical, load, operation, sha, write
from v6_mujoco.adaptive_capture import governor
from v6_mujoco.adaptive_capture.contracts import StateEstimate
from v6_mujoco.adaptive_capture.controller import DAMPING
from v6_mujoco.adaptive_capture.known_model import prediction_state, set_measured
from v6_mujoco.adaptive_capture.validate import packet_from_dict
from v6_mujoco.end_to_end_capture.adapter import pads
from v6_mujoco.mission_audit.physics import Observer
from v6_mujoco.model import body_id
from v6_mujoco.postgrasp.physics import interface_observation


def h1_brakes(physical=False):
    name = "N209_R04"
    folder = historical(name)
    cfg = config(name)
    records = load(folder / "governor.json")
    args = (cfg["prior"], DAMPING, cfg["mission"]["solver_tolerance"])
    brake = governor.BrakeGovernor(*args, physical_interface=True) if physical else governor.BrakeGovernor(*args)
    with gzip.open(folder / "packets.jsonl.gz", "rt", encoding="utf-8") as stream:
        packets = [json.loads(line) for line in stream]
    samples, results = [], []

    def observe(m, d, joint, tool, target):
        obs = interface_observation(m, d, joint, tool, target)
        samples.append(dict(time_s=d.time, tool=tool, bound_tool=mujoco.mj_id2name(
            m, mujoco.mjtObj.mjOBJ_SITE, int(m.eq_obj1id[0])), mass_kg=m.body_mass[body_id(m, "tumbling_target")],
            ctrl_nm=d.ctrl.copy(), rho=obs["load_fraction"], wrench_G=np.r_[obs["force_grasp_n"], obs["moment_grasp_nm"]],
            weld_power_W=obs["constraint_power_w"], contact_count=d.ncon, passive_N=d.qfrc_passive.copy(),
            equality=d.eq_active.copy(), position_m=obs["translation_error_m"], rotation_deg=obs["rotation_error_deg"]))
        return obs

    with np.load(folder / "trace.npz", allow_pickle=False) as z:
        traces = {k: z[k] for k in ("time_s", "estimated_p", "estimated_R", "estimated_v", "estimated_w",
                                   "estimate_covariance", "measurement_age_s")}
    for saved in records:
        i = int(np.argmin(abs(traces["time_s"] - saved["time"])))
        t = float(traces["time_s"][i])
        assert abs(t - saved["time"]) < 1e-10
        packet = packet_from_dict(packets[i]["packet"])
        e = StateEstimate(t, t - traces["measurement_age_s"][i], *(traces[k][i] for k in (
            "estimated_p", "estimated_R", "estimated_v", "estimated_w", "estimate_covariance")), True, np.zeros(6))
        samples.clear()
        with patch.object(governor, "interface_observation", observe):
            ok = brake.choose(packet, e, np.array(saved["model_pi"]))
        actual = brake.log[-1]
        if not physical:
            assert actual == saved, (actual, saved)
        results.append(dict(time_s=t, packet_index=i, accepted=ok, predictions=actual["predictions"],
                            active_alpha=actual["chosen"], samples=list(samples)))
    return dict(scope="COUNTERFACTUAL_DIAGNOSTIC on recorded public H1 packets and estimate only",
                packets_sha256=sha(folder / "packets.jsonl.gz"), estimate_trace_sha256=sha(folder / "trace.npz"),
                original_governor_sha256=sha(folder / "governor.json"), calls=results)


def recorded_load(name):
    folder = historical(name)
    archived = PRIOR / "audited_runs" / name
    cfg = config(name)
    real = plant(cfg)
    m, d = real.model, real.data
    observer = Observer(m, collision_audit=False)
    with np.load(archived / "audit_trace.npz", allow_pickle=False) as z:
        times = z["time_s"]
        right, left = z["rho_load"], z["interval_end_rho_load"]
        # The actuator audit holds the last applied command at the terminal
        # state. The unexecuted terminal proposal is in the runner trace only.
        i_right, i_left = int(right.argmax()), int(left.argmax())
        i = i_right if right[i_right] >= left[i_left] else i_left + 1
        indices = sorted({i, len(times) - 1, int(np.searchsorted(times, load(folder / "metrics.json")["latch_time_s"] - 1e-9))})
        expected = max(right[i_right], left[i_left])
        initial_contact = np.flatnonzero(z["contact_peak_force_N"] > 0)
        contact_s = float(times[initial_contact[0]]) if len(initial_contact) else None
        samples = []
        with np.load(folder / "trace.npz", allow_pickle=False) as trace:
            masks, states = trace["interface_geom_masks"], trace["integration_state"]
            for j in indices:
                mujoco.mj_setState(m, d, states[j], mujoco.mjtState.mjSTATE_INTEGRATION)
                m.geom_contype[pads(m)], m.geom_conaffinity[pads(m)] = masks[j]
                tau = z["applied_ctrl_nm"][min(j, len(times) - 2)]
                raw = observer.dynamics(d, tau)
                d.ctrl[:] = tau
                mujoco.mj_forward(m, d)
                if d.eq_active[0]:
                    obs = interface_observation(m, d, "postgrasp_latch", "postgrasp_physical_latch_site", "target_grasp_site")
                    weld = np.r_[obs["force_grasp_n"], obs["moment_grasp_nm"]]
                else:
                    weld = np.zeros(6)
                samples.append(dict(time_s=times[j], applied_control_nm=tau, rho=raw["rho_load"],
                                    W_G=raw["wrench_G"], weld_G=weld, contact_G=raw["wrench_G"]-weld,
                                    passive_generalized_N=d.qfrc_passive.copy(), equality_active=bool(d.eq_active[0]),
                                    weld_power_W=raw["weld_power_W"], contacts=int(d.ncon)))
        endpoint = dict(time_s=times[i], side="right" if i == i_right and right[i_right] >= left[i_left] else "left",
                        rho=expected, wrench_G=z["wrench_G"][i] if right[i_right] >= left[i_left] else z["interval_end_wrench_G"][i_left],
                        executed_input_nm=z["applied_ctrl_nm"][i_right if right[i_right] >= left[i_left] else i_left],
                        terminal_sample_uses_last_executed_input=i == len(times)-1)
    metric = load(archived / "metrics.json")
    return dict(scope="historical actual actuator prefix at the frozen target grasp datum", first_loaded_contact_s=contact_s,
                prefix_peak=endpoint, samples=samples, transition=metric.get("latch_transition"),
                original_termination=load(folder / "events.json")[-2:],
                actuator_audit_sha256=sha(archived / "audit_trace.npz"))


def before():
    with operation("04_historical_brake_and_load", "diagnostic"):
        h1 = h1_brakes()
        r01 = recorded_load("N209_R01")
        actual_h1 = recorded_load("N209_R04")
        assert r01["prefix_peak"]["rho"] > 1 > actual_h1["prefix_peak"]["rho"]
        assert not h1["calls"][-1]["accepted"]
        write(OUT / "historical_transition_witnesses.json",
              dict(status="PASS", H1_R1_prediction=h1, H1_R1_actual=actual_h1, R01_R1_actual=r01))


def integration(m,d):
    spec=mujoco.mjtState.mjSTATE_INTEGRATION
    state=np.empty(mujoco.mj_stateSize(m,spec))
    mujoco.mj_getState(m,d,state,spec)
    return state


def state_audit():
    from v6_mujoco.feasible_capture.controller_adapter import FeasibleController
    from v6_mujoco.system_capture.adapters import packet_to_legacy
    from v6_mujoco.system_capture.contracts import decode
    from v6_mujoco.system_capture.estimation.persistence import records
    from v6_mujoco.system_capture.estimation.runner import controller

    cases = {}
    for name in ("S02_E0_C2","N209_R01","N209_R04"):
        cfg=config(name)
        physical=plant(cfg)
        c=controller(cfg).legacy if name=="S02_E0_C2" else FeasibleController(cfg["prior"],cfg["mission"])
        prior=physical.model
        pro=c.predictor
        members=[("online_control",c.model),("approach",pro.m)]
        if c.governor is not None:
            members.extend((f"brake_{i}",m) for i,(m,_) in enumerate(c.governor.models))
        for _,m in members:
            for key in ("eq_obj1id","eq_obj2id","eq_objtype","eq_data","eq_type","eq_solref","eq_solimp",
                        "site_pos","site_quat","geom_pos","geom_quat","geom_size","geom_friction","geom_solimp",
                        "actuator_trnid","dof_armature","dof_damping","jnt_range"):
                np.testing.assert_array_equal(getattr(m,key),getattr(prior,key),err_msg=key)
            for key in ("timestep","integrator","solver","tolerance","iterations","ls_tolerance","ls_iterations",
                        "disableflags","enableflags","cone","jacobian"):
                assert getattr(m.opt,key) == getattr(prior.opt,key),key
        # Intended physical pair and every effective bit-mask pairing match.
        # The frozen scene carries a ground-only type bit with no counterpart.
        ii,jj=np.triu_indices(prior.ngeom,1)
        def mask_pairs(m):
            return ((m.geom_contype[ii]&m.geom_conaffinity[jj]) |
                    (m.geom_contype[jj]&m.geom_conaffinity[ii]))!=0
        np.testing.assert_array_equal(mask_pairs(pro.m),mask_pairs(prior))
        assert np.array_equal(pro.m.geom_contype[pads(pro.m)],prior.geom_contype[pads(prior)])
        assert pro.qp.task_site==int(prior.eq_obj1id[0])==c.hqp.task_site
        # Same public startup history. Each filter needs delayed pose samples
        # before a valid estimated snapshot exists.
        if name=="S02_E0_C2":
            packets=(packet_to_legacy(decode(row["packet"])) for row in records(historical(name)/"raw")
                     if row["kind"]=="packet_received")
        else:
            with gzip.open(historical(name)/"packets.jsonl.gz","rt",encoding="utf-8") as f:
                from itertools import islice
                packets=[packet_from_dict(json.loads(line)["packet"]) for line in islice(f,70)]
        for packet in packets:
            e=c.state_filter.update(packet)
            if e.valid and packet.time>=.04-1e-9:
                break
        assert e.valid
        d=prediction_state(pro.m,packet,e)
        seed=integration(pro.m,d)
        clone=mujoco.MjData(pro.m)
        mujoco.mj_setState(pro.m,clone,seed,mujoco.mjtState.mjSTATE_INTEGRATION)
        np.testing.assert_array_equal(integration(pro.m,clone),seed)
        assert not np.any(d.qfrc_applied) and not np.any(d.xfrc_applied)
        assert not np.any(d.eq_active)
        warmstarts=[]
        forward=mujoco.mj_forward
        def read_seed(m,d):
            warmstarts.append(d.qacc_warmstart.copy())
            forward(m,d)
        d.qacc_warmstart[0] = 1.
        with patch.object(mujoco,"mj_forward",read_seed):
            set_measured(pro.m,d,packet,e)
            repeat_seed=integration(pro.m,prediction_state(pro.m,packet,e))
        assert warmstarts[0][0]==1. and not np.any(warmstarts[1])  # Before the solver's initial forward pass.
        np.testing.assert_array_equal(repeat_seed,seed)
        if c.governor is not None:
            for m,_ in c.governor.models:
                brake_seed=prediction_state(m,packet,e,latched=True)
                assert np.all(brake_seed.eq_active) and not np.any(m.geom_contype) and not np.any(m.geom_conaffinity)
        before=copy.deepcopy([c.qref,c.vel,c.start,c.hqp.previous_velocity,c.hqp.previous_acceleration])
        reference_keys=("progress","rate","accel","jerk","z1","z2","demand")
        state0=tuple(getattr(c.reference,k) for k in reference_keys)
        cov=e.covariance.copy()
        c.reference.estimate=e
        candidate=pro.predict(packet,e,1.)
        repeat=pro.predict(packet,e,1.)
        assert repeat==candidate
        for x,y in zip(before,[c.qref,c.vel,c.start,c.hqp.previous_velocity,c.hqp.previous_acceleration]):
            np.testing.assert_array_equal(x,y)
        assert tuple(getattr(c.reference,k) for k in reference_keys)==state0
        np.testing.assert_array_equal(e.covariance,cov)
        cases[name]=dict(models=[name for name,_ in members], equality_binding=mujoco.mj_id2name(
            prior,mujoco.mjtObj.mjOBJ_SITE,int(prior.eq_obj1id[0])), sample_components=len(seed),
            integration_sha256=hashlib.sha256(seed.tobytes()).hexdigest(), prediction_repeat=candidate,
            copied_application_state=list(reference_keys)+["qref","vel","start","previous_velocity","previous_acceleration"],
            reused_state_minimal_counterexample=dict(old_qacc_warmstart=1.,new_qacc_warmstart=0.),
            public_state_only=True)
    return cases


def after():
    with operation("10_predictor_model_state_regression", "diagnostic"):
        h1 = h1_brakes(True)
        previous = load(OUT/"historical_transition_witnesses.json")
        models = state_audit()
        write(OUT/"predictor_model_state_audit.json",dict(status="PASS",model_and_state=models,
              evidence_R1_sha256=sha(OUT/"historical_transition_witnesses.json"),
              R1_mismatched_tool_site="postgrasp_tool_interface",R2_tool_site="postgrasp_physical_latch_site",
              truth_state_supplied=False, filter_randomness="unchanged public packet source; forecast does not sample frontend RNG",
              scope="same compiled geometry and solver, controller target inertia remains prior or authorized sampled estimate"))
        write(OUT/"transition_load_diagnostics.json",dict(status="COMPLETE",H1_R1_actual=previous["H1_R1_actual"],
              R01_R1_actual=previous["R01_R1_actual"],H1_R1_prediction=previous["H1_R1_prediction"],
              H1_R2_same_public_snapshots=h1,actual_closed_loop_scope="R1 historical actuator prefix only"))
    print("PASS predictor geometry, public integration state and transition diagnostics",flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("before","after"))
    {"before":before,"after":after}[parser.parse_args().phase]()


if __name__ == "__main__":
    main()
