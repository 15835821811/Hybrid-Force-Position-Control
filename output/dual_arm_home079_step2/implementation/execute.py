"""Budgeted execution, qualification, and independent replays for the Step 2 cases."""
import argparse
from contextlib import contextmanager
import time
from unittest.mock import patch

from common import (
    ARCHIVE, BRANCH, DT, MAX_STEPS, OUT, PHASE_LIMITS, SCENE, STEP1, WALL_LIMIT,
    archive_check, check_wall, env, frozen, git, load, mujoco, np, payload_sha, read, registered,
    sample_at, save_new, sha,
)
from cases import A_CASES, BLIND, L_CASES, LONG, PRESSURE, configuration, controller_config
from controller import Step2Frontend, Step2Policy, truth_plant
from tools import symmetric_dual_replay as referee
from v6_mujoco.symmetric_dual import engine
from v6_mujoco.symmetric_dual.book import current, operation, register
from v6_mujoco.symmetric_dual.contract import (
    ACTUAL_LOAD, CAPTURE_LIMITS, H_DRIFT, JOINT_ACCELERATION_LIMIT, P_DRIFT, PREDICTED_LOAD, WINDOWS,
)

def folder_id(case,version):
    return case+"_v2" if case in L_CASES and version=="v2" else case

def phase(case):
    if case in L_CASES:
        return "phase2a"
    return "phase2b" if case in A_CASES else "phase2c"

def phase_for(operation_id):
    matches = [c for c in L_CASES+A_CASES+PRESSURE+BLIND+(LONG,)
               if operation_id in (c,c+"_v2","replay_"+c,"replay_"+c+"_v2")]
    assert len(matches)==1,operation_id
    return phase(matches[0])

def budget(cfg,replay=False):
    registration = registered()
    name = folder_id(cfg["case"],cfg["implementation_version"])
    ledger = current(OUT)
    operation_id = "replay_"+name if replay else name
    assert all(r["name"]!=operation_id for r in ledger["operations"]),operation_id
    chosen_phase = phase(cfg["case"])
    counts = sum(r["kind"]=="formal" and phase_for(r["name"])==chosen_phase for r in ledger["operations"])
    if not replay and counts>=PHASE_LIMITS[chosen_phase]:
        raise RuntimeError("PHASE_ATTEMPT_BUDGET_EXHAUSTED")
    if chosen_phase=="phase2a" and cfg["implementation_version"]=="v2":
        gate = load(OUT/"phase2a/v2_admission.json")
        assert gate["status"]=="AUTHORIZED_BY_REGISTERED_V1_FAILURE"
    if chosen_phase!="phase2a":
        accept = load(OUT/"phase2a/gate.json")
        assert accept["status"]=="PASS" and cfg["implementation_version"]==accept["version"]
        if chosen_phase=="phase2c":
            assert load(OUT/"phase2b/gate.json")["status"]=="PASS"
    max_this = round((cfg["capture_deadline_s"]+cfg["post_latch_s"])/DT)+1
    if ledger["used"]["integration_steps"]>=MAX_STEPS:
        raise RuntimeError("STEP_BUDGET_EXHAUSTED")
    return registration,name,max_this

@contextmanager
def guarded_steps(reg,max_this):
    original = mujoco.mj_step
    count = 0
    def tick(model,data,nstep=1):
        nonlocal count
        check_wall(reg)
        if count+nstep>max_this:
            raise RuntimeError("REGISTERED_RUN_HORIZON_EXHAUSTED")
        result = original(model,data,nstep)
        count += nstep
        return result
    with patch.object(mujoco,"mj_step",tick):
        yield

def no_integration(*args,**kwargs):
    raise RuntimeError("This run mode permits no integration")

def profile(data):
    duration_ms = 1e-6*np.array(data, dtype=float)
    if not len(duration_ms):
        return dict(status="NO_DECISIONS", samples=0)
    p95,p99 = np.percentile(duration_ms,[95,99])
    return dict(status="LOGGED", samples=len(data), unit="ms", scope="Policy.decide only",
                mean=float(duration_ms.mean()),p95=float(p95),p99=float(p99),max=float(duration_ms.max()),
                deadline_ms=2.,deadline_overruns=int(np.count_nonzero(duration_ms>2.)),
                fraction_over_2ms=float(np.mean(duration_ms>2.)))

def load_trial(name):
    folder = OUT/"runs"/name
    cfg = load(folder/"effective_config.json")
    config_saved = load(folder/"config.json")
    q = load(folder/"qualification.json")
    terminal = load(folder/"stop.json")
    assert cfg["effective_sha256"]==payload_sha(cfg["effective"])
    assert config_saved["effective_config_sha256"]==cfg["effective_sha256"]
    assert q["status"]==terminal["status"] and q["latches"]==terminal["latches"]
    assert sha(folder/"model.xml")==sha(SCENE)==config_saved["model_id"]
    assert sha(folder/"raw/index.json")==q["raw_index_sha256"]
    trace = read(folder/"raw")
    assert trace["time_s"][0]==0. and trace["time_s"][-1]==terminal["time_s"]
    assert np.all(trace["command_executed"][:-1]) and not trace["command_executed"][-1]
    np.testing.assert_allclose(trace["time_s"],DT*np.arange(len(trace["time_s"])),atol=5e-10,rtol=0.)
    assert q["physical_steps"]==len(trace["time_s"])-1
    assert np.isnan(trace["sensor_ideal_pose"]).all() and np.isnan(trace["sensor_ideal_velocity"]).all()
    return folder,cfg["effective"],q,trace

def execute(cfg):
    reg,name,max_this = budget(cfg)
    folder = OUT/"runs"/name
    assert not folder.exists()
    policy_cfg = controller_config(cfg)
    controls, times, extras, rates = [],[],[],[]
    initial = {}

    class InstrumentedPolicy(Step2Policy):
        def __init__(self,xml,home,ignored):
            super().__init__(xml,home,policy_cfg)

        def decide(self, packet):
            start = time.perf_counter_ns()
            try:
                return super().decide(packet)
            finally:
                controls.append(time.perf_counter_ns()-start)
                times.append(packet.telemetry.time)
                extras.append(self.app.relief_value)

    class InstrumentedFrontend(Step2Frontend):
        def sample(self,plant,measured_load):
            result = super().sample(plant,measured_load)
            telemetry=result.telemetry
            if telemetry.poses:
                z=telemetry.poses[0]
                stamp=z.stamp
                sigma=self.sensor.cfg["angular_rate_sigma_rad_s"]
                rate=sigma*self.sensor.noise(round(stamp/self.sensor.cfg["pose_period_s"]),5,3)
                rates.append((telemetry.time,stamp,*rate))
            return result

    def plant_with_overlay(xml,*args):
        p = truth_plant(xml,cfg)
        initial.update(qpos=p.data.qpos.copy(), qvel=p.data.qvel.copy(),
                       truth_target_mass_kg=float(p.model.body_mass[p.target]),
                       truth_target_principal_inertia_kg_m2=p.model.body_inertia[p.target].copy(),
                       truth_target_com_body_m=p.model.body_ipos[p.target].copy(),
                       locked_scene_sha256=p.model_id)
        return p

    hash_cfg = payload_sha(cfg)
    with guarded_steps(reg,max_this),patch.dict(WINDOWS,{"relative60_step2":(58.,60.)}),patch.multiple(
        engine,Policy=InstrumentedPolicy,Frontend=InstrumentedFrontend,open_at_home=plant_with_overlay
    ):
        result = engine.run(name,dict(**cfg,effective_config_sha256=hash_cfg),development=False,
                            run_output=OUT,ledger_output=OUT,registration=reg)
    save_new(folder/"effective_config.json",dict(effective=cfg,effective_sha256=hash_cfg,
                                               controller_input_keys=list(policy_cfg),
                                               controller_input_sha256=payload_sha(policy_cfg),initial=initial))
    values=dict(elapsed_ns=np.array(controls,dtype=np.int64), time_s=np.array(times),
                relief=np.array(extras).reshape(-1,5),
                delivered_rate_noise_W=np.array(rates).reshape(-1,5))
    path=folder/"control_timing.npz"
    with path.open("xb") as stream:
        np.savez_compressed(stream,**values)
    save_new(folder/"timing.json",dict(**profile(controls),time_series_sha256=sha(path),
        relief_columns=["blend","normal_gap_m","normal_velocity_m_s","normal_contact_force_N","desired_normal_velocity_m_s"],
        delivered_rate_noise_columns=["arrival_s","stamp_s","x_rad_s","y_rad_s","z_rad_s"],
        timing_clock="perf_counter_ns",include_telemetry_or_integration=False))
    summary=inspect(name)
    save_new(folder/"case_result.json",summary)
    print(f"{name} {summary['status']} primary={summary['failure_code']} latch2={summary['second_latch']} "
          f"steps={result['physical_steps']}",flush=True)
    return summary

def vector_peak(v):
    return float(np.max(np.linalg.norm(v,axis=1)))

def inspect(name):
    folder,cfg,q,z=load_trial(name)
    t=z["time_s"]
    local=truth_plant((folder/"model.xml").read_bytes().decode("utf8"),cfg)
    np.testing.assert_array_equal(local.data.qpos,z["qpos"][0])
    np.testing.assert_array_equal(local.data.qvel,z["qvel"][0])
    effective=load(folder/"effective_config.json")
    timing=load(folder/"timing.json")
    with np.load(folder/"control_timing.npz",allow_pickle=False) as timers:
        assert sha(folder/"control_timing.npz")==timing["time_series_sha256"]
        np.testing.assert_array_equal(timers["time_s"],t[z["control_decided"]])
        stats=profile(timers["elapsed_ns"])
        assert all(timing[key]==v for key,v in stats.items())
        relief_live=int(np.count_nonzero(timers["relief"][:,0]>0.))
    events=[]
    normals=z["contact_normal_N"]
    for event in q["latches"]:
        at,port=event["time_s"],event["port"]
        i=sample_at(t,at)
        use=slice(i-20,i+1)
        assert z["latch_applied"][i]==port and z["latch_approved"][i]==z["latch_requested"][i]==port
        assert int(np.count_nonzero(z["eq_active"][i]))==len(events)+1
        positive=z["precontact"][use,port] & (normals[use,port]>0.)
        gates=np.max(z["capture_si"][use,port],axis=0)
        exact_preview=float(max(event["predicted"]["rho"]))
        exact_load=float(max(event["actual"]["rho"]))
        assert exact_preview<=PREDICTED_LOAD and exact_load<=ACTUAL_LOAD
        events.append(dict(time_s=at,port=port,predicted=exact_preview,actual=exact_load,
                           peak_post_0p5_s=float(np.max(z["rho_ports"][i:min(i+251,len(t))])),
                           positive_contact=int(positive.sum()), confirmation_samples=21,
                           minimum_normal_in_confirmation_N=float(normals[use,port].min()),capture_max_SI=gates,
                           capture_expected=bool(len(positive)==21 and np.all(gates<=CAPTURE_LIMITS) and
                                                 np.all(normals[use,port]<=2.))))
    assert len(events)==int(np.sum(z["latch_applied"]>=0))
    force=[]
    for port in range(2):
        k=next((sample_at(t,e["time_s"]) for e in events if e["port"]==port),len(t)-1)
        force.append(dict(peak_normal_N=float(np.max(normals[:k+1,port])),
                          pre_weld_normal_impulse_Ns=float(np.trapz(normals[:k+1,port],t[:k+1]))))
    margin=np.minimum(z["joint_q_rad"]-local.range[:,0],local.range[:,1]-z["joint_q_rad"])
    world_base_R=local.bq[3:][[1,2,3,0]]
    from scipy.spatial.transform import Rotation
    Rb=Rotation.from_quat(z["qpos"][:,world_base_R])
    angle= (Rb * Rb[0].inv()).magnitude()
    rates=np.linalg.norm(z["twist_B_W"][:,3:],axis=1)
    accel=q["max_acceleration_rad_s2"]
    clearance=q["minimum_nonplanned_clearance_margin_m"]
    momentum=q["momentum_drift"]
    safe=(accel<=JOINT_ACCELERATION_LIMIT+1e-8 and clearance>=-1e-9 and max(q["max_rho"])<=ACTUAL_LOAD
          and momentum["P_W"]<=P_DRIFT and momentum["H_C_W"]<=H_DRIFT and np.min(margin)>=-1e-8)
    second=events[1] if len(events)==2 else None
    complete=bool(q["status"]=="COMPLETED" and q["qualified_capture"] and q["qualified_relative"] and safe)
    if complete:
        assert abs(t[-1]-second["time_s"]-cfg["post_latch_s"])<1e-8
    strict=bool(complete and second["predicted"]<=.68 and second["actual"]<=.72 and
                second["peak_post_0p5_s"]<=.72 and all(e["positive_contact"]==21 and e["capture_expected"] for e in events))
    status=q["status"]
    failure=None
    fail_tick=len(t)-1
    if not complete:
        failure=status if status!="COMPLETED" else ("SAFETY_GATE" if not safe else "RELATIVE_HOLD_GATE")
        if cfg["controller_variant"]=="single_arm_same_plant" and failure=="CAPTURE_TIMEOUT" and len(events)==1:
            failure="SINGLE_PORT_ONLY_DUAL_TASK"
    elif phase(cfg["case"])=="phase2a" and not strict:
        fail_tick=sample_at(t,second["time_s"])
        if any(e["positive_contact"]!=21 for e in events):
            failure="NONPOSITIVE_CONFIRMATION_CONTACT"
        elif second["predicted"]>.68:
            failure="SECOND_LATCH_PREDICTED_RELIEF_TARGET"
        elif max(second["actual"],second["peak_post_0p5_s"])>.72:
            failure="SECOND_LATCH_ACTUAL_RELIEF_TARGET"
        else:
            failure="CONFIRMATION_CAPTURE_ERROR"
    failure_receipt=None
    if failure is not None:
        failure_receipt=dict(failure_code=failure,time_s=float(t[fail_tick]),sample=fail_tick,
            phase=int(z["phase"][fail_tick]), terminal_time_s=float(t[-1]),actual_port_rho=z["rho_ports"][fail_tick],
            capture_norms_SI=z["capture_si"][fail_tick],confirmed=z["actual_confirmation_ready"][fail_tick],
            normal_contact_N=normals[fail_tick],clearance_margin_m=float(z["clearance_margin_m"][fail_tick].min()),
            actual_joint_acceleration_inf_rad_s2=float(np.max(abs(z["joint_ddq_rad_s2"][fail_tick]))),
            holds_relative_gate=q["qualified_relative"],latches=events)
    return dict(case=cfg["case"],run_name=name,implementation_version=cfg["implementation_version"],
        phase=phase(cfg["case"]),variant=cfg["controller_variant"], effective_config_sha256=effective["effective_sha256"],
        raw_index_sha256=q["raw_index_sha256"],mode=cfg["mode"],status="PASS" if failure is None else "FAIL",
        stop_status=status, failure_code=failure, counterexample=failure_receipt,
        physically_safe=safe, full_task_pass=complete, phase2a_local_gates_pass=strict, latches=events,
        second_latch=second,contact=force,actual_rho_full=q["max_rho"],joint_acceleration_peak_rad_s2=accel,
        collision_margin_m=clearance, joint_hard_margin_rad=float(margin.min()), base_attitude_peak_from_t0_rad=float(angle.max()),
        base_angular_speed_peak_W_rad_s=float(rates.max()),momentum_drift=momentum,
        final_2s_relative=q["relative"], timing=stats, relief_active_ticks=relief_live,
        end_s=float(t[-1]),integration_steps=q["physical_steps"])

def replay(cfg):
    reg,name,max_this = budget(cfg,replay=True)
    folder,registered_cfg,q,z = load_trial(name)
    verdict = load(folder/"case_result.json")
    assert registered_cfg==cfg and verdict["status"]=="PASS"
    profile_cfg = controller_config(cfg)
    xml=(folder/"model.xml").read_bytes().decode("utf-8")
    controller = None

    class Repolicy(Step2Policy):
        def __init__(self,content,home,ignored):
            nonlocal controller
            super().__init__(content,home,profile_cfg)
            controller = self
            self.freeze = None

        def decide(self,packet):
            decision=super().decide(packet)
            if self.freeze is None and self.app.q_hold is not None:
                self.freeze = dict(time_s=packet.telemetry.time, q_rad=self.app.q_hold.copy())
            return decision

    def replay_model(content,*args,**kwargs):
        return truth_plant(content,cfg)

    run_id="replay_"+name
    diagnostics=folder/"replay"
    common=dict(trial=name,raw_index_sha256=q["raw_index_sha256"],model_id=sha(SCENE),
                effective_config_sha256=payload_sha(cfg))
    with guarded_steps(reg,max_this),operation(run_id,"replay",output=OUT,registration=reg):
        with patch.object(referee,"Plant",replay_model):
            physical,dynamic=referee.fixed_input(xml,load(folder/"config.json"),z)
        assert all(x==0. for x in physical["maximum_error"].values())
        assert physical["activated_ports"]==[dict(port=e["port"],time_s=e["time_s"]) for e in q["latches"]]
        save_new(diagnostics/"replay_actuator.json",dict(**common,**physical))
        save_new(diagnostics/"closed_dynamics.json",dict(**common,**dynamic))
        with patch.object(referee,"Policy",Repolicy),patch.object(mujoco,"mj_step",no_integration):
            ctrl=referee.control_time(xml,load(folder/"config.json"),z)
        assert ctrl["maximum_command_difference_nm"]==ctrl["maximum_estimate_element_difference"]==0.
        assert controller.freeze is not None
        save_new(diagnostics/"replay_control_time.json",dict(**common,**ctrl,q_star=controller.freeze))
        check_wall(reg)
        receipts={path.stem:sha(path) for path in sorted(diagnostics.glob("*.json"))}
        save_new(diagnostics/"replay_qualification.json",dict(status="PASS",**common,receipt_sha256=receipts))
    print(name,"three replays PASS",dynamic["momentum_max_drift_P_H"],flush=True)

def reaches(blind):
    """Single-shot geometric certification of the seeded positions; never runs a trajectory."""
    from scipy.spatial.transform import Rotation
    from v6_mujoco.dual_chain.engine import Truth
    from v6_mujoco.dual_chain.dynamics import interfaces,port_loads
    from v6_mujoco.symmetric_dual.home_layout import END_S,END_GAP_M,fit_ports,set_target

    baseline_raw=ARCHIVE/"runs/C01_home079_nominal60/raw"
    file=baseline_raw/"block_00003.npz"
    item=next(row for row in load(baseline_raw/"index.json")["blocks"] if row["file"]==file.name)
    assert sha(file)==item["sha256"]
    with np.load(file,allow_pickle=False) as b:
        q_guess=b["joint_q_rad"][sample_at(np.arange(2100)*DT,END_S)-item["first"]]
    result={}
    xml=SCENE.read_bytes().decode("utf-8")
    for name in BLIND:
        cfg=configuration(name,"v1",blind)
        p=truth_plant(xml,cfg)
        d,m=p.data,p.model
        safety=Truth(p)
        r0=Rotation.from_quat(d.qpos[p.tq[3:]][[1,2,3,0]])
        endpoint=d.qpos[p.tq[:3]]+END_S*d.qvel[p.tv[:3]]
        final=r0*Rotation.from_rotvec(END_S*d.qvel[p.tv[3:]])
        goals,rotations=set_target(p,endpoint,final)
        solved,err=fit_ports(p,q_guess,goals-END_GAP_M*rotations[:,:,2],rotations)
        assert np.array_equal(solved,d.qpos[p.qj])
        mujoco.mj_forward(m,d)
        ports=interfaces(p,d)
        min_clear=float(np.min(p.clearance(d)-safety.minimum_clearance))
        gap=float(np.min(safety.gaps(d,ports)))
        clear=port_loads(p,d,ports)["unintended_contact_count"]==0
        assert min_clear>=0. and gap>0. and clear and np.all(err<=CAPTURE_LIMITS[:2]),(name,min_clear,gap,err)
        result[name]=dict(status="PASS_STATIC_BOTH_PORT_REACH",endpoint_W_m=endpoint,
                          position_angle_error_SI=err,minimum_clearance_margin_m=min_clear,
                          minimum_pad_gap_m=gap)
    return result

def preregister(start):
    from cases import make_blind
    assert not (OUT/"registration.json").exists() and not (OUT/"blind_test_manifest.json").exists()
    assert git("rev-parse","HEAD")==STEP1 and git("branch","--show-current")==BRANCH
    assert float(start)<=time.time()<float(start)+WALL_LIMIT
    source=archive_check()
    env_now=env()
    ident=frozen()
    blind=make_blind()
    cfg=configuration(L_CASES[0],"v1",blind)
    with patch.object(mujoco,"mj_step",no_integration):
        blind["reachability"] = reaches(blind)
        xml=SCENE.read_bytes().decode("utf-8")
        for name in L_CASES:
            cfg=configuration(name,"v1",blind)
            truth=truth_plant(xml,cfg)
            policy=Step2Policy(xml,truth.data.qpos[truth.qj[:7]],controller_config(cfg))
            front=Step2Frontend(cfg["sensors"],public=True)
            from v6_mujoco.dual_chain.dynamics import interfaces,port_loads
            for k in range(6):
                truth.data.time=k*DT
                pack=front.sample(truth,port_loads(truth,truth.data,interfaces(truth,truth.data)))
                decision=policy.decide(pack)
                assert decision.reason is None and decision.command.shape==(14,)
                assert pack.ideal_pose is None and pack.ideal_velocity is None
    save_new(OUT/"blind_test_manifest.json",blind)
    plan=OUT/"EXPERIMENT_PLAN.md"
    register(OUT,dict(
        started_epoch=float(start),end_epoch=float(start)+WALL_LIMIT,wall_limit_s=WALL_LIMIT,
        limits=dict(formal_attempts=sum(PHASE_LIMITS.values()),integration_steps=MAX_STEPS),
        phase_formal_attempt_limits=PHASE_LIMITS,max_phase2a_versions=2,
        environment=env_now,frozen=ident,archives=source,plan_sha256=sha(plan),
        blind_manifest_sha256=sha(OUT/"blind_test_manifest.json"),
        preregistered_cases=list(L_CASES+A_CASES+PRESSURE+BLIND+(LONG,)),
        zero_step_preflight="PASS", right_left_symmetric_relief=True,
    ))
    print("Pre-registered two profiles, three gates, and 10 kinematically reachable blind cases.",flush=True)

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("action",choices=("register","run","replay"))
    cli.add_argument("case",nargs="?")
    cli.add_argument("--version",choices=("v1","v2"),default="v1")
    cli.add_argument("--start-epoch",type=float)
    cli.add_argument("--long-source")
    cli.add_argument("--enable-second-latch-preload-relief",action=argparse.BooleanOptionalAction,default=None)
    cli.add_argument("--controller-variant",choices=("full","no_preload_relief","no_shape_opt","single_arm_same_plant",
                                                     "no_force_compliance"))
    args=cli.parse_args()
    if args.action=="register":
        if args.start_epoch is None:
            cli.error("register requires the task start epoch")
        preregister(args.start_epoch)
        return
    assert args.case is not None
    cfg=configuration(args.case,args.version,load(OUT/"blind_test_manifest.json"),args.long_source)
    if args.enable_second_latch_preload_relief is not None:
        assert args.enable_second_latch_preload_relief==cfg["enable_second_latch_preload_relief"]
    if args.controller_variant is not None:
        assert args.controller_variant==cfg["controller_variant"]
    {"run":execute,"replay":replay}[args.action](cfg)

if __name__=="__main__":
    main()
