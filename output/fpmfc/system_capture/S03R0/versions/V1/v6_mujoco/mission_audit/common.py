"""Append-only audit identities and finite resource accounting, not control code."""
from __future__ import annotations

import contextlib
import hashlib
import json
import os
import platform
import sys
import time
import traceback
from pathlib import Path

import mujoco
import numpy as np
import scipy

PROJECT = Path(__file__).resolve().parents[2]
OUT = PROJECT / 'output/fpmfc/system_capture/S03R0'
BASELINE = '1b9b059a6776686901486416dc1447e264b7e8a4'
RUNS = {
    'S02_E0_C2': 'output/fpmfc/system_capture/S02/runs/E0_C2',
    'N209_R01': 'output/fpmfc/n209_paper_system/runs/R01_V2_nominal',
    'N209_R04': 'output/fpmfc/n209_paper_system/runs/R04_V2_H1',
}
CAPTURE_LIMITS = np.array([1e-4, np.deg2rad(.05), 1e-3, np.deg2rad(.2)])
G5 = dict(relative_linear_m_s=.00035, relative_linear_strict_m_s=.0001,
          relative_angular_rad_s=float(np.deg2rad(.02)), joint_speed_rad_s=.00035,
          position_drift_20_m=.0005, rotation_drift_20_rad=float(np.deg2rad(.1)),
          joint_drift_20_rad=float(np.deg2rad(.1)), position_drift_60_m=.001,
          rotation_drift_60_rad=float(np.deg2rad(.2)), joint_drift_60_rad=float(np.deg2rad(.2)),
          load_fraction=1.0)


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def plain(value):
    if isinstance(value, np.ndarray):
        return plain(value.tolist())
    if isinstance(value, np.generic):
        return plain(value.item())
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    return value


def save_new(path, value):
    """Fail closed: no old evidence is replaced, including failed attempts."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8', newline='\n') as f:
        json.dump(plain(value), f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')


def digest_map(files):
    return hashlib.sha256(json.dumps(files, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def environment():
    return dict(python=platform.python_version(), executable=sys.executable,
                mujoco=mujoco.__version__, numpy=np.__version__, scipy=scipy.__version__,
                platform=platform.platform(), pythonpath=os.environ.get('PYTHONPATH'),
                threads={k: os.environ.get(k) for k in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS']})


def check_environment():
    actual = environment()
    for name, expected in [('python', '3.10.19'), ('mujoco', '3.3.2'), ('numpy', '1.26.4'), ('scipy', '1.11.2')]:
        if actual[name] != expected:
            raise RuntimeError(f'Unregistered runtime: {name}={actual[name]}, expected {expected}')
    if any(v != '1' for v in actual['threads'].values()):
        raise RuntimeError('Single-thread BLAS/OMP is required')
    return actual


def protected_files():
    # All pre-existing source/model/config bytes; audit additions are separate.
    result = {}
    for root, pattern in [('v6_mujoco', '*.py'), ('models', '*.xml'), ('configs', '*'), ('assets', '*')]:
        for p in sorted((PROJECT / root).rglob(pattern)):
            if p.is_file() and 'mission_audit' not in p.parts:
                result[p.relative_to(PROJECT).as_posix()] = sha(p)
    return result


def source_inputs():
    result = {}
    for relative in RUNS.values():
        folder = PROJECT / relative
        for p in sorted(folder.rglob('*')):
            if p.is_file():
                result[p.relative_to(PROJECT).as_posix()] = sha(p)
    for rel in ['output/fpmfc/system_capture/S03/runs/B00/reused_result.json',
                'output/fpmfc/system_capture/S03/report.md',
                'output/fpmfc/system_capture/S03/qualification.json',
                'output/fpmfc/system_capture/S03/handoff.json']:
        result[rel] = sha(PROJECT / rel)
    return result


def prepare():
    if (OUT / 'registration.json').exists():
        raise FileExistsError('Pre-registration already exists; never silently overwrite')
    env = check_environment()
    files = source_inputs()
    protected = protected_files()
    mismatches = {}
    for name, rel in RUNS.items():
        cfg = read_json(PROJECT / rel / 'config.json')
        identities = cfg.get('source_identity', cfg['identity'])
        mismatches[name] = {k: dict(expected=h, actual=sha(PROJECT/k) if (PROJECT/k).is_file() else None)
                            for k, h in identities.items()
                            if not (PROJECT/k).is_file() or sha(PROJECT/k) != h}
    alias = read_json(PROJECT / 'output/fpmfc/system_capture/S03/runs/B00/reused_result.json')
    expected_alias = RUNS['S02_E0_C2']
    alias_ok = (alias['source'] == expected_alias and
                sha(PROJECT/expected_alias/'metrics.json') == alias['metrics_sha256'] and
                sha(PROJECT/expected_alias/'config.json') == alias['config_sha256'] and
                sha(PROJECT/expected_alias/'raw/index.json') == alias['raw_sha256'])
    if not alias_ok:
        raise RuntimeError('B00 alias identity is inconsistent')
    save_new(OUT/'input_inventory.json', dict(files=files, digest=digest_map(files),
             source_identity_mismatches=mismatches, B00=dict(alias_of='S02_E0_C2', hashes_match=True,
             independent_sample=False), unique_historical_trajectories=3))
    save_new(OUT/'protected_identity.json', dict(files=protected, digest=digest_map(protected)))
    doc = dict(schema='S03R0_preregistration_v1', stage='G0', baseline_commit=BASELINE,
        branch='exp/s03r0-baseline-audit', created_epoch=time.time(), environment=env,
        master_plan_sha256=sha(PROJECT/'MASTER_EXECUTION_PLAN.md'),
        master_plan_status='FROZEN_CANDIDATE_V1_NOT_OWNER_RATIFIED',
        experiment_plan_sha256=sha(OUT/'EXPERIMENT_PLAN.md'),
        input_inventory_sha256=sha(OUT/'input_inventory.json'),
        protected_identity_sha256=sha(OUT/'protected_identity.json'),
        capture_limits_si=CAPTURE_LIMITS, capture_hold_s=.04, g5_nominal_limits=G5,
        budget=dict(max_physics_steps=400000, max_cpu_s=7200, max_wall_s=14400,
                    historical_replays=3, zero_control_calibrations=4,
                    calibration_replays=4, new_closed_loop_tasks=0, planning_candidates=0,
                    max_implementation_versions=2, implementation_retry_per_item=1),
        calibration_cases=['nominal_free', 'H1_free', 'nominal_welded', 'H1_welded'],
        calibration_sigma='RMS norm of momentum minus initial momentum, without demeaning/detrending',
        calibration_scope='four declared cases; deterministic error scale, not statistical noise',
        next_stage_started=False)
    save_new(OUT/'registration.json', doc)
    print(json.dumps(dict(registered=True, unique_sources=3, B00_alias=True,
                         identity_mismatch_counts={k: len(v) for k,v in mismatches.items()})))
    return doc


def verify_registration():
    reg = read_json(OUT/'registration.json')
    current_environment = check_environment()
    if current_environment != reg['environment']:
        raise RuntimeError('Registered interpreter/package-path environment changed')
    for rel, h in [('MASTER_EXECUTION_PLAN.md', reg['master_plan_sha256']),
                   ('output/fpmfc/system_capture/S03R0/EXPERIMENT_PLAN.md', reg['experiment_plan_sha256']),
                   ('output/fpmfc/system_capture/S03R0/input_inventory.json', reg['input_inventory_sha256']),
                   ('output/fpmfc/system_capture/S03R0/protected_identity.json', reg['protected_identity_sha256'])]:
        if sha(PROJECT/rel) != h:
            raise RuntimeError('Frozen plan changed: ' + rel)
    return reg


def audit_identity():
    paths = list((PROJECT/'v6_mujoco/mission_audit').glob('*.py'))
    paths += list((PROJECT/'tests').glob('test_s03r0*.py'))
    paths += [PROJECT/'tools/run_s03r0.ps1']
    files = {p.relative_to(PROJECT).as_posix(): sha(p) for p in sorted(paths)}
    return dict(files=files, composite_sha256=digest_map(files))


def freeze():
    verify_registration()
    doc = audit_identity()
    tests = read_json(OUT/'tests/final_preflight/result.json')
    if not tests['passed'] or tests['identity'] != doc:
        raise RuntimeError('Current source identity requires passing final preflight')
    for rel in doc['files']:
        dest = OUT/'versions/V1'/rel
        dest.parent.mkdir(parents=True,exist_ok=True)
        with dest.open('xb') as f:f.write((PROJECT/rel).read_bytes())
    save_new(OUT/'implementation_V1.json', doc)
    return doc


def verify_implementation():
    saved = read_json(OUT/'implementation_V1.json')
    if audit_identity() != saved:
        raise RuntimeError('Frozen observer file set or source bytes changed')
    return saved


def verify_inputs(name=None):
    verify_registration()
    files = read_json(OUT/'input_inventory.json')['files']
    if name is not None:
        prefix = RUNS[name] + '/'
        files = {k:v for k,v in files.items() if k.startswith(prefix)}
    bad = [rel for rel,h in files.items() if not (PROJECT/rel).is_file() or sha(PROJECT/rel) != h]
    if bad:
        raise RuntimeError('Input changed: '+repr(bad))
    return True


class Operation:
    """Serial receipt per operation, written even for exceptions; no silent retries."""
    def __init__(self, name, expected_steps=0):
        self.name, self.expected = name, expected_steps
        self.steps = 0
        self.result = {}

    def __enter__(self):
        self.reg = verify_registration()
        budget = self.reg['budget']
        done = [read_json(p) for p in (OUT/'receipts').glob('*.json')] if (OUT/'receipts').exists() else []
        self.used_steps = sum(r['physics_steps'] for r in done)
        self.used_cpu = sum(r['cpu_s'] for r in done)
        if (OUT/'receipts'/f'{self.name}.json').exists():
            raise FileExistsError('Operation already recorded: '+self.name)
        if self.used_steps+self.expected > budget['max_physics_steps'] or self.used_cpu >= budget['max_cpu_s']:
            raise RuntimeError('INCOMPLETE_BUDGET')
        if time.time()-self.reg['created_epoch'] > budget['max_wall_s']:
            raise RuntimeError('INCOMPLETE_WALL_BUDGET')
        self.lock = OUT/'operation.lock'
        self.fd = os.open(self.lock, os.O_WRONLY | os.O_CREAT | os.O_EXCL)
        os.write(self.fd, str(os.getpid()).encode()); os.close(self.fd)
        self.start, self.cpu = time.time(), time.process_time()
        return self

    def tick(self, steps=1):
        self.steps += steps
        b = self.reg['budget']
        if self.steps+self.used_steps > b['max_physics_steps'] or time.process_time()-self.cpu+self.used_cpu > b['max_cpu_s']:
            raise RuntimeError('INCOMPLETE_BUDGET')
        if time.time()-self.reg['created_epoch'] > b['max_wall_s']:
            raise RuntimeError('INCOMPLETE_WALL_BUDGET')

    def __exit__(self, typ, value, tb):
        doc = dict(name=self.name, status='PASS' if typ is None else 'FAIL',
                   physics_steps=self.steps, cpu_s=time.process_time()-self.cpu,
                   wall_s=time.time()-self.start, started_epoch=self.start, result=self.result)
        if typ is not None:
            doc['error'] = ''.join(traceback.format_exception(typ, value, tb))
        save_new(OUT/'receipts'/f'{self.name}.json', doc)
        # This is this operation's own lock, never an arbitrary computed target.
        if self.lock.resolve() != (OUT/'operation.lock').resolve():
            raise RuntimeError('lock path mismatch')
        self.lock.unlink()
        return False
