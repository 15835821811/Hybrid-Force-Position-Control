"""Check the production support-face row against the five archived R01 failures."""

import copy
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.optimize import linprog

from tools.g1_e1_common import R01
from v6_mujoco.full_chain.book import HIST, OUT, load, operation, sha, write
from v6_mujoco.full_chain.face_support import PAD_SHELL
from v6_mujoco.feasible_capture.controller_adapter import FeasibleController
from v6_mujoco.model import body_id
from v6_mujoco.geometry_capture.design import planning_minimum


def feasible(A, lo, hi, tol):
    i,j = np.isfinite(lo), np.isfinite(hi)
    return bool(linprog(np.zeros(A.shape[1]), A_ub=np.vstack((-A[i],A[j])),
                 b_ub=np.r_[-lo[i]+tol,hi[j]+tol],bounds=[(None,None)]*A.shape[1],method="highs").success)


def check():
    cfg=load(R01/"config.json")
    mission=dict(cfg["mission"],pad_face_support=True)
    assert mission["online_physical_interface"]
    data_path=HIST/"r01_failed_candidate_matrices.npz"
    nodes=load(HIST/"r01_capture_transition_diagnosis.json")["forecasts"]
    results=[]
    with operation("001_support_face_minimal_regression","diagnostic"):
        ctrl=FeasibleController(cfg["prior"],mission)
        pred=ctrl.predictor
        m,h=pred.m,pred.qp
        face=h.face_support
        pair=next(p for p in h.pairs if p.name==PAD_SHELL)
        assert ctrl.hqp.face_support is not None and face is not None
        assert planning_minimum(pair)==-.002 and pair.category=="intended_surface"
        with np.load(data_path,allow_pickle=False) as archive:
            for i, node in enumerate(nodes):
                tag=f"contact_mode_{i}_10_"
                original=archive[tag+"integration_state"]
                A,lo,hi=(archive[tag+key] for key in ("A","l","u"))
                record=node["first_failed"]
                row=record["primary_worst_row"]["row"]
                tol=record["feasibility_tolerance"]
                d=mujoco.MjData(m)
                mujoco.mj_setState(m,d,original,mujoco.mjtState.mjSTATE_INTEGRATION)
                mujoco.mj_forward(m,d)
                distance,gradient=face.evaluate(d,pair)
                assert .0>distance>-.002 and not feasible(A,lo,hi,tol)
                finite=np.empty(m.nv)
                eps=1e-8
                for k,tangent in enumerate(np.eye(m.nv)):
                    values=[]
                    for sign in (-1,1):
                        probe=copy.copy(d)
                        mujoco.mj_integratePos(m,probe.qpos,tangent,sign*eps)
                        mujoco.mj_kinematics(m,probe)
                        values.append(face.evaluate(probe,pair)[0])
                    finite[k]=(values[1]-values[0])/(2*eps)
                error=np.max(abs(finite-gradient))
                assert error<1e-7, error
                h.margin_estimate=SimpleNamespace(R=d.xmat[body_id(m,"tumbling_target")].reshape(3,3),
                                                  covariance=archive[tag+"forecast_P"])
                mapping,_=h.reaction_velocity_map(d)
                cleared,bound,_=h._clearance_constraints(d,mapping)
                assert h.last_geometry[row]["pair"]==PAD_SHELL
                unchanged=np.arange(len(cleared))!=row
                np.testing.assert_allclose(cleared[unchanged],A[:len(cleared)][unchanged],atol=1e-12,rtol=0)
                np.testing.assert_allclose(bound[unchanged],lo[:len(cleared)][unchanged],atol=1e-12,rtol=0)
                assert h.clearance_distance(d,pair)==distance
                updated_A,updated_lo=A.copy(),lo.copy()
                updated_A[row],updated_lo[row]=cleared[row],bound[row]
                assert feasible(updated_A,updated_lo,hi,tol)
                results.append(dict(fraction=node["summary"]["fraction"],time_s=record["time_s"],row=row,
                    old_QP_feasible=False,new_QP_feasible=True,exact_other_rows=bool(np.array_equal(
                        A[:len(cleared)][unchanged],cleared[unchanged])),gap_m=distance,
                    gradient_FD_max_error=error,new_lower_m_s=bound[row],drift_m_s=h.last_geometry[row]["drift"],
                    margin_m=h.last_geometry[row]["margin_m"],projected_row=cleared[row]))
        shifted=copy.copy(d)
        jid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,"target_free_joint")
        address=m.jnt_qposadr[jid]
        shifted.qpos[address:address+3]+=.30*d.geom_xmat[pair.geom_b].reshape(3,3)[:,0]
        mujoco.mj_kinematics(m,shifted)
        assert face.evaluate(shifted,pair) is None
        from v6_mujoco.collision import signed_distance
        assert h.clearance_distance(shifted,pair)==signed_distance(m,shifted,pair)
        write(OUT/"support_face_regression.json",dict(status="PASS",cases=results,saved_nodes_sha256=sha(data_path),
            full_coordinate_fd=True,edge_uses_native_collision=True,physical_steps=0))
    print("Five archived R01 rows: analytic gradient and same-limit linear feasibility verified",flush=True)


if __name__=="__main__":
    check()
