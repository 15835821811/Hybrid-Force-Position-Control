"""Optional brake-strength predictions on independent prior/estimated models."""
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
from v6_mujoco.model import body_id,default_model_spec
from v6_mujoco.postgrasp.physics import interface_observation
from .known_model import compile_known,prediction_state,set_measured
from .momentum_regressor import tensor,parameters
from .physical_interface import PHYSICAL_SITE,TARGET_SITE,PhysicalInterface

def put_inertia(m,pi):
    b=body_id(m,'tumbling_target');mass=pi[0];c=pi[1:4]/mass
    Ic=tensor(pi)-mass*((c@c)*np.eye(3)-np.outer(c,c));values,R=np.linalg.eigh(Ic)
    if np.linalg.det(R)<0:R[:,0]*=-1
    q=Rotation.from_matrix(R).as_quat();m.body_mass[b]=mass;m.body_ipos[b]=c;m.body_inertia[b]=values;m.body_iquat[b]=np.r_[q[3],q[:3]]
    mujoco.mj_setConst(m,mujoco.MjData(m))

class BrakeGovernor:
    def __init__(self,prior,damping,solver_tolerance=None,*,physical_interface=False):
        self.physical_interface=physical_interface
        self.models=[compile_known(prior,solver_tolerance,physical_interface=physical_interface) for _ in range(3)];self.damping=damping;self.alpha=1.;self.log=[];self.spec=default_model_spec();self.center=None
        self.tool_site=PHYSICAL_SITE if physical_interface else 'postgrasp_tool_interface'
        self.command_filter=None
        if physical_interface:
            for m,d in self.models:
                PhysicalInterface.from_model(m,d)
        pi=parameters(prior['mass_kg'],prior['com_m'],prior['inertia_com_kg_m2'])
        put_inertia(self.models[1][0],pi*.5);put_inertia(self.models[2][0],pi*2.)
    def choose(self,packet,e,pi):
        if self.center is None or np.max(abs(pi-self.center))>1e-10:put_inertia(self.models[0][0],pi);self.center=pi.copy()
        candidates=sorted(set([min(1.,self.alpha+.04),self.alpha,max(0.,self.alpha-.04)]),reverse=True)
        results=[];chosen=None
        for alpha in candidates:
            safe=True;peak=0.;maxp=0.;maxr=0.;peak_sample=None
            for model_index,(m,d) in enumerate(self.models):
                if self.physical_interface:
                    d=prediction_state(m,packet,e,latched=True)
                else:
                    set_measured(m,d,packet,e);d.eq_active[0]=True
                _,vj=self.spec.joint_addresses(m)
                it=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,self.tool_site)
                ig=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_SITE,TARGET_SITE)
                for step in range(11):
                    command=np.clip(-alpha*self.damping*d.qvel[vj],-self.spec.torque_limits_nm,self.spec.torque_limits_nm)
                    if self.command_filter is not None:
                        command=self.command_filter(d,command)
                        if command is None:
                            safe=False
                            break
                    d.ctrl[:]=command;mujoco.mj_forward(m,d)
                    obs=interface_observation(m,d,'postgrasp_latch',self.tool_site,TARGET_SITE)
                    # Fixed site relation is identity. Euclidean gap / physical rotation.
                    p=np.linalg.norm(d.site_xpos[it]-d.site_xpos[ig]);r=Rotation.from_matrix(d.site_xmat[it].reshape(3,3).T@d.site_xmat[ig].reshape(3,3)).magnitude()
                    if self.physical_interface and (peak_sample is None or obs['load_fraction']>peak):
                        peak_sample=dict(model_index=model_index,step=step,time_s=float(d.time),torque_nm=d.ctrl.tolist(),
                                         force_G_N=obs['force_grasp_n'],moment_G_Nm=obs['moment_grasp_nm'],
                                         weld_power_W=obs['constraint_power_w'])
                    peak=max(peak,obs['load_fraction']);maxp=max(maxp,p);maxr=max(maxr,r)
                    safe &= bool(obs['load_fraction']<=.8 and p<=.0004 and r<=np.deg2rad(.08) and np.all(abs(d.qvel[vj])<=self.spec.velocity_limits_rad_s))
                    if not safe:break
                    if step<10:mujoco.mj_step(m,d)
                if not safe:break
            result={'alpha':alpha,'safe_in_sampled_models':safe,'peak_rho':peak,'translation_m':maxp,'rotation_rad':maxr}
            if self.physical_interface:
                result['peak_sample']=peak_sample
            results.append(result)
            if safe:chosen=alpha;break
        self.log.append({'time':packet.time,'model_pi':pi.tolist(),'predictions':results,'chosen':chosen,'scope':'20 ms finite prior ensemble; no all-uncertainty proof'})
        if chosen is not None:self.alpha=chosen
        return chosen is not None
