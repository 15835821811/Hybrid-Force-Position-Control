"""Public-packet controller extensions and truth-side target perturbations for Step 2."""
from dataclasses import replace

from common import LAYOUT, np, mujoco, load
from scipy.spatial.transform import Rotation
from v6_mujoco.adaptive_capture.sensors import SensorFrontend
from v6_mujoco.dual_chain.control import damped_inverse
from v6_mujoco.symmetric_dual.home_layout import open_at_home
from v6_mujoco.symmetric_dual.policy import HomeApproachController, Policy
from v6_mujoco.symmetric_dual.sensing import Frontend

def blend(u):
    u = float(np.clip(u,0.,1.))
    return u**3*(10.-15.*u+6.*u*u)

class HomeIntervention(HomeApproachController):
    """Change only the selected second port's normal velocity reference in the full controller."""
    def __init__(self, plant, config):
        self.relief = config["relief"] if config["enable_second_latch_preload_relief"] else None
        self.variant = config["controller_variant"]
        super().__init__(plant,config["gap_m"],shape_enabled=self.variant!="no_shape_opt",
                         force_enabled=self.variant!="no_force_compliance",shape_coordinate="geometric",
                         approach_start_s=config["alignment_s"],first_port=config["first_port"],
                         approach_seconds=config["approach_s"],port_stagger_s=config["stagger_s"],
                         initial_joints=plant.data.qpos[plant.qj])
        self.relief_start = None
        self.normal_reference = None
        self.relief_value = (0.,0.,0.,0.,0.)

    def desired_velocity(self, d, ports, loads, M):
        self.normal_reference = None
        self.relief_value = (0.,0.,0.,0.,0.)
        first = self.first_port
        second = 1-first
        captured = d.eq_active[self.plant.welds]
        # The unmodified eligibility/confirmation clock starts this contact episode.
        if self.relief is None or not captured[first] or captured[second] or not loads["contacts"][second]:
            self.relief_start = None
        elif self.variant!="single_arm_same_plant":
            if self.relief_start is None and self.confirmation[second].start is not None:
                self.relief_start = self.confirmation[second].start
            if self.relief_start is not None:
                settings = self.relief
                port = ports[second]
                normal = port.target_R[:,2]
                gap = float(normal@port.p_error)
                speed = float(normal@port.relative_twist[:3])
                force = float(loads["normal_N"][second])
                authority = blend((d.time-self.relief_start)/settings["ramp_s"])
                authority *= blend((force-settings["low_force_guard_N"])/(
                    settings["full_authority_force_N"]-settings["low_force_guard_N"]))
                desired = settings["normal_position_gain_per_s"]*(gap-settings["normal_gap_reference_m"])
                desired -= settings["normal_velocity_damping"]*speed
                upper = settings["normal_speed_limit_m_s"]
                desired = float(np.clip(desired,-upper,upper))
                self.normal_reference = second,normal,authority,desired
                self.relief_value = (authority,gap,speed,force,desired)
        return super().desired_velocity(d,ports,loads,M)

    def joint_velocity(self, d, G, drift, desired):
        if self.normal_reference is not None:
            second,normal,authority,velocity = self.normal_reference
            row = slice(6*second,6*second+3)
            desired = desired.copy()
            desired[row] += authority*(velocity-normal@desired[row])*normal
        if self.variant!="single_arm_same_plant":
            return super().joint_velocity(d,G,drift,desired)

        # Reuse the existing primary port task and DLS/free-base map on the active seven-joint interface.
        first = self.first_port
        rows = slice(first*6,(first+1)*6)
        j = slice(first*7,(first+1)*7)
        stowed = slice((1-first)*7,(2-first)*7)
        dq = np.zeros(14)
        dq[stowed] = 1.2*(self.initial_joints[stowed]-d.qpos[self.plant.qj[stowed]])
        task = G[rows]
        dq[j] = damped_inverse(task[:,j],.001)@(desired[rows]-drift[rows]-task[:,stowed]@dq[stowed])
        return np.clip(dq,-self.plant.speed,self.plant.speed)

    def nominal_weld_request(self,d,ports,loads,margins=None):
        if self.variant=="single_arm_same_plant" and d.eq_active[self.plant.welds[self.first_port]]:
            return None
        return super().nominal_weld_request(d,ports,loads,margins)

class Step2Policy(Policy):
    def __init__(self,xml,home,config):
        assert config["sensing"]=="public" and not any(key.startswith("truth_") for key in config)
        super().__init__(xml,home,config)
        self.app = HomeIntervention(self.plant,config)

    def decide(self, packet):
        assert packet.ideal_pose is None and packet.ideal_velocity is None
        self.app.relief_value = (0.,0.,0.,0.,0.)
        return super().decide(packet)

class GyroPoseFrontend(SensorFrontend):
    """Propagate white gyro-rate error over one acquisition interval in the public pose sensor."""
    def pose_measurements(self,d,body):
        values = super().pose_measurements(d,body)
        sigma = self.cfg["angular_rate_sigma_rad_s"]
        period = self.cfg["pose_period_s"]
        if not sigma:
            return values
        corrected=[]
        for pose in values:
            sample=round(pose.stamp/period)
            rate_error_W = sigma*self.noise(sample,5,3)
            covariance = pose.covariance.copy()
            covariance[3:,3:] += np.eye(3)*(period*sigma)**2
            corrected.append(replace(pose,rotation=Rotation.from_rotvec(period*rate_error_W).as_matrix()@pose.rotation,
                                     covariance=covariance))
        return tuple(corrected)

class Step2Frontend(Frontend):
    def __init__(self,config,*,public):
        assert public
        super().__init__(config,public=True)
        self.sensor = GyroPoseFrontend(config)

def truth_plant(xml,cfg):
    """Overlay only the declared truth parameters at t=0 on the hash-locked scene."""
    initial = load(LAYOUT)["initial"]
    p = open_at_home(xml,initial["target_linear_velocity_W_m_s"],initial["target_omega_body_rad_s"])
    m,d,b = p.model,p.data,p.target
    q0,v0 = d.qpos.copy(),d.qvel.copy()
    q0[p.tq[:3]] += cfg["truth_position_offset_W_m"]
    rotate = Rotation.from_rotvec(cfg["truth_rotation_offset_W_rad"])
    if np.any(cfg["truth_rotation_offset_W_rad"]):
        q0[p.tq[3:]] = np.roll((rotate*Rotation.from_quat(q0[p.tq[3:]][[1,2,3,0]])).as_quat(),1)
    v0[p.tv[:3]] = cfg["target_linear_velocity_W_m_s"]
    v0[p.tv[3:]] = cfg["target_omega_body_rad_s"]
    factor,diag,offset = cfg["truth_mass_factor"],cfg["truth_inertia_factor"],cfg["truth_com_offset_m"]
    if factor!=1. or not np.all(np.asarray(diag)==1.) or np.any(offset):
        m.body_mass[b] *= factor
        m.body_inertia[b] *= diag
        m.body_ipos[b] += offset
        values = m.body_inertia[b]
        assert m.body_mass[b]>0. and np.all(values>0.) and 2*max(values)<sum(values)
        mujoco.mj_setConst(m,d)
    d.qpos[:],d.qvel[:] = q0,v0
    mujoco.mj_forward(m,d)
    p.check_boundary()
    assert d.time==0.
    return p
