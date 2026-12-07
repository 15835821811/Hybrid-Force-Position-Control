"""Frozen cases and serialized perturbations. Nothing here depends on experiment outcomes."""
from copy import deepcopy

from common import ARCHIVE, LAYOUT, np, load, payload_sha

L01 = "L01_nominal20_loadfix"
L02 = "L02_public2ms20_loadfix"
L03 = "L03_nominal20_rightfirst_loadfix"
A02 = "A02_no_preload_relief"
A03 = "A03_no_shape_opt"
A04 = "A04_no_symmetric_or_single_arm"
A05 = "A05_no_force_compliance"
LONG = "R_long60_worst_pass"
L_CASES = (L01,L02,L03)
A_CASES = (A02,A03,A04,A05)
PRESSURE = (
    "R01_delay_10ms","R02_delay_20ms","R03_delay_50ms",
    "R04_noise_delay10ms","R05_noise_delay20ms",
    "R06_inertia_plus25","R07_inertia_minus25","R08_com_offset_inertia",
)
BLIND = tuple(f"BT{i:02d}" for i in range(1,11))
SEED = 40761207
DISTRIBUTION = dict(position_offset_m=[.005,.005,.005], rotation_vector_abs_deg=[1.,1.,1.],
                    angular_velocity_offset_rad_s=[.012,.012,.009],
                    linear_velocity_offset_m_s=[.0005,.0005,.0005], mass_and_inertia_factor=[.85,1.15])
NOISE = dict(position_sigma_m=2.e-6,rotation_sigma_rad=8.e-6,angular_rate_sigma_rad_s=2.e-4)
RELIEF = {
    "v1": dict(normal_gap_reference_m=-25.e-6, normal_position_gain_per_s=320.,
               normal_velocity_damping=4.8,ramp_s=.008, normal_speed_limit_m_s=.006,
               low_force_guard_N=.035,full_authority_force_N=.075),
    "v2": dict(normal_gap_reference_m=-22.e-6, normal_position_gain_per_s=415.,
               normal_velocity_damping=5.7,ramp_s=.006, normal_speed_limit_m_s=.007,
               low_force_guard_N=.025,full_authority_force_N=.06),
}

def core_config():
    folder = ARCHIVE/"runs/R01_home079_relative20"
    cfg = load(folder/"config.json")
    keys = ("approach_s","stagger_s","capture_deadline_s","attitude_gain","sensors","estimator",
            "first_port","mode","window","sensing","target_omega_body_rad_s","target_linear_velocity_W_m_s",
            "motion_case","gap_m","home_layout_sha256","alignment_s","config_sha256")
    return {k:cfg[k] for k in keys}

def make_blind():
    rng=np.random.default_rng(SEED)
    rows=[]
    for name in BLIND:
        xyz = rng.uniform(-1.,1.,3)*DISTRIBUTION["position_offset_m"]
        rotation = rng.uniform(-1.,1.,3)*np.deg2rad(DISTRIBUTION["rotation_vector_abs_deg"])
        dv = rng.uniform(-1.,1.,3)*DISTRIBUTION["linear_velocity_offset_m_s"]
        dw = rng.uniform(-1.,1.,3)*DISTRIBUTION["angular_velocity_offset_rad_s"]
        factor = float(rng.uniform(*DISTRIBUTION["mass_and_inertia_factor"]))
        seed = int(rng.integers(100000,2**31-1))
        row = dict(id=name,position_offset_W_m=xyz.tolist(),rotation_vector_offset_W_rad=rotation.tolist(),
                   linear_velocity_offset_W_m_s=dv.tolist(),angular_velocity_offset_body_rad_s=dw.tolist(),
                   truth_mass_factor=factor, truth_inertia_factor=[factor]*3, truth_com_offset_m=[0.]*3,
                   sensor_seed=seed, delay_s=.010, noise=NOISE)
        rows.append(dict(**row,parameters_sha256=payload_sha(row)))
    return dict(seed=SEED,sampler="NumPy Generator PCG64 independent uniform boxes",distribution=DISTRIBUTION,
                order=list(BLIND),cases=rows,ordered_cases_sha256=payload_sha(rows))

def configuration(name,version,blind_manifest,long_source=None):
    if name==LONG:
        assert long_source in PRESSURE+BLIND
        cfg=configuration(long_source,version,blind_manifest)
        cfg.update(case=name,window="relative60_step2",post_latch_s=60.,long_source=long_source)
        return cfg
    cfg=core_config()
    cfg.update(case=name,implementation_version=version,sensing="public",truth_position_offset_W_m=[0.]*3,
               truth_rotation_offset_W_rad=[0.]*3, truth_mass_factor=1.,truth_inertia_factor=[1.]*3,
               truth_com_offset_m=[0.]*3, controller_variant="full",enable_second_latch_preload_relief=True,
               relief=deepcopy(RELIEF[version]),post_latch_s=20.,measurement="public_2ms_reference")
    cfg["sensors"]["angular_rate_sigma_rad_s"]=0.
    if name in (L01,L03,*A_CASES):
        cfg["measurement"]="nominal_public_noise_free_zero_delay"
        cfg["sensors"].update(delay_s=0.,position_sigma_m=0.,rotation_sigma_rad=0.,
                              force_sigma_n=0.,moment_sigma_nm=0.)
        cfg["first_port"]=int(name==L03)
    if name in A_CASES:
        cfg["controller_variant"]={A02:"no_preload_relief",A03:"no_shape_opt",
                                   A04:"single_arm_same_plant",A05:"no_force_compliance"}[name]
        if name==A02:
            cfg["enable_second_latch_preload_relief"]=False
    if name in PRESSURE:
        k=PRESSURE.index(name)
        if k<=4:
            cfg["sensors"]["delay_s"]=(.010,.020,.050,.010,.020)[k]
        if k in (3,4):
            cfg["sensors"].update(NOISE)
        if k in (5,6):
            factor=(1.25,.75)[k-5]
            cfg.update(truth_mass_factor=factor,truth_inertia_factor=[factor]*3)
        if k==7:
            cfg.update(truth_com_offset_m=[.005,-.003,.004],truth_inertia_factor=[1.20,.80,1.20])
            cfg["sensors"]["delay_s"]=.010
        cfg["measurement"]="public_pressure"
    if name in BLIND:
        item = next(v for v in blind_manifest["cases"] if v["id"]==name)
        assert payload_sha({k:v for k,v in item.items() if k!="parameters_sha256"})==item["parameters_sha256"]
        cfg.update(truth_position_offset_W_m=item["position_offset_W_m"],truth_rotation_offset_W_rad=item["rotation_vector_offset_W_rad"],
                   truth_mass_factor=item["truth_mass_factor"],truth_inertia_factor=item["truth_inertia_factor"],
                   truth_com_offset_m=item["truth_com_offset_m"], blind_case_sha256=item["parameters_sha256"])
        cfg["target_linear_velocity_W_m_s"] = (np.array(cfg["target_linear_velocity_W_m_s"])+item["linear_velocity_offset_W_m_s"]).tolist()
        cfg["target_omega_body_rad_s"] = (np.array(cfg["target_omega_body_rad_s"])+item["angular_velocity_offset_body_rad_s"]).tolist()
        cfg["sensors"].update(item["noise"],delay_s=item["delay_s"],seed=item["sensor_seed"])
        cfg["measurement"]="public_blind"
    assert name in L_CASES+A_CASES+PRESSURE+BLIND
    return cfg

def controller_config(cfg):
    """Only model-independent online settings cross from the runner to the policy."""
    keys = ("alignment_s","approach_s","stagger_s","attitude_gain","gap_m","first_port","mode","sensing",
            "estimator","controller_variant","relief","enable_second_latch_preload_relief")
    return {k:deepcopy(cfg[k]) for k in keys}
