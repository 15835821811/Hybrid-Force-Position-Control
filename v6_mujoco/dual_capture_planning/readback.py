"""Read and reconstruct independent analysis states from a committed physical journal."""

from pathlib import Path

import mujoco
import numpy as np

from v6_mujoco.dual_opt_capture import evaluate as physical
from v6_mujoco.dual_opt_capture.run import receipt


def load_run(directory):
    path = Path(directory)
    result = receipt(path / "result.json")
    folder = path / "runs/capture"
    config = physical.load_json(folder / "config.json")
    model = folder / "model.xml"
    index = folder / "raw/index.json"
    effective = folder / "effective_model.xml"
    actual_model = effective if effective.is_file() else model
    if (physical.sha(index) != result["raw_index_sha256"] or physical.sha(model) != physical.MODEL_SHA
            or physical.sha(actual_model) != config["model_id"]):
        raise ValueError("Physical journal index or scene checksum mismatch")
    return result, config, model.read_bytes().decode("utf-8"), physical.read(index.parent)


class AnalysisState:
    """Owns an isolated model and state; never enters a running simulation."""

    def __init__(self, plant):
        self.plant = plant
        model = plant.model
        self.data = mujoco.MjData(model)
        self.type = model.geom_contype[plant.pads].copy()
        self.affinity = model.geom_conaffinity[plant.pads].copy()

    def sample(self, trace, tick):
        plant, data = self.plant, self.data
        data.time = trace["time_s"][tick]
        data.qpos[:] = trace["qpos"][tick]
        data.qvel[:] = trace["qvel"][tick]
        data.ctrl[:] = trace["ctrl_nm"][tick]
        data.eq_active[:] = trace["eq_active"][tick]
        data.qacc_warmstart[:] = 0.
        active = data.eq_active[plant.welds].astype(bool)
        plant.model.geom_contype[plant.pads] = np.where(active, 0, self.type)
        plant.model.geom_conaffinity[plant.pads] = np.where(active, 0, self.affinity)
        mujoco.mj_forward(plant.model, data)
        return data
