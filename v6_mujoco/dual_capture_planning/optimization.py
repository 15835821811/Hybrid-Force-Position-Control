"""Deterministic design followed by a bounded two-direction pattern search."""

from dataclasses import asdict, replace

import numpy as np
from scipy.stats import qmc

from .objective import method_axes, nondominated
from .trajectory import BOUNDS, CaptureReference


ANCHOR = CaptureReference()
WIDTHS = np.array([.08, .08, .024, .036, .025, .040, .025, .035, .0008, .075])


def bounded_reference(vector):
    limits = np.array(BOUNDS)
    value = np.clip(np.asarray(vector, dtype=float), limits[:, 0], limits[:, 1])
    end_padding = value[0] + value[2]
    half_stagger = .5 * abs(value[3])
    value[1] = np.clip(value[1], max(BOUNDS[1][0], 3.50001 - end_padding + half_stagger),
                       min(BOUNDS[1][1], 3.99999 - end_padding - half_stagger))
    return CaptureReference(*map(float, value))


def design(seed):
    fixed = [
        ANCHOR,
        replace(ANCHOR, alignment_s=1.93, approach_s=1.77),
        replace(ANCHOR, approach_s=1.622),
        replace(ANCHOR, approach_s=1.778),
        replace(ANCHOR, stagger_s=.034),
        replace(ANCHOR, stagger_s=-.034),
        replace(ANCHOR, left_shape_end_rad=-.035, right_shape_end_rad=-.020),
        replace(ANCHOR, left_shape_end_rad=.040, right_shape_end_rad=-.070),
        replace(ANCHOR, approach_s=1.676, wait_s=.024, lateral_m=.0006),
    ]
    center = np.array(list(asdict(ANCHOR).values()))
    latin = 2. * qmc.LatinHypercube(d=len(center), seed=seed).random(n=4) - 1.
    return fixed + [bounded_reference(center + WIDTHS*direction) for direction in latin]


def rank(rows, method):
    return sorted(rows, key=lambda row: (row["objective"]["scores"][method], row["job"]["id"]))


def representative(rows, method):
    if not rows:
        raise ValueError(f"No qualified search point for {method}")
    front = nondominated(rows, lambda row: method_axes(method, row["objective"]))
    return rank(front, method)[0]


def poll(center, round_index, seed):
    """Two-sided continuous poll in timing and shape coordinates."""
    origin = np.array(list(asdict(center).values()))
    rng = np.random.default_rng(seed + round_index)
    steps = np.zeros(10)
    if round_index == 0:
        steps[:4] = np.array([.033, .051, .016, .022]) * rng.choice([-1., 1.], 4)
    else:
        steps[4:] = np.array([.015, .018, .015, .018, .00036, .037]) * rng.choice([-1., 1.], 6)
    return [bounded_reference(origin + steps), bounded_reference(origin - steps)]
