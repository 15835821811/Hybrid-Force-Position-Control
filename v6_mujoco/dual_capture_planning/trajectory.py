"""C2 target-frame approach and dual-arm swivel references."""

from dataclasses import asdict, dataclass
from math import isfinite

from v6_mujoco.dual_opt_capture.plan import quintic


# Search coordinates only. The original engine enforces physical limits.
BOUNDS = (
    (1.86, 2.14), (1.44, 1.93), (0., .08), (-.10, .10),
    (-.045, .045), (-.095, .095), (-.045, .045), (-.095, .095),
    (-.002, .002), (-.12, .12),
)


def smooth_basis(time, duration):
    """Quintic and sixth-degree bump with physical-time derivatives."""
    s = min(1., max(0., time / duration))
    z = s * (1. - s)
    return quintic(s), 30. * s**2 * (1. - s)**2 / duration, 64. * z**3, (
        192. * z**2 * (1. - 2. * s) / duration)


@dataclass(frozen=True)
class CaptureReference:
    alignment_s: float = 2.
    approach_s: float = 1.7
    wait_s: float = 0.
    stagger_s: float = 0.
    left_shape_mid_rad: float = 0.
    left_shape_end_rad: float = 0.
    right_shape_mid_rad: float = 0.
    right_shape_end_rad: float = -.05
    lateral_m: float = 0.
    progress_warp: float = 0.

    def __post_init__(self):
        for (name, value), (lower, upper) in zip(asdict(self).items(), BOUNDS):
            if not isfinite(value) or not lower <= value <= upper:
                raise ValueError(f"{name} outside registered search range")
        for port in (0, 1):
            if not 3.5 <= self.terminal_s(port) <= 4.:
                raise ValueError("Port seek reference outside [3.5, 4.0] s")

    def duration(self, port):
        return self.approach_s + (port - .5) * self.stagger_s

    def terminal_s(self, port):
        return self.alignment_s + self.duration(port) + self.wait_s

    def approach_reference(self, port, time, standoff, waiting_gap):
        """Gap, signed closing speed, tangent offset and tangent offset rate."""
        q, dq, b, db = smooth_basis(time - self.alignment_s, self.duration(port))
        travel = standoff - waiting_gap
        progress = q + self.progress_warp * b
        rate = dq + self.progress_warp * db
        return (standoff - travel * progress, travel * rate,
                self.lateral_m * b, self.lateral_m * db)

    def arm_reference(self, port, time):
        if port == 0:
            mid, end = self.left_shape_mid_rad, self.left_shape_end_rad
        else:
            mid, end = self.right_shape_mid_rad, self.right_shape_end_rad
        q, dq, b, db = smooth_basis(time, self.terminal_s(port))
        return q * end + b * mid, dq * end + db * mid
