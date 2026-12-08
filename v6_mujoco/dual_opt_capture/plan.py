"""Immutable reference inputs for one dual-arm capture, with no plant truth."""
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

BASELINE = "d9f5f1db08153aa3d6bee76ae90871a4cbb8b0ca"
MODEL_SHA = "8b53775eaef6f3beed08cd15f8d820e74ef53725c5117f5cd70d275c85c2b270"
LAYOUT_SHA = "51cb90a10a90b94dd28f89b6328d238ccde34d962374dcc69e57be1fb79715fa"
ORDERS = ("LEFT_FIRST", "RIGHT_FIRST")
TIME_BOUNDS = ((1.45, 2.05), (0.08, 0.28))
DEFAULT_SHAPE_BOUNDS = ((-.15, .15),) * 4
PLANNER_VERSION = "fixed-batch-lhs-local-v1"


def quintic(s):
    return s**3 * (10. + s * (-15. + 6. * s))


def wrap_angle(angle):
    return (angle + math.pi) % (2. * math.pi) - math.pi


@dataclass(frozen=True)
class Plan:
    mode_order: str = "LEFT_FIRST"
    approach_duration_s: float = 1.7
    port_stagger_s: float = .16
    left_shape_coefficients: tuple = (0., 0.)
    right_shape_coefficients: tuple = (0., 0.)
    optimizer_seed: int = 1
    search_bounds_id: str = "initial-0p15-v1"
    schema_version: int = 1
    baseline_commit: str = BASELINE
    scene_identity: str = MODEL_SHA + ":" + LAYOUT_SHA
    alignment_s: float = 2.
    shape_parameterization: str = "two-quintic-references-v1"
    contact_reference_parameters: tuple = ()
    postcapture_policy_id: str = "step2-relative-v1"
    planning_sensor_contract: str = "L01-public-v1"
    objective_definition_id: str = "common6-cap2-blcs-v1"
    planning_protocol: str = "nominal-fixed-offline"
    planner_version: str = PLANNER_VERSION

    def __post_init__(self):
        for key in ("left_shape_coefficients", "right_shape_coefficients", "contact_reference_parameters"):
            object.__setattr__(self, key, tuple(getattr(self, key)))
        default = type(self).__dataclass_fields__
        fixed = ("schema_version", "baseline_commit", "scene_identity", "alignment_s",
                 "shape_parameterization", "contact_reference_parameters", "postcapture_policy_id",
                 "planning_sensor_contract", "objective_definition_id", "planning_protocol", "planner_version")
        if any(getattr(self, key) != default[key].default for key in fixed):
            raise ValueError("Plan changes the frozen scene, controller, or protocol")
        if self.mode_order not in ORDERS:
            raise ValueError("Unknown latch order")
        if type(self.optimizer_seed) is not int or self.optimizer_seed < 1:
            raise ValueError("Invalid optimizer seed")
        for value, (lower, upper) in zip(self.vector[:2], TIME_BOUNDS):
            if type(value) not in (float, int) or not lower <= value <= upper:
                raise ValueError("Invalid reference timing")
        for port, coeff in enumerate(self.coefficients):
            if len(coeff) != 2 or any(type(x) not in (float, int) or not -.30 <= x <= .30 for x in coeff):
                raise ValueError("Invalid arm-shape coefficients")
            # Conservative analytic bounds on the sum of the two basis functions.
            if sum(map(abs, coeff)) > .60 or (3.435*abs(coeff[0]) + 1.875*abs(coeff[1])) / self.duration(port) > .5:
                raise ValueError("Combined reference excursion or rate exceeds its guard")

    @property
    def first_port(self):
        return ORDERS.index(self.mode_order)

    @property
    def coefficients(self):
        return self.left_shape_coefficients, self.right_shape_coefficients

    @property
    def vector(self):
        return (self.approach_duration_s, self.port_stagger_s,
                *self.left_shape_coefficients, *self.right_shape_coefficients)

    def duration(self, port):
        return self.alignment_s + self.approach_duration_s + self.port_stagger_s * (port != self.first_port)

    def reference(self, port, time_s):
        """Return angle offset and analytic rate in the existing geometric coordinate."""
        duration = self.duration(port)
        s = min(1., max(0., time_s / duration))
        a1, a2 = self.coefficients[port]
        z = s * (1. - s)
        angle = 64. * a1 * z**3 + a2 * quintic(s)
        rate = (192. * a1 * z**2 * (1. - 2. * s) + 30. * a2 * z**2) / duration
        return angle, rate

    def physical_parameters(self):
        return dict(mode_order=self.mode_order, reference=self.vector,
                    shape_parameterization=self.shape_parameterization,
                    contact_reference_parameters=self.contact_reference_parameters,
                    postcapture_policy_id=self.postcapture_policy_id)

    @classmethod
    def from_vector(cls, order, vector, **metadata):
        if len(vector) != 6:
            raise ValueError("Expected two timing and four shape parameters")
        ta, stagger, *shape = map(float, vector)
        return cls(order, ta, stagger, tuple(shape[:2]), tuple(shape[2:]), **metadata)

    @classmethod
    def read(cls, path):
        return cls(**json.loads(Path(path).read_text(encoding="utf-8-sig")))

    def as_dict(self):
        return asdict(self)
