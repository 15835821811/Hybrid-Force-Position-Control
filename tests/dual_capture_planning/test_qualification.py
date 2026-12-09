"""Hard feasibility labels distinguish integration completion from task success."""

import unittest

from v6_mujoco.dual_capture_planning.constraints import failure_label, qualified
from v6_mujoco.dual_capture_planning.objective import nondominated


class CampaignQualification(unittest.TestCase):
    def test_completed_integration_can_fail_hold(self):
        trial = dict(status="RELATIVE_HOLD_GATE", stop_status="COMPLETED",
                     physical_pass=False, analysis_error=None)
        self.assertFalse(qualified(trial))
        self.assertEqual(failure_label(trial), "RELATIVE_HOLD_GATE")

    def test_retain_underlying_safety_stop(self):
        trial = dict(status="HARD_LIMIT_VIOLATION", stop_status="JOINT_ACCELERATION_LIMIT",
                     physical_pass=False, analysis_error=None)
        self.assertEqual(failure_label(trial), "JOINT_ACCELERATION_LIMIT")

    def test_pareto_ties_and_uncertain_tradeoffs_remain(self):
        values = [(1., 2.), (2., 1.), (1., 2.), (2., 3.)]
        self.assertEqual(nondominated(values, lambda row: row), values[:3])


if __name__ == "__main__":
    unittest.main()
