import unittest

from gate_policy import GatePolicy


class GatePolicyTests(unittest.TestCase):
    def setUp(self):
        self.policy = GatePolicy(source_timeout=1.0, costmap_timeout=1.0)
        self.wall = 10.0
        self.ros = 100.0
        self.stamp = 99.9

    def scan(self, step=0.1):
        self.wall += step
        self.ros += step
        self.stamp += step
        return self.policy.observe_scan(self.stamp, self.ros, self.wall)

    def test_costmap_must_be_ready_before_scans_count(self):
        self.scan(); self.scan(); self.scan()
        self.assertEqual(self.policy.healthy_scan_streak, 0)
        self.assertFalse(self.policy.evaluate(self.ros, self.wall)["navigation_permitted"])
        self.policy.observe_costmap(self.wall)
        self.assertEqual(self.scan()["healthy_scan_streak"], 1)
        self.assertEqual(self.scan()["healthy_scan_streak"], 2)
        self.assertTrue(self.scan()["healthy_scan_streak"] >= 3)
        self.assertTrue(self.policy.evaluate(self.ros, self.wall)["navigation_permitted"])

    def test_costmap_loss_closes_gate_and_resets_recovery(self):
        self.policy.observe_costmap(self.wall)
        self.scan(); self.scan(); self.scan()
        self.assertTrue(self.policy.evaluate(self.ros, self.wall)["navigation_permitted"])
        self.wall += 1.01
        lost = self.policy.evaluate(self.ros, self.wall)
        self.assertFalse(lost["local_costmap_ready"])
        self.assertFalse(lost["navigation_permitted"])
        self.assertEqual(lost["healthy_scan_streak"], 0)
        self.policy.observe_costmap(self.wall)
        self.assertEqual(self.scan()["healthy_scan_streak"], 1)
        self.assertEqual(self.scan()["healthy_scan_streak"], 2)
        self.assertFalse(self.policy.evaluate(self.ros, self.wall)["navigation_permitted"])
        self.assertEqual(self.scan()["healthy_scan_streak"], 3)
        self.assertTrue(self.policy.evaluate(self.ros, self.wall)["navigation_permitted"])

    def test_stale_or_regressing_scan_resets_streak(self):
        self.policy.observe_costmap(self.wall)
        self.scan(); self.scan(); self.scan()
        self.assertTrue(self.policy.evaluate(self.ros, self.wall)["navigation_permitted"])
        bad = self.policy.observe_scan(self.stamp - 0.2, self.ros, self.wall + 0.1)
        self.assertFalse(bad["timestamp_increasing"])
        self.assertEqual(bad["healthy_scan_streak"], 0)
        self.assertEqual(self.policy.timestamp_regression_count, 1)
        self.assertEqual(self.scan()["healthy_scan_streak"], 1)
        stale = self.policy.observe_scan(self.ros - 2.0, self.ros, self.wall + 0.1)
        self.assertFalse(stale["scan_fresh"])
        self.assertEqual(stale["healthy_scan_streak"], 0)

    def test_recovery_after_regression_waits_for_high_water_timestamp(self):
        self.policy.observe_costmap(self.wall)
        self.scan(); self.scan(); self.scan()
        high_water = self.stamp
        regressed = self.policy.observe_scan(high_water - 0.2, self.ros, self.wall + 0.1)
        self.assertFalse(regressed["timestamp_increasing"])
        self.assertEqual(regressed["healthy_scan_streak"], 0)
        below_high_water = self.policy.observe_scan(high_water - 0.1, self.ros + 0.1, self.wall + 0.2)
        self.assertFalse(below_high_water["timestamp_increasing"])
        self.assertEqual(below_high_water["healthy_scan_streak"], 0)
        above_high_water = self.policy.observe_scan(high_water + 0.1, self.ros + 0.2, self.wall + 0.3)
        self.assertTrue(above_high_water["timestamp_increasing"])
        self.assertEqual(above_high_water["healthy_scan_streak"], 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
