import unittest
from safe_improvement.state_order import RecoveryOrdering


class OrderingTests(unittest.TestCase):
    def test_stale_startup_cannot_replace_newer_recovering_state(self):
        order=RecoveryOrdering()
        self.assertTrue(order.accept({'time_sec':6.1,'state':'RECOVERING'}))
        self.assertFalse(order.accept({'time_sec':6.,'state':'STARTUP'}))
        self.assertFalse(order.accept({'time_sec':6.1,'state':'STARTUP'}))
        self.assertTrue(order.accept({'time_sec':6.2,'state':'RECOVERING'}))
        self.assertFalse(order.accept({'time_sec':float('nan')}))
        self.assertFalse(order.accept({'state':'NORMAL'}))
