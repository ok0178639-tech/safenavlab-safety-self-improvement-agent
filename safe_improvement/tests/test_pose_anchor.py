import math
import unittest
from safe_improvement.pose_anchor import PoseAnchor


class PoseAnchorTests(unittest.TestCase):
    def test_map_and_odometry_axes_are_rotated_before_composing_translation(self):
        anchor=PoseAnchor();anchor.capture((10.,20.,math.pi/2),(3.,4.,0.))
        predicted=anchor.predict((4.,4.,.2))
        self.assertAlmostEqual(predicted[0],10.);self.assertAlmostEqual(predicted[1],21.)
        self.assertAlmostEqual(predicted[2],math.pi/2+.2)

    def test_alias_jump_is_rejected_and_cannot_overwrite_reference(self):
        anchor=PoseAnchor();anchor.capture((-7.,-5.5,0.),(0.,0.,0.))
        self.assertTrue(anchor.inconsistent((-2.,2.,0.),(.3,0.,0.)))
        self.assertFalse(anchor.inconsistent((-6.7,-5.5,0.),(.3,0.,0.)))
        anchor.capture((-2.,2.,0.),(.3,0.,0.))
        self.assertAlmostEqual(anchor.predict((.3,0.,0.))[0],-6.7)

    def test_no_reference_is_invented_from_nonfinite_or_missing_inputs(self):
        anchor=PoseAnchor();self.assertIsNone(anchor.predict((0.,0.,0.)))
        with self.assertRaises(ValueError):anchor.capture((float('nan'),0.,0.),(0.,0.,0.))
