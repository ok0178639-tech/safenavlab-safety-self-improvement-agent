"""Short-mission SE(2) continuity reference, using AMCL and odometry only."""
import math


def angle(value):return math.atan2(math.sin(value),math.cos(value))


class PoseAnchor:
    def __init__(self):self.reference=None

    def capture(self,map_pose,odom_pose):
        values=tuple(map(float,(*map_pose,*odom_pose)))
        if not all(math.isfinite(v) for v in values):raise ValueError('Nonfinite anchor')
        if self.reference is None:self.reference=(values[:3],values[3:])

    def predict(self,odom_pose):
        if self.reference is None or odom_pose is None:return None
        if not all(math.isfinite(float(v)) for v in odom_pose):return None
        m,o=self.reference;rotation=m[2]-o[2];dx=odom_pose[0]-o[0];dy=odom_pose[1]-o[1]
        return (m[0]+math.cos(rotation)*dx-math.sin(rotation)*dy,
                m[1]+math.sin(rotation)*dx+math.cos(rotation)*dy,
                angle(m[2]+odom_pose[2]-o[2]))

    def inconsistent(self,map_pose,odom_pose):
        predicted=self.predict(odom_pose)
        if predicted is None:return False
        return (math.hypot(map_pose[0]-predicted[0],map_pose[1]-predicted[1])>.5
                or abs(angle(map_pose[2]-predicted[2]))>.5)
