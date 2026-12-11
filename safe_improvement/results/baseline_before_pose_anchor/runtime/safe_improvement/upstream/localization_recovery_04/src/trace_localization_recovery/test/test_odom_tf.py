from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry

from trace_localization_recovery.odom_tf_broadcaster import msg_to_transform


def test_msg_to_transform_preserves_pose_and_frames():
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_link'
    msg.pose.pose.position.x = 1.25
    msg.pose.pose.position.y = -0.50
    msg.pose.pose.orientation = Quaternion(z=0.5, w=0.8660254)

    transform = msg_to_transform(msg)

    assert transform.header.frame_id == 'odom'
    assert transform.child_frame_id == 'base_link'
    assert transform.transform.translation.x == 1.25
    assert transform.transform.translation.y == -0.50
    assert transform.transform.rotation.z == 0.5

