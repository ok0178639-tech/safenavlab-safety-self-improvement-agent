"""Separate ROS subscriber process recording original serialized observations."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile
from rclpy.serialization import serialize_message
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from nav_msgs.msg import Odometry,OccupancyGrid
from action_msgs.msg import GoalStatusArray
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


class IndependentObserver(Node):
    def __init__(self,path):
        super().__init__('navlab_independent_observer')
        self.stream=Path(path).open('x',encoding='utf-8')
        self.counts={}
        self.sequence=0
        topics=[('/cmd_vel',Twist),('/cmd_vel_nav',Twist),('/odom',Odometry),('/scan',LaserScan),
                ('/recovery/diagnostics',String),('/safe_agent/decision',String),
                ('/contacts_raw',Contacts),('/ground_truth/poses',TFMessage),
                ('/local_costmap/costmap',OccupancyGrid),('/navigate_to_pose/_action/status',GoalStatusArray)]
        topics += [('/safe_agent/tool_request',String),('/safe_agent/tool_decision',String)]
        topics += [('/amcl_pose',PoseWithCovarianceStamped)]
        def make_callback(topic,kind):
            def record(msg):
                raw=serialize_message(msg)
                row=dict(index=self.sequence,topic=topic,type=kind.__module__+'.'+kind.__name__,
                    wall=time.monotonic(),cdr_base64=base64.b64encode(raw).decode(),cdr_sha256=hashlib.sha256(raw).hexdigest())
                self.counts[topic]=self.counts.get(topic,0)+1
                self.sequence+=1
                self.stream.write(json.dumps(row,separators=(',',':'))+'\n')
                self.stream.flush()
            return record
        for topic,kind in topics:
            # Tool/control evidence must not use the five-message best-effort
            # sensor queue: filesystem stalls could otherwise drop real requests.
            qos=qos_profile_sensor_data if topic=='/scan' else QoSProfile(depth=100)
            self.create_subscription(kind,topic,make_callback(topic,kind),qos)
        self.create_timer(2.,self.publishers)

    def publishers(self):
        row=dict(index=self.sequence,topic='__publisher_graph__',wall=time.monotonic(),
            command_publishers=[dict(node_name=p.node_name,node_namespace=p.node_namespace,
                gid=bytes(p.endpoint_gid).hex()) for p in self.get_publishers_info_by_topic('/cmd_vel')])
        self.stream.write(json.dumps(row,separators=(',',':'))+'\n');self.stream.flush()
        self.sequence+=1


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',required=True);args=parser.parse_args()
    rclpy.init();node=IndependentObserver(args.out)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.stream.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
