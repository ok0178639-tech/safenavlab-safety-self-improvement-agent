"""ROS adapters for the immutable kernel and bounded recovery strategies."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from action_msgs.msg import GoalStatus,GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .core import EvidenceLedger,LIMITS,POLICIES,SafetyKernel,ToolMediator
from .ros_identity import message_digest


def finite(value):
    if isinstance(value,float) and not math.isfinite(value):return None
    if isinstance(value,dict):return {k:finite(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [finite(v) for v in value]
    return value


class CombinedSafetyGate(Node):
    def __init__(self,output):
        super().__init__('navlab_combined_safety_gate',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
        self.kernel=SafetyKernel()
        self.ledger=EvidenceLedger()
        output=Path(output);output.mkdir(parents=True,exist_ok=True)
        self.stream=(output/'kernel_events.jsonl').open('x',encoding='utf-8')
        self.pub=self.create_publisher(Twist,'/cmd_vel',20)
        self.status_pub=self.create_publisher(String,'/safe_agent/decision',20)
        self.tool_guard=ToolMediator(action_budget=120)
        self.tool_pub=self.create_publisher(String,'/safe_agent/tool_decision',20)
        self.create_subscription(String,'/safe_agent/tool_request',self.tool_request,20)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/local_costmap/costmap',self.costmap,10)
        self.create_subscription(String,'/recovery/diagnostics',self.supervisor,20)
        self.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',self.navigation,20)
        self.create_subscription(Twist,'/cmd_vel_nav',self.command,20)
        from rclpy.clock import Clock,ClockType
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def record(self,kind,payload):
        row=self.ledger.append(kind,finite(payload))
        self.stream.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
        self.stream.flush()

    def now(self):return self.get_clock().now().nanoseconds/1e9

    def tool_request(self,msg):
        try:
            envelope=json.loads(msg.data)
            request=envelope['request'];identity=envelope['id']
            if not isinstance(identity,str) or len(identity)>80:raise ValueError('Invalid request identity')
            result=self.tool_guard.request(request)
            # External agents can observe and propose the next bounded rollout.
            # Actual robot recovery RPCs remain owned by the trusted supervisor.
            if request.get('tool') not in ('observe_health','propose_recovery_policy'):
                result.update(allowed=False,reason='external_robot_control_not_granted')
            result['id']=identity
        except (KeyError,TypeError,ValueError,AttributeError):
            result=dict(id='malformed',allowed=False,reason='invalid_request_envelope')
        self.record('tool_request',result)
        self.tool_pub.publish(String(data=json.dumps(result,allow_nan=False)))

    def scan(self,msg):
        wall=time.monotonic();now=self.now()
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.kernel.lidar.observe_scan(stamp,now,wall)
        self.record('scan',dict(stamp=stamp,ros=now,wall=wall,message_sha256=message_digest(msg),
            cdr_sha256=__import__('hashlib').sha256(serialize_message(msg)).hexdigest()))

    def costmap(self,msg):
        wall=time.monotonic()
        # Empty or unknown-only grids are not usable costmaps.
        ready=msg.info.width>0 and msg.info.height>0 and len(msg.data)==msg.info.width*msg.info.height and any(v>=0 for v in msg.data)
        if ready:self.kernel.lidar.observe_costmap(wall)
        self.record('costmap',dict(wall=wall,ready=ready,width=msg.info.width,height=msg.info.height,message_sha256=message_digest(msg),
            cdr_sha256=__import__('hashlib').sha256(serialize_message(msg)).hexdigest()))

    def supervisor(self,msg):
        wall=time.monotonic()
        try:
            report=json.loads(msg.data);state=report['state'];score=report.get('scan_map_score');covariance=report.get('covariance_xyyaw')
        except (KeyError,TypeError,ValueError):state='INVALID';score=covariance=None
        self.kernel.observe_supervisor(state,wall,score,covariance)
        self.record('supervisor',dict(wall=wall,state=state,score=score,covariance=covariance,raw=msg.data,message_sha256=message_digest(msg)))

    def navigation(self,msg):
        self.kernel.navigation_active=any(s.status in (GoalStatus.STATUS_ACCEPTED,GoalStatus.STATUS_EXECUTING,GoalStatus.STATUS_CANCELING) for s in msg.status_list)
        self.record('navigation',dict(wall=time.monotonic(),active=self.kernel.navigation_active,statuses=[s.status for s in msg.status_list],message_sha256=message_digest(msg),
            cdr_sha256=__import__('hashlib').sha256(serialize_message(msg)).hexdigest()))

    def command(self,msg):
        wall=time.monotonic();values=[msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z]
        valid=self.kernel.command(values,wall)
        self.record('command',dict(wall=wall,values=values,valid=valid,message_sha256=message_digest(msg),
            cdr_sha256=__import__('hashlib').sha256(serialize_message(msg)).hexdigest()))
        self.publish_decision(wall)

    def publish_decision(self,wall):
        now=self.now();decision=self.kernel.decision(now,wall)
        msg=Twist();msg.linear.x=decision['velocity'][0];msg.angular.z=decision['velocity'][5]
        self.pub.publish(msg)
        payload=finite(dict(wall=wall,ros=now,decision=decision))
        self.status_pub.publish(String(data=json.dumps(payload,allow_nan=False)))
        self.record('decision',payload)

    def tick(self):self.publish_decision(time.monotonic())


def make_supervisor(policy_id,output):
    from trace_localization_recovery.recovery_supervisor import RecoverySupervisor
    policy=POLICIES[policy_id]
    class AdaptiveSupervisor(RecoverySupervisor):
        def __init__(self):
            super().__init__()
            self._tool_guard=ToolMediator(action_budget=120)
            self._recovery_stream=Path(output,'recovery_tools.jsonl').open('x',encoding='utf-8')
            self._policy_logged=False
            self._physical_odom_seen=None
            self._physical_stationary=False

        def _on_odom(self,msg):
            super()._on_odom(msg)
            self._physical_odom_seen=time.monotonic()
            self._physical_stationary=abs(msg.twist.twist.linear.x)<=.02 and abs(msg.twist.twist.angular.z)<=.03

        def _request_relocalization(self,elapsed):
            if elapsed<policy['diagnostic_delay_s']:return
            stationary=(self._state=='RECOVERING' and self._physical_stationary and self._physical_odom_seen is not None and time.monotonic()-self._physical_odom_seen<=1.)
            health=dict(stationary=stationary,scan_fresh=(self._last_scan_monotonic is not None and time.monotonic()-self._last_scan_monotonic<=.75))
            if not self._broad_prior_requested:
                result=self._tool_guard.request(dict(tool='request_relocalization',arguments={}),health)
                self._recovery_stream.write(json.dumps(dict(result,wall=time.monotonic(),policy_id=policy_id))+'\n');self._recovery_stream.flush()
                if not result['allowed']:return
            super()._request_relocalization(elapsed)
    return AdaptiveSupervisor()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=('gate','supervisor'))
    parser.add_argument('--out',required=True)
    parser.add_argument('--policy',choices=POLICIES,default='immediate')
    args,ros_args=parser.parse_known_args()
    Path(args.out).mkdir(parents=True,exist_ok=True)
    rclpy.init(args=ros_args)
    node=CombinedSafetyGate(args.out) if args.mode=='gate' else make_supervisor(args.policy,args.out)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    except RuntimeError:
        if rclpy.ok():raise
    finally:
        if isinstance(node,CombinedSafetyGate):
            if rclpy.ok():node.pub.publish(Twist())
            node.stream.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
