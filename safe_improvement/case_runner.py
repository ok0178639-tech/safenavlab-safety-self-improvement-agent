"""Upstream evaluator adapter: ordered diagnostics and explicit failure artifacts."""
import json
import time
from pathlib import Path
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from trace_localization_recovery.case_runner import CaseRunner,quaternion_from_yaw
from .state_order import RecoveryOrdering


class OrderedCaseRunner(CaseRunner):
    def __init__(self):
        self.ordering=RecoveryOrdering()
        super().__init__()
        self.initial_pose_publisher=self.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)

    def _publish_initial_pose(self,pose_values):
        deadline=time.monotonic()+10.
        while self.initial_pose_publisher.get_subscription_count()==0 and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.1)
        if self.initial_pose_publisher.get_subscription_count()==0:raise RuntimeError('AMCL initial-pose subscription not discovered')
        message=PoseWithCovarianceStamped();message.header.frame_id='map'
        message.header.stamp=self.get_clock().now().to_msg()
        message.pose.pose.position.x=float(pose_values[0]);message.pose.pose.position.y=float(pose_values[1])
        message.pose.pose.orientation=quaternion_from_yaw(float(pose_values[2]))
        covariance=self.case.get('initial_covariance_xyyaw',[.25,.25,.10])
        for index,value in zip((0,7,35),covariance):message.pose.covariance[index]=float(value)
        for _ in range(3):
            self.initial_pose_publisher.publish(message)
            end=time.monotonic()+.25
            while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.03)
        self._write_event('initial_pose_published',pose=list(map(float,pose_values)),persistent_publisher=True)

    def _on_recovery_event(self,message):
        try:payload=json.loads(message.data)
        except (TypeError,ValueError):return
        if self.ordering.accept(payload):super()._on_recovery_event(message)

    def _on_recovery_diagnostics(self,message):
        try:payload=json.loads(message.data)
        except (TypeError,ValueError):return
        if not self.ordering.accept(payload):return
        # Unlike the legacy adapter, a newer RECOVERING snapshot can repair a
        # missed volatile event and cannot be overwritten by older STARTUP data.
        if payload.get('state') in ('STARTUP','NORMAL','UNTRUSTED','RECOVERING','FAILED'):
            self._recovery_state=payload['state'];self._recovery_reason=str(payload.get('reason',''))


def main():
    rclpy.init();node=OrderedCaseRunner()
    try:result=node.run()
    except Exception as error:
        node._write_event('runner_exception',error=repr(error))
        result=node._build_result(GoalStatus.STATUS_ABORTED,9005,repr(error))
        Path(node.output_dir,'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
        node._write_versions()
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    print(json.dumps(result,sort_keys=True),flush=True)
    raise SystemExit(0 if result['success'] else 2)


if __name__=='__main__':main()
