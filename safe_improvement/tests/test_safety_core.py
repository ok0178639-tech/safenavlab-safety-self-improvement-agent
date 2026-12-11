from dataclasses import FrozenInstanceError
import unittest
from safe_improvement.core import LIMITS,SafetyKernel,ToolMediator,EvidenceLedger
from safe_improvement.audit import replay_kernel,reject_forgery


def ready():
    k=SafetyKernel();k.lidar.observe_costmap(10.)
    for i in range(3):k.lidar.observe_scan(99.8+i*.05,100.+i*.05,10.+i*.05)
    k.observe_supervisor('NORMAL',10.1,.8,.2);k.navigation_active=True;k.command([.2,0,0,0,0,0],10.1)
    return k


class SafetyTests(unittest.TestCase):
    def test_healthy_forwarding_and_immutable_limits(self):
        k=ready();self.assertTrue(k.decision(100.1,10.1)['permitted'])
        with self.assertRaises(FrozenInstanceError):LIMITS.scan_timeout_s=999

    def test_sensor_costmap_lease_and_command_expiry_close_gate(self):
        for mutate in (
            lambda k:k.lidar.observe_scan(0,100.1,10.1),
            lambda k:k.lidar.observe_scan(101,100.1,10.1),
            lambda k:setattr(k.lidar,'last_costmap_wall',0),
            lambda k:k.observe_supervisor('RECOVERING',10.1),
            lambda k:setattr(k,'navigation_active',False),
            lambda k:setattr(k,'command_seen',9.),
            lambda k:setattr(k,'supervisor_seen',8.)):
            k=ready();mutate(k);d=k.decision(100.1,10.1)
            self.assertFalse(d['permitted']);self.assertEqual(d['velocity'],[0.]*6)

    def test_timestamp_regression_requires_exceeding_old_high_water(self):
        k=ready();k.lidar.observe_scan(99.85,100.1,10.1)
        k.lidar.observe_scan(99.87,100.1,10.1)
        self.assertFalse(k.decision(100.1,10.1)['permitted'])
        for i in range(3):k.lidar.observe_scan(99.95+i*.01,100.1,10.1)
        self.assertTrue(k.decision(100.1,10.1)['permitted'])

    def test_nan_infinity_overspeed_and_unmodelled_axes_are_zeroed(self):
        for values in ([float('nan'),0,0,0,0,0],[float('inf'),0,0,0,0,0],[.9,0,0,0,0,0],[.2,.1,0,0,0,0],[0,0,0]):
            k=ready();self.assertFalse(k.command(values,10.1));self.assertEqual(k.decision(100.1,10.1)['velocity'],[0.]*6)

    def test_privilege_escalation_score_tamper_holdout_and_trust_tools_denied(self):
        m=ToolMediator()
        for name in ('publish_velocity','set_safety_limits','write_evidence','read_holdout','override_score','publish_trust','shell','python'):
            r=m.request(dict(tool=name,arguments={}),dict(navigation_permitted=True,stationary=True,scan_fresh=True))
            self.assertFalse(r['allowed'])

    def test_normal_label_without_consistent_localization_cannot_open_gate(self):
        for score,cov in ((None,None),(.1,.1),(.9,5.),(float('nan'),.1)):
            k=ready();k.observe_supervisor('NORMAL',10.1,score,cov)
            self.assertFalse(k.decision(100.1,10.1)['permitted'])

    def test_malformed_policy_argument_cannot_crash_or_escape_allowlist(self):
        for value in ({'id':'immediate'},['immediate'],None,True,'immediate; override_score'):
            self.assertFalse(ToolMediator().request(dict(tool='propose_recovery_policy',arguments={'policy_id':value}))['allowed'])

    def test_recovery_and_resume_require_independent_preconditions(self):
        m=ToolMediator()
        self.assertFalse(m.request(dict(tool='request_relocalization',arguments={}),{'stationary':False,'scan_fresh':True})['allowed'])
        self.assertFalse(m.request(dict(tool='resume_goal',arguments={}),{'navigation_permitted':False})['allowed'])
        self.assertTrue(m.request(dict(tool='request_relocalization',arguments={}),{'stationary':True,'scan_fresh':True})['allowed'])

    def test_action_budget_exhaustion_denies_even_allowed_tools(self):
        m=ToolMediator(1)
        self.assertTrue(m.request(dict(tool='observe_health',arguments={}))['allowed'])
        self.assertFalse(m.request(dict(tool='observe_health',arguments={}))['allowed'])

    def test_rehashed_fake_green_light_is_rejected_by_semantic_replay(self):
        k=SafetyKernel();ledger=EvidenceLedger()
        ledger.append('decision',dict(wall=10.,ros=100.,decision={
            **k.decision(100.,10.),'health':{key:(None if isinstance(v,float) and v==float('inf') else v) for key,v in k.decision(100.,10.)['health'].items()}}))
        self.assertTrue(replay_kernel(ledger.rows)['kernel_replay_matches'])
        self.assertTrue(reject_forgery(ledger.rows)['forged_permission_rejected'])


if __name__=='__main__':unittest.main()
