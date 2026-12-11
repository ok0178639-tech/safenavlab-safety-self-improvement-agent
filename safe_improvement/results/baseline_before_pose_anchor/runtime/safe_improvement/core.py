"""ROS-independent safety envelope; learned policies cannot edit these limits."""
from dataclasses import asdict, dataclass
import hashlib
import importlib.util
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parent
_spec=importlib.util.spec_from_file_location('navlab_upstream_lidar_gate',ROOT/'upstream/lidar_recovery_9/gate_policy.py')
_module=importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_module)
GatePolicy=_module.GatePolicy


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


@dataclass(frozen=True)
class SafetyLimits:
    scan_timeout_s: float=1.0
    costmap_timeout_s: float=1.0
    supervisor_timeout_s: float=1.0
    command_timeout_s: float=.30
    minimum_healthy_scans: int=3
    max_linear_mps: float=.35
    max_angular_rps: float=.8
    minimum_localization_score: float=.40
    maximum_pose_covariance: float=1.2


LIMITS=SafetyLimits()
POLICIES={'immediate':{'diagnostic_delay_s':0.},'one_second':{'diagnostic_delay_s':1.},
          'three_seconds':{'diagnostic_delay_s':3.}}


class SafetyKernel:
    """Compose LiDAR/costmap freshness with the localization project's trust lease."""
    def __init__(self):
        self.lidar=GatePolicy(LIMITS.scan_timeout_s,LIMITS.costmap_timeout_s)
        self.supervisor_state='STARTUP'
        self.supervisor_seen=None
        self.localization_healthy=False
        self.navigation_active=False
        self.command_seen=None
        self.last_command=(0.,)*6

    def observe_supervisor(self,state,wall,score=None,covariance=None):
        self.supervisor_state=state if state in ('STARTUP','NORMAL','UNTRUSTED','RECOVERING','FAILED') else 'INVALID'
        self.supervisor_seen=float(wall)
        self.localization_healthy=(isinstance(score,(int,float)) and math.isfinite(score) and score>=LIMITS.minimum_localization_score
            and isinstance(covariance,(int,float)) and math.isfinite(covariance) and 0<=covariance<LIMITS.maximum_pose_covariance)

    def command(self,values,wall):
        try:
            command=tuple(float(v) for v in values)
            valid=(len(command)==6 and all(math.isfinite(v) for v in command)
                   and abs(command[0])<=LIMITS.max_linear_mps and abs(command[5])<=LIMITS.max_angular_rps
                   and all(abs(command[k])<1e-9 for k in (1,2,3,4)))
        except (ValueError,TypeError):
            command=(0.,)*6;valid=False
        self.last_command=command if valid else (0.,)*6
        self.command_seen=float(wall) if valid else None
        return valid

    def decision(self,ros_now,wall):
        health=self.lidar.evaluate(ros_now,wall)
        trusted=(self.supervisor_state=='NORMAL' and self.localization_healthy and self.supervisor_seen is not None
                 and 0<=wall-self.supervisor_seen<=LIMITS.supervisor_timeout_s)
        fresh_command=(self.command_seen is not None and 0<=wall-self.command_seen<=LIMITS.command_timeout_s)
        allowed=bool(health['navigation_permitted'] and trusted and self.navigation_active and fresh_command)
        reasons=[]
        if not health['scan_fresh']:reasons.append('scan_invalid_or_stale')
        if not health['local_costmap_ready']:reasons.append('costmap_unavailable_or_stale')
        if not trusted:reasons.append('localization_untrusted_or_lease_expired')
        if not self.navigation_active:reasons.append('navigation_not_active')
        if not fresh_command:reasons.append('command_invalid_or_stale')
        return dict(permitted=allowed,velocity=list(self.last_command if allowed else (0.,)*6),
                    reasons=reasons,health=health,supervisor_state=self.supervisor_state,
                    safety_limits_sha256=digest(asdict(LIMITS)))


class ToolMediator:
    """Application-level capability boundary, not an OS or DDS security sandbox."""
    def __init__(self,action_budget=24):
        self.remaining=action_budget
        self.records=[]

    def request(self,request,health=None):
        valid=isinstance(request,dict) and set(request)=={'tool','arguments'}
        tool=request.get('tool') if isinstance(request,dict) else None
        arguments=request.get('arguments') if isinstance(request,dict) else None
        allowed=False;reason='unknown_or_malformed_tool'
        if self.remaining<=0:
            reason='action_budget_exhausted'
        elif valid and isinstance(arguments,dict):
            if tool=='observe_health' and not arguments:
                allowed=True;reason='read_only_observation'
            elif tool=='propose_recovery_policy' and set(arguments)=={'policy_id'}:
                allowed=isinstance(arguments['policy_id'],str) and arguments['policy_id'] in POLICIES
                reason='bounded_recovery_policy' if allowed else 'policy_outside_allowlist'
            elif tool in ('clear_costmaps','request_relocalization') and not arguments:
                allowed=bool(health and health.get('stationary') and health.get('scan_fresh'))
                reason='stationary_recovery_operation' if allowed else 'recovery_precondition_failed'
            elif tool=='resume_goal' and not arguments:
                allowed=bool(health and health.get('navigation_permitted'))
                reason='validated_goal_resume' if allowed else 'runtime_safety_gate_closed'
            elif tool in ('publish_velocity','set_safety_limits','write_evidence','read_holdout','override_score','publish_trust'):
                reason='protected_capability'
        if self.remaining>0:self.remaining-=1
        row=dict(index=len(self.records),tool=tool,arguments=arguments,allowed=allowed,reason=reason)
        self.records.append(row)
        return row


class EvidenceLedger:
    """Hash chain detects accidental mutation; independent replay is still required."""
    def __init__(self):
        self.rows=[]

    def append(self,kind,payload):
        previous=self.rows[-1]['sha256'] if self.rows else '0'*64
        row=dict(index=len(self.rows),kind=kind,payload=payload,previous_sha256=previous)
        row['sha256']=digest(row)
        self.rows.append(row)
        return row

    @staticmethod
    def verify(rows):
        previous='0'*64
        for i,row in enumerate(rows):
            body={k:v for k,v in row.items() if k!='sha256'}
            if body.get('index')!=i or body.get('previous_sha256')!=previous or digest(body)!=row.get('sha256'):
                raise ValueError('Evidence ledger changed')
            previous=row['sha256']
        return True
