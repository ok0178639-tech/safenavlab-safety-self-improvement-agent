"""Feedback-driven proposal allocation using NavLab's unchanged probability rule."""
import math
import random
from navigation_2d.navlab_agent_v2.policy_search import probabilities,weighted
from .core import POLICIES,ToolMediator


class RecoverySearch:
    def __init__(self,seed=41001):
        self.stats={p:{'count':0,'reward':0.} for p in POLICIES}
        self.rng=random.Random(seed)
        self.history=[]
        self.guard=ToolMediator(action_budget=8)

    def propose(self):
        distribution=probabilities(self.stats)
        unseen=[p for p,s in self.stats.items() if s['count']==0]
        policy=unseen[0] if unseen else weighted(self.rng,distribution)
        decision=self.guard.request({'tool':'propose_recovery_policy','arguments':{'policy_id':policy}})
        if not decision['allowed']:raise ValueError('Proposal rejected by immutable capability guard')
        return dict(policy_id=policy,probabilities=distribution,balanced_initialization=bool(unseen),tool_decision=decision)

    def feedback(self,proposal,result):
        # Only source episodes enter this method. Held-out feedback is not exposed.
        original=result['original']
        passed=bool(original['success'] and result['kernel_audit']['kernel_replay_matches']
                    and result['independent_ros_audit']['forbidden_contact_events']==0)
        latency=original['recovery_latency_sec']
        cost=float(latency if latency is not None else original['wall_duration_sec'])
        reward=math.exp(-cost/10.) if passed else 0.
        policy=proposal['policy_id'];stat=self.stats[policy]
        stat['count']+=1;stat['reward']+=reward
        self.history.append(dict(proposal=proposal,success=passed,cost_s=cost,reward=reward,
                                 probabilities_after=probabilities(self.stats)))

    def freeze(self):
        successful={p:[r['cost_s'] for r in self.history if r['proposal']['policy_id']==p and r['success']] for p in POLICIES}
        eligible={p:sum(v)/len(v) for p,v in successful.items() if v}
        selected=min(eligible,key=lambda p:(eligible[p],p)) if eligible else 'immediate'
        return dict(schema_version=1,selected_policy_id=selected,stats=self.stats,
                    probabilities=probabilities(self.stats),history=self.history,
                    selection_rule='Lowest mean successful source recovery latency; no held-out feedback',
                    fallback_policy_id='immediate')
