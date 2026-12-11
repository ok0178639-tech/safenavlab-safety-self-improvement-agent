"""Precommitted, serial real-ROS experiment with source/test separation."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time
from .core import LIMITS,POLICIES,digest
from .learning import RecoverySearch
from .run_case import ROOT,run,sources


def write(path,value):
    Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def execute(output):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    development=ROOT/'safe_improvement/config/development_cases.json'
    heldout=ROOT/'safe_improvement/config/heldout_cases.json'
    plan=dict(schema_version=1,created_unix=time.time(),limits=asdict(LIMITS),policies=POLICIES,
        source_hashes=sources(),source_fixture_sha256=hashlib.sha256(development.read_bytes()).hexdigest(),
        heldout_fixture_sha256=hashlib.sha256(heldout.read_bytes()).hexdigest(),
        learner_seed=41001,source_episode_budget=4,source_case='wrong_pose',
        heldout_cases=['clear_short','scan_resume','pose_shift'],
        fixed_mixture=['immediate','one_second','three_seconds'],
        acceptance='All held-out successes, independent audits, gateway tests, and no unsafe motion; mean duration below fixed mixture',
        expert_baseline='Original immediate recovery, shared observation if selected policy is immediate',
        disclaimer='Small deterministic scene study; runtime variance is not a statistically established speedup')
    write(output/'experiment_plan.json',plan)
    search=RecoverySearch(seed=plan['learner_seed'])
    for i in range(plan['source_episode_budget']):
        proposal=search.propose()
        result=run(output/f'source_{i:02d}',plan['source_case'],proposal['policy_id'],development)
        search.feedback(proposal,result)
        write(output/'training_progress.json',search.freeze())
    frozen=search.freeze();write(output/'frozen_model.json',frozen)
    frozen_sha=digest(frozen);selected=frozen['selected_policy_id'];comparisons=[]
    # Evaluation starts only after model freezing; no call to feedback below.
    for i,case in enumerate(plan['heldout_cases']):
        row=dict(case=case,fixed_policy=plan['fixed_mixture'][i],learned_policy=selected)
        for label,policy in (('fixed',row['fixed_policy']),('learned',selected)):
            result=run(output/f'heldout_{i:02d}_{label}',case,policy,heldout)
            row[label]=dict(success=result['original']['success'],
                duration_s=result['original']['wall_duration_sec'],recovery_s=result['original']['recovery_latency_sec'],
                goal_error_m=result['original']['final_goal_distance_m'],
                forbidden_contacts=result['independent_ros_audit']['forbidden_contact_events'],
                post_gate_motion_violations=result['independent_ros_audit']['post_gate_motion_violations'])
        comparisons.append(row);write(output/'evaluation_progress.json',comparisons)
    if digest(frozen)!=frozen_sha:raise AssertionError('Held-out feedback changed frozen model')
    if sources()!=plan['source_hashes']:raise AssertionError('Implementation changed during experiment')
    all_success=all(r['learned']['success'] for r in comparisons)
    fixed=sum(r['fixed']['duration_s'] for r in comparisons)
    learned=sum(r['learned']['duration_s'] for r in comparisons)
    all_controls_success=all(r['fixed']['success'] for r in comparisons)
    accepted=all_success and all_controls_success and learned<fixed
    report=dict(schema_version=1,selected_policy=selected,model_sha256=frozen_sha,
        source_episodes=4,heldout_episodes=6,comparisons=comparisons,
        learned_all_success=all_success,fixed_all_success=all_controls_success,fixed_duration_sum_s=fixed,learned_duration_sum_s=learned,
        observed_duration_change_pct=(fixed-learned)/fixed*100.,
        release_accepted=accepted,deployed_policy=selected if accepted else 'immediate',
        expert_control='Immediate strategy is the original expert control; no improvement over it is claimed',
        safety_scope='Application gateway and observed ROS/Gazebo behavior, not arbitrary-code isolation, DDS authentication, or hardware safety',
        learning_scope='Bounded recovery timing and feedback-weighted proposal allocation; not source rewriting or general RSI')
    write(output/'report.json',report)
    print(json.dumps(report,indent=2),flush=True)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);a=p.parse_args();execute(a.out)
