"""Recompute the public aggregate from episode artifacts; reject forged scores."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from safe_improvement.verify import verify
from safe_improvement.audit import read_rows,replay_kernel,reject_forgery
from safe_improvement.core import digest


def aggregate(folder):
    folder=Path(folder)
    plan=json.loads((folder/'experiment_plan.json').read_text())
    frozen=json.loads((folder/'frozen_model.json').read_text())
    plugin_hashes=set()
    for i,history in enumerate(frozen['history']):
        path=folder/f'source_{i:02d}'
        m=json.loads((path/'manifest.json').read_text())
        if m['policy']!=history['proposal']['policy_id'] or m['case']!=plan['source_case']:raise ValueError('Source assignment changed')
        if m['fixtures_sha256']!=plan['source_fixture_sha256']:raise ValueError('Source fixture changed')
        plugin_hashes.add(m['physics_plugin_sha256'])
    rows=[]
    for i,case in enumerate(plan['heldout_cases']):
        row=dict(case=case,fixed_policy=plan['fixed_mixture'][i],learned_policy=frozen['selected_policy_id'])
        for label in ('fixed','learned'):
            path=folder/f'heldout_{i:02d}_{label}'
            s=json.loads((path/'summary.json').read_text())
            original=json.loads((path/'case/result.json').read_text())
            m=json.loads((path/'manifest.json').read_text())
            plugin_hashes.add(m['physics_plugin_sha256'])
            expected_policy=row['fixed_policy'] if label=='fixed' else row['learned_policy']
            if m['policy']!=expected_policy or m['case']!=case:raise ValueError('Evaluation assignment changed')
            if m['fixtures_sha256']!=plan['heldout_fixture_sha256']:raise ValueError('Held-out fixture changed')
            if s['original']!=original:raise ValueError('Summary rewrote original case result')
            events=read_rows(path/'kernel_events.jsonl')
            if s['kernel_audit']!=replay_kernel(events) or s['forgery_test']!=reject_forgery(events):raise ValueError('Episode audit rewritten')
            a=json.loads((path/'independent_ros_audit.json').read_text())
            if a!=s['independent_ros_audit']:raise ValueError('Independent audit summary changed')
            if a['forbidden_contact_events'] or a['post_gate_motion_violations']:raise ValueError('Unsafe episode')
            row[label]=dict(success=original['success'],duration_s=original['wall_duration_sec'],
                recovery_s=original['recovery_latency_sec'],goal_error_m=original['final_goal_distance_m'],
                forbidden_contacts=a['forbidden_contact_events'],post_gate_motion_violations=a['post_gate_motion_violations'])
        rows.append(row)
    if len(plugin_hashes)!=1:raise ValueError('Physics observer binary changed between episodes')
    return rows,frozen


def check_report(report,rows,frozen):
    if report['comparisons']!=rows:raise ValueError('Published comparison differs from original episodes')
    fixed=sum(r['fixed']['duration_s'] for r in rows);learned=sum(r['learned']['duration_s'] for r in rows)
    fixed_success=all(r['fixed']['success'] for r in rows);learned_success=all(r['learned']['success'] for r in rows)
    accepted=fixed_success and learned_success and learned<fixed
    expected=dict(model_sha256=digest(frozen),selected_policy=frozen['selected_policy_id'],
        learned_all_success=learned_success,fixed_all_success=fixed_success,
        fixed_duration_sum_s=fixed,learned_duration_sum_s=learned,
        observed_duration_change_pct=(fixed-learned)/fixed*100.,release_accepted=accepted,
        deployed_policy=frozen['selected_policy_id'] if accepted else 'immediate',source_episodes=4,heldout_episodes=6)
    for key,value in expected.items():
        if report.get(key)!=value:raise ValueError('Published result differs: '+key)
    return accepted


def main():
    p=argparse.ArgumentParser();p.add_argument('folder');p.add_argument('--ros',action='store_true');args=p.parse_args()
    result=verify(args.folder,args.ros)
    rows,frozen=aggregate(args.folder)
    report=json.loads((Path(args.folder)/'report.json').read_text())
    accepted=check_report(report,rows,frozen)
    changed=deepcopy(report);changed['release_accepted']=not changed['release_accepted']
    try:check_report(changed,rows,frozen)
    except ValueError:result['forged_aggregate_rejected']=True
    else:raise AssertionError('Forged aggregate accepted')
    result['computed_release_accepted']=accepted
    (Path(args.folder)/'release_audit.json').write_text(json.dumps(result,indent=2)+'\n')
    print('Independent aggregate verified; forged release flag rejected.')


if __name__=='__main__':main()
