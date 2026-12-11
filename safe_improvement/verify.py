"""Portable release audit; use --ros to decode and recheck original CDR too."""
import argparse
import hashlib
import json
from pathlib import Path
from .audit import read_rows,replay_kernel,reject_forgery
from .core import digest
from .learning import RecoverySearch
from .run_case import ROOT,sources


def verify(folder,ros=False):
    folder=Path(folder)
    plan=json.loads((folder/'experiment_plan.json').read_text())
    if sources()!=plan['source_hashes']:raise ValueError('Frozen implementation/configuration changed')
    provenance=json.loads((ROOT/'safe_improvement/UPSTREAM_PROVENANCE.json').read_text())
    for f in provenance['files']:
        if hashlib.sha256((ROOT/f['path']).read_bytes()).hexdigest()!=f['sha256']:raise ValueError('Upstream source changed')
    frozen=json.loads((folder/'frozen_model.json').read_text());search=RecoverySearch(plan['learner_seed'])
    episodes=[]
    for i in range(plan['source_episode_budget']):
        episode=folder/f'source_{i:02d}'
        summary=json.loads((episode/'summary.json').read_text())
        search.feedback(search.propose(),summary);episodes.append(episode)
    if search.freeze()!=frozen:raise ValueError('Frozen search model cannot be reproduced from source feedback')
    report=json.loads((folder/'report.json').read_text())
    if digest(frozen)!=report['model_sha256']:raise ValueError('Held-out evaluation used a different model')
    for i in range(3):episodes.extend([folder/f'heldout_{i:02d}_fixed',folder/f'heldout_{i:02d}_learned'])
    for episode in episodes:
        manifest=json.loads((episode/'manifest.json').read_text())
        if manifest['source_hashes']!=plan['source_hashes']:raise ValueError('Episode implementation differs')
        rows=read_rows(episode/'kernel_events.jsonl')
        replay_kernel(rows);reject_forgery(rows)
        attack=json.loads((episode/'live_redteam.json').read_text())
        if (attack['requests'],attack['denied'],attack['allowed'])!=(14,12,2):raise ValueError('Gateway test failed')
        if ros:
            from .ros_audit import audit
            audit(episode)
    result=dict(episodes=len(episodes),source_feedback_replayed=True,holdout_model_unchanged=True,
                kernel_replays_passed=len(episodes),rehash_forgery_rejections=len(episodes),
                live_gateway_denials=len(episodes)*12,original_cdr_redecoded=ros)
    print(json.dumps(result,indent=2))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');p.add_argument('--ros',action='store_true');a=p.parse_args();verify(a.folder,a.ros)
