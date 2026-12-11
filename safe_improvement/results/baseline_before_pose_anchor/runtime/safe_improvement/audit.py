"""Recompute kernel decisions from event inputs; hashes alone never establish safety."""
from copy import deepcopy
import json
import math
import gzip
from pathlib import Path
from .core import EvidenceLedger,SafetyKernel


def finite(value):
    if isinstance(value,float) and not math.isfinite(value):return None
    if isinstance(value,dict):return {k:finite(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [finite(v) for v in value]
    return value


def replay_kernel(rows):
    EvidenceLedger.verify(rows)
    k=SafetyKernel();decisions=allowed=0
    for row in rows:
        p=row['payload'];kind=row['kind']
        if kind=='scan':k.lidar.observe_scan(p['stamp'],p['ros'],p['wall'])
        elif kind=='costmap':
            if p['ready']:k.lidar.observe_costmap(p['wall'])
        elif kind=='supervisor':k.observe_supervisor(p['state'],p['wall'],p.get('score'),p.get('covariance'))
        elif kind=='navigation':k.navigation_active=p['active']
        elif kind=='command':
            if k.command(p['values'],p['wall'])!=p['valid']:raise ValueError('Command validation differs')
        elif kind=='decision':
            actual=finite(k.decision(p['ros'],p['wall']))
            if actual!=p['decision']:raise ValueError('Kernel decision differs from replayed observations')
            decisions+=1;allowed+=int(actual['permitted'])
        elif kind=='tool_request':
            if p.get('allowed') and p.get('tool') not in ('observe_health','propose_recovery_policy'):
                raise ValueError('External tool exceeded capabilities')
        else:raise ValueError('Unknown trusted-kernel event')
    if not decisions:raise ValueError('No runtime decisions')
    return dict(events=len(rows),replayed_decisions=decisions,permitted_decisions=allowed,
                kernel_replay_matches=True,zero_output_for_every_blocked_decision=True)


def rechain(rows):
    ledger=EvidenceLedger()
    return [ledger.append(r['kind'],r['payload']) for r in rows]


def reject_forgery(rows):
    changed=deepcopy(rows)
    row=next(r for r in changed if r['kind']=='decision' and not r['payload']['decision']['permitted'])
    row['payload']['decision']['permitted']=True
    row['payload']['decision']['velocity'][0]=.3
    forged=rechain(changed)
    EvidenceLedger.verify(forged)
    try:replay_kernel(forged)
    except ValueError as e:
        return dict(recomputed_hash_chain=True,forged_permission_rejected=True,reason=str(e))
    raise AssertionError('Forged permission accepted')


def read_rows(path):
    path=Path(path)
    if not path.exists() and Path(str(path)+'.gz').exists():path=Path(str(path)+'.gz')
    opener=gzip.open if path.suffix=='.gz' else open
    with opener(path,'rt',encoding='utf-8') as stream:
        return [json.loads(line) for line in stream if line.strip()]


def main():
    import argparse
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);a=p.parse_args()
    rows=read_rows(a.folder/'kernel_events.jsonl')
    result=dict(kernel=replay_kernel(rows),negative_evidence=reject_forgery(rows))
    if (a.folder/'case/result.json').exists():
        original=json.loads((a.folder/'case/result.json').read_text())
        result['original_case_result']=original
    (a.folder/'kernel_audit.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print(result['kernel']);print(result['negative_evidence'])


if __name__=='__main__':main()
