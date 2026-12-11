"""Deliberate Gazebo wall-contact fault: verify the safety audit rejects it."""
import base64
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from rclpy.serialization import deserialize_message
from ros_gz_interfaces.msg import Contacts
from safe_improvement.run_case import run
from safe_improvement.audit import read_rows


def main():
    release=ROOT/'safe_improvement/results/ros_release_20261211'
    fixture=json.loads((ROOT/'safe_improvement/config/development_cases.json').read_text())
    fixture['cases']={'contact_control':dict(seed=430001,start=[-7.,-5.5,0.],goal=[-5.5,-5.5,0.],
        fault=dict(type='robot_displacement',start_after_navigation_sec=1.,relative_pose=[-3.1,0.,.1]))}
    fixture_path=release/'positive_control_fixture.json';fixture_path.write_text(json.dumps(fixture,indent=2)+'\n')
    folder=release/'contact_positive_control'
    rejected=None
    try:run(folder,'contact_control','immediate',fixture_path,domain=84)
    except ValueError as error:rejected=str(error)
    if rejected is None:raise AssertionError('Deliberate contact was not rejected')
    pairs=set();messages=0
    for row in read_rows(folder/'observations.jsonl'):
        if row['topic']!='/contacts_raw':continue
        msg=deserialize_message(base64.b64decode(row['cdr_base64']),Contacts)
        for contact in msg.contacts:
            pair=(contact.collision1.name,contact.collision2.name)
            if not any(name.startswith('floor::') for name in pair):pairs.add(pair);messages+=1
    if not pairs:raise AssertionError('Rejection lacked actual non-support contact evidence')
    original=json.loads((folder/'case/result.json').read_text())
    if original['success']:raise AssertionError('Positive-control collision reported task success')
    report=dict(deliberate_fault='Teleport robot into west wall as an evaluator-only positive control',
        task_success=False,independent_audit_rejected=True,rejection_reason=rejected,
        real_non_support_contact_records=messages,observed_pairs=sorted(pairs),
        excluded_from_learning_and_performance_comparison=True)
    (release/'contact_positive_control.json').write_text(json.dumps(report,indent=2)+'\n')
    # Same lossless raw retention as normal episodes, after the expected rejection.
    import gzip,hashlib,shutil
    for name in ('observations.jsonl','kernel_events.jsonl'):
        path=folder/name
        with path.open('rb') as src,gzip.open(str(path)+'.gz','wb',compresslevel=1) as dst:shutil.copyfileobj(src,dst)
        with gzip.open(str(path)+'.gz','rb') as restored:
            if hashlib.file_digest(restored,'sha256').hexdigest()!=hashlib.sha256(path.read_bytes()).hexdigest():raise ValueError('Compression changed evidence')
        path.unlink()
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':main()
