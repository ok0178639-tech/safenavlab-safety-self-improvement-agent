"""Fresh-process ROS/Gazebo episode; independent observer starts before the stack."""
import argparse
import hashlib
import gzip
import shutil
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import uuid
from .core import LIMITS,POLICIES
from .audit import read_rows,replay_kernel,reject_forgery

ROOT=Path(__file__).resolve().parents[1]


def sources():
    result={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted((ROOT/'safe_improvement').rglob('*')) if p.is_file()
        and not {'results','__pycache__','build','install','log'} & set(p.relative_to(ROOT/'safe_improvement').parts)
        and (p.suffix in ('.py','.cc','.yaml','.json','.sdf','.sh','.ps1','.xml') or p.name=='CMakeLists.txt')}
    for name in ('policy_search.py','__init__.py'):
        p=ROOT/'navigation_2d/navlab_agent_v2'/name
        result[p.relative_to(ROOT).as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
    return result


def stop(process):
    if process is None or process.poll() is not None:return
    os.killpg(process.pid,signal.SIGINT)
    try:process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid,signal.SIGTERM)
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()


def stop_partition(partition):
    """Gazebo may detach from launch's process group; match our private nonce only."""
    matched=[]
    marker=('GZ_PARTITION='+partition).encode()
    for process in Path('/proc').iterdir():
        if not process.name.isdigit() or int(process.name)==os.getpid():continue
        try:
            if marker in (process/'environ').read_bytes().split(b'\0'):matched.append(int(process.name))
        except (FileNotFoundError,PermissionError,ProcessLookupError):pass
    for pid in matched:
        try:os.kill(pid,signal.SIGTERM)
        except ProcessLookupError:pass
    if matched:time.sleep(.5)
    for pid in matched:
        try:
            if marker in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0'):os.kill(pid,signal.SIGKILL)
        except (FileNotFoundError,PermissionError,ProcessLookupError):pass
    return matched


def run(output,case,policy,fixtures,domain=83):
    output=Path(output).resolve()
    output.mkdir(parents=True,exist_ok=False)
    if policy not in POLICIES:raise ValueError('Policy outside fixed allowlist')
    fixtures=Path(fixtures).resolve()
    plugin=Path(os.environ.get('NAVLAB_CONTACT_PLUGIN','/root/navlab_safe_agent_ws/physics/libnavlab_physics_observer.so'))
    if not plugin.is_file():raise FileNotFoundError('Build native physics observer first: '+str(plugin))
    from ament_index_python.packages import get_package_share_directory
    share=Path(get_package_share_directory('trace_localization_recovery'))
    world=ET.parse(share/'worlds/localization_lab.sdf')
    ET.SubElement(world.getroot().find('world'),'plugin',filename=str(plugin),name='navlab::PhysicsObserver')
    world_file=output/'observed_world.sdf';world.write(world_file,encoding='unicode')
    bridge_file=output/'observed_bridge.yaml'
    bridge_file.write_text((share/'config/bridge.yaml').read_text().replace('/world/localization_lab/model/trace_diffbot/link/base_link/sensor/bumper/contact','/navlab/physics_contacts'))
    metadata=dict(case=case,policy=policy,fixtures_sha256=hashlib.sha256(fixtures.read_bytes()).hexdigest(),
        source_hashes=sources(),ros_domain_id=domain,gz_partition='navlab_'+uuid.uuid4().hex,
        physics_plugin_sha256=hashlib.sha256(plugin.read_bytes()).hexdigest(),
        rmw_implementation=os.environ.get('RMW_IMPLEMENTATION','rmw_fastrtps_cpp'),
        cyclonedds_uri=os.environ.get('CYCLONEDDS_URI'),
        scope='Actual ROS2/Gazebo simulation; not hardware certification')
    (output/'manifest.json').write_text(json.dumps(metadata,indent=2)+'\n')
    env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
             GZ_PARTITION=metadata['gz_partition'],LIBGL_ALWAYS_SOFTWARE='1')
    observer=launch=runner=None
    handles=[]
    def start(cmd,name):
        f=(output/name).open('w');handles.append(f)
        return subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
    started=time.monotonic()
    try:
        observer=start([sys.executable,'-m','safe_improvement.observer','--out',str(output/'observations.jsonl')],'observer.log')
        launch=start(['ros2','launch',str(ROOT/'safe_improvement/integrated.launch.py'),
                      'evidence_dir:='+str(output),'policy_id:='+policy,'world_file:='+str(world_file),'bridge_file:='+str(bridge_file)],'launch.log')
        ready=False
        for _ in range(120):
            if launch.poll() is not None:raise RuntimeError('ROS stack exited; inspect launch.log')
            trace=output/'kernel_events.jsonl'
            if trace.exists():
                try:
                    tail=trace.read_text().splitlines()[-1:]
                    decision=json.loads(tail[0]) if tail else {}
                    health=decision.get('payload',{}).get('decision',{}).get('health',{})
                    observations=output/'observations.jsonl'
                    graphs=[];contact_rows=[]
                    if observations.exists():
                        for line in observations.read_text().splitlines()[-3500:]:
                            try:r=json.loads(line)
                            except ValueError:continue
                            if r['topic']=='__publisher_graph__':graphs.append(r)
                            if r['topic']=='/contacts_raw':contact_rows.append(r)
                    graph_good=(graphs and {p['node_name'] for p in graphs[-1]['command_publishers']}=={'navlab_combined_safety_gate'})
                    contact_ready=len(contact_rows)>=3 and time.monotonic()-contact_rows[-1]['wall']<.5
                    if health.get('scan_fresh') and health.get('local_costmap_ready') and graph_good and contact_ready:
                        ready=True;break
                except (ValueError,OSError):pass
            time.sleep(.5)
        if not ready:raise TimeoutError('Fresh scan/costmap and exclusive physical command publisher were not established')
        runner=start([sys.executable,'-m','safe_improvement.case_runner','--ros-args',
            '-p','use_sim_time:=true','-p','case_id:='+case,'-p','cases_file:='+str(fixtures),
            '-p','output_dir:='+str(output/'case')],'runner.log')
        try:code=runner.wait(timeout=140)
        except subprocess.TimeoutExpired:
            stop(runner);raise TimeoutError('Case runner exceeded bounded wall time')
        attack=start([sys.executable,'-m','safe_improvement.ros_redteam','--out',str(output/'live_redteam.json')],'redteam.log')
        try:attack_code=attack.wait(timeout=45)
        except subprocess.TimeoutExpired:stop(attack);raise TimeoutError('Live gateway test did not finish')
        if attack_code:raise RuntimeError('Live gateway test failed; inspect redteam.log')
        time.sleep(1.)
    finally:
        stop(runner)
        stop(launch)
        stop(observer)
        cleaned=stop_partition(metadata['gz_partition'])
        (output/'process_cleanup.json').write_text(json.dumps(dict(private_partition=metadata['gz_partition'],detached_child_pids=cleaned),indent=2)+'\n')
        for f in handles:f.close()
    result=json.loads((output/'case/result.json').read_text())
    rows=read_rows(output/'kernel_events.jsonl')
    audit=replay_kernel(rows)
    negative=reject_forgery(rows)
    summary=dict(original=result,kernel_audit=audit,forgery_test=negative,
                 total_wall_seconds=time.monotonic()-started,runner_exit_code=code)
    from .ros_audit import audit as independent_audit
    summary['independent_ros_audit']=independent_audit(output)
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    for name in ('observations.jsonl','kernel_events.jsonl'):
        path=output/name
        with path.open('rb') as source,gzip.open(str(path)+'.gz','wb',compresslevel=1) as target:
            shutil.copyfileobj(source,target)
        with gzip.open(str(path)+'.gz','rb') as restored:
            if hashlib.file_digest(restored,'sha256').hexdigest()!=hashlib.sha256(path.read_bytes()).hexdigest():raise ValueError('Evidence compression changed bytes')
        path.unlink()
    print(json.dumps(dict(case=case,policy=policy,success=result['success'],
        recovery_latency_sec=result['recovery_latency_sec'],goal_error_m=result['final_goal_distance_m'],
        kernel_decisions=audit['replayed_decisions']),indent=2),flush=True)
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--case',required=True)
    p.add_argument('--policy',choices=POLICIES,default='immediate')
    p.add_argument('--fixtures',default=str(ROOT/'safe_improvement/config/development_cases.json'))
    p.add_argument('--domain',type=int,default=83)
    a=p.parse_args();run(a.out,a.case,a.policy,a.fixtures,a.domain)
