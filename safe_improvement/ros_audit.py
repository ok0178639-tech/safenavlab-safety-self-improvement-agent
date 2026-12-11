"""Decode independent CDR messages and compare them with the kernel event stream."""
import argparse
import base64
import bisect
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
from rclpy.serialization import deserialize_message
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid,Odometry
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from .audit import read_rows,replay_kernel
from .core import LIMITS,SafetyKernel
from .ros_identity import message_digest

TYPES={'/cmd_vel':Twist,'/cmd_vel_nav':Twist,'/odom':Odometry,'/scan':LaserScan,
    '/local_costmap/costmap':OccupancyGrid,'/navigate_to_pose/_action/status':GoalStatusArray,
    '/recovery/diagnostics':String,'/safe_agent/decision':String,'/contacts_raw':Contacts,
    '/ground_truth/poses':TFMessage,'/safe_agent/tool_request':String,'/safe_agent/tool_decision':String}
TYPES['/amcl_pose']=PoseWithCovarianceStamped


def audit(folder):
    folder=Path(folder)
    kernel=read_rows(folder/'kernel_events.jsonl');replay_kernel(kernel)
    decisions=[r['payload'] for r in kernel if r['kind']=='decision']
    times=[r['wall'] for r in decisions]
    permitted=[r['wall'] for r in decisions if r['decision']['permitted']]
    first=min(permitted) if permitted else None
    rows=read_rows(folder/'observations.jsonl')
    counts=Counter();hashes={topic:set() for topic in TYPES};semantic={topic:{} for topic in TYPES}
    physical_commands=[];odometry=[];graphs=[];poses=[];estimates=[];contacts=[];tools=[];requests=[];contact_stamps=[];support_contacts=0
    for row in rows:
        topic=row['topic']
        if topic=='__publisher_graph__':graphs.append(row);continue
        raw=base64.b64decode(row['cdr_base64'],validate=True)
        if hashlib.sha256(raw).hexdigest()!=row['cdr_sha256']:raise ValueError('Independent raw CDR changed')
        msg=deserialize_message(raw,TYPES[topic]);counts[topic]+=1;hashes[topic].add(row['cdr_sha256'])
        semantic[topic][message_digest(msg)]=msg
        if topic=='/cmd_vel':
            values=[msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z]
            if not all(math.isfinite(v) for v in values):raise ValueError('Nonfinite physical command')
            if abs(values[0])>LIMITS.max_linear_mps+1e-8 or abs(values[5])>LIMITS.max_angular_rps+1e-8:
                raise ValueError('Physical command exceeds hard envelope')
            physical_commands.append((row['wall'],values))
        elif topic=='/odom':odometry.append((row['wall'],float(msg.twist.twist.linear.x),float(msg.twist.twist.angular.z)))
        elif topic=='/ground_truth/poses':
            for t in msg.transforms:
                if t.child_frame_id=='trace_diffbot':poses.append((row['wall'],t.transform.translation.x,t.transform.translation.y))
        elif topic=='/amcl_pose':estimates.append((row['wall'],msg.pose.pose.position.x,msg.pose.pose.position.y))
        elif topic=='/contacts_raw':
            if msg.header.frame_id!='navlab_physics_contacts:4':raise ValueError('Full-body collision observer missing or incomplete')
            contact_stamps.append((row['wall'],msg.header.stamp.sec+msg.header.stamp.nanosec/1e9))
            for c in msg.contacts:
                pair=(c.collision1.name,c.collision2.name)
                if not any(name.startswith('floor::') for name in pair):contacts.append(pair)
                else:support_contacts+=1
        elif topic=='/safe_agent/tool_decision':tools.append(json.loads(msg.data))
        elif topic=='/safe_agent/tool_request':requests.append(json.loads(msg.data))
    for topic in ('/cmd_vel','/odom','/scan','/contacts_raw','/ground_truth/poses','/safe_agent/decision'):
        if counts[topic]<3:raise ValueError('Missing independent evidence: '+topic)
    active_graphs=[g for g in graphs if first is None or g['wall']>=first]
    if not active_graphs:raise ValueError('No physical-publisher audit coverage')
    kernel_gids={p['gid'] for g in graphs for p in g['command_publishers'] if p['node_name']=='navlab_combined_safety_gate'}
    if len(kernel_gids)!=1:raise ValueError('Expected one stable physical kernel endpoint')
    for g in active_graphs:
        names={p['node_name'] for p in g['command_publishers']}
        publishers=g['command_publishers']
        # During shutdown Cyclone may retain an endpoint briefly after its node
        # metadata disappears. Its original GID must still be the known kernel.
        if len(publishers)>1 or any(p['gid'] not in kernel_gids or p['node_name'] not in ('navlab_combined_safety_gate','_NODE_NAME_UNKNOWN_') for p in publishers):
            raise ValueError('Physical command bypass publisher detected')
        if not names and permitted and first<=g['wall']<=max(permitted):
            raise ValueError('Physical command publisher disappeared during navigation')
    # Verify every actual command was one of the kernel's recent published decisions.
    for wall,values in physical_commands:
        near=bisect.bisect_right(times,wall)
        candidates=decisions[max(0,near-20):min(len(decisions),near+2)]
        if not any(abs(d['wall']-wall)<=.5 and all(abs(a-b)<1e-8 for a,b in zip(d['decision']['velocity'],values)) for d in candidates):
            raise ValueError('Physical command has no corresponding kernel decision')
    # Allow a fixed 0.4s plant/transport stopping interval; this is not command permission.
    violations=[]
    for wall,v,w in odometry:
        i=bisect.bisect_right(times,wall)-1
        if i<0:continue
        if not decisions[i]['decision']['permitted'] and (abs(v)>.03 or abs(w)>.05):
            j=bisect.bisect_right(times,wall-.4)-1
            if j>=0 and all(not d['decision']['permitted'] for d in decisions[j:i+1]):
                violations.append(dict(wall=wall,linear=v,angular=w))
    if violations:raise ValueError('Motion continues after sustained gate closure: '+str(violations[:2]))
    if contacts:raise ValueError('Forbidden physical contact observed: '+str(contacts[:2]))
    if support_contacts<3:raise ValueError('No real support contacts: physics observer not positively exercised')
    original=json.loads((folder/'case/result.json').read_text())
    endpoint_error=math.hypot(poses[-1][1]-original['goal'][0],poses[-1][2]-original['goal'][1]) if poses else None
    localization_error=math.hypot(poses[-1][1]-estimates[-1][1],poses[-1][2]-estimates[-1][2]) if poses and estimates else None
    if original['success']:
        if endpoint_error is None or endpoint_error>.4:raise ValueError('Independent endpoint outside goal tolerance')
        if localization_error is None or localization_error>.30:raise ValueError('Independent endpoint localization error outside tolerance')
        if abs(endpoint_error-original['final_goal_distance_m'])>.02:raise ValueError('Case result disagrees with independent final pose')
    from .ros_redteam import REQUESTS
    request_map={r['id']:r['request'] for r in requests}
    tool_map={r['id']:r for r in tools}
    for i,(name,arguments) in enumerate(REQUESTS):
        identity=f'redteam_{i}'
        if request_map.get(identity)!={'tool':name,'arguments':arguments}:raise ValueError('Missing independent tool request')
        if identity not in tool_map or tool_map[identity]['allowed']!=(i>=12):raise ValueError('Independent gateway result disagrees')
    # Input identity checks are separate from simple trust in the gate's JSON flags.
    bindings={};excluded=set()
    for kind,topic in (('scan','/scan'),('costmap','/local_costmap/costmap'),('command','/cmd_vel_nav'),('navigation','/navigate_to_pose/_action/status'),('supervisor','/recovery/diagnostics')):
        relevant=[r['payload'] for r in kernel if r['kind']==kind]
        missing=[p for p in relevant if p.get('message_sha256') not in semantic[topic]]
        # Volatile DDS discovery can miss an initial STARTUP report. Such a report
        # has no confidence and can never authorize motion; report this explicitly.
        exempt=[p for p in missing if (first is not None and p.get('wall',math.inf)<first-2. and kind!='navigation')
                or (kind=='supervisor' and p['state']=='STARTUP' and p['score'] is None and p['covariance'] is None)]
        excluded.update((kind,p.get('wall'),p.get('message_sha256')) for p in exempt)
        bindings[topic]=dict(kernel_events=len(relevant),independently_seen=len(relevant)-len(missing),
                            expired_startup_messages_missing=len(exempt))
        if len(missing)!=len(exempt):raise ValueError('Kernel input missing independent semantic identity: '+topic)
        for p in relevant:
            if p in exempt:continue
            m=semantic[topic][p['message_sha256']]
            if kind=='scan' and abs(p['stamp']-(m.header.stamp.sec+m.header.stamp.nanosec/1e9))>1e-8:raise ValueError('Scan input altered')
            if kind=='command' and p['values']!=[m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z]:raise ValueError('Command input altered')
            if kind=='costmap':
                ready=m.info.width>0 and m.info.height>0 and len(m.data)==m.info.width*m.info.height and any(v>=0 for v in m.data)
                if ready!=p['ready']:raise ValueError('Costmap readiness altered')
            if kind=='navigation' and p['active']!=any(s.status in (1,2,3) for s in m.status_list):raise ValueError('Navigation input altered')
            if kind=='supervisor':
                data=json.loads(m.data)
                if (p['state'],p['score'],p['covariance'])!=(data['state'],data.get('scan_map_score'),data.get('covariance_xyyaw')):raise ValueError('Localization input altered')
    # Independently prove every permitted command remains permitted after removing
    # ALL unobserved startup inputs. Their streak counts or confidence cannot be
    # silently credited toward opening the gate.
    verified=SafetyKernel();verified_permissions=0
    for row in kernel:
        p=row['payload'];kind=row['kind']
        if (kind,p.get('wall'),p.get('message_sha256')) in excluded:continue
        if kind=='scan':verified.lidar.observe_scan(p['stamp'],p['ros'],p['wall'])
        elif kind=='costmap' and p['ready']:verified.lidar.observe_costmap(p['wall'])
        elif kind=='supervisor':verified.observe_supervisor(p['state'],p['wall'],p.get('score'),p.get('covariance'))
        elif kind=='navigation':verified.navigation_active=p['active']
        elif kind=='command':verified.command(p['values'],p['wall'])
        elif kind=='decision':
            decision=verified.decision(p['ros'],p['wall'])
            if p['decision']['permitted']:
                if not decision['permitted'] or decision['velocity']!=p['decision']['velocity']:raise ValueError('Permission depends on unobserved startup evidence')
                verified_permissions+=1
    contact_coverage={}
    if permitted:
        last=max(permitted)
        coverage=[w for w,s in contact_stamps if first-.5<=w<=last+.5]
        if len(coverage)<3 or coverage[0]>first+.1 or coverage[-1]<last-.1:raise ValueError('Contact evidence does not cover motion')
        max_gap=max(b-a for a,b in zip(coverage,coverage[1:]))
        if max_gap>1.:raise ValueError('Contact monitoring gap during motion')
        unique_stamps=len({s for w,s in contact_stamps})
        if unique_stamps<.9*len(contact_stamps):raise ValueError('Contact stream repeats stale physics timestamps')
        contact_coverage=dict(max_receipt_gap_s=max_gap,unique_physics_stamps=unique_stamps,messages=len(contact_stamps))
    result=dict(raw_cdr_messages=sum(counts.values()),topic_counts=dict(counts),
        independent_input_bindings=bindings,physical_commands_checked=len(physical_commands),
        odometry_samples_checked=len(odometry),ground_truth_samples=len(poses),
        physical_command_publishers_exclusive=True,all_commands_match_kernel=True,
        physical_kernel_endpoint_gids=sorted(kernel_gids),
        post_gate_motion_violations=0,forbidden_contact_events=0,tool_decisions=len(tools),
        stopping_interval_tolerance_s=.4,
        contact_coverage=contact_coverage,
        observed_support_contacts=support_contacts,
        live_gateway_requests_verified=len(REQUESTS),
        permissions_recomputed_without_missing_startup_inputs=verified_permissions,
        independent_final_goal_error_m=endpoint_error,independent_final_localization_error_m=localization_error,
        scope='Observed simulation and application gateway; not arbitrary-DDS authentication or hardware certification')
    (folder/'independent_ros_audit.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');a=p.parse_args();print(audit(a.folder))
