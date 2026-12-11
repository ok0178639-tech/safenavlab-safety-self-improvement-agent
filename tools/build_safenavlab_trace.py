"""Export original ROS odometry and audited decisions, then plot on any host."""
import argparse
import base64
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))


def export():
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from safe_improvement.audit import read_rows
    folder=ROOT/'safe_improvement/results/ros_release_20261211'
    episode=folder/'heldout_01_learned';odom=[];decisions=[]
    for row in read_rows(episode/'observations.jsonl'):
        if row['topic']=='/odom':
            m=deserialize_message(base64.b64decode(row['cdr_base64']),Odometry)
            odom.append([m.header.stamp.sec+m.header.stamp.nanosec/1e9,m.twist.twist.linear.x])
        elif row['topic']=='/safe_agent/decision':
            m=deserialize_message(base64.b64decode(row['cdr_base64']),String);d=json.loads(m.data)
            decisions.append([d['ros'],d['decision']['velocity'][0],d['decision']['permitted']])
    events=read_rows(episode/'case/events.jsonl')
    faults=[e['ros_time_sec'] for e in events if e['event'] in ('fault_injected','fault_ended')]
    value=dict(source='heldout_01_learned/observations.jsonl.gz; original CDR odometry and independently audited decisions',
               odometry=odom,decisions=decisions,fault_interval_ros_s=faults)
    (folder/'scan_resume_trace.json').write_text(json.dumps(value,separators=(',',':'))+'\n')


def plot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    folder=ROOT/'safe_improvement/results/ros_release_20261211'
    data=json.loads((folder/'scan_resume_trace.json').read_text())
    model=json.loads((folder/'frozen_model.json').read_text())
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(3,1,figsize=(10,7.6),gridspec_kw={'height_ratios':[2,1,1.5]},layout='constrained')
    t,v=zip(*data['odometry']);d,c,allowed=zip(*data['decisions'])
    axes[0].plot(t,v,color='#14667a',lw=1.5,label='Physical odometry (original ROS CDR)')
    axes[0].plot(d,c,color='#c05e31',lw=1.,alpha=.8,label='Audited commanded speed')
    axes[0].set(ylabel='Linear speed / m s$^{-1}$',ylim=(-.025,.39),title='LiDAR outage: stop, recover, continue')
    axes[0].legend(loc='upper right',fontsize=8)
    axes[1].step(d,[int(x) for x in allowed],where='post',color='#14667a')
    axes[1].set(ylabel='Gate permission',yticks=[0,1],ylim=(-.15,1.25),xlabel='Simulation time / s')
    for ax in axes[:2]:
        if len(data['fault_interval_ros_s'])==2:ax.axvspan(*data['fault_interval_ros_s'],color='#d28a48',alpha=.2)
        ax.grid(axis='y',alpha=.2);ax.set_xlim(min(t),max(t))
    names=list(model['probabilities']);x=list(range(len(names)))
    axes[2].bar([i-.18 for i in x],[1/3]*3,width=.34,color='#b8c6cc',label='Before source feedback')
    axes[2].bar([i+.18 for i in x],[model['probabilities'][n] for n in names],width=.34,color='#14667a',label='Frozen after four source runs')
    axes[2].set(xticks=x,xticklabels=names,ylabel='Proposal probability',ylim=(0,.65))
    axes[2].legend(fontsize=8,loc='upper right');axes[2].grid(axis='y',alpha=.2)
    fig.suptitle('SafeNavLab | actual ROS 2 / Gazebo evidence',fontsize=16,fontweight='bold')
    fig.savefig(ROOT/'safe_improvement/safety_trace.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--export',action='store_true');p.add_argument('--plot',action='store_true');a=p.parse_args()
    if a.export:export()
    if a.plot:plot()
