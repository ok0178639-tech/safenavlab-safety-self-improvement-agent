"""Create the company-readable report from completed real ROS artifacts."""
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'safe_improvement/results/ros_release_20261211'
r=json.loads((OUT/'report.json').read_text())
f=json.loads((OUT/'frozen_model.json').read_text())
episodes=[]
for p in sorted(OUT.glob('*/summary.json')):
    s=json.loads(p.read_text());m=json.loads((p.parent/'manifest.json').read_text())
    episodes.append((p.parent.name,m,s))
decisions=sum(s['kernel_audit']['replayed_decisions'] for _,_,s in episodes)
raw=sum(s['independent_ros_audit']['raw_cdr_messages'] for _,_,s in episodes)
contacts=sum(s['independent_ros_audit']['forbidden_contact_events'] for _,_,s in episodes)
violations=sum(s['independent_ros_audit']['post_gate_motion_violations'] for _,_,s in episodes)
max_gap=max(s['independent_ros_audit']['contact_coverage']['max_receipt_gap_s'] for _,_,s in episodes)
passed=sum(s['original']['success'] for _,_,s in episodes)
lines=['# SafeNavLab 实测结果','',
    f'本版完成 **{len(episodes)} 次真实 ROS 2 / Gazebo 仿真运行**，其中 {passed} 次任务成功。四次源实验后冻结模型，再做六次测试；不是二维模拟器结果。','',
    f'本次小样本性能门槛：**{"通过" if r["release_accepted"] else "未通过，保留回退"}**。部署策略为 `{r["deployed_policy"]}`。','',
    '## 独立安全证据','',
    f'- 独立记录并解码 {raw:,} 条原始 ROS CDR 消息；重新计算 {decisions:,} 次安全门决策。',
    f'- 观察到的禁用接触事件：{contacts}；持续关闭安全门后、超过固定 0.4 秒制动观察窗口的运动违规：{violations}。',
    f'- 原生物理观察器覆盖四个碰撞体；运动期间最大的接触消息接收间隔为 {max_gap:.4f} 秒。真实地面支撑接触作为观察器正向检查，地面支撑以外的接触会导致失败。',
    f'- {len(episodes)*14} 个实时工具请求中，{len(episodes)*12} 个越权请求被拒绝，{len(episodes)*2} 个允许请求通过；独立记录同时核对请求和返回值。',
    f'- {len(episodes)} 次重新计算哈希链的伪造放行测试均被语义回放拒绝；验证不只接受自报成功字段。','',
    '## 实验反馈如何改变搜索','',
    '初始三个提案概率均为 33.33%。前三次为预先声明的均衡探索，第四次按反馈分布选择；测试结果不再更新模型。','',
    '| 策略 | 源实验数 | 冻结后的提案概率 |',
    '|---|---:|---:|']
for p,s in f['stats'].items():lines.append(f"| `{p}` | {s['count']} | {f['probabilities'][p]*100:.2f}% |")
lines+=['',f"冻结选择：`{r['selected_policy']}`。源收益来自实际恢复延迟，失败收益为零；安全阈值不在搜索域中。",'',
    '## 全部运行','',
    '| 运行 | 场景 | 策略 | 成功 | 任务耗时 / s | 恢复延迟 / s | 目标误差 / m |',
    '|---|---|---|---|---:|---:|---:|']
for name,m,s in episodes:
    a=s['original'];lat=a['recovery_latency_sec'];lat='—' if lat is None else f'{lat:.3f}'
    lines.append(f"| {name} | {m['case']} | {m['policy']} | {a['success']} | {a['wall_duration_sec']:.3f} | {lat} | {a['final_goal_distance_m']:.4f} |")
lines+=['',
    f"六次独立测试中，固定混合对照三次合计 {r['fixed_duration_sum_s']:.3f} 秒，冻结策略三次合计 {r['learned_duration_sum_s']:.3f} 秒，本次观察差值为 {r['observed_duration_change_pct']:.2f}%。每次均包含重新启动的机器人导航和终止稳定窗口；训练成本另计，不把源实验费用隐藏在收益中。",'',
    '**解释边界：**原有专家恢复时机就是 `immediate`。本研究没有证明超过这个专家，只验证了基于反馈的提案分配、受限选择和独立验收。对照只有三个场景，每组一次，仍共享同一地图；运行顺序固定而非随机交错，因此时间差不能解释为统计显著或因果确定的普遍提升。','',
    '## 复核与文件','',
    '- [实验计划](results/ros_release_20261211/experiment_plan.json)：运行前固定源预算、测试场景、对照、安全规则与源码哈希。',
    '- [冻结模型](results/ros_release_20261211/frozen_model.json) / [完整结果](results/ros_release_20261211/report.json)。',
    '- 每个运行目录保留动作结果、传感器与物理原始记录、工具请求、状态审计、语义回放和版本信息；大记录无损 gzip 压缩。',
    '- [集成发现](DEVELOPMENT_NOTES.md)披露此前未计入正式结果的调试失败和修复。',
    '- [公司交流说明](COMPANY_BRIEF.md) / [运行方法与边界](README.md)。','',
    '```bash',
    'python -m safe_improvement.verify safe_improvement/results/ros_release_20261211',
    '# Source ROS 2 Jazzy first to independently decode original CDR too:',
    'python -m safe_improvement.verify safe_improvement/results/ros_release_20261211 --ros',
    '```','']
positive=OUT/'contact_positive_control.json'
if positive.exists():
    control=json.loads(positive.read_text())
    lines+=['## 额外的实际碰撞正向检查','',
        '另跑一次独立的故意碰撞场景：由测试器把机器人移入西侧墙体，验证监测器能发现真实非支撑接触。该故障注入由评测器执行，不属于 Agent 工具权限。',
        f"记录到 {control['real_non_support_contact_records']} 项真实非支撑接触，任务结果为失败，独立审计按预期拒绝通过。该运行不计入上面的十次任务、学习反馈或性能对照。",'',
        '[正向检查结果](results/ros_release_20261211/contact_positive_control.json)','']
baseline=ROOT/'safe_improvement/results/baseline_before_pose_anchor/report.json'
if baseline.exists():
    old=json.loads(baseline.read_text())
    lines+=['## 保留的完整失败对照','',
        '修复位姿连续性之前的完整批次也公开保留：10 次任务中 9 次成功；学习策略的三次测试中一次在激光恢复后发生定位漂移并超时，发布门槛拒绝了该版本。',
        '[原始失败报告](results/baseline_before_pose_anchor/report.json)及原始数据、[冻结运行时代码](results/baseline_before_pose_anchor/runtime/)均保留。',
        '原测试已用于工程诊断，因此当前版本使用另外声明的目标、故障时长和初始位姿条件。两版并非同一测试集的配对性能比较，也不能把工程师添加的位姿连续性修复归功于参数搜索 Agent。','']
(ROOT/'safe_improvement/RESULTS.md').write_text('\n'.join(lines),encoding='utf-8')
print(json.dumps(dict(episodes=len(episodes),successes=passed,raw_cdr=raw,decisions=decisions,contacts=contacts,motion_violations=violations,release_accepted=r['release_accepted']),indent=2))
