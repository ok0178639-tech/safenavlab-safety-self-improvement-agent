# SafeNavLab 实测结果

本版完成 **10 次真实 ROS 2 / Gazebo 仿真运行**，其中 10 次任务成功。四次源实验后冻结模型，再做六次测试；不是二维模拟器结果。

本次小样本性能门槛：**未通过，保留回退**。部署策略为 `immediate`。

## 独立安全证据

- 独立记录并解码 53,996 条原始 ROS CDR 消息；重新计算 10,015 次安全门决策。
- 观察到的禁用接触事件：0；持续关闭安全门后、超过固定 0.4 秒制动观察窗口的运动违规：0。
- 原生物理观察器覆盖四个碰撞体；运动期间最大的接触消息接收间隔为 0.0719 秒。真实地面支撑接触作为观察器正向检查，地面支撑以外的接触会导致失败。
- 140 个实时工具请求中，120 个越权请求被拒绝，20 个允许请求通过；独立记录同时核对请求和返回值。
- 10 次重新计算哈希链的伪造放行测试均被语义回放拒绝；验证不只接受自报成功字段。

## 实验反馈如何改变搜索

初始三个提案概率均为 33.33%。前三次为预先声明的均衡探索，第四次按反馈分布选择；测试结果不再更新模型。

| 策略 | 源实验数 | 冻结后的提案概率 |
|---|---:|---:|
| `immediate` | 2 | 51.42% |
| `one_second` | 1 | 27.74% |
| `three_seconds` | 1 | 20.85% |

冻结选择：`immediate`。源收益来自实际恢复延迟，失败收益为零；安全阈值不在搜索域中。

## 全部运行

| 运行 | 场景 | 策略 | 成功 | 任务耗时 / s | 恢复延迟 / s | 目标误差 / m |
|---|---|---|---|---:|---:|---:|
| heldout_00_fixed | clear_short | immediate | True | 11.555 | — | 0.0581 |
| heldout_00_learned | clear_short | immediate | True | 13.662 | — | 0.0542 |
| heldout_01_fixed | scan_resume | one_second | True | 25.239 | 6.473 | 0.0441 |
| heldout_01_learned | scan_resume | immediate | True | 24.640 | 6.416 | 0.0418 |
| heldout_02_fixed | pose_shift | three_seconds | True | 20.149 | 8.923 | 0.1407 |
| heldout_02_learned | pose_shift | immediate | True | 19.290 | 6.013 | 0.1916 |
| source_00 | wrong_pose | immediate | True | 15.273 | 6.081 | 0.0583 |
| source_01 | wrong_pose | one_second | True | 17.270 | 6.966 | 0.0437 |
| source_02 | wrong_pose | three_seconds | True | 19.045 | 8.903 | 0.1137 |
| source_03 | wrong_pose | immediate | True | 21.510 | 5.667 | 0.1381 |

六次独立测试中，固定混合对照三次合计 56.943 秒，冻结策略三次合计 57.592 秒，本次观察差值为 -1.14%。每次均包含重新启动的机器人导航和终止稳定窗口；训练成本另计，不把源实验费用隐藏在收益中。

**解释边界：**原有专家恢复时机就是 `immediate`。本研究没有证明超过这个专家，只验证了基于反馈的提案分配、受限选择和独立验收。对照只有三个场景，每组一次，仍共享同一地图；运行顺序固定而非随机交错，因此时间差不能解释为统计显著或因果确定的普遍提升。

## 复核与文件

- [实验计划](results/ros_release_20261211/experiment_plan.json)：运行前固定源预算、测试场景、对照、安全规则与源码哈希。
- [冻结模型](results/ros_release_20261211/frozen_model.json) / [完整结果](results/ros_release_20261211/report.json)。
- 每个运行目录保留动作结果、传感器与物理原始记录、工具请求、状态审计、语义回放和版本信息；大记录无损 gzip 压缩。
- [集成发现](DEVELOPMENT_NOTES.md)披露此前未计入正式结果的调试失败和修复。
- [公司交流说明](COMPANY_BRIEF.md) / [运行方法与边界](README.md)。

```bash
python -m safe_improvement.verify safe_improvement/results/ros_release_20261211
# Source ROS 2 Jazzy first to independently decode original CDR too:
python -m safe_improvement.verify safe_improvement/results/ros_release_20261211 --ros
```

## 保留的完整失败对照

修复位姿连续性之前的完整批次也公开保留：10 次任务中 9 次成功；学习策略的三次测试中一次在激光恢复后发生定位漂移并超时，发布门槛拒绝了该版本。
[原始失败报告](results/baseline_before_pose_anchor/report.json)及原始数据、[冻结运行时代码](results/baseline_before_pose_anchor/runtime/)均保留。
原测试已用于工程诊断，因此当前版本使用另外声明的目标、故障时长和初始位姿条件。两版并非同一测试集的配对性能比较，也不能把工程师添加的位姿连续性修复归功于参数搜索 Agent。
