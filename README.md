# SafeNavLab

**机器人 Agent 安全自我改进与回归验证原型**  
作者：**stella星**

将 NavLab 实验反馈搜索、LiDAR 安全门和定位恢复接入实际运行的 ROS 2 / Gazebo 环境，验证 Agent 调整策略后是否仍遵守固定安全约束。

[项目介绍](PROJECT_INTRODUCTION.md) · [两页报告 PDF](output/pdf/SafeNavLab_Project_Report.pdf) · [实测结果](safe_improvement/RESULTS.md) · [详细文档](safe_improvement/README.md)

## 实测结果

- **10/10** 次任务成功；独立解码 **53,996** 条原始 ROS 消息，回放 **10,015** 次安全门决策。
- **120** 个实时越权请求被拒绝，20 个允许请求通过。
- 本轮观察到的禁用接触和持续关闭安全门后的运动违规均为 **0**。
- 16 项新增单元测试通过。完整失败对照与冻结代码保留。
- 学习策略耗时比固定对照慢约 **1.14%**，**未通过性能推广门槛，保留回退**。

## 能力与边界

工具权限边界阻止直接发布速度、放宽阈值、伪造信任、改写评分或证据。固定安全门检查传感器、定位与控制指令。Agent 从源实验反馈更新三种恢复时机的提案分布，冻结后单独测试。AMCL 与里程计连续性检查减少相似走廊误匹配，控制路径不读取 Gazebo 真值。

这是有边界的策略搜索与安全回归研究原型，尚未实现通用 RSI 或自主源代码重写。原专家已采用即时恢复，选回它不证明超过专家。结果不代表实体机器人验证、任意代码隔离、DDS 身份认证或工业功能安全认证。

## 离线复核

```bash
python tools/audit_safenavlab_release.py safe_improvement/results/ros_release_20261211
python -m unittest discover -s safe_improvement/tests -v
```

## 在 Ubuntu 24.04 重新运行

需要 ROS 2 Jazzy、Gazebo Harmonic、Nav2、ros_gz 与 Cyclone DDS。使用新工作空间避免旧构建缓存冲突：

```bash
export NAVLAB_WS="$HOME/safenavlab_standalone_ws"
bash safe_improvement/build.sh
bash safe_improvement/run.sh
```

[完整实测记录](safe_improvement/results/ros_release_20261211/) · [失败对照](safe_improvement/results/baseline_before_pose_anchor/) · [修复记录](safe_improvement/DEVELOPMENT_NOTES.md) · [来源及哈希](safe_improvement/UPSTREAM_PROVENANCE.json)

原 NavLab 项目：[robot-evo-member-b](https://github.com/ok0178639-tech/robot-evo-member-b)。保留上游文件及原作者声明。
