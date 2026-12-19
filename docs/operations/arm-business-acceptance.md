# 业务机械臂验证与工作区探索

## 1 使用边界

1. **日常与专用工具**
   - 日常启动/停稳存档见[机械臂操作](arm-quickstart.md)；本页为专用验收脚本的流程和历史批次迁移。
   - `tools/analysis/business_node_acceptance.py` 和 `business_workspace_explorer.py` 从 `install/dev/chess_robot_arm/lib/chess_robot_arm/arm_node` 启动业务节点。构建后先 `source tools/env.sh`，这两个工具都要求 `ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1`。
   - 运动统一经 `/arm/move` → Planner → 厂家FK/IK（正/逆运动学）→ 几何/扭转检查 → Executor → ServoJ。
   - 维护MovJ绕开业务检查，不参与本流程；到Home不清零扭转。
2. **当前现场与模板**
   - 当前 `.runtime/arm.yaml` 为exploration、反馈1.0s；仓库模板默认只读，hardware.enable=false。
   - 现场profile为roundtrip_low/high/alignment，规划速度/加速度cap分别0.3/1.0/0.4；默认roundtrip_low。
   - 现场ServoJ aheadtime=50、gain=500，command_time_s=0表示使用30ms发送周期；探索模板的100/200不是现场值。
   - 旧1秒加载批次没有新增运动资格；后续一次下降记录不扩展为本工具完整范围验收，见[版本与范围](../../runs/records/validation/README.md)。

## 2 规划与执行约束

1. **传输与停止**
   - 同一命令连接，30ms发点、最多6条FIFO；ServoJ确认0.15s、普通命令500ms、Stop ACK1500ms、总停止预算4s。
   - 动作 ACK 含糊后原会话只允许 Stop；有界排空后尝试一次 Stop，并用新鲜低速 mode 4/5 连续实测 dwell 证明停止。
   - 执行故障结束本批；停止预算内无法确认停稳时进入 FAULT，空闲并重新实测停稳后自动解除。保存的旧轨迹仅作证据，不能重放。
2. **速度与路径**
   - 模板low=0.708rad/s、1.416rad/s²；high=2.36rad/s、4.72rad/s²来自固定官方ROS配置，不是本机绝对限值认证。
   - ServoJ不注入全局百分比速度，速度来自轨迹时间律；跟踪保护0.15rad，停稳速度/dwell不提高。
   - C1插值/五次时间律后复核速度、加速度、竖直偏差与全部几何/扭转约束；详细契约见[机械臂包](../../src/chess_robot_arm/README.md)。
3. **几何与选解**
   - 桌面z=-10mm、活动件20mm、非相邻组10mm、关节限位余量5°、Jacobian最小奇异值0.05/条件数80，净/总扭转上限各2π。
   - TCP为标称URDF变换；改变附件/安装/环境后重新核对几何，离线样本不证明完整工作空间。
   - 当前/Home厂家seed受检候选按总扭转→净扭转绝对值→时间选择；5°中性带、2°角度/1s时间滞回，不证明全局最优。

## 3 探索模板与结果记账

1. **模板包络**
   - 以下来自随包exploration模板；现场profile已单独列在第1节，不能把模板表当作当前已验收范围。

   | profile | TCP距Home/m | 关节距Home/rad | 净/总扭转子限 |
   |---|---:|---:|---:|
   | low/high/near | 0.08 | 0.3 | 30° |
   | inner | 0.18 | 0.7 | 60° |
   | middle | 0.40 | 1.5 | 120° |
   | outer | 0.70 | 3.0 | 180° |
   | full | 1.10 | 6.0 | 360° |

2. **有限清单**
   - `tools/analysis/business_workspace_explorer.py`生成预备点、3×3×3网格、两高度四向边界（加密到25mm）、左右往返与分步±90°朝向。
   - 50mm预抓间隙，预抓/下降/撤离分别实测，不伪造夹持确认，不逐点回Home。
   - 规划拒绝记录原因后可检查下一点；必要桥接路径重新规划并反馈确认。执行失败终止，不自动重试。
3. **资格与输出**
   - 规划成功与实测到位分别记账；资格绑定当前源/二进制/控制器epoch，旧成功保留历史身份。
   - 2026-10-25状态、原始证据与三维图见[该批次报告](../../runs/records/validation/business-node-20261025/REPORT.md)。

## 4 历史批次迁移与客户端复用

1. **历史参考恢复**
   - 专用脚本仍接收完整audit与真实无未观测运动声明；按[历史恢复契约](../../runs/records/validation/reference-recovery-history.md)从已知Home推进完整相位，不在当前位置初始化。
   - `--completed-plan`引用旧账本，`--skip-recovery-home`仅在原Home来源可核验时使用；都不能跳过当前状态/路径检查。
   - `--validate-speed`另做当前上下文的上/左/右及有可测位移的取消停止验证；`--enable-disabled`只在无报警且静止时按选项使能，不清错/切模式。
2. **复用前检查**
   - 旧脚本会管理自己的节点/控制连接；先确认没有活跃业务所有者，不能与现有节点并行争用。
   - 读取当前节点反馈参数；旧0.1/0.2s自检与当前1.0s可能不一致，不改原记录冒充新资格。
   - 原完整历史、历史参考基准、日常Home/TCP/模型/配置、声明和新输出目录应分别核对。业务验收和工作区分析使用根 `config/arm/home.yaml` 作为日常目标，另加载 `config/arm/twist_reference.yaml` 作为历史基准；具体参数以当前脚本源码与 `--help` 为准。

## 5 两种参考来源与Home分离后的复用

`tools/analysis/business_node_acceptance.py`必须明确选择互斥的`--checkpoint-file FILE`或旧`--initialize-reference-at-home`。检查点路径还要求`--no-unobserved-motion`和真实存在的文件，纯恢复不自动使能。旧选项中的Home指历史参考姿态，不是新日常返回目标；若其在commissioning日常包络外，工具拒绝启动该初始化流程，不能扩大运动包络绕过。历史参考、日常目标、原始日志和速度/继续资格分别记账；日常目标变化不重标已有绕转。
