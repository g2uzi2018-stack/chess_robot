# 机械臂日常启动、Home更新、历史恢复与故障定位

## 1 先核对实际安装与状态

源码、安装和正在运行的进程是三个版本层次。提交或push不会替换已运行二进制；旧报告的PID、SHA与安装前缀仅是冻结证据。
本现场默认使用ROS domain90与localhost模式，检查时先读当前service和安装选择：

```bash
cd /home/kuang/workspace/chess_robot
prefix="$PWD/install/dev"
if [ -f .runtime/arm-install-prefix ]; then
  IFS= read -r prefix < .runtime/arm-install-prefix
fi
printf '%s\n' "$prefix"
systemctl --user show chess_robot_arm.service --property=ActiveState,SubState,MainPID,ExecStart
source /opt/ros/humble/setup.bash
source "$prefix/setup.bash"
export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1
ros2 param get /chess_robot_arm feedback.freshness_s
ros2 param get /chess_robot_arm feedback.publish_hz
ros2 topic echo /arm/state --once
```

反馈新鲜、参考有效、非模拟、无活动任务与停稳是不同条件，不能只看进程存活。
`checkpoint=durable stopped save ready`表示该次干净存档完成；执行器状态另看mode/actuator诊断，参考有效不等于已使能或可运动。
1.0s是反馈有效窗口，100Hz是可配置的ROS发布频率，两者均不是控制器原始采样率。发布不能刷新旧源时间戳。

## 2 日常Home与历史参考分开保存

| 内容 | 配置与含义 | 更新规则 |
|---|---|---|
| 日常返回目标 | `config/arm/home.yaml`，`home.joint_positions_rad` | 已选用新采集姿态；更新目标不清零历史 |
| 采集来源 | 本次采集目录的 `home_reference.json` 和 `feedback.csv` | 随采集保存；根配置中的历史来源 JSON 保留原采集记录 |
| 安装参数 | 安装区 share/chess_robot_arm/config/home.yaml | 构建直接安装根 Home 正式源 |
| 扭转历史基准 | `config/arm/twist_reference.yaml`，`reference.joint_positions_rad` | 保留原v1历史参考；日常Home采集不修改它 |

返回目标用于HOME规划、候选seed和相对Home的探索包络；历史基准用于完整展开相位、初始化、原始audit重放和检查点相位校验。
旧参考数值继续作为历史坐标基准，不再作为日常返回目标。改变返回目标没有让线缆在物理上解绕，因此不能把扭转归零。

同一历史基准下更新日常目标不需要迁移或重写检查点，只需受控重新加载新目标。
schema 1 检查点验证文件 SHA、可恢复标记、时间戳、关节、previous_phase 与 local；Tracker 核对当前模型及历史基准相位一致性，State 核对实测端点。旧文件中的 identity 字段可被忽略。更换历史基准仍需物理校准与历史重建流程。

## 3 更新日常Home

维护采集程序是独立 CMake 构建；`--apply` 将候选目标原子替换到根 Home。构建入口为：

```bash
bash tools/arm/build.sh
```

1. 在维护窗口先核对设备与反馈连接所有权，停止安排新任务。维护采集工具直接读取控制器反馈；不发送写命令不代表可以与活跃连接争用。
2. 在确认的新目标姿态停稳后采集。默认只保存候选：

   ```bash
   bash tools/arm/arm_capture_home.sh --output-dir runs/new_home_candidate
   ```

3. 确认候选姿态后，可在停稳的新目标姿态下执行 `bash tools/arm/arm_capture_home.sh --output-dir runs/new_home_apply --apply`。正式目标由根 Home YAML 维护，本次采集目录保留原目标备份、来源 JSON 和原始采样。节点检查 joint1～joint6 的顺序、有限值和 URDF 范围。
4. 参数在启动时加载，普通 arm.launch.py 从安装目录读取 Home，变更后先重新安装配置。

更新日常Home不调用`initialize_reference`。该服务只能在历史参考姿态且明确可重建真实参考时使用；位置接近本身不能证明没有未观测整圈。

## 4 停稳存档与受控启动

健康、有参考、空闲的mode4/5持续停稳约1s后可保存完整展开相位；静止周期约10s，动作/观察运动后的停稳尽快保存。
断电前确认最近干净存档已经持久化；动作发送前先持久化dirty标记，运动中掉电、坏档、脏档或缺历史不自动放行。

原位恢复还要求操作者真实确认断电期间没有移动、存档相位与当前模型及历史基准一致，且新鲜连续停稳端点匹配。
端点默认容差 0.005 rad，用于恢复和空闲位移检测；单帧速度尖峰只影响停稳计时，mode 7 或超出存档端点容差才标记观测到运动。标记写失败报告诊断，并保留实测历史。

确认没有其他控制所有者，且当前启动策略符合本次维护目的后，才启动一个实例。直接参数加载方法见[机械臂包](../../src/chess_robot_arm/README.md)，现场覆盖可选择 .runtime/arm.yaml、根 Home 和根历史基准。`bash tools/arm/run_with_checkpoint.sh` 按第 1 节选择安装前缀并加载现场配置、根 Home 和历史基准。现场服务若另选前缀，查看话题时改为加载实际服务对应的安装。

`checkpoint.enable_after_restore=false`为纯历史恢复，不发GetErrorID/EnableRobot；mode4可保存/恢复历史，不要求先使能。
若显式配置为true，启动可能检查报警并发送使能，因此不能当作只读探针。使能失败单独报告；仅新的连续可信停稳端点确认可保留历史，gap、跳变或不可信确认仍失效，不自动反复重试。
恢复历史不等于运动就绪；后续动作仍须满足原来的反馈、mode、几何、扭转与任务准入条件。

## 5 故障定位与维护边界

- 保留`.runtime/arm-checkpoint.save`、现场配置和诊断。坏/脏/相位或端点失配不回退旧档，不在任意当前位置清零参考。
- exploration 模板反馈有效期 1.0s，commissioning 模板 0.1s。实际反馈不新鲜时暂停执行资格并清停稳计时；控制器时间回退接受为新 epoch，重复时间戳丢弃。主机收帧间隔超过 reference.max_feedback_gap_s（默认 1s）或 Tracker 步长不连续才作废历史。ServoJ ACK 0.15s、普通命令 500ms、Stop ACK 1500ms 各自独立。
- `.runtime/audit/`每流默认64MiB/16段（含活动段），独立异步诊断；文件自然增长或checkpoint周期变化不表示有人操作设备。
- Stop 回执异常继续等待新鲜 mode 4/5 的低速实测 dwell；总预算内仍不能确认停稳才返回 `STOP_FAILED`。空闲后达到新鲜停稳 dwell 自动解除 Stop 闭锁或命令会话故障，不自动重发动作。夹爪没有已验证的独立停止接口，退出/超时也不保证物理停止。
- 清错、使能、直接MovJ Home与采集工具见[维护说明](arm-maintenance.md)。直接Home绕开业务路径/防绕转检查，不是日常恢复步骤。
- 旧客户端可能自检0.1/0.2s或自建节点；读取当前参数并核对所有权后再适配，不改旧报告冒称当前资格。

## 6 证据如何使用

[验证索引](../../runs/records/validation/README.md)区分原1秒窗口、后续100Hz/下降记录、历史恢复及本次版本。
[恢复状态机与视觉解耦](../../runs/records/validation/history-vision-decouple-20261101.md)和[历史audit恢复契约](../../runs/records/validation/reference-recovery-history.md)保留原版本范围；其中“当时未加载”的陈述不能替代当前进程核对。
实体掉电、真实运动范围、TCP精度和自动夹取须另有相应实测；离线测试、部署成功或网页GET成功不能替代它们。
