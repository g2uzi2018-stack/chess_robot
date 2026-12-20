# 排一行演示与设备恢复

以下入口从 Jetson 项目根目录执行，开发构建见根 README。
源码归属为 chess_robot_tasks；日常仍沿用现有 `chess-robot-arm-contact-2mm-20261105.service`，其已加载服务、冻结安装与 `.runtime/` 存档没有随目录整理切换。

## 开发版整套实机排棋

从项目根目录运行。开发版在本机 ROS domain 92 中使用 `install/dev` 的统一接口。先正常退出占用机械臂、夹爪和相机的其他会话。

```bash
bash src/chess_robot_tasks/scripts/run_dev_site.sh check
bash src/chess_robot_tasks/scripts/run_dev_site.sh start
# 桌面就绪、空爪、手已移开，且操作者确认存档后无未观测运动时执行
bash src/chess_robot_tasks/scripts/run_dev_site.sh row --no-unobserved-motion
```

`start` 拉起独立的用户服务，相机使用安装配置的手动曝光，夹爪启用真实 TCP 透传命令，网页使用回环地址 8088、8089，预览、叠加渲染和象棋控制台为可选服务，启动异常只记警告。机械臂启动时使用显式恢复，业务由 `row` 发起。它先调用 `startup prepare` 检查停稳反馈、恢复参考，按需使能、初始化夹爪，空爪低位时先竖直撤离，再张开夹爪、回 Home，再按 `config/pick/demo.row.live.json` 扫描、抓放并复核。若已经有有效参考，可省略停机历史声明。请按当前现场事实传入声明。

使能阶段若报 `Control Mode Is Not Tcp`，可在机械臂下使能、停稳后从 Jetson 远程切换。先交接控制连接，待 `RequestControl()` 成功并读回 `0,{4},RobotMode();`，再按上面的启动步骤运行。若同时出现 `checkpoint is dirty`，仍须单独处理停姿存档。[TCP 控制模式切换](arm-maintenance.md#requestcontrol)

### 开发栈任务入口

| run_dev_site.sh 子命令 | 行为 |
| --- | --- |
| check / start | 核对安装和资产 / 启动开发栈及本机象棋控制台 |
| row [--force] | 既有五子摆线，按需强制回程 |
| home / force-home | 恢复参考回 Home / 现场监督下独立重建参考回 Home；force-home 与 row --force 一样先补起缺失单元 |
| scan / calibrate | 扫描工作区 / 四车标定棋盘 |
| setup | 复位标准开局 |
| game-start [--robot-side red\|black] | 核对开局并建立人机棋局；身份未识别时经目视确认可加 --accept-unverified-identity |
| game-turn | 扫描推断人走棋、机器人走棋或恢复未完成走法 |
| shutdown | 准备空爪、回 Home，停稳后停止服务 |

实体任务可加 `--no-follow`，输出 unit 和 log 的 JSON 后返回。启动机械臂时按生效关节速度和加速度上限生成 runs 中的 speed-profiles.yaml，五档各取最小轴限值的 1/5～5/5。棋盘任务通过 `--speed-level 1..5` 选择，默认二档；扫描、高空与 Home 使用所选档，接触段仍为 table_contact，准备与摆线仍为 roundtrip_low。若驱动没有加载五档，正常停机后用 start 重启。

控制台和 CLI 使用同一实体任务互斥入口。任务单元 KillMode=control-group，停止上限 90 s，停止信号送达执行进程；退出码及任务结果以批次文件为准。网页操作见[象棋控制台](web-panels.md)。

### 现场监督的强制回 Home 启动

操作者确认夹爪空、整段关节回程畅通，腕部线缆允许回到标定零位，人员已离开运动区且实体急停有人值守时，可独立强制回 Home 或直接启动五子摆线。

```bash
bash src/chess_robot_tasks/scripts/run_dev_site.sh force-home
bash src/chess_robot_tasks/scripts/run_dev_site.sh row --force
```

`--force` 会按需拉起开发服务，读取停稳和夹爪反馈，将控制连接交给独立维护工具。控制柜须处于模式 4 或 5；模式 4 可按需申请 TCP 控制并使能。该入口保留控制柜故障。回程直接向控制柜发送正式 Home 六轴目标，使用维护配置中的速度和加速度（现场均为 5%）。回程跳过业务扭转历史和桌面路径规划，操作者须在运动前判断整段回程是否畅通。在 Home 容差内时省略该运动。

历史检查点在 `runs/demo_startup_*/previous-arm-checkpoint.save` 归档。发出直接回程时，同目录保留 `direct-home-feedback.csv`。驱动接回控制后，以新鲜六轴反馈核对 Home 和开发标定参考，最大关节偏差须在 0.0005 rad 内。新参考初始化成功，且驱动反馈空闲、参考有效、连续停稳后才开始扫描和抓放。回程结果不明会终止本次业务。日常摆线沿用已有参考时省略 `--force`。

启动时会打印 `runs/dev-site-*` 目录。各节点的标准输出和错误写入其中的 `arm.log`、`gripper.log`、`vision.log`、`perception.log`、`renderer.log`、`console.log` 和 `preview.log`。

机械臂加载现场 `.runtime/arm.yaml`、根 Home、开发历史基准、桌面接触参数、`runs/row_lower_1mm_20261105_01/guard2.override.yaml` 和演示速度配置。现场配置中的 URDF 路径应指向当前安装模型；入口按实际 Action 和 Topic 就绪情况启动任务。驱动按当前模型、历史基准相位和实测端点维护唯一的 `.runtime/arm-checkpoint.save`。识别引擎和推理库路径来自 `config/pick/dev_site.yaml`，实际文件须存在。现场冻结服务继续保留原入口。

排棋在独立的 `chess-robot-dev-row.service` 内执行。命令显示本轮 `runs/dev-row-*/operator.log`，退出码在同目录的 `exit-code`；准备结果在 `runs/demo_startup_*/startup-result.json`，抓放结果在打印的本轮目录下 `row/run-result.json`。SSH 断开或关闭日志窗口时服务仍可运行，先核对该 unit 和批次日志再作后续操作。现场紧急情况使用实体急停。

开发版 `row` 默认启用 `config/pick/dev_site.yaml` 的 `row_speedups`。可重复传入 `--speedup` 以替换整组默认项，把默认列表设为空列表可恢复原流程。启用项记录在本轮 `run-result.json` 的 `demo_config.row_speedups`。

| 选项 | 行为 |
| --- | --- |
| `--speedup startup` | 排棋进程启动时复用经新鲜反馈确认的已张空爪和正式 Home。夹爪开度和 Home 关节超出各自原容差时仍走原动作。前置设备准备和参考恢复照常执行。 |
| `--speedup retreat` | 确认释放后，先沿原撤离方向到 `hover_tcp_base_z_m`（现场 140 mm），随后执行原到位和几何复核。如果未满足现有观察位姿容差，照常执行补偿移动。 |
| `--speedup between-picks` | 从本轮上一枚已完成几何复核的空爪状态直达下一枚的观察位。首枚、原位复核占位棋子、恢复及重扫仍走原入口。直达只在明确几何拒绝、未发点、轨迹为空且已重新确认停稳时改走 Home。 |
| `--speedup scan-order` | 按扫描配置的 `alternate_view_order` 访问相同的所有视角，补看仍按原配置顺序挑选。每个新行程由原规划器检查，拒绝后按原扫描故障流程收尾。 |
| `--speedup guarded-moves` | 让机械臂在发点前检查实际轨迹的持物高度下限或补看走廊。需要当前安装和运行中的机械臂都提供 `/arm/move_guarded`，入口会在准备设备前查验。任务端继续监控持物、实时高度和新鲜反馈。 |

变更机械臂接口后，在现场正常停机、相关进程退出后再构建 `chess_robot_interface` 和 `chess_robot_arm` 至 `install/dev`，并按本页入口启动开发版。旧版服务可运行 `startup`、`retreat`、`between-picks` 和 `scan-order`。已运行的驱动不会自行重新加载新构建。

任务结束且设备适合正常停机时，从项目根运行：

```bash
bash src/chess_robot_tasks/scripts/run_dev_site.sh shutdown
```

该命令准备空爪、回 Home，等待驱动反馈参考有效、空闲且连续停稳后停止服务，输出 `SHUTDOWN_COMPLETE`。停稳存档由驱动维护，恢复时按驱动实际存档校验结果处理。出现失败或物品仍在夹持时，按本轮日志和设备实况处置。

## 1 运行入口

```bash
cd /home/kuang/workspace/chess_robot
bash src/chess_robot_tasks/scripts/run_speed_demo.sh row
```

| 操作参数 | 实际行为 |
| --- | --- |
| prepare（兼容名 recover） | 拉起当前机械臂服务，恢复参考，按需初始化/张爪并回 Home |
| row | 先准备，再扫描、选择棋子、抓放及复核 |
| scan | 先准备，再执行现场扫描配置 |
| vertical | 准备后执行空爪竖直往返，会运动 |
| activate | 确认参考有效、空闲和停稳后重启同一机械臂服务，再恢复参考并记录实际速度参数 |
| shutdown | 空爪/Home/实际停稳确认后停止服务；驱动维护停稳存档 |

恢复时只有确认停机后没有手动拖动、碰撞等未观测运动，才附加 --no-unobserved-motion。
执行 row 前准备桌面、移开手并确认空爪；目标行已有棋子时按占位策略处理。

准备可能使能、初始化夹爪、张爪和移动到 Home，不是只读检查。
参考恢复失败时不进入后续步骤；不自动清零历史、不回退旧存档，不重试结果不确定的设备命令。
中断和故障处理沿用源码现行流程；取消回执不能单独证明实体停稳。

## 2 配置和当前行为

| 内容 | 配置入口 |
| --- | --- |
| 扫描、空中移动、Home 与接触段速度 | config/arm/demo-speed.yaml |
| 槽位、高度、力度、观察、近邻和占位策略 | config/pick/demo.row.live.json |
| 日常 Home / 独立历史基准 | config/arm/home.yaml / config/arm/twist_reference.yaml |
| 扫描点和资格 | 所选 JSON 的 scan_config；现场演示仍引用 config/scan/scan.site.json |

1. **占位**：当前 row_occupied_policy=occupant_first。当前槽位占位者优先；标准位置且独立复核通过的棋子可计入完成。多重占位按现行流程选择后续空槽，不能用原来的 skip 说明代替它。
2. **观察**：不明确时按 active_observation 的方向、偏移和高度范围补查；缺证据与明确占位分别处理。具体数值以所选 JSON 为准，不在文档另维护一套默认值。
3. **近邻和朝向**。五子摆线在 `demo.row.live.json` 中用 `pick_view_side_m` 设置中心观察正方形的完整边长，现场为 0.08 m。每帧把正方形和当前朝向下含误差余量的完整夹指轮廓分别投影到图像。未定位的检测框与其中任何一个相交都要复核，旧外接矩形的空角可放行。已定位邻棋继续按中心距和夹指方向检查。下降前仍有遮挡时，程序记录 `PICK_VIEW_RECHECK`，在已配置的重试次数内尝试下一个高位朝向，重新对准并采集新画面。
4. **复核**：row_verification、pick_target_observation 和 target_recheck_attempts 分别定义对应窗口和次数。保留未完成和待确认结果，不以程序退出代替成功落位。
5. **生效位置**：参数修改后核对实际进程读取值。`config/scan/scan.site.json` 中 `guard_file` 指向 `data/arm/table_contact_2mm.yaml`，驱动的实际几何约束由 `safety.model_file` 决定；任务层以各自几何模型计算夹指和持物净空。启动报告记录当前速度、加速度和 ServoJ 参数。

调度实现为 src/chess_robot_tasks/chess_robot_tasks 下的 demo.py、ros_io.py 和 startup.py。
停稳读取驱动 `tolerances.stationary_rad_s`、`tolerances.dwell_s`，恢复前使用 `checkpoint.stopped_dwell_s`。采图保留连续停稳 0.6 s 成像等待和各自的视角精度。单帧超速或短暂反馈中断清零计时、重采当前窗口并沿用原总截止时间；参考失效、持续失去反馈超过 `reference.max_feedback_gap_s` 或真实越限时结束本次任务。

## 3 记录与排错

准备记录为 runs/demo_startup_*/startup-result.json，摆放记录为 runs/row_speed_*/run-result.json。
现场绕转存档仍为 .runtime/arm-checkpoint.save，审计仍由现有驱动维护，不复制另一份存档续写。
失败时从本轮阶段、原始原因和相关节点日志追查；“视觉不可用”“恢复失败”本身不是根因。

工作区与现场冻结视觉版本不同，开发构建检查不能代替整机验收。
原有操作演变和各次实体结果保存在 [历史记录](../../runs/records/operations/demo-speed.md)。
