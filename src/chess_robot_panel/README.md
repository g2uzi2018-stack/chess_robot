# 机械臂六关节与夹爪控制面板

C++17 / ROS 2 Humble。`panel_node` 在 AGX 提供浏览器界面，通过现有
`/gripper/command` MoveGripper Action 下发指令，订阅 `/gripper/state`。
使用者目视判断激光笔是否夹牢，所有 MOVE 均为 `require_contact=false`。

## 六关节控制与设备切换

网页名称为“机器人控制台”，页头可切换机械臂和夹爪。切换只改变显示，不发送命令；切换设备会停止追加夹爪点动，切回后不会自动恢复。

六行 J1～J6 显示实测角度（°）。− / ＋ 根据当前反馈移动一步，默认 1°，步长可设 0.1～5°；按住不会重复运动。也可输入目标角度，再点击该行“执行”；输入或按回车本身不发送目标，状态刷新保留未提交输入。

`GET /api/state` 包含 `arm`、`arm_config`、`arm_command`；`GET /api/arm/state` 提供独立机械臂快照。`POST /api/arm/joint` 接收 `{request_id, server_id, joint_index, target_deg}`，joint_index=0～5。后端分别订阅 `/arm/state` 与 `/arm/joint_states`，取得最新关节位置及其原始时间戳，将角度转成 rad，经 `/arm/move_joints` MoveJoints Action 发送，其他关节保持当前实测值。

### 实测状态与准入

`enable_control=true` 允许真实或模拟机械臂与夹爪的显式手动操作，false 时为只读展示。包内 panel.yaml 默认 true。开发栈不再启动此面板，8089 使用象棋控制台。机械臂按钮要求最新 ArmState 新鲜（≤1 s）、参考有效、设备空闲、面板无在途机械臂或夹爪指令、夹爪空闲，同时需要有效关节位置和可用的 Action。单次改变不超过 `arm_max_delta_deg`（上限 10°），默认 profile 为 low。停稳、控制器模式、预期起点、限位及几何等由 MoveJoints 驱动检查，结果说明在网页显示。

夹爪操作与机械臂执行互斥，机械臂反馈过期或参考无效时仍可按夹爪自身反馈操作。动作结果未知时等待有效的迟到结果，或根据对应设备持续 2 s 的新鲜空闲反馈恢复接单并提示结果未知。面板不会自动 Home、初始化、使能、清错或重发。

## 网页入口

- [机器人控制台](http://192.168.30.26:8089)：当前页头“图像预览”跳转到8088。
- [相机预览](http://192.168.30.26:8088)：页头“机器人控制台”返回8089，均在当前标签页跳转。
- 页面跳转只切换网页，不会发送夹爪命令；离开控制页会结束连续点动的追加，最后已发出的步进仍可能走完。
- 当前链接面向此AGX的局域网地址；仅有8089的SSH转发不会同时转发8088，需要分别配置或直接使用局域网地址。
- 现场入口与维护见[双网页操作说明](../../docs/operations/web-panels.md)，原夹爪面板验收见[10月31日冻结记录](../../runs/records/validation/manual-panel-20261031.md)。

## 操作

大按钮“张开/收拢”短按只动一步，持续按住350ms后连续点动；鼠标、触屏和空格/回车均支持。
松开、移出按钮、失去焦点、页面隐藏/关闭、断线、过期反馈或接触/故障后停止追加，需重新按住才继续。
每一步必须收到本次请求的成功结果和对应有效实际开度后才能发送下一步，不排队；
其他浏览器请求或服务重启也结束当前连续操作。
“指定开度”作为默认收起的辅助区，输入后点击发送。滑条/输入变化不会发命令。
0 为闭合方向，1000 为全开方向，均为原始单位，并非毫米；力设定百分比并非实测力。
默认 20% 力，上限 30%，超时 5 秒，步进 20 raw。现场先核对开合方向。
点动步长限1..100 raw，默认20；大按钮不再直接发送全闭0/全开1000。
配置中的open_position_raw用于辅助目标输入的初值，close_position_raw不作为大按钮目标。
松开后最后一条已发出的步进指令仍可能完成，不保证物理立即停止。夹持效果由使用者观察。

驱动返回码 12 表示检测到接触、未满足普通位置到位条件，面板保留此结果并提示目视检查。
不会把该结果自动改成“夹牢”。夹爪取消不可用，不提供停止按钮；断网、超时和关闭网页
均不保证停止。初始化有物理动作，只在点击时发送。

## 构建和模拟测试

必须使用同时包含 MoveArm、MoveJoints、MoveGripper 的统一接口包：

```bash
source /opt/ros/humble/setup.bash
colcon --log-base build/colcon_logs build --base-paths src/chess_robot_interface src/chess_robot_gripper src/chess_robot_panel \
  --build-base build/ros --install-base install/dev --executor sequential
source install/dev/setup.bash
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
ros2 launch chess_robot_gripper gripper.launch.py \
  config:=$(ros2 pkg prefix --share chess_robot_gripper)/config/mock.yaml
# 另一终端，同样 source 和 ROS 环境
ros2 launch chess_robot_panel panel.launch.py
```

默认面板绑定 127.0.0.1:8089；启用控制时可操作真实或模拟设备，启动并不发送动作。
通过 SSH 本地转发可访问：

```bash
ssh -p 6021 -L 8089:127.0.0.1:8089 kuang@119.45.181.86
```

浏览器打开 `http://127.0.0.1:8089`。

## 现场使用

复制 `config/panel.yaml` 为现场文件，通过 `enable_control` 选择控制或只读展示；局域网访问可将
`bind_address` 设为 AGX 的具体局域网地址（例如 192.168.30.26），不建议监听所有网卡。
面板与已运行夹爪均使用 `ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1`，不要重复启动夹爪驱动。
夹爪现场配置本身还需 `enable_commands=true`。面板不替驱动改参数或开工具电源；机械臂运动仅通过新增的显式关节操作发送。
HTTP 无账户体系，仅供可信本机/局域网，远程访问使用 SSH 转发，不发布公网端口。

```bash
ros2 launch chess_robot_panel panel.launch.py config:=/absolute/path/panel.site.yaml
```

## 行为和接口

- `GET /api/state`：反馈和年龄、允许操作、配置、最近请求及结果。
- `POST /api/gripper/initialize`：JSON `{request_id, server_id}`。
- `POST /api/gripper/move`：JSON `{request_id, server_id, position_raw, force_percent}`。
- HTTP `Host` 仅允许绑定地址、`127.0.0.1`、`localhost` 或 `[::1]`，非 80 端口须带配置端口。控制 POST 另查同源。
- POST 须有 `Content-Type: application/json` 和 `X-Panel-Request: 2`；旧版1返回403，要求刷新界面，以免旧按钮继续直接全开/全闭。
- server_id 取自本次进程的 GET；进程重启后旧页面的写请求被拒绝。
- 202 仅表示请求登记。状态刷新读到该请求 ID 后，面板显示 Action 的进度或结果详情。
- 同一时刻一个请求，无队列、无自动重试。进程内保存最多4096个请求ID，满后清空旧记录并继续接单。网页每次操作使用新 UUID。
- 相同ID相同参数不再发送，不同参数拒绝。页面刷新/重连不发送命令。
- 后端检查新鲜反馈（包含消息接收后的经过时间）、初始化、命令启用、忙闲及 Action 可用性。
- 消息时间采用同一 AGX 的 ROS 时钟，DDS 传输延迟计入反馈年龄。机械臂 `ArmState` 时间戳须为正且不得在未来。夹爪时间戳非正或超前超过 0.25 s 时，面板拒绝将该反馈用于控制。
- 发出后超时/通信异常或未收结果进入结果未知状态，等待迟到结果或持续 2 s 的设备新鲜空闲反馈恢复接单。客户端超时本身不能证明物理停止。
- 不访问 RS485 或机械臂控制器端口；仅复用两个驱动的 ROS Action。

HTTP 使用 Boost.Beast，单独 I/O 线程与 ROS executor；输入体限制8KiB、连接有读写超时。
所有资源本地安装，无 CDN。
