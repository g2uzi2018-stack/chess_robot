# 机器人控制台与局域网网页操作

## 1 页面与节点职责

| 页面 | 本现场地址 | 节点 / 服务 |
|---|---|---|
| 图像预览 | <http://192.168.30.26:8088> | `preview_node` / `chess_robot_preview.service` |
| 机器人控制台 | <http://192.168.30.26:8089> | `panel_node`、`gripper_node` / `chess_robot_console.service` |
| 检测叠加图 | 8088中的对应通道 | `tracking_preview`；识别与场景处理另为独立进程 |

普通导航、设备切换、页面刷新和GET状态请求不发送控制命令。离开控制页会停止追加夹爪点动，最后已发出的小步仍可能完成；页面关闭不构成物理急停。
换网段或设备时需检查跨页链接；仅转发8089不会同时转发8088。网页无账户体系，只用于可信本机/局域网，远程使用SSH转发。

## 2 工作区、安装与只读检查

源码合入不自动切换现场节点；实际安装和配置以service、进程参数与发布记录为准。

```bash
systemctl --user show chess_robot_console.service chess_robot_arm.service \
  chess_robot_preview.service --property=ActiveState,SubState,MainPID,ExecStart
cat /home/kuang/workspace/chess_robot/.runtime/arm-install-prefix
```

现场服务使用 `ROS_DOMAIN_ID=90`、`ROS_LOCALHOST_ONLY=1`。`run_dev_site.sh` 启动的开发节点使用 domain 92。检查对应服务的实际入口和进程，避免启动第二实例。现场配置备份见[发布记录](../../runs/records/validation/project-release-20261102.md)。

本现场网页绑定AGX的LAN地址，不必同时监听127.0.0.1。诊断时绕过HTTP代理直连实际绑定地址；本机回环连接拒绝或代理连接失败不等于节点故障：

```bash
curl --noproxy '*' --max-time 5 -fsS http://192.168.30.26:8088/ -o /dev/null
curl --noproxy '*' --max-time 5 -fsS http://192.168.30.26:8089/api/state
curl --noproxy '*' --max-time 5 -fsS http://192.168.30.26:8089/api/arm/state
```

GET成功仅证明相应HTTP路径可访问。夹爪连接和反馈正常但尚未初始化时，节点可以健康而MOVE前提仍不满足；不要为了证明健康自动初始化。机械臂同样分别检查反馈、参考、mode与busy。
相机运行时不重复打开USB；已有夹爪驱动时使用单独 `panel.launch.py`。组合 `manual_panel.launch.py` 默认启动 hardware.yaml 真实只读夹爪；显式指定 gripper_config 为 mock.yaml 才使用模拟。面板配置中的 `enable_control` 是手动控制总开关，false 为只读。
重启控制台会同时影响夹爪驱动；先核对空闲与夹持状态、当前脚本是否自动初始化，以及设备控制权。重启不等于物理停止或故障已恢复。

## 3 六关节控制

机械臂页显示J1～J6实测角度，−/＋根据最新反馈走一步，默认1°、可调0.1～5°；输入数值后需点击该行执行。按住不连续运动，一次仅变更一轴且不超过10°。

面板使用 /arm/joint_states 最新实测位置及其原始时间戳向 `/arm/move_joints` 发送预期起点和目标，默认 profile 为 low。面板控制启用、参考有效、ArmState 新鲜（≤1 s）、机械臂及夹爪空闲、关节位置与 Action 可用时允许发送。停稳、模式、起点、限位、几何、扭转和到位由机械臂驱动判断并返回结果。机械臂与夹爪执行互斥，机械臂反馈无效不阻止夹爪按自身反馈操作。两类操作结果未知时等待迟到的有效结果或设备持续 2 s 新鲜空闲反馈，恢复接单并保留结果未知提示；不自动 Home、使能、清错或重发。

## 4 夹爪点动

1. 核对连接、真实设备标志、反馈年龄、初始化和忙闲。初始化会产生物理动作，已初始化时不应为了刷新状态再次初始化。
2. “收拢/张开”短按走一步，默认20 raw，步长1～100 raw；按住350ms后，只有前一步成功且收到对应有效开度才追加下一步，不排队。
3. 松开、移出、触控取消、失焦、页面隐藏、断线、反馈过期、接触/故障或其他客户端请求都会停止追加，恢复后需重新按住。
4. 指定开度、力值或滑条的编辑本身不发送命令；点击发送后仍需等待Action结果。

0为闭合方向，1000为全开方向；raw不是毫米。力设定默认20%、现场上限30%，不是实测牛顿值。普通位置命令使用 `require_contact=false`；接触反馈或到位不能证明棋子夹牢，实际夹持由操作者观察。

驱动初始化中位置参考尚未建立时发布未知开度，等待两个新鲜、合法、停稳的完成样本；正常状态的超范围检查保留。通信异常、发出后超时或关闭不会自动重放位置/力命令。结果不明后，驱动空闲轮询连续两次取得新鲜有效且静止反馈即恢复接单。
当前没有已验证的独立夹爪停止寄存器，Action取消明确拒绝；断网、超时或节点退出均不保证物理停止，不自动张开或断电。

## 5 接口、维护与访问

- 控制台只复用机械臂与夹爪的ROS接口，不直接访问控制器或RS485。
- `/gripper/command`是MoveGripper Action，`/gripper/state`为状态topic。协议、返回码及反馈年龄见[夹爪包](../../src/chess_robot_gripper/README.md)。
- `GET /api/state`与`GET /api/arm/state`只读；POST需要同源检查、本次server_id与`X-Panel-Request: 2`。HTTP 202仅表示请求登记，不代表实体成功。
- preview启动时缓存安装网页；网页文件改变后需在正常维护窗口加载新版本。`chess_robot_preview.service`包含相机与预览，重启会影响采集，不能当作普通网页刷新。
- 参数见 [panel 包](../../src/chess_robot_panel/README.md)，实际安装以服务配置和运行进程为准。机械臂 Home 与历史恢复见[日常操作](arm-quickstart.md)。

```bash
ssh -p 6021 -L 127.0.0.1:8088:192.168.30.26:8088 \
  -L 127.0.0.1:8089:192.168.30.26:8089 kuang@119.45.181.86
```

跨页链接仍可能指向现场LAN地址。远程设备无法路由到LAN时，分别打开本机8088/8089入口，或按实际网络调整链接。
