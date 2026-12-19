# 扫描与抓放

从项目根目录执行，先 `source tools/env.sh`。节点接口见 [ROS 接口](../ros_interfaces.md)。

## 1 配置和入口

| 配置 | 用途 |
| --- | --- |
| `config/scan/scan.current.json` | 20 cm 相机离台面、17 点扫描方案 |
| `config/scan/scan.site.json` | 现场演示采用的扫描配置；guard_file 用于任务层几何计算 |
| `config/scan/scan.home-height.json` | 六点观察方案，非默认 |
| `config/pick/demo.current.json` | 叠放基线 |
| `config/pick/demo.row.current.json` | 排一行基线 |
| `config/pick/demo.row.live.json` | 当前工作区现场演示参数；不等同于两个基线 |

扫描仅规划：

```bash
ros2 run chess_robot_tasks scan_controller --config config/scan/scan.current.json --output runs/scan_NEW
```

执行扫描需要显式 `--execute`。正常完成回 Home 并确认停稳；故障或停止未确认时不自动发 Home。
每点按配置等待新鲜 scene 数据，采用驱动停稳速度与持续时间，并保留 0.6 s 成像等待、1 mm 视角位置要求。速度或短时反馈异常清零等待和本次窗口，沿用原总截止时间。确认条件由 `scan_controller.py` 和所选 JSON 决定；对应规则在所选配置和源码中维护。

抓放入口为 `bash src/chess_robot_tasks/scripts/run_once.sh --config config/pick/demo.current.json --output runs/pick_NEW --preflight`。输出目录须尚不存在，上级目录须存在。排一行改用相应的 row 配置。

- `--preflight` 只读检查当前反馈与参数。终端与 `preflight.json` 中的 `arm_ready` 和 `configuration_blockers` 分别表示机械臂检查结果与执行配置问题。`audit.json` 只记录离线审核。
- 改用 `--execute` 发起实体抓放，不能同时传 `--scan-result`。执行入口在启动张爪、回 Home 或续作前检查原有条件。仅 `supervised_flat_table` 支持执行，缺少必需测量值等原因见 `audit.json` 的 `blockers`。修正所选配置后用新目录重新发起。演示脚本另有独立的设备准备阶段。
- 常规执行重新扫描。续作可从 `remaining_search_targets` 或有效的 `completed_scan_file` 取得搜索提示，抓取前仍须重新测量。人工扶持和稳定性观察按请求标识回复 `decision=confirmed`。
- `--observe-alignment` 需要 `--scan-result`，`--observe-centers` 可不提供。两者都会移动机械臂。
日常演示、自动准备、正常停机及恢复命令见 [演示操作](demo-speed.md)。

## 2 数据与状态

业务输出包括所选配置、动作事件、逐视点测量和结果，保存到指定 `runs/<批次>/`。
每个视点的 `*-scene.jsonl` 保留整次采样。若停稳窗口重置，对准和未定位目标复核仅使用对应 `*-summary.json` 中 `independent_frames` 指定的最后一段帧。任务从所选配置和当前驱动参数计算目标。
手眼采用值保存在 `data/handeye/`，排棋启动时读取标定文件。

`run_speed_demo.sh` 仍调用现有现场机械臂服务及其运行配置；工作区源码和已运行节点分别管理。
工作区与现场冻结视觉版本存在差异，不能把本次开发构建视为整机功能验收。
