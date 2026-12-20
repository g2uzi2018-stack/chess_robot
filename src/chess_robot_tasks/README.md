# 扫描与抓放任务

本包通过公开 ROS 接口编排扫描、抓取、排一行、叠放和设备准备，不实现设备通信或视觉算法。
`scan_controller.py` 负责扫描；`demo.py` 负责流程；`ros_io.py` 连接 arm、gripper、scene；`startup.py` 负责既有准备流程。`xiangqi_rules.py`、`xiangqi_engine.py` 提供纯 Python 规则和引擎；`board_model.py` 负责棋盘标定、清点和抓放规划；`board_tasks.py` 编排棋盘扫描、标定、开局摆棋及人机对弈；`console.py` 提供 HTTP 界面（web/console）；`dev_site.py`、`dev_site_assets.py` 管理开发栈、任务和速度参数。开发版按次选择排棋节拍选项，见[演示操作](../../docs/operations/demo-speed.md#开发版整套实机排棋)。

从项目根目录构建：`bash tools/build.sh --packages-up-to chess_robot_tasks`，然后 `source tools/env.sh`。
纯规划扫描：`ros2 run chess_robot_tasks scan_controller --config config/scan/scan.current.json --output runs/<新批次>`。
抓放参数见 `bash src/chess_robot_tasks/scripts/run_once.sh --help`。使用 `--output` 指定新目录。`--preflight` 只读检查，终端和 `preflight.json` 同时给出反馈与配置问题。`--execute` 在首次动作或续作前检查执行配置。`--observe-alignment` 和 `--observe-centers` 也会移动机械臂。
现场演示入口：`bash src/chess_robot_tasks/scripts/run_speed_demo.sh`，无参数只打印用法。

开发版整套实机入口为 `bash src/chess_robot_tasks/scripts/run_dev_site.sh check|start|row|home|force-home|scan|calibrate|setup|game-start|game-turn|shutdown`，预览、渲染、象棋控制台为可选服务，各子命令及现场确认方法见[演示与恢复](../../docs/operations/demo-speed.md)。

项目配置在 `config/scan/`、`config/pick/`、`config/board/board.yaml`；输出在显式指定的 `runs/<批次>/`。
完整操作和现有动作条件见 [抓放操作](../../docs/operations/pick-place.md)、[演示与恢复](../../docs/operations/demo-speed.md)。
接口见 [ROS 接口](../../docs/ros_interfaces.md)。构建此包不启动或切换现场服务。

扫描、抓放与设备准备按阶段记录 ROS 日志，复用已有 task_id；大数组保留在批次资料中。阶段输出不表示动作已经完成，详见 [日志说明](../../docs/operations/logging.md)。
