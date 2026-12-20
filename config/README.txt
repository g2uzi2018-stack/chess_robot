工作区配置

arm/home.yaml：唯一日常 Home 目标源，六轴 joint1～joint6、弧度。构建时安装到 chess_robot_arm 的 config/home.yaml，也可直接作为 ROS 参数文件加载。
arm/twist_reference.yaml：扭转历史基准；更新日常 Home 不修改此文件。
arm/ 下其他配置按具体任务选择；节点默认参数和几何模型见 src/chess_robot_arm/config/README.txt。
pick/、scan/：抓放和扫描任务配置，使用入口见根 README.md。
board/board.yaml：棋盘标定、弃子槽、实测夹指开度与跨度、引擎预算和控制台绑定；棋盘任务启动时读取，抓放高度和容差引用 pick_config。

Home 采集 --apply 原子替换根 Home，采集来源和旧目标备份保存在本次 runs 目录；存档启动工具直接加载根 Home 和历史基准。
