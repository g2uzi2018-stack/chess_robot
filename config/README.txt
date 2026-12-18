工作区配置

arm/home.yaml：唯一日常 Home 目标源，六轴 joint1～joint6、弧度。构建时安装到 chess_robot_arm 的 config/home.yaml，也可直接作为 ROS 参数文件加载。
arm/twist_reference.yaml：扭转历史基准；更新日常 Home 不修改此文件。
arm/ 下其他配置按具体任务选择；节点默认参数和几何模型见 src/chess_robot_arm/config/README.txt。
pick/、scan/：抓放和扫描任务配置，使用入口见根 README.md。

旧 Home 采集应用、验证和存档启动工具仍依赖镜像及 taught 字段，当前根配置须通过普通 launch 安装或直接参数加载使用。
