桌面接触 2 mm 守卫数据说明

- 文件：`table_contact_2mm.yaml`
- SHA-256：`86517f6dea4834d06943f8c1ca41643449648e734352438c101824fa2b5289a3`
- 来源：由现场 2026-11-05 批次（`runs/row_lower_1mm_20261105_01/guard.2mm.yaml`）及用户提供的精确原件按字节原样晋升至长期数据目录，未修改内容；相对 `src/chess_robot_arm/config/nova5_ag95_table_contact.candidate.yaml`，其 `table_contact.finger_clearance_m` 为 `0.002` m（2 mm）。
- 适用对象：Nova5 + AG95 末端在 `table_contact` / 现场排一行与扫描演示中的桌面接触与指体近邻几何检查。
- 选择与读取方：
  - `config/scan/scan.site.json` 的 `guard_file` 指向本文件，供 `chess_robot_tasks` 读取以执行传输包络、指体近邻和末端姿态检查。
  - 现场冻结机械臂服务（`chess-robot-arm-contact-2mm-20261105.service`）仍通过 `runs/row_lower_1mm_20261105_01/guard2.override.yaml` 加载原运行目录路径，并由 `scan.site.json` 的 `controller_guard_file` 与运行节点参数 `safety.model_file` 严格比对，两者在 `source_sha256` 中绑定同一校验和。
- 变更约束：不得直接编辑或重写本文件注释/格式，否则会破坏既有 SHA-256 校验。
