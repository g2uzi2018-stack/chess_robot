// 声明基于 URDF 配套几何的逐采样检查，以及桌面接触阶段的局部间隙检查。
#pragma once
#include "chess_robot_arm/core.hpp"
namespace chess_robot_arm {
// 当前 table_contact 仅允许下降/撤离，且垂直行程不超过 0.15 m。
void validateTableContactGoal(const Goal &, const Transform &start, const Config &);
// Limits in base_link, in metres. Without a corridor, only the floor applies.
struct TcpCorridor {
  Eigen::Vector2d center;
  double max_z, radius;
};
std::optional<std::string> tcpPathViolation(const Plan &, const chess_robot_twist::Model &,
                                            double min_z, const std::optional<TcpCorridor> &);
// 使用同一 URDF 导出的几何做离散采样检查，不代表连续碰撞或现场标定结果。
// FCL 对象含可变位姿，内部互斥锁串行保护整次检查。
class GeometryGuard {
  struct Impl;
  std::shared_ptr<Impl> impl_;

public:
  GeometryGuard(const Config &,
                std::shared_ptr<const chess_robot_twist::Model>);
  void check(const Joints &) const;
  // Only moving finger hulls may use configured (at least 2mm) target-local clearance.
  // Caller must restrict this to a checked vertical DESCEND/RETREAT operation.
  void checkTableContact(const Joints &, const Eigen::Vector2d &target_xy) const;
};
} // namespace chess_robot_arm
