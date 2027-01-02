#ifndef TOOLS__TRAJECTORY_HPP
#define TOOLS__TRAJECTORY_HPP

namespace tools
{
// 弹丸气动参数（单位均为国际单位）。
// 二次阻力模型：a_drag = -k * |v| * v，其中
//   k = rho * Cd * A / (2 * m) = rho * Cd * pi * D^2 / (8 * m)  [1/m]
// 换 17mm / 42mm 弹丸只需替换 mass_kg / diameter_m / drag_coefficient。
struct BulletParams
{
  double mass_kg = 0.0032;              // 弹丸质量，kg
  double diameter_m = 0.017;            // 弹丸直径，m
  double drag_coefficient = 0.50;       // 空气阻力系数 Cd（无量纲）
  double air_density_kg_m3 = 1.225;     // 空气密度，kg/m^3

  // 参数是否物理有效（用于配置校验）
  bool valid() const;

  // 由质量、直径、Cd、空气密度换算二次阻力系数 k，单位 1/m
  double drag_k() const;
};

struct Trajectory
{
  bool unsolvable = true;
  double fly_time = 0;  // 飞行时间，s
  double pitch = 0;     // 抬头为正，rad
  double drag_k = 0;    // 本次解算使用的阻力系数，1/m；0 表示真空抛物线

  // 不考虑空气阻力的低伸弹道（保留给旧调用方与标定对照）
  // v0 子弹初速度大小，单位：m/s
  // d 目标水平距离，单位：m
  // h 目标竖直高度，单位：m
  Trajectory(const double v0, const double d, const double h);

  // 考虑二次空气阻力的低伸弹道：方程
  //   dx/dt = vx, dz/dt = vz
  //   dvx/dt = -k * |v| * vx, dvz/dt = -g - k * |v| * vz
  // 用固定步长 RK4 积分 + 对俯仰角二分求低伸解；k 由 bullet 换算。
  // 不可达、参数非法或超出俯仰搜索范围时 unsolvable = true。
  Trajectory(const double v0, const double d, const double h, const BulletParams & bullet);
};

}  // namespace tools

#endif  // TOOLS__TRAJECTORY_HPP
