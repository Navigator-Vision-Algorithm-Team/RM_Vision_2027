#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
namespace
{
// 读取可选 ballistic 节：
//   ballistic:
//     model: quadratic_drag        # vacuum | quadratic_drag
//     mass_kg: 0.0032
//     diameter_m: 0.017
//     drag_coefficient: 0.50
//     air_density_kg_m3: 1.225     # 可省略，默认 1.225
// 整节缺省时保持旧真空抛物线，兼容现有配置。
std::optional<tools::BulletParams> load_ballistic(const YAML::Node & yaml)
{
  const auto node = yaml["ballistic"];
  if (!node) {
    tools::logger()->info("[Aimer] ballistic model: vacuum (no ballistic section)");
    return std::nullopt;
  }
  if (!node.IsMap() || !node["model"]) {
    tools::logger()->error("[Aimer] ballistic must be a map with a 'model' key");
    std::exit(1);
  }
  const std::string model = node["model"].as<std::string>();
  if (model == "vacuum") {
    tools::logger()->info("[Aimer] ballistic model: vacuum");
    return std::nullopt;
  }
  if (model != "quadratic_drag") {
    tools::logger()->error("[Aimer] unknown ballistic.model '{}' (vacuum|quadratic_drag)", model);
    std::exit(1);
  }
  for (const char * key : {"mass_kg", "diameter_m", "drag_coefficient"}) {
    if (!node[key]) {
      tools::logger()->error("[Aimer] ballistic.{} not found!", key);
      std::exit(1);
    }
  }
  tools::BulletParams params;
  params.mass_kg = node["mass_kg"].as<double>();
  params.diameter_m = node["diameter_m"].as<double>();
  params.drag_coefficient = node["drag_coefficient"].as<double>();
  params.air_density_kg_m3 =
    node["air_density_kg_m3"] ? node["air_density_kg_m3"].as<double>() : 1.225;
  if (!params.valid()) {
    tools::logger()->error(
      "[Aimer] invalid bullet params: mass={} diameter={} Cd={} rho={}", params.mass_kg,
      params.diameter_m, params.drag_coefficient, params.air_density_kg_m3);
    std::exit(1);
  }
  tools::logger()->info(
    "[Aimer] ballistic model: quadratic_drag (m={}kg D={}m Cd={} rho={} k={:.4f}/m)",
    params.mass_kg, params.diameter_m, params.drag_coefficient, params.air_density_kg_m3,
    params.drag_k());
  return params;
}
}  // namespace

Aimer::Aimer(const std::string & config_path)
: left_yaw_offset_(std::nullopt), right_yaw_offset_(std::nullopt)
{
  auto yaml = YAML::LoadFile(config_path);
  yaw_offset_ = yaml["yaw_offset"].as<double>() / 57.3;        // degree to rad
  pitch_offset_ = yaml["pitch_offset"].as<double>() / 57.3;    // degree to rad
  comming_angle_ = yaml["comming_angle"].as<double>() / 57.3;  // degree to rad
  leaving_angle_ = yaml["leaving_angle"].as<double>() / 57.3;  // degree to rad
  high_speed_delay_time_ = yaml["high_speed_delay_time"].as<double>();
  low_speed_delay_time_ = yaml["low_speed_delay_time"].as<double>();
  decision_speed_ = yaml["decision_speed"].as<double>();
  if (yaml["left_yaw_offset"].IsDefined() && yaml["right_yaw_offset"].IsDefined()) {
    left_yaw_offset_ = yaml["left_yaw_offset"].as<double>() / 57.3;    // degree to rad
    right_yaw_offset_ = yaml["right_yaw_offset"].as<double>() / 57.3;  // degree to rad
    tools::logger()->info("[Aimer] successfully loading shootmode");
  }
  bullet_params_ = load_ballistic(yaml);
}

tools::Trajectory Aimer::solve_trajectory(
  const double bullet_speed, const double d, const double h) const
{
  if (bullet_params_) return tools::Trajectory(bullet_speed, d, h, *bullet_params_);
  return tools::Trajectory(bullet_speed, d, h);
}

std::optional<io::Command> Aimer::aim(
  const std::list<Target> & targets, std::chrono::steady_clock::time_point timestamp,
  double bullet_speed, bool to_now)
{
  if (targets.empty()) return std::nullopt;
  return aim(targets.front(), timestamp, bullet_speed, to_now);
}

std::optional<io::Command> Aimer::aim(
  const Target * target, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  if (target == nullptr) return std::nullopt;
  return aim(*target, timestamp, bullet_speed, to_now);
}

std::optional<io::Command> Aimer::aim(
  const Target * target, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  io::ShootMode shoot_mode, bool to_now)
{
  if (target == nullptr) return std::nullopt;
  return aim(*target, timestamp, bullet_speed, shoot_mode, to_now);
}

std::optional<io::Command> Aimer::aim(
  const Target & target_in, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  const Eigen::VectorXd ekf_x_in = target_in.ekf_x();
  if (ekf_x_in.size() < 9) return std::nullopt;

  // 本地副本：下面要对它连续做 predict，EKF 状态必须可写
  Target target = target_in;

  double delay_time =
    std::abs(ekf_x_in[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  // 不同口径弹速差异很大（42mm 可低至 ~10 m/s），不能用 14 m/s 阈值判无效；
  // 只对明显无效值（0/负数/NaN）回退到默认 23 m/s。
  if (!std::isfinite(bullet_speed) || bullet_speed < 1.0) {
    tools::logger()->warn("[Aimer] invalid bullet_speed {:.2f}, fallback to 23.0 m/s", bullet_speed);
    bullet_speed = 23.0;
  }

  // 考虑detecor和tracker所消耗的时间，此外假设aimer的用时可忽略不计
  auto future = timestamp;
  if (to_now) {
    double dt;
    dt = tools::delta_time(std::chrono::steady_clock::now(), timestamp) + delay_time;
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  else {
    auto dt = 0.005 + delay_time;  //detector-aimer耗时0.005+发弹延时0.1
    // tools::logger()->info("dt is {:.4f} second", dt);
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  auto aim_point0 = choose_aim_point(target);
  debug_aim_point = aim_point0;
  if (!aim_point0.valid) {
    // tools::logger()->debug("Invalid aim_point0.");
    return std::nullopt;
  }

  Eigen::Vector3d xyz0 = aim_point0.xyza.head(3);
  auto d0 = std::sqrt(xyz0[0] * xyz0[0] + xyz0[1] * xyz0[1]);
  tools::Trajectory trajectory0 = solve_trajectory(bullet_speed, d0, xyz0[2]);
  if (trajectory0.unsolvable) {
    // tools::logger()->debug(
    //   "[Aimer] Unsolvable trajectory0: {:.2f} {:.2f} {:.2f}", bullet_speed, d0, xyz0[2]);
    debug_aim_point.valid = false;
    return std::nullopt;
  }

  // 迭代求解飞行时间 (最多10次，收敛条件：相邻两次fly_time差 <0.001)
  double prev_fly_time = trajectory0.fly_time;
  tools::Trajectory current_traj = trajectory0;
  // 只保留一份副本：每轮从 target 重置再预测到本次的飞行时刻。
  // 原实现一次构造 10 个 Target 副本（每个含 3 个 EKF），是每帧最大的一次堆分配。
  Target iteration_target = target;

  for (int iter = 0; iter < 10; ++iter) {
    // 预测目标在 future + prev_fly_time 时刻的位置
    auto predict_time = future + std::chrono::microseconds(static_cast<int>(prev_fly_time * 1e6));
    iteration_target = target;
    iteration_target.predict(predict_time);

    // 计算瞄准点
    auto aim_point = choose_aim_point(iteration_target);
    debug_aim_point = aim_point;
    if (!aim_point.valid) {
      return std::nullopt;
    }

    // 计算新弹道
    Eigen::Vector3d xyz = aim_point.xyza.head(3);
    double d = std::sqrt(xyz.x() * xyz.x() + xyz.y() * xyz.y());
    current_traj = solve_trajectory(bullet_speed, d, xyz.z());

    // 检查弹道是否可解
    if (current_traj.unsolvable) {
      // tools::logger()->debug(
      //   "[Aimer] Unsolvable trajectory in iter {}: speed={:.2f}, d={:.2f}, z={:.2f}", iter + 1,
      //   bullet_speed, d, xyz.z());
      debug_aim_point.valid = false;
      return std::nullopt;
    }

    // 检查收敛条件
    if (std::abs(current_traj.fly_time - prev_fly_time) < 0.001) break;
    prev_fly_time = current_traj.fly_time;
  }

  // 计算最终角度
  Eigen::Vector3d final_xyz = debug_aim_point.xyza.head(3);
  double yaw = std::atan2(final_xyz.y(), final_xyz.x()) + yaw_offset_;
  double pitch = -(current_traj.pitch + pitch_offset_);  //世界坐标系下pitch向上为负

  // PnP 诊断：xyz_in_gimbal 的符号决定目标在云台哪个方向。
  // 这是每帧都会走到的路径，用 debug 级别，否则 100+fps 的 info 日志本身就会拖慢主循环。
  tools::logger()->debug(
    "[Aimer] xyz_gimbal=({:.2f},{:.2f},{:.2f}) d={:.2f}m raw_yaw={:.1f}° final_yaw={:.1f}°",
    final_xyz.x(), final_xyz.y(), final_xyz.z(),
    std::sqrt(final_xyz.x() * final_xyz.x() + final_xyz.y() * final_xyz.y()),
    std::atan2(final_xyz.y(), final_xyz.x()) * 57.3, yaw * 57.3);

  return io::Command{false, yaw, pitch};
}

std::optional<io::Command> Aimer::aim(
  const std::list<Target> & targets, std::chrono::steady_clock::time_point timestamp,
  double bullet_speed, io::ShootMode shoot_mode, bool to_now)
{
  if (targets.empty()) return std::nullopt;
  return aim(targets.front(), timestamp, bullet_speed, shoot_mode, to_now);
}

std::optional<io::Command> Aimer::aim(
  const Target & target, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  io::ShootMode shoot_mode, bool to_now)
{
  double yaw_offset;
  if (shoot_mode == io::left_shoot && left_yaw_offset_.has_value()) {
    yaw_offset = left_yaw_offset_.value();
  } else if (shoot_mode == io::right_shoot && right_yaw_offset_.has_value()) {
    yaw_offset = right_yaw_offset_.value();
  } else {
    yaw_offset = yaw_offset_;
  }

  auto command = aim(target, timestamp, bullet_speed, to_now);
  if (!command) return std::nullopt;
  command->yaw = command->yaw - yaw_offset_ + yaw_offset;

  return command;
}

AimPoint Aimer::choose_aim_point(const Target & target)
{
  Eigen::VectorXd ekf_x = target.ekf_x();
  if (ekf_x.size() < 9) return {false, Eigen::Vector4d::Zero()};
  std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
  auto armor_num = armor_xyza_list.size();
  if (armor_num == 0) return {false, Eigen::Vector4d::Zero()};
  // 如果装甲板未发生过跳变，则只有当前装甲板的位置已知
  if (!target.jumped) return {true, armor_xyza_list[0]};

  // 整车旋转中心的球坐标yaw
  auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

  // 如果delta_angle为0，则该装甲板中心和整车中心的连线在世界坐标系的xy平面过原点
  std::vector<double> delta_angle_list;
  for (int i = 0; i < armor_num; i++) {
    auto delta_angle = tools::limit_rad(armor_xyza_list[i][3] - center_yaw);
    delta_angle_list.emplace_back(delta_angle);
  }

  // 不考虑小陀螺（3V3 无前哨站，不再单独排除前哨站）
  if (std::abs(ekf_x[8]) <= 2) {
    // 选择在可射击范围内的装甲板
    std::vector<int> id_list;
    for (int i = 0; i < armor_num; i++) {
      if (std::abs(delta_angle_list[i]) > 60 / 57.3) continue;
      id_list.push_back(i);
    }
    // 绝无可能
    if (id_list.empty()) {
      tools::logger()->warn("Empty id list!");
      return {false, armor_xyza_list[0]};
    }

    // 锁定模式：防止在两个都呈45度的装甲板之间来回切换
    if (id_list.size() > 1) {
      int id0 = id_list[0], id1 = id_list[1];

      // 未处于锁定模式时，选择delta_angle绝对值较小的装甲板，进入锁定模式
      if (lock_id_ != id0 && lock_id_ != id1)
        lock_id_ = (std::abs(delta_angle_list[id0]) < std::abs(delta_angle_list[id1])) ? id0 : id1;

      return {true, armor_xyza_list[lock_id_]};
    }

    // 只有一个装甲板在可射击范围内时，退出锁定模式
    lock_id_ = -1;
    return {true, armor_xyza_list[id_list[0]]};
  }

  // 3V3 无前哨站，前哨站专用的 coming/leaving angle 已停用，统一使用配置值
  // if (target.name == ArmorName::outpost) {
  //   coming_angle = 70 / 57.3;
  //   leaving_angle = 30 / 57.3;
  // } else {
  double coming_angle = comming_angle_;
  double leaving_angle = leaving_angle_;
  // }

  // 在小陀螺时，一侧的装甲板不断出现，另一侧的装甲板不断消失，显然前者被打中的概率更高
  for (int i = 0; i < armor_num; i++) {
    if (std::abs(delta_angle_list[i]) > coming_angle) continue;
    if (ekf_x[7] > 0 && delta_angle_list[i] < leaving_angle) return {true, armor_xyza_list[i]};
    if (ekf_x[7] < 0 && delta_angle_list[i] > -leaving_angle) return {true, armor_xyza_list[i]};
  }

  return {false, armor_xyza_list[0]};
}

}  // namespace auto_aim