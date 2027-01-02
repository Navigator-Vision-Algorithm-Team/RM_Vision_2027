#include "trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tools
{
namespace
{
constexpr double g = 9.7833;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// 与高速相机/常见 RM 参数标定范围一致的搜索区间（抬头为正）
constexpr double kMinPitch = -85.0 * kDeg;
constexpr double kMaxPitch = 85.0 * kDeg;
constexpr double kScanStep = 1.0 * kDeg;
constexpr double kPitchTolerance = 1.0e-6;  // rad

// 固定步长 RK4（64 步覆盖预估飞行时间，单步不超过 20ms）；
// 积分遇到 x >= d 即插值停止，因此正常低伸解只走约 35~75 步。
constexpr int kRk4Steps = 64;
constexpr double kHorizonFactor = 1.0;
constexpr int kMaxSteps = 8 * kRk4Steps;

// 真空抛物线低伸解（原实现），返回是否存在以及 pitch / fly_time
bool solve_vacuum(const double v0, const double d, const double h, double & pitch, double & fly_time)
{
  auto a = g * d * d / (2 * v0 * v0);
  auto b = -d;
  auto c = a + h;
  auto delta = b * b - 4 * a * c;

  if (delta < 0) return false;

  auto tan_pitch_1 = (-b + std::sqrt(delta)) / (2 * a);
  auto tan_pitch_2 = (-b - std::sqrt(delta)) / (2 * a);
  auto pitch_1 = std::atan(tan_pitch_1);
  auto pitch_2 = std::atan(tan_pitch_2);
  auto t_1 = d / (v0 * std::cos(pitch_1));
  auto t_2 = d / (v0 * std::cos(pitch_2));

  pitch = (t_1 < t_2) ? pitch_1 : pitch_2;
  fly_time = (t_1 < t_2) ? t_1 : t_2;
  return true;
}

struct FlightState
{
  double x;
  double z;
  double vx;
  double vz;
};

FlightState deriv(const FlightState & s, const double k)
{
  const double speed = std::hypot(s.vx, s.vz);
  return FlightState{s.vx, s.vz, -k * speed * s.vx, -g - k * speed * s.vz};
}

FlightState rk4_step(const FlightState & s, const double dt, const double k)
{
  const auto k1 = deriv(s, k);
  const FlightState s2{
    s.x + 0.5 * dt * k1.x, s.z + 0.5 * dt * k1.z, s.vx + 0.5 * dt * k1.vx,
    s.vz + 0.5 * dt * k1.vz};
  const auto k2 = deriv(s2, k);
  const FlightState s3{
    s.x + 0.5 * dt * k2.x, s.z + 0.5 * dt * k2.z, s.vx + 0.5 * dt * k2.vx,
    s.vz + 0.5 * dt * k2.vz};
  const auto k3 = deriv(s3, k);
  const FlightState s4{
    s.x + dt * k3.x, s.z + dt * k3.z, s.vx + dt * k3.vx, s.vz + dt * k3.vz};
  const auto k4 = deriv(s4, k);

  return FlightState{
    s.x + dt / 6.0 * (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x),
    s.z + dt / 6.0 * (k1.z + 2.0 * k2.z + 2.0 * k3.z + k4.z),
    s.vx + dt / 6.0 * (k1.vx + 2.0 * k2.vx + 2.0 * k3.vx + k4.vx),
    s.vz + dt / 6.0 * (k1.vz + 2.0 * k2.vz + 2.0 * k3.vz + k4.vz)};
}

// 以固定俯仰角积分到 x = d，通过插值给出该处的 z 与飞行时间。
// 不因中途低于目标而提前截断：残差必须连续，二分才能收敛到精确零点。
bool simulate_at_pitch(
  const double v0, const double pitch, const double k, const double d, const double h,
  double & z_at_d, double & t_at_d)
{
  const double c = std::cos(pitch);
  if (!(c > 1e-4)) return false;

  // 预估飞行时间：真空水平穿越时间乘以保守系数，再均分成 32 步 RK4
  const double t_est = d / (v0 * c);
  // dt 上限避免大仰角时步长过大导致 RK4 失真；上限只影响远距高抛候选角，
  // 正常低伸解（飞行 < 2s）的步数不变。
  const double dt = std::min(kHorizonFactor * t_est / static_cast<double>(kRk4Steps), 0.02);

  FlightState s{0.0, 0.0, v0 * c, v0 * std::sin(pitch)};
  double t = 0.0;
  for (int i = 0; i < kMaxSteps; ++i) {
    const FlightState prev = s;
    s = rk4_step(s, dt, k);
    t += dt;

    if (s.x >= d) {
      const double dx = s.x - prev.x;
      const double alpha = dx > 1e-12 ? std::clamp((d - prev.x) / dx, 0.0, 1.0) : 1.0;
      z_at_d = prev.z + alpha * (s.z - prev.z);
      t_at_d = (t - dt) + alpha * dt;
      return true;
    }

    // 越过最高点后已经比目标低 2m 以上：即使继续飞也只会更低，判为未达；
    // 裕量足够大，不会影响零点附近的连续性与二分精度。
    if (s.vz < 0.0 && s.z < h - 2.0) return false;
  }
  return false;
}

}  // namespace

bool BulletParams::valid() const
{
  return std::isfinite(mass_kg) && mass_kg > 0.0 && std::isfinite(diameter_m) &&
         diameter_m > 0.0 && std::isfinite(drag_coefficient) && drag_coefficient > 0.0 &&
         std::isfinite(air_density_kg_m3) && air_density_kg_m3 > 0.0;
}

double BulletParams::drag_k() const
{
  if (!valid()) throw std::invalid_argument("invalid BulletParams");
  return air_density_kg_m3 * drag_coefficient * kPi * diameter_m * diameter_m /
         (8.0 * mass_kg);
}

Trajectory::Trajectory(const double v0, const double d, const double h)
{
  if (!(v0 > 0.0) || !(d > 0.0) || !std::isfinite(h)) {
    unsolvable = true;
    return;
  }
  unsolvable = !solve_vacuum(v0, d, h, pitch, fly_time);
  drag_k = 0.0;
}

Trajectory::Trajectory(const double v0, const double d, const double h, const BulletParams & bullet)
{
  if (!(v0 > 0.0) || !(d > 0.0) || !std::isfinite(h) || !bullet.valid()) {
    unsolvable = true;
    return;
  }

  drag_k = bullet.drag_k();
  if (!(drag_k > 0.0) || !std::isfinite(drag_k)) {
    unsolvable = true;
    return;
  }

  // 真空低伸解是任意角度搜索的起点：阻力只会让同一俯仰角下的弹道更低，
  // 因此低伸解通常就在该角度上方（角度更大）不远处。
  double vacuum_pitch = 0.0, vacuum_fly_time = 0.0;
  if (!solve_vacuum(v0, d, h, vacuum_pitch, vacuum_fly_time) ||
      vacuum_pitch < kMinPitch || vacuum_pitch > kMaxPitch) {
    unsolvable = true;
    return;
  }

  auto residual = [&](const double theta) -> double {
    double z = 0.0, t = 0.0;
    if (!simulate_at_pitch(v0, theta, drag_k, d, h, z, t)) return -1.0e9;
    return z - h;
  };

  const double f_vacuum = residual(vacuum_pitch);
  double lo = 0.0, hi = 0.0;  // 二分区间，residual(lo) < 0 <= residual(hi)

  if (f_vacuum >= 0.0) {
    // 正常阻力下不会出现（阻力使弹道变低）；若模型/参数导致真空中弹偏高，
    // 则向更小俯仰角回溯寻找第一个过零点。
    hi = vacuum_pitch;
    double theta = vacuum_pitch;
    bool bracketed = false;
    while (theta - kScanStep >= kMinPitch) {
      theta -= kScanStep;
      if (residual(theta) < 0.0) {
        lo = theta;
        bracketed = true;
        break;
      }
      hi = theta;
    }
    if (!bracketed) {
      unsolvable = true;
      return;
    }
  } else {
    lo = vacuum_pitch;
    double theta = vacuum_pitch;
    bool bracketed = false;
    while (theta + kScanStep <= kMaxPitch) {
      theta += kScanStep;
      if (residual(theta) >= 0.0) {
        hi = theta;
        bracketed = true;
        break;
      }
      lo = theta;
    }
    if (!bracketed) {
      unsolvable = true;
      return;
    }
  }

  // 二分求第一个（低伸）过零点
  for (int i = 0; i < 24 && hi - lo > kPitchTolerance; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (residual(mid) >= 0.0) {
      hi = mid;
    } else {
      lo = mid;
    }
  }

  pitch = 0.5 * (lo + hi);
  double z = 0.0, t = 0.0;
  if (!simulate_at_pitch(v0, pitch, drag_k, d, h, z, t)) {
    unsolvable = true;
    return;
  }
  fly_time = t;
  unsolvable = false;
}

}  // namespace tools
