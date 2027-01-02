// 弹道解算单元测试：真空基线、二次阻力数值精度、17mm/42mm 参数差异、不可达判定。
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "tools/trajectory.hpp"

namespace
{
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
int g_failures = 0;

void check(const bool ok, const std::string & what)
{
  if (!ok) {
    ++g_failures;
    std::printf("FAIL: %s\n", what.c_str());
  }
}

void check_near(
  const double actual, const double expected, const double tolerance, const std::string & what)
{
  const bool ok = std::isfinite(actual) && std::abs(actual - expected) <= tolerance;
  if (!ok) {
    ++g_failures;
    std::printf(
      "FAIL: %s (actual=%.9f expected=%.9f tol=%.9f)\n", what.c_str(), actual, expected,
      tolerance);
  }
}

tools::BulletParams bullet_17mm()
{
  tools::BulletParams p;
  p.mass_kg = 0.0032;
  p.diameter_m = 0.017;
  p.drag_coefficient = 0.50;
  p.air_density_kg_m3 = 1.225;
  return p;
}

tools::BulletParams bullet_42mm()
{
  tools::BulletParams p;
  p.mass_kg = 0.041;
  p.diameter_m = 0.042;
  p.drag_coefficient = 0.50;
  p.air_density_kg_m3 = 1.225;
  return p;
}
}  // namespace

int main()
{
  // 1) 气动参数：k = rho*Cd*pi*D^2/(8*m)，17mm 与 42mm 只差这组参数
  const auto p17 = bullet_17mm();
  const auto p42 = bullet_42mm();
  check(p17.valid() && p42.valid(), "17mm/42mm params should be valid");
  check_near(p17.drag_k(), 0.0217230, 1e-6, "k(17mm)");
  check_near(p42.drag_k(), 0.0103493, 1e-6, "k(42mm)");
  check(p17.drag_k() > p42.drag_k(), "17mm has larger k than 42mm for these params");
  check(!tools::BulletParams{0.0, 0.017, 0.5, 1.225}.valid(), "zero mass invalid");
  check(!tools::BulletParams{0.0032, -0.017, 0.5, 1.225}.valid(), "negative diameter invalid");
  bool threw = false;
  try {
    (void)tools::BulletParams{0.0, 0.017, 0.5, 1.225}.drag_k();
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  check(threw, "drag_k() throws on invalid params");

  // 2) 旧三参数接口保持真空抛物线结果不变（作为对照基线）
  const tools::Trajectory vac_5(23.0, 5.0, 0.0);
  const tools::Trajectory vac_10(23.0, 10.0, 0.0);
  check(!vac_5.unsolvable && !vac_10.unsolvable, "vacuum baseline solvable");
  check_near(vac_5.pitch * kRad2Deg, 2.65285, 1e-4, "vacuum 5m pitch");
  check_near(vac_10.pitch * kRad2Deg, 5.32880, 1e-4, "vacuum 10m pitch");
  check_near(vac_10.fly_time, 0.43667, 1e-4, "vacuum 10m fly_time");
  check_near(vac_5.drag_k, 0.0, 0.0, "legacy vacuum drag_k is zero");
  const tools::Trajectory vac_1s(23.0, 8.0, 1.0);
  check_near(vac_1s.pitch * kRad2Deg, 11.4198, 0.01, "vacuum 8m +1m pitch");

  // 3) 相同初速/距离下，阻力弹道比真空弹道抬得更高、飞得更久
  {
    const tools::Trajectory drag_17(23.0, 10.0, 0.0, p17);
    check(!drag_17.unsolvable, "17mm drag 10m solvable");
    check(drag_17.pitch > vac_10.pitch, "drag pitch > vacuum pitch");
    check(drag_17.fly_time > vac_10.fly_time, "drag fly_time > vacuum fly_time");
    check_near(drag_17.drag_k, p17.drag_k(), 1e-12, "trajectory exposes drag_k");
  }

  // 4) 17mm/23m/s 与参考值（dt=1e-4 的独立 RK4 参考解）对照
  {
    const tools::Trajectory t5(23.0, 5.0, 0.0, p17);
    check(!t5.unsolvable, "17mm 23m/s 5m solvable");
    check_near(t5.pitch * kRad2Deg, 2.85661, 1.5e-3, "17mm 23m/s 5m pitch");
    check_near(t5.fly_time, 0.229928, 1e-4, "17mm 23m/s 5m fly_time");

    const tools::Trajectory t8(23.0, 8.0, 0.0, p17);
    check(!t8.unsolvable, "17mm 23m/s 8m solvable");
    check_near(t8.pitch * kRad2Deg, 4.79862, 1.5e-3, "17mm 23m/s 8m pitch");
    check_near(t8.fly_time, 0.381257, 1e-4, "17mm 23m/s 8m fly_time");

    const tools::Trajectory t8h(23.0, 8.0, 1.0, p17);
    check(!t8h.unsolvable, "17mm 23m/s 8m +1m solvable");
    check_near(t8h.pitch * kRad2Deg, 11.9837, 2.0e-3, "17mm 23m/s 8m +1m pitch");
    check_near(t8h.fly_time, 0.38879, 1e-4, "17mm 23m/s 8m +1m fly_time");

    const tools::Trajectory t_below(23.0, 5.0, -0.5, p17);
    check(!t_below.unsolvable, "17mm 23m/s 5m -0.5m solvable");
    check(t_below.pitch < 0.0, "below target needs down pitch");
    check_near(t_below.pitch * kRad2Deg, -2.8669, 2.0e-3, "17mm 23m/s 5m -0.5m pitch");
  }

  // 5) 17mm/28m/s 对照
  {
    const tools::Trajectory t8(28.0, 8.0, 0.0, p17);
    check(!t8.unsolvable, "17mm 28m/s 8m solvable");
    check_near(t8.pitch * kRad2Deg, 3.22925, 1.5e-3, "17mm 28m/s 8m pitch");
    check_near(t8.fly_time, 0.312555, 1e-4, "17mm 28m/s 8m fly_time");
  }

  // 6) 42mm 慢速重弹：同一套解算，只换 BulletParams
  {
    const tools::Trajectory t5(12.0, 5.0, 0.0, p42);
    check(!t5.unsolvable, "42mm 12m/s 5m solvable");
    check_near(t5.pitch * kRad2Deg, 10.29895, 1.5e-3, "42mm 12m/s 5m pitch");
    check_near(t5.fly_time, 0.434701, 2e-4, "42mm 12m/s 5m fly_time");

    const tools::Trajectory t10(15.0, 10.0, 0.0, p42);
    check(!t10.unsolvable, "42mm 15m/s 10m solvable");
    check_near(t10.pitch * kRad2Deg, 13.91477, 1.5e-3, "42mm 15m/s 10m pitch");
    check_near(t10.fly_time, 0.724018, 2e-4, "42mm 15m/s 10m fly_time");

    const tools::Trajectory t_long(12.0, 10.0, 0.0, p42);
    check(!t_long.unsolvable, "42mm 12m/s 10m solvable");
    check_near(t_long.pitch * kRad2Deg, 23.475, 0.05, "42mm 12m/s 10m pitch");
    check(t_long.fly_time > 0.95, "42mm 12m/s 10m fly_time ~0.96s");
  }

  // 7) 同初速同距离下 17mm 与 42mm 的阻力差异（17mm k 更大 → 同速度下抬得更高）
  {
    const tools::Trajectory t17(15.0, 5.0, 0.0, p17);
    const tools::Trajectory t42(15.0, 5.0, 0.0, p42);
    const tools::Trajectory vac(15.0, 5.0, 0.0);
    check(!t17.unsolvable && !t42.unsolvable, "15m/s 5m both bullets solvable");
    check(t42.pitch > vac.pitch, "42mm drag > vacuum");
    check(t17.pitch > t42.pitch, "17mm (larger k) > 42mm pitch at same speed");
  }

  // 8) 低伸解选择：28m/s 8m 应取低角而不是高抛解
  {
    const tools::Trajectory lo(28.0, 8.0, 0.0, p17);
    check(lo.pitch > 0.0 && lo.pitch * kRad2Deg < 45.0, "low-arc solution selected");
    check(lo.fly_time < 0.5, "low-arc flight time short");
  }

  // 9) 不可解与非法输入
  {
    check(tools::Trajectory(5.0, 50.0, 0.0, p17).unsolvable, "17mm unreachable 50m");
    check(tools::Trajectory(5.0, 50.0, 0.0).unsolvable, "vacuum unreachable 50m");
    check(tools::Trajectory(23.0, 10.0, 100.0, p17).unsolvable, "target too high with drag");
    check(tools::Trajectory(23.0, 10.0, 100.0).unsolvable, "target too high vacuum");
    check(tools::Trajectory(0.0, 5.0, 0.0, p17).unsolvable, "zero speed unsolvable");
    check(tools::Trajectory(23.0, 0.0, 0.0, p17).unsolvable, "zero distance unsolvable");
    check(tools::Trajectory(23.0, 5.0, 0.0, tools::BulletParams{0.0, 0.017, 0.5, 1.225}).unsolvable,
          "invalid bullet unsolvable");
    check(tools::Trajectory(23.0, -5.0, 0.0).unsolvable, "negative distance unsolvable");
  }

  if (g_failures != 0) {
    std::printf("%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("all ballistic checks passed\n");
  return 0;
}
