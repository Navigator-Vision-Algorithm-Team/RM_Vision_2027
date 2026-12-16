/*
 * 自旋决策的实现：小yaw 相对大yaw 的有界往复扫描 + 正弦 pitch 点头。
 *
 * 数据流：update() 用当前大yaw 作为相对角原点，从当前相对角起扫，命中后重置计数。
 *
 * 注意：契约见 spin_decision.hpp，本文件只写实现要点。
 */
#include "spin_decision.hpp"

#include <cmath>

#include "tools/math_tools.hpp"

namespace spin_decision
{
namespace
{
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

// 每帧扫掠增量，rad；0.4 rad ≈ 23°，有界区间 120°，约 5~6 帧走完一个单程。
// 步长决定搜索速度，转幅由下面的上下界决定（不是靠加大步长来放大转幅）。
constexpr double kSpinYawStep = 0.4;

// 相对大yaw 的扫掠边界：
//   上限 +80° = 小yaw ±90° 机械限位 − 10° 余量（逆时针到此反向）
//   下限 −40° = 大yaw 顺时针侧 40°（顺时针到此反向）
constexpr double kRelHighRad = 80.0 * kDeg2Rad;
constexpr double kRelLowRad = -40.0 * kDeg2Rad;

// pitch 点头幅度，rad；0.12 rad ≈ 6.9°，足够覆盖装甲板高度而不扫地面
constexpr double kPitchAmplitude = 0.12;

// pitch 波形频率，Hz；0.5 Hz 表示 2 秒一个完整上下周期
constexpr double kPitchFrequencyHz = 0.5;

constexpr double kTwoPi = 6.28318530717958647692;

// 进入自旋前的确认帧数：连续这么多帧没有有效瞄准角才启动
constexpr int kConfirmFrames = 5;
}  // namespace

SpinOutput SpinDecision::update(
  TimePoint now, const Eigen::Vector3d & gimbal_pos, double base_yaw, bool has_aim)
{
  SpinOutput out;

  if (has_aim) {
    // 命中有效目标：退出自旋、清零确认计数，记录点头中心（pitch 锚点）。
    // yaw 不在这里记锚点：下一轮自旋会从当时的小yaw 相对角重新起扫。
    anchor_pitch_ = gimbal_pos[1];
    has_anchor_ = true;
    miss_count_ = 0;
    spinning_ = false;
    start_ = TimePoint{};
    // 本帧角度由状态机的目标角决定，这里只返回当前姿态占位
    out.yaw = gimbal_pos[0];
    out.pitch = gimbal_pos[1];
    return out;
  }

  // 无有效瞄准角：累计确认帧。不足 5 帧时不更新角度，原样返回当前姿态，
  // 调用方拿到的 yaw/pitch 与上一拍一致，不会看到任何自旋增量或波形推进。
  ++miss_count_;
  if (miss_count_ < kConfirmFrames) {
    out.yaw = gimbal_pos[0];
    out.pitch = gimbal_pos[1];
    return out;
  }

  if (!spinning_) {
    spinning_ = true;
    start_ = now;  // 波形从第 5 帧开始，避免确认期内相位空转
    // 基准角只在本轮启动时取一次。若每帧用实时 base_yaw，单yaw 构型下
    // lower_yaw 就是云台自身朝向，目标角会随云台转动一起累加，形成失控的
    // 逆时针旋转；双yaw 构型下也会把大yaw 的漂移叠加进扫描区间。
    base_yaw_ = base_yaw;

    if (!has_anchor_) {
      anchor_pitch_ = gimbal_pos[1];
      has_anchor_ = true;
    }

    // 从当前小yaw 相对角起扫，默认逆时针（rel 增大）。
    // 若已经在端点之外或正好在端点，夹回区间并从反向起步，避免第一帧又冲出去。
    const double rel = tools::limit_rad(gimbal_pos[0] - base_yaw);
    if (rel >= kRelHighRad) {
      sweep_rel_ = kRelHighRad;
      sweep_dir_ = -1;
    } else if (rel <= kRelLowRad) {
      sweep_rel_ = kRelLowRad;
      sweep_dir_ = 1;
    } else {
      sweep_rel_ = rel;
      sweep_dir_ = 1;
    }
  }

  // 有界往复：到 +80° 转顺时针，到 −40° 转逆时针，如此反复。
  sweep_rel_ += sweep_dir_ * kSpinYawStep;
  if (sweep_rel_ >= kRelHighRad) {
    sweep_rel_ = kRelHighRad;
    sweep_dir_ = -1;
  } else if (sweep_rel_ <= kRelLowRad) {
    sweep_rel_ = kRelLowRad;
    sweep_dir_ = 1;
  }

  // 相对角挂在本轮启动时捕获的基准 yaw 上：这样无论单yaw 还是双yaw，
  // 目标角都只在固定的 ±区间内往复，不会随云台自身转动一起累加。
  out.yaw = tools::limit_rad(base_yaw_ + sweep_rel_);

  // pitch 围绕命中时的 pitch 上下点头；第一帧相位为 0，正好停在锚点 pitch 上
  const double elapsed = std::chrono::duration<double>(now - start_).count();
  const double phase = kTwoPi * kPitchFrequencyHz * elapsed;
  out.pitch = tools::limit_rad(anchor_pitch_ + kPitchAmplitude * std::sin(phase));
  return out;
}

}  // namespace spin_decision
