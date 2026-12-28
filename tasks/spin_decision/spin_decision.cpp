/*
 * 自旋决策的实现：小yaw 相对大yaw 的正弦扫描 + 正弦 pitch 点头。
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
constexpr double kPi = 3.14159265358979323846;

// 小yaw 相对大yaw 的机械自由度：左边 90°、右边 90°，共 180°。
// 正弦扫描用满整个范围；到 +90° 后下一帧直接回到 −90° 那一侧再继续。
constexpr double kSpinYawLimit = 90.0 * kDeg2Rad;

// 单向正弦扫描频率，Hz：0.5 Hz = 2 秒从 −90° 扫到 +90°。
// 相位由时间算，和帧率无关。
constexpr double kSpinYawFrequencyHz = 0.5;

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
    // 命中有效目标（切换目标/跟踪等非无目标状态也以 has_aim=true 调用）：
    // 退出自旋、清零确认计数，记录点头中心（pitch 锚点）。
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
    start_ = now;  // 相位从第 5 帧开始，避免确认期内相位空转

    if (!has_anchor_) {
      anchor_pitch_ = gimbal_pos[1];
      has_anchor_ = true;
    }

    // 当前实测相对角 → 正弦相位：sin((phase − 0.5)·π) 在 [0,1] 上从 −1 单调到 +1，
    // 反解 phase 让第一帧就从当前角度无缝接上正弦曲线。
    const double rel = tools::limit_rad(gimbal_pos[0] - base_yaw);
    double s = rel / kSpinYawLimit;
    if (s > 1.0) s = 1.0;
    if (s < -1.0) s = -1.0;
    sweep_phase0_ = std::asin(s) / kPi + 0.5;
  }

  // 相位按时间推进：0 → −90°，0.5 → 0°，1 → +90°，随后 phase 回零，
  // 也就是到 +90° 限位的下一帧直接回到 −90° 另一侧，继续同方向的正弦扫描。
  const double elapsed = std::chrono::duration<double>(now - start_).count();
  double phase = sweep_phase0_ + elapsed * kSpinYawFrequencyHz;
  phase -= std::floor(phase);
  const double sweep_rel = kSpinYawLimit * std::sin((phase - 0.5) * kPi);

  // 用当前大yaw 作基准：大yaw 在到限位后会开始跟随，下一帧的基准也要跟着走。
  out.yaw = tools::limit_rad(base_yaw + sweep_rel);

  // pitch 围绕命中时的 pitch 上下点头；第一帧相位为 0，正好停在锚点 pitch 上
  const double phase_pitch = kTwoPi * kPitchFrequencyHz * elapsed;
  out.pitch = tools::limit_rad(anchor_pitch_ + kPitchAmplitude * std::sin(phase_pitch));
  return out;
}

}  // namespace spin_decision
