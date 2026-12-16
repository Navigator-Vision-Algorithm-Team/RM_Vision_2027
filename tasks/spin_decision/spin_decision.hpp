#ifndef TASKS__SPIN_DECISION__SPIN_DECISION_HPP
#define TASKS__SPIN_DECISION__SPIN_DECISION_HPP

/*
 * 自旋决策：没有任何有效瞄准角时，产出"小yaw 相对大yaw 有界往复 + pitch 点头"的搜索姿态。
 *
 * 数据流：
 *   状态机判定本帧无有效瞄准角 → SpinDecision::update() → {yaw, pitch}
 *   → 状态机 finalize() 写入最终 Command → 中转进程下发 0x0402。
 *
 * 搜索几何（双yaw）：
 *   rel = limit_rad(小yaw 世界角 − 大yaw 世界角)，即下位机 0x0503 的小yaw 关节角。
 *   逆时针 = rel 增大。无目标时 rel 按固定步长逆时针扫到 +80°（小yaw ±90° 机械限位
 *   之前留 10° 余量），再顺时针扫到 −40°（大yaw 顺时针侧 40°），到端点立即反向，
 *   如此往复。下发仍是世界系绝对 yaw = 大yaw + rel；大yaw 不主动转动，由下位机
 *   把角度变化分配到小yaw 关节。
 *
 * 依赖与边界：
 *   只依赖标准库、Eigen 与 tools 的角度工具；不依赖 Tracker / Decider / Aimer，
 *   也不读配置文件——自旋是无条件兜底行为，不设开关。
 *
 * 线程：无状态共享锁，实例由状态机独占，只在主循环线程调用。
 *
 * 使用注意：
 *   1) 命中目标要用 update(..., has_aim=true) 通知本模块，才会清零确认计数并记录
 *      点头中心；没有单独的 reset()；
 *   2) yaw 以"当前大yaw + 相对角"下发，与下位机无条件执行世界系绝对角的语义一致；
 *   3) pitch 用正弦波绕命中时的 pitch 上下点头，幅度与频率是本文件的常量，调参改这里；
 *   4) 5 帧短滞回是本模块内的常量，不设开关、不进配置；
 *   5) 命中目标时只记录 pitch 锚点；yaw 在下一轮自旋启动时按当时的相对角重新起扫。
 */

#include <chrono>
#include <cstdint>

#include <Eigen/Geometry>

namespace spin_decision
{

// 一次自旋决策的输出：世界系绝对角，单位 rad
struct SpinOutput
{
  double yaw = 0;    // 世界系绝对 yaw，rad；确认期内保持当前值不更新
  double pitch = 0;  // 世界系绝对 pitch，rad；确认期内保持当前值不更新
};

class SpinDecision
{
public:
  // 功能：推进一帧自旋决策，内含 5 帧短滞回
  // 输入：
  //   now         当前帧采集时刻，steady_clock；用于驱动 pitch 波形相位
  //   gimbal_pos  当前世界系绝对姿态 yaw/pitch/roll，rad
  //   base_yaw    当前大yaw 世界系角，rad；搜索的相对角以它为原点
  //   has_aim     本帧状态机是否产出了有效瞄准角
  // 输出：本帧应使用的 {yaw, pitch}；连续丢失不足 5 帧时原样返回 gimbal_pos 的角度
  // 备注：连续 5 帧 has_aim=false 才启动有界扫掠；一旦 has_aim=true 立即退出、清零计数
  //       并记录 pitch 锚点。所有"是否更新"的判定都在本函数内完成，调用方不做帧数检查。
  //       非对称设计：进入慢、退出快，避免目标出现后仍混入自旋角造成抖动。
  SpinOutput update(
    std::chrono::steady_clock::time_point now, const Eigen::Vector3d & gimbal_pos, double base_yaw,
    bool has_aim);

private:
  using TimePoint = std::chrono::steady_clock::time_point;  // 单调时钟

  TimePoint start_{};     // 本轮波形相位起点；默认构造表示尚未开始
  int miss_count_ = 0;    // 连续无有效瞄准角的帧数，达到 kConfirmFrames 才启动自旋
  bool spinning_ = false; // 当前是否处于自旋状态

  double anchor_pitch_ = 0;  // 命中瞬间的世界系 pitch，rad；同时是点头波形的中心
  bool has_anchor_ = false;  // 是否已记录俯仰锚点

  // 本轮扫掠的 yaw 基准角（启动瞬间的 base_yaw）。必须在启动时捕获一次，
  // 不能每帧用实时 base_yaw：单yaw 构型下 lower_yaw 就是云台自身角度，
  // 每帧叠加会把目标角一直往前推，表现为不停地逆时针转。
  double base_yaw_ = 0;

  // 有界扫掠状态：相对大yaw 的小yaw 角，被夹在 [−40°, +80°] 内
  double sweep_rel_ = 0;  // 当前相对角，rad
  int sweep_dir_ = 1;     // +1 逆时针（rel 增大），−1 顺时针（rel 减小）
};

}  // namespace spin_decision

#endif  // TASKS__SPIN_DECISION__SPIN_DECISION_HPP
