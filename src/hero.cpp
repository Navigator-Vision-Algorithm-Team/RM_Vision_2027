#include <fmt/core.h>
#include <algorithm>
#include <chrono>
#include <optional>
#include <string>
#include <Eigen/Geometry>
#include <opencv2/opencv.hpp>
#include "io/camera.hpp"
#include "io/relay/relay_client.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/multithread/yolo_pipeline.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/recorder.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

const std::string keys =  // 命令行参数定义
  "{help h usage ? |                  | 输出命令行参数说明}"
  "{@config-path   | configs/hero.yaml | 位置参数，yaml配置文件路径 }";

// 功能：英雄单相机自瞄主循环，采集图像完成检测、跟踪、瞄准并下发云台指令
// 输入：argc/argv 命令行参数，可位置传入配置文件路径
// 输出：无（通过中转发送 io::Command）
// 备注：下发 yaw/pitch 为世界系绝对角；按单 yaw 读取姿态，未收到有效 IMU 前不下发；
//       无目标或链路失效时保持当前姿态并禁火
int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);  // 配置文件路径
  const auto yaml = tools::load(config_path);  // 配置节点
  tools::Recorder recorder(  // 主相机异步录像器
    tools::read<double>(yaml, "record_fps_main"), "main",
    tools::read<int>(yaml, "record_quality"));
  io::RelayClient relay(config_path);  // 中转客户端
  tools::Exiter exiter;  // 退出信号
  io::Camera camera(config_path, "main");  // 主相机
  auto_aim::Solver solver(config_path);  // PnP 解算器
  auto_aim::Tracker tracker(config_path, solver);  // 目标跟踪器
  auto_aim::Aimer aimer(config_path);  // 弹道瞄准器
  auto_aim::Shooter shooter(config_path);  // 开火判据
  auto_aim::multithread::CameraJob main_job;  // 主相机推理任务
  main_job.camera = &camera;
  main_job.camera_id = -1;
  main_job.keep_image = true;
  main_job.pin_cpu = false;
  main_job.single_thread_cpu = false;
  auto_aim::multithread::YoloPipeline pipeline(config_path, {main_job}, false);  // 检测推理管道
  bool imu_ready = false;  // 是否已收到有效 IMU；未收到前不下发，避免把零姿态当目标角
  bool gimbal_type_logged = false;  // 云台构型是否已打印，只打印一次

  while (!exiter.exit()) {
    pipeline.set_inference_enabled(relay.is_game_started());
    auto_aim::multithread::CameraResult frame;  // 本帧图像与装甲板检测结果
    const auto status = pipeline.wait_main(frame, 100ms);
    if (status == auto_aim::multithread::WaitStatus::Stopped) break;
    if (status == auto_aim::multithread::WaitStatus::Timeout) continue;
    if (frame.img.empty()) continue;

    const auto imu = relay.single_yaw_imu_state_at(frame.timestamp - 1ms);  // 帧时刻插值单 yaw 姿态
    if (!gimbal_type_logged && imu.gimbal_type != 0) {
      gimbal_type_logged = true;
      if (imu.gimbal_type == 1) {
        tools::logger()->info("[Hero] 云台构型 gimbal_type=1（单 yaw）");
      } else {
        tools::logger()->warn(
          "[Hero] 中转上报 gimbal_type={}（期望 1 单 yaw），按单 yaw 数据读取", imu.gimbal_type);
      }
    }
    if (relay.link_ok()) imu_ready = true;  // 首次链路健康后允许下发
    const Eigen::Quaterniond q_gimbal(  // 云台系到世界系四元数
      Eigen::AngleAxisd(imu.yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(imu.pitch, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(imu.roll, Eigen::Vector3d::UnitX()));
    if (const auto own_red = relay.own_team_red()) {  // 己方红蓝，由裁判 robot_id 给出
      tracker.set_enemy_color(*own_red ? auto_aim::Color::blue : auto_aim::Color::red);
    }
    if (relay.reset_pending()) tracker.reset();

    solver.set_R_gimbal2world(q_gimbal);
    const Eigen::Vector3d gimbal_pos =  // 当前世界系 yaw/pitch/roll，rad
      tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
    io::Command command{false, gimbal_pos[0], gimbal_pos[1]};  // 默认保持姿态并禁火
    tools::VideoOverlay overlay;  // 录像叠加层

    if (relay.is_game_started()) {
      auto armors = std::move(frame.armors);  // 本帧装甲板列表
      const auto * target =  // 当前跟踪目标，nullptr 表示无目标
        tracker.track(armors, frame.timestamp, true, frame.img.size());
      if (target != nullptr) {
        if (const auto aimed =  // 弹道预测得到的瞄准指令
              aimer.aim(*target, frame.timestamp, relay.bullet_speed)) {
          command = *aimed;
        }
        command.shoot =
          shooter.shoot(command, aimer, target, gimbal_pos) && relay.can_shoot();

        for (const auto & armor : armors) {
          if (overlay.armor_count >= tools::VideoOverlay::kMaxArmors) break;
          auto & item = overlay.armors[overlay.armor_count++];  // 单个装甲板叠加项
          item.box = armor.box;
          const auto points = std::min<size_t>(4, armor.points.size());
          for (size_t k = 0; k < points; ++k) item.points[k] = armor.points[k];
          item.color = armor.color == auto_aim::Color::red
                         ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0);
          const auto label = fmt::format("{} {} {:.2f}",  // 装甲板标签文字
            auto_aim::COLORS[armor.color],
            auto_aim::ARMOR_NAMES[armor.name], armor.confidence);
          tools::set_overlay_text(item.label, item.label_len, sizeof(item.label), label);
        }
      }
      const auto hud = fmt::format("State: {} | Targets: {}",  // 状态栏文字
        tracker.state(), target == nullptr ? 0 : 1);
      tools::set_overlay_text(overlay.hud, overlay.hud_len, sizeof(overlay.hud), hud);
    }

    recorder.record(frame.img, q_gimbal, frame.timestamp, overlay);
    // 收到有效 IMU 后才下发：链路失效时继续发送最后姿态（shoot 由 RelayClient 强制清零）
    if (imu_ready) relay.send(command);
  }
  return 0;
}
