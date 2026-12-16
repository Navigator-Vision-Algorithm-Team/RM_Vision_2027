// ============================================================================
//  【调试入口】sentry_multithread 的调试副本（正式比赛请用 src/ 下的目标）
//
//  业务逻辑与 src/sentry_multithread.cpp 完全一致，只额外插入了
//  auto_aim::DebugStream（ROS2 -> Foxglove）的若干调用，用于开发板上没有
//  桌面端时，在局域网内实时观测：
//      相机原图 / YOLO 预处理后的输入图 / 检测框 + 敌人数字编号 /
//      YOLO 处理帧率(FPS) / PnP 与提前瞄准点 / EKF 收敛指标 / 云台位姿
//  调试数据只在 DebugStream 内部流转，不参与任何控制指令的生成。
//  删除 yaml 里的 debug_ros2 段或置 enable: false 即可整体关闭。
// ============================================================================

#include <fmt/core.h>

#include <chrono>
#include <functional>
#include <memory>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/relay/relay_client.hpp"
#include "io/tf/tf_tree.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/debug_stream.hpp"
#include "tasks/auto_aim/multithread/yolo_pipeline.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/omniperception/decider.hpp"
// 【改动】load_omni_pnp_config（读取全向相机 PnP 标定参数）声明在这里
#include "tasks/omniperception/omni_jobs.hpp"
#include "tasks/omniperception/omni_pnp.hpp"
#include "tasks/FST/sentry_fsm.hpp"
#include "tasks/omniperception/omni_selection.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono;

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);

  auto yaml = tools::load(config_path);

  // 录像参数：主相机出帧 120~150 fps，录像只按 record_fps_main 抽帧（默认 30）；
  // quality 对应 VAAPI global_quality / libx264 crf，取值 1~51，越小越清晰
  const double main_record_fps =
    yaml["record_fps_main"] ? yaml["record_fps_main"].as<double>() : 30.0;
  const int record_quality = yaml["record_quality"] ? yaml["record_quality"].as<int>() : 25;
  tools::Recorder main_recorder(main_record_fps, "main", record_quality);

  // 坐标变换树：所有几何量（每个相机相对旋转轴的位置/姿态）都来自配置 tf.frames，
  // 代码里不写死任何安装尺寸。大yaw 与小yaw 作为两个动态关节，每帧由 0x502 刷新。
  io::tf::Tree tf_tree = io::tf::load_tree(yaml);
  if (tf_tree.empty()) {
    tools::logger()->warn(
      "[Main] 配置里没有 tf.frames：主相机/全向相机将使用各自的回退外参（未标定则为安装角近似）");
  } else {
    std::string frames;
    for (const auto & f : tf_tree.frames()) frames += f + " ";
    tools::logger()->info("[Main] tf frames: {}", frames);
  }

  tools::logger()->info("[Main] Initializing SerialBoard...");
  // 串口初始化
  io::RelayClient serial_board(config_path);
  tools::logger()->info("[Main] SerialBoard ready.");

  // 导航与裁判桥接已迁入 info_relay 进程，本入口只保留图像调试流
  tools::Exiter exiter;

  tools::logger()->info("[Main] Opening camera...");
  // 相机初始化
  io::Camera camera(config_path, "main");
  tools::logger()->info("[Main] Camera ready: {}", camera.device_name());

  // 启用的全向相机编号：优先 omni_camera_ids，缺省回落到旧键 omni_camera_count
  const std::vector<int> omni_ids = omniperception::resolve_omni_camera_ids(yaml);

  // 单主相机（omni_ids 为空）时，丢失目标后的云台行为开关：
  //   true  = 自旋扫描（旧行为，按固定步长持续转动）
  //   false = 原地保持当前朝向
  tools::logger()->info("[Main] 自旋搜索已启用（无条件兜底，含 pitch 点头）");

  // 缓冲时间， 确保全向相机初始化完成，避免出现空帧，但是我们的全向相机和主相机并不在同一个物理链路上，所以这个sleep并没有非常的必要
  // if (!omni_ids.empty()) {
  //   std::this_thread::sleep_for(std::chrono::milliseconds(500));
  // }

  // 初始化全向相机
  std::vector<std::unique_ptr<io::Camera>> omni_cameras;
  std::vector<omniperception::OmniCameraConfig> omni_configs;

  for (size_t slot = 0; slot < omni_ids.size(); ++slot) {
    // i 是物理编号（决定 sursign 与全部 omni_*_i 配置键），slot 只是本次循环的下标
    const int i = omni_ids[slot];
    auto sursign = "omni" + std::to_string(i);
    auto cam = std::make_unique<io::Camera>(config_path, sursign);
    // 全向相机实际出帧率来自 frame_rate_omniN（配置里是 15），按 30 声明会让回放速度翻倍
    const double omni_record_fps =
      yaml["frame_rate_" + sursign] ? yaml["frame_rate_" + sursign].as<double>() : 15.0;
    auto recorder = std::make_unique<tools::Recorder>(omni_record_fps, sursign, record_quality);

    // 缓冲时间：只在还有下一路待初始化时等待
    if (slot + 1 < omni_ids.size()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }

    //配置设置
    omniperception::OmniCameraConfig cfg;
    cfg.camera = cam.get();
    cfg.recorder = std::shared_ptr<tools::Recorder>(std::move(recorder));
    cfg.mount_yaw = yaml["omni_mount_yaw_" + std::to_string(i)]
                      ? yaml["omni_mount_yaw_" + std::to_string(i)].as<double>()
                      : 0.0;
    cfg.mount_pitch = yaml["omni_mount_pitch_" + std::to_string(i)]
                        ? yaml["omni_mount_pitch_" + std::to_string(i)].as<double>()
                        : 0.0;
    cfg.fov_h = yaml["omni_fov_h_" + std::to_string(i)]
                  ? yaml["omni_fov_h_" + std::to_string(i)].as<double>()
                  : 54.2;
    cfg.fov_v = yaml["omni_fov_v_" + std::to_string(i)]
                  ? yaml["omni_fov_v_" + std::to_string(i)].as<double>()
                  : 44.5;

    // =====================================================================
    //  【改动】读取该全向相机的 PnP 标定参数（内参/畸变/外参，全部可选）。
    //  键名： omni_camera_matrix_N / omni_distort_coeffs_N /
    //         omni_R_camera2gimbal_N / omni_t_camera2gimbal_N
    //  解析实现见 tasks/omniperception/omni_pnp.cpp::load_omni_pnp_config，
    //  与 sentry_multithread_debug.cpp 共用同一份逻辑。
    //  留空时的行为见 configs/sentry_example.yaml 中的说明。
    // =====================================================================
    omniperception::load_omni_pnp_config(cfg, yaml, i);

    // tf 树优先：omni_cam_i -> yaw_axis 给出「相机 -> 大yaw」的完整位姿（含平移）。
    // 这一步很关键：全向相机的光心不在大yaw 转轴上，只用旋转会带来视差误差。
    {
      io::tf::Transform T_cam2yaw;
      const std::string frame = io::tf::Tree::OMNI_CAM_PREFIX + std::to_string(i);
      if (tf_tree.lookup(frame, io::tf::Tree::YAW_AXIS, T_cam2yaw)) {
        cfg.R_camera2gimbal = T_cam2yaw.R;
        cfg.t_camera2gimbal = T_cam2yaw.t;
        cfg.has_extrinsic = true;
      } else if (cfg.has_extrinsic) {
        tools::logger()->warn(
          "[Main] tf 里没有 {} -> {}，沿用 omni_R/t_camera2gimbal_{}", frame,
          io::tf::Tree::YAW_AXIS, i);
      }
    }

    omni_configs.push_back(cfg);
    omni_cameras.push_back(std::move(cam));
  }

  // 初始化其他组件
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);

  omniperception::Decider decider(config_path);

  const auto config_enemy_color =
    yaml["enemy_color"].as<std::string>() == "red" ? auto_aim::Color::red
                                                  : auto_aim::Color::blue;
  auto omni_state = std::make_shared<omniperception::OmniSharedState>();
  omni_state->set_enemy_color(config_enemy_color);

  // 敌我颜色由新通信协议转发的裁判 0x0201 robot_id 判定，未收到时使用配置兜底。
  auto refresh_enemy_color = [&]() {
    const auto own_red = serial_board.own_team_red();
    if (!own_red) return;
    const auto enemy_color = *own_red ? auto_aim::blue : auto_aim::red;
    tracker.set_enemy_color(enemy_color);
    decider.set_enemy_color(enemy_color);
    omni_state->set_enemy_color(enemy_color);
  };

  // 状态机实例与主入口共用同一实现，保证两条入口的行为不会分叉
  const bool enable_spin_search =
    yaml["enable_spin_search"] ? yaml["enable_spin_search"].as<bool>() : true;
  tools::logger()->info("[DebugMain] enable_spin_search={}", enable_spin_search);
  sentry_fsm::Fsm fsm(enable_spin_search);
  std::function<void()> refresh_fn = refresh_enemy_color;

  // 多相机推理池：每个相机一个独立 YOLO 实例 + 一个绑定固定 CPU 核的线程
  std::vector<auto_aim::multithread::CameraJob> camera_jobs;
  {
    auto_aim::multithread::CameraJob main_job;
    main_job.camera = &camera;
    main_job.camera_id = -1;
    main_job.keep_image = true;
    main_job.pin_cpu = false;
    main_job.single_thread_cpu = false;
    camera_jobs.push_back(std::move(main_job));

    auto omni_jobs = omniperception::make_omni_jobs(omni_configs, config_path, omni_state);
    for (auto & job : omni_jobs) camera_jobs.push_back(std::move(job));
  }
  auto_aim::multithread::YoloPipeline pipeline(config_path, std::move(camera_jobs), false);

  // 【新增】ROS2 调试数据流（Foxglove 实时画面）：只读上面的业务数据，不参与控制。
  // 必须在 io::ROS2 之后构造，复用它已初始化的 rclcpp context。
  auto_aim::DebugStream debug(config_path, "sentry");

  // 主相机外参：tf 树里有 main_cam -> small_yaw 就用标定值，否则沿用 yaml 里的
  // R_camera2gimbal / t_camera2gimbal（语义同样是「相机 -> 小yaw 板」）。
  {
    io::tf::Transform T_cam2plate;
    if (tf_tree.lookup(io::tf::Tree::MAIN_CAM, io::tf::Tree::SMALL_YAW, T_cam2plate)) {
      solver.set_extrinsic(T_cam2plate.R, T_cam2plate.t);
      tools::logger()->info("[Main] main_cam extrinsic <- tf tree");
    }
  }

  bool game_started_logged = false;

    // 全向感知缓存：全向发现目标后的 yaw/pitch，主相机锁定前反复播报
  bool has_omni_cache = false;
  double cached_omni_yaw = 0;
  double cached_omni_pitch = 0;

  // 主相机最后出帧的时间：用于相机掉线时的告警
  auto last_main_frame = std::chrono::steady_clock::now();
  auto last_stall_log = last_main_frame;

  // rclcpp 接管 SIGTERM 时只置 shutdown 标志，需要一并检查 rclcpp::ok()
  bool last_link_ok = false;
  bool last_gimbal_enable = false;
  bool last_autoaim_enabled = false;

  while (!exiter.exit()) {
    refresh_enemy_color();

    // 开赛前关闭推理，相机仍持续出图（主相机帧照常入队供录像）
    pipeline.set_inference_enabled(serial_board.is_game_started());

    // 限时等待主相机结果（统一队列里主相机优先级最高），
    // 相机掉线时也不会把 Ctrl+C / SIGTERM 堵死
    auto_aim::multithread::CameraResult frame;
    const auto status = pipeline.wait_main(frame, std::chrono::milliseconds(100));
    if (status == auto_aim::multithread::WaitStatus::Stopped) break;

    if (status == auto_aim::multithread::WaitStatus::Timeout) {
      const auto now = std::chrono::steady_clock::now();
      const double stalled = std::chrono::duration<double>(now - last_main_frame).count();
      if (stalled >= 2.0 &&
          std::chrono::duration<double>(now - last_stall_log).count() >= 2.0) {
        last_stall_log = now;
        tools::logger()->warn("[Main] 主相机已 {:.1f}s 没有新帧，继续等待...", stalled);
      }
      continue;
    }

    last_main_frame = std::chrono::steady_clock::now();
    if (frame.img.empty()) {
      continue;
    }

    cv::Mat & img = frame.img;
    const auto timestamp = frame.timestamp;
    auto armors = std::move(frame.armors);

    const bool debug_frame_requested =
      debug.frame(img);  // 【新增】按 image_hz 节流抓取原图
    debug.yolo_sample(frame.inference_ms);  // 【新增】推理耗时由推理线程直接给出

    // 双yaw 姿态：大yaw 只有 yaw，pitch/roll 属于小yaw（主相机所在板）
    const io::ImuState imu = serial_board.imu_state_at(timestamp - 1ms);

    // 刷新 tf 树的两个动态关节：
    //   yaw_axis  = Rz(lower_yaw)
    //   small_yaw = Rz(upper)·Ry(pitch)·Rx(roll)
    tf_tree.set_imu(imu.pitch, imu.roll, imu.upper_yaw, imu.lower_yaw);

    // 主相机基座（小yaw 板）姿态：从 tf 树取，代码里不再手工复合欧拉角。
    // tf 里没配 small_yaw 时退回手工复合，保证未标定也能跑。
    Eigen::Quaterniond q_main;
    {
      io::tf::Transform T_plate2world;
      if (tf_tree.lookup(io::tf::Tree::SMALL_YAW, io::tf::Tree::WORLD, T_plate2world)) {
        q_main = Eigen::Quaterniond(T_plate2world.R);
      } else {
        q_main = Eigen::Quaterniond(
          Eigen::AngleAxisd(imu.upper_yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(imu.pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(imu.roll, Eigen::Vector3d::UnitX()));
      }
    }

    // 大yaw（全向相机所在轴）的世界系 yaw：同样从 tf 树取
    double omni_base_yaw = imu.lower_yaw;
    {
      io::tf::Transform T_yaw2world;
      if (tf_tree.lookup(io::tf::Tree::YAW_AXIS, io::tf::Tree::WORLD, T_yaw2world)) {
        omni_base_yaw = std::atan2(T_yaw2world.R(1, 0), T_yaw2world.R(0, 0));
      }
    }

    // 比赛未开始时跳过自瞄逻辑（裁判系统控制）
    if (!serial_board.is_game_started()) {
      if (!game_started_logged) {
        game_started_logged = true;
        tools::logger()->info("[Main] Game not started yet, waiting...");
      }
      //注意这个地方的功耗···检查之后似乎没有很多
      main_recorder.record(img, q_main, timestamp);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    if (!game_started_logged) {
      game_started_logged = true;
      tools::logger()->info("[Main] Game started! Entering detection & tracking loop");
    }

    // 主相机在小yaw 上，Solver 的 "gimbal" 就是小yaw 板
    //（R_gimbal2imubody 在当前配置里为单位阵，即 tf 的 small_yaw 与 IMU 参考系重合）
    solver.set_R_gimbal2world(q_main);

    Eigen::Vector3d gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    const bool mcu_reset = serial_board.reset_pending();
    if (mcu_reset) {
      tracker.reset();
    }
    const bool link_ok = serial_board.link_ok();
    const bool link_recovered = link_ok && !last_link_ok;
    last_link_ok = link_ok;
    // 云台使能或 MCU 自瞄裁决 0→1 时，控制权刚交回视觉：必须按当前实测姿态重新捕获保持角。
    // 否则会沿用程序启动时锁存的旧姿态，表现为一开自瞄就“回零/回旧位置”。
    const bool gimbal_started = imu.gimbal_enable && !last_gimbal_enable;
    const bool autoaim_started = imu.autoaim_enabled && !last_autoaim_enabled;
    last_gimbal_enable = imu.gimbal_enable;
    last_autoaim_enabled = imu.autoaim_enabled;
    // MCU 重启或链路恢复后，同样清掉旧保持角，按当前实测姿态重新捕获。
    if (mcu_reset || link_recovered || gimbal_started || autoaim_started) {
      fsm.reset_hold();
    }

    // ---- 状态机：与主入口共用 sentry_fsm ----
    aimer.debug_aim_point.valid = false;
    sentry_fsm::Context fctx{
      img,                    // 主相机帧，只读
      timestamp,              // 采集时刻
      armors,                 // 主相机检测，状态机内部会按敌我颜色过滤
      gimbal_pos,             // 世界系绝对 yaw/pitch/roll，rad
      omni_base_yaw,          // 大yaw 世界系 yaw，rad
      !omni_ids.empty(),      // 是否启用全向相机
      pipeline,               // 取全向推理结果
      tracker,                // 目标跟踪
      decider,                // 全向候选排序与角度
      aimer,                  // 主相机弹道解算
      shooter,                // 开火判据
      serial_board,           // 取弹速与热量门限
      has_omni_cache,         // 全向缓存有效标志（跨帧）
      cached_omni_yaw,        // 缓存 yaw，rad（跨帧）
      cached_omni_pitch,      // 缓存 pitch，rad（跨帧）
      refresh_fn};            // 刷新敌我颜色的回调
    const bool main_path = fsm.tick(fctx);

    io::Command command = fctx.cmd;
    tools::VideoOverlay overlay;  // 录像覆盖层，由状态机路径填充

    if (main_path) {
      // 热量保护：到上限前 heat_stop_margin 就停火，云台继续跟瞄
      command.shoot =
        shooter.shoot(command, aimer, fctx.target, gimbal_pos) && serial_board.can_shoot();

      // 【调试数据流】检测框 + YOLO FPS + 云台位姿 + 下发目标位姿
      // state 保留 tracker 状态（与原有面板一致），note 里补状态机状态便于对照
      auto_aim::DebugStatus status{
        gimbal_pos, Eigen::Vector3d(command.yaw, command.pitch, 0.0), command.shoot,
        tracker.state(), fsm.state_name()};

      if (debug_frame_requested) {
        for (auto & armor : armors) {
          if (solver.solve(armor)) {
            status.pnp_results.push_back({armor.box, armor.xyz_in_gimbal});
          }
        }
      }

      if (debug_frame_requested && aimer.debug_aim_point.valid) {
        status.has_aim_prediction = true;
        status.aim_prediction_world = aimer.debug_aim_point.xyza.head<3>();
        const auto pixels = solver.world2pixel({cv::Point3f(
          static_cast<float>(status.aim_prediction_world.x()),
          static_cast<float>(status.aim_prediction_world.y()),
          static_cast<float>(status.aim_prediction_world.z()))});
        if (!pixels.empty()) {
          status.has_aim_prediction_pixel = true;
          status.aim_prediction_pixel = pixels.front();
        }
      }

      // IMM/EKF 预测信息：目标中心、速度、角速度、半径、模型概率、NIS 一致性
      if (fctx.target != nullptr) {
        const Eigen::VectorXd x = fctx.target->ekf_x();
        if (x.size() >= 11) {
          status.has_ekf = true;
          status.target_center = Eigen::Vector3d(x[0], x[2], x[4]);
          status.target_vel = Eigen::Vector2d(x[1], x[3]);
          status.target_w = x[7];
          status.target_r = x[8];
          status.model_prob = fctx.target->model_probabilities();
          status.nis_ratio = fctx.target->nis_ratio();
          const auto convergence = fctx.target->debug_convergence_metrics();
          status.has_ekf_convergence = true;
          status.ekf_converged = convergence.converged;
          status.ekf_convergence_score = convergence.score;
          status.ekf_covariance_score = convergence.covariance_score;
          status.ekf_consistency_score = convergence.consistency_score;
          status.ekf_position_std = convergence.position_std;
          status.ekf_velocity_std = convergence.velocity_std;
          status.ekf_yaw_std = convergence.yaw_std;
          status.ekf_angular_velocity_std = convergence.angular_velocity_std;
          status.ekf_geometry_std = convergence.geometry_std;
          status.ekf_nis_failure_rate = convergence.nis_failure_rate;
          status.ekf_samples = convergence.samples;
          status.ekf_min_samples = convergence.min_samples;
        }
      }

      debug.publish(armors, status);

      // 只组装覆盖层数据；限帧与像素绘制由 Recorder 保存线程完成。
      // DebugStatus 仍在上面每帧发布，调试可观测性不降级。
      for (const auto & armor : armors) {
        if (overlay.armor_count >= tools::VideoOverlay::kMaxArmors) break;
        auto & item = overlay.armors[overlay.armor_count++];
        item.box = armor.box;
        const size_t points = std::min<size_t>(4, armor.points.size());
        for (size_t k = 0; k < points; ++k) item.points[k] = armor.points[k];
        item.color = armor.color == auto_aim::Color::red ? cv::Scalar(0, 0, 255)
                                                        : cv::Scalar(255, 0, 0);
        const auto label = fmt::format("{} {} {:.2f}", auto_aim::COLORS[armor.color],
          auto_aim::ARMOR_NAMES[armor.name], armor.confidence);
        tools::set_overlay_text(item.label, item.label_len, sizeof(item.label), label);
      }
      auto hud = fmt::format("State: {} | FSM: {} | Targets: {}", tracker.state(),
        fsm.state_name(), fctx.target == nullptr ? 0 : 1);
      tools::set_overlay_text(overlay.hud, overlay.hud_len, sizeof(overlay.hud), hud);
    } else {
      // 空闲态：仍要发调试信息，用于区分"自旋扫描"与"原地保持"
      debug.publish(
        armors, auto_aim::DebugStatus{
                  gimbal_pos, Eigen::Vector3d(command.yaw, command.pitch, 0.0), command.shoot,
                  "spin", fsm.state_name()});
    }

    // ================== 本轮唯一的收尾点 ==================
    main_recorder.record(img, q_main, timestamp, overlay);
    serial_board.send(command);
  }

  return 0;
}
