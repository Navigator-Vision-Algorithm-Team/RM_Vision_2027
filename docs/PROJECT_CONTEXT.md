# 项目上下文速览（RM_Vision_2027）

本文件是一次完整代码通读后的上下文沉淀，目的是让后续会话无需重新探索即可接手。
最后更新：2026-12-09。本文只记录事实与当前状态；历史设计稿中的过时描述已单独标注。

## 1. 项目定位与来源

- 战队/赛项：BNBU NAVIGATOR，RoboMaster 2027 视觉自瞄。
- 技术栈：C++20 + OpenCV + OpenVINO 2024.6.0 + YAML，x86_64 / aarch64。
- 来源：基于同济 TongjiSuperPower 的 MIT 开源框架二次开发。
- 职责边界（重要）：本仓库只做视觉——装甲板检测、PnP 位姿、跟踪、弹道解算、射击决策；
  **不再直接打开串口/CAN，也不产生导航指令**。串口/CAN 与下位机协议归独立仓库 `info_relay/`，
  两个进程各自构建，通过 iceoryx2 共享内存通信。

## 2. 仓库结构与入口

```
src/
  sentry_multithread.cpp    哨兵主入口（ROS2 存在时构建）
  soldier.cpp / .hpp        步兵业务逻辑 run_soldier()
  soldier_main.cpp          步兵可执行入口，调用 run_soldier(argc,argv,"configs/soldier.yaml")
tasks/
  auto_aim/                 Solver / Tracker / Aimer / Shooter / Detector / multithread::YoloPipeline
  omniperception/           Decider（大云台决策、装甲板过滤/排序）
  FST/sentry_fsm.*          哨兵状态机 sentry_fsm::Fsm（注意：不叫 tasks/auto_aim/spin_decision）
  spin_decision/            哨兵自旋兜底 SpinDecision
  soldier/                  步兵 CAN 模式（io_soldier_can 目标存在时才编入）
  auto_buff/                大符（不参与构建）
io/
  relay/                    RelayClient / relay_contract.hpp / relay_msgs.hpp（线格式副本）
  can/ hikrobot/ mindvision/ usbcamera/ tf/ camera.* command.hpp mode.hpp
configs/
  sentry_example.yaml       SP_CONFIG 默认值（hikrobot + yolov5）
  soldier.yaml / soldier_debug.yaml / IMM.yaml（注意：不存在 sentry.yaml）
info_relay/                 独立 git 仓库：tools/ IO/ msg/ src/relay.* main.cpp configs/ docs/design.md
```

历史上存在但现在**已不存在/不构建**的目标：`mt_standard.cpp`（已清空）、`mtstandard.yaml`、
`sim/` 回放模块；`calibrate_intrinsics` / `calibrate_extrinsic` 目标仍在 CMake 中定义（README 目标表已过时）。

## 3. 构建与裁剪

```bash
sudo apt install build-essential cmake libopencv-dev libfmt-dev libeigen3-dev libspdlog-dev \
  libyaml-cpp-dev nlohmann-json3-dev libusb-1.0-0-dev ffmpeg  # + FFmpeg 开发包
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSP_CONFIG=configs/sentry_example.yaml
cmake --build build --parallel
# aarch64：cmake/aarch64-linux-gnu.cmake + -DAARCH64_SYSROOT=<sysroot>
# 系统 OpenVINO：-DOpenVINO_DIR=<…>
```

- `SP_CONFIG` 按 `camera_name*`/`yolo_name` 关键词条件编译后端；默认 `configs/sentry_example.yaml`，
  文件缺失则回退到全部编译并告警；未知关键词在配置期直接失败；运行期配置与编译期不一致会抛异常。
- `SP_BUILD_SOLDIER` 默认 OFF：达妙 USB-CAN 链路暂退构建，等 info_relay 补齐能力再启用。
- 目标生成条件：`sentry_multithread` 需 ROS2（ament_cmake + rclcpp + std_msgs + rosidl_typesupport_cpp）；
  `soldier` 需 `io_soldier_can` target；`testgimbalspeed` 始终构建；`sentry_multithread_debug` /
  `yolodebug` / `soldier_debug` 属调试入口，依赖 ROS2。
- `info_relay/` 与视觉仓库各自独立 cmake 构建，不参与本工程编译；运行时通过 iceoryx2 通信。
- 安装默认前缀 `<root>/install`，RPATH 使用 `$ORIGIN` + `-Wl,--disable-new-dtags`，随包携带
  相机 SDK .so 与 OpenVINO/TBB 库。
- 录像：h264_vaapi，缺 VAAPI 驱动时回退 libx264；udev 规则 `io/hikrobot/udev/51-mvs.rules`。

## 4. 双进程通信契约（kSchemaVersion = 3）

主题名 `<prefix>/<topic>`，默认前缀 `rm_vision`。视觉侧**只订阅 4 个主题，只发布 1 个主题**：

| 主题 | 频率 | 尺寸 | 视觉侧用途 |
| --- | --- | --- | --- |
| imu | 500Hz | 48B | 云台姿态、唯一时间基准；`t_ns` 用于插值，`uptime_ms` 回落触发 `reset_pending()`，`gimbal_type`、`autoaim_enabled`（MCU 最终裁决）、`pitch/yaw/roll`、`upper_yaw_rad`（lower = yaw - upper）、`fold_yaw_rad` |
| robot | 1Hz | 40B | `own_team_red`（1红/0蓝/2未知，覆盖配置敌色）、血量、`barrel_heat_17mm`/`heat_limit`、`bullet_speed`、`valid_mask` |
| game | 1Hz | 24B | `in_battle==1` 才允许推理；`game_progress` 仅日志 |
| health | 10Hz | 48B | `transport_ok`、`last_rx_ns`、`schema_version` 首包握手、`last_latency_us` |
| → cmd_aim | 每次 | 24B | `t_ns`、`yaw_rad`/`pitch_rad`（世界系绝对角）、`shoot`；不排队，只保留最新 |

- `io/relay/relay_codec.hpp/.cpp`：`from_wire(msg::Imu)→ImuState`（pitch/roll 直通；`upper_yaw=yaw_rad`，`lower_yaw=yaw_rad−upper_yaw_rad`）、`to_wire(Command, now_ns)→AimCmd`（世界系绝对角，shoot 原样），无 memcpy、无插值/滤波。
- `io/relay/relay_client.*`：构造读 `bullet_speed`(默认 28)/`relay_timeout_ms`(默认 200)/`relay_prefix`；单接收线程；IMU 样本队列容量 64（500Hz 下约 0.13s），按 t_ns 线性插值、不外推；无样本时 `imu_state_at()` 返回 `ImuState{}` 零姿态；`send()` 非阻塞只留最新；`link_ok()=schema_ok && IMU 新鲜`；`can_shoot()=link_ok && heat<heat_limit−2`（`kHeatStopMargin=2`）；失链强制 shoot=false；首个 Health 做 schema 握手；循环 sleep 500µs；初始化失败只记日志不抛异常。
- info_relay 侧：`int info_relay::run(const RelayConfig&, const std::function<bool()>& should_exit)`；500Hz tick（2ms）、chassis 10ms、robot/game 1s、health 100ms；IMU 只在收到新帧时发布（避免重复插值样本）；链路时延 = now_ns − aim.t_ns（µs，clamp 65535）。
- 明确不订阅 `chassis`（只服务导航闭环），不发布 `cmd_nav`（本工程不参与导航）；
  常量 `io::relay::kSubscribeChassis=false`、`kPublishNavCmd=false`。
- `cmd_aim` **没有 control/takeover 字段**：下位机 0x0400 帧无条件执行 yaw/pitch，唯一受控量是 shoot。
  "不接管"必须显式下发当前姿态——`Fsm::tick()` 已把每帧命令默认值从 `{false,0,0}` 改为
  `{false, ctx.gimbal_pos[0], ctx.gimbal_pos[1]}`（实测当前姿态）；`Fsm::finalize()` 在无解时
  再写入当前姿态（跟踪/换目标态）或自旋角（空闲/搜索态），保证下位机永远收不到零位指令。
- 上行帧：0x0500/0501/0502/0503/0001/0201/0202；下行：AimCmd→**0x0400**（9B），NavCmd→**0x0401**（16B）。
  注意 `io/relay/relay_msgs.hpp` 与 `tests/CMakeLists.txt:12` 注释仍写 0x0402/0x0405，属过时注释，
  以 `info_relay/IO/serial/protocol/downlink.hpp:35-36` 为准。
- 失链判定：`relay_timeout_ms`（默认 200ms）内无 IMU 或版本校验失败 → `link_ok=false` → `can_shoot()==false`
  且 `shoot=0`；`Health.last_rx_ns` 用来区分"中转没收到"与"视觉没收到"。
- 时间补偿统一用 `imu_state_at(timestamp - 1ms)` 做线性插值；`set_R_gimbal2world(q_main)` 其中
  `R_gimbal2world = Rz(lower_yaw) * Ry(pitch) * Rx(roll)`。

## 5. 入口与主循环

### 5.1 哨兵 `src/sentry_multithread.cpp::main()`
- 初始化：Recorder、tf tree、RelayClient、主相机、全向相机（id 来自 `omni_camera_ids`，支持任意组合，
  去重升序；`[]` 明确关闭全部；缺省回落 `omni_camera_count`）、`sentry_fsm::Fsm`、Solver/Tracker/Aimer/
  Shooter/Decider、敌色刷新回调、每相机一个 YOLO 实例 + 固定线程（YoloPipeline）、主相机外参取自 tf。
- 每帧：
  1. `pipeline.set_inference_enabled(serial_board.is_game_started())`；
  2. `pipeline.wait_main(frame,100ms)`，超时打印 stall 告警后 continue；空图 continue；
  3. `serial_board.imu_state_at(timestamp-1ms)` → `tf_tree.set_imu(...)` → 算 `q_main` 与 `omni_base_yaw`；
  4. 未开赛只录像后 continue；
  5. `solver.set_R_gimbal2world(q_main)`，`gimbal_pos=tools::eulers(...)`；
  6. 组装 `sentry_fsm::Context fctx{...}`，`bool main_path = fsm.tick(fctx)`，`command = fctx.cmd`；
  7. 有主路径时 `command.shoot = shooter.shoot(...) && serial_board.can_shoot()`，叠加 HUD/overlay；
  8. 循环末尾统一 `main_recorder.record(...)` + `serial_board.send(command)`。
- 调试版 `tests/sentry_multithread_debug.cpp` 与主入口共用同一个 FSM 实现，仅多推 Foxglove 图像/位姿；
  yaml 删掉 `debug_ros2` 段即整体关闭。

### 5.2 步兵 `src/soldier.cpp::run_soldier()`
- 初始化 `SoldierCanBoard(AimMode::tracking_with_fire_advice)`（达妙 USB-CAN，过渡链路）、相机/外参、
  Solver/Tracker/Aimer/Decider/DebugStream、单相机 YoloPipeline。
- 每帧：`wait_main` → 取 CAN 状态与 autoaim_active → 超时/空图走 `send_latest()`（保留最近指令）→
  `enemy_color_from(robot_id)` → `can_board.pose_at(t-1ms)` → 会话/颜色变化则 `tracker.reset()` →
  `solver.set_R_gimbal2world(q)` → `decider.armor_filter(armors)` → `tracker.track(...)` →
  有弹速时用 `aimer.aim()` 弹道解算，无解则回退 `target->ekf_x()` 的几何角 → `send_latest()` + debug 发布。
- CAN 模式用 `multi_send` / fire-advice 保持窗口；主链路（RelayClient）与之并存但默认构建关闭。

## 6. 视觉算法链路

- 相机 → `multithread::YoloPipeline`：**并发契约——一个 YOLO 实例绑定一个线程**（所有实现共享一个
  `ov::InferRequest` 与输入缓冲，禁止跨相机复用）；先绑核再构造 YOLO（OpenVINO 线程池继承亲和性），
  主相机用性能核、全向相机用能效核；主相机只留最新帧，结果队列主相机优先；`wait_main()` 产出
  `CameraResult{img, timestamp, armors}`，超时 2s 后告警。
- `auto_aim::Detector` / `yolov5|yolov8|yolo11`：letterbox 640 + OpenVINO 推理，工厂按 `yolo_name`
  切换（编译期宏 `SP_WITH_YOLOV5/8/Yolo11`）。激活的检测入口是 `Detector::detect(Armor&, const cv::Mat&)`：
  把 YOLO 的 4 个关键点扩成 ROI，阈值+轮廓找左右灯条并回写 `armor.points`（供精确 PnP）；
  整图 `Detector::detect` 已 `#if 0`（内含 `cv::imshow`，无头环境会崩）。`classifier` 是 32×32 灰度 9 分类。
- `auto_aim::Solver` / `pnp.cpp`：`LIGHTBAR_LENGTH=56e-3`、`BIG_ARMOR_WIDTH=230e-3`、
  `SMALL_ARMOR_WIDTH=135e-3`，模型点序 [右上, 左上, 左下, 右下]，`cv::solvePnP(..., SOLVEPNP_IPPE)` +
  4 点重投影误差（IPPE 有平面镜像二义，靠重投影/几何门限滤远端误检）；转到世界系
  `xyz_world = R_gimbal2world*(R_camera2gimbal*xyz_cam + t_camera2gimbal)`；`optimize_yaw()` 在 ±70°、1° 步长
  内找最小重投影 yaw；`set_R_gimbal2world(q)` 组合 `R_gimbal2imubody⁻¹·R_imubody2imuabs·R_gimbal2imubody`；
  `set_extrinsic()` 优先 tf（`main_cam → small_yaw`）。
- `omniperception::Decider`：`armor_filter`、`sort(detection_queue)`、`decide()→optional<Command>`（大云台 delta yaw）；
  `delta_angle()` 全向相机用标定内参优先、FOV 估算兜底，外参优先 tf > yaml > 安装角近似；
  拒绝 z≤1e-3 与距离超出 [0.5,30]m。`make_omni_jobs()` 给每个全向相机**独立的 Decider**
  （`OmniSharedState` 只共享敌色，否则 armor_filter 会清空结果），全向结果 delta_yaw/pitch 由度转弧度。
- `auto_aim::Tracker::track(...)`：单目返回 `pair<Target* switch_target, Target*>`，多目重载返回
  `tuple<DetectionResult, const Target*>`；返回的 `Target*` 只在下次 `track()/reset()` 前有效。
  状态串 `lost`/`detecting`/`tracking`/`temp_lost`/`switching`（`min_detect_count` 后进 tracking，
  `max_temp_lost_count` 后退 lost，切换超时 200ms）。
- IMM-EKF（`tasks/auto_aim/target.*`、`tasks/auto_aim/ekf/`，调参只改 `configs/IMM.yaml`）：
  3 个固定模型 cv / ca / static，14 维状态 `[x,vx,y,vy,z,vz,a,yaw,w,r,l,h,ax,ay,az]`，
  IMM 混合（角度用 circular mean）、JPDA 式最近装甲板匹配、Huber 软降权（block=4，k≈3.08），
  R 按 NIS 自适应并 clamp `[0.10,0.40]`；`diverged()` 或窗口内 NIS 失效率≥`tracker_fail_rate`(0.4) 判丢失；
  已知缺陷：卡方判丢与 11 维后验统计不匹配（`tracker.cpp:93-100` 附近）。
- `auto_aim::Aimer::aim(target, time, bullet_speed, [ShootMode], to_now) → optional<io::Command>`：
  `|w|>decision_speed` 用高速延迟、否则低速延迟；`bullet_speed<14` 兜底 23；`choose_aim_point()`
  非自旋(|w|≤2rad/s)取 ±60° 内并带 `lock_id_` 滞回，自旋用 coming/leaving 角；迭代解飞行时间
  （≤10 次、Δt<0.001）配合 `tools::Trajectory`；最终 `yaw=atan2(y,x)+yaw_offset_`，
  `pitch=−(traj.pitch+pitch_offset_)`（世界系向上为负）；nullopt 表示无可用解。
- `auto_aim::Shooter::shoot(command, aimer, target, gimbal_pos)`：`auto_fire_` 且 target 非空；
  容差按 `distance>judge_distance` 选 `second_tolerance_`，条件是 `|last_command_.yaw−command.yaw|<2*tol`
  且 `|gimbal_pos[0]−last_command_.yaw|<tol` 且 `aimer.debug_aim_point.valid`；
  每次调用都更新 `last_command_`（即使没开火）。哨兵再与 `serial_board.can_shoot()` 相与；
  **步兵不走 Shooter**，用 fire_advice 保持 200ms。
- `io::RelayClient::send(Command)`：非阻塞、只留最新 → iceoryx2 `cmd_aim` → info_relay 取最后一条 →
  `board.send()` → 0x0400。`tasks/auto_aim/voter.*` 虽构建但主链路未用；
  `planner/` 与 `planner/tinympc/` 已从构建中剔除（仅历史设计稿提及）。

### 6.1 哨兵状态机 `tasks/FST/sentry_fsm.*`（namespace `sentry_fsm`）
- `State{kIdleNoOmni, kSearch, kSwitching, kTracking, kCount}`；
  `Event{kStay,kIdle,kLost,kSwitch,kTrack,kCount}`。
- `Context` 携带每帧输入、组件、缓存，输出 `io::Command cmd` 与 `bool has_aim`。
- `Fsm::tick(Context&)`：重置 cmd/has_aim；idle 条件 `!has_omni && armors.empty() && tracker.state()=="lost"`，
  但跟踪态处于丢失确认窗口（`lost_frames_ < kLostConfirmFrames=3`）时不走 idle 捷径，避免绕过确认直接甩到 idle；
  `prepare(ctx)`（刷新敌色、`decider.armor_filter`、`take_detection_results`、`decider.sort`、
  **每帧唯一一次** `tracker.track`）→ `on_xxx` → `check(Event)` 查 `kTable[state][event]`（kCount 非法）：
  转换在帧末发生，滞后 1 帧 → `finalize(ctx)`。
- 状态动作：`on_idle` 不开火；`on_search` 用 `decider.decide()` 的 delta_yaw + `omni_base_yaw`，无解则重放缓存；
  `on_switching` 不开火；`on_tracking` 用 `aimer.aim()`，清空全向缓存。
- `check()` 对 tracking+kLost 加 3 帧丢失确认（`kLostConfirmFrames=3`），连续 3 帧才真正退出 tracking，
  抑制单帧 PnP/发散/NIS 误判导致的 `tracking→search→idle` 高频抖动。
- `finalize()`（2026-12-09 修复）：**仅空闲/搜索态**允许自旋——`spin_.update(...)` 有解保留状态机角，
  无解用自旋角覆盖 yaw/pitch 并清 shoot；**跟踪/换目标态禁止任何检索介入**，以 `has_aim=true`
  调用 spin 只刷新点头锚点/清零确认计数，无解时下发 `gimbal_pos[0/1]` 原地保持并禁火，
  不让自旋把云台甩离已锁定目标。这是"下位机无条件执行角度"约束的关键实现。
- 自旋开关（2026-12-09 新增）：顶层 YAML `enable_spin_search: true`（缺省 true，启动时读取），
  由 `Fsm(bool spin_enabled)` 注入 `spin_enabled_`；为 false 时 `finalize()` 空闲/搜索态无解也走
  `hold_pose()` 捕获的**固定姿态**并禁火，不采用任何自旋角（pitch 点头也停）。
  （2026-12-09 修复）固定姿态只在进入无解序列的第一帧捕获一次，之后不再每帧跟随实时 IMU
  角度：下位机把每条 0x0400 都当作新目标执行，若目标随反馈移动，云台会被持续推着转。
  主入口与 debug 入口（`src/sentry_multithread.cpp`、`tests/sentry_multithread_debug.cpp`）都读取同一键。
- `observe_event()`：tracker state `switching`→kSwitch，`lost`→kLost，其余→kTrack。

### 6.2 自旋兜底 `tasks/spin_decision/*`（namespace `spin_decision`）
- `SpinDecision::update(now, gimbal_pos, base_yaw, has_aim) → SpinOutput{yaw,pitch}`，模块本身无开关，
  是否采用其输出由 FSM 的 `spin_enabled_`（配置 `enable_spin_search`）决定；
  **调用方（Fsm::finalize）保证只在 idle/search 态使用**；`base_yaw` 即 `ctx.omni_base_yaw`（大yaw 世界角）。
- 有解：记录 `anchor_pitch_`（点头中心），`miss_count_=0`，`spinning_=false`，返回当前姿态；yaw 不记锚点，
  下一轮自旋按当时的相对角重新起扫。
- （2026-12-09 修复）扫掠基准 `base_yaw_` 只在启动自旋那一帧捕获，之后输出 `limit_rad(base_yaw_ + rel)`；
  不能每帧用实时 `base_yaw`——单yaw 构型下 `lower_yaw` 就是云台自身朝向，实时叠加会把目标角一直往前推，
  表现为持续逆时针转；双yaw 构型下也会把大yaw 漂移叠加进扫掠区间。
- 无解：`++miss_count_`，前 5 帧（`kConfirmFrames=5`）保持不动；第 5 帧开始有界扫掠：
  相对角 `rel = limit_rad(小yaw 世界角 − 大yaw 世界角)`，默认逆时针（`rel` 增大），
  每帧 `rel += kSpinYawStep`（**0.4 rad/帧**，决定速度，不决定转幅），到 `+80°`（小yaw ±90° 限位前留 10°）
  反向顺时针，到 `−40°`（大yaw 顺时针侧 40°）再反向，往复；下发 `yaw = limit_rad(base_yaw_ + rel)`，
  大yaw 不主动转。`pitch = anchor_pitch_ + 0.12*sin(2π*0.5*t)`。慢进快出（5 帧滞回），
  `kPitchAmplitude=0.12`、`kPitchFrequencyHz=0.5`。全向或主相机一发现目标即 `has_aim=true`，自旋解除。

## 7. 配置与标定

- `configs/IMM.yaml`：IMM-EKF 调参唯一入口；约束 `transition.diag + 2*off_diag = 1`；
  `sa2` 1~50、`v2` 100~600、`acc_damping=0.90`、`damping_tau=0.30s`、`r_clamp 0.10/0.40`、
  `l_clamp=0.04`、初始权重 `[0.8,0.15,0.05]`；先修 R 使 `nis/dof` 落在 0.8~1.2；共享参数三模型必须一致。
  已知缺陷：`tracker.cpp:93-100` 卡方判丢与 11 维后验统计不匹配（实测均值≈3.13 vs χ²(4)=4），
  `docs/kalman_tuning.md` 已记录，尚未修。
- `configs/soldier_camera_offset.md` / `docs/soldier_camera_offset.md`：`R_camera2gimbal=[0,0,1,-1,0,0,0,-1,0]`、
  `t_camera2gimbal=[0,0.07764,0.005]` m、`reticle_distance_m=3.0`；勿重复叠加到 `yaw_offset/pitch_offset`。
  几何自测：`cmake -S tests/camera_geometry -B build/camera_geometry && ctest --test-dir build/camera_geometry --output-on-failure`。
- 外参标定：`calibrate_intrinsics` / `calibrate_extrinsic`（manual / handeye）。手眼示例：
  `./build/calibrate_extrinsic configs/sentry_example.yaml --mode handeye --camera omni1 --cols 8 --rows 12 --square-mm 30 --yaw-hint 90 --tz-mm 55`；
  验收 L1 水平误差<5cm@5m，L3 yaw 误差<0.5° 且 pitch=0/±15° 各测一次；`calib_verify` 尚未实现。
- 调试可观测性：遥测主题 `/sp_debug/<tag>/ekf`（10 字段）；Foxglove 调试流推相机原图、YOLO 输入图、
  检测框+敌人编号、FPS、当前云台位姿、下发位姿，均不参与控制。

## 8. 强制开发规范（`docs/coding_standards.md` v1.0 / `.codebuddy/rules/coding-standards/RULE.mdc` alwaysApply）

- R1 文件头：`.cpp` 写在 `#include` 前，`.hpp` 写在 `#pragma once` 后，CMake/YAML 第 1 行；写职责/流程/
  依赖边界/注意；禁写作者、日期、版本号。
- R2 函数四行标签：`功能：` / `输入：` / `输出：` / `备注：`，契约唯一权威写在 `.hpp` 声明处，
  `.cpp` 只写实现要点，必须标单位与范围。
- R3 行注：类成员/全局/带单位/协议字段/线程归属等，格式「作用；单位；来源；约束」。
- R4 配置行注：`configs/*.yaml`、`cmake/*.cmake`、根 CMake 开关写作用/单位类型/范围默认/调节影响，
  用 `#####-----分组名-----####` 分组。
- 术语：armor/gimbal/pose/yaw-pitch-roll/YPD/R_A2B/t_A2B；clang-format 100 列；注释缺失属阻塞问题。

## 9. 当前状态、坑与待办

- 主仓 `develop` 工作区干净，HEAD `ac48a87`（重写通信协议文档为 iceoryx2 中转架构）；
  `main..develop` 相差 164 提交。近期方向：移除视觉侧串口/ROS2 桥、通信契约 v3、去掉 Command::control、
  FSM 与自旋决策落地。
- **2026-12-10 根因（初始化回零 / 跟踪反向避目标）**：`info_relay/configs/info_relay.yaml` 的
  `gimbal_imu_axis` 在 2026-11-16 `211776e`（CAN 链路/录制重构）从 `upper` 改成 `lower`，但
  `IO/serial/protocol/uplink_host.hpp` 的 0x0503 注释明确 `yaw_angle` 是「IMU 世界系姿态（相机/枪管指向）」，
  `IO/inc/board.hpp` 与 `src/relay.cpp` 也都按「IMU 装在小yaw 板」写。`lower` 解释下
  `upper = yaw + joint`：小yaw 关节 -79° 时视觉把相机 1.66 rad 当成 0.28 rad，初始化 `hold_pose`
  首帧锁存 0.28 就把云台拉回零位；跟踪时目标世界角整体偏 joint（可达 ±90°），Aimer 输出反向偏转，
  表现为持续避开目标。已改回 `gimbal_imu_axis: upper` 并重启 relay 验证（`imu_axis=upper`）。
  另外实车 0x0503 的 `gimbal_enable=1`、`autoaim_enabled=0` 时，若遥控自瞄开关未开，MCU 不会执行瞄准，
  测试前需确认自瞄激活。`Fsm::reset_hold()` 会在 MCU 重启/链路恢复时清除 `hold_pose` 锁存，避免继续下发
  断链前的旧保持角；`src/sentry_multithread.cpp` 与 `tests/sentry_multithread_debug.cpp` 均已接入。
- **info_relay 嵌套仓有未提交改动**：`M CMakeLists.txt`、`IO/board.cpp`、`IO/inc/board.hpp`、
  `IO/serial/protocol/dispatch.{cpp,hpp}`、`uplink_host.hpp`，以及未跟踪的
  `IO/serial/protocol/uplink_referee_2026.{cpp,hpp}`（2027 赛季裁判系统协议在研）。继续工作前先看该处 diff。
- 过时文档/注释（不要据此改代码）：`io/relay/relay_msgs.hpp` 中 AimCmd→0x0402、NavCmd→0x0405，
  `tests/CMakeLists.txt:12` 的 0x0402；`valid_mask` 位域注释写 bit2=0x0501，但
  `info_relay/src/relay.cpp:321-323` 实际置 bit0=收到机器人状态、bit1=收到比赛状态、bit2=0x04
  （恒 1 表示 relay 在线），以代码为准；`.codebuddy/plans/` 三份历史设计稿（仍提 cmd_nav/chassis、
  kSchemaVersion=1/2、旧的 relay 目录布局）；README 的目标表与仿真回放章节；
  `src/sentry_multithread.cpp:62`、`tests/sentry_multithread_debug.cpp:47`、`calibration/README.md:232`
  等处的 `configs/sentry.yaml` 只是示例路径，仓库实际只有 `configs/sentry_example.yaml`。
- 已停用的链路：串口自检 `serial_communication_test` / `time_delay_test`（迁到 info_relay，源码留档不构建）；
  裁判转发自测 `referee_forward_test`（转发逻辑迁 info_relay，待端到端联调后重写）。
- 待办：info_relay 侧 2027 裁判协议联调；`calib_verify`；11 维 EKF 卡方判丢统计修正；
  info_relay 补齐后恢复 `SP_BUILD_SOLDIER` / CAN 链路；`planner/` 与 `planner/tinympc/`（MPC 平滑）
  已从构建中剔除，调用方 `*_mpc` 入口也已删除，若要恢复需先补入口；`tasks/auto_aim/voter.*`
  构建但主链路未使用。

## 10. 常用命令

```bash
# 视觉
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSP_CONFIG=configs/sentry_example.yaml
cmake --build build --parallel
./build/sentry_multithread configs/sentry_example.yaml
# 步兵：cmake -S . -B build -DSP_CONFIG=configs/soldier.yaml -DSP_BUILD_SOLDIER=ON -DDMCAN_SDK_ROOT=<达妙SDK>
./build/soldier configs/soldier.yaml
./build/testgimbalspeed                          # 输入绝对 yaw/pitch（度），每行一条指令

# info_relay（独立构建）
cmake -S info_relay -B info_relay/build && cmake --build info_relay/build --parallel
./info_relay/build/info_relay
./info_relay/build/ipc_selftest                  # 期望 PASS

# 自检/标定
ctest --test-dir build/camera_geometry --output-on-failure
```
