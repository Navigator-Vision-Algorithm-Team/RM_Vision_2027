cmake_minimum_required(VERSION 3.16.3)

project(sp_vision)

# ---------- 平台抽象（架构差异唯一来源） ----------
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")
include(platform)

# ---------- 配置驱动的编译裁剪 ----------
# 从部署配置里读 camera_name* / yolo_name，只编译实际用到的相机与 YOLO 包。
# 换车/换配置时用 -DSP_CONFIG=configs/xxx.yaml 重新配置即可，不产生任何运行时开销。
set(SP_CONFIG "configs/sentry_example.yaml" CACHE FILEPATH
    "驱动编译裁剪的部署配置（提供 camera_name* 与 yolo_name）")
include(config_features)
sp_resolve_build_features("${SP_CONFIG}")

# ---------- 安装目录与 RPATH ----------
# 默认安装到项目根目录下的 install/（可用 -DCMAKE_INSTALL_PREFIX=... 覆盖）
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${CMAKE_SOURCE_DIR}/install" CACHE PATH "Installation prefix" FORCE)
endif()
# 让 install/bin 下的可执行文件通过 $ORIGIN 找到同目录内的 .so（相机 SDK / OpenVINO / TBB）
set(CMAKE_INSTALL_RPATH "$ORIGIN")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH FALSE)

# 用 DT_RPATH 而不是默认的 DT_RUNPATH：RUNPATH 只对直接依赖生效且不传递，
# 于是程序能找到同目录的 libopenvino.so，但 libopenvino.so 自己找不到同目录的
# libtbb.so，干净机器上启动即失败。DT_RPATH 是全局搜索列表，可让 bin/ 真正自包含。
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--disable-new-dtags")

set(CMAKE_CXX_STANDARD 20)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type")
endif()
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
# fastcdr / fastrtps 由 ROS2 环境提供，仅哨兵多线程目标间接需要；本项目源码未直接
# 包含其头文件，故不在此 find_package，避免未装 ROS2 的开发机配置失败。
find_package(OpenVINO REQUIRED)

# ---------- FFmpeg（录像硬件 H.264 编码，tools/recorder.cpp） ----------
# FFmpeg 官方不提供 CMake config 包，只能用 pkg-config 的 .pc 文件发现。
# 这里用普通变量而不是 IMPORTED_TARGET：链接项要在顶层对所有可执行目标生效，
# 而 pkg_check_modules 创建的导入目标只在当前目录及子目录可见，跨目录引用易失效。
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFMPEG REQUIRED libavcodec libavformat libavutil libswscale)
include_directories(${FFMPEG_INCLUDE_DIRS})

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(SYSTEM ${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})

# 步兵：达妙 USB-CAN 驱动（io/can 里的 io_soldier_can 目标）。
# 默认关闭：中转进程尚未提供达妙读取能力，步兵入口暂时不参与构建，
# 视觉侧统一改由 io::RelayClient 经 iceoryx2 收发。恢复步骤见 io/can/CMakeLists.txt。
option(SP_BUILD_SOLDIER "Build soldier with the Damiao USB-CAN SDK" OFF)

add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/auto_aim)
# tasks/auto_buff（打符）与 src/uav.cpp 均不参与构建：
# 打符入口 auto_buff_debug* 已删除，uav 目标暂不启用。
# 需要时把 `add_subdirectory(tasks/auto_buff)` 与 uav 的
# add_executable / target_link_libraries 两行恢复即可。
add_subdirectory(tasks/omniperception)

# 串口与导航通信已迁至独立工程 info_relay（其自带顶层 CMakeLists 与构建目录），
# 本工程不再编译、不再引用它的任何源码或产物，只通过 iceoryx2 主题与之通信。
# 部署时需分别构建两个仓库，各自产出自己的可执行文件。

####################src###################
# 显式给后续所有目标补 FFmpeg 链接项。
# 原因：tools 是 OBJECT 库，target_link_libraries(tools PUBLIC ...) 的链接接口不会
# 传播到最终可执行文件，表现为链接期大量 "undefined reference to `av_*` / `sws_*`"。
# link_libraries() 对本次调用之后创建的目标（含之后 add_subdirectory 进来的 tests）生效。
link_libraries(${FFMPEG_LIBRARIES})

# 多线程自瞄主程序（配置示例 configs/mtstandard.yaml）
# develop 已停用 mt_standard（src/mt_standard.cpp 被清空），这里跟随 develop。
# add_executable(mt_standard src/mt_standard.cpp)
# 步兵主程序使用达妙 USB-CAN SDK，默认配置 configs/soldier.yaml。
# io_soldier_can 只在找到 DMCAN SDK 时存在；没有 SDK 时跳过步兵目标。
if(TARGET io_soldier_can)
    add_executable(soldier src/soldier_main.cpp tasks/soldier/soldier.cpp)
endif()
# 而串口侧（虚拟下位机、字节回放、协议解析）已随 info_relay 迁出本工程。
# 无硬件联调现在需要同时启动 info_relay（serial 侧）与视觉入口（相机侧）。
# 源码保留备查，不参与构建。

# target_link_libraries(mt_standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)
if(TARGET soldier)
    target_link_libraries(
        soldier ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io io_soldier_can)
endif()

# 英雄单相机单 yaw 自瞄主程序（默认配置 configs/hero.yaml）
# 不依赖 ROS2，任何环境均可构建；仅使用主相机与中转链路。
add_executable(hero src/hero.cpp)
target_link_libraries(hero ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

##################calibration################
# 旧的标定工具（capture / calibrate_camera / calibrate_handeye /
# calibrate_robotworld_handeye / split_video）已清空，标定方案见 calibration/README.md。
# 目前只有内参标定工具，外参（相机 -> 转轴）的手眼标定工具按方案后续补。
add_executable(calibrate_intrinsics calibration/calibrate_intrinsics.cpp)
target_link_libraries(calibrate_intrinsics ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

# 外参标定：相机 -> tf 父帧（物理测量 / 手眼算法两种模式）
add_executable(calibrate_extrinsic calibration/calibrate_extrinsic.cpp)
target_link_libraries(calibrate_extrinsic ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)

# 检查 ROS 环境
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
# find_package(sp_msgs QUIET)
# 只有在找到 ROS 环境时才会添加 sentry
if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rosidl_typesupport_cpp_FOUND)
    # 编译 sentry
    add_executable(sentry_multithread src/sentry_multithread.cpp tasks/FST/sentry_fsm.cpp
        tasks/spin_decision/spin_decision.cpp)

    target_link_libraries(sentry_multithread ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
else()
    message(STATUS "ROS2 environment not found, skipping ROS2-related code.")
endif()

##################benchmarks##############
# EKF 离线基准（合成数据生成 + 评分）：不需要相机 / 串口 / ROS2，
# 数据与报告落在 logs/ekf_bench/（logs/ 已被 .gitignore 覆盖）
# add_subdirectory(benchmarks/ekf)

####################tests###################
# 调试版入口（sentry_multithread_debug / soldier_debug）：业务逻辑与 src/ 完全一致，
# 只额外通过 ROS2 向 Foxglove 推送图像与位姿，仅在找到 ROS2 时构建
add_subdirectory(tests)

################## install ##################
# 把编译产物与所有运行所需资源打包到 <prefix>（默认项目根 install/），
# 形成自包含部署目录：
#   install/bin/      可执行文件 + 相机 SDK(.so) + OpenVINO 运行库 + TBB
#   install/configs/ 推理配置
#   install/assets/  模型文件
# 注意：OpenCV / fmt / Eigen / spdlog / yaml-cpp / nlohmann 等为系统库（apt 安装），
#       不打包，目标机需先装好这些 apt 依赖。

# 1) 可执行文件（if(TARGET) 保证只在对应目标被生成时安装；sentry 仅在找到 ROS2 时存在）
set(ALL_EXES
    hero soldier sentry_multithread)
foreach(ex ${ALL_EXES})
    if(TARGET ${ex})
        install(TARGETS ${ex} RUNTIME DESTINATION bin)
    endif()
endforeach()

# 2) 相机 SDK 动态库（目录由 cmake/platform.cmake 按架构给出，打包进 bin/ 以便 $ORIGIN 找到）
#    海康的 libMvUsb3vTL.so / libMediaProcess.so 等必须与 libMvCameraControl.so 同目录，
#    SDK 才能找到 USB3 传输层（否则枚举直接返回 MV_E_RESOURCE），所以整目录一起打包
install(DIRECTORY "${SP_HIKROBOT_LIB_DIR}/" DESTINATION bin FILES_MATCHING PATTERN "*.so*")
install(FILES "${SP_MINDVISION_LIB_DIR}/libMVSDK.so" DESTINATION bin)

# 3) OpenVINO 运行库 + TBB（仅当链接的是项目内置 3rd_part 版本时打包，使 install/ 自包含）
if(SP_OPENVINO_BUNDLED)
    # 这两个目录里有 pkgconfig/、cmake/ 等子目录；FILES_MATCHING 只过滤文件、
    # 空目录仍会被创建，故一并 EXCLUDE，保证 bin/ 里只有可执行文件与 .so
    install(DIRECTORY "${SP_OPENVINO_LIB_DIR}/" DESTINATION bin
            FILES_MATCHING PATTERN "*.so*"
            PATTERN "pkgconfig" EXCLUDE PATTERN "cmake" EXCLUDE)
    install(DIRECTORY "${SP_OPENVINO_RUNTIME}/3rdparty/tbb/lib/" DESTINATION bin
            FILES_MATCHING PATTERN "*.so*"
            PATTERN "pkgconfig" EXCLUDE PATTERN "cmake" EXCLUDE)
endif()

# 4) 配置、模型与启动脚本
install(DIRECTORY configs assets DESTINATION .)

message(STATUS "Install prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "Install layout: bin/ (executables + SDK/OpenVINO .so), configs/, assets/")
