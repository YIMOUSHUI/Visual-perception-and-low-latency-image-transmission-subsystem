
cmake_minimum_required(VERSION 3.16)

project(rk3576_realtime_vision LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

add_library(vision_thread_config STATIC common/thread_config.cpp)
target_include_directories(vision_thread_config PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vision_thread_config PUBLIC Threads::Threads)
target_compile_options(vision_thread_config PRIVATE -Wall -Wextra -Wpedantic)

add_executable(vision_thread_config_test tools/vision_thread_config_test.cpp)
target_link_libraries(vision_thread_config_test PRIVATE vision_thread_config)

add_library(vision_cpu_dma_latency STATIC common/cpu_dma_latency_guard.cpp)
target_include_directories(vision_cpu_dma_latency PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(vision_cpu_dma_latency PRIVATE -Wall -Wextra -Wpedantic)

add_executable(vision_cpu_dma_latency_test tools/vision_cpu_dma_latency_test.cpp)
target_link_libraries(vision_cpu_dma_latency_test PRIVATE vision_cpu_dma_latency)

add_executable(vision_pi_mutex_test tools/vision_pi_mutex_test.cpp)
target_include_directories(vision_pi_mutex_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vision_pi_mutex_test PRIVATE Threads::Threads)
target_compile_options(vision_pi_mutex_test PRIVATE -Wall -Wextra -Wpedantic)

option(VISION_ENABLE_PROFILING "Report vision pipeline timing and frame continuity" ON)
set(VISION_AI_INCLUDE_DIRS "" CACHE STRING "Include directories for yolov8.h, image_utils.h, common.h and rknn_api.h")

add_library(vision_profile STATIC common/pipeline_profile.cpp)
target_include_directories(vision_profile PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(vision_profile PUBLIC
    VISION_ENABLE_PROFILING=$<BOOL:${VISION_ENABLE_PROFILING}>
)

add_executable(vision_profile_test tools/vision_profile_test.cpp)
target_link_libraries(vision_profile_test PRIVATE vision_profile Threads::Threads)

add_executable(vision_ai_async_test tools/vision_ai_async_test.cpp)
target_include_directories(vision_ai_async_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vision_ai_async_test PRIVATE Threads::Threads)

add_executable(vision_rtp_send_queue_test tools/vision_rtp_send_queue_test.cpp)
target_include_directories(vision_rtp_send_queue_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vision_rtp_send_queue_test PRIVATE Threads::Threads)

add_executable(vision_frame_pool_test tools/vision_frame_pool_test.cpp)
target_include_directories(vision_frame_pool_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vision_frame_pool_test PRIVATE Threads::Threads)

add_library(vision_camera STATIC
    camera/v4l2_capture.cpp
)

target_include_directories(vision_camera PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(vision_camera PUBLIC vision_profile Threads::Threads)

target_compile_options(vision_camera PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

add_executable(vision_probe
    tools/vision_probe.cpp
)

target_link_libraries(vision_probe PRIVATE
    vision_camera
)

# 独立的视频采集测试程序
# 与vision_probe复用同一个Camera静态库
add_executable(vision_capture_test
    tools/vision_capture_test.cpp
)

target_link_libraries(vision_capture_test PRIVATE
    vision_camera
)

# 查找Rockchip MPP头文件和动态库。
# 当前RK3576板端已确认安装在标准ARM64系统路径下。
find_path(ROCKCHIP_MPP_INCLUDE_DIR
    NAMES rk_mpi.h
    PATH_SUFFIXES rockchip
)

find_library(ROCKCHIP_MPP_LIBRARY
    NAMES rockchip_mpp
)

if(NOT ROCKCHIP_MPP_INCLUDE_DIR OR NOT ROCKCHIP_MPP_LIBRARY)
    message(FATAL_ERROR "Rockchip MPP SDK not found. Set ROCKCHIP_MPP_INCLUDE_DIR and ROCKCHIP_MPP_LIBRARY.")
endif()

# 独立MPP编码器模块
add_library(vision_mpp_encoder STATIC
    encoder/mpp_encoder.cpp
)

target_include_directories(vision_mpp_encoder PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${ROCKCHIP_MPP_INCLUDE_DIR}
)

target_link_libraries(vision_mpp_encoder PUBLIC
    ${ROCKCHIP_MPP_LIBRARY}
    vision_profile
    vision_h264
)

target_compile_options(vision_mpp_encoder PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

# 编码器生命周期测试
add_executable(vision_mpp_probe
    tools/vision_mpp_probe.cpp
)

target_link_libraries(vision_mpp_probe PRIVATE
    vision_mpp_encoder
)

# MPP单帧编码测试
# 使用独立测试程序调用vision_mpp_encoder模块
add_executable(vision_encode_test
    tools/vision_encode_test.cpp
)

target_link_libraries(vision_encode_test PRIVATE
    vision_mpp_encoder
)
# 实时采集与硬件编码联调程序
# 同时链接V4L2采集模块和MPP编码模块。
add_executable(vision_live_encode_test
    tools/vision_live_encode_test.cpp
)

target_link_libraries(vision_live_encode_test PRIVATE
    vision_camera
    vision_mpp_encoder
)

# P3.1 H.264 Annex-B解析模块
add_library(vision_h264 STATIC
    stream/h264_annexb.cpp
    stream/h264_sei.cpp
)

target_include_directories(vision_h264 PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(vision_h264 PRIVATE
    -Wall -Wextra -Wpedantic
)

# H.264 NALU离线分析工具
add_executable(vision_h264_inspect
    tools/vision_h264_inspect.cpp
)

target_link_libraries(vision_h264_inspect PRIVATE
    vision_h264
)

# P3.1.2 RTP/H.264打包模块
add_library(vision_rtp STATIC
    stream/rtp_h264_packetizer.cpp
)

target_include_directories(vision_rtp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# 复用现有Annex-B解析模块
target_link_libraries(vision_rtp PUBLIC
    vision_h264
)

target_compile_options(vision_rtp PRIVATE
    -Wall -Wextra -Wpedantic
)

# RTP包头、FU-A分片及重组测试
add_executable(vision_rtp_packetizer_test
    tools/vision_rtp_packetizer_test.cpp
)

target_link_libraries(vision_rtp_packetizer_test PRIVATE
    vision_rtp
    vision_profile
)

add_executable(vision_h264_sei_test tools/vision_h264_sei_test.cpp)
target_link_libraries(vision_h264_sei_test PRIVATE vision_h264)

# P3.2 UDP RTP网络发送模块
add_library(vision_udp_rtp STATIC
    stream/udp_rtp_sender.cpp
)

target_link_libraries(vision_udp_rtp PUBLIC vision_profile)

target_include_directories(vision_udp_rtp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(vision_udp_rtp PRIVATE
    -Wall -Wextra -Wpedantic
)

# RTP UDP发送测试
add_executable(vision_rtp_udp_test
    tools/vision_rtp_udp_test.cpp
)

target_link_libraries(vision_rtp_udp_test PRIVATE
    vision_rtp
    vision_udp_rtp
)

# P3.3 RTSP控制服务端
add_library(vision_rtsp STATIC
    stream/rtsp_control_server.cpp
)

# RTSP控制服务需要在SETUP阶段创建UDP RTP发送器
target_link_libraries(vision_rtsp PUBLIC
    vision_udp_rtp
)

target_include_directories(vision_rtsp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(vision_rtsp PRIVATE
    -Wall -Wextra -Wpedantic
)

add_executable(vision_rtsp_play_test tools/vision_rtsp_play_test.cpp)
target_link_libraries(vision_rtsp_play_test PRIVATE vision_rtsp vision_rtp Threads::Threads)

# OPTIONS / DESCRIBE功能测试
add_executable(vision_rtsp_probe
    tools/vision_rtsp_probe.cpp
)

target_link_libraries(vision_rtsp_probe PRIVATE
    vision_rtsp
    vision_h264
)

# 实时采集、MPP编码与RTP发送组合模块
add_library(vision_live_rtp STATIC
    stream/live_rtp_streamer.cpp
)

target_include_directories(vision_live_rtp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(vision_live_rtp PUBLIC
    vision_camera
    vision_mpp_encoder
    vision_rtp
    vision_udp_rtp
    Threads::Threads
)
target_link_libraries(vision_live_rtp PRIVATE vision_thread_config)

target_compile_options(vision_live_rtp PRIVATE
    -Wall -Wextra -Wpedantic
)

# 将实时视频业务加入已有RTSP测试程序
target_link_libraries(vision_rtsp_probe PRIVATE
    vision_live_rtp
)

# P4.4.2 RTSP + RKNN AI双分支
# AI模块已在VMware交叉编译为ARM64静态库

set(VISION_AI_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/prebuilt/rk3576"
)

set(VISION_AI_RUNTIME_DIR "" CACHE PATH "Directory containing the RKNN and RGA runtime libraries")
set(vision_ai_runtime_search)
if(VISION_AI_RUNTIME_DIR)
    list(APPEND vision_ai_runtime_search PATHS "${VISION_AI_RUNTIME_DIR}" NO_DEFAULT_PATH)
endif()

# A change to the runtime directory must re-resolve both libraries.
unset(vision_rknnrt_library CACHE)
unset(vision_rga_library CACHE)
find_library(vision_rknnrt_library NAMES rknnrt ${vision_ai_runtime_search})
find_library(vision_rga_library NAMES rga ${vision_ai_runtime_search})
if(NOT vision_rknnrt_library OR NOT vision_rga_library)
    message(FATAL_ERROR
        "RKNN or RGA runtime library not found. Install librknnrt and librga in the SDK "
        "search paths or set -DVISION_AI_RUNTIME_DIR=<directory containing both libraries>.")
endif()

if(EXISTS "${VISION_AI_DIR}/libturbojpeg.a")
    set(VISION_TURBOJPEG
        "${VISION_AI_DIR}/libturbojpeg.a"
    )
elseif(EXISTS "${VISION_AI_DIR}/libturbojpeg.so")
    set(VISION_TURBOJPEG
        "${VISION_AI_DIR}/libturbojpeg.so"
    )
else()
    message(FATAL_ERROR
        "TurboJPEG ARM64 library missing"
    )
endif()

if(NOT VISION_AI_INCLUDE_DIRS)
    message(FATAL_ERROR "Set VISION_AI_INCLUDE_DIRS to the SDK directories for yolov8.h, image_utils.h, common.h and rknn_api.h.")
endif()
find_path(VISION_RGA_INCLUDE_DIR NAMES im2d.h PATH_SUFFIXES rga)
if(NOT VISION_RGA_INCLUDE_DIR)
    message(FATAL_ERROR "Rockchip RGA headers not found. Set VISION_RGA_INCLUDE_DIR to the directory containing im2d.h.")
endif()

# Reuse only the model and postprocess objects. The original archive also
# contains obsolete LiveAiWorker and RgaPreprocessor implementations.
set(VISION_YOLO_ARCHIVE "${VISION_AI_DIR}/libvision_ai_worker.a")
set(VISION_YOLO_OBJECTS
    "${CMAKE_CURRENT_BINARY_DIR}/yolov8.cc.o"
    "${CMAKE_CURRENT_BINARY_DIR}/postprocess.cc.o"
)
add_custom_command(
    OUTPUT ${VISION_YOLO_OBJECTS}
    COMMAND "${CMAKE_AR}" x "${VISION_YOLO_ARCHIVE}" yolov8.cc.o postprocess.cc.o
    DEPENDS "${VISION_YOLO_ARCHIVE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    VERBATIM
)
set_source_files_properties(${VISION_YOLO_OBJECTS} PROPERTIES GENERATED TRUE EXTERNAL_OBJECT TRUE)
add_library(vision_ai_worker STATIC ai/live_ai_worker.cpp ai/rga_preprocessor.cpp ${VISION_YOLO_OBJECTS})
target_include_directories(vision_ai_worker PRIVATE ${VISION_AI_INCLUDE_DIRS})
target_include_directories(vision_ai_worker SYSTEM PRIVATE "${VISION_RGA_INCLUDE_DIR}")
target_link_libraries(vision_ai_worker PUBLIC
    vision_profile
    "${VISION_AI_DIR}/libimageutils.a"
    "${VISION_AI_DIR}/libfileutils.a"
    "${VISION_TURBOJPEG}"
    "${vision_rknnrt_library}"
    "${vision_rga_library}"
    Threads::Threads
    dl
    m
)
target_link_libraries(vision_ai_worker PRIVATE vision_thread_config)
target_link_libraries(vision_rtsp_probe PRIVATE vision_ai_worker)

# P5.1.1 RTSP服务停止与重启测试
# 不使用Camera、MPP或RKNN。
add_executable(vision_rtsp_stop_test
    tools/vision_rtsp_stop_test.cpp
)

target_link_libraries(vision_rtsp_stop_test PRIVATE
    vision_rtsp
    Threads::Threads
)

# P5.1.2：视觉子系统统一生命周期管理
add_library(vision_manager STATIC
    vision_manager.cpp
)

target_include_directories(vision_manager PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(vision_manager PUBLIC
    vision_rtsp
    vision_live_rtp
    vision_h264

    vision_ai_worker
    Threads::Threads
)
target_link_libraries(vision_manager PRIVATE vision_thread_config vision_cpu_dma_latency)

# 独立验收VisionManager，不影响原RTSP探针
add_executable(vision_manager_test
    tools/vision_manager_test.cpp
)

target_link_libraries(vision_manager_test PRIVATE
    vision_manager
)

# P5.2.1：独立V4L2采集工作线程
add_library(vision_camera_worker STATIC
    camera/camera_capture_worker.cpp
)

target_include_directories(vision_camera_worker PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(vision_camera_worker PUBLIC
    vision_camera
    Threads::Threads
)
target_link_libraries(vision_camera_worker PRIVATE vision_thread_config)

target_compile_options(vision_camera_worker PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

# 不依赖RTSP/MPP/RKNN的独立采集测试
add_executable(vision_camera_worker_test
    tools/vision_camera_worker_test.cpp
)

target_link_libraries(vision_camera_worker_test PRIVATE
    vision_camera_worker
)

# P5.2.2：VisionManager使用独立摄像头采集模块
target_link_libraries(vision_manager PUBLIC
    vision_camera_worker
)

# P5.3.1 人员存在事件状态机
add_library(vision_presence_events STATIC
    events/person_presence_processor.cpp
)

target_include_directories(vision_presence_events PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_features(vision_presence_events PUBLIC
    cxx_std_17
)

target_compile_options(vision_presence_events PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

# 独立状态机测试，无需连接摄像头
add_executable(vision_presence_event_test
    tools/vision_presence_event_test.cpp
)

target_link_libraries(vision_presence_event_test PRIVATE
    vision_presence_events
)

target_link_libraries(vision_manager PUBLIC
    vision_presence_events
)

# P5.3.3：危险区域入侵检测
add_library(vision_roi_events STATIC
    events/roi_intrusion_processor.cpp
)

target_include_directories(vision_roi_events PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(vision_roi_events PUBLIC
    vision_presence_events
)

target_compile_features(vision_roi_events PUBLIC cxx_std_17)

add_executable(vision_roi_intrusion_test
    tools/vision_roi_intrusion_test.cpp
)

target_link_libraries(vision_roi_intrusion_test PRIVATE
    vision_roi_events
)

target_link_libraries(vision_manager PUBLIC
    vision_roi_events
)
