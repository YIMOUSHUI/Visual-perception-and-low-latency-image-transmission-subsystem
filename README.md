# RK3576 实时视觉感知与低延迟图传

基于 Rockchip RK3576 的 C++17 用户态视觉流水线。IMX415 经 ISP 输出 1920×1080 NV12，RGA 完成模型输入预处理，RKNPU 运行 YOLOv8n，VPU 经 MPP 编码 H.264，ARM 大小核负责帧调度、事件处理与 RTSP/RTP 传输。系统在 LubanCat-3IO 上完成过约 60 FPS 的实机推流验证。

## 数据流与所有权

```mermaid
flowchart LR
    SENSOR["IMX415 → CIF / ISP"] --> CAP["v4l2_cap · V4L2 出队"]
    CAP --> POOL["8 块 DMA-BUF 帧池 · 原子引用租约"]
    POOL --> EQ["原始帧编码队列"]
    EQ --> MPP["mpp_enc · MPP H.264 / SEI"]
    POOL --> AIQ["AI 最新帧单槽"]
    AIQ --> AI["ai_worker · RGA → RKNN"]
    AI --> SNAP["检测快照 / 人员与 ROI 事件"]
    SNAP --> MPP
    MPP --> SPSC["8 槽 SPSC · GOP 丢弃与恢复"]
    SPSC --> RTP["rtp_send · RTP / UDP"] --> VLC["播放器"]
    VLC <-->|"RTSP 控制"| RTSP["rtsp_srv"]
    RTSP -->|"会话启停"| MPP
    RTSP -->|"管理 UDP 发送器"| RTP
```

- **帧池与背压**。默认申请 8 块 V4L2 DMA-BUF。按驱动实际分配动态计算额度，8 块时预留驱动 2 块、采集 1 块、编码最多 3 块、AI 最多 2 块。编码侧最多两帧排队和一帧在编码，AI 侧最多一帧待处理和一帧在预处理。帧租约的最后一个引用释放时归还缓冲，编码队列拥塞时优先保留新帧。
- **双路 DMA-BUF 输入**。MPP 直接导入符合布局要求的相机缓冲。AI 每六帧提交一次，RGA 将 NV12 转为模型输入，并在进入 RKNN 推理前释放相机租约。RGA 对不兼容的 DMA-BUF 可回退至映射地址输入。
- **带内元数据**。默认 `VISION_OSD_MODE=sei`，把人员框、ROI 与帧标识写入 H.264 NALU Type 6 的 `user_data_unregistered` SEI，像素帧保持 MPP 直通。`cpu` 模式在编码器自有的 NV12 副本上绘制，供对照。`off` 模式关闭叠加与自定义 SEI。
- **推流与退出**。RTSP 处理单客户端会话，媒体通过 RTP/UDP 发送。发送侧使用容量为 8 的无锁 SPSC 队列，在积压导致参考链断开后丢弃相关非 IDR 帧，以可用 IDR 恢复。采集、发送队列与 RTSP 使用 `eventfd` 唤醒阻塞等待，摄像头释放前排空在途租约。
- **实时调度**。启用 `VISION_RT_TUNE=1` 后，采集、发送、编码分别在 CPU4、CPU5、CPU6 使用 `SCHED_FIFO` 优先级 70、65、60。AI 和 RTSP 使用 CPU0–3 上的普通调度。程序用优先级继承互斥锁保护跨线程共享状态，内核允许时申请 CPU 延迟 QoS。

## 板端实测

数据来自独立化前已归档的 P0–P4-A 板端验收。平台为 LubanCat-3IO、IMX415、YOLOv8n 和 H.264 RTSP/UDP。各阶段的测量边界和负载见右列。

| 指标 | 基线 → 优化后 | 场景及口径 |
| --- | ---: | --- |
| 采集回调 P99 | **14.89 → 0.04 ms** | P0 同步链路到 P3 异步链路。P0 计到 QBUF，P3 计到采集侧归还租约。 |
| 采集到板端 RTP 发出 | **16,812 帧，59.99 FPS** | P3 SEI 正常推流稳定段 280.24 秒，MPP 直通 16,812 帧，RGA 直通 2,802 次。 |
| NV12 拷贝与绘制 | **省去平均 2.15 ms/帧** | P3 同二进制 `cpu` / `sei` 对照，各约 60 秒，静态 ROI 开启且场景无人。 |
| 推流中 Ctrl+C 到进程退出 | **1,122.4 → 171.6 ms** | P2 → P3 历史整进程测量。P3 的视觉资源清理阶段为 61.53 ms。 |
| `mpp_enc` 唤醒至切入的 Max | **728 → 16 µs** | P4-A 六路 CPU 干扰组，约 2 秒 `trace_clock=mono` 调度轨迹，相同 TID 从唤醒配对到下一次切入。 |
| 五个视觉工作线程 CPU% 合计 | **12.99%** | P4-A 实验组的 30 秒空载推流段，按归档的五个线程 CPU% 求和。 |
| 大核满载峰温 | **76.7 → 61.9 °C** | 无散热片，六路 CPU 干扰 90 秒，大核从 2.208 GHz 调为 1.608 GHz，峰温下降 **14.8 °C**。 |

P4-A 使用相同二进制和场景做 A/B，将绑核与实时优先级、IRQ 亲和性、频率、UDP 发送缓冲和 CPU 延迟 QoS 组合启用。表中的回调、调度与编码指标各有独立计时边界，板端发出计数终止于 UDP 发送路径。

## 目录

| 路径 | 职责 |
| --- | --- |
| `camera/` | V4L2 NV12 采集、DMA-BUF 导出、帧租约和消费者配额，入口为 `v4l2_capture.cpp`。 |
| `encoder/` | `mpp_encoder.cpp` 配置 H.264 硬件编码、DMA-BUF 导入和 IDR。 |
| `ai/` | `live_ai_worker.cpp` 管理 AI 线程和结果快照，`rga_preprocessor.cpp` 实现 RGA 预处理。 |
| `stream/` | `live_rtp_streamer.cpp` 组织编码与发送，另有 Annex-B/SEI、RTP 分片、RTSP 服务及 SPSC 队列。 |
| `events/` | 人员存在和 ROI 入侵状态机。 |
| `overlay/` | 用于 CPU 绘制模式的 NV12 人员框和区域边线。 |
| `common/` | 线程配置、优先级继承锁、CPU 延迟 QoS 和 `pipeline_profile.cpp` 分阶段统计。 |
| `scripts/` | `p4a_tune.sh` 查看、应用与恢复系统级调优。 |
| `prebuilt/rk3576/` | 四个 AArch64 静态库，用于模型执行、后处理和工具函数。 |
| `tools/` | 独立启动入口、协议回环、离线检查以及板端联调。 |

`vision_manager.h` 暴露上层接入 API。调用方通过 `VisionOptions` 传入媒体与模型路径、ROI 参数和可选事件回调。回调在 AI 线程上执行，应快速返回。

### ARM64 静态库

四个归档来自既有 RK3576 YOLOv8 移植产物，合计 990,790 B。它们使用 AArch64 ELF 对象，需与板端运行时 ABI 匹配。

| 归档 | 用途 |
| --- | --- |
| `libvision_ai_worker.a` | 仅提取 `yolov8.cc.o` 和 `postprocess.cc.o`，分别提供模型调用和检测后处理。AI worker 和 RGA 预处理使用本仓源码编译。 |
| `libfileutils.a` | YOLOv8 移植中的模型与辅助文件读写。 |
| `libimageutils.a` | YOLOv8 移植中的图像转换和缓冲辅助函数。 |
| `libturbojpeg.a` | 图像工具依赖的 TurboJPEG 实现。 |

## 板端构建与运行

### 构建依赖

- Linux AArch64、CMake 3.16+、C++17 编译器和线程库。
- Rockchip MPP 开发头文件及 `librockchip_mpp.so`，RGA 开发头文件及 `librga.so`，RKNPU 的 `rknn_api.h` 及 `librknnrt.so`。
- RKNN Model Zoo 的 YOLOv8 C++ 示例头文件 `yolov8.h` 与工具头文件 `image_utils.h`、`common.h`。
- 运行时准备面向 RK3576 的 YOLOv8n RKNN 模型与 COCO 标签文件。相机节点使用 `/dev/video-camera0`，设备输出需为 1920×1080 的 NV12 单内存平面布局。

以下命令从仓库根目录执行。将 SDK 目录改为板上实际安装位置。若两个运行时均已安装在系统的库搜索路径，可省略 `VISION_AI_RUNTIME_DIR`。

```bash
model_zoo=/opt/rknn_model_zoo
rknn_include="$model_zoo/3rdparty/rknpu2/include"
rga_include="$model_zoo/3rdparty/librga/include"
runtime_dir=/opt/rk3576-runtime/lib

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DVISION_AI_INCLUDE_DIRS="$model_zoo/examples/yolov8/cpp;$model_zoo/utils;$rknn_include" \
  -DVISION_RGA_INCLUDE_DIR="$rga_include" \
  -DVISION_AI_RUNTIME_DIR="$runtime_dir"
cmake --build build --parallel
```

MPP 安装在自定义目录时，在配置命令中补充 `-DROCKCHIP_MPP_INCLUDE_DIR=/path/to/include/rockchip` 与 `-DROCKCHIP_MPP_LIBRARY=/path/to/librockchip_mpp.so`。运行时目录中的两种库都必须存在，配置失败会提示缺失的依赖。

### 启动推流

在工作目录准备 `model/yolov8n_rk3576.rknn` 与 `model/coco_80_labels_list.txt`。COCO 标签由后处理对象按当前工作目录读取。用相同相机和编码器生成带 SPS/PPS 的 Annex-B 样本，供程序构造 SDP。

```bash
# 从仓库根目录执行，确认编解码与相机设备权限可用
./build/vision_live_encode_test ./imx415_mpp.h264 120
./build/vision_h264_inspect ./imx415_mpp.h264

export LD_LIBRARY_PATH="$runtime_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
VISION_OSD_MODE=sei ./build/vision_manager_test \
  ./imx415_mpp.h264 ./model/yolov8n_rk3576.rknn 8554
```

`vision_manager_test` 和 `vision_rtsp_probe` 均支持 `--help` 和三个可选位置参数 `[sdp.h264 [model.rknn [port]]]`。指定位置参数时覆盖对应环境变量 `VISION_SDP_H264_FILE`、`VISION_MODEL_FILE`、`VISION_RTSP_PORT`。默认值分别为 `./imx415_mpp.h264`、`./model/yolov8n_rk3576.rknn`、`8554`。

在客户端的 VLC 中选择「打开网络串流」，填入 `rtsp://<板端地址>:8554/live`。也可用以下命令，把主机名换成板端可达地址。媒体使用 RTP/UDP，VLC 应允许 UDP 传输。

```bash
board=your-rk3576-host
vlc "rtsp://$board:8554/live"
```

### 实时调优

脚本针对 LubanCat-3IO 的中断和频率布局。先检查设备与状态，再由管理员应用。测试结束后用 `restore` 还原已保存的 IRQ、频率和 UDP 缓冲配置。

```bash
sudo bash scripts/p4a_tune.sh status
sudo bash scripts/p4a_tune.sh apply --big-freq 1608000
sudo env VISION_RT_TUNE=1 VISION_OSD_MODE=sei LD_LIBRARY_PATH="$LD_LIBRARY_PATH" \
  ./build/vision_manager_test ./imx415_mpp.h264 ./model/yolov8n_rk3576.rknn 8554
# Ctrl+C 停止推流后
sudo bash scripts/p4a_tune.sh restore
```

### 配套内核与驱动说明（板端侧）

部署环境配合 RK3576 Linux 6.1 板端内核裁剪与 IMX415 V4L2 Subdev 帧控调优。相机链路的媒体拓扑、传感器帧率与缓冲导出能力由板端内核、设备树和驱动提供。相关源码位于板端内核树。这一仓库维护用户态 C++17 流水线和系统调优脚本。

## 单元与集成测试

使用 `./build/<目标名>` 运行 CMake 生成的可执行文件。

| 类型 | 关键目标 |
| --- | --- |
| 并发、帧池与统计 | `vision_frame_pool_test`、`vision_ai_async_test`、`vision_rtp_send_queue_test`、`vision_profile_test` |
| 实时调度原语 | `vision_thread_config_test`、`vision_cpu_dma_latency_test`、`vision_pi_mutex_test` |
| H.264、SEI 与 RTSP 回环 | `vision_h264_sei_test`、`vision_rtp_packetizer_test`、`vision_rtsp_play_test`、`vision_rtsp_stop_test` |
| 人员与 ROI 事件 | `vision_presence_event_test`、`vision_roi_intrusion_test` |
| 板端硬件与全链路 | `vision_probe`、`vision_capture_test`、`vision_camera_worker_test`、`vision_mpp_probe`、`vision_encode_test`、`vision_live_encode_test`、`vision_manager_test`、`vision_rtsp_probe` |
| 码流与网络诊断 | `vision_h264_inspect`、`vision_rtp_udp_test` |

`vision_pi_mutex_test` 在普通用户下覆盖基础协议、锁与条件变量。其实际 FIFO 优先级继承子项需要 root 与系统调度支持。

`tools/` 另保留 `vision_roi_osd_test.cpp`、`vision_rga_preprocess_test.cpp` 与 `vision_ai_live_probe.cpp` 诊断源码，可按各自依赖单独编译。
