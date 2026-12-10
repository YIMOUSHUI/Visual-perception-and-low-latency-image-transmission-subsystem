
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include "stream/rtp_send_queue.h"
#include "stream/encode_frame_queue.h"
#include "camera/capture_stop_event.h"
#include "overlay/nv12_box_osd.h"
#include "overlay/nv12_roi_osd.h"
#include "vision_osd_mode.h"

class V4L2Capture;
struct VideoFrameView;

namespace vision
{

class UdpRtpSender;
class RtpH264Packetizer;
struct PersonSnapshot;
namespace perf { class Session; }

enum class LiveStreamState
{
    Idle,
    Starting,
    Running,
    Stopped,
    Failed
};

// 实时摄像头采集、硬件编码及RTP发送会话。
// 不拥有UdpRtpSender，其生命周期由RTSP控制层管理。
class LiveRtpStreamer final
{
public:
    explicit LiveRtpStreamer(bool rt_tune = false);
    ~LiveRtpStreamer();

    // 只允许在start()之前设置。
    // 回调在采集线程同步执行，可显式保留一份租约。
    using FrameTap = std::function<void(const V4L2FrameLease&)>;

    void setFrameTap(FrameTap tap);

    using OverlayProvider = std::function<void(PersonSnapshot&)>;

    void setOverlayProvider(OverlayProvider provider);
    // Configured by the session owner before starting any of its workers.
    void setOsdMode(VisionOsdMode mode) noexcept { osd_mode_ = mode; }

    // Optional static ROI boundary. Set before starting any video session.
    // Empty polygon disables ROI OSD and keeps original DMA-BUF fast path.
    void setRoiPolygon(std::vector<Nv12RoiVertex> vertices);

    LiveRtpStreamer(const LiveRtpStreamer&) = delete;
    LiveRtpStreamer& operator=(const LiveRtpStreamer&) = delete;

    bool start(UdpRtpSender& sender, std::uint16_t& sequence, std::uint32_t& timestamp);

    // 新模式：摄像头由CameraCaptureWorker管理，RTSP只控制RTP会话。
    bool startExternal(UdpRtpSender& sender,
                       std::uint16_t& sequence,
                       std::uint32_t& timestamp,
                       unsigned driver_buffers,
                       perf::Session* profile = nullptr);

    // Called by RTSP only after the first PLAY response is written to TCP.
    void startPlayback() noexcept;
    bool isStreaming() const noexcept;
    void submitExternalFrame(const V4L2FrameLease& lease) noexcept;

    // For an owner of a frame tap: stop producing before joining the tap's consumer.
    void stopCapture() noexcept;
    void stop() noexcept;

    bool hasFailed() const noexcept
    {
        return state_.load() == LiveStreamState::Failed;
    }

private:
    bool startSender(UdpRtpSender& sender, std::uint16_t& sequence, std::uint32_t& timestamp,
                     perf::Session* profile);
    bool startEncoder(unsigned driver_buffers, bool with_ai, perf::Session* profile);
    void stopCaptureLocked() noexcept;
    void stopLocked() noexcept;
    void run();
    void runEncoder(perf::Session* profile);
    void runSender(UdpRtpSender& sender, perf::Session* profile, std::uint32_t generation);
    void sendFrame(std::int64_t timestamp_us) noexcept;


    std::unique_ptr<V4L2Capture> camera_;
    std::unique_ptr<RtpH264Packetizer> packetizer_;

    FrameTap frame_tap_;
    OverlayProvider overlay_provider_;
    std::vector<Nv12RoiVertex> roi_polygon_;
    VisionOsdMode osd_mode_ = VisionOsdMode::Sei;
    const bool rt_tune_;
    std::thread worker_;
    std::thread encode_worker_;
    std::thread send_worker_;
    CaptureStopEvent capture_stop_;
    EncodeFrameQueue encode_queue_;
    RtpSendQueue send_queue_;
    EncodedPacketItem encoded_;
    std::unique_ptr<perf::Session> owned_profile_;

    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> idr_requested_{false};
    std::atomic<std::uint64_t> playing_generation_{0};
    std::atomic<LiveStreamState> state_{LiveStreamState::Idle};

    std::uint32_t initial_timestamp_ = 0;

    std::mutex lifecycle_mutex_;
    std::uint64_t prepared_generation_ = 0;

};

} // namespace vision
