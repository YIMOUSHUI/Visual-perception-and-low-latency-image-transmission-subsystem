
#pragma once

#include "camera/capture_stop_event.h"
#include "camera/v4l2_capture.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>

struct VideoFrameView;

namespace vision
{

namespace perf { class Session; }

// Owns the capture producer and its V4L2 mappings.
// The synchronous callback borrows the view. The leased callback can retain it.
class CameraCaptureWorker final
{
public:
    using FrameCallback =
        std::function<bool(const VideoFrameView&)>;

    explicit CameraCaptureWorker(bool rt_tune = false) noexcept : rt_tune_(rt_tune) {}
    ~CameraCaptureWorker();

    CameraCaptureWorker(const CameraCaptureWorker&) = delete;
    CameraCaptureWorker& operator=(const CameraCaptureWorker&) = delete;

    bool start(
        const std::string& device_path,
        FrameCallback callback,
        perf::Session* profile = nullptr
    );

    bool startLeased(const std::string& device_path, V4L2Capture::LeaseCallback callback,
                     perf::Session* profile = nullptr, unsigned requested_buffers = 8);

    // Stop producing frames but keep all mappings alive for the consumers.
    void stopCapture() noexcept;
    unsigned bufferCount() const noexcept { return buffer_count_; }

    // 必须由采集线程之外的控制线程调用。
    void stop() noexcept;

    bool isRunning() const noexcept;
    bool hasFailed() const noexcept;
    std::uint64_t frameCount() const noexcept;

private:
    const bool rt_tune_;
    std::thread worker_;
    std::unique_ptr<V4L2Capture> camera_;
    CaptureStopEvent stop_event_;
    unsigned buffer_count_ = 0;

    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> failed_{false};

    std::atomic<std::uint64_t> frame_count_{0};
};

} // namespace vision
