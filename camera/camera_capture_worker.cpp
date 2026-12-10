
#include "camera/camera_capture_worker.h"

#include "camera/v4l2_capture.h"
#include "camera/video_frame.h"
#include "common/thread_config.h"

#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <utility>

namespace vision
{

CameraCaptureWorker::~CameraCaptureWorker()
{
    stop();
}

bool CameraCaptureWorker::start(const std::string& device_path, FrameCallback callback,
                                perf::Session* profile)
{
    if (!callback) { return false; }
    return startLeased(device_path, [callback = std::move(callback)](const V4L2FrameLease& lease)
    {
        return callback(lease.view());
    }, profile);
}

bool CameraCaptureWorker::startLeased(const std::string& device_path, V4L2Capture::LeaseCallback callback,
                                     perf::Session* profile, unsigned requested_buffers)
{
    if (worker_.joinable() || camera_ || device_path.empty() || !callback)
    {
        std::cerr
            << "[CameraWorker] Invalid start request\n";
        return false;
    }

    auto camera = std::make_unique<V4L2Capture>(device_path);

    if (!stop_event_.prepare() || !camera->initialize(true, requested_buffers))
    {
        std::cerr
            << "[CameraWorker] V4L2 initialization failed\n";
        return false;
    }

    buffer_count_ = camera->bufferCount();
    camera_ = std::move(camera);
    stop_requested_.store(false);
    running_.store(true);
    failed_.store(false);
    frame_count_.store(0);

    try
    {
        worker_ = std::thread(
            [this, callback = std::move(callback), profile]()
            {
                configureCurrentThread(threadConfig(VisionThreadRole::Capture), rt_tune_);
                bool capture_ok = false;

                try
                {
                    capture_ok = camera_->captureLeases(
                        std::numeric_limits<unsigned int>::max(),

                        [this, &callback](
                            const V4L2FrameLease& lease) -> bool
                        {
                            if (stop_requested_.load())
                            {
                                return true;
                            }

                            if (!callback(lease))
                            {
                                return false;
                            }

                            frame_count_.fetch_add(1);

                            return true;
                        }, profile, stop_event_.fd()
                    );
                }
                catch (const std::exception& error)
                {
                    std::cerr
                        << "[CameraWorker] Exception: "
                        << error.what() << '\n';
                }
                catch (...)
                {
                    std::cerr
                        << "[CameraWorker] Unknown exception\n";
                }

                // Only a controller-requested stop is expected here.
                if (!stop_requested_.load())
                {
                    failed_.store(true);

                    std::cerr
                        << "[CameraWorker] Capture exited unexpectedly"
                        << ", capture_ok=" << capture_ok
                        << '\n';
                }

                running_.store(false);
            }
        );
    }
    catch (const std::exception& error)
    {
        running_.store(false);
        failed_.store(true);
        camera_.reset();
        buffer_count_ = 0;

        std::cerr
            << "[CameraWorker] Cannot create thread: "
            << error.what() << '\n';

        return false;
    }

    return true;
}

void CameraCaptureWorker::stop() noexcept
{
    stopCapture();
    camera_.reset(); // Drains retained leases before STREAMOFF and unmap.
    buffer_count_ = 0;
}

void CameraCaptureWorker::stopCapture() noexcept
{
    stop_requested_.store(true);
    stop_event_.signal();

    if (worker_.joinable())
    {
        worker_.join();
    }

    running_.store(false);
}

bool CameraCaptureWorker::isRunning() const noexcept
{
    return running_.load();
}

bool CameraCaptureWorker::hasFailed() const noexcept
{
    return failed_.load();
}

std::uint64_t CameraCaptureWorker::frameCount() const noexcept
{
    return frame_count_.load();
}

} // namespace vision
