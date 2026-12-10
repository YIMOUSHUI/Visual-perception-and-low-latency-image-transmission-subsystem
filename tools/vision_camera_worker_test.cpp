
#include "camera/camera_capture_worker.h"
#include "camera/video_frame.h"

#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>

int main()
{
    vision::CameraCaptureWorker camera;

    if (!camera.start(
        "/dev/video-camera0",

        [](const VideoFrameView& frame) -> bool
        {
            return frame.data != nullptr &&
                   frame.size > 0 &&
                   frame.width > 0 &&
                   frame.height > 0;
        }))
    {
        std::cerr << "Camera worker start failed\n";
        return 1;
    }

    // 不启动RTSP或AI，独立连续采集6秒。
    for (int second = 1; second <= 6; ++second)
    {
        std::this_thread::sleep_for(
            std::chrono::seconds(1)
        );

        std::cout
            << "[CameraWorker TEST] elapsed="
            << second
            << "s, frames="
            << camera.frameCount()
            << '\n';

        if (camera.hasFailed() || !camera.isRunning())
        {
            break;
        }
    }

    const bool failed_before_stop = camera.hasFailed();

    camera.stop();

    const auto frames = camera.frameCount();

    const bool passed =
        !failed_before_stop &&
        !camera.hasFailed() &&
        frames >= 100;

    std::cout
        << "[CameraWorker TEST] "
        << (passed ? "PASS" : "FAIL")
        << ", frames=" << frames
        << '\n';

    return passed ? 0 : 1;
}
