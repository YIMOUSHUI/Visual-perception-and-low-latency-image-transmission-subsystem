#include "vision_manager.h"
#include "tools/launch_options.h"

#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

namespace
{

volatile std::sig_atomic_t running = 1;

void onSignal(int)
{
    running = 0;
}

}

int main(int argc, char* argv[])
{
    vision::tools::LaunchOptions launch;
    const auto status = vision::tools::parseLaunchOptions(argc, argv, launch);
    if (status != vision::tools::LaunchStatus::Ready)
    {
        return status == vision::tools::LaunchStatus::Help ? 0 : 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    vision::VisionOptions options;

    options.sdp_h264_file = launch.sdp_h264_file;
    options.model_file = launch.model_file;
    options.rtsp_port = launch.rtsp_port;

    vision::VisionManager manager;

    if (!manager.start(options))
    {
        std::cerr << "VisionManager start failed\n";
        return 1;
    }

    std::cout << "VisionManager started\n";

    while (running && !manager.hasFailed())
    {
        std::this_thread::sleep_for(
            std::chrono::milliseconds(200)
        );
    }

    const bool failed = manager.hasFailed();

    manager.stop();

    std::cout << "VisionManager stopped\n";

    return failed ? 1 : 0;
}