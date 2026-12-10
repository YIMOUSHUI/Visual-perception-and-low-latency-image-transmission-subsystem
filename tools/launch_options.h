#pragma once

#include <charconv>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>

namespace vision::tools
{

struct LaunchOptions
{
    std::string sdp_h264_file;
    std::string model_file;
    std::uint16_t rtsp_port = 8554;
};

enum class LaunchStatus { Ready, Help, Invalid };

inline const char* envOrDefault(const char* name, const char* fallback)
{
    const char* value = std::getenv(name);
    return value && *value ? value : fallback;
}

inline LaunchStatus parseLaunchOptions(int argc, char* const argv[], LaunchOptions& options)
{
    const auto printUsage = [&](std::ostream& output)
    {
        output << "Usage: " << argv[0] << " [sdp.h264 [model.rknn [port]]]\n"
                  "Arguments override VISION_SDP_H264_FILE, VISION_MODEL_FILE and VISION_RTSP_PORT.\n"
                  "Defaults: ./imx415_mpp.h264, ./model/yolov8n_rk3576.rknn, 8554.\n"
                  "Run from a directory with ./model/coco_80_labels_list.txt.\n";
    };

    if (argc == 2 && std::string_view(argv[1]) == "--help")
    {
        printUsage(std::cout);
        return LaunchStatus::Help;
    }

    if (argc > 4)
    {
        printUsage(std::cerr);
        return LaunchStatus::Invalid;
    }

    options.sdp_h264_file = argc > 1 ? argv[1] : envOrDefault("VISION_SDP_H264_FILE", "./imx415_mpp.h264");
    options.model_file = argc > 2 ? argv[2] : envOrDefault("VISION_MODEL_FILE", "./model/yolov8n_rk3576.rknn");
    if (options.sdp_h264_file.empty() || options.model_file.empty())
    {
        std::cerr << "H.264 and model paths must be nonempty\n";
        printUsage(std::cerr);
        return LaunchStatus::Invalid;
    }

    const std::string_view port(argc > 3 ? argv[3] : envOrDefault("VISION_RTSP_PORT", "8554"));
    unsigned parsed_port = 0;
    const auto end = port.data() + port.size();
    const auto result = std::from_chars(port.data(), end, parsed_port);
    if (result.ec != std::errc{} || result.ptr != end || parsed_port == 0 || parsed_port > 65535)
    {
        std::cerr << "RTSP port must be an integer in 1..65535\n";
        printUsage(std::cerr);
        return LaunchStatus::Invalid;
    }

    options.rtsp_port = static_cast<std::uint16_t>(parsed_port);
    return LaunchStatus::Ready;
}

} // namespace vision::tools
