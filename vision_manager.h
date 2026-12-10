#pragma once

#include "vision_osd_mode.h"

#include <cstdint>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>

namespace vision
{

// Discrete event emitted by the visual AI after debouncing.
// Called on the AI inference thread; never contains camera buffer pointers.
struct VisionBusinessEvent
{
    std::string event_type;
    std::string roi_id;
    std::uint64_t inference_id = 0;
    std::uint32_t source_sequence = 0;
    std::size_t person_count = 0;
};

struct VisionOptions
{
    std::string sdp_h264_file;
    std::string model_file;
    std::uint16_t rtsp_port = 8554;

    // The host application supplies ROI settings before start().
    bool roi_enabled = false;
    std::string roi_polygon_spec;

    // The application can enqueue events for asynchronous processing.
    // Return immediately and keep blocking I/O off the inference thread.
    std::function<void(const VisionBusinessEvent&)> event_callback;
    VisionOsdMode osd_mode = VisionOsdMode::Sei;
    bool rt_tune = false;
};

class VisionManager final
{
public:
    VisionManager();
    ~VisionManager();

    VisionManager(const VisionManager&) = delete;
    VisionManager& operator=(const VisionManager&) = delete;

    bool start(const VisionOptions& options);
    void stop() noexcept;
    bool hasFailed() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}
