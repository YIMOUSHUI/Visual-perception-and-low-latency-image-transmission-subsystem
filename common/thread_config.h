#pragma once

#include <pthread.h>
#include <string_view>

namespace vision
{

enum class VisionThreadRole { Capture, RtpSender, Encoder, Ai, Rtsp };

struct ThreadConfig
{
    std::string_view name;
    unsigned cpu_mask = 0;
    int policy = SCHED_OTHER;
    int priority = 0;
};

ThreadConfig threadConfig(VisionThreadRole role) noexcept;
bool configuredRtTune(bool fallback = false) noexcept;

using SetThreadSchedule = int (*)(pthread_t, int, const sched_param*);

// Call once at worker entry. Thread names and the effective state are logged in both modes.
void configureCurrentThread(ThreadConfig config, bool rt_tune = false,
                            SetThreadSchedule set_schedule = ::pthread_setschedparam) noexcept;

} // namespace vision
