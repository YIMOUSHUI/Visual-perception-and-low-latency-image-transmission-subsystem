#include "common/thread_config.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <strings.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace vision
{
namespace
{

constexpr std::size_t thread_name_capacity = 16;

const char* policyName(int policy) noexcept
{
    switch (policy)
    {
    case SCHED_OTHER: return "SCHED_OTHER";
    case SCHED_FIFO: return "SCHED_FIFO";
    case SCHED_RR: return "SCHED_RR";
    case SCHED_BATCH: return "SCHED_BATCH";
    case SCHED_IDLE: return "SCHED_IDLE";
    default: return "unknown";
    }
}

void setThreadName(pthread_t thread, std::string_view name) noexcept
{
    const auto valid = [](unsigned char ch) { return ch >= 0x20 && ch <= 0x7e; };
    if (name.empty() || !std::all_of(name.begin(), name.end(), valid))
    {
        std::fprintf(stderr, "[VISION THREAD] invalid name, expected printable ASCII\n");
        return;
    }

    char shortened[thread_name_capacity]{};
    name.copy(shortened, sizeof(shortened) - 1);
    const int error = ::pthread_setname_np(thread, shortened);
    if (error)
    {
        std::fprintf(stderr, "[VISION THREAD] %s name failed: %s\n",
                     shortened, std::strerror(error));
    }
}

void logThreadState(pthread_t thread, long tid, bool rt_tune) noexcept
{
    char name[thread_name_capacity]{};
    const bool named = ::pthread_getname_np(thread, name, sizeof(name)) == 0;
    int policy = -1;
    sched_param param{};
    const bool scheduled = ::pthread_getschedparam(thread, &policy, &param) == 0;

    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    const bool affinity = ::pthread_getaffinity_np(thread, sizeof(cpus), &cpus) == 0;
    char mask[(CPU_SETSIZE + 3) / 4 + 3]{};
    std::size_t pos = 0;
    if (affinity)
    {
        mask[pos++] = '0';
        mask[pos++] = 'x';
        for (int group = (CPU_SETSIZE - 1) / 4; group >= 0; --group)
        {
            unsigned digit = 0;
            for (int bit = 0; bit < 4; ++bit)
            {
                if (CPU_ISSET(group * 4 + bit, &cpus)) { digit |= 1U << bit; }
            }
            if (digit != 0 || pos > 2 || group == 0) { mask[pos++] = "0123456789abcdef"[digit]; }
        }
    }
    std::fprintf(stderr, "[VISION THREAD] tid=%ld name=%s affinity=%s policy=%s priority=%d rt_tune=%d\n",
                 tid, named ? name : "unknown", affinity ? mask : "unknown",
                 scheduled ? policyName(policy) : "unknown", scheduled ? param.sched_priority : -1,
                 static_cast<int>(rt_tune));
}

} // namespace

ThreadConfig threadConfig(VisionThreadRole role) noexcept
{
    switch (role)
    {
    case VisionThreadRole::Capture: return {"v4l2_cap", 1U << 4, SCHED_FIFO, 70};
    case VisionThreadRole::RtpSender: return {"rtp_send", 1U << 5, SCHED_FIFO, 65};
    case VisionThreadRole::Encoder: return {"mpp_enc", 1U << 6, SCHED_FIFO, 60};
    case VisionThreadRole::Ai: return {"ai_worker", 0x0fU, SCHED_OTHER, 0};
    case VisionThreadRole::Rtsp: return {"rtsp_srv", 0x0fU, SCHED_OTHER, 0};
    }
    return {};
}

bool configuredRtTune(bool fallback) noexcept
{
    const char* value = std::getenv("VISION_RT_TUNE");
    if (!value) { return fallback; }
    if (::strcasecmp(value, "1") == 0 || ::strcasecmp(value, "true") == 0) { return true; }
    if (::strcasecmp(value, "0") == 0 || ::strcasecmp(value, "false") == 0) { return false; }
    std::fprintf(stderr, "[VISION THREAD] invalid VISION_RT_TUNE, using option value %d\n",
                 static_cast<int>(fallback));
    return fallback;
}

void configureCurrentThread(ThreadConfig config, bool rt_tune, SetThreadSchedule set_schedule) noexcept
{
    const auto self = ::pthread_self();
    const long tid = ::syscall(SYS_gettid);
    setThreadName(self, config.name);
    if (rt_tune)
    {
        int policy = config.policy;
        sched_param param{};
        param.sched_priority = config.priority;
        if (config.cpu_mask)
        {
            cpu_set_t cpus;
            CPU_ZERO(&cpus);
            for (int cpu = 0; cpu < std::numeric_limits<unsigned>::digits; ++cpu)
            {
                if (config.cpu_mask & (1U << cpu)) { CPU_SET(cpu, &cpus); }
            }
            const int error = ::pthread_setaffinity_np(self, sizeof(cpus), &cpus);
            if (error)
            {
                // Keep an unpinned worker out of FIFO on shared CPUs.
                std::fprintf(stderr, "[VISION THREAD] tid=%ld affinity 0x%x failed: %s. Using SCHED_OTHER\n",
                             tid, config.cpu_mask, std::strerror(error));
                policy = SCHED_OTHER;
                param = {};
            }
        }

        const int error = set_schedule(self, policy, &param);
        if (error && policy == SCHED_FIFO)
        {
            std::fprintf(stderr, "[VISION THREAD] tid=%ld SCHED_FIFO priority=%d failed: %s. Using SCHED_OTHER%s\n",
                         tid, param.sched_priority, std::strerror(error),
                         error == EPERM ? " (requires RT scheduling permission)" : "");
            param = {};
            const int fallback_error = set_schedule(self, SCHED_OTHER, &param);
            if (fallback_error)
            {
                std::fprintf(stderr, "[VISION THREAD] tid=%ld SCHED_OTHER fallback failed: %s\n",
                             tid, std::strerror(fallback_error));
            }
        }
        else if (error)
        {
            std::fprintf(stderr, "[VISION THREAD] tid=%ld %s failed: %s\n",
                         tid, policyName(policy), std::strerror(error));
        }
    }
    logThreadState(self, tid, rt_tune);
}

} // namespace vision
