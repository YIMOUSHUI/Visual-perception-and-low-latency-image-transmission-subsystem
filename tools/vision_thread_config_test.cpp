#include "common/thread_config.h"

#include <cerrno>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>

namespace
{

void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

unsigned schedule_calls = 0;

int simulateFifoDenied(pthread_t thread, int policy, const sched_param* param)
{
    if (schedule_calls++ == 0)
    {
        check(policy == SCHED_FIFO && param->sched_priority == 70, "requested capture FIFO priority");
        return EPERM;
    }
    check(schedule_calls == 2 && policy == SCHED_OTHER && param->sched_priority == 0,
          "explicit SCHED_OTHER fallback");
    return ::pthread_setschedparam(thread, policy, param);
}

void testWorker()
{
    const auto self = ::pthread_self();
    cpu_set_t before_cpus;
    check(::pthread_getaffinity_np(self, sizeof(before_cpus), &before_cpus) == 0, "initial affinity");
    sched_param before_param{};
    int before_policy = -1;
    check(::pthread_getschedparam(self, &before_policy, &before_param) == 0, "initial scheduler");

    auto config = vision::threadConfig(vision::VisionThreadRole::Capture);
    vision::configureCurrentThread(config, false, simulateFifoDenied);
    check(schedule_calls == 0, "baseline skips scheduling");
    cpu_set_t cpus;
    check(::pthread_getaffinity_np(self, sizeof(cpus), &cpus) == 0 && CPU_EQUAL(&before_cpus, &cpus),
          "baseline preserves affinity");
    sched_param param{};
    int policy = -1;
    check(::pthread_getschedparam(self, &policy, &param) == 0 &&
          policy == before_policy && param.sched_priority == before_param.sched_priority,
          "baseline preserves scheduler and priority");
    char name[16]{};
    check(::pthread_getname_np(self, name, sizeof(name)) == 0 && config.name == name,
          "baseline sets the capture name");

    vision::configureCurrentThread({"12345678901234567890"});
    check(::pthread_getname_np(self, name, sizeof(name)) == 0 &&
          std::string_view(name) == "123456789012345", "name is truncated to 15 bytes");
    vision::configureCurrentThread({""});
    vision::configureCurrentThread({std::string_view("bad\0name", 8)});
    check(::pthread_getname_np(self, name, sizeof(name)) == 0 &&
          std::string_view(name) == "123456789012345", "empty and embedded-NUL names are rejected");

    config.cpu_mask = 0;
    int pinned_cpu = -1;
    for (int cpu = 0; cpu < std::numeric_limits<unsigned>::digits; ++cpu)
    {
        if (CPU_ISSET(cpu, &before_cpus))
        {
            config.cpu_mask = 1U << cpu;
            pinned_cpu = cpu;
            break;
        }
    }
    vision::configureCurrentThread(config, true, simulateFifoDenied);
    check(schedule_calls == 2, "EPERM falls back without retrying FIFO");
    check(::pthread_getschedparam(self, &policy, &param) == 0 &&
          policy == SCHED_OTHER && param.sched_priority == 0, "effective SCHED_OTHER after EPERM");
    if (pinned_cpu >= 0)
    {
        check(::pthread_getaffinity_np(self, sizeof(cpus), &cpus) == 0 &&
              CPU_COUNT(&cpus) == 1 && CPU_ISSET(pinned_cpu, &cpus),
              "fallback retains the requested CPU binding");
    }
}

} // namespace

int main()
{
    check(::unsetenv("VISION_RT_TUNE") == 0, "clear VISION_RT_TUNE");
    check(!vision::configuredRtTune() && vision::configuredRtTune(true), "unset uses option");
    check(::setenv("VISION_RT_TUNE", "1", 1) == 0 && vision::configuredRtTune(), "numeric enable override");
    check(::setenv("VISION_RT_TUNE", "TrUe", 1) == 0 && vision::configuredRtTune(), "enable override");
    check(::setenv("VISION_RT_TUNE", "0", 1) == 0 && !vision::configuredRtTune(true), "disable override");
    check(::setenv("VISION_RT_TUNE", "false", 1) == 0 && !vision::configuredRtTune(true), "text disable override");
    check(::setenv("VISION_RT_TUNE", "invalid", 1) == 0 && !vision::configuredRtTune(), "invalid uses option");

    std::thread worker(testWorker);
    worker.join();
    std::cout << "Vision thread configuration test passed\n";
}
