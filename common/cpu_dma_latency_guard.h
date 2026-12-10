#pragma once

#include <cstdint>

namespace vision
{

class CpuDmaLatencyGuard final
{
public:
    CpuDmaLatencyGuard() noexcept = default;
    ~CpuDmaLatencyGuard();

    CpuDmaLatencyGuard(const CpuDmaLatencyGuard&) = delete;
    CpuDmaLatencyGuard& operator=(const CpuDmaLatencyGuard&) = delete;
    CpuDmaLatencyGuard(CpuDmaLatencyGuard&& other) noexcept;
    CpuDmaLatencyGuard& operator=(CpuDmaLatencyGuard&& other) noexcept;

    bool acquire(std::int32_t max_latency_us = 0,
                 const char* device_path = "/dev/cpu_dma_latency") noexcept;
    void release() noexcept;
    bool active() const noexcept { return fd_ >= 0; }
    int fd() const noexcept { return fd_; }

private:
    int fd_ = -1;
};

} // namespace vision
