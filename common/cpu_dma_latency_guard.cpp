#include "common/cpu_dma_latency_guard.h"

#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <utility>

namespace vision
{

CpuDmaLatencyGuard::~CpuDmaLatencyGuard()
{
    release();
}

CpuDmaLatencyGuard::CpuDmaLatencyGuard(CpuDmaLatencyGuard&& other) noexcept
    : fd_(std::exchange(other.fd_, -1))
{
}

CpuDmaLatencyGuard& CpuDmaLatencyGuard::operator=(CpuDmaLatencyGuard&& other) noexcept
{
    if (this != &other)
    {
        release();
        fd_ = std::exchange(other.fd_, -1);
    }
    return *this;
}

bool CpuDmaLatencyGuard::acquire(std::int32_t max_latency_us, const char* device_path) noexcept
{
    const auto warn = [&](const char* operation, int error)
    {
        std::fprintf(stderr,
                     "[VISION PM] state=%s operation=%s device=%s latency_us=%" PRId32
                     " errno=%d (%s)\n",
                     active() ? "previous-request-retained" : "degraded", operation,
                     device_path ? device_path : "(null)", max_latency_us, error,
                     std::strerror(error));
    };

    if (!device_path)
    {
        warn("open", EINVAL);
        return false;
    }

    int request;
    do
    {
        request = ::open(device_path, O_WRONLY | O_CLOEXEC);
    } while (request < 0 && errno == EINTR);
    if (request < 0)
    {
        warn("open", errno);
        return false;
    }

    const auto value = static_cast<std::uint32_t>(max_latency_us);
    const std::uint8_t bytes[]{
        static_cast<std::uint8_t>(value),
        static_cast<std::uint8_t>(value >> 8),
        static_cast<std::uint8_t>(value >> 16),
        static_cast<std::uint8_t>(value >> 24)
    };
    ssize_t written;
    do
    {
        written = ::write(request, bytes, sizeof(bytes));
    } while (written < 0 && errno == EINTR);
    if (written != static_cast<ssize_t>(sizeof(bytes)))
    {
        const int error = written < 0 ? errno : EIO;
        ::close(request);
        warn("write", error);
        return false;
    }

    release();
    fd_ = request;
    std::fprintf(stderr, "[VISION PM] state=active device=%s latency_us=%" PRId32 " fd=%d\n",
                 device_path, max_latency_us, fd_);
    return true;
}

void CpuDmaLatencyGuard::release() noexcept
{
    if (active())
    {
        const int request = std::exchange(fd_, -1);
        ::close(request);
        std::fprintf(stderr, "[VISION PM] state=released fd=%d\n", request);
    }
}

} // namespace vision
