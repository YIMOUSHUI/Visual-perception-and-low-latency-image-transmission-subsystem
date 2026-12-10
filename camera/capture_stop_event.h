#pragma once

#include <cerrno>
#include <cstdint>
#include <poll.h>
#include <sys/eventfd.h>
#include <unistd.h>

namespace vision
{

class CaptureStopEvent
{
public:
    CaptureStopEvent() = default;
    ~CaptureStopEvent() { if (fd_ >= 0) { ::close(fd_); } }
    CaptureStopEvent(const CaptureStopEvent&) = delete;
    CaptureStopEvent& operator=(const CaptureStopEvent&) = delete;

    bool prepare() noexcept
    {
        if (fd_ == -1) { fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC); }
        if (fd_ == -1) { return false; }
        std::uint64_t value;
        while (::read(fd_, &value, sizeof(value)) < 0 && errno == EINTR) {}
        return true;
    }

    int fd() const noexcept { return fd_; }

    void signal() const noexcept
    {
        if (fd_ < 0) { return; }
        const std::uint64_t value = 1;
        while (::write(fd_, &value, sizeof(value)) < 0 && errno == EINTR) {}
    }

private:
    int fd_ = -1;
};

enum class CapturePoll { Ready, Stopped, Timeout, Error, Retry };

inline CapturePoll waitForCapture(int camera_fd, int stop_fd, int timeout_ms = 2000) noexcept
{
    pollfd fds[]{{camera_fd, POLLIN, 0}, {stop_fd, POLLIN, 0}};
    const auto ready = ::poll(fds, 2, timeout_ms);
    if (ready == 0) { return CapturePoll::Timeout; }
    if (ready < 0) { return errno == EINTR ? CapturePoll::Retry : CapturePoll::Error; }
    if (fds[1].revents & POLLIN) { return CapturePoll::Stopped; }
    if ((fds[0].revents | fds[1].revents) & (POLLERR | POLLHUP | POLLNVAL))
    {
        return CapturePoll::Error;
    }
    return fds[0].revents & POLLIN ? CapturePoll::Ready : CapturePoll::Retry;
}

} // namespace vision
