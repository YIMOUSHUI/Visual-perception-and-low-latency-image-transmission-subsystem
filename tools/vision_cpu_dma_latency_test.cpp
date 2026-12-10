#include "common/cpu_dma_latency_guard.h"

#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <string>
#include <type_traits>
#include <unistd.h>
#include <utility>

namespace
{

struct TemporaryFile
{
    char path[32] = "/tmp/vision-cpu-latency.XXXXXX";

    ~TemporaryFile() { ::unlink(path); }
};

bool check(bool condition, const char* message)
{
    if (!condition) { std::fprintf(stderr, "FAIL: %s\n", message); }
    return condition;
}

bool isClosed(int fd)
{
    return ::fcntl(fd, F_GETFD) == -1 && errno == EBADF;
}

bool contentsAre(const char* path, const std::array<unsigned char, 4>& expected)
{
    std::ifstream input(path, std::ios::binary);
    std::array<unsigned char, 4> bytes{};
    input.read(reinterpret_cast<char*>(bytes.data()), bytes.size());
    return input && bytes == expected && input.peek() == std::char_traits<char>::eof();
}

} // namespace

int main()
{
    using vision::CpuDmaLatencyGuard;
    static_assert(!std::is_copy_constructible_v<CpuDmaLatencyGuard>);
    static_assert(!std::is_copy_assignable_v<CpuDmaLatencyGuard>);
    static_assert(std::is_nothrow_move_constructible_v<CpuDmaLatencyGuard>);
    static_assert(std::is_nothrow_move_assignable_v<CpuDmaLatencyGuard>);

    TemporaryFile file;
    const int seed = ::mkstemp(file.path);
    if (!check(seed >= 0, "create temporary file")) { return 1; }
    ::close(seed);
    const auto missing = std::string(file.path) + "/unavailable";

    int owned = -1;
    {
        CpuDmaLatencyGuard guard;
        if (!check(!guard.active() && guard.fd() == -1, "initially inactive") ||
            !check(!guard.acquire(0, missing.c_str()) && !guard.active() && guard.fd() == -1,
                   "open failure degrades without holding a descriptor") ||
            !check(!guard.acquire(0, "/dev/full") && !guard.active(),
                   "write failure closes the descriptor") ||
            !check(guard.acquire(0, file.path) && guard.active(), "hold the PM QoS request"))
        {
            return 1;
        }
        owned = guard.fd();
        const int flags = ::fcntl(owned, F_GETFD);
        if (!check(flags >= 0 && (flags & FD_CLOEXEC), "live close-on-exec descriptor") ||
            !check(contentsAre(file.path, {0, 0, 0, 0}), "exact four-byte zero request") ||
            !check(!guard.acquire(0, missing.c_str()) && guard.fd() == owned,
                   "failed replacement retains the existing request"))
        {
            return 1;
        }

        CpuDmaLatencyGuard moved(std::move(guard));
        CpuDmaLatencyGuard destination;
        if (!check(!guard.active() && moved.fd() == owned, "move construction transfers ownership") ||
            !check(destination.acquire(0x01020304, file.path), "nonzero request") ||
            !check(contentsAre(file.path, {4, 3, 2, 1}), "little-endian request encoding"))
        {
            return 1;
        }
        const int old_destination = destination.fd();
        destination = std::move(moved);
        if (!check(!moved.active() && destination.fd() == owned && isClosed(old_destination),
                   "move assignment releases old destination and transfers ownership"))
        {
            return 1;
        }
    }
    if (!check(isClosed(owned), "destructor closes owned descriptor")) { return 1; }

    CpuDmaLatencyGuard guard;
    if (!check(guard.acquire(0, file.path), "acquire for explicit release")) { return 1; }
    owned = guard.fd();
    guard.release();
    guard.release();
    if (!check(!guard.active() && guard.fd() == -1 && isClosed(owned), "release closes once"))
    {
        return 1;
    }

    std::puts("Vision CPU DMA latency guard test passed");
}
