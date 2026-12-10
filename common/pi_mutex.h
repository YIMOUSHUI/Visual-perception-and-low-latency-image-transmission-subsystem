#pragma once

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <exception>
#include <limits>
#include <mutex>
#include <pthread.h>
#include <system_error>
#include <time.h>

namespace vision
{
namespace pi_detail
{

inline void check(int error, const char* operation)
{
    if (error != 0) { throw std::system_error(error, std::generic_category(), operation); }
}

inline void warnUnsupported(int error) noexcept
{
    static std::atomic_flag reported = ATOMIC_FLAG_INIT;
    if (!reported.test_and_set(std::memory_order_relaxed))
    {
        std::fprintf(stderr, "[VISION PI] PTHREAD_PRIO_INHERIT unavailable (error=%d). Using a normal mutex\n",
                     error);
    }
}

} // namespace pi_detail

class PiMutex final
{
public:
    PiMutex()
    {
        pthread_mutexattr_t attr;
        pi_detail::check(::pthread_mutexattr_init(&attr), "pthread_mutexattr_init");
        const int protocol = ::pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
        const int error = protocol == 0 ? ::pthread_mutex_init(&mutex_, &attr) : protocol;
        ::pthread_mutexattr_destroy(&attr);

        if (error == ENOTSUP || error == ENOSYS)
        {
            pi_detail::warnUnsupported(error);
            pi_detail::check(::pthread_mutex_init(&mutex_, nullptr), "pthread_mutex_init");
            return;
        }
        pi_detail::check(error, "initialize PTHREAD_PRIO_INHERIT mutex");
        priority_inherit_ = true;
    }

    ~PiMutex() { ::pthread_mutex_destroy(&mutex_); }

    PiMutex(const PiMutex&) = delete;
    PiMutex& operator=(const PiMutex&) = delete;
    PiMutex(PiMutex&&) = delete;
    PiMutex& operator=(PiMutex&&) = delete;

    void lock() { pi_detail::check(::pthread_mutex_lock(&mutex_), "pthread_mutex_lock"); }

    bool try_lock()
    {
        const int error = ::pthread_mutex_trylock(&mutex_);
        if (error == EBUSY) { return false; }
        pi_detail::check(error, "pthread_mutex_trylock");
        return true;
    }

    void unlock() noexcept
    {
        if (::pthread_mutex_unlock(&mutex_) != 0) { std::terminate(); }
    }

    pthread_mutex_t* native_handle() noexcept { return &mutex_; }
    bool priorityInheritEnabled() const noexcept { return priority_inherit_; }

private:
    pthread_mutex_t mutex_;
    bool priority_inherit_ = false;
};

class PiCondVar final
{
public:
    PiCondVar()
    {
        pthread_condattr_t attr;
        pi_detail::check(::pthread_condattr_init(&attr), "pthread_condattr_init");
        const int clock_error = ::pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
        const int error = clock_error == 0 ? ::pthread_cond_init(&cond_, &attr) : clock_error;
        ::pthread_condattr_destroy(&attr);
        pi_detail::check(error, "initialize CLOCK_MONOTONIC condition variable");
    }

    ~PiCondVar() { ::pthread_cond_destroy(&cond_); }

    PiCondVar(const PiCondVar&) = delete;
    PiCondVar& operator=(const PiCondVar&) = delete;
    PiCondVar(PiCondVar&&) = delete;
    PiCondVar& operator=(PiCondVar&&) = delete;

    void notify_one() noexcept { ::pthread_cond_signal(&cond_); }
    void notify_all() noexcept { ::pthread_cond_broadcast(&cond_); }

    template <typename Predicate>
    void wait(std::unique_lock<PiMutex>& lock, Predicate predicate)
    {
        auto* mutex = lockedMutex(lock);
        while (!predicate())
        {
            pi_detail::check(::pthread_cond_wait(&cond_, mutex), "pthread_cond_wait");
        }
    }

    template <typename Rep, typename Period, typename Predicate>
    bool wait_for(std::unique_lock<PiMutex>& lock,
                  const std::chrono::duration<Rep, Period>& timeout, Predicate predicate)
    {
        auto* mutex = lockedMutex(lock);
        if (predicate()) { return true; }

        using Clock = std::chrono::steady_clock;
        using Relative = std::chrono::duration<long double>;
        const Relative requested = timeout;
        if (!(requested > Relative::zero())) { return false; }
        const auto now = Clock::now();
        const auto horizon = Clock::time_point::max() - now;
        const auto delay = requested >= Relative(horizon)
            ? horizon : std::chrono::ceil<Clock::duration>(requested);
        const timespec deadline = monotonicDeadline(now + delay);

        // Reuse one absolute deadline across notifications with a false predicate.
        do
        {
            const int error = ::pthread_cond_timedwait(&cond_, mutex, &deadline);
            if (error == ETIMEDOUT) { return predicate(); }
            pi_detail::check(error, "pthread_cond_timedwait");
        } while (!predicate());
        return true;
    }

private:
    static pthread_mutex_t* lockedMutex(std::unique_lock<PiMutex>& lock)
    {
        if (!lock.owns_lock()) { pi_detail::check(EPERM, "condition wait requires a locked PiMutex"); }
        return lock.mutex()->native_handle();
    }

    static timespec monotonicDeadline(std::chrono::steady_clock::time_point deadline)
    {
        using Clock = std::chrono::steady_clock;
        const auto now = Clock::now();
        const auto remaining = deadline > now ? deadline - now : Clock::duration::zero();
        const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(remaining);
        const auto nanos = std::chrono::ceil<std::chrono::nanoseconds>(remaining - seconds);
        timespec ts{};
        if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        {
            pi_detail::check(errno, "clock_gettime(CLOCK_MONOTONIC)");
        }
        constexpr long nanos_per_second = 1000000000;
        const auto combined = ts.tv_nsec + nanos.count();
        const auto carry = combined / nanos_per_second;
        const auto max_seconds = std::numeric_limits<time_t>::max();
        if (seconds.count() > max_seconds - ts.tv_sec - carry)
        {
            return {max_seconds, nanos_per_second - 1};
        }
        ts.tv_sec += static_cast<time_t>(seconds.count() + carry);
        ts.tv_nsec = static_cast<long>(combined % nanos_per_second);
        return ts;
    }

    pthread_cond_t cond_;
};

} // namespace vision
