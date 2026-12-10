#include "common/pi_mutex.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <type_traits>
#include <unistd.h>

namespace
{

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using vision::PiCondVar;
using vision::PiMutex;

void require(bool ok, const char* message)
{
    if (!ok)
    {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(EXIT_FAILURE);
    }
}

double milliseconds(Clock::duration duration)
{
    return std::chrono::duration<double, std::milli>(duration).count();
}

void testLocking()
{
    static_assert(!std::is_copy_constructible_v<PiMutex>);
    static_assert(!std::is_move_constructible_v<PiMutex>);
    PiMutex mutex;
    require(mutex.priorityInheritEnabled(), "PTHREAD_PRIO_INHERIT was not enabled");
    require(mutex.native_handle() != nullptr, "native mutex handle");
    std::puts("PASS PiMutex protocol PTHREAD_PRIO_INHERIT");

    bool contended = false;
    {
        std::lock_guard<PiMutex> holder(mutex);
        std::thread peer([&]
        {
            std::unique_lock<PiMutex> attempt(mutex, std::try_to_lock);
            contended = !attempt.owns_lock();
        });
        peer.join();
    }
    require(contended, "try_lock on another thread's held mutex must fail");
    require(mutex.try_lock(), "try_lock on an unlocked mutex must succeed");
    mutex.unlock();
    std::puts("PASS lock_guard, unique_lock and contended/uncontended try_lock");
}

void testConditionVariable()
{
    PiMutex mutex;
    PiCondVar ready;
    bool published = false;
    std::unique_lock<PiMutex> lock(mutex);
    std::thread publisher([&]
    {
        {
            std::lock_guard<PiMutex> guard(mutex);
            published = true;
        }
        ready.notify_one();
    });
    ready.wait(lock, [&] { return published; });
    require(lock.owns_lock() && published, "predicate wait must return holding the mutex");
    lock.unlock();
    publisher.join();
    std::puts("PASS PiCondVar predicate wait and notify_one");

    lock.lock();
    published = false;
    constexpr auto timeout = 30ms;
    // Notifications without a predicate change must not restart the timeout.
    std::thread notifications([&]
    {
        for (int i = 0; i < 20; ++i)
        {
            std::this_thread::sleep_for(5ms);
            ready.notify_one();
        }
    });
    const auto timeout_start = Clock::now();
    const bool early = ready.wait_for(lock, timeout, [&] { return published; });
    const auto elapsed = Clock::now() - timeout_start;
    require(lock.owns_lock(), "timed out wait must return holding the mutex");
    lock.unlock();
    notifications.join();
    require(!early && elapsed >= timeout && elapsed < 100ms, "monotonic timeout under notifications");
    std::printf("PASS PiCondVar CLOCK_MONOTONIC timeout %lld ms, observed %.3f ms\n",
                static_cast<long long>(timeout.count()), milliseconds(elapsed));

    lock.lock();
    std::thread notifier([&]
    {
        std::this_thread::sleep_for(15ms);
        {
            std::lock_guard<PiMutex> guard(mutex);
            published = true;
        }
        ready.notify_all();
    });
    const auto wake_start = Clock::now();
    const bool woke = ready.wait_for(lock, 400ms, [&] { return published; });
    const auto wake_elapsed = Clock::now() - wake_start;
    require(lock.owns_lock(), "notified wait must return holding the mutex");
    lock.unlock();
    notifier.join();
    require(woke && wake_elapsed < 400ms, "notify_all must wake timed wait before the deadline");
    std::printf("PASS PiCondVar early notify_all, observed %.3f ms\n", milliseconds(wake_elapsed));
}

class PinnedThread final
{
public:
    PinnedThread() = default;
    ~PinnedThread() { join(); }
    PinnedThread(const PinnedThread&) = delete;
    PinnedThread& operator=(const PinnedThread&) = delete;

    int start(int cpu, int policy, int priority, void* (*entry)(void*), void* context)
    {
        pthread_attr_t attr;
        int error = ::pthread_attr_init(&attr);
        if (error) { return error; }

        cpu_set_t cpus;
        CPU_ZERO(&cpus);
        CPU_SET(cpu, &cpus);
        const sched_param parameters{priority};
        error = ::pthread_attr_setaffinity_np(&attr, sizeof(cpus), &cpus);
        if (!error) { error = ::pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED); }
        if (!error) { error = ::pthread_attr_setschedpolicy(&attr, policy); }
        if (!error) { error = ::pthread_attr_setschedparam(&attr, &parameters); }
        if (!error) { error = ::pthread_create(&thread_, &attr, entry, context); }
        ::pthread_attr_destroy(&attr);
        started_ = error == 0;
        return error;
    }

    void join()
    {
        if (started_)
        {
            require(::pthread_join(thread_, nullptr) == 0, "pthread_join");
            started_ = false;
        }
    }

private:
    pthread_t thread_{};
    bool started_ = false;
};

struct Inversion
{
    PiMutex mutex;
    std::atomic<bool> low_locked{false};
    std::atomic<bool> medium_spinning{false};
    std::atomic<bool> medium_finished{false};
    std::atomic<bool> high_waiting{false};
    std::atomic<bool> stop{false};
    bool low_released_during_spin = false;
    bool high_acquired_during_spin = false;
    Clock::duration high_wait{};
    int low_cpu = -1;
    int medium_cpu = -1;
    int high_cpu = -1;

    static void* low(void* context)
    {
        auto& test = *static_cast<Inversion*>(context);
        test.low_cpu = ::sched_getcpu();
        std::lock_guard<PiMutex> hold(test.mutex);
        test.low_locked.store(true, std::memory_order_release);

        // H sets the flag immediately before it blocks on the held mutex.
        // At that point M would starve this CFS owner without inheritance.
        while (!test.high_waiting.load(std::memory_order_acquire) &&
               !test.stop.load(std::memory_order_acquire))
        {
            ::sched_yield();
        }
        test.low_released_during_spin = test.high_waiting.load(std::memory_order_acquire) &&
            !test.medium_finished.load(std::memory_order_acquire);
        return nullptr;
    }

    static void* medium(void* context)
    {
        auto& test = *static_cast<Inversion*>(context);
        test.medium_cpu = ::sched_getcpu();
        // Independent deadline frees the CPU even if PI fails.
        const auto deadline = Clock::now() + 250ms;
        test.medium_spinning.store(true, std::memory_order_release);
        while (!test.stop.load(std::memory_order_acquire) && Clock::now() < deadline) {}
        test.medium_finished.store(true, std::memory_order_release);
        return nullptr;
    }

    static void* high(void* context)
    {
        auto& test = *static_cast<Inversion*>(context);
        test.high_cpu = ::sched_getcpu();
        test.high_waiting.store(true, std::memory_order_release);
        const auto begin = Clock::now();
        std::lock_guard<PiMutex> hold(test.mutex);
        test.high_wait = Clock::now() - begin;
        test.high_acquired_during_spin = !test.medium_finished.load(std::memory_order_acquire);
        return nullptr;
    }
};

bool awaitStartup(const std::atomic<bool>& ready)
{
    const auto deadline = Clock::now() + 1s;
    while (!ready.load(std::memory_order_acquire))
    {
        if (Clock::now() >= deadline) { return false; }
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

void testRealInversion()
{
    cpu_set_t allowed;
    require(::sched_getaffinity(0, sizeof(allowed), &allowed) == 0, "read CPU affinity");
    require(CPU_COUNT(&allowed) >= 2, "PI test needs one test CPU and one controller CPU");
    int cpu = 3;
    if (!CPU_ISSET(cpu, &allowed))
    {
        cpu = 0;
        while (!CPU_ISSET(cpu, &allowed)) { ++cpu; }
    }
    CPU_CLR(cpu, &allowed);
    require(::sched_setaffinity(0, sizeof(allowed), &allowed) == 0, "keep controller off the test CPU");

    Inversion test;
    PinnedThread low, medium, high;
    int error = low.start(cpu, SCHED_OTHER, 0, Inversion::low, &test);
    bool ready = !error && awaitStartup(test.low_locked);
    if (ready)
    {
        error = medium.start(cpu, SCHED_FIFO, 50, Inversion::medium, &test);
        ready = !error && awaitStartup(test.medium_spinning);
    }
    if (ready) { error = high.start(cpu, SCHED_FIFO, 70, Inversion::high, &test); }
    if (ready && !error) { high.join(); }

    test.stop.store(true, std::memory_order_release);
    low.join();
    medium.join();
    if (error) { std::fprintf(stderr, "pthread setup/create error=%d\n", error); }
    require(ready && !error, "start all three pinned threads");
    require(test.low_cpu == cpu && test.medium_cpu == cpu && test.high_cpu == cpu,
            "all three threads run on the selected test CPU");

    std::printf("PI inversion CPU%d: L=SCHED_OTHER, M=FIFO/50, H=FIFO/70\n", cpu);
    std::printf("PI inversion: L released while M spinning=%s, H acquired while M spinning=%s\n",
                test.low_released_during_spin ? "yes" : "no",
                test.high_acquired_during_spin ? "yes" : "no");
    std::printf("PI inversion: H mutex wait %.3f ms (limit 50 ms, M spin cap 250 ms)\n",
                milliseconds(test.high_wait));
    require(test.low_released_during_spin && test.high_acquired_during_spin && test.high_wait < 50ms,
            "priority inheritance must allow L to release before M finishes");
    std::puts("PASS real single-CPU priority inheritance");
}

} // namespace

int main()
{
    testLocking();
    testConditionVariable();
    if (::geteuid() == 0)
    {
        testRealInversion();
    }
    else
    {
        std::puts("SKIP real single-CPU FIFO test (requires root)");
    }
    std::puts("Vision PI mutex test passed");
}
