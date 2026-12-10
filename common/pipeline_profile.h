#pragma once

#include "common/latency_stats.h"

#include <atomic>
#include <chrono>
#include <optional>

#ifndef VISION_ENABLE_PROFILING
#define VISION_ENABLE_PROFILING 1
#endif

namespace vision::perf
{

inline constexpr bool enabled = VISION_ENABLE_PROFILING != 0;
using Clock = std::chrono::steady_clock;
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

enum class Metric
{
    HwInterval, DqDelay, Callback, CopyAndDraw, EncodeI, EncodeP, EncodeOther,
    PackAndSend, Rga, AiQueue, Rknn, RtpEnqueue, RtpAsyncSend, RtpQueueWait,
    EncodeEnqueue, EncodeQueueWait, AiSubmit, SeiPack, Size
};

enum class Count
{
    DqFrames, SeqDrops, SeqGaps, SeqDiscontinuities, V4l2Errors, BadInterval, BadDqDelay,
    DmaFrames, CopyFrames, OsdErrors, IFrames, PFrames, IBytes, PBytes, RtpFrames, RtpPackets,
    RtpErrors, RtpWouldBlock, RgaErrors, AiSubmitted, AiReplaced,
    RtpGopDrops, RtpEagain, RtpQueueDepth, EncodeDrops, V4l2InFlight,
    RgaDmaDirect, RgaVirtFallback, AiInferred, AiBudgetSkipped, SeiNalus, SeiBytes, Size
};

struct RtpSendSample
{
    std::uint32_t send_us = 0;
    std::uint32_t queue_us = 0;
};

class Session final
{
public:
    Session() noexcept;
    ~Session();

    void beginCapture() noexcept;
    void tick() noexcept;
    void add(Count counter, std::uint64_t value = 1) noexcept;
    void sample(Metric metric, std::uint32_t us) noexcept;
    void recordAi(std::uint32_t queue_us, std::uint32_t rga_us,
                  std::optional<std::uint32_t> inference_us) noexcept;
    void recordRtp(RtpSendSample sample) noexcept;
    void addAsync(Count counter, std::uint64_t value = 1) noexcept;
    void sampleEncode(Metric metric, std::uint32_t us) noexcept;
    void observeInFlight(std::uint64_t count) noexcept;
    void observeQueueDepth(std::uint64_t depth) noexcept;

private:
    void report(Clock::time_point now, bool final) noexcept;

    static constexpr std::size_t ai_capacity = 1024;
    struct AiSample
    {
        std::uint32_t queue_us;
        std::uint32_t rga_us;
        std::optional<std::uint32_t> inference_us;
    };

    std::array<LatencyWindow<>, static_cast<std::size_t>(Metric::Size)> metrics_{};
    std::array<std::uint64_t, static_cast<std::size_t>(Count::Size)> counters_{};
    std::array<AiSample, ai_capacity> ai_samples_{};
    std::atomic<std::uint32_t> ai_written_{0};
    std::atomic<std::uint32_t> ai_read_{0};
    std::atomic<std::uint32_t> ai_samples_lost_{0};
    std::array<RtpSendSample, 1024> rtp_samples_{};
    std::atomic<std::uint32_t> rtp_written_{0};
    std::atomic<std::uint32_t> rtp_read_{0};
    std::atomic<std::uint32_t> rtp_samples_lost_{0};
    struct EncodeSample { Metric metric; std::uint32_t us; };
    // A frame publishes up to four timing samples. A full 10s window at
    // 60 FPS needs up to 2400 entries.
    std::array<EncodeSample, 4096> encode_samples_{};
    std::atomic<std::uint32_t> encode_written_{0};
    std::atomic<std::uint32_t> encode_read_{0};
    std::atomic<std::uint32_t> encode_samples_lost_{0};
    std::atomic<std::uint64_t> rtp_queue_depth_{0};
    std::array<std::atomic<std::uint64_t>, static_cast<std::size_t>(Count::Size)> async_counters_{};
    Clock::time_point previous_{};
    std::uint64_t total_frames_ = 0;
    std::uint64_t total_drops_ = 0;
    std::uint64_t total_discontinuities_ = 0;
    std::uint64_t total_errors_ = 0;
    std::uint64_t total_replaced_ = 0;
    std::uint64_t total_sei_nalus_ = 0;
    std::uint64_t total_sei_bytes_ = 0;
    bool dq_warned_ = false;
};

class CaptureContext final
{
public:
    explicit CaptureContext(Session* session) noexcept;
    ~CaptureContext();
    CaptureContext(const CaptureContext&) = delete;
    CaptureContext& operator=(const CaptureContext&) = delete;

private:
    Session* previous_;
};

class EncodeContext final
{
public:
    explicit EncodeContext(Session* session) noexcept;
    ~EncodeContext();
    EncodeContext(const EncodeContext&) = delete;
    EncodeContext& operator=(const EncodeContext&) = delete;
};

void add(Count counter, std::uint64_t value = 1) noexcept;
Session* currentSession() noexcept;
void sample(Metric metric, std::uint32_t us) noexcept;
std::uint32_t toUs(std::uint64_t us) noexcept;
std::uint32_t toUs(Clock::duration duration) noexcept;
std::int64_t monotonicUs() noexcept;

inline Clock::time_point mark() noexcept
{
    if constexpr (enabled) { return Clock::now(); }
    return {};
}

inline void elapsed(Metric metric, Clock::time_point begin) noexcept
{
    if constexpr (enabled) { sample(metric, toUs(Clock::now() - begin)); }
}

class CameraContinuity final
{
public:
    void record(std::uint32_t sequence, std::int64_t timestamp_us,
                std::uint32_t timestamp_flags) noexcept;

private:
    bool seen_ = false;
    std::uint32_t previous_sequence_ = 0;
    std::int64_t previous_timestamp_ = 0;
    std::uint32_t previous_flags_ = 0;
};

enum class Picture { Idr, Predicted, Other };
Picture annexBPicture(const std::uint8_t* bytes, std::size_t size) noexcept;

}
