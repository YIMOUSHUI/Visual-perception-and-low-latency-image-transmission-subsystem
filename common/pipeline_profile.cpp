#include "common/pipeline_profile.h"

#include <cinttypes>
#include <cstdio>
#include <ctime>
#include <limits>

namespace vision::perf
{
namespace
{

thread_local Session* capture_session = nullptr;
thread_local Session* encode_session = nullptr;
constexpr auto window_period = std::chrono::seconds(10);

constexpr std::array metric_names{
    "v4l2_hw_interval", "v4l2_dqbuf_delay", "capture_callback_total", "osd_copy_and_draw",
    "mpp_encode_i_frame", "mpp_encode_p_frame", "mpp_encode_other", "rtp_pack_and_send",
    "rga_preprocess", "ai_queue_wait", "rknn_infer",
    "rtp_enqueue", "rtp_async_send", "rtp_send_queue_wait",
    "encode_enqueue", "encode_queue_wait", "ai_submit", "sei_pack"
};

constexpr std::array counter_names{
    "v4l2_dq_frames", "v4l2_seq_drop_frames", "v4l2_seq_gap_events", "v4l2_seq_discontinuities",
    "v4l2_error_frames", "v4l2_interval_invalid", "v4l2_dqbuf_unavailable",
    "dma_direct_frames", "copy_osd_frames", "osd_draw_errors", "i_frames", "p_frames",
    "i_frame_bytes", "p_frame_bytes",
    "rtp_frames_sent", "rtp_packets_sent", "rtp_send_errors", "rtp_send_wouldblock",
    "rga_errors", "ai_submitted", "ai_replaced",
    "rtp_gop_dropped_frames", "rtp_eagain_count", "rtp_send_queue_max_depth",
    "encode_dropped_frames", "v4l2_in_flight_max",
    "rga_dma_direct_frames", "rga_virt_fallback_frames", "ai_inferred", "ai_budget_skipped",
    "sei_nalus_emitted", "sei_bytes_total"
};

static_assert(metric_names.size() == static_cast<std::size_t>(Metric::Size));
static_assert(counter_names.size() == static_cast<std::size_t>(Count::Size));

}

Session::Session() noexcept : previous_(mark())
{
    for (auto& counter : async_counters_) { counter.store(0, std::memory_order_relaxed); }
}

Session::~Session()
{
    if constexpr (enabled) { report(Clock::now(), true); }
}

void Session::beginCapture() noexcept
{
    previous_ = mark();
}

void Session::tick() noexcept
{
    if constexpr (enabled)
    {
        const auto now = Clock::now();
        if (now - previous_ >= window_period)
        {
            report(now, false);
        }
    }
}

void Session::add(Count counter, std::uint64_t value) noexcept
{
    counters_[static_cast<std::size_t>(counter)] += value;
}

void Session::sample(Metric metric, std::uint32_t us) noexcept
{
    metrics_[static_cast<std::size_t>(metric)].record(us);
}

void Session::recordAi(std::uint32_t queue_us, std::uint32_t rga_us,
                       std::optional<std::uint32_t> inference_us) noexcept
{
    if constexpr (enabled)
    {
        if (inference_us) { addAsync(Count::AiInferred); }
        const auto written = ai_written_.load(std::memory_order_relaxed);
        if (written - ai_read_.load(std::memory_order_acquire) == ai_capacity)
        {
            ai_samples_lost_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        ai_samples_[written % ai_capacity] = {queue_us, rga_us, inference_us};
        ai_written_.store(written + 1, std::memory_order_release);
    }
}

void Session::recordRtp(RtpSendSample sample) noexcept
{
    if constexpr (enabled)
    {
        const auto written = rtp_written_.load(std::memory_order_relaxed);
        if (written - rtp_read_.load(std::memory_order_acquire) == rtp_samples_.size())
        {
            rtp_samples_lost_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        rtp_samples_[written % rtp_samples_.size()] = sample;
        rtp_written_.store(written + 1, std::memory_order_release);
    }
}

void Session::addAsync(Count counter, std::uint64_t value) noexcept
{
    if constexpr (enabled)
    {
        async_counters_[static_cast<std::size_t>(counter)].fetch_add(value, std::memory_order_relaxed);
    }
}

void Session::observeQueueDepth(std::uint64_t depth) noexcept
{
    auto peak = rtp_queue_depth_.load(std::memory_order_relaxed);
    while (peak < depth && !rtp_queue_depth_.compare_exchange_weak(
        peak, depth, std::memory_order_relaxed)) {}
}

void Session::observeInFlight(std::uint64_t count) noexcept
{
    auto& peak = counters_[static_cast<std::size_t>(Count::V4l2InFlight)];
    peak = std::max(peak, count);
}

void Session::sampleEncode(Metric metric, std::uint32_t us) noexcept
{
    const auto written = encode_written_.load(std::memory_order_relaxed);
    if (written - encode_read_.load(std::memory_order_acquire) == encode_samples_.size())
    {
        encode_samples_lost_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    encode_samples_[written % encode_samples_.size()] = {metric, us};
    encode_written_.store(written + 1, std::memory_order_release);
}

void Session::report(Clock::time_point now, bool final) noexcept
{
    const auto written = ai_written_.load(std::memory_order_acquire);
    const auto read = ai_read_.load(std::memory_order_relaxed);
    for (auto index = read; index != written; ++index)
    {
        const auto& ai = ai_samples_[index % ai_capacity];
        sample(Metric::AiQueue, ai.queue_us);
        sample(Metric::Rga, ai.rga_us);
        if (ai.inference_us) { sample(Metric::Rknn, *ai.inference_us); }
    }
    ai_read_.store(written, std::memory_order_release);
    const auto ai_lost = ai_samples_lost_.exchange(0, std::memory_order_relaxed);
    const auto rtp_written = rtp_written_.load(std::memory_order_acquire);
    const auto rtp_read = rtp_read_.load(std::memory_order_relaxed);
    for (auto index = rtp_read; index != rtp_written; ++index)
    {
        const auto& rtp = rtp_samples_[index % rtp_samples_.size()];
        sample(Metric::RtpAsyncSend, rtp.send_us);
        sample(Metric::RtpQueueWait, rtp.queue_us);
    }
    rtp_read_.store(rtp_written, std::memory_order_release);
    const auto rtp_lost = rtp_samples_lost_.exchange(0, std::memory_order_relaxed);
    const auto encode_written = encode_written_.load(std::memory_order_acquire);
    const auto encode_read = encode_read_.load(std::memory_order_relaxed);
    for (auto index = encode_read; index != encode_written; ++index)
    {
        const auto& item = encode_samples_[index % encode_samples_.size()];
        sample(item.metric, item.us);
    }
    encode_read_.store(encode_written, std::memory_order_release);
    const auto encode_lost = encode_samples_lost_.exchange(0, std::memory_order_relaxed);
    auto& queue_peak = counters_[static_cast<std::size_t>(Count::RtpQueueDepth)];
    queue_peak = std::max(queue_peak, rtp_queue_depth_.exchange(0, std::memory_order_relaxed));
    for (std::size_t index = 0; index < counters_.size(); ++index)
    {
        counters_[index] += async_counters_[index].exchange(0, std::memory_order_relaxed);
    }
    const auto value = [&](Count counter) { return counters_[static_cast<std::size_t>(counter)]; };
    if (final && total_frames_ == 0 && written == read && ai_lost == 0 && rtp_lost == 0 &&
        encode_lost == 0 &&
        std::all_of(counters_.begin(), counters_.end(), [](auto counter) { return counter == 0; }) &&
        std::all_of(metrics_.begin(), metrics_.end(), [](const auto& metric) { return metric.empty(); }))
    {
        return;
    }

    std::array<char, 6144> text;
    std::size_t used = 0;
    const auto append = [&](const char* format, auto... args)
    {
        if (used < text.size() - 1)
        {
            const auto length = std::snprintf(text.data() + used, text.size() - used, format, args...);
            if (length > 0)
            {
                used += std::min(static_cast<std::size_t>(length), text.size() - used - 1);
            }
        }
    };

    const auto seconds = std::chrono::duration<double>(now - previous_).count();
    append("[PERF %s] window=%.2fs\n%-24s %6s %8s %8s %8s %8s %8s %8s\n",
           final ? "final" : "10s", seconds, "metric (ms)", "count", "min", "avg", "p50", "p95", "p99", "max");

    std::uint64_t samples_lost = ai_lost + static_cast<std::uint64_t>(rtp_lost) + encode_lost;
    for (std::size_t index = 0; index < metrics_.size(); ++index)
    {
        const auto summary = metrics_[index].computeSummary();
        samples_lost += metrics_[index].overwritten();
        if (summary.count != 0)
        {
            append("%-24s %6zu %8.2f %8.2f %8.2f %8.2f %8.2f %8.2f\n",
                   metric_names[index], summary.count, summary.min_ms, summary.avg_ms,
                   summary.p50_ms, summary.p95_ms, summary.p99_ms, summary.max_ms);
        }
        else
        {
            append("%-24s %6d %8s %8s %8s %8s %8s %8s\n",
                   metric_names[index], 0, "-", "-", "-", "-", "-", "-");
        }
        metrics_[index].reset();
    }

    for (std::size_t index = 0; index < counters_.size(); ++index)
    {
        append("%s=%" PRIu64 "%s", counter_names[index], counters_[index], (index + 1) % 4 == 0 ? "\n" : "  ");
    }
    const auto average_bytes = [&](Count bytes, Count frames)
    {
        const auto count = value(frames);
        return count == 0 ? 0.0 : static_cast<double>(value(bytes)) / count;
    };
    append("profiling_samples_lost=%" PRIu64 "\n", samples_lost);
    total_sei_nalus_ += value(Count::SeiNalus);
    total_sei_bytes_ += value(Count::SeiBytes);
    const auto sei_count = value(Count::SeiNalus);
    append("sei_avg_bytes=%.2f\n", sei_count ? static_cast<double>(value(Count::SeiBytes)) / sei_count : 0.0);
    append("i_frame_avg_bytes=%.2f  p_frame_avg_bytes=%.2f\n",
           average_bytes(Count::IBytes, Count::IFrames), average_bytes(Count::PBytes, Count::PFrames));
    total_frames_ += value(Count::DqFrames);
    total_drops_ += value(Count::SeqDrops);
    total_discontinuities_ += value(Count::SeqDiscontinuities);
    total_errors_ += value(Count::V4l2Errors);
    total_replaced_ += value(Count::AiReplaced);
    append("cumulative: dq=%" PRIu64 "  seq_drop=%" PRIu64 "  seq_discontinuities=%" PRIu64
           "  v4l2_errors=%" PRIu64 "  ai_replaced=%" PRIu64 "  sei_nalus=%" PRIu64 "  sei_bytes=%" PRIu64 "\n",
           total_frames_, total_drops_, total_discontinuities_, total_errors_, total_replaced_,
           total_sei_nalus_, total_sei_bytes_);
    if (value(Count::BadDqDelay) != 0 && !dq_warned_)
    {
        append("%s\n", "warning: DQBUF latency unavailable for timestamps outside a valid CLOCK_MONOTONIC domain");
        dq_warned_ = true;
    }

    counters_.fill(0);
    previous_ = now;
    std::fputs(text.data(), stdout);
    std::fflush(stdout);
}

CaptureContext::CaptureContext(Session* session) noexcept : previous_(capture_session)
{
    capture_session = session;
}

CaptureContext::~CaptureContext()
{
    capture_session = previous_;
}

EncodeContext::EncodeContext(Session* session) noexcept
{
    encode_session = session;
}

EncodeContext::~EncodeContext()
{
    encode_session = nullptr;
}

void add(Count counter, std::uint64_t value) noexcept
{
    if constexpr (enabled)
    {
        if (encode_session) { encode_session->addAsync(counter, value); }
        else if (capture_session) { capture_session->add(counter, value); }
    }
}

Session* currentSession() noexcept
{
    if constexpr (enabled) { return encode_session ? encode_session : capture_session; }
    return nullptr;
}

void sample(Metric metric, std::uint32_t us) noexcept
{
    if constexpr (enabled)
    {
        if (encode_session) { encode_session->sampleEncode(metric, us); }
        else if (capture_session) { capture_session->sample(metric, us); }
    }
}

std::uint32_t toUs(std::uint64_t us) noexcept
{
    return static_cast<std::uint32_t>(std::min<std::uint64_t>(us, std::numeric_limits<std::uint32_t>::max()));
}

std::uint32_t toUs(Clock::duration duration) noexcept
{
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
    return toUs(static_cast<std::uint64_t>(std::max<std::int64_t>(us, 0)));
}

std::int64_t monotonicUs() noexcept
{
#ifdef CLOCK_MONOTONIC
    timespec stamp{};
    if (::clock_gettime(CLOCK_MONOTONIC, &stamp) == 0)
    {
        return static_cast<std::int64_t>(stamp.tv_sec) * 1000000 + stamp.tv_nsec / 1000;
    }
#endif
    return -1;
}

void CameraContinuity::record(std::uint32_t sequence, std::int64_t timestamp_us,
                              std::uint32_t timestamp_flags) noexcept
{
    add(Count::DqFrames);
    if (seen_)
    {
        const std::uint32_t delta = sequence - previous_sequence_;
        if (delta == 0 || delta >= 0x80000000U)
        {
            add(Count::SeqDiscontinuities);
        }
        else if (delta > 1)
        {
            add(Count::SeqGaps);
            add(Count::SeqDrops, delta - 1);
        }
        if (previous_timestamp_ > 0 && timestamp_us > previous_timestamp_ && timestamp_flags == previous_flags_)
        {
            sample(Metric::HwInterval, toUs(static_cast<std::uint64_t>(timestamp_us - previous_timestamp_)));
        }
        else
        {
            add(Count::BadInterval);
        }
    }
    seen_ = true;
    previous_sequence_ = sequence;
    previous_timestamp_ = timestamp_us;
    previous_flags_ = timestamp_flags;
}

Picture annexBPicture(const std::uint8_t* bytes, std::size_t size) noexcept
{
    if (!bytes || size < 4) { return Picture::Other; }
    for (std::size_t index = 0; index <= size - 4; ++index)
    {
        if (bytes[index] != 0 || bytes[index + 1] != 0 || bytes[index + 2] != 1) { continue; }
        const auto type = bytes[index + 3] & 0x1f;
        if (type == 5) { return Picture::Idr; }
        if (type == 1) { return Picture::Predicted; }
        if (type >= 2 && type <= 4) { return Picture::Other; }
        index += 3;
    }
    return Picture::Other;
}

}
