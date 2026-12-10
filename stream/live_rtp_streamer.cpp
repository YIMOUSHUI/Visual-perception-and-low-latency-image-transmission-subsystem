#include "stream/live_rtp_streamer.h"
#include "ai/live_ai_worker.h"
#include "stream/h264_sei.h"

#include "camera/v4l2_capture.h"
#include "common/pipeline_profile.h"
#include "common/thread_config.h"
#include "encoder/mpp_encoder.h"
#include "stream/rtp_h264_packetizer.h"
#include "stream/rtp_start_clock.h"
#include "stream/udp_rtp_sender.h"

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <utility>

namespace vision
{
namespace
{

constexpr std::size_t max_access_unit_bytes = 1024 * 1024;
constexpr std::size_t pacing_threshold = 24;
constexpr std::size_t pacing_batch = 8;
constexpr auto pacing_budget = std::chrono::microseconds(3000);

VisionSei frameMetadata(const VideoFrameView& frame, const PersonSnapshot& persons,
                        const std::vector<Nv12RoiVertex>& roi) noexcept
{
    VisionSei result{};
    if (frame.width == 0 || frame.height == 0 ||
        frame.width > UINT16_MAX || frame.height > UINT16_MAX) { return result; }
    const auto quantize = [](double value)
    {
        if (!std::isfinite(value)) { return std::uint16_t{0}; }
        return static_cast<std::uint16_t>(std::lround(std::clamp(value, 0.0, 1.0) * 10000));
    };
    result.width = static_cast<std::uint16_t>(frame.width);
    result.height = static_cast<std::uint16_t>(frame.height);
    result.frame_sequence = frame.sequence;
    result.frame_timestamp_us = frame.timestamp_us > 0 ? static_cast<std::uint64_t>(frame.timestamp_us) : 0;
    if (roi.size() >= 3)
    {
        result.flags |= kSeiRoiEnabled;
        result.roi_count = static_cast<std::uint8_t>(std::min(roi.size(), result.roi.size()));
        for (unsigned i = 0; i < result.roi_count; ++i)
        {
            result.roi[i] = {quantize(roi[i].x), quantize(roi[i].y)};
        }
    }
    // A queued video frame can be older than the most recent AI source frame.
    if (persons.inference_id && std::uint32_t(frame.sequence - persons.source_sequence) < (1u << 31))
    {
        result.flags |= kSeiAiValid;
        result.ai_inference_id = persons.inference_id;
        const auto coord = [](int value, int high)
        {
            return static_cast<std::uint16_t>(std::clamp(value, 0, high));
        };
        for (std::size_t i = 0; i < persons.count && result.person_count < result.persons.size(); ++i)
        {
            const auto& p = persons.boxes[i];
            const SeiPerson box{coord(p.left, result.width - 1), coord(p.top, result.height - 1),
                                coord(p.right, result.width - 1), coord(p.bottom, result.height - 1),
                                quantize(p.confidence)};
            if (box.left < box.right && box.top < box.bottom)
            {
                result.persons[result.person_count++] = box;
            }
        }
    }
    return result;
}

std::uint64_t monotonicUs(perf::Clock::time_point stamp) noexcept
{
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(stamp.time_since_epoch()).count());
}

EncoderConfig frameConfig(std::uint32_t width, std::uint32_t height, std::uint32_t stride)
{
    EncoderConfig config{};
    config.width = static_cast<int>(width);
    config.height = static_cast<int>(height);
    config.hor_stride = static_cast<int>(stride);
    config.ver_stride = config.height;
    const auto tune = [](const char* key, int& value)
    {
        const auto* raw = std::getenv(key);
        if (!raw) { return; }
        int parsed = 0;
        const auto* end = raw + std::strlen(raw);
        const auto result = std::from_chars(raw, end, parsed);
        if (result.ec == std::errc{} && result.ptr == end)
        {
            value = parsed;
        }
        else
        {
            std::cerr << "Ignoring invalid " << key << "; keeping " << value << '\n';
        }
    };
    tune("VISION_MPP_MIN_I_PROP", config.idr.min_i_prop);
    tune("VISION_MPP_MAX_I_PROP", config.idr.max_i_prop);
    tune("VISION_MPP_QP_MIN_I", config.idr.qp_min_i);
    tune("VISION_MPP_QP_MAX_I", config.idr.qp_max_i);
    return config;
}

}

LiveRtpStreamer::LiveRtpStreamer(bool rt_tune) : rt_tune_(rt_tune) {}

LiveRtpStreamer::~LiveRtpStreamer()
{
    stop();
}

void LiveRtpStreamer::setFrameTap(FrameTap tap)
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (send_worker_.joinable())
    {
        std::cerr << "Cannot change frame tap while streaming\n";
        return;
    }
    frame_tap_ = std::move(tap);
}

void LiveRtpStreamer::setOverlayProvider(OverlayProvider provider)
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (send_worker_.joinable())
    {
        std::cerr << "Cannot change overlay provider while streaming\n";
        return;
    }
    overlay_provider_ = std::move(provider);
}

void LiveRtpStreamer::setRoiPolygon(std::vector<Nv12RoiVertex> vertices)
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (send_worker_.joinable())
    {
        std::cerr << "Cannot change ROI polygon while streaming\n";
        return;
    }
    roi_polygon_ = std::move(vertices);
}

bool LiveRtpStreamer::startSender(UdpRtpSender& sender, std::uint16_t& sequence,
                                  std::uint32_t& timestamp, perf::Session* profile)
{
    try
    {
        std::random_device random;
        std::mt19937 generator(random());
        const auto initial_sequence = static_cast<std::uint16_t>(generator());
        initial_timestamp_ = generator();
        packetizer_ = std::make_unique<RtpH264Packetizer>(initial_sequence, generator(), 96);
        encoded_.h264.clear();
        encoded_.h264.reserve(max_access_unit_bytes);
        encoded_.session_gen = send_queue_.start(max_access_unit_bytes);
        if (encoded_.session_gen == 0)
        {
            packetizer_.reset();
            std::cerr << "Live RTP queue initialization failed\n";
            return false;
        }
        stop_requested_.store(false);
        send_worker_ = std::thread([this, &sender, profile, generation = encoded_.session_gen]()
        {
            configureCurrentThread(threadConfig(VisionThreadRole::RtpSender), rt_tune_);
            try
            {
                runSender(sender, profile, generation);
            }
            catch (const std::exception& error)
            {
                state_.store(LiveStreamState::Failed);
                std::cerr << "Live RTP sender failed: " << error.what() << '\n';
            }
            catch (...)
            {
                state_.store(LiveStreamState::Failed);
                std::cerr << "Unknown live RTP sender error\n";
            }
            send_queue_.close();
        });
        sequence = initial_sequence;
        timestamp = initial_timestamp_;
        return true;
    }
    catch (const std::exception& error)
    {
        send_queue_.close();
        packetizer_.reset();
        std::cerr << "Live RTP sender startup failed: " << error.what() << '\n';
        return false;
    }
}

bool LiveRtpStreamer::start(UdpRtpSender& sender, std::uint16_t& sequence, std::uint32_t& timestamp)
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (send_worker_.joinable() || !capture_stop_.prepare()) { return false; }

    auto camera = std::make_unique<V4L2Capture>("/dev/video-camera0");
    if (!camera->initialize(true)) { return false; }
    if constexpr (perf::enabled) { owned_profile_ = std::make_unique<perf::Session>(); }
    camera_ = std::move(camera);
    state_.store(LiveStreamState::Starting);
    if (!startSender(sender, sequence, timestamp, owned_profile_.get()) ||
        !startEncoder(camera_->bufferCount(), static_cast<bool>(frame_tap_), owned_profile_.get()))
    {
        stopLocked();
        return false;
    }
    try
    {
        worker_ = std::thread([this]()
        {
            try { run(); }
            catch (...)
            {
                state_.store(LiveStreamState::Failed);
                std::cerr << "Live capture worker failed\n";
            }
        });
    }
    catch (const std::exception& error)
    {
        std::cerr << "Live capture worker startup failed: " << error.what() << '\n';
        stopLocked();
        return false;
    }
    return true;
}

bool LiveRtpStreamer::startExternal(UdpRtpSender& sender, std::uint16_t& sequence,
                                    std::uint32_t& timestamp, unsigned driver_buffers,
                                    perf::Session* profile)
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (send_worker_.joinable()) { return false; }
    state_.store(LiveStreamState::Starting);
    if (!startSender(sender, sequence, timestamp, profile) || !startEncoder(driver_buffers, true, profile))
    {
        stopLocked();
        return false;
    }
    return true;
}

bool LiveRtpStreamer::startEncoder(unsigned driver_buffers, bool with_ai, perf::Session* profile)
{
    prepared_generation_ = encode_queue_.open(driver_buffers, with_ai);
    if (prepared_generation_ == 0) { return false; }
    idr_requested_.store(true, std::memory_order_relaxed);
    try
    {
        encode_worker_ = std::thread([this, profile]()
        {
            configureCurrentThread(threadConfig(VisionThreadRole::Encoder), rt_tune_);
            try { runEncoder(profile); }
            catch (const std::exception& error)
            {
                state_.store(LiveStreamState::Failed);
                std::cerr << "Live MPP worker failed: " << error.what() << '\n';
            }
            catch (...)
            {
                state_.store(LiveStreamState::Failed);
                std::cerr << "Unknown live MPP worker error\n";
            }
            encode_queue_.close();
        });
    }
    catch (const std::exception& error)
    {
        std::cerr << "Live MPP worker startup failed: " << error.what() << '\n';
        return false;
    }
    return true;
}

void LiveRtpStreamer::startPlayback() noexcept
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    auto expected = LiveStreamState::Starting;
    if (state_.compare_exchange_strong(expected, LiveStreamState::Running))
    {
        playing_generation_.store(prepared_generation_, std::memory_order_release);
    }
}

bool LiveRtpStreamer::isStreaming() const noexcept
{
    return state_.load(std::memory_order_relaxed) == LiveStreamState::Running &&
           playing_generation_.load(std::memory_order_acquire) != 0;
}

void LiveRtpStreamer::submitExternalFrame(const V4L2FrameLease& lease) noexcept
{
    const auto generation = playing_generation_.load(std::memory_order_acquire);
    if (generation == 0 || state_.load(std::memory_order_relaxed) != LiveStreamState::Running) { return; }
    const auto begin = perf::mark();
    const auto dropped = encode_queue_.push(lease, begin, generation);
    perf::elapsed(perf::Metric::EncodeEnqueue, begin);
    if (dropped) { perf::add(perf::Count::EncodeDrops, dropped); }
}

void LiveRtpStreamer::runEncoder(perf::Session* profile)
{
    perf::EncodeContext context(profile);
    EncodeFrameQueue::Item item;
    // On exceptional exit, destroy MPP before the lease can return the DMA-BUF.
    MppEncoder encoder;
    H264SeiBuilder sei_builder;
    PersonSnapshot persons;
    std::vector<Nv12Box> boxes;
    const std::vector<Nv12RoiVertex> no_roi;
    const bool cpu = osd_mode_ == VisionOsdMode::CpuBurnIn;
    if (cpu) { boxes.reserve(persons.boxes.size()); }
    bool initialized = false;
    std::uint64_t encoded_frames = 0;
    while (encode_queue_.pop(item))
    {
        perf::elapsed(perf::Metric::EncodeQueueWait, item.enqueued);
        const auto& frame = item.lease.view();
        const auto timestamp_us = frame.timestamp_us;
        if (!initialized)
        {
            initialized = encoder.initialize(frameConfig(frame.width, frame.height, frame.stride));
        }
        const bool idr_ok = initialized &&
            (!idr_requested_.exchange(false, std::memory_order_relaxed) || encoder.requestIdr());
        H264Bytes sei;
        if (idr_ok && osd_mode_ != VisionOsdMode::Off && overlay_provider_) { overlay_provider_(persons); }
        if (idr_ok && osd_mode_ == VisionOsdMode::Sei)
        {
            const auto begin = perf::mark();
            sei = sei_builder.build(frameMetadata(frame, persons, roi_polygon_));
            perf::elapsed(perf::Metric::SeiPack, begin);
        }
        if (cpu)
        {
            boxes.clear();
            for (std::size_t i = 0; i < persons.count; ++i)
            {
                const auto& box = persons.boxes[i];
                boxes.push_back({box.left, box.top, box.right, box.bottom});
            }
        }
        if (!idr_ok || (osd_mode_ == VisionOsdMode::Sei && !sei.size) ||
            !encoder.encodeFrame(frame, encoded_.h264, boxes, cpu ? roi_polygon_ : no_roi,
                                           &encoded_.is_idr, max_access_unit_bytes, sei, !cpu))
        {
            state_.store(LiveStreamState::Failed);
            std::cerr << "Live MPP initialization, IDR request or encode failed\n";
            return;
        }

        encode_queue_.finish(item);
        if (stop_requested_.load(std::memory_order_acquire)) { break; }
        ++encoded_frames;
        sendFrame(timestamp_us);
    }

    if (encoded_frames != 0)
    {
        const auto stats = encoder.inputStats();
        std::cout << "Live RTP session stopped, encoded=" << encoded_frames
                  << ", DMA-BUF input=" << stats.dma_buf_frames
                  << ", copied input=" << stats.copied_frames << '\n';
    }
}

void LiveRtpStreamer::sendFrame(std::int64_t timestamp_us) noexcept
{
    const auto enqueue_begin = perf::mark();
    encoded_.capture_timestamp_us = timestamp_us > 0 ? static_cast<std::uint64_t>(timestamp_us) : 0;
    encoded_.enqueue_mono_us = perf::enabled ? monotonicUs(enqueue_begin) : 0;
    const auto outcome = send_queue_.push(encoded_);
    perf::elapsed(perf::Metric::RtpEnqueue, enqueue_begin);
    if (auto* profile = perf::currentSession())
    {
        profile->observeQueueDepth(outcome.depth);
        if (outcome.dropped) { profile->addAsync(perf::Count::RtpGopDrops, outcome.dropped); }
    }
}

void LiveRtpStreamer::run()
{
    unsigned frame_count = 0;
    camera_->captureLeases(std::numeric_limits<unsigned int>::max(),
        [this, &frame_count](const V4L2FrameLease& lease)
        {
            if (!isStreaming()) { return true; }
            if (frame_tap_ && frame_count++ % 6 == 0) { frame_tap_(lease); }
            submitExternalFrame(lease);
            return true;
        }, owned_profile_.get(), capture_stop_.fd());

    if (!stop_requested_.load())
    {
        state_.store(LiveStreamState::Failed);
        std::cerr << "Live capture stopped unexpectedly\n";
    }
}

void LiveRtpStreamer::runSender(UdpRtpSender& sender, perf::Session* profile,
                                std::uint32_t generation)
{
    EncodedPacketItem item;
    item.h264.reserve(max_access_unit_bytes);
    RtpH264Packetizer::AccessUnit unit;
    std::string error;
    error.reserve(96);
    std::size_t packet_index = 0;
    bool retry_available = true;
    bool drop_until_idr = true;
    RtpStartClock clock(initial_timestamp_);
    bool first_packet_sent = false;
    unsigned first_sequence = 0;
    perf::Clock::time_point send_begin;
    perf::Clock::time_point pacing_begin;
    const RtpPacketCallback on_packet = [&](const std::uint8_t* packet, std::size_t length)
    {
        if (stop_requested_.load(std::memory_order_acquire) ||
            !send_queue_.isCurrent(generation)) { return false; }
        if (unit.packet_count > pacing_threshold && packet_index != 0 &&
            packet_index % pacing_batch == 0)
        {
            const auto last_batch = (unit.packet_count - 1) / pacing_batch;
            const auto offset = pacing_budget * static_cast<std::int64_t>(packet_index / pacing_batch) /
                static_cast<std::int64_t>(last_batch);
            if (!send_queue_.waitUntil(generation, pacing_begin + offset)) { return false; }
        }
        ++packet_index;
        const bool sent = sender.sendPacketAsync(packet, length, profile, retry_available);
        constexpr auto rtp_header = RtpH264Packetizer::kRtpHeaderSize;
        if (sent && profile && isVisionSeiPacket({packet + rtp_header, length - rtp_header}))
        {
            profile->addAsync(perf::Count::SeiNalus);
            profile->addAsync(perf::Count::SeiBytes, length - rtp_header);
        }
        if (sent && clock.accept(item.capture_timestamp_us))
        {
            first_packet_sent = true;
            first_sequence = (static_cast<unsigned>(packet[2]) << 8) | packet[3];
        }
        return sent;
    };

    while (send_queue_.wait(generation))
    {
        if (!send_queue_.pop(item, generation)) { continue; }
        if (drop_until_idr && !item.is_idr)
        {
            if (profile) { profile->addAsync(perf::Count::RtpGopDrops); }
            continue;
        }

        const auto timestamp = clock.timestamp(item.capture_timestamp_us);
        send_begin = perf::Clock::now();
        packet_index = 0;
        first_packet_sent = false;
        retry_available = true;
        const bool prepared = RtpH264Packetizer::prepareAccessUnit(item.h264.data(), item.h264.size(), unit, error);
        if (unit.packet_count > pacing_threshold) { pacing_begin = perf::Clock::now(); }
        const bool sent = prepared && packetizer_->packetizePrepared(unit, timestamp, on_packet, error);
        if (stop_requested_.load(std::memory_order_acquire) ||
            !send_queue_.isCurrent(generation)) { break; }
        if (first_packet_sent)
        {
            std::cout << "RTP first packet: seq=" << first_sequence
                      << " rtptime=" << timestamp << '\n';
        }
        drop_until_idr = !sent;
        if (profile)
        {
            const auto now_us = monotonicUs(send_begin);
            const auto waiting = now_us >= item.enqueue_mono_us ? now_us - item.enqueue_mono_us : 0;
            profile->recordRtp({perf::toUs(perf::Clock::now() - send_begin), perf::toUs(waiting)});
            if (sent) { profile->addAsync(perf::Count::RtpFrames); }
            else
            {
                profile->addAsync(perf::Count::RtpGopDrops);
                if (!prepared) { profile->addAsync(perf::Count::RtpErrors); }
            }
        }
    }
}

void LiveRtpStreamer::stop() noexcept
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    stopLocked();
}

void LiveRtpStreamer::stopCapture() noexcept
{
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    stopCaptureLocked();
}

void LiveRtpStreamer::stopCaptureLocked() noexcept
{
    playing_generation_.store(0, std::memory_order_release);
    stop_requested_.store(true, std::memory_order_release);
    capture_stop_.signal();
    if (worker_.joinable()) { worker_.join(); }
}

void LiveRtpStreamer::stopLocked() noexcept
{
    stopCaptureLocked();
    encode_queue_.close();
    if (encode_worker_.joinable()) { encode_worker_.join(); }
    send_queue_.close();
    if (send_worker_.joinable()) { send_worker_.join(); }

    packetizer_.reset();
    camera_.reset();
    owned_profile_.reset();
    send_queue_.clear();
    encoded_.h264.clear();
    prepared_generation_ = 0;
    state_.store(LiveStreamState::Idle);
}

} // namespace vision
