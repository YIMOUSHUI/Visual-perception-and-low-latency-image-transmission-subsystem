#include "vision_manager.h"

#include "ai/live_ai_worker.h"
#include "camera/camera_capture_worker.h"
#include "camera/frame_consumer_budget.h"
#include "camera/video_frame.h"
#include "common/cpu_dma_latency_guard.h"
#include "common/pipeline_profile.h"
#include "common/thread_config.h"
#include "events/person_presence_processor.h"
#include "events/roi_intrusion_processor.h"
#include "stream/h264_annexb.h"
#include "stream/live_rtp_streamer.h"
#include "stream/rtsp_control_server.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <exception>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

namespace vision
{
namespace
{
std::string base64(const std::uint8_t* data, std::size_t length)
{
    static constexpr char table[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
        "abcdefghijklmnopqrstuvwxyz"
        "0123456789+/";

    std::string result;
    for (std::size_t i = 0; i < length; i += 3)
    {
        const std::uint32_t value =
            (std::uint32_t(data[i]) << 16) |
            (i + 1 < length ? std::uint32_t(data[i + 1]) << 8 : 0) |
            (i + 2 < length ? std::uint32_t(data[i + 2]) : 0);

        result += table[(value >> 18) & 63];
        result += table[(value >> 12) & 63];
        result += i + 1 < length ? table[(value >> 6) & 63] : '=';
        result += i + 2 < length ? table[value & 63] : '=';
    }
    return result;
}

bool buildSdp(const std::string& path, std::string& result)
{
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input)
    {
        std::cerr << "[Vision] H264 source not found: " << path << '\n';
        return false;
    }

    const std::streamoff size = input.tellg();
    if (size <= 0 || size > 8LL * 1024 * 1024)
    {
        std::cerr << "[Vision] Invalid H264 source size\n";
        return false;
    }

    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));
    input.seekg(0);
    if (!input.read(reinterpret_cast<char*>(bytes.data()),
                    static_cast<std::streamsize>(bytes.size())))
    {
        std::cerr << "[Vision] Cannot read H264 source\n";
        return false;
    }

    std::vector<H264NaluView> nalus;
    std::string error;
    if (!splitAnnexB(bytes.data(), bytes.size(), nalus, error))
    {
        std::cerr << "[Vision] " << error << '\n';
        return false;
    }

    const H264NaluView* sps = nullptr;
    const H264NaluView* pps = nullptr;
    for (const auto& nalu : nalus)
    {
        if (nalu.type == 7 && !sps) { sps = &nalu; }
        if (nalu.type == 8 && !pps) { pps = &nalu; }
    }
    if (!sps || !pps || sps->size < 4)
    {
        std::cerr << "[Vision] SPS/PPS missing\n";
        return false;
    }

    std::ostringstream profile;
    profile << std::hex << std::setfill('0');
    for (std::size_t i = 1; i <= 3; ++i)
    {
        profile << std::setw(2) << static_cast<unsigned>(sps->data[i]);
    }

    std::ostringstream sdp;
    sdp
        << "v=0\r\n"
        << "o=- 0 0 IN IP4 0.0.0.0\r\n"
        << "s=RK3576 Vision\r\n"
        << "t=0 0\r\n"
        << "a=control:*\r\n"
        << "m=video 0 RTP/AVP 96\r\n"
        << "c=IN IP4 0.0.0.0\r\n"
        << "a=rtpmap:96 H264/90000\r\n"
        << "a=fmtp:96 packetization-mode=1"
        << ";profile-level-id=" << profile.str()
        << ";sprop-parameter-sets="
        << base64(sps->data, sps->size) << ','
        << base64(pps->data, pps->size) << "\r\n"
        << "a=control:trackID=0\r\n";

    result = sdp.str();
    return true;
}
} // namespace

struct VisionManager::Impl
{
    CpuDmaLatencyGuard cpu_dma_latency;
    std::unique_ptr<LiveAiWorker> ai;
    std::unique_ptr<PersonPresenceProcessor> presence;
    std::unique_ptr<RoiIntrusionProcessor> roi;
    std::unique_ptr<CameraCaptureWorker> camera;
    std::unique_ptr<LiveRtpStreamer> streamer;
    std::unique_ptr<RtspControlServer> server;

    std::thread server_thread;
    // Written by the RTSP thread and read by stop() after joining it.
    std::chrono::steady_clock::time_point media_stop_begin{}, media_stop_end{};
    std::atomic<bool> failed{false};
    VisionOptions options;
    std::optional<perf::Session> profile;
};

VisionManager::VisionManager(): impl_(std::make_unique<Impl>())
{
}

VisionManager::~VisionManager()
{
    stop();
}

bool VisionManager::start(const VisionOptions& options)
{
    auto& state = *impl_;

    if (state.server_thread.joinable() || state.server || state.camera ||
        options.rtsp_port == 0 || options.model_file.empty())
    {
        return false;
    }

    std::string sdp;
    if (!buildSdp(options.sdp_h264_file, sdp))
    {
        return false;
    }

    std::ifstream model(options.model_file, std::ios::binary);
    if (!model)
    {
        std::cerr << "[Vision] Model not found: " << options.model_file << '\n';
        return false;
    }
    model.close();

    // P5.3.5: YAML is the single source of ROI configuration.
    // Reuse the existing polygon parser for geometry validation so the
    // event processor and VLC OSD receive the exact same vertices.
    std::vector<RoiPoint> roi_vertices;
    if (options.roi_enabled)
    {
        std::string roi_error;
        if (!parseNormalizedRoiPolygon(
                options.roi_polygon_spec, roi_vertices, roi_error))
        {
            std::cerr << "[Vision] Invalid vision.roi.polygon: "
                      << roi_error << '\n';
            return false;
        }
    }

    state.options = options;
    state.media_stop_begin = state.media_stop_end = {};
    state.options.osd_mode = configuredOsdMode(options.osd_mode);
    state.options.rt_tune = configuredRtTune(options.rt_tune);
    std::cout << "[Vision] osd_mode=" << osdModeName(state.options.osd_mode) << '\n';
    std::cout << "[Vision] rt_tune=" << (state.options.rt_tune ? "on" : "off") << '\n';
    state.failed.store(false);

    state.ai = std::make_unique<LiveAiWorker>();
    state.presence = std::make_unique<PersonPresenceProcessor>();
    if (!roi_vertices.empty())
    {
        state.roi = std::make_unique<RoiIntrusionProcessor>(roi_vertices);
        std::cout << "[VisionROI] enabled, polygon in normalized coordinates" << '\n';
    }
    else
    {
        std::cout << "[VisionROI] disabled (vision.roi.enabled=false)" << '\n';
    }
    state.camera = std::make_unique<CameraCaptureWorker>(state.options.rt_tune);
    state.streamer = std::make_unique<LiveRtpStreamer>(state.options.rt_tune);
    state.streamer->setOsdMode(state.options.osd_mode);
    state.server = std::make_unique<RtspControlServer>(std::move(sdp));

    // Both the event detector and the VLC overlay use the same ROI vertices.
    // The polygon stays immutable while the RTSP session is running.
    if (!roi_vertices.empty())
    {
        std::vector<Nv12RoiVertex> display_vertices;
        display_vertices.reserve(roi_vertices.size());
        for (const auto& vertex : roi_vertices)
        {
            display_vertices.push_back({vertex.x, vertex.y});
        }
        state.streamer->setRoiPolygon(std::move(display_vertices));
        std::cout << "[VisionROI] VLC boundary enabled, vertices="
                  << roi_vertices.size() << '\n';
    }

    // The callback is invoked only on the AI inference thread.
    // The processor is kept alive until after ai->stop() joins that thread.
    state.ai->setInferenceCallback(
        [this](std::uint64_t inference_id,
               std::uint32_t source_sequence,
               int source_width,
               int source_height,
               const std::vector<PersonBox>& persons)
        {
            const auto event = impl_->presence->onInference(
                inference_id, persons.size());

            if (event)
            {
                const char* type =
                    event->type == PresenceEventType::PersonAppeared
                        ? "PERSON_APPEARED" : "PERSON_CLEARED";

                std::cout << "[VisionEvent] " << type
                          << " inference_id=" << event->inference_id
                          << " source_sequence=" << source_sequence
                          << " person_count=" << event->person_count
                          << '\n';

                // The application consumes the callback on its own processing path.
                // It is deliberately invoked only for a state transition.
                if (impl_->options.event_callback)
                {
                    try
                    {
                        impl_->options.event_callback(VisionBusinessEvent{
                            type, "", event->inference_id,
                            source_sequence, event->person_count
                        });
                    }
                    catch (const std::exception& error)
                    {
                        std::cerr << "[VisionEvent] uplink callback failed: "
                                  << error.what() << '\n';
                    }
                    catch (...)
                    {
                        std::cerr << "[VisionEvent] uplink callback failed\n";
                    }
                }
            }

            // The ROI processor sees exactly one result per inference.
            if (impl_->roi)
            {
                const auto roi_event = impl_->roi->onInference(
                    inference_id, persons, source_width, source_height);
                if (roi_event)
                {
                    const char* type =
                        roi_event->type == RoiIntrusionEventType::Entered
                            ? "ROI_INTRUSION" : "ROI_CLEARED";

                    std::cout << "[VisionEvent] " << type
                              << " roi=main"
                              << " inference_id=" << roi_event->inference_id
                              << " source_sequence=" << source_sequence
                              << " roi_person_count=" << roi_event->person_count_in_roi
                              << '\n';

                    if (impl_->options.event_callback)
                    {
                        try
                        {
                            impl_->options.event_callback(VisionBusinessEvent{
                                type, "main", roi_event->inference_id,
                                source_sequence, roi_event->person_count_in_roi
                            });
                        }
                        catch (const std::exception& error)
                        {
                            std::cerr << "[VisionEvent] uplink callback failed: "
                                      << error.what() << '\n';
                        }
                        catch (...)
                        {
                            std::cerr << "[VisionEvent] uplink callback failed\n";
                        }
                    }
                }
            }
        }
    );

    // OSD只读取已发布的结果，不与NPU线程共享裸帧指针。
    state.streamer->setOverlayProvider([this](PersonSnapshot& persons)
    {
        impl_->ai->copyLatestPersons(persons);
    });

    // PLAY/TEARDOWN只管理当前视频发送会话。
    // 不再打开V4L2，也不再启动/停止AI。
    state.server->setPlaybackHandlers(
        [this](UdpRtpSender& sender,
               std::uint16_t& sequence,
               std::uint32_t& timestamp) -> bool
        {
            return impl_->streamer->startExternal(sender, sequence, timestamp,
                                                 impl_->camera->bufferCount(),
                                                 impl_->profile ? &*impl_->profile : nullptr);
        },
        [this]()
        {
            impl_->media_stop_begin = std::chrono::steady_clock::now();
            impl_->streamer->stop();
            impl_->media_stop_end = std::chrono::steady_clock::now();
        },
        [this]()
        {
            impl_->streamer->startPlayback();
        }
    );
    state.server->setPlaybackFailureCheck(
        [this]()
        {
            return impl_->streamer->hasFailed();
        }
    );

    // P5.1.5: RTSP bind/listen完成后才返回start成功。
    auto listen_result = std::make_shared<std::promise<bool>>();
    std::future<bool> listen_ready = listen_result->get_future();
    state.server->setListenResultCallback
    (
        [listen_result](bool success)
        {
            listen_result->set_value(success);
        }
    );

    // 常驻AI必须先初始化，采集回调才允许submit。
    if constexpr (perf::enabled)
    {
        state.profile.emplace();
        state.ai->setProfilingSession(&*state.profile);
    }
    if (state.options.rt_tune)
    {
        state.cpu_dma_latency.acquire();
    }
    if (!state.ai->start(state.options.model_file.c_str(), state.options.rt_tune))
    {
        std::cerr << "[Vision] Always-on AI startup failed\n";
        stop();
        return false;
    }

    // 从此CameraCaptureWorker是唯一打开V4L2Capture的业务模块。
    if (!state.camera->startLeased("/dev/video-camera0",
        [this](const V4L2FrameLease& lease) -> bool
        {
            const auto& frame = lease.view();
            if (frame.sequence % 6 == 0)
            {
                impl_->ai->submit(lease.retain());
            }

            // 未连接VLC时，这个调用立即返回，不做MPP编码。
            impl_->streamer->submitExternalFrame(lease);
            return true;
        }, state.profile ? &*state.profile : nullptr))
    {
        std::cerr << "[Vision] Camera worker startup failed\n";
        stop();
        return false;
    }
    const auto budget = frameConsumerBudget(state.camera->bufferCount());
    std::cout << "[Vision] V4L2 lease budget: encoder=" << budget.encode
              << ", AI=" << budget.ai << " (two reserved for the driver)\n";

    try
    {
        state.server_thread = std::thread([this, rt_tune = state.options.rt_tune]()
        {
            configureCurrentThread(threadConfig(VisionThreadRole::Rtsp), rt_tune);
            const bool ok = impl_->server->serveOne(impl_->options.rtsp_port);
            if (!ok)
            {
                impl_->failed.store(true);
                std::cerr << "[Vision] RTSP server exited with error\n";
            }
        });
    }
    catch (const std::exception& error)
    {
        std::cerr << "[Vision] Cannot start RTSP thread: "
                  << error.what() << '\n';
        stop();
        return false;
    }

    if (listen_ready.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
    {
        std::cerr << "[Vision] RTSP startup timeout\n";
        state.failed.store(true);
        stop();
        return false;
    }

    if (!listen_ready.get() || state.failed.load())
    {
        std::cerr << "[Vision] RTSP startup failed, port="
                  << options.rtsp_port << '\n';
        state.failed.store(true);
        stop();
        return false;
    }

    std::cout << "[Vision] RTSP listening ready, port="
              << options.rtsp_port << '\n';
    std::cout << "[Vision] Always-on camera + AI started\n";
    return true;
}

void VisionManager::stop() noexcept
{
    using Clock = std::chrono::steady_clock;
    auto& state = *impl_;
    if (!state.camera && !state.server && !state.ai) { return; }
    const auto started = Clock::now();
    if (state.camera) { state.camera->stopCapture(); }
    const auto capture_done = Clock::now();

    if (state.server) { state.server->requestStop(); }
    if (state.server_thread.joinable()) { state.server_thread.join(); }
    const auto rtsp_done = Clock::now();

    // The server owns the UDP socket until the media workers are joined. Account
    // for playback cleanup inside its join separately from control-plane time.
    const auto media_overlap = std::max(Clock::duration::zero(),
        std::min(rtsp_done, state.media_stop_end) - std::max(capture_done, state.media_stop_begin));
    if (state.streamer) { state.streamer->stop(); }
    const auto media_done = Clock::now();

    if (state.ai) { state.ai->stop(); }
    const auto ai_done = Clock::now();
    if (state.camera) { state.camera->stop(); }
    const auto camera_done = Clock::now();

    state.server.reset();
    state.camera.reset();
    state.streamer.reset();
    state.ai.reset();
    state.presence.reset();
    state.roi.reset();
    state.profile.reset();
    state.cpu_dma_latency.release();

    const auto ms = [](Clock::duration elapsed)
    {
        return std::chrono::duration<double, std::milli>(elapsed).count();
    };
    std::fprintf(stdout, "[VISION STOP] capture_ms=%.2f rtsp_control_ms=%.2f rtsp_join_ms=%.2f "
                         "encode_send_ms=%.2f ai_ms=%.2f v4l2_release_ms=%.2f cleanup_ms=%.2f total_ms=%.2f\n",
                 ms(capture_done - started), ms(rtsp_done - capture_done - media_overlap),
                 ms(rtsp_done - capture_done), ms(media_done - rtsp_done + media_overlap),
                 ms(ai_done - media_done), ms(camera_done - ai_done),
                 ms(Clock::now() - camera_done), ms(Clock::now() - started));
    std::fflush(stdout);
}

bool VisionManager::hasFailed() const noexcept
{
    return impl_->failed.load() ||
           (impl_->camera && impl_->camera->hasFailed()) ||
           (impl_->streamer && impl_->streamer->hasFailed());
}

} // namespace vision
