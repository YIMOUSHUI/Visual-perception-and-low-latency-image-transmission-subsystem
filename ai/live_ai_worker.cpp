#include "ai/live_ai_worker.h"
#include "ai/ai_frame_slot.h"
#include "ai/rga_preprocessor.h"
#include "common/pi_mutex.h"
#include "common/pipeline_profile.h"
#include "common/thread_config.h"

#include "yolov8.h"
#include "image_utils.h"

#include <algorithm>
#include <cmath>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <iostream>
#include <mutex>
#include <optional>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace vision
{

namespace
{

struct InferenceFrame
{
    LetterboxInfo letterbox;

    std::uint32_t sequence = 0;
    int source_width = 0;
    int source_height = 0;

    std::chrono::steady_clock::time_point capture_time;
};

std::uint64_t elapsedNs(
    std::chrono::steady_clock::time_point begin)
{
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - begin
        ).count()
    );
}

}

struct LiveAiWorker::Impl
{
    RgaPreprocessor preprocessor;
    RgbLetterboxBuffers rgb_buffers;
    rknn_app_context_t context{};

    std::thread worker;
    AiFrameSlot pending;

    std::atomic<bool> accepting{false};

    // Configured before worker startup; read only by the AI thread.
    LiveAiWorker::InferenceCallback inference_callback;
    perf::Session* profile = nullptr;

    // AI线程写入，视频线程读取。
    mutable PiMutex result_mutex;

    std::vector<PersonBox> latest_persons;
    std::vector<PersonBox> persons;
    static constexpr auto max_results = std::extent_v<decltype(object_detect_result_list::results)>;
    static_assert(max_results > 0);

    std::chrono::steady_clock::time_point latest_capture_time{};

    bool result_valid = false;
    std::uint64_t latest_inference_id = 0;
    std::uint32_t latest_source_sequence = 0;

    bool model_ready = false;

    std::atomic<std::uint64_t> submitted{0};
    std::uint64_t inferred = 0;
    std::atomic<std::uint64_t> replaced{0};
    std::atomic<std::uint64_t> budget_skipped{0};
    std::uint64_t preprocess_failed = 0;
    std::uint64_t rga_dma = 0;
    std::uint64_t rga_virtual = 0;
    std::uint64_t inference_failed = 0;

    std::uint64_t rga_ns = 0;
    std::uint64_t inference_ns = 0;

    void run()
    {
        AiFrameSlot::Item slot;
        AiFrameSlot::Clock::time_point dequeued;
        while (pending.pop(slot, dequeued))
        {
            InferenceFrame frame{};
            frame.capture_time = slot.submitted_at;
            auto& rgb = rgb_buffers.next();
            std::uint64_t current_rga_ns = 0;
            const auto path = pending.preprocess(slot, [&](const VideoFrameView& view) noexcept
            {
                frame.sequence = view.sequence;
                frame.source_width = static_cast<int>(view.width);
                frame.source_height = static_cast<int>(view.height);
                const auto started = std::chrono::steady_clock::now();
                const auto result = preprocessor.processNV12(view, rgb, frame.letterbox);
                current_rga_ns = elapsedNs(started);
                return result;
            }); // Drops the camera lease before any RKNN call or callback.
            rga_ns += current_rga_ns;
            const auto queue_us = perf::toUs(dequeued - frame.capture_time);
            const auto rga_us = perf::toUs(current_rga_ns / 1000);
            if (path == RgaInputPath::Failed)
            {
                ++preprocess_failed;
                if (profile)
                {
                    profile->addAsync(perf::Count::RgaErrors);
                    profile->recordAi(queue_us, rga_us, std::nullopt);
                }
                continue;
            }
            const bool dma = path == RgaInputPath::DmaBuf;
            if (dma) { ++rga_dma; }
            else { ++rga_virtual; }
            if (profile) { profile->addAsync(dma ? perf::Count::RgaDmaDirect : perf::Count::RgaVirtFallback); }

            image_buffer_t image{};
            image.width = RgbLetterboxBuffer::width;
            image.height = RgbLetterboxBuffer::height;
            image.format = IMAGE_FORMAT_RGB888;
            image.size = static_cast<int>(rgb.size());
            image.virt_addr = rgb.data();

            object_detect_result_list results{};

            const auto begin =
                std::chrono::steady_clock::now();

            const int ret = inference_yolov8_model(
                &context,
                &image,
                &results
            );

            inference_ns += elapsedNs(begin);

            if (ret != 0)
            {
                ++inference_failed;
                if (profile) { profile->recordAi(queue_us, rga_us, std::nullopt); }

                std::cerr
                    << "[AI] RKNN inference failed; "
                    << "video continues\n";

                break;
            }

            ++inferred;

            persons.clear();

            const auto count = std::clamp(results.count, 0, static_cast<int>(max_results));
            for (int i = 0; i < count; ++i)
            {
                const auto& result = results.results[i];

                // COCO类别0是person。
                if (result.cls_id != 0 || result.prop < 0.5f)
                {
                    continue;
                }

                if (frame.letterbox.scale_x <= 0.0 ||
                    frame.letterbox.scale_y <= 0.0 ||
                    frame.source_width <= 0 || frame.source_height <= 0)
                {
                    continue;
                }

                // 将640x640检测框还原到摄像头原始尺寸。
                const auto originalX = [&](int x)
                {
                    const double original =
                        (static_cast<double>(x) -
                        frame.letterbox.pad_left) /
                        frame.letterbox.scale_x;

                    return std::clamp(static_cast<int>(std::lround(original)),0,frame.source_width - 1);
                };

                const auto originalY = [&](int y)
                {
                    const double original =
                        (static_cast<double>(y) -
                        frame.letterbox.pad_top) /
                        frame.letterbox.scale_y;

                    return std::clamp(static_cast<int>(std::lround(original)),0,frame.source_height - 1);
                };

                PersonBox box;
                box.left = originalX(result.box.left);
                box.top = originalY(result.box.top);
                box.right = originalX(result.box.right);
                box.bottom = originalY(result.box.bottom);
                box.confidence = result.prop;

                if (box.right > box.left && box.bottom > box.top)
                {
                    persons.push_back(box);
                }
            }

            if (profile)
            {
                profile->recordAi(queue_us, rga_us, perf::toUs(perf::Clock::now() - begin));
            }

            // 发布最新结果，包括“本帧没有人”的空结果。
            {
                std::lock_guard<PiMutex> lock(result_mutex);

                // Keep local boxes valid for the synchronous inference callback.
                // The copy is small (only person detections, about 10 Hz).
                latest_persons = persons;
                latest_capture_time = frame.capture_time;
                latest_inference_id = inferred;
                latest_source_sequence = frame.sequence;
                result_valid = true;
            }

            // Exactly one callback per successful RKNN inference.
            // Never invoke the business callback while holding result_mutex.
            if (inference_callback)
            {
                try
                {
                    inference_callback(
                        inferred,
                        frame.sequence,
                        frame.source_width,
                        frame.source_height,
                        persons
                    );
                }
                catch (const std::exception& error)
                {
                    std::cerr << "[AI] Inference callback exception: "
                              << error.what() << '\n';
                }
                catch (...)
                {
                    std::cerr << "[AI] Unknown inference callback exception\n";
                }
            }

        }
    }
};

LiveAiWorker::LiveAiWorker(): impl_(std::make_unique<Impl>())
{
}

LiveAiWorker::~LiveAiWorker()
{
    stop();
}

void LiveAiWorker::setProfilingSession(perf::Session* profile) noexcept
{
    if (!impl_->worker.joinable())
    {
        impl_->profile = profile;
    }
}

void LiveAiWorker::setInferenceCallback(InferenceCallback callback)
{
    auto& state = *impl_;

    if (state.worker.joinable() || state.model_ready)
    {
        std::cerr << "[AI] Inference callback must be set before start\n";
        return;
    }

    state.inference_callback = std::move(callback);
}

bool LiveAiWorker::start(const char* model_path, bool rt_tune)
{
    auto& state = *impl_;

    if (state.worker.joinable() ||
        state.model_ready ||
        model_path == nullptr)
    {
        return false;
    }

    state.context = {};

    state.submitted = 0;
    state.inferred = 0;
    state.replaced = 0;
    state.budget_skipped = 0;
    state.preprocess_failed = 0;
    state.rga_dma = 0;
    state.rga_virtual = 0;
    state.inference_failed = 0;

    state.rga_ns = 0;
    state.inference_ns = 0;

    try
    {
        state.rgb_buffers.initialize();
        state.persons.reserve(Impl::max_results);
        state.latest_persons.reserve(Impl::max_results);
    }
    catch (const std::exception& error)
    {
        std::cerr << "[AI] Cannot allocate reusable buffers: " << error.what() << '\n';
        return false;
    }

    // P4.5.1：每次重新启动AI时，清除上一轮的人员检测结果。
    // 防止VLC断开并重新连接后，继续使用旧检测框。
    {
        std::lock_guard<PiMutex> lock(state.result_mutex);

        state.latest_persons.clear();
        state.result_valid = false;
        state.latest_capture_time = {};
    }

    // P5.1.4: stop startup when label initialization fails.
    if (init_post_process() != 0)
    {
        std::cerr << "[AI] COCO labels initialization failed\n";
        deinit_post_process();
        return false;
    }

    if (init_yolov8_model(model_path, &state.context) != 0)
    {
        std::cerr
            << "[AI] Model initialization failed\n";

        deinit_post_process();
        return false;
    }

    state.model_ready = true;

    state.pending.open();
    state.accepting.store(true);

    try
    {
        state.worker = std::thread([&state, rt_tune]()
        {
            configureCurrentThread(threadConfig(VisionThreadRole::Ai), rt_tune);
            try { state.run(); }
            catch (const std::exception& error)
            {
                std::cerr << "[AI] Worker exception: " << error.what() << '\n';
            }
            catch (...)
            {
                std::cerr << "[AI] Unknown worker exception\n";
            }
            state.accepting.store(false);
            state.pending.close();
        });
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "[AI] Thread creation failed: "
            << error.what() << '\n';

        release_yolov8_model(&state.context);
        deinit_post_process();

        state.model_ready = false;
        state.accepting.store(false);
        state.pending.close();
        return false;
    }

    std::cout << "[AI] P2 lease worker started, RGB buffers=2\n";
    return true;
}

void LiveAiWorker::submit(V4L2FrameLease lease) noexcept
{
    auto& state = *impl_;
    if (!lease || !state.accepting.load()) { return; }

    const auto begin = perf::mark();
    const auto result = state.pending.push(std::move(lease));
    perf::elapsed(perf::Metric::AiSubmit, begin);
    if (result == AiFrameSlot::Submit::BudgetSkipped)
    {
        state.budget_skipped.fetch_add(1, std::memory_order_relaxed);
        perf::add(perf::Count::AiBudgetSkipped);
    }
    else if (result != AiFrameSlot::Submit::Closed)
    {
        state.submitted.fetch_add(1, std::memory_order_relaxed);
        perf::add(perf::Count::AiSubmitted);
        if (result == AiFrameSlot::Submit::Replaced)
        {
            state.replaced.fetch_add(1, std::memory_order_relaxed);
            perf::add(perf::Count::AiReplaced);
        }
    }
}

std::vector<PersonBox> LiveAiWorker::latestPersons(int max_age_ms) const
{
    const auto& state = *impl_;

    std::lock_guard<PiMutex> lock(state.result_mutex);

    if (!state.result_valid || max_age_ms <= 0)
    {
        return {};
    }

    const auto age = std::chrono::steady_clock::now() - state.latest_capture_time;

    if (age > std::chrono::milliseconds(max_age_ms))
    {
        return {};
    }

    return state.latest_persons;
}

void LiveAiWorker::copyLatestPersons(PersonSnapshot& snapshot, int max_age_ms) const
{
    const auto& state = *impl_;
    std::lock_guard<PiMutex> lock(state.result_mutex);
    snapshot.count = 0;
    snapshot.inference_id = 0;
    if (!state.result_valid || max_age_ms <= 0 ||
        std::chrono::steady_clock::now() - state.latest_capture_time > std::chrono::milliseconds(max_age_ms))
    {
        return;
    }
    snapshot.count = std::min(snapshot.boxes.size(), state.latest_persons.size());
    std::copy_n(state.latest_persons.begin(), snapshot.count, snapshot.boxes.begin());
    snapshot.inference_id = state.latest_inference_id;
    snapshot.source_sequence = state.latest_source_sequence;
}

void LiveAiWorker::stop() noexcept
{
    auto& state = *impl_;

    state.accepting.store(false);

    state.pending.close();

    if (state.worker.joinable())
    {
        state.worker.join();
    }

    // P4.5.1：AI线程已经结束，可以安全清除检测结果。
    {
        std::lock_guard<PiMutex> lock(state.result_mutex);

        state.latest_persons.clear();
        state.result_valid = false;
        state.latest_capture_time = {};
    }

    if (!state.model_ready)
    {
        return;
    }

    release_yolov8_model(&state.context);
    deinit_post_process();

    state.model_ready = false;

    const auto rga_count =
        state.rga_dma + state.rga_virtual + state.preprocess_failed;

    const double avg_rga_ms = rga_count > 0
        ? static_cast<double>(state.rga_ns) /
          rga_count / 1000000.0
        : 0.0;

    const auto inference_count =
        state.inferred + state.inference_failed;

    const double avg_inference_ms = inference_count > 0
        ? static_cast<double>(state.inference_ns) /
          inference_count / 1000000.0
        : 0.0;

    std::cout
        << "[AI] stopped:"
        << " submitted=" << state.submitted.load()
        << ", inferred=" << state.inferred
        << ", replaced=" << state.replaced.load()
        << ", budget_skipped=" << state.budget_skipped.load()
        << ", rga_dma=" << state.rga_dma
        << ", rga_virtual=" << state.rga_virtual
        << ", rga_failed=" << state.preprocess_failed
        << ", inference_failed=" << state.inference_failed
        << ", avg_rga_ms=" << avg_rga_ms
        << ", avg_inference_api_ms=" << avg_inference_ms
        << '\n';
}

}
