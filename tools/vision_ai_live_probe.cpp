
#include "ai/rga_preprocessor.h"
#include "camera/v4l2_capture.h"

#include "yolov8.h"
#include "image_utils.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{

// 一帧已经完成RGA处理、可以独立交给NPU的数据
struct AiFrame
{
    std::vector<std::uint8_t> rgb;
    vision::LetterboxInfo letterbox;
    std::uint32_t sequence = 0;
};

// 容量为1的最新帧队列：只保留最新的待推理画面
class LatestFrameQueue final
{
public:
    void push(AiFrame&& frame)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);

            if (closed_)
            {
                return;
            }

            if (pending_.has_value())
            {
                ++dropped_;
            }

            pending_ = std::move(frame);
        }

        condition_.notify_one();
    }

    bool pop(AiFrame& frame)
    {
        std::unique_lock<std::mutex> lock(mutex_);

        condition_.wait(lock, [this]()
        {
            return closed_ || pending_.has_value();
        });

        if (!pending_.has_value())
        {
            return false;
        }

        frame = std::move(*pending_);
        pending_.reset();
        return true;
    }

    void close()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }

        condition_.notify_all();
    }

    std::uint64_t dropped() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::optional<AiFrame> pending_;
    std::uint64_t dropped_ = 0;
    bool closed_ = false;
};

} // namespace

int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::cerr << "Usage: vision_ai_live_probe <model.rknn>\n";
        return 2;
    }

    // 1. 复用官方YOLOv8推理与后处理
    rknn_app_context_t context{};
    init_post_process();

    if (init_yolov8_model(argv[1], &context) != 0)
    {
        std::cerr << "YOLOv8 model initialization failed\n";
        release_yolov8_model(&context);
        deinit_post_process();
        return 1;
    }

    // 2. 创建真实摄像头和RGA预处理器
    V4L2Capture camera("/dev/video-camera0");
    vision::RgaPreprocessor preprocessor;

    if (!camera.initialize(false))
    {
        std::cerr << "Camera initialization failed\n";
        release_yolov8_model(&context);
        deinit_post_process();
        return 1;
    }

    LatestFrameQueue queue;
    std::atomic<bool> ai_failed{false};

    std::uint64_t captured = 0;
    std::uint64_t submitted = 0;
    std::uint64_t inferred = 0;
    bool preprocess_failed = false;

    // 3. AI消费者线程：独立执行RKNN推理
    std::thread ai_worker([&]()
    {
        AiFrame frame;

        while (queue.pop(frame))
        {
            image_buffer_t image{};
            image.width = 640;
            image.height = 640;
            image.format = IMAGE_FORMAT_RGB888;
            image.size = static_cast<int>(frame.rgb.size());
            image.virt_addr = frame.rgb.data();

            object_detect_result_list results{};

            if (inference_yolov8_model(&context, &image, &results) != 0)
            {
                std::cerr << "RKNN inference failed\n";
                ai_failed.store(true);
                break;
            }

            ++inferred;

            int person_count = 0;

            for (int i = 0; i < results.count; ++i)
            {
                const auto& result = results.results[i];

                // COCO类别0是person
                if (result.cls_id == 0 && result.prop >= 0.5f)
                {
                    ++person_count;
                }
            }

            // 每10次推理统计一次，或检测到人员时立即输出
            if (person_count > 0 || inferred % 10 == 0)
            {
                std::cout << "[AI] source_sequence=" << frame.sequence
                          << ", person_count=" << person_count
                          << ", inference_count=" << inferred << '\n';
            }
        }
    });

    // 4. V4L2生产者：每6帧使用RGA生成一张RGB图像
    const auto start_time = std::chrono::steady_clock::now();

    const bool capture_ok = camera.captureFrames(600, [&](const VideoFrameView& frame)
    {
        if (ai_failed.load())
        {
            return false;
        }

        ++captured;

        // 60FPS摄像头每隔6帧抽取一次，目标采样10FPS
        if ((captured - 1) % 6 != 0)
        {
            return true;
        }

        AiFrame ai_frame;
        ai_frame.sequence = frame.sequence;

        std::string error;

        if (!preprocessor.processNV12(
            frame.data,
            frame.size,
            static_cast<int>(frame.width),
            static_cast<int>(frame.height),
            static_cast<int>(frame.stride),
            ai_frame.rgb,
            ai_frame.letterbox,
            error))
        {
            std::cerr << "RGA preprocessing failed: " << error << '\n';
            preprocess_failed = true;
            return false;
        }

        queue.push(std::move(ai_frame));
        ++submitted;

        return true;
    });

    // 5. 采集结束后通知AI线程，并等待它处理完
    queue.close();
    ai_worker.join();

    const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_time
    ).count();

    release_yolov8_model(&context);
    deinit_post_process();

    std::cout << "\n========== Live AI Result ==========\n";
    std::cout << "Captured frames: " << captured << '\n';
    std::cout << "RGA submitted:   " << submitted << '\n';
    std::cout << "AI inferred:     " << inferred << '\n';
    std::cout << "Queue replaced:  " << queue.dropped() << '\n';
    std::cout << "Elapsed:         " << elapsed << " s\n";
    std::cout << "AI FPS:          " << inferred / elapsed << '\n';
    std::cout << "====================================\n";

    return (capture_ok && !preprocess_failed && !ai_failed.load()) ? 0 : 1;
}
