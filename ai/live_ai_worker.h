#pragma once

#include <memory>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace vision
{

class V4L2FrameLease;
namespace perf { class Session; }

struct PersonBox
{
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;
    float confidence = 0.0f;
};

struct PersonSnapshot
{
    std::array<PersonBox, 128> boxes;
    std::size_t count = 0;
    std::uint64_t inference_id = 0;
    std::uint32_t source_sequence = 0;
};
    
class LiveAiWorker final
{
public:
    LiveAiWorker();
    ~LiveAiWorker();

    LiveAiWorker(const LiveAiWorker&) = delete;
    LiveAiWorker& operator=(const LiveAiWorker&) = delete;

    // Callback runs on the AI inference thread after a successful inference.
    // It must not retain a pointer into VideoFrameView or block on slow I/O.
    using InferenceCallback = std::function<void(
        std::uint64_t inference_id,
        std::uint32_t source_sequence,
        int source_width,
        int source_height,
        const std::vector<PersonBox>& persons)>;

    // Set before start(). Do not modify while worker is running.
    void setInferenceCallback(InferenceCallback callback);
    void setProfilingSession(perf::Session* profile) noexcept;

    bool start(const char* model_path, bool rt_tune = false);
    void submit(V4L2FrameLease lease) noexcept;
    void stop() noexcept;
    // 返回仍在有效期内的最新人员检测框。
    // 坐标已经还原到原始摄像头分辨率。
    std::vector<PersonBox> latestPersons(int max_age_ms = 350) const;
    void copyLatestPersons(PersonSnapshot& snapshot, int max_age_ms = 350) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}
