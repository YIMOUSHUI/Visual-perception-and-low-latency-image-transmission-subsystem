#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

namespace vision
{

enum class PresenceEventType
{
    PersonAppeared,
    PersonCleared
};

struct PresenceEvent
{
    PresenceEventType type;
    std::uint64_t inference_id = 0;
    std::size_t person_count = 0;
};

struct PresenceEventConfig
{
    std::uint32_t enter_confirmations = 3;
    std::uint32_t leave_confirmations = 5;
};

// 仅接收每次成功完成的推理结果，不能对相同快照重复计数。
// 调用者必须保证由同一线程串行调用 onInference()/reset()。
class PersonPresenceProcessor final
{
public:
    explicit PersonPresenceProcessor(PresenceEventConfig config = {});

    std::optional<PresenceEvent> onInference(
        std::uint64_t inference_id,
        std::size_t person_count
    );

    void reset() noexcept;
    bool isPresent() const noexcept;

private:
    PresenceEventConfig config_;
    bool present_ = false;
    bool has_last_inference_ = false;
    std::uint64_t last_inference_id_ = 0;
    std::uint32_t enter_streak_ = 0;
    std::uint32_t leave_streak_ = 0;
};

} // namespace vision
