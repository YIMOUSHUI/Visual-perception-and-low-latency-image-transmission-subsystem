#include "events/person_presence_processor.h"

#include <stdexcept>

namespace vision
{

PersonPresenceProcessor::PersonPresenceProcessor(PresenceEventConfig config)
    : config_(config)
{
    if (config_.enter_confirmations == 0 ||
        config_.leave_confirmations == 0)
    {
        throw std::invalid_argument("Presence confirmation counts must be positive");
    }
}

std::optional<PresenceEvent> PersonPresenceProcessor::onInference(
    std::uint64_t inference_id,
    std::size_t person_count)
{
    // 同一份推理结果只计算一次；过期或乱序结果忽略。
    if (has_last_inference_ && inference_id <= last_inference_id_)
    {
        return std::nullopt;
    }

    has_last_inference_ = true;
    last_inference_id_ = inference_id;

    if (person_count > 0)
    {
        leave_streak_ = 0;

        if (!present_)
        {
            if (enter_streak_ < config_.enter_confirmations)
            {
                ++enter_streak_;
            }
            if (enter_streak_ == config_.enter_confirmations)
            {
                present_ = true;
                enter_streak_ = 0;
                return PresenceEvent{
                    PresenceEventType::PersonAppeared,
                    inference_id,
                    person_count
                };
            }
        }
    }
    else
    {
        enter_streak_ = 0;

        if (present_)
        {
            if (leave_streak_ < config_.leave_confirmations)
            {
                ++leave_streak_;
            }
            if (leave_streak_ == config_.leave_confirmations)
            {
                present_ = false;
                leave_streak_ = 0;
                return PresenceEvent{
                    PresenceEventType::PersonCleared,
                    inference_id,
                    0
                };
            }
        }
    }

    return std::nullopt;
}

void PersonPresenceProcessor::reset() noexcept
{
    present_ = false;
    has_last_inference_ = false;
    last_inference_id_ = 0;
    enter_streak_ = 0;
    leave_streak_ = 0;
}

bool PersonPresenceProcessor::isPresent() const noexcept
{
    return present_;
}

} // namespace vision
