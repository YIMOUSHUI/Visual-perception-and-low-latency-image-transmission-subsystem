#pragma once

#include "ai/live_ai_worker.h"
#include "events/person_presence_processor.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace vision
{

// Coordinates are normalized to [0, 1], relative to the source image.
// (0,0) is the top-left corner; (1,1) is the bottom-right corner.
struct RoiPoint
{
    double x = 0.0;
    double y = 0.0;
};

// Format: "0.2,0.4;0.8,0.4;0.8,0.9;0.2,0.9"
// Simple non-self-intersecting polygon, 3..32 vertices.
bool parseNormalizedRoiPolygon(
    const std::string& text,
    std::vector<RoiPoint>& vertices,
    std::string& error
);

enum class RoiIntrusionEventType
{
    Entered,
    Cleared
};

struct RoiIntrusionEvent
{
    RoiIntrusionEventType type;
    std::uint64_t inference_id = 0;
    std::size_t person_count_in_roi = 0;
};

// This class has no threads. Call only from the AI inference callback.
// No person tracking: events describe presence within the whole ROI.
class RoiIntrusionProcessor final
{
public:
    explicit RoiIntrusionProcessor(
        std::vector<RoiPoint> vertices,
        PresenceEventConfig confirmation = {}
    );

    std::optional<RoiIntrusionEvent> onInference(
        std::uint64_t inference_id,
        const std::vector<PersonBox>& persons,
        int source_width,
        int source_height
    );

    std::size_t countPersons(
        const std::vector<PersonBox>& persons,
        int source_width,
        int source_height
    ) const noexcept;

    void reset() noexcept;
    bool isIntruding() const noexcept;

private:
    bool contains(double x, double y) const noexcept;

    std::vector<RoiPoint> vertices_;
    PersonPresenceProcessor state_;
};

} // namespace vision
