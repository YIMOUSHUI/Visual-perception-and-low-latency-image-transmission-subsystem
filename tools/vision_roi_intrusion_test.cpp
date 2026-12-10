#include "events/roi_intrusion_processor.h"

#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace
{

bool check(bool condition, const char* name)
{
    std::cout << (condition ? "PASS: " : "FAIL: ") << name << '\n';
    return condition;
}

vision::PersonBox personAt(int foot_x, int foot_y)
{
    // Original source resolution: 1920 x 1080.
    vision::PersonBox box;
    box.left = foot_x - 70;
    box.right = foot_x + 70;
    box.top = foot_y - 300;
    box.bottom = foot_y;
    box.confidence = 0.91f;
    return box;
}

} // namespace

int main()
{
    using namespace vision;
    std::vector<RoiPoint> polygon;
    std::string error;
    bool ok = true;

    ok &= check(parseNormalizedRoiPolygon(
        "0.2,0.4;0.8,0.4;0.8,0.9;0.2,0.9", polygon, error),
        "valid polygon parsing");
    if (!ok)
    {
        return 1;
    }

    RoiIntrusionProcessor detector(polygon);
    const std::vector<PersonBox> outside{personAt(192, 800)};
    const std::vector<PersonBox> inside{personAt(960, 800)};
    const std::vector<PersonBox> on_boundary{personAt(384, 800)};
    const std::vector<PersonBox> above{personAt(960, 250)};

    ok &= check(detector.countPersons(outside, 1920, 1080) == 0,
                "person outside ROI is ignored");
    ok &= check(detector.countPersons(inside, 1920, 1080) == 1,
                "foot center inside ROI is counted");
    ok &= check(detector.countPersons(on_boundary, 1920, 1080) == 1,
                "ROI boundary is included");
    ok &= check(detector.countPersons(above, 1920, 1080) == 0,
                "person above ROI is ignored");

    ok &= check(!detector.onInference(1, inside, 1920, 1080),
                "first positive pending");
    ok &= check(!detector.onInference(1, inside, 1920, 1080),
                "duplicate inference ignored");
    ok &= check(!detector.onInference(2, inside, 1920, 1080),
                "second positive pending");
    const auto entered = detector.onInference(3, inside, 1920, 1080);
    ok &= check(entered && entered->type == RoiIntrusionEventType::Entered &&
                entered->person_count_in_roi == 1,
                "three consecutive positives trigger ROI_INTRUSION");
    ok &= check(!detector.onInference(4, inside, 1920, 1080),
                "persistent intrusion does not repeat");

    for (std::uint64_t id = 5; id < 9; ++id)
    {
        ok &= check(!detector.onInference(id, outside, 1920, 1080),
                    "clear confirmation pending");
    }
    const auto cleared = detector.onInference(9, outside, 1920, 1080);
    ok &= check(cleared && cleared->type == RoiIntrusionEventType::Cleared,
                "five consecutive negatives trigger ROI_CLEARED");

    detector.reset();
    ok &= check(!detector.onInference(10, inside, 0, 1080),
                "invalid source dimensions ignored");
    ok &= check(!detector.onInference(11, inside, 1920, 1080),
                "valid result after invalid frame counts once");

    std::vector<RoiPoint> invalid;
    ok &= check(!parseNormalizedRoiPolygon(
        "0.2,0.2;1.3,0.3;0.7,0.7", invalid, error),
        "out of range coordinates rejected");
    ok &= check(!parseNormalizedRoiPolygon(
        "0.2,0.2;0.8,0.8;0.2,0.8;0.8,0.2", invalid, error),
        "self-intersecting polygon rejected");
    ok &= check(!parseNormalizedRoiPolygon(
        "0.1,0.1;0.9,0.1;0.9,0.9;", invalid, error),
        "trailing delimiter rejected");

    std::cout << (ok ? "P5.3.3 ALL TESTS PASSED" :
                       "P5.3.3 TESTS FAILED") << '\n';
    return ok ? 0 : 1;
}
