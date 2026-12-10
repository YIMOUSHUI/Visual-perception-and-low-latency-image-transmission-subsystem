#pragma once

#include <cstdlib>
#include <iostream>
#include <string_view>

namespace vision
{
enum class VisionOsdMode { Sei, CpuBurnIn, Off };

inline const char* osdModeName(VisionOsdMode mode) noexcept
{
    switch (mode)
    {
    case VisionOsdMode::Sei: return "sei";
    case VisionOsdMode::CpuBurnIn: return "cpu";
    case VisionOsdMode::Off: return "off";
    }
    return "sei";
}

inline VisionOsdMode configuredOsdMode(VisionOsdMode fallback = VisionOsdMode::Sei)
{
    const auto* raw = std::getenv("VISION_OSD_MODE");
    if (!raw) { return fallback; }
    const std::string_view input(raw);
    const auto matches = [&](std::string_view expected)
    {
        if (input.size() != expected.size()) { return false; }
        for (std::size_t i = 0; i < input.size(); ++i)
        {
            const auto ch = input[i];
            if ((ch >= 'A' && ch <= 'Z' ? ch + ('a' - 'A') : ch) != expected[i]) { return false; }
        }
        return true;
    };
    if (matches("sei")) { return VisionOsdMode::Sei; }
    if (matches("cpu")) { return VisionOsdMode::CpuBurnIn; }
    if (matches("off")) { return VisionOsdMode::Off; }
    std::cerr << "Invalid VISION_OSD_MODE; using sei\n";
    return VisionOsdMode::Sei;
}
} // namespace vision
