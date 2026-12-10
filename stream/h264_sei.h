#pragma once

#include "stream/h264_annexb.h"
#include <array>
#include <cstddef>
#include <cstdint>

namespace vision
{

inline constexpr std::array<std::uint8_t, 16> kVisionSeiUuid{
    0xa1, 0x5c, 0x4e, 0x92, 0x77, 0x34, 0x4b, 0x6d, 0xa8, 0x15, 0x2f, 0x61, 0xdd, 0x47, 0x9c, 0xe3
};
inline constexpr unsigned kSeiMaxVertices = 32;
inline constexpr unsigned kSeiMaxPersons = 60;
inline constexpr std::uint8_t kSeiAiValid = 1;
inline constexpr std::uint8_t kSeiRoiEnabled = 2;

struct SeiVertex { std::uint16_t x, y; };
struct SeiPerson { std::uint16_t left, top, right, bottom, confidence; };
struct VisionSei
{
    std::uint32_t frame_sequence = 0;
    std::uint64_t frame_timestamp_us = 0;
    std::uint64_t ai_inference_id = 0;
    std::uint16_t width = 0, height = 0;
    std::uint8_t flags = 0, roi_count = 0, person_count = 0;
    std::array<SeiVertex, kSeiMaxVertices> roi{};
    std::array<SeiPerson, kSeiMaxPersons> persons{};
};

// Result length, or zero on invalid input / insufficient destination capacity.
std::size_t escapeH264Rbsp(H264Bytes input, std::uint8_t* output, std::size_t capacity) noexcept;
std::size_t unescapeH264Rbsp(H264Bytes input, std::uint8_t* output, std::size_t capacity) noexcept;

class H264SeiBuilder
{
public:
    // Returned Annex-B view lasts until the builder's next call.
    H264Bytes build(const VisionSei& metadata) noexcept;
private:
    static constexpr std::size_t max_payload = 16 + 32 + 4 * kSeiMaxVertices + 10 * kSeiMaxPersons;
    static constexpr std::size_t max_rbsp = 1 + max_payload / 255 + 1 + max_payload + 1;
    static_assert(1 + max_rbsp + max_rbsp / 2 <= 1200);
    std::array<std::uint8_t, max_rbsp> rbsp_;
    std::array<std::uint8_t, 4 + 1 + max_rbsp + max_rbsp / 2> annexb_;
};

// Accept a Type 6 NALU starting at its one-byte header.
bool parseVisionSei(H264Bytes nalu, VisionSei& metadata) noexcept;
// Fast identity check for our single-message SEI as emitted by the builder.
bool isVisionSeiPacket(H264Bytes nalu) noexcept;

} // namespace vision
