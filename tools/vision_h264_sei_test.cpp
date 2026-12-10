#include "stream/h264_sei.h"

#include <algorithm>
#include <cstdlib>
#include <iostream>

namespace
{
using namespace vision;

void check(bool ok, const char* message)
{
    if (!ok) { std::cerr << message << '\n'; std::abort(); }
}

void testEscaping()
{
    constexpr std::uint8_t adversarial[]{0,0,0,2, 0,0,1, 0,0,2, 0,0,3, 0,0,0,0,0,0, 0x80};
    std::array<std::uint8_t, 40> ebsp{}, rbsp{};
    const auto packed = escapeH264Rbsp({adversarial, sizeof(adversarial)}, ebsp.data(), ebsp.size());
    check(packed > sizeof(adversarial), "No EPBs were written");
    for (std::size_t i = 2; i < packed; ++i)
    {
        check(ebsp[i - 2] || ebsp[i - 1] || ebsp[i] >= 3, "Unescaped low byte");
    }
    auto size = unescapeH264Rbsp({ebsp.data(), packed}, rbsp.data(), rbsp.size());
    check(size == sizeof(adversarial) && std::equal(rbsp.data(), rbsp.data() + size, adversarial),
          "EPB round trip");
    check(escapeH264Rbsp({adversarial, sizeof(adversarial)}, ebsp.data(), 3) == 0, "Short EPB output accepted");
    constexpr std::uint8_t bad[]{0, 0, 3, 4};
    check(unescapeH264Rbsp({bad, sizeof(bad)}, rbsp.data(), rbsp.size()) == 0, "Invalid EPB accepted");
}

void testMetadata()
{
    H264SeiBuilder builder;
    VisionSei metadata{};
    metadata.width = 1920;
    metadata.height = 1080;
    const auto empty = builder.build(metadata);
    VisionSei decoded{};
    check(empty.size > 5 && parseVisionSei({empty.data + 4, empty.size - 4}, decoded) &&
          decoded.flags == 0 && decoded.person_count == 0 && decoded.roi_count == 0, "Empty SEI");
    const auto* address = empty.data;
    metadata.flags = kSeiAiValid | kSeiRoiEnabled;
    metadata.roi_count = kSeiMaxVertices;
    metadata.roi[1] = {10000, 0};
    metadata.roi[2] = {10000, 10000};
    metadata.roi[3] = {0, 10000};
    metadata.ai_inference_id = 0x0000030200000100ULL;
    metadata.frame_timestamp_us = 0x0000010000000200ULL;
    metadata.persons.fill({0, 0, 1919, 1079, 10000});
    std::string error;
    H264NaluView nalu;
    for (unsigned i = 0; i < 1000; ++i)
    {
        metadata.person_count = static_cast<std::uint8_t>(i % (kSeiMaxPersons + 1));
        metadata.frame_sequence = i == 999 ? UINT32_MAX : i;
        const auto bytes = builder.build(metadata);
        check(bytes.data == address && bytes.size > 5 && bytes.size - 4 <= 1200, "SEI storage or MTU");
        for (std::size_t j = 7; j < bytes.size; ++j)
        {
            check(bytes.data[j - 2] || bytes.data[j - 1] || bytes.data[j] != 1, "False Annex-B start");
        }
        if (metadata.person_count == kSeiMaxPersons)
        {
            check(bytes.data[6] == 255 && bytes.data[7] == 255 && bytes.data[8] == 255,
                  "Large payload did not use extended size");
        }
        std::size_t count = 0;
        check(splitAnnexB(bytes.data, bytes.size, &nalu, 1, count, error) && count == 1 &&
              nalu.type == 6 && isVisionSeiPacket({nalu.data, nalu.size}), "SEI split");
        check(parseVisionSei({nalu.data, nalu.size}, decoded) &&
              decoded.frame_sequence == metadata.frame_sequence &&
              decoded.frame_timestamp_us == metadata.frame_timestamp_us &&
              decoded.ai_inference_id == metadata.ai_inference_id &&
              decoded.width == 1920 && decoded.height == 1080 && decoded.roi[2].y == 10000 &&
              decoded.roi[3].x == 0 && decoded.flags == metadata.flags &&
              decoded.person_count == metadata.person_count && decoded.roi_count == metadata.roi_count,
              "Vision SEI round trip");
        for (unsigned j = 0; j < decoded.person_count; ++j)
        {
            const auto& box = decoded.persons[j];
            check(box.left == 0 && box.top == 0 && box.right == 1919 && box.bottom == 1079 &&
                  box.confidence == 10000, "Bad SEI coordinates");
        }
    }
    check(!parseVisionSei({nalu.data, nalu.size - 1}, decoded), "Truncated SEI accepted");
    metadata.person_count = kSeiMaxPersons + 1;
    check(builder.build(metadata).size == 0, "Oversized metadata accepted");
}
}

int main()
{
    testEscaping();
    testMetadata();
    std::cout << "H.264 Vision SEI tests passed\n";
}
