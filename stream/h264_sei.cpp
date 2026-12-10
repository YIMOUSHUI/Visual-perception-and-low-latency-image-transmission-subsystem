#include "stream/h264_sei.h"

#include <algorithm>
#include <cstring>

namespace vision
{
namespace
{
constexpr std::uint8_t magic[]{'V', 'S', 'E', 'I'};
constexpr std::uint8_t version = 1;
constexpr std::size_t header_bytes = 32;

void put(std::uint8_t*& out, std::uint64_t value, unsigned width) noexcept
{
    for (unsigned i = 0; i < width; ++i) { *out++ = static_cast<std::uint8_t>(value >> (i * 8)); }
}

std::uint64_t get(const std::uint8_t*& in, unsigned width) noexcept
{
    std::uint64_t value = 0;
    for (unsigned i = 0; i < width; ++i) { value |= std::uint64_t(*in++) << (i * 8); }
    return value;
}

bool valid(const VisionSei& m) noexcept
{
    if (!m.width || !m.height || (m.flags & ~(kSeiAiValid | kSeiRoiEnabled)) ||
        m.roi_count > m.roi.size() || m.person_count > m.persons.size())
    {
        return false;
    }
    if ((m.flags & kSeiRoiEnabled) ? m.roi_count < 3 : m.roi_count != 0) { return false; }
    if ((m.flags & kSeiAiValid) ? m.ai_inference_id == 0 : (m.ai_inference_id || m.person_count))
    {
        return false;
    }
    for (unsigned i = 0; i < m.roi_count; ++i)
    {
        if (m.roi[i].x > 10000 || m.roi[i].y > 10000) { return false; }
    }
    for (unsigned i = 0; i < m.person_count; ++i)
    {
        const auto& box = m.persons[i];
        if (box.left >= box.right || box.top >= box.bottom || box.right >= m.width ||
            box.bottom >= m.height || box.confidence > 10000) { return false; }
    }
    return true;
}

bool readSum(const std::uint8_t*& next, const std::uint8_t* end, std::size_t& value) noexcept
{
    value = 0;
    while (next != end)
    {
        const auto b = *next++;
        value += b;
        if (b != 255) { return true; }
    }
    return false;
}
}

std::size_t escapeH264Rbsp(H264Bytes in, std::uint8_t* dst, std::size_t cap) noexcept
{
    if (!in.data || !dst) { return 0; }
    std::size_t written = 0;
    unsigned zeros = 0;
    for (std::size_t i = 0; i < in.size; ++i)
    {
        const auto b = in.data[i];
        if (zeros == 2 && b <= 3)
        {
            if (written == cap) { return 0; }
            dst[written++] = 3;
            zeros = 0;
        }
        if (written == cap) { return 0; }
        dst[written++] = b;
        zeros = b == 0 ? zeros + 1 : 0;
    }
    return written;
}

std::size_t unescapeH264Rbsp(H264Bytes in, std::uint8_t* dst, std::size_t cap) noexcept
{
    if (!in.data || !dst) { return 0; }
    std::size_t written = 0;
    unsigned zeros = 0;
    for (std::size_t i = 0; i < in.size; ++i)
    {
        const auto b = in.data[i];
        if (zeros == 2 && b <= 3)
        {
            if (b != 3 || i + 1 == in.size || in.data[i + 1] > 3) { return 0; }
            zeros = 0;
            continue;
        }
        if (written == cap) { return 0; }
        dst[written++] = b;
        zeros = b == 0 ? zeros + 1 : 0;
    }
    return written;
}

H264Bytes H264SeiBuilder::build(const VisionSei& m) noexcept
{
    if (!valid(m)) { return {}; }
    auto* out = rbsp_.data();
    *out++ = 5;
    auto payload_size = kVisionSeiUuid.size() + header_bytes + 4 * m.roi_count + 10 * m.person_count;
    for (; payload_size >= 255; payload_size -= 255) { *out++ = 255; }
    *out++ = static_cast<std::uint8_t>(payload_size);
    out = std::copy(kVisionSeiUuid.begin(), kVisionSeiUuid.end(), out);
    out = std::copy(std::begin(magic), std::end(magic), out);
    *out++ = version;
    *out++ = m.flags;
    put(out, m.frame_sequence, 4);
    put(out, m.frame_timestamp_us, 8);
    put(out, m.ai_inference_id, 8);
    put(out, m.width, 2);
    put(out, m.height, 2);
    *out++ = m.roi_count;
    *out++ = m.person_count;
    for (unsigned i = 0; i < m.roi_count; ++i)
    {
        put(out, m.roi[i].x, 2);
        put(out, m.roi[i].y, 2);
    }
    for (unsigned i = 0; i < m.person_count; ++i)
    {
        const auto& p = m.persons[i];
        for (auto field : {p.left, p.top, p.right, p.bottom, p.confidence}) { put(out, field, 2); }
    }
    *out++ = 0x80;
    constexpr std::uint8_t prefix[]{0, 0, 0, 1, 6};
    std::copy(std::begin(prefix), std::end(prefix), annexb_.begin());
    const auto written = escapeH264Rbsp({rbsp_.data(), static_cast<std::size_t>(out - rbsp_.data())},
                                        annexb_.data() + sizeof(prefix), annexb_.size() - sizeof(prefix));
    return written ? H264Bytes{annexb_.data(), written + sizeof(prefix)} : H264Bytes{};
}

bool isVisionSeiPacket(H264Bytes nalu) noexcept
{
    if (!nalu.data || nalu.size < kVisionSeiUuid.size() + 3 || nalu.data[0] != 6 || nalu.data[1] != 5)
    {
        return false;
    }
    std::size_t i = 2;
    while (i < nalu.size && nalu.data[i] == 255) { ++i; }
    return i < nalu.size && nalu.size - i - 1 >= kVisionSeiUuid.size() &&
        std::equal(kVisionSeiUuid.begin(), kVisionSeiUuid.end(), nalu.data + i + 1);
}

bool parseVisionSei(H264Bytes nalu, VisionSei& metadata) noexcept
{
    if (!nalu.data || nalu.size < 2 || nalu.size > 1200 || nalu.data[0] != 6) { return false; }
    std::array<std::uint8_t, 1200> rbsp;
    const auto count = unescapeH264Rbsp({nalu.data + 1, nalu.size - 1}, rbsp.data(), rbsp.size());
    if (!count || rbsp[count - 1] != 0x80) { return false; }
    const auto* in = rbsp.data() + 0;
    const auto* const end = in + count - 1;
    VisionSei decoded{};
    bool found = false;
    while (in != end)
    {
        std::size_t type = 0, size = 0;
        if (!readSum(in, end, type) || !readSum(in, end, size) ||
            size > static_cast<std::size_t>(end - in)) { return false; }
        const auto* payload = in;
        in += size;
        if (type != 5 || size < kVisionSeiUuid.size() ||
            !std::equal(kVisionSeiUuid.begin(), kVisionSeiUuid.end(), payload)) { continue; }
        if (found || size < kVisionSeiUuid.size() + header_bytes) { return false; }
        payload += kVisionSeiUuid.size();
        if (std::memcmp(payload, magic, sizeof(magic)) != 0 || payload[4] != version) { return false; }
        payload += 5;
        decoded.flags = *payload++;
        decoded.frame_sequence = static_cast<std::uint32_t>(get(payload, 4));
        decoded.frame_timestamp_us = get(payload, 8);
        decoded.ai_inference_id = get(payload, 8);
        decoded.width = static_cast<std::uint16_t>(get(payload, 2));
        decoded.height = static_cast<std::uint16_t>(get(payload, 2));
        decoded.roi_count = *payload++;
        decoded.person_count = *payload++;
        if (decoded.roi_count > decoded.roi.size() || decoded.person_count > decoded.persons.size() ||
            in - payload != 4 * decoded.roi_count + 10 * decoded.person_count) { return false; }
        const auto u16 = [&] { return static_cast<std::uint16_t>(get(payload, 2)); };
        for (unsigned i = 0; i < decoded.roi_count; ++i) { decoded.roi[i] = {u16(), u16()}; }
        for (unsigned i = 0; i < decoded.person_count; ++i)
        {
            decoded.persons[i] = {u16(), u16(), u16(), u16(), u16()};
        }
        found = valid(decoded);
        if (!found) { return false; }
    }
    if (found) { metadata = decoded; }
    return found;
}

} // namespace vision
