
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vision 
{
    struct H264Bytes
    {
        const std::uint8_t* data = nullptr;
        std::size_t size = 0;
    };

    // Write each source byte once, preserving any encoder-supplied prefix NALs.
    bool writeH264AccessUnit(H264Bytes headers, H264Bytes sei, H264Bytes picture,
                            std::vector<std::uint8_t>& output);

    // 一个NALU的数据视图。
    // data指向NAL Header，不包含00 00 01起始码。
    // 这里只借用原始内存，不复制数据。
    struct H264NaluView
    {
        const std::uint8_t* data = nullptr;
        std::size_t size = 0;
        std::uint8_t type = 0;
    };

    // 从完整Annex-B数据中分离NALU。
    // 返回的视图只能在原始bytes有效期间使用。
    // 解析失败返回false，并将原因写入error。
    bool splitAnnexB(
        const std::uint8_t* bytes,
        std::size_t length,
        std::vector<H264NaluView>& nalus,
        std::string& error
    );

    bool splitAnnexB(const std::uint8_t* bytes, std::size_t length,
                     H264NaluView* nalus, std::size_t capacity,
                     std::size_t& count, std::string& error);

} // namespace vision
