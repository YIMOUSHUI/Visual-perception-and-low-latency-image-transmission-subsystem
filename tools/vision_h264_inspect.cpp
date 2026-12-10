
#include "stream/h264_annexb.h"

#include <array>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char* argv[])
{
    if (argc != 2) 
    {
        std::cerr
            << "Usage: vision_h264_inspect <input.h264>\n";
        return 2;
    }

    // 本工具是离线测试工具，允许读取整个文件。
    // 限制128MiB，避免误读取超大录像文件。
    constexpr std::streamoff kMaxFileSize = 128LL * 1024 * 1024;

    std::ifstream input(argv[1],std::ios::binary | std::ios::ate);

    if (!input) 
    {
        std::cerr << "Cannot open H.264 file\n";
        return 1;
    }

    const std::streamoff file_size = input.tellg();

    if (file_size <= 0 || file_size > kMaxFileSize)
    {
        std::cerr
            << "H.264 file must be 1 byte to 128 MiB\n";
        return 1;
    }

    // 1. 读取H.264裸码流
    std::vector<std::uint8_t> bytes(
        static_cast<std::size_t>(file_size)
    );

    input.seekg(0, std::ios::beg);

    if (!input.read(
        reinterpret_cast<char*>(bytes.data()),
        static_cast<std::streamsize>(bytes.size())
    )) {
        std::cerr << "Cannot read full H.264 file\n";
        return 1;
    }

    // 2. 使用自己实现的Annex-B解析器
    std::vector<vision::H264NaluView> nalus;
    std::string error;

    if (!vision::splitAnnexB(bytes.data(), bytes.size(), nalus, error)) 
    {
        std::cerr << "H.264 parse failed: "
                  << error << '\n';
        return 1;
    }

    // 3. 统计NALU类型和大小
    std::array<std::size_t, 32> counts{};
    std::size_t max_nalu_size = 0;

    for (const auto& nalu : nalus) {
        ++counts[nalu.type];

        if (nalu.size > max_nalu_size) {
            max_nalu_size = nalu.size;
        }
    }

    std::cout
        << "NALU total: " << nalus.size() << '\n'
        << "SPS (7): " << counts[7] << '\n'
        << "PPS (8): " << counts[8] << '\n'
        << "IDR slices (5): " << counts[5] << '\n'
        << "Non-IDR slices (1): " << counts[1] << '\n'
        << "SEI (6): " << counts[6] << '\n'
        << "AUD (9): " << counts[9] << '\n'
        << "Largest NALU: " << max_nalu_size
        << " bytes\n";

    // 4. 打印前8个NALU，方便观察顺序
    const std::size_t shown =
        nalus.size() < 8 ? nalus.size() : 8;

    for (std::size_t i = 0; i < shown; ++i) {
        std::cout
            << "NALU[" << i << "] type="
            << static_cast<unsigned>(nalus[i].type)
            << " size=" << nalus[i].size
            << '\n';
    }

    return 0;
}
