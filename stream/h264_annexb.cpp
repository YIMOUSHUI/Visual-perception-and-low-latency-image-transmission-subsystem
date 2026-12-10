
#include "stream/h264_annexb.h"

namespace vision 
{
    namespace 
    {
        // 起始码位置和长度。
        // Annex-B允许3字节和4字节起始码。
        struct StartCode 
        {
            std::size_t offset = 0;
            std::size_t length = 0;
            bool found = false;
        };

        // 从指定位置开始寻找下一个Annex-B起始码。
        StartCode findStartCode(const std::uint8_t* bytes,std::size_t length,std::size_t from)
        {
            for (std::size_t i = from; i + 2 < length; ++i) 
            {
                if (bytes[i] != 0 || bytes[i + 1] != 0)
                {
                    continue;
                }

                // 优先识别4字节起始码
                if (i + 3 < length && bytes[i + 2] == 0 &&bytes[i + 3] == 1) 
                {
                    return {i, 4, true};
                }

                // 再识别3字节起始码
                if (bytes[i + 2] == 1) 
                {
                    return {i, 3, true};
                }
            }

            return {};
        }

    template<typename Append>
    bool scanAnnexB(const std::uint8_t* bytes, std::size_t length, Append append, std::string& error)
    {
        error.clear();

        // 1. 检查输入数据
        if (bytes == nullptr || length < 4) 
        {
            error = "Empty or too short H.264 input";
            return false;
        }

        // 2. 查找第一个NALU起始码
        StartCode current = findStartCode(bytes, length, 0);

        if (!current.found) 
        {
            error = "Annex-B start code not found";
            return false;
        }

        // 起始码前允许出现零填充，不允许未知数据。
        for (std::size_t i = 0; i < current.offset; ++i) 
        {
            if (bytes[i] != 0) 
            {
                error = "Unexpected bytes before first start code";
                return false;
            }
        }

        // 3. 逐个分离NALU
        do 
        {
            // 当前NALU的数据从起始码后面开始
            const std::size_t begin = current.offset + current.length;

            // 下一个起始码就是当前NALU的结束边界
            const StartCode next = findStartCode(bytes, length, begin);

            std::size_t end = next.found ? next.offset : length;

            // 去掉Annex-B尾部可能存在的零填充
            while (end > begin && bytes[end - 1] == 0) 
            {
                --end;
            }

            if (end == begin) 
            {
                error = "Empty NAL unit";
                return false;
            }

            // 4. 读取NAL Header
            const std::uint8_t header = bytes[begin];

            // NAL Header低5位表示类型
            const std::uint8_t type = header & 0x1F;

            // forbidden_zero_bit必须为0。
            // 本模块仅处理H.264基本NALU类型1~23。
            if ((header & 0x80) != 0 ||type == 0 ||type > 23)
            {
                error = "Invalid or unsupported NAL unit header";
                return false;
            }

            // 5. 保存NALU视图，不复制压缩数据
            if (!append(H264NaluView{bytes + begin, end - begin, type}))
            {
                error = "Too many NAL units in access unit";
                return false;
            }

            current = next;

        } 
        while (current.found);

        return true;
    }
    } // namespace

    bool writeH264AccessUnit(H264Bytes headers, H264Bytes sei, H264Bytes picture,
                            std::vector<std::uint8_t>& output)
    {
        if (!picture.data || !picture.size || (headers.size && !headers.data) || (sei.size && !sei.data) ||
            picture.size > output.max_size() || sei.size > output.max_size() - picture.size ||
            headers.size > output.max_size() - picture.size - sei.size) { return false; }
        std::size_t vcl = 0;
        std::size_t aud_end = 0;
        if (sei.size)
        {
            auto nal = findStartCode(picture.data, picture.size, 0);
            const bool leading_aud = nal.found && nal.offset + nal.length < picture.size &&
                (picture.data[nal.offset + nal.length] & 31) == 9;
            for (;;)
            {
                if (!nal.found || nal.offset + nal.length >= picture.size) { return false; }
                const auto type = picture.data[nal.offset + nal.length] & 31;
                if (type >= 1 && type <= 5)
                {
                    vcl = nal.offset;
                    break;
                }
                nal = findStartCode(picture.data, picture.size, nal.offset + nal.length + 1);
                if (leading_aud && aud_end == 0 && nal.found) { aud_end = nal.offset; }
            }
        }
        output.clear();
        output.reserve(headers.size + sei.size + picture.size);
        const auto append = [&](const std::uint8_t* data, std::size_t size)
        {
            if (size) { output.insert(output.end(), data, data + size); }
        };
        append(picture.data, aud_end);
        append(headers.data, headers.size);
        append(picture.data + aud_end, vcl - aud_end);
        append(sei.data, sei.size);
        append(picture.data + vcl, picture.size - vcl);
        return true;
    }

    bool splitAnnexB(const std::uint8_t* bytes, std::size_t length,
                     std::vector<H264NaluView>& nalus, std::string& error)
    {
        nalus.clear();
        const bool ok = scanAnnexB(bytes, length, [&](H264NaluView nalu)
        {
            nalus.push_back(nalu);
            return true;
        }, error);
        if (!ok) { nalus.clear(); }
        return ok;
    }

    bool splitAnnexB(const std::uint8_t* bytes, std::size_t length,
                     H264NaluView* nalus, std::size_t capacity,
                     std::size_t& count, std::string& error)
    {
        count = 0;
        const bool ok = scanAnnexB(bytes, length, [&](H264NaluView nalu)
        {
            if (count == capacity) { return false; }
            nalus[count++] = nalu;
            return true;
        }, error);
        if (!ok) { count = 0; }
        return ok;
    }

} // namespace vision
