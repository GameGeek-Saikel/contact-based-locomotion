// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file ImageWriter.cpp
// @brief PNG 写出器的实现。

#include <Render/ImageWriter.h>

#include <cstdio>

namespace Cbl::Demo::Render
{
namespace
{
constexpr uint32_t DeflateStoredBlockMax{65535};

/// 逐位计算 CRC-32（PNG 使用反射多项式 0xEDB88320）。
uint32_t ComputeCrc32(const uint8_t* InData, size_t InLength) noexcept
{
    uint32_t Crc{0xFFFFFFFFU};
    for (size_t Index{0}; Index < InLength; ++Index)
    {
        Crc ^= InData[Index];
        for (int32_t Bit{0}; Bit < 8; ++Bit)
        {
            Crc = (Crc >> 1) ^ (0xEDB88320U & (~((Crc & 1U) - 1U)));
        }
    }
    return Crc ^ 0xFFFFFFFFU;
}

/// 计算 zlib 所需的 Adler-32 校验和。
uint32_t ComputeAdler32(const uint8_t* InData, size_t InLength) noexcept
{
    uint32_t Low{1};
    uint32_t High{0};
    for (size_t Index{0}; Index < InLength; ++Index)
    {
        Low = (Low + InData[Index]) % 65521U;
        High = (High + Low) % 65521U;
    }
    return (High << 16) | Low;
}

void AppendBigEndian32(std::vector<uint8_t>& InOutBytes, uint32_t InValue)
{
    InOutBytes.push_back(static_cast<uint8_t>((InValue >> 24) & 0xFFU));
    InOutBytes.push_back(static_cast<uint8_t>((InValue >> 16) & 0xFFU));
    InOutBytes.push_back(static_cast<uint8_t>((InValue >> 8) & 0xFFU));
    InOutBytes.push_back(static_cast<uint8_t>(InValue & 0xFFU));
}

/// 追加一个 PNG 块：长度 + 类型 + 数据 + CRC。
void AppendChunk(std::vector<uint8_t>& InOutBytes, const char* InType, const std::vector<uint8_t>& InData)
{
    AppendBigEndian32(InOutBytes, static_cast<uint32_t>(InData.size()));

    const size_t TypeStart{InOutBytes.size()};
    for (int32_t Index{0}; Index < 4; ++Index)
    {
        InOutBytes.push_back(static_cast<uint8_t>(InType[Index]));
    }
    InOutBytes.insert(InOutBytes.end(), InData.begin(), InData.end());

    const uint32_t Crc{ComputeCrc32(InOutBytes.data() + TypeStart, 4U + InData.size())};
    AppendBigEndian32(InOutBytes, Crc);
}

/// 把原始字节包装成 zlib 流，全部使用 stored 块。
std::vector<uint8_t> WrapZlibStored(const std::vector<uint8_t>& InRaw)
{
    std::vector<uint8_t> Stream;
    Stream.reserve(InRaw.size() + (InRaw.size() / DeflateStoredBlockMax + 1) * 5 + 6);

    Stream.push_back(0x78U);
    Stream.push_back(0x01U);

    size_t Offset{0};
    while (Offset < InRaw.size())
    {
        const size_t Remaining{InRaw.size() - Offset};
        const size_t BlockSize{Remaining < DeflateStoredBlockMax ? Remaining : DeflateStoredBlockMax};
        const bool bIsFinal{(Offset + BlockSize) >= InRaw.size()};

        Stream.push_back(bIsFinal ? 0x01U : 0x00U);

        const uint16_t Length{static_cast<uint16_t>(BlockSize)};
        const uint16_t InvertedLength{static_cast<uint16_t>(~Length)};
        Stream.push_back(static_cast<uint8_t>(Length & 0xFFU));
        Stream.push_back(static_cast<uint8_t>((Length >> 8) & 0xFFU));
        Stream.push_back(static_cast<uint8_t>(InvertedLength & 0xFFU));
        Stream.push_back(static_cast<uint8_t>((InvertedLength >> 8) & 0xFFU));

        Stream.insert(Stream.end(), InRaw.begin() + static_cast<ptrdiff_t>(Offset), InRaw.begin() + static_cast<ptrdiff_t>(Offset + BlockSize));
        Offset += BlockSize;
    }

    if (InRaw.empty())
    {
        Stream.push_back(0x01U);
        Stream.push_back(0x00U);
        Stream.push_back(0x00U);
        Stream.push_back(0xFFU);
        Stream.push_back(0xFFU);
    }

    AppendBigEndian32(Stream, ComputeAdler32(InRaw.data(), InRaw.size()));
    return Stream;
}
}  // namespace

bool WritePngRgb(const char* InFilePath, int32_t InWidth, int32_t InHeight, const std::vector<uint8_t>& InPixels) noexcept
{
    if ((InFilePath == nullptr) || (InWidth <= 0) || (InHeight <= 0))
    {
        std::fprintf(stderr, "WritePngRgb 收到非法参数。\n");
        return false;
    }

    const size_t ExpectedBytes{static_cast<size_t>(InWidth) * static_cast<size_t>(InHeight) * 3U};
    if (InPixels.size() < ExpectedBytes)
    {
        std::fprintf(stderr, "WritePngRgb 像素数据不足：需要 %zu 字节，实际 %zu 字节。\n", ExpectedBytes, InPixels.size());
        return false;
    }

    // 逐扫描线加滤波字节 0（None），组成 PNG 的原始图像数据。
    std::vector<uint8_t> RawImage;
    RawImage.reserve(ExpectedBytes + static_cast<size_t>(InHeight));
    for (int32_t Row{0}; Row < InHeight; ++Row)
    {
        RawImage.push_back(0U);
        const size_t RowOffset{static_cast<size_t>(Row) * static_cast<size_t>(InWidth) * 3U};
        RawImage.insert(
            RawImage.end(),
            InPixels.begin() + static_cast<ptrdiff_t>(RowOffset),
            InPixels.begin() + static_cast<ptrdiff_t>(RowOffset + (static_cast<size_t>(InWidth) * 3U)));
    }

    std::vector<uint8_t> Png;
    const uint8_t Signature[8]{0x89U, 0x50U, 0x4EU, 0x47U, 0x0DU, 0x0AU, 0x1AU, 0x0AU};
    Png.insert(Png.end(), Signature, Signature + 8);

    std::vector<uint8_t> Header;
    AppendBigEndian32(Header, static_cast<uint32_t>(InWidth));
    AppendBigEndian32(Header, static_cast<uint32_t>(InHeight));
    Header.push_back(8U);  // 位深
    Header.push_back(2U);  // 颜色类型：真彩色 RGB
    Header.push_back(0U);  // 压缩方法
    Header.push_back(0U);  // 滤波方法
    Header.push_back(0U);  // 逐行扫描
    AppendChunk(Png, "IHDR", Header);

    AppendChunk(Png, "IDAT", WrapZlibStored(RawImage));
    AppendChunk(Png, "IEND", {});

    std::FILE* File{std::fopen(InFilePath, "wb")};
    if (File == nullptr)
    {
        std::fprintf(stderr, "无法写入 PNG 文件: %s\n", InFilePath);
        return false;
    }

    const size_t Written{std::fwrite(Png.data(), 1U, Png.size(), File)};
    std::fclose(File);

    if (Written != Png.size())
    {
        std::fprintf(stderr, "PNG 写入不完整: %s\n", InFilePath);
        return false;
    }

    std::printf("已写出截图: %s (%dx%d)\n", InFilePath, InWidth, InHeight);
    return true;
}
}  // namespace Cbl::Demo::Render
