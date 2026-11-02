// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file VertexLayout.h
 * @brief 顶点属性布局描述。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace Cbl::Demo::Render
{
    struct VertexAttribute
    {
        // 着色器中 layout(location = ...) 的编号。
        uint32_t Index{0};

        // 分量个数（1–4）。
        int32_t ComponentCount{0};

        uint32_t ByteOffset{0};
    };

    struct VertexLayout
    {
        int32_t Stride{0};

        // 属性数组；生命周期须覆盖使用期间。
        const VertexAttribute* Attributes{nullptr};

        size_t AttributeCount{0};
    };
}  // namespace Cbl::Demo::Render
