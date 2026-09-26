// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file VertexLayout.h
 * @brief 顶点属性布局描述。
 *
 * 这里是纯描述数据，不依赖任何图形 API；把布局与顶点结构体放在一起，
 * 可以让 VAO 设置逻辑在 Mesh 中只写一次。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace Cbl::Demo::Render
{
    /** 单个顶点属性的位置、分量数与字节偏移。 */
    struct VertexAttribute
    {
        // 着色器中 layout(location = ...) 的编号。
        uint32_t Index{0};

        // 分量个数（1–4）。
        int32_t ComponentCount{0};

        // 相对顶点起始的字节偏移。
        uint32_t ByteOffset{0};
    };

    /** 顶点格式描述：步长与属性表。 */
    struct VertexLayout
    {
        // 单个顶点的字节大小。
        int32_t Stride{0};

        // 属性数组；生命周期须覆盖使用期间。
        const VertexAttribute* Attributes{nullptr};

        // 属性个数。
        size_t AttributeCount{0};
    };
}  // namespace Cbl::Demo::Render
