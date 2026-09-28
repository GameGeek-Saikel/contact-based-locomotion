// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DebugDraw.h
 * @brief 即时模式调试线绘制器。
 *
 * 每帧累积线段后一次性上传并绘制，供接触探针、骨架、轨迹等可视化使用。
 * 全部图元都归约为线段，因此只需要一份动态顶点缓冲。
 */

#pragma once

#include <Math/Types.h>
#include <Render/Shader.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Debug
{
    /** 调试线段顶点。 */
    struct DebugVertex
    {
        Math::Vec3 Position{};
        Math::Vec3 Color{1.0F, 1.0F, 1.0F};
    };

    static_assert(sizeof(DebugVertex) == 24U, "调试顶点必须紧凑");

    /**
     * 累积式线段绘制器。
     *
     * @note 本类不是线程安全的，只在渲染线程使用。
     */
    class DebugDraw
    {
    public:
        DebugDraw() = default;
        ~DebugDraw();

        DebugDraw(const DebugDraw&) = delete;
        DebugDraw& operator=(const DebugDraw&) = delete;
        DebugDraw(DebugDraw&&) = delete;
        DebugDraw& operator=(DebugDraw&&) = delete;

        /** 编译着色器并创建动态缓冲。 */
        [[nodiscard]] bool Initialize() noexcept;

        /** 开始新一帧，清空已累积的线段。 */
        void BeginFrame() noexcept;

        /** 设置是否参与深度测试；关闭后调试图元始终覆盖在场景之上。 */
        void SetDepthTestEnabled(bool bInEnabled) noexcept;

        /** 追加一条线段。 */
        void AddLine(const Math::Vec3& InFrom, const Math::Vec3& InTo, const Math::Vec3& InColor) noexcept;

        /** 在指定位置画一个三轴十字。 */
        void AddCross(const Math::Vec3& InPosition, float InSize, const Math::Vec3& InColor) noexcept;

        /** 画出某个变换矩阵的局部三轴，用于显示关节朝向。 */
        void AddAxes(const Math::Mat4& InTransform, float InLength) noexcept;

        /** 画一个从 InFrom 指向 InTo 的箭头。 */
        void AddArrow(const Math::Vec3& InFrom,
                      const Math::Vec3& InTo,
                      const Math::Vec3& InColor,
                      float InHeadSize) noexcept;

        /** 上传并绘制本帧累积的全部线段。 */
        void Submit(const Math::Mat4& InViewProjection) noexcept;

        /** @return 本帧已累积的顶点数。 */
        [[nodiscard]] size_t GetVertexCount() const noexcept;

    private:
        static constexpr uint32_t AttributePosition{0};
        static constexpr uint32_t AttributeColor{1};

        Render::Shader Program;
        uint32_t VertexArray{0};
        uint32_t VertexBuffer{0};
        size_t BufferCapacity{0};
        bool bDepthTestEnabled{true};
        std::vector<DebugVertex> Vertices;
    };
}  // namespace Cbl::Demo::Debug
