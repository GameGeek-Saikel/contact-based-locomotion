// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DebugDraw.cpp
 * @brief 即时模式调试线绘制器的实现。
 */

#include <Debug/DebugDraw.h>

#include <glad/glad.h>
#include <Shaders/DebugShader.h>

#include <cstddef>

namespace
{
    namespace Math = Cbl::Demo::Math;

    using DebugVertex = Cbl::Demo::Debug::DebugVertex;

    constexpr int32_t VertexStride{static_cast<int32_t>(sizeof(DebugVertex))};
    constexpr uint32_t ColorOffset{static_cast<uint32_t>(offsetof(DebugVertex, Color))};

    /** 由法线构造一组正交基。 */
    void BuildBasis(const Math::Vec3& InNormal, Math::Vec3& OutTangent, Math::Vec3& OutBitangent) noexcept
    {
        const Math::Vec3 Normal{Math::SafeNormalize(InNormal)};
        const Math::Vec3 Reference{(std::fabs(Normal.y) < 0.9F) ? Math::Vec3{0.0F, 1.0F, 0.0F}
                                                                : Math::Vec3{1.0F, 0.0F, 0.0F}};

        OutTangent = Math::SafeNormalize(glm::cross(Reference, Normal));
        OutBitangent = glm::cross(Normal, OutTangent);
    }
}  // namespace

namespace Cbl::Demo::Debug
{

    DebugDraw::~DebugDraw()
    {
        if (VertexBuffer != 0)
        {
            glDeleteBuffers(1, &VertexBuffer);
        }

        if (VertexArray != 0)
        {
            glDeleteVertexArrays(1, &VertexArray);
        }
    }

    bool DebugDraw::Initialize() noexcept
    {
        if (!Program.Build(Shaders::DebugVertexSource, Shaders::DebugFragmentSource))
        {
            return false;
        }

        glGenVertexArrays(1, &VertexArray);
        glBindVertexArray(VertexArray);

        glGenBuffers(1, &VertexBuffer);
        glBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);

        glEnableVertexAttribArray(AttributePosition);
        glVertexAttribPointer(AttributePosition, 3, GL_FLOAT, GL_FALSE, VertexStride, nullptr);

        glEnableVertexAttribArray(AttributeColor);
        glVertexAttribPointer(AttributeColor,
                              3,
                              GL_FLOAT,
                              GL_FALSE,
                              VertexStride,
                              reinterpret_cast<const void*>(static_cast<uintptr_t>(ColorOffset)));

        glBindVertexArray(0);
        return true;
    }

    void DebugDraw::BeginFrame() noexcept
    {
        Vertices.clear();
    }

    void DebugDraw::SetDepthTestEnabled(bool bInEnabled) noexcept
    {
        bDepthTestEnabled = bInEnabled;
    }

    void DebugDraw::AddLine(const Math::Vec3& InFrom, const Math::Vec3& InTo, const Math::Vec3& InColor) noexcept
    {
        Vertices.push_back(DebugVertex{InFrom, InColor});
        Vertices.push_back(DebugVertex{InTo, InColor});
    }

    void DebugDraw::AddCross(const Math::Vec3& InPosition, float InSize, const Math::Vec3& InColor) noexcept
    {
        const Math::Vec3 ExtentX{InSize, 0.0F, 0.0F};
        const Math::Vec3 ExtentY{0.0F, InSize, 0.0F};
        const Math::Vec3 ExtentZ{0.0F, 0.0F, InSize};

        AddLine(InPosition - ExtentX, InPosition + ExtentX, InColor);
        AddLine(InPosition - ExtentY, InPosition + ExtentY, InColor);
        AddLine(InPosition - ExtentZ, InPosition + ExtentZ, InColor);
    }

    void DebugDraw::AddAxes(const Math::Mat4& InTransform, float InLength) noexcept
    {
        // glm 为列主序：第 3 列是平移，第 0/1/2 列是三个基向量。
        const Math::Vec3 Origin{InTransform[3]};

        const Math::Vec3 AxisX{InTransform[0]};
        const Math::Vec3 AxisY{InTransform[1]};
        const Math::Vec3 AxisZ{InTransform[2]};

        AddLine(Origin, Origin + (Math::SafeNormalize(AxisX) * InLength), {0.90F, 0.25F, 0.25F});
        AddLine(Origin, Origin + (Math::SafeNormalize(AxisY) * InLength), {0.25F, 0.90F, 0.25F});
        AddLine(Origin, Origin + (Math::SafeNormalize(AxisZ) * InLength), {0.30F, 0.45F, 0.95F});
    }

    void DebugDraw::AddArrow(const Math::Vec3& InFrom,
                             const Math::Vec3& InTo,
                             const Math::Vec3& InColor,
                             float InHeadSize) noexcept
    {
        AddLine(InFrom, InTo, InColor);

        const Math::Vec3 Direction{Math::SafeNormalize(InTo - InFrom)};
        Math::Vec3 Tangent{};
        Math::Vec3 Bitangent{};
        BuildBasis(Direction, Tangent, Bitangent);

        const Math::Vec3 Base{InTo - (Direction * InHeadSize)};
        AddLine(InTo, Base + (Tangent * (InHeadSize * 0.5F)), InColor);
        AddLine(InTo, Base - (Tangent * (InHeadSize * 0.5F)), InColor);
        AddLine(InTo, Base + (Bitangent * (InHeadSize * 0.5F)), InColor);
        AddLine(InTo, Base - (Bitangent * (InHeadSize * 0.5F)), InColor);
    }

    void DebugDraw::Submit(const Math::Mat4& InViewProjection) noexcept
    {
        if (Vertices.empty() || (VertexArray == 0))
        {
            return;
        }

        const size_t RequiredBytes{Vertices.size() * sizeof(DebugVertex)};

        glBindVertexArray(VertexArray);
        glBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);

        // 缓冲增长时重新分配，否则原地覆盖以避免同步等待。
        if (RequiredBytes > BufferCapacity)
        {
            glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(RequiredBytes), Vertices.data(), GL_DYNAMIC_DRAW);
            BufferCapacity = RequiredBytes;
        }
        else
        {
            glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(RequiredBytes), Vertices.data());
        }

        if (bDepthTestEnabled)
        {
            glEnable(GL_DEPTH_TEST);
        }
        else
        {
            glDisable(GL_DEPTH_TEST);
        }

        Program.Use();
        Program.SetMatrix4("ViewProjection", InViewProjection);

        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(Vertices.size()));

        glBindVertexArray(0);
        glEnable(GL_DEPTH_TEST);
    }

    size_t DebugDraw::GetVertexCount() const noexcept
    {
        return Vertices.size();
    }
}  // namespace Cbl::Demo::Debug
