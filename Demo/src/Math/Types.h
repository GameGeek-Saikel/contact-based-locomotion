// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Types.h
 * @brief 向量、四元数与矩阵类型。
 *
 * 数学实现使用 glm（MIT，header-only）。按手册 415–438 行的「第三方库封装」要求，
 * 这里把 glm 包在 Cbl::Demo::Math 之后：其余代码只见到本命名空间的类型别名与
 * 少数守卫函数，不直接依赖 glm 的拼写，也不用 using 指令（手册 452 行禁止）。
 */

#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtx/matrix_decompose.hpp>

#include <cstddef>
#include <type_traits>

namespace Cbl::Demo::Math
{
    using Vec3 = glm::vec3;
    using Vec4 = glm::vec4;
    using Mat4 = glm::mat4;
    using Quat = glm::quat;

    static_assert(sizeof(Vec3) == 12U, "Vec3 必须紧凑，避免隐式填充");
    static_assert(sizeof(Vec4) == 16U, "Vec4 必须紧凑");
    static_assert(sizeof(Mat4) == 64U, "Mat4 必须为 64 字节");
    static_assert(sizeof(Quat) == 16U, "Quat 必须紧凑");
    static_assert(std::is_trivially_copyable_v<Vec3>, "Vec3 必须可平凡复制以支持批量上传");
    static_assert(std::is_trivially_copyable_v<Mat4>, "Mat4 必须可平凡复制以支持批量上传");

    /** @return 单位矩阵。 */
    [[nodiscard]] inline Mat4 Identity() noexcept
    {
        return Mat4{1.0F};
    }

    /** @return 模长平方，避免开方。 */
    [[nodiscard]] inline float LengthSquared(const Vec3& InValue) noexcept
    {
        return glm::dot(InValue, InValue);
    }

    /** 归一化；模长退化时返回回退方向，不产生 NaN。 */
    [[nodiscard]] inline Vec3 SafeNormalize(const Vec3& InValue,
                                            const Vec3& InFallback = Vec3{0.0F, 1.0F, 0.0F}) noexcept
    {
        const float SquaredLength{glm::dot(InValue, InValue)};
        if (!(SquaredLength > 0.0F))
        {
            return InFallback;
        }
        return InValue * glm::inversesqrt(SquaredLength);
    }

    /** 归一化四元数；退化时返回单位四元数。 */
    [[nodiscard]] inline Quat SafeNormalize(const Quat& InValue) noexcept
    {
        const float SquaredLength{glm::dot(InValue, InValue)};
        if (!(SquaredLength > 0.0F))
        {
            return Quat{1.0F, 0.0F, 0.0F, 0.0F};
        }
        return InValue * glm::inversesqrt(SquaredLength);
    }

    /**
     * 由 glTF 的分量次序 (x, y, z, w) 构造四元数。
     *
     * glm 的构造函数参数次序是 (w, x, y, z)，与 glTF 相反；直接传会静默错位，
     * 因此统一走这个具名入口。
     */
    [[nodiscard]] inline Quat FromXyzw(float InX, float InY, float InZ, float InW) noexcept
    {
        return Quat{InW, InX, InY, InZ};
    }

    /** 球面线性插值；点积为负时取反，保证走短弧。 */
    [[nodiscard]] inline Quat SafeSlerp(const Quat& InFrom, const Quat& InTo, float InAlpha) noexcept
    {
        Quat End{InTo};
        if (glm::dot(InFrom, End) < 0.0F)
        {
            End = -End;
        }
        return glm::normalize(glm::slerp(InFrom, End, InAlpha));
    }

    /** 由平移、旋转与缩放合成变换矩阵。 */
    [[nodiscard]] inline Mat4 ComposeTrs(const Vec3& InTranslation,
                                         const Quat& InRotation,
                                         const Vec3& InScale) noexcept
    {
        return glm::translate(Mat4{1.0F}, InTranslation) * glm::mat4_cast(SafeNormalize(InRotation)) *
               glm::scale(Mat4{1.0F}, InScale);
    }

    /**
     * 把仿射矩阵分解为平移、旋转与缩放。
     *
     * @param InMatrix       待分解矩阵。
     * @param OutTranslation 平移分量。
     * @param OutRotation    旋转分量。
     * @param OutScale       缩放分量。
     * @return 分解成功返回 true；矩阵退化时返回 false 且不修改输出。
     */
    [[nodiscard]] inline bool DecomposeTrs(const Mat4& InMatrix,
                                           Vec3& OutTranslation,
                                           Quat& OutRotation,
                                           Vec3& OutScale) noexcept
    {
        Vec3 Skew{0.0F};
        Vec4 Perspective{0.0F};
        return glm::decompose(InMatrix, OutScale, OutRotation, OutTranslation, Skew, Perspective);
    }
}  // namespace Cbl::Demo::Math
