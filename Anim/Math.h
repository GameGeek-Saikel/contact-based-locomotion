// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Math.h
 * @brief 动画运行时的最小 Y-up 数学类型：向量、四元数、TRS、平面与 AABB。
 *
 * 该库不依赖 glm / 内核 / 渲染，保证动画运行时可在无引擎的测试与宿主中复用。
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace Cbl::Anim
{
    inline constexpr float Pi{3.14159265358979323846F};

    struct Vec2
    {
        float X{0.0F};
        float Y{0.0F};
    };

    struct Vec3
    {
        float X{0.0F};
        float Y{0.0F};
        float Z{0.0F};
    };

    inline constexpr Vec3 UpAxis{0.0F, 1.0F, 0.0F};

    struct Quat
    {
        float X{0.0F};
        float Y{0.0F};
        float Z{0.0F};
        float W{1.0F};
    };

    struct Transform
    {
        Vec3 Translation{};
        Quat Rotation{};
        Vec3 Scale{1.0F, 1.0F, 1.0F};
    };

    struct Plane
    {
        Vec3 Normal{0.0F, 1.0F, 0.0F};
        float Offset{0.0F};
    };

    struct Aabb
    {
        Vec3 Min{
            std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
        Vec3 Max{std::numeric_limits<float>::lowest(),
                 std::numeric_limits<float>::lowest(),
                 std::numeric_limits<float>::lowest()};
    };

    [[nodiscard]] constexpr float Clamp(float InValue, float InMin, float InMax) noexcept
    {
        return (InValue < InMin) ? InMin : ((InValue > InMax) ? InMax : InValue);
    }

    [[nodiscard]] constexpr float Lerp(float InFrom, float InTo, float InAlpha) noexcept
    {
        return InFrom + ((InTo - InFrom) * InAlpha);
    }

    [[nodiscard]] constexpr Vec2 operator+(const Vec2& InA, const Vec2& InB) noexcept
    {
        return Vec2{InA.X + InB.X, InA.Y + InB.Y};
    }

    [[nodiscard]] constexpr Vec2 operator-(const Vec2& InA, const Vec2& InB) noexcept
    {
        return Vec2{InA.X - InB.X, InA.Y - InB.Y};
    }

    [[nodiscard]] constexpr Vec2 operator*(const Vec2& InValue, float InScale) noexcept
    {
        return Vec2{InValue.X * InScale, InValue.Y * InScale};
    }

    [[nodiscard]] constexpr float Dot(const Vec2& InA, const Vec2& InB) noexcept
    {
        return (InA.X * InB.X) + (InA.Y * InB.Y);
    }

    [[nodiscard]] constexpr float LengthSquared(const Vec2& InValue) noexcept
    {
        return Dot(InValue, InValue);
    }

    [[nodiscard]] inline float Length(const Vec2& InValue) noexcept
    {
        return std::sqrt(LengthSquared(InValue));
    }

    [[nodiscard]] inline Vec2 Normalize(const Vec2& InValue, const Vec2& InFallback = Vec2{0.0F, 0.0F}) noexcept
    {
        const float squared{LengthSquared(InValue)};
        if (!(squared > 0.0F) || !std::isfinite(squared))
        {
            return InFallback;
        }
        return InValue * (1.0F / std::sqrt(squared));
    }

    [[nodiscard]] constexpr Vec3 operator+(const Vec3& InA, const Vec3& InB) noexcept
    {
        return Vec3{InA.X + InB.X, InA.Y + InB.Y, InA.Z + InB.Z};
    }

    [[nodiscard]] constexpr Vec3 operator-(const Vec3& InA, const Vec3& InB) noexcept
    {
        return Vec3{InA.X - InB.X, InA.Y - InB.Y, InA.Z - InB.Z};
    }

    [[nodiscard]] constexpr Vec3 operator-(const Vec3& InValue) noexcept
    {
        return Vec3{-InValue.X, -InValue.Y, -InValue.Z};
    }

    [[nodiscard]] constexpr Vec3 operator*(const Vec3& InValue, float InScale) noexcept
    {
        return Vec3{InValue.X * InScale, InValue.Y * InScale, InValue.Z * InScale};
    }

    [[nodiscard]] constexpr Vec3 operator*(float InScale, const Vec3& InValue) noexcept
    {
        return InValue * InScale;
    }

    [[nodiscard]] constexpr Vec3 operator/(const Vec3& InValue, float InScale) noexcept
    {
        return Vec3{InValue.X / InScale, InValue.Y / InScale, InValue.Z / InScale};
    }

    constexpr Vec3& operator+=(Vec3& InOutA, const Vec3& InB) noexcept
    {
        InOutA.X += InB.X;
        InOutA.Y += InB.Y;
        InOutA.Z += InB.Z;
        return InOutA;
    }

    constexpr Vec3& operator-=(Vec3& InOutA, const Vec3& InB) noexcept
    {
        InOutA.X -= InB.X;
        InOutA.Y -= InB.Y;
        InOutA.Z -= InB.Z;
        return InOutA;
    }

    constexpr Vec3& operator*=(Vec3& InOutValue, float InScale) noexcept
    {
        InOutValue.X *= InScale;
        InOutValue.Y *= InScale;
        InOutValue.Z *= InScale;
        return InOutValue;
    }

    [[nodiscard]] constexpr float Dot(const Vec3& InA, const Vec3& InB) noexcept
    {
        return (InA.X * InB.X) + (InA.Y * InB.Y) + (InA.Z * InB.Z);
    }

    [[nodiscard]] constexpr Vec3 Cross(const Vec3& InA, const Vec3& InB) noexcept
    {
        return Vec3{
            (InA.Y * InB.Z) - (InA.Z * InB.Y), (InA.Z * InB.X) - (InA.X * InB.Z), (InA.X * InB.Y) - (InA.Y * InB.X)};
    }

    [[nodiscard]] constexpr float LengthSquared(const Vec3& InValue) noexcept
    {
        return Dot(InValue, InValue);
    }

    [[nodiscard]] inline float Length(const Vec3& InValue) noexcept
    {
        return std::sqrt(LengthSquared(InValue));
    }

    [[nodiscard]] inline Vec3 Normalize(const Vec3& InValue, const Vec3& InFallback = Vec3{0.0F, 1.0F, 0.0F}) noexcept
    {
        const float squared{LengthSquared(InValue)};
        if (!(squared > 0.0F) || !std::isfinite(squared))
        {
            return InFallback;
        }
        return InValue * (1.0F / std::sqrt(squared));
    }

    [[nodiscard]] inline Vec3 Lerp(const Vec3& InFrom, const Vec3& InTo, float InAlpha) noexcept
    {
        return Vec3{Lerp(InFrom.X, InTo.X, InAlpha), Lerp(InFrom.Y, InTo.Y, InAlpha), Lerp(InFrom.Z, InTo.Z, InAlpha)};
    }

    [[nodiscard]] constexpr float Dot(const Quat& InA, const Quat& InB) noexcept
    {
        return (InA.X * InB.X) + (InA.Y * InB.Y) + (InA.Z * InB.Z) + (InA.W * InB.W);
    }

    [[nodiscard]] constexpr Quat operator+(const Quat& InA, const Quat& InB) noexcept
    {
        return Quat{InA.X + InB.X, InA.Y + InB.Y, InA.Z + InB.Z, InA.W + InB.W};
    }

    [[nodiscard]] constexpr Quat operator*(const Quat& InA, float InScale) noexcept
    {
        return Quat{InA.X * InScale, InA.Y * InScale, InA.Z * InScale, InA.W * InScale};
    }

    [[nodiscard]] constexpr Quat operator-(const Quat& InValue) noexcept
    {
        return Quat{-InValue.X, -InValue.Y, -InValue.Z, -InValue.W};
    }

    [[nodiscard]] constexpr Quat operator*(const Quat& InA, const Quat& InB) noexcept
    {
        return Quat{(InA.W * InB.X) + (InA.X * InB.W) + (InA.Y * InB.Z) - (InA.Z * InB.Y),
                    (InA.W * InB.Y) - (InA.X * InB.Z) + (InA.Y * InB.W) + (InA.Z * InB.X),
                    (InA.W * InB.Z) + (InA.X * InB.Y) - (InA.Y * InB.X) + (InA.Z * InB.W),
                    (InA.W * InB.W) - (InA.X * InB.X) - (InA.Y * InB.Y) - (InA.Z * InB.Z)};
    }

    [[nodiscard]] inline Quat Normalize(const Quat& InValue, const Quat& InFallback = Quat{}) noexcept
    {
        const float squared{Dot(InValue, InValue)};
        if (!(squared > 0.0F) || !std::isfinite(squared))
        {
            return InFallback;
        }
        return InValue * (1.0F / std::sqrt(squared));
    }

    [[nodiscard]] constexpr Quat Conjugate(const Quat& InValue) noexcept
    {
        return Quat{-InValue.X, -InValue.Y, -InValue.Z, InValue.W};
    }

    [[nodiscard]] inline Quat Inverse(const Quat& InValue) noexcept
    {
        const float squared{Dot(InValue, InValue)};
        if (!(squared > 0.0F) || !std::isfinite(squared))
        {
            return Quat{};
        }
        return Conjugate(InValue) * (1.0F / squared);
    }

    [[nodiscard]] inline Quat FromAxisAngle(const Vec3& InAxis, float InRadians) noexcept
    {
        const Vec3 axis{Normalize(InAxis)};
        const float half{0.5F * InRadians};
        const float sine{std::sin(half)};
        return Quat{axis.X * sine, axis.Y * sine, axis.Z * sine, std::cos(half)};
    }

    [[nodiscard]] inline Quat FromToRotation(const Vec3& InFrom, const Vec3& InTo) noexcept
    {
        const Vec3 from{Normalize(InFrom)};
        const Vec3 to{Normalize(InTo)};
        const float cosine{Clamp(Dot(from, to), -1.0F, 1.0F)};
        if (cosine > (1.0F - 1.0e-6F))
        {
            return Quat{};
        }
        if (cosine < (-1.0F + 1.0e-6F))
        {
            Vec3 axis{Cross(from, Vec3{1.0F, 0.0F, 0.0F})};
            if (LengthSquared(axis) < 1.0e-6F)
            {
                axis = Cross(from, Vec3{0.0F, 1.0F, 0.0F});
            }
            return FromAxisAngle(axis, Pi);
        }
        const Vec3 axis{Cross(from, to)};
        const float scale{1.0F / (1.0F + cosine)};
        const Quat result{axis.X * scale, axis.Y * scale, axis.Z * scale, 1.0F};
        return Normalize(result);
    }

    [[nodiscard]] inline Quat Slerp(const Quat& InFrom, const Quat& InTo, float InAlpha) noexcept
    {
        Quat to{InTo};
        float cosine{Dot(InFrom, to)};
        if (cosine < 0.0F)
        {
            to = -to;
            cosine = -cosine;
        }
        if (cosine > 0.9995F)
        {
            return Normalize(Quat{Lerp(InFrom.X, to.X, InAlpha),
                                  Lerp(InFrom.Y, to.Y, InAlpha),
                                  Lerp(InFrom.Z, to.Z, InAlpha),
                                  Lerp(InFrom.W, to.W, InAlpha)});
        }
        const float theta{std::acos(Clamp(cosine, -1.0F, 1.0F))};
        const float sine{std::sin(theta)};
        const float fromWeight{std::sin((1.0F - InAlpha) * theta) / sine};
        const float toWeight{std::sin(InAlpha * theta) / sine};
        return Normalize((InFrom * fromWeight) + (to * toWeight));
    }

    [[nodiscard]] inline Vec3 Rotate(const Quat& InRotation, const Vec3& InValue) noexcept
    {
        const Vec3 axis{InRotation.X, InRotation.Y, InRotation.Z};
        const Vec3 crossValue{Cross(axis, InValue)};
        return InValue + ((crossValue * (2.0F * InRotation.W)) + (Cross(axis, crossValue) * 2.0F));
    }

    [[nodiscard]] inline Transform Compose(const Transform& InParent, const Transform& InChild) noexcept
    {
        return Transform{InParent.Translation + Rotate(InParent.Rotation,
                                                       Vec3{InParent.Scale.X * InChild.Translation.X,
                                                            InParent.Scale.Y * InChild.Translation.Y,
                                                            InParent.Scale.Z * InChild.Translation.Z}),
                         Normalize(InParent.Rotation * InChild.Rotation),
                         Vec3{InParent.Scale.X * InChild.Scale.X,
                              InParent.Scale.Y * InChild.Scale.Y,
                              InParent.Scale.Z * InChild.Scale.Z}};
    }

    [[nodiscard]] inline Vec3 TransformPoint(const Transform& InTransform, const Vec3& InPoint) noexcept
    {
        return InTransform.Translation + Rotate(InTransform.Rotation,
                                                Vec3{InTransform.Scale.X * InPoint.X,
                                                     InTransform.Scale.Y * InPoint.Y,
                                                     InTransform.Scale.Z * InPoint.Z});
    }

    [[nodiscard]] inline Vec3 TransformVector(const Transform& InTransform, const Vec3& InVector) noexcept
    {
        return Rotate(
            InTransform.Rotation,
            Vec3{InTransform.Scale.X * InVector.X, InTransform.Scale.Y * InVector.Y, InTransform.Scale.Z * InVector.Z});
    }

    [[nodiscard]] inline Vec3 ForwardFromYaw(float InYawRadians) noexcept
    {
        return Vec3{std::sin(InYawRadians), 0.0F, std::cos(InYawRadians)};
    }

    [[nodiscard]] inline Vec3 RightFromYaw(float InYawRadians) noexcept
    {
        return Vec3{std::cos(InYawRadians), 0.0F, -std::sin(InYawRadians)};
    }

    [[nodiscard]] inline float YawFromDirection(const Vec3& InDirection) noexcept
    {
        return std::atan2(InDirection.X, InDirection.Z);
    }

    [[nodiscard]] inline Plane MakePlane(const Vec3& InPoint, const Vec3& InNormal) noexcept
    {
        const Vec3 normal{Normalize(InNormal, Vec3{0.0F, 1.0F, 0.0F})};
        return Plane{normal, Dot(normal, InPoint)};
    }

    [[nodiscard]] inline float SignedDistance(const Plane& InPlane, const Vec3& InPoint) noexcept
    {
        return Dot(InPlane.Normal, InPoint) - InPlane.Offset;
    }

    [[nodiscard]] inline Vec3 ProjectOnPlane(const Plane& InPlane, const Vec3& InPoint) noexcept
    {
        return InPoint - (InPlane.Normal * SignedDistance(InPlane, InPoint));
    }

    inline constexpr void Expand(Aabb& InOutBounds, const Vec3& InPoint) noexcept
    {
        InOutBounds.Min.X = (InPoint.X < InOutBounds.Min.X) ? InPoint.X : InOutBounds.Min.X;
        InOutBounds.Min.Y = (InPoint.Y < InOutBounds.Min.Y) ? InPoint.Y : InOutBounds.Min.Y;
        InOutBounds.Min.Z = (InPoint.Z < InOutBounds.Min.Z) ? InPoint.Z : InOutBounds.Min.Z;
        InOutBounds.Max.X = (InPoint.X > InOutBounds.Max.X) ? InPoint.X : InOutBounds.Max.X;
        InOutBounds.Max.Y = (InPoint.Y > InOutBounds.Max.Y) ? InPoint.Y : InOutBounds.Max.Y;
        InOutBounds.Max.Z = (InPoint.Z > InOutBounds.Max.Z) ? InPoint.Z : InOutBounds.Max.Z;
    }

    [[nodiscard]] constexpr float DistanceSquaredToAabb(const Aabb& InBounds, const Vec3& InPoint) noexcept
    {
        float result{0.0F};
        const float dx{(InPoint.X < InBounds.Min.X)
                           ? (InBounds.Min.X - InPoint.X)
                           : ((InPoint.X > InBounds.Max.X) ? (InPoint.X - InBounds.Max.X) : 0.0F)};
        const float dy{(InPoint.Y < InBounds.Min.Y)
                           ? (InBounds.Min.Y - InPoint.Y)
                           : ((InPoint.Y > InBounds.Max.Y) ? (InPoint.Y - InBounds.Max.Y) : 0.0F)};
        const float dz{(InPoint.Z < InBounds.Min.Z)
                           ? (InBounds.Min.Z - InPoint.Z)
                           : ((InPoint.Z > InBounds.Max.Z) ? (InPoint.Z - InBounds.Max.Z) : 0.0F)};
        result = (dx * dx) + (dy * dy) + (dz * dz);
        return result;
    }

    [[nodiscard]] inline bool IsFinite(const Vec3& InValue) noexcept
    {
        return std::isfinite(InValue.X) && std::isfinite(InValue.Y) && std::isfinite(InValue.Z);
    }

    [[nodiscard]] inline bool IsFinite(const Quat& InValue) noexcept
    {
        return std::isfinite(InValue.X) && std::isfinite(InValue.Y) && std::isfinite(InValue.Z) &&
               std::isfinite(InValue.W);
    }

    [[nodiscard]] inline bool IsFinite(const Transform& InValue) noexcept
    {
        return IsFinite(InValue.Translation) && IsFinite(InValue.Rotation) && IsFinite(InValue.Scale);
    }
}  // namespace Cbl::Anim
