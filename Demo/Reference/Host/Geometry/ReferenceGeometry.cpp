// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceGeometry.cpp
 * @brief 参考几何适配器的实现：解析球扫掠、保守三角回退、探测批 → 快照与支撑上下文。
 *
 * 全部查询是纯函数：不分配、不抛异常、不读写全局量、不用超越函数。中间量用 @c double，但运算
 * 顺序在源码里固定，因此同一机器上同一输入逐位相同；进入内核边界的量一律经内核的量化函数。
 */

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Host::Geometry
{
    namespace
    {
        /** 内核系三分量（米）。 */
        struct Vec3d
        {
            double X{0.0};
            double Y{0.0};
            double Z{0.0};
        };

        /** 判定「接近零」的绝对阈值。 */
        constexpr double GeometryEpsilon{1.0e-12};

        /** 球对 AABB 的角点精化采样数。 */
        constexpr std::uint32_t AabbRefineSteps{32U};

        /** 三角回退的二分迭代数。 */
        constexpr std::uint32_t TriangleBisectionSteps{24U};

        /** @return 原始定标长度（1/2^24 m）对应的米。 */
        [[nodiscard]] double Meters(std::int64_t InRaw) noexcept
        {
            return static_cast<double>(InRaw) * Contacts::PenetrationQuantum;
        }

        /** @return 原始定标表面速度（1/2^16 m/s）对应的 m/s。 */
        [[nodiscard]] double MetersPerSecond(std::int32_t InRaw) noexcept
        {
            return static_cast<double>(InRaw) * Contacts::SurfaceVelocityQuantum;
        }

        [[nodiscard]] Vec3d ToVec(const KernelRaw3& InRaw) noexcept
        {
            return Vec3d{Meters(InRaw.X), Meters(InRaw.Y), Meters(InRaw.Z)};
        }

        /**
         * @brief 胶囊轴线上第 @p InSample 个采样点（含两端，共 @ref CapsuleSampleCount 个）。
         *
         * 插值**全程整数**：@c A + (B − A)·i / (N − 1)。用整数而不是先换成米再插值，是因为三种
         * 坐标约定换算出的 A / B 是逐位相同的内核系整数，整数插值保留这份逐位一致；换成
         * @c double 再量化回来会引入与约定实现无关的舍入差。
         *
         * @param InA 轴线端点 A，1/2^24 m。
         * @param InB 轴线端点 B，1/2^24 m。
         * @param InSample 采样序号，取值 [0, @ref CapsuleSampleCount − 1]。
         * @return 采样点，1/2^24 m。
         */
        [[nodiscard]] KernelRaw3 CapsuleAxisSample(const KernelRaw3& InA,
                                                   const KernelRaw3& InB,
                                                   std::uint32_t InSample) noexcept
        {
            constexpr std::int64_t divisor{static_cast<std::int64_t>(CapsuleSampleCount) - 1};
            const std::int64_t numerator{static_cast<std::int64_t>(InSample)};
            KernelRaw3 point{};
            point.X = InA.X + (((InB.X - InA.X) * numerator) / divisor);
            point.Y = InA.Y + (((InB.Y - InA.Y) * numerator) / divisor);
            point.Z = InA.Z + (((InB.Z - InA.Z) * numerator) / divisor);
            return point;
        }

        [[nodiscard]] Vec3d MakeVec(double InX, double InY, double InZ) noexcept
        {
            return Vec3d{InX, InY, InZ};
        }

        [[nodiscard]] Vec3d Add(const Vec3d& InLeft, const Vec3d& InRight) noexcept
        {
            return MakeVec(InLeft.X + InRight.X, InLeft.Y + InRight.Y, InLeft.Z + InRight.Z);
        }

        [[nodiscard]] Vec3d Sub(const Vec3d& InLeft, const Vec3d& InRight) noexcept
        {
            return MakeVec(InLeft.X - InRight.X, InLeft.Y - InRight.Y, InLeft.Z - InRight.Z);
        }

        [[nodiscard]] Vec3d Scale(const Vec3d& InValue, double InFactor) noexcept
        {
            return MakeVec(InValue.X * InFactor, InValue.Y * InFactor, InValue.Z * InFactor);
        }

        [[nodiscard]] double Dot(const Vec3d& InLeft, const Vec3d& InRight) noexcept
        {
            return (InLeft.X * InRight.X) + (InLeft.Y * InRight.Y) + (InLeft.Z * InRight.Z);
        }

        [[nodiscard]] Vec3d Cross(const Vec3d& InLeft, const Vec3d& InRight) noexcept
        {
            return MakeVec((InLeft.Y * InRight.Z) - (InLeft.Z * InRight.Y),
                           (InLeft.Z * InRight.X) - (InLeft.X * InRight.Z),
                           (InLeft.X * InRight.Y) - (InLeft.Y * InRight.X));
        }

        [[nodiscard]] double LengthSquared(const Vec3d& InValue) noexcept
        {
            return Dot(InValue, InValue);
        }

        /** @return 单位化向量；退化时返回零向量。 */
        [[nodiscard]] Vec3d Normalize(const Vec3d& InValue) noexcept
        {
            const double SquaredLength{LengthSquared(InValue)};
            if (!(SquaredLength > GeometryEpsilon))
            {
                return Vec3d{};
            }
            return Scale(InValue, 1.0 / std::sqrt(SquaredLength));
        }

        [[nodiscard]] double ClampDouble(double InValue, double InLow, double InHigh) noexcept
        {
            if (InValue < InLow)
            {
                return InLow;
            }
            return InValue > InHigh ? InHigh : InValue;
        }

        /**
         * @brief 查询粗筛用的世界轴对齐盒（米）。
         *
         * 它不是查询结果的一部分，只用来在进入精确几何之前排除明显不相交的图元。
         * 边界留 @ref BroadphasePadding，保证只会多算、不会漏算。
         */
        struct Aabb3
        {
            Vec3d Min{};
            Vec3d Max{};
        };

        /** 粗筛的保守膨胀量，单位 m；远大于 double 在这些坐标量级上的舍入误差。 */
        constexpr double BroadphasePadding{1.0e-9};

        [[nodiscard]] Aabb3 MakeAabb(const Vec3d& InMin, const Vec3d& InMax) noexcept
        {
            return Aabb3{InMin, InMax};
        }

        /** @return 轴对齐盒的世界 AABB。 */
        [[nodiscard]] Aabb3 BoxAabb(const RefBox& InBox) noexcept
        {
            return MakeAabb(ToVec(InBox.Min), ToVec(InBox.Max));
        }

        /** @return 三个值的最小值。 */
        [[nodiscard]] double Min3(double InA, double InB, double InC) noexcept
        {
            const double minimum{InA < InB ? InA : InB};
            return minimum < InC ? minimum : InC;
        }

        /** @return 三个值的最大值。 */
        [[nodiscard]] double Max3(double InA, double InB, double InC) noexcept
        {
            const double maximum{InA > InB ? InA : InB};
            return maximum > InC ? maximum : InC;
        }

        /** @return 三角形的世界 AABB（装配期预存，查询只做 6 次定点换算）。 */
        [[nodiscard]] Aabb3 TriangleAabb(const ReferenceWorld& InWorld, std::uint32_t InIndex) noexcept
        {
            const KernelRaw3& minimum{InWorld.TriangleMin[InIndex]};
            const KernelRaw3& maximum{InWorld.TriangleMax[InIndex]};
            return MakeAabb(MakeVec(Meters(minimum.X), Meters(minimum.Y), Meters(minimum.Z)),
                            MakeVec(Meters(maximum.X), Meters(maximum.Y), Meters(maximum.Z)));
        }

        /** @return 球从 @p InFrom 扫到 @p InTo 的保守世界 AABB（含半径与粗筛余量）。 */
        [[nodiscard]] Aabb3 SweptSphereAabb(const Vec3d& InFrom, const Vec3d& InTo, double InRadius) noexcept
        {
            const double padding{InRadius + BroadphasePadding};
            return MakeAabb(MakeVec((InFrom.X < InTo.X ? InFrom.X : InTo.X) - padding,
                                    (InFrom.Y < InTo.Y ? InFrom.Y : InTo.Y) - padding,
                                    (InFrom.Z < InTo.Z ? InFrom.Z : InTo.Z) - padding),
                            MakeVec((InFrom.X > InTo.X ? InFrom.X : InTo.X) + padding,
                                    (InFrom.Y > InTo.Y ? InFrom.Y : InTo.Y) + padding,
                                    (InFrom.Z > InTo.Z ? InFrom.Z : InTo.Z) + padding));
        }

        /** @return 两个世界 AABB 是否相交（接触也算相交）。 */
        [[nodiscard]] bool AabbOverlaps(const Aabb3& InLeft, const Aabb3& InRight) noexcept
        {
            return !((InLeft.Max.X < InRight.Min.X) || (InRight.Max.X < InLeft.Min.X) ||
                     (InLeft.Max.Y < InRight.Min.Y) || (InRight.Max.Y < InLeft.Min.Y) ||
                     (InLeft.Max.Z < InRight.Min.Z) || (InRight.Max.Z < InLeft.Min.Z));
        }

        /** 一次扫掠的中间结果（米与无量纲 τ）。 */
        struct SweepCandidate
        {
            bool Hit{false};

            /** 步内分数 τ。 */
            double Tau{0.0};

            /** 命中法线（单位向量，指向角色）。 */
            Vec3d Normal{};

            /** 穿透深度，单位 m。 */
            double Penetration{0.0};

            /** 命中点，单位 m。 */
            Vec3d Point{};
        };

        /** 静态球重叠结果（米）。 */
        struct SphereOverlap
        {
            /** 外法线（指向球心）。 */
            Vec3d Normal{};

            /** 穿透深度，单位 m。 */
            double Penetration{0.0};

            /** 表面上的接触点，单位 m。 */
            Vec3d Point{};
        };

        /** @return 球与 AABB 的重叠；不重叠返回 false。 */
        [[nodiscard]] bool SphereBoxOverlap(const RefBox& InBox,
                                            const Vec3d& InCenter,
                                            double InRadius,
                                            SphereOverlap& OutOverlap) noexcept
        {
            const Vec3d minimum{ToVec(InBox.Min)};
            const Vec3d maximum{ToVec(InBox.Max)};
            const Vec3d closest{ClampDouble(InCenter.X, minimum.X, maximum.X),
                                ClampDouble(InCenter.Y, minimum.Y, maximum.Y),
                                ClampDouble(InCenter.Z, minimum.Z, maximum.Z)};
            const Vec3d delta{Sub(InCenter, closest)};
            const double DistanceSquared{LengthSquared(delta)};
            if (DistanceSquared > (InRadius * InRadius))
            {
                return false;
            }
            if (DistanceSquared > GeometryEpsilon)
            {
                const double distance{std::sqrt(DistanceSquared)};
                OutOverlap.Normal = Scale(delta, 1.0 / distance);
                OutOverlap.Penetration = InRadius - distance;
                OutOverlap.Point = closest;
                return true;
            }

            // 球心在盒内：沿最近面推出，推出距离取三轴最小。
            const double candidates[6]{InCenter.X - minimum.X,
                                       maximum.X - InCenter.X,
                                       InCenter.Y - minimum.Y,
                                       maximum.Y - InCenter.Y,
                                       InCenter.Z - minimum.Z,
                                       maximum.Z - InCenter.Z};
            double BestDistance{candidates[0]};
            int BestAxis{0};
            double BestSign{-1.0};
            for (int index = 1; index < 6; ++index)
            {
                if (candidates[index] < BestDistance)
                {
                    BestDistance = candidates[index];
                    BestAxis = index / 2;
                    BestSign = ((index % 2) == 0) ? -1.0 : 1.0;
                }
            }
            Vec3d normal{};
            if (BestAxis == 0)
            {
                normal.X = BestSign;
            }
            else if (BestAxis == 1)
            {
                normal.Y = BestSign;
            }
            else
            {
                normal.Z = BestSign;
            }
            OutOverlap.Normal = normal;
            OutOverlap.Penetration = InRadius + BestDistance;
            OutOverlap.Point = Sub(InCenter, Scale(normal, BestDistance));
            return true;
        }

        /** @return 球与静态球的重叠。 */
        [[nodiscard]] bool SphereSphereOverlap(const Vec3d& InCenterA,
                                               double InRadiusA,
                                               const Vec3d& InCenterB,
                                               double InRadiusB,
                                               SphereOverlap& OutOverlap) noexcept
        {
            const Vec3d delta{Sub(InCenterA, InCenterB)};
            const double sum{InRadiusA + InRadiusB};
            const double DistanceSquared{LengthSquared(delta)};
            if (DistanceSquared > (sum * sum))
            {
                return false;
            }
            double distance{0.0};
            if (DistanceSquared > GeometryEpsilon)
            {
                distance = std::sqrt(DistanceSquared);
                OutOverlap.Normal = Scale(delta, 1.0 / distance);
            }
            else
            {
                OutOverlap.Normal = MakeVec(0.0, 0.0, 1.0);
            }
            OutOverlap.Penetration = sum - distance;
            OutOverlap.Point = Add(InCenterB, Scale(OutOverlap.Normal, InRadiusB));
            return true;
        }

        /** 球与胶囊（轴线 [A,B]、半径 R）的重叠。 */
        [[nodiscard]] bool SphereCapsuleOverlap(const Vec3d& InA,
                                                const Vec3d& InB,
                                                double InCapsuleRadius,
                                                const Vec3d& InCenter,
                                                double InRadius,
                                                SphereOverlap& OutOverlap) noexcept
        {
            const Vec3d direction{Sub(InB, InA)};
            const double SquaredLength{LengthSquared(direction)};
            const Vec3d closest{
                (SquaredLength > GeometryEpsilon)
                    ? Add(InA,
                          Scale(direction, ClampDouble(Dot(Sub(InCenter, InA), direction) / SquaredLength, 0.0, 1.0)))
                    : InA};
            return SphereSphereOverlap(InCenter, InRadius, closest, InCapsuleRadius, OutOverlap);
        }

        /** 前置声明：@ref OrientedBoxTriangleOverlap 取三角面上离盒心最近的点。 */
        [[nodiscard]] Vec3d ClosestPointOnTriangle(const Vec3d& InPoint,
                                                   const Vec3d& InA,
                                                   const Vec3d& InB,
                                                   const Vec3d& InC) noexcept;

        /** 定向盒的局部坐标基：三个单位轴（世界系、米）。默认是轴对齐的模型基。 */
        struct RotationBasis
        {
            Vec3d X{1.0, 0.0, 0.0};

            Vec3d Y{0.0, 1.0, 0.0};

            Vec3d Z{0.0, 0.0, 1.0};
        };

        /**
         * @brief 由 Q0.15 四元数 (x, y, z, w) 求局部轴（局部 → 世界）。
         *
         * 四元数先归一化；模长退化（全零或非有限）时回退到单位基，这样不写朝向的调用方拿到轴对齐盒。
         */
        [[nodiscard]] RotationBasis MakeRotationBasis(std::int16_t InX,
                                                      std::int16_t InY,
                                                      std::int16_t InZ,
                                                      std::int16_t InW) noexcept
        {
            const double x{Contacts::DequantizeNormalAxis(InX)};
            const double y{Contacts::DequantizeNormalAxis(InY)};
            const double z{Contacts::DequantizeNormalAxis(InZ)};
            const double w{Contacts::DequantizeNormalAxis(InW)};
            const double squared{(x * x) + (y * y) + (z * z) + (w * w)};
            if (!(squared > GeometryEpsilon))
            {
                return RotationBasis{};
            }
            const double scale{2.0 / squared};
            const double xx{x * x * scale};
            const double yy{y * y * scale};
            const double zz{z * z * scale};
            const double xy{x * y * scale};
            const double xz{x * z * scale};
            const double yz{y * z * scale};
            const double wx{w * x * scale};
            const double wy{w * y * scale};
            const double wz{w * z * scale};
            RotationBasis basis{};
            basis.X = MakeVec(1.0 - (yy + zz), xy + wz, xz - wy);
            basis.Y = MakeVec(xy - wz, 1.0 - (xx + zz), yz + wx);
            basis.Z = MakeVec(xz + wy, yz - wx, 1.0 - (xx + yy));
            return basis;
        }

        /** @return 世界向量在盒局部系里的分量。 */
        [[nodiscard]] Vec3d ToBoxLocal(const RotationBasis& InBasis, const Vec3d& InValue) noexcept
        {
            return MakeVec(Dot(InValue, InBasis.X), Dot(InValue, InBasis.Y), Dot(InValue, InBasis.Z));
        }

        /** @return 盒局部系分量在世界系里的向量。 */
        [[nodiscard]] Vec3d ToBoxWorld(const RotationBasis& InBasis, const Vec3d& InValue) noexcept
        {
            return Add(Add(Scale(InBasis.X, InValue.X), Scale(InBasis.Y, InValue.Y)), Scale(InBasis.Z, InValue.Z));
        }

        /** @return 定向盒从 @p InFrom 平移到 @p InTo 的保守世界 AABB（含粗筛余量）。 */
        [[nodiscard]] Aabb3 OrientedBoxSweptAabb(const RotationBasis& InBasis,
                                                 const Vec3d& InFrom,
                                                 const Vec3d& InTo,
                                                 const Vec3d& InHalf) noexcept
        {
            const Vec3d extent{(InHalf.X * std::fabs(InBasis.X.X)) + (InHalf.Y * std::fabs(InBasis.Y.X)) +
                                   (InHalf.Z * std::fabs(InBasis.Z.X)),
                               (InHalf.X * std::fabs(InBasis.X.Y)) + (InHalf.Y * std::fabs(InBasis.Y.Y)) +
                                   (InHalf.Z * std::fabs(InBasis.Z.Y)),
                               (InHalf.X * std::fabs(InBasis.X.Z)) + (InHalf.Y * std::fabs(InBasis.Y.Z)) +
                                   (InHalf.Z * std::fabs(InBasis.Z.Z))};
            return MakeAabb(MakeVec((InFrom.X < InTo.X ? InFrom.X : InTo.X) - extent.X - BroadphasePadding,
                                    (InFrom.Y < InTo.Y ? InFrom.Y : InTo.Y) - extent.Y - BroadphasePadding,
                                    (InFrom.Z < InTo.Z ? InFrom.Z : InTo.Z) - extent.Z - BroadphasePadding),
                            MakeVec((InFrom.X > InTo.X ? InFrom.X : InTo.X) + extent.X + BroadphasePadding,
                                    (InFrom.Y > InTo.Y ? InFrom.Y : InTo.Y) + extent.Y + BroadphasePadding,
                                    (InFrom.Z > InTo.Z ? InFrom.Z : InTo.Z) + extent.Z + BroadphasePadding));
        }

        /**
         * @brief 定向盒与轴对齐盒的分离轴测试（15 根轴）。
         *
         * @param OutOverlap 输出：法线（离开轴对齐盒、指向定向盒）、穿透、接触点（轴对齐盒上离盒心最近的点）。
         * @return 是否重叠；分离时 @p OutOverlap 不被修改。
         */
        [[nodiscard]] bool OrientedBoxAabbOverlap(const RotationBasis& InBasis,
                                                  const Vec3d& InCenter,
                                                  const Vec3d& InHalf,
                                                  const Vec3d& InMin,
                                                  const Vec3d& InMax,
                                                  SphereOverlap& OutOverlap) noexcept
        {
            const Vec3d aabbCenter{Scale(Add(InMin, InMax), 0.5)};
            const Vec3d aabbHalf{Scale(Sub(InMax, InMin), 0.5)};
            const Vec3d delta{Sub(InCenter, aabbCenter)};
            const Vec3d boxAxes[3]{InBasis.X, InBasis.Y, InBasis.Z};
            const Vec3d worldAxes[3]{MakeVec(1.0, 0.0, 0.0), MakeVec(0.0, 1.0, 0.0), MakeVec(0.0, 0.0, 1.0)};
            const double half[3]{InHalf.X, InHalf.Y, InHalf.Z};

            double bestOverlap{0.0};
            Vec3d bestAxis{};
            bool first{true};
            const auto consider = [&](Vec3d InAxis) -> bool
            {
                const double lengthSquared{LengthSquared(InAxis)};
                if (!(lengthSquared > GeometryEpsilon))
                {
                    return true;
                }
                InAxis = Scale(InAxis, 1.0 / std::sqrt(lengthSquared));
                double boxRadius{0.0};
                for (int index = 0; index < 3; ++index)
                {
                    boxRadius += half[index] * std::fabs(Dot(boxAxes[index], InAxis));
                }
                const double aabbRadius{(aabbHalf.X * std::fabs(InAxis.X)) + (aabbHalf.Y * std::fabs(InAxis.Y)) +
                                        (aabbHalf.Z * std::fabs(InAxis.Z))};
                const double distance{Dot(delta, InAxis)};
                const double overlap{boxRadius + aabbRadius - std::fabs(distance)};
                if (!(overlap > 0.0))
                {
                    return false;
                }
                if (first || (overlap < bestOverlap))
                {
                    first = false;
                    bestOverlap = overlap;
                    bestAxis = (distance < 0.0) ? Scale(InAxis, -1.0) : InAxis;
                }
                return true;
            };

            for (int index = 0; index < 3; ++index)
            {
                if (!consider(boxAxes[index]) || !consider(worldAxes[index]))
                {
                    return false;
                }
            }
            for (int boxAxis = 0; boxAxis < 3; ++boxAxis)
            {
                for (int worldAxis = 0; worldAxis < 3; ++worldAxis)
                {
                    if (!consider(Cross(boxAxes[boxAxis], worldAxes[worldAxis])))
                    {
                        return false;
                    }
                }
            }

            OutOverlap.Normal = bestAxis;
            OutOverlap.Penetration = bestOverlap;
            OutOverlap.Point = MakeVec(ClampDouble(InCenter.X, InMin.X, InMax.X),
                                       ClampDouble(InCenter.Y, InMin.Y, InMax.Y),
                                       ClampDouble(InCenter.Z, InMin.Z, InMax.Z));
            return true;
        }

        /**
         * @brief 定向盒与三角形的分离轴测试（盒 3 轴 + 三角法线 + 9 根边叉积轴）。
         *
         * 在盒局部系里做（盒 = 以原点为中心的 AABB），@p OutOverlap 的法线是世界系、指向盒。
         *
         * @return 是否重叠；分离时 @p OutOverlap 不被修改。
         */
        [[nodiscard]] bool OrientedBoxTriangleOverlap(const RotationBasis& InBasis,
                                                      const Vec3d& InCenter,
                                                      const Vec3d& InHalf,
                                                      const Vec3d& InA,
                                                      const Vec3d& InB,
                                                      const Vec3d& InC,
                                                      SphereOverlap& OutOverlap) noexcept
        {
            const Vec3d a{ToBoxLocal(InBasis, Sub(InA, InCenter))};
            const Vec3d b{ToBoxLocal(InBasis, Sub(InB, InCenter))};
            const Vec3d c{ToBoxLocal(InBasis, Sub(InC, InCenter))};
            const Vec3d edges[3]{Sub(b, a), Sub(c, b), Sub(a, c)};
            const Vec3d boxAxes[3]{MakeVec(1.0, 0.0, 0.0), MakeVec(0.0, 1.0, 0.0), MakeVec(0.0, 0.0, 1.0)};
            const double half[3]{InHalf.X, InHalf.Y, InHalf.Z};
            double bestOverlap{0.0};
            Vec3d bestAxis{};
            bool first{true};
            const auto consider = [&](Vec3d InAxis) -> bool
            {
                const double lengthSquared{LengthSquared(InAxis)};
                if (!(lengthSquared > GeometryEpsilon))
                {
                    return true;
                }
                InAxis = Scale(InAxis, 1.0 / std::sqrt(lengthSquared));
                const double boxRadius{(half[0] * std::fabs(InAxis.X)) + (half[1] * std::fabs(InAxis.Y)) +
                                       (half[2] * std::fabs(InAxis.Z))};
                const double p0{Dot(InAxis, a)};
                const double p1{Dot(InAxis, b)};
                const double p2{Dot(InAxis, c)};
                double triangleMin{p0 < p1 ? p0 : p1};
                triangleMin = triangleMin < p2 ? triangleMin : p2;
                double triangleMax{p0 > p1 ? p0 : p1};
                triangleMax = triangleMax > p2 ? triangleMax : p2;
                const double triangleMid{(triangleMax + triangleMin) * 0.5};
                const double overlap{boxRadius + ((triangleMax - triangleMin) * 0.5) - std::fabs(triangleMid)};
                if (!(overlap > 0.0))
                {
                    return false;
                }
                if (first || (overlap < bestOverlap))
                {
                    first = false;
                    bestOverlap = overlap;
                    bestAxis = (triangleMid > 0.0) ? Scale(InAxis, -1.0) : InAxis;
                }
                return true;
            };

            for (int index = 0; index < 3; ++index)
            {
                if (!consider(boxAxes[index]))
                {
                    return false;
                }
            }
            if (!consider(Cross(Sub(b, a), Sub(c, a))))
            {
                return false;
            }
            for (int boxAxis = 0; boxAxis < 3; ++boxAxis)
            {
                for (int edge = 0; edge < 3; ++edge)
                {
                    if (!consider(Cross(boxAxes[boxAxis], edges[edge])))
                    {
                        return false;
                    }
                }
            }

            OutOverlap.Normal = ToBoxWorld(InBasis, bestAxis);
            OutOverlap.Penetration = bestOverlap;
            OutOverlap.Point = ClosestPointOnTriangle(InCenter, InA, InB, InC);
            return true;
        }

        /**
         * @brief 点对三角形（含边与顶点）的最近点。
         *
         * 按三角形的 7 个 Voronoi 区域分支：三个顶点区、三条边区、一个面内区。**为什么不用
         * 「先投影到平面、再把重心坐标夹到 [0,1]」**：那种写法在钝角三角形上会把点夹到错误的边，
         * 掠边 / 掠角的扫掠因此拿到错的法线与 τ；区域判据只做点积与比较，除法只出现在「已经
         * 确定落在哪条边 / 面内」之后，运算顺序固定 ⇒ 三种坐标约定下逐位一致。
         *
         * @param InPoint 查询点，单位 m。
         * @param InA 顶点 A，单位 m。
         * @param InB 顶点 B，单位 m。
         * @param InC 顶点 C，单位 m。
         * @return 三角形上离 @p InPoint 最近的点；退化（面积为 0）时返回 @p InA。
         */
        [[nodiscard]] Vec3d ClosestPointOnTriangle(const Vec3d& InPoint,
                                                   const Vec3d& InA,
                                                   const Vec3d& InB,
                                                   const Vec3d& InC) noexcept
        {
            const Vec3d ab{Sub(InB, InA)};
            const Vec3d ac{Sub(InC, InA)};
            const Vec3d ap{Sub(InPoint, InA)};
            const double d1{Dot(ab, ap)};
            const double d2{Dot(ac, ap)};
            // 顶点 A 区：P 在两条边 AB、AC 的外侧（点积均非正）⇒ 最近点就是 A。
            if ((d1 <= 0.0) && (d2 <= 0.0))
            {
                return InA;
            }

            const Vec3d bp{Sub(InPoint, InB)};
            const double d3{Dot(ab, bp)};
            const double d4{Dot(ac, bp)};
            // 顶点 B 区：P 在 AB 的 B 侧之外，且比 AC 更靠 B。
            if ((d3 >= 0.0) && (d4 <= d3))
            {
                return InB;
            }

            // 边 AB 区：vc 是子三角形 (A, B, P) 的两倍有向面积，非正表示 P 落在 AB 外侧。
            const double vc{(d1 * d4) - (d3 * d2)};
            if ((vc <= 0.0) && (d1 >= 0.0) && (d3 <= 0.0))
            {
                // d1 == d3（A == B 的退化边）时相减为 0：返回端点而不是 0/0 = NaN。
                return ((d1 - d3) > GeometryEpsilon) ? Add(InA, Scale(ab, d1 / (d1 - d3))) : InA;
            }

            const Vec3d cp{Sub(InPoint, InC)};
            const double d5{Dot(ab, cp)};
            const double d6{Dot(ac, cp)};
            // 顶点 C 区。
            if ((d6 >= 0.0) && (d5 <= d6))
            {
                return InC;
            }

            // 边 AC 区：vb 是子三角形 (A, C, P) 的两倍有向面积。
            const double vb{(d5 * d2) - (d1 * d6)};
            if ((vb <= 0.0) && (d2 >= 0.0) && (d6 <= 0.0))
            {
                return ((d2 - d6) > GeometryEpsilon) ? Add(InA, Scale(ac, d2 / (d2 - d6))) : InA;
            }

            // 边 BC 区：va 是子三角形 (B, C, P) 的两倍有向面积。
            const double va{(d3 * d6) - (d5 * d4)};
            if ((va <= 0.0) && ((d4 - d3) >= 0.0) && ((d5 - d6) >= 0.0))
            {
                const double edgeDenominator{(d4 - d3) + (d5 - d6)};
                return (edgeDenominator > GeometryEpsilon) ? Add(InB, Scale(Sub(InC, InB), (d4 - d3) / edgeDenominator))
                                                           : InB;
            }

            // 面内区：三个子三角形面积之和为 0 意味着三角形本身退化（三顶点共线），此时
            // 边判据已经覆盖了所有方向，返回 A 作为确定性占位而不是产生 0/0。
            const double denominator{va + vb + vc};
            if (!(std::fabs(denominator) > GeometryEpsilon))
            {
                return InA;
            }
            return Add(InA, Add(Scale(ab, vb / denominator), Scale(ac, vc / denominator)));
        }

        [[nodiscard]] bool PointInTriangle(const Vec3d& InPoint,
                                           const Vec3d& InA,
                                           const Vec3d& InB,
                                           const Vec3d& InC) noexcept
        {
            const Vec3d v0{Sub(InB, InA)};
            const Vec3d v1{Sub(InC, InA)};
            const Vec3d v2{Sub(InPoint, InA)};
            const double d00{Dot(v0, v0)};
            const double d01{Dot(v0, v1)};
            const double d11{Dot(v1, v1)};
            const double d20{Dot(v2, v0)};
            const double d21{Dot(v2, v1)};
            const double denominator{(d00 * d11) - (d01 * d01)};
            if (!(denominator > GeometryEpsilon))
            {
                return false;
            }
            const double v{((d11 * d20) - (d01 * d21)) / denominator};
            const double w{((d00 * d21) - (d01 * d20)) / denominator};
            constexpr double tolerance{-1.0e-9};
            return (v >= tolerance) && (w >= tolerance) && ((v + w) <= (1.0 + 1.0e-9));
        }

        /** @return 三角形单位法线；退化时为零向量。 */
        [[nodiscard]] Vec3d TriangleNormal(const RefTriangle& InTriangle) noexcept
        {
            return Normalize(
                Cross(Sub(ToVec(InTriangle.B), ToVec(InTriangle.A)), Sub(ToVec(InTriangle.C), ToVec(InTriangle.A))));
        }

        /** @return 三角形的面积向量（A→B × A→C）；零向量即退化三角形。 */
        [[nodiscard]] Vec3d TriangleAreaVector(const RefTriangle& InTriangle) noexcept
        {
            return Cross(Sub(ToVec(InTriangle.B), ToVec(InTriangle.A)), Sub(ToVec(InTriangle.C), ToVec(InTriangle.A)));
        }

        /**
         * @brief 球与三角形的重叠。
         *
         * 退化三角形没有法线、也没有可用的最近点：@c ClosestPointOnTriangle 的边分支会在
         * @c d1 == d3（A == B）时算出 0/0 = NaN，而 @c NaN > r² 恒为假，于是任意远处的球都会
         * 得到一条「穿透 = 半径、法线 = 0」的幻影接触。扫掠路径本来就跳过零法线三角形，
         * 这里让重叠查询取同一口径。
         */
        [[nodiscard]] bool SphereTriangleOverlap(const RefTriangle& InTriangle,
                                                 const Vec3d& InCenter,
                                                 double InRadius,
                                                 SphereOverlap& OutOverlap) noexcept
        {
            const Vec3d area{TriangleAreaVector(InTriangle)};
            const double areaSquared{LengthSquared(area)};
            if (!(areaSquared > GeometryEpsilon))
            {
                return false;
            }
            // 到三角形平面的距离超过半径时不可能相交；这一步比最近点计算便宜得多，
            // 而且地面/台阶的三角形大多与查询点不在同一平面附近。
            const Vec3d toCenter{Sub(InCenter, ToVec(InTriangle.A))};
            const double planeDistance{Dot(area, toCenter)};
            const double broadRadius{InRadius + BroadphasePadding};
            if ((planeDistance * planeDistance) > (broadRadius * broadRadius * areaSquared))
            {
                return false;
            }
            const Vec3d closest{
                ClosestPointOnTriangle(InCenter, ToVec(InTriangle.A), ToVec(InTriangle.B), ToVec(InTriangle.C))};
            const Vec3d delta{Sub(InCenter, closest)};
            const double DistanceSquared{LengthSquared(delta)};
            if (DistanceSquared > (InRadius * InRadius))
            {
                return false;
            }
            if (DistanceSquared > GeometryEpsilon)
            {
                const double distance{std::sqrt(DistanceSquared)};
                OutOverlap.Normal = Scale(delta, 1.0 / distance);
                OutOverlap.Penetration = InRadius - distance;
            }
            else
            {
                OutOverlap.Normal = TriangleNormal(InTriangle);
                OutOverlap.Penetration = InRadius;
            }
            OutOverlap.Point = closest;
            return true;
        }

        /** 把接触累加器排序写入：按穿透降序保留前 @ref MaxPrimitiveContacts 条。 */
        void PushContact(RefContactBuffer& InOutBuffer, const RefContact& InContact) noexcept
        {
            std::uint32_t position{InOutBuffer.Count};
            while ((position > 0U) && (InOutBuffer.Contacts[position - 1U].Penetration < InContact.Penetration))
            {
                --position;
            }
            if (InOutBuffer.Count >= MaxPrimitiveContacts)
            {
                if (position >= MaxPrimitiveContacts)
                {
                    return;
                }
                for (std::uint32_t index = MaxPrimitiveContacts - 1U; index > position; --index)
                {
                    InOutBuffer.Contacts[index] = InOutBuffer.Contacts[index - 1U];
                }
                InOutBuffer.Contacts[position] = InContact;
                return;
            }
            for (std::uint32_t index = InOutBuffer.Count; index > position; --index)
            {
                InOutBuffer.Contacts[index] = InOutBuffer.Contacts[index - 1U];
            }
            InOutBuffer.Contacts[position] = InContact;
            ++InOutBuffer.Count;
        }

        /** 用「表面点 + 外法线 + 穿透」装配一条接触。 */
        [[nodiscard]] RefContact MakeContact(std::uint32_t InPrimitiveId,
                                             std::uint16_t InMaterial,
                                             std::uint16_t InFlags,
                                             const SphereOverlap& InOverlap,
                                             std::int32_t InVelocityX,
                                             std::int32_t InVelocityY,
                                             std::int32_t InVelocityZ) noexcept
        {
            RefContact contact{};
            contact.PrimitiveId = InPrimitiveId;
            contact.Material = InMaterial;
            contact.Flags = InFlags;
            contact.NormalX = Contacts::QuantizeNormalAxis(InOverlap.Normal.X);
            contact.NormalY = Contacts::QuantizeNormalAxis(InOverlap.Normal.Y);
            contact.NormalZ = Contacts::QuantizeNormalAxis(InOverlap.Normal.Z);
            contact.SurfaceVelocityX = InVelocityX;
            contact.SurfaceVelocityY = InVelocityY;
            contact.SurfaceVelocityZ = InVelocityZ;
            contact.Penetration = Contacts::QuantizePenetration(InOverlap.Penetration);
            contact.Point.X = Contacts::QuantizeContactPosition(InOverlap.Point.X);
            contact.Point.Y = Contacts::QuantizeContactPosition(InOverlap.Point.Y);
            contact.Point.Z = Contacts::QuantizeContactPosition(InOverlap.Point.Z);
            return contact;
        }

        /** 命中基本操作的表面属性：扫掠补写的接触要靠它填上和重叠路径一样的冷区字段。 */
        struct SurfaceAttributes
        {
            std::uint32_t PrimitiveId{0U};

            std::uint16_t Material{0U};

            std::uint16_t Flags{0U};

            /** 表面速度，1/2^16 m/s。 */
            std::int32_t VelocityX{0};

            std::int32_t VelocityY{0};

            std::int32_t VelocityZ{0};
        };

        /** @return 从基本操作取出编号、材质、标志位与表面速度，供扫掠补写接触使用。 */
        template<typename PrimitiveType>
        [[nodiscard]] SurfaceAttributes AttributesOf(const PrimitiveType& InPrimitive) noexcept
        {
            SurfaceAttributes attributes{};
            attributes.PrimitiveId = InPrimitive.Header.PrimitiveId;
            attributes.Material = InPrimitive.Header.Material;
            attributes.Flags = InPrimitive.Header.Flags;
            attributes.VelocityX = InPrimitive.Velocity.X;
            attributes.VelocityY = InPrimitive.Velocity.Y;
            attributes.VelocityZ = InPrimitive.Velocity.Z;
            return attributes;
        }

        /**
         * @brief 找回拥有第 @p InTriangle 个三角形的三角汤实例的属性。
         *
         * @return 拥有者的表面属性；无归属（下标越界）时返回全零属性。
         */
        [[nodiscard]] SurfaceAttributes TriangleOwnerAttributes(const ReferenceWorld& InWorld,
                                                                std::uint32_t InTriangle) noexcept
        {
            for (std::uint32_t index = 0U; index < InWorld.MeshCount; ++index)
            {
                const RefMesh& mesh{InWorld.Meshes[index]};
                if ((InTriangle >= mesh.FirstTriangle) && (InTriangle < (mesh.FirstTriangle + mesh.TriangleCount)))
                {
                    return AttributesOf(mesh);
                }
            }
            return SurfaceAttributes{};
        }

        /** 一次扫掠的完整结果：命中本身 + 被命中基本操作的表面属性。 */
        struct PrimitiveSweep
        {
            SweepCandidate Candidate{};

            SurfaceAttributes Surface{};
        };

        // ===== 扫掠：解析球对 AABB / 球，保守三角回退 =====

        [[nodiscard]] Contacts::SweepHit ToSweepHit(const SweepCandidate& InCandidate) noexcept
        {
            Contacts::SweepHit hit{};
            if (!InCandidate.Hit)
            {
                return hit;
            }
            hit.HasHit = 1U;
            hit.NormalX = Contacts::QuantizeNormalAxis(InCandidate.Normal.X);
            hit.NormalY = Contacts::QuantizeNormalAxis(InCandidate.Normal.Y);
            hit.NormalZ = Contacts::QuantizeNormalAxis(InCandidate.Normal.Z);
            hit.Tau = Contacts::QuantizeTau(InCandidate.Tau);
            hit.Penetration = Contacts::QuantizePenetration(InCandidate.Penetration);
            hit.HitPoint.X = Contacts::QuantizeContactPosition(InCandidate.Point.X);
            hit.HitPoint.Y = Contacts::QuantizeContactPosition(InCandidate.Point.Y);
            hit.HitPoint.Z = Contacts::QuantizeContactPosition(InCandidate.Point.Z);
            return hit;
        }

        [[nodiscard]] SweepCandidate MakeSweepHit(const SphereOverlap& InOverlap, double InTau) noexcept
        {
            SweepCandidate candidate{};
            candidate.Hit = true;
            candidate.Tau = InTau;
            candidate.Normal = InOverlap.Normal;
            candidate.Penetration = InOverlap.Penetration;
            candidate.Point = InOverlap.Point;
            return candidate;
        }

        /** 球对 AABB 的解析平板检验 + 角点精化。 */
        [[nodiscard]] SweepCandidate SweepSphereBox(const RefBox& InBox,
                                                    const Vec3d& InFrom,
                                                    const Vec3d& InTo,
                                                    double InRadius) noexcept
        {
            const Vec3d minimum{Sub(ToVec(InBox.Min), MakeVec(InRadius, InRadius, InRadius))};
            const Vec3d maximum{Add(ToVec(InBox.Max), MakeVec(InRadius, InRadius, InRadius))};
            const Vec3d direction{Sub(InTo, InFrom)};
            const double origin[3]{InFrom.X, InFrom.Y, InFrom.Z};
            const double delta[3]{direction.X, direction.Y, direction.Z};
            const double low[3]{minimum.X, minimum.Y, minimum.Z};
            const double high[3]{maximum.X, maximum.Y, maximum.Z};

            double enter{0.0};
            double leave{1.0};
            for (int axis = 0; axis < 3; ++axis)
            {
                if (!(std::fabs(delta[axis]) > GeometryEpsilon))
                {
                    if ((origin[axis] < low[axis]) || (origin[axis] > high[axis]))
                    {
                        return SweepCandidate{};
                    }
                    continue;
                }
                double first{(low[axis] - origin[axis]) / delta[axis]};
                double second{(high[axis] - origin[axis]) / delta[axis]};
                if (first > second)
                {
                    const double temporary{first};
                    first = second;
                    second = temporary;
                }
                if (first > enter)
                {
                    enter = first;
                }
                if (second < leave)
                {
                    leave = second;
                }
                if (enter > leave)
                {
                    return SweepCandidate{};
                }
            }
            if ((leave < 0.0) || (enter > 1.0))
            {
                return SweepCandidate{};
            }

            const auto OverlapAt = [&InBox, &InFrom, &direction, InRadius](double InT, SphereOverlap& Out) -> bool
            { return SphereBoxOverlap(InBox, Add(InFrom, Scale(direction, InT)), InRadius, Out); };

            const double ClampedEnter{ClampDouble(enter, 0.0, 1.0)};
            SphereOverlap overlap{};
            if (OverlapAt(ClampedEnter, overlap))
            {
                return MakeSweepHit(overlap, ClampedEnter);
            }

            // 膨胀 AABB 的角点处可能「进入膨胀盒但尚未触到圆角」：细分 + 二分定位真正的首次接触。
            const double span{leave - ClampedEnter};
            if (!(span > GeometryEpsilon))
            {
                return SweepCandidate{};
            }
            double previous{ClampedEnter};
            for (std::uint32_t step = 1U; step <= AabbRefineSteps; ++step)
            {
                const double t{ClampedEnter +
                               (span * static_cast<double>(step) / static_cast<double>(AabbRefineSteps))};
                if (!OverlapAt(t, overlap))
                {
                    previous = t;
                    continue;
                }
                double low_t{previous};
                double high_t{t};
                for (std::uint32_t iteration = 0U; iteration < AabbRefineSteps; ++iteration)
                {
                    const double middle{(low_t + high_t) * 0.5};
                    if (OverlapAt(middle, overlap))
                    {
                        high_t = middle;
                    }
                    else
                    {
                        low_t = middle;
                    }
                }
                (void)OverlapAt(high_t, overlap);
                return MakeSweepHit(overlap, high_t);
            }
            return SweepCandidate{};
        }

        [[nodiscard]] SweepCandidate SweepSphereSphere(const Vec3d& InCenter,
                                                       double InStaticRadius,
                                                       const Vec3d& InFrom,
                                                       const Vec3d& InTo,
                                                       double InRadius) noexcept
        {
            const double sum{InRadius + InStaticRadius};
            const Vec3d FromRelative{Sub(InFrom, InCenter)};
            const Vec3d direction{Sub(InTo, InFrom)};
            const double a{LengthSquared(direction)};
            const double c{LengthSquared(FromRelative) - (sum * sum)};

            double t{0.0};
            if (!(c <= 0.0))
            {
                if (!(a > GeometryEpsilon))
                {
                    return SweepCandidate{};
                }
                const double b{2.0 * Dot(FromRelative, direction)};
                const double discriminant{(b * b) - (4.0 * a * c)};
                if (discriminant < 0.0)
                {
                    return SweepCandidate{};
                }
                t = (-b - std::sqrt(discriminant)) / (2.0 * a);
                if ((t < 0.0) || (t > 1.0))
                {
                    return SweepCandidate{};
                }
            }

            const Vec3d point{Add(InFrom, Scale(direction, t))};
            SphereOverlap overlap{};
            if (!SphereSphereOverlap(point, InRadius, InCenter, InStaticRadius, overlap))
            {
                return SweepCandidate{};
            }
            // 接触点落到静态球表面，而不是运动球心。
            overlap.Point = Add(InCenter, Scale(overlap.Normal, InStaticRadius));
            return MakeSweepHit(overlap, t);
        }

        /** 三角扫掠的保守回退：在 [tLo, tHi] 内确定性细分 + 二分。 */
        [[nodiscard]] SweepCandidate TriangleSubdivisionSweep(const RefTriangle& InTriangle,
                                                              const Vec3d& InFrom,
                                                              const Vec3d& InTo,
                                                              double InRadius,
                                                              double InLow,
                                                              double InHigh) noexcept
        {
            const Vec3d direction{Sub(InTo, InFrom)};
            const auto PenetrationAt = [&InTriangle, &InFrom, &direction, InRadius](double InT) -> double
            {
                SphereOverlap overlap{};
                if (!SphereTriangleOverlap(InTriangle, Add(InFrom, Scale(direction, InT)), InRadius, overlap))
                {
                    return -1.0;
                }
                return overlap.Penetration;
            };

            double previous{InLow};
            if (PenetrationAt(previous) >= 0.0)
            {
                SphereOverlap overlap{};
                (void)SphereTriangleOverlap(InTriangle, Add(InFrom, Scale(direction, previous)), InRadius, overlap);
                return MakeSweepHit(overlap, previous);
            }

            const double span{InHigh - InLow};
            if (!(span > GeometryEpsilon))
            {
                return SweepCandidate{};
            }
            for (std::uint32_t step = 1U; step <= TriangleSubdivisionSteps; ++step)
            {
                const double t{InLow +
                               (span * static_cast<double>(step) / static_cast<double>(TriangleSubdivisionSteps))};
                if (PenetrationAt(t) < 0.0)
                {
                    previous = t;
                    continue;
                }
                double low_t{previous};
                double high_t{t};
                for (std::uint32_t iteration = 0U; iteration < TriangleBisectionSteps; ++iteration)
                {
                    const double middle{(low_t + high_t) * 0.5};
                    if (PenetrationAt(middle) < 0.0)
                    {
                        low_t = middle;
                    }
                    else
                    {
                        high_t = middle;
                    }
                }
                SphereOverlap overlap{};
                (void)SphereTriangleOverlap(InTriangle, Add(InFrom, Scale(direction, high_t)), InRadius, overlap);
                return MakeSweepHit(overlap, high_t);
            }
            return SweepCandidate{};
        }

        /** 球对三角形的扫掠：平面平板解析求交 + 面内判断，掠边 / 掠角退化到细分。 */
        [[nodiscard]] SweepCandidate SweepSphereTriangle(const RefTriangle& InTriangle,
                                                         const Aabb3& InBounds,
                                                         const Vec3d& InFrom,
                                                         const Vec3d& InTo,
                                                         double InRadius) noexcept
        {
            // 细分回退会反复调用本函数；先在包围盒层面挡掉远处的三角形，
            // 后面的平面求交与面内判断才是真正昂贵的那一段。
            if (!AabbOverlaps(SweptSphereAabb(InFrom, InTo, InRadius), InBounds))
            {
                return SweepCandidate{};
            }
            const Vec3d direction{Sub(InTo, InFrom)};
            const Vec3d UnitNormal{TriangleNormal(InTriangle)};
            if (!(LengthSquared(UnitNormal) > GeometryEpsilon))
            {
                return SweepCandidate{};
            }
            const Vec3d a{ToVec(InTriangle.A)};
            const double offset{Dot(UnitNormal, a)};
            const double SignedFrom{Dot(UnitNormal, InFrom) - offset};
            const double SignedTo{Dot(UnitNormal, InTo) - offset};
            const double denominator{SignedTo - SignedFrom};

            if (std::fabs(denominator) > GeometryEpsilon)
            {
                const double first{(InRadius - SignedFrom) / denominator};
                const double second{(-InRadius - SignedFrom) / denominator};
                const double low{(first < second) ? first : second};
                const double high{(first < second) ? second : first};
                const double ClampedLow{ClampDouble(low, 0.0, 1.0)};
                const double ClampedHigh{ClampDouble(high, 0.0, 1.0)};
                if (ClampedLow > ClampedHigh)
                {
                    return SweepCandidate{};
                }
                const Vec3d point{Add(InFrom, Scale(direction, ClampedLow))};
                const double SignedPoint{Dot(UnitNormal, point) - offset};
                const Vec3d projection{Sub(point, Scale(UnitNormal, SignedPoint))};
                if (PointInTriangle(projection, ToVec(InTriangle.A), ToVec(InTriangle.B), ToVec(InTriangle.C)))
                {
                    SphereOverlap overlap{};
                    overlap.Normal = (SignedFrom >= 0.0) ? UnitNormal : Scale(UnitNormal, -1.0);
                    overlap.Penetration = InRadius - std::fabs(SignedPoint);
                    overlap.Point = projection;
                    return MakeSweepHit(overlap, ClampedLow);
                }
                return TriangleSubdivisionSweep(InTriangle, InFrom, InTo, InRadius, ClampedLow, ClampedHigh);
            }

            // 整段与平面平行：只有已在 ±r 平板内才可能掠过边 / 角。
            if (std::fabs(SignedFrom) > InRadius)
            {
                return SweepCandidate{};
            }
            return TriangleSubdivisionSweep(InTriangle, InFrom, InTo, InRadius, 0.0, 1.0);
        }

        /**
         * @return 球扫掠对所有基本操作的最早命中；未命中时 @c Candidate.Hit == false。
         *
         * @param InIncludeBoxes 是否参与 AABB。盒扫掠走精确 SAT（@ref SweepOrientedBoxDetailed），它的
         *        非 AABB 回退必须传 false——否则外接球会把同一个 AABB 的**保守**命中重新拉回来，
         *        精确解就被这条近似盖掉了。
         * @param InIncludeTriangles 是否参与三角面。同理：盒扫掠对三角面已走精确的
         *        @ref SweepOrientedBoxTriangle，回退必须传 false。
         */
        /**
         * @brief 胶囊扫掠的保守并集 AABB：四个端点 + 半径 + 粗筛余量。
         *
         * 9 个采样球的扫掠路径都在这个盒内，因此「与并集不相交」的图元对任何采样球都不可能
         * 相交；用它做一次粗筛比逐采样重复 9 遍整世界便宜一个数量级。
         */
        [[nodiscard]] Aabb3 CapsuleSweptAabb(const Vec3d& InFromA,
                                             const Vec3d& InFromB,
                                             const Vec3d& InToA,
                                             const Vec3d& InToB,
                                             double InRadius) noexcept
        {
            const double padding{InRadius + BroadphasePadding};
            const double minX{Min3(Min3(InFromA.X, InFromB.X, InToA.X), InToB.X, InToB.X)};
            const double minY{Min3(Min3(InFromA.Y, InFromB.Y, InToA.Y), InToB.Y, InToB.Y)};
            const double minZ{Min3(Min3(InFromA.Z, InFromB.Z, InToA.Z), InToB.Z, InToB.Z)};
            const double maxX{Max3(Max3(InFromA.X, InFromB.X, InToA.X), InToB.X, InToB.X)};
            const double maxY{Max3(Max3(InFromA.Y, InFromB.Y, InToA.Y), InToB.Y, InToB.Y)};
            const double maxZ{Max3(Max3(InFromA.Z, InFromB.Z, InToA.Z), InToB.Z, InToB.Z)};
            return MakeAabb(MakeVec(minX - padding, minY - padding, minZ - padding),
                            MakeVec(maxX + padding, maxY + padding, maxZ + padding));
        }

        [[nodiscard]] PrimitiveSweep SweepSphereAllDetailed(const ReferenceWorld& InWorld,
                                                            const Vec3d& InFrom,
                                                            const Vec3d& InTo,
                                                            double InRadius,
                                                            bool InIncludeBoxes = true,
                                                            bool InIncludeTriangles = true,
                                                            std::uint32_t InBoxMask = 0xFFFFFFFFU,
                                                            std::uint64_t InTriangleMask = ~std::uint64_t{0U}) noexcept
        {
            PrimitiveSweep best{};
            // 命中必须连「是谁被命中」一起带出来：扫掠补写的接触要填材质 / 标志位 / 表面速度，
            // 否则薄墙前的接触不 SupportCapable、没有摩擦，移动平台也带不走角色。
            const auto consider = [&best](const SweepCandidate& InCandidate, const SurfaceAttributes& InSurface) -> void
            {
                if (InCandidate.Hit && (!best.Candidate.Hit || (InCandidate.Tau < best.Candidate.Tau)))
                {
                    best.Candidate = InCandidate;
                    best.Surface = InSurface;
                }
            };

            const Aabb3 swept{SweptSphereAabb(InFrom, InTo, InRadius)};
            if (InIncludeBoxes)
            {
                for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
                {
                    if ((InBoxMask & (1U << index)) == 0U)
                    {
                        continue;
                    }
                    const RefBox& box{InWorld.Boxes[index]};
                    if (!AabbOverlaps(swept, BoxAabb(box)))
                    {
                        continue;
                    }
                    consider(SweepSphereBox(box, InFrom, InTo, InRadius), AttributesOf(box));
                }
            }
            for (std::uint32_t index = 0U; index < InWorld.SphereCount; ++index)
            {
                const RefSphere& sphere{InWorld.Spheres[index]};
                consider(SweepSphereSphere(ToVec(sphere.Center), Meters(sphere.Radius), InFrom, InTo, InRadius),
                         AttributesOf(sphere));
            }
            for (std::uint32_t index = 0U; index < InWorld.CapsuleCount; ++index)
            {
                const RefCapsule& capsule{InWorld.Capsules[index]};
                const SurfaceAttributes surface{AttributesOf(capsule)};
                for (std::uint32_t sample = 0U; sample < CapsuleSampleCount; ++sample)
                {
                    const KernelRaw3 center{CapsuleAxisSample(capsule.A, capsule.B, sample)};
                    consider(SweepSphereSphere(ToVec(center), Meters(capsule.Radius), InFrom, InTo, InRadius), surface);
                }
            }
            if (InIncludeTriangles)
            {
                for (std::uint32_t index = 0U; index < InWorld.TriangleCount; ++index)
                {
                    if ((InTriangleMask & (1ULL << index)) == 0ULL)
                    {
                        continue;
                    }
                    const RefTriangle& triangle{InWorld.Triangles[index]};
                    if (!AabbOverlaps(swept, TriangleAabb(InWorld, index)))
                    {
                        continue;
                    }
                    consider(SweepSphereTriangle(triangle, TriangleAabb(InWorld, index), InFrom, InTo, InRadius),
                             TriangleOwnerAttributes(InWorld, index));
                }
            }
            return best;
        }

        /**
         * @brief 定向盒（平移）对 AABB 的扫掠 SAT：在与 @ref OrientedBoxAabbOverlap 相同的 15 根轴上解平板区间。
         *
         * 每根单位轴 n 上，盒与 AABB 的投影半径是常数 R = r_box + r_aabb，中心间距线性变化
         * x(t) = s + v·t（s = n·(起点盒心 − AABB 心)，v = n·位移）。重叠条件是 |x(t)| ≤ R，
         * 于是每根轴给出一个进入 / 离开时刻区间：tEnter = (−R − s)/v、tExit = (R − s)/v。全部轴的交集
         * 非空即命中，命中时刻取交集的左端。闭式、不迭代；轴序固定 ⇒ 同一输入逐位相同。
         *
         * @param InStart 起点盒心，单位 m。
         * @param InDisplacement 整步位移，单位 m。
         * @param InHalf 盒的逐轴半长，单位 m（必须全为正）。
         * @return 命中候选；未命中时 @c Hit == false。法线指向盒（角色），接触点取 AABB 上离命中盒心最近的点。
         */
        [[nodiscard]] SweepCandidate SweepOrientedBoxAabb(const RotationBasis& InBasis,
                                                          const Vec3d& InStart,
                                                          const Vec3d& InDisplacement,
                                                          const Vec3d& InHalf,
                                                          const Vec3d& InMin,
                                                          const Vec3d& InMax) noexcept
        {
            const Vec3d aabbCenter{Scale(Add(InMin, InMax), 0.5)};
            const Vec3d aabbHalf{Scale(Sub(InMax, InMin), 0.5)};
            const Vec3d relative{Sub(InStart, aabbCenter)};
            const Vec3d boxAxes[3]{InBasis.X, InBasis.Y, InBasis.Z};
            const Vec3d worldAxes[3]{MakeVec(1.0, 0.0, 0.0), MakeVec(0.0, 1.0, 0.0), MakeVec(0.0, 0.0, 1.0)};
            const double half[3]{InHalf.X, InHalf.Y, InHalf.Z};

            double enter{0.0};
            double leave{1.0};
            // 「最大进入时刻」的那根轴就是命中法线的来源。tEnter 相等时**先到先得**（轴序固定 ⇒ 确定性）。
            double bestEnter{0.0};
            double bestRadius{0.0};
            Vec3d bestAxis{};
            bool hasBest{false};
            // 起点已互穿时没有任何轴把进入时刻推过 0：退到**静态重叠最小**的轴（MTV，与重叠查询选法线
            // 同一口径）。必须对**所有轴**取最小，而不只是位移与之垂直的那些：否则巨大的地面 AABB（水平
            // 半长几十米）会让"最大进入时刻"落到一根几乎水平的轴上，报出几米的假穿透，Slide 随之把角色
            // 弹飞（骨头跟随的脚盒一步内插进地面时必然触发）。
            double startOverlap{0.0};
            Vec3d startAxis{};
            bool hasStart{false};

            const auto consider = [&](Vec3d InAxis) -> bool
            {
                const double lengthSquared{LengthSquared(InAxis)};
                if (!(lengthSquared > GeometryEpsilon))
                {
                    // 与盒轴平行的 AABB 轴叉积退化：该轴由盒轴 / 世界轴本身覆盖，跳过。
                    return true;
                }
                InAxis = Scale(InAxis, 1.0 / std::sqrt(lengthSquared));
                double boxRadius{0.0};
                for (int index = 0; index < 3; ++index)
                {
                    boxRadius += half[index] * std::fabs(Dot(boxAxes[index], InAxis));
                }
                const double aabbRadius{(aabbHalf.X * std::fabs(InAxis.X)) + (aabbHalf.Y * std::fabs(InAxis.Y)) +
                                        (aabbHalf.Z * std::fabs(InAxis.Z))};
                const double radius{boxRadius + aabbRadius};
                const double offset{Dot(relative, InAxis)};
                // 起点静态重叠：所有轴里最小的那个就是 MTV 轴（起点已互穿时用它）。
                const double overlapAtStart{radius - std::fabs(offset)};
                if ((overlapAtStart > 0.0) && (!hasStart || (overlapAtStart < startOverlap)))
                {
                    hasStart = true;
                    startOverlap = overlapAtStart;
                    startAxis = (offset < 0.0) ? Scale(InAxis, -1.0) : InAxis;
                }
                const double velocity{Dot(InDisplacement, InAxis)};
                if (!(std::fabs(velocity) > GeometryEpsilon))
                {
                    // 位移与该轴垂直：重叠关系不随 t 变化，只需静态判交。
                    return !(std::fabs(offset) > radius);
                }
                double tEnter{(-radius - offset) / velocity};
                double tExit{(radius - offset) / velocity};
                if (tEnter > tExit)
                {
                    const double temporary{tEnter};
                    tEnter = tExit;
                    tExit = temporary;
                }
                if (!hasBest || (tEnter > bestEnter))
                {
                    hasBest = true;
                    bestEnter = tEnter;
                    bestRadius = radius;
                    bestAxis = InAxis;
                }
                if (tEnter > enter)
                {
                    enter = tEnter;
                }
                if (tExit < leave)
                {
                    leave = tExit;
                }
                return !(enter > leave);
            };

            for (int index = 0; index < 3; ++index)
            {
                if (!consider(boxAxes[index]) || !consider(worldAxes[index]))
                {
                    return SweepCandidate{};
                }
            }
            for (int boxAxis = 0; boxAxis < 3; ++boxAxis)
            {
                for (int worldAxis = 0; worldAxis < 3; ++worldAxis)
                {
                    if (!consider(Cross(boxAxes[boxAxis], worldAxes[worldAxis])))
                    {
                        return SweepCandidate{};
                    }
                }
            }
            if ((leave < 0.0) || (enter > 1.0) || (enter > leave))
            {
                return SweepCandidate{};
            }

            const double tau{ClampDouble(enter, 0.0, 1.0)};
            Vec3d normal{};
            double penetration{0.0};
            if (hasStart && (enter <= GeometryEpsilon))
            {
                // 起点已互穿：用静态 MTV 轴（最小重叠），不用"最大进入时刻"轴。
                normal = startAxis;
                penetration = startOverlap;
            }
            else if (hasBest)
            {
                // 法线取「最大进入时刻」的轴，方向与运动相对、指向盒：命中时刻盒心在该轴的哪一侧，
                // 法线就指向哪一侧（起点已互穿时取起点那一侧，与重叠查询同约定）。
                const double projection{Dot(relative, bestAxis) + (Dot(InDisplacement, bestAxis) * tau)};
                normal = (projection < 0.0) ? Scale(bestAxis, -1.0) : bestAxis;
                penetration = bestRadius - std::fabs(projection);
            }
            else
            {
                normal = hasStart ? startAxis : MakeVec(0.0, 0.0, 1.0);
                penetration = hasStart ? startOverlap : 0.0;
            }
            if (penetration < 0.0)
            {
                penetration = 0.0;
            }

            const Vec3d at{Add(InStart, Scale(InDisplacement, tau))};
            SphereOverlap overlap{};
            overlap.Normal = Normalize(normal);
            overlap.Penetration = penetration;
            overlap.Point = MakeVec(ClampDouble(at.X, InMin.X, InMax.X),
                                    ClampDouble(at.Y, InMin.Y, InMax.Y),
                                    ClampDouble(at.Z, InMin.Z, InMax.Z));
            return MakeSweepHit(overlap, tau);
        }

        /**
         * @brief 平移定向盒对**三角面**的精确扫掠（vNext Stage 4，修 D-7）。
         *
         * 与 @ref OrientedBoxTriangleOverlap **同一组 13 根分离轴**（3 盒轴 + 1 三角面法线 +
         * 9 = 盒轴 × 三角边），但每根轴解成**进入 / 离开时刻区间**再取交集——与
         * @ref SweepOrientedBoxAabb 的算法完全同形。全部在**盒局部系**里算（盒 = 以原点为中心的
         * AABB），因此三角区间中点随相对运动线性变化，盒心恒在原点。
         *
         * **为什么必须精确（D-7）**：此前盒扫掠在三角面上回落**外接球**。脚趾盒竖直半厚仅 0.024 m，
         * 而外接球半径约 0.075 m ⇒ 扫掠在坡面上方 **≈145 mm** 就接住身体，于是位置层把角色**托在
         * 坡面之上**；接触查询（本身已支持三角面）永远拿不到接触点（实测 `pointCount == 0`）。
         * 这不是"保守近似"的问题，而是**位置层与接触层对同一张坡面给出不同答案**——正是 §9.3 说的
         * "停在 [扫掠面, 查询面] 带里、带内没有放置法则"。
         *
         * 轴序固定、闭式、不迭代 ⇒ 同一输入逐位相同（规范 §5.1 A3）。
         */
        [[nodiscard]] SweepCandidate SweepOrientedBoxTriangle(const RotationBasis& InBasis,
                                                              const Vec3d& InStart,
                                                              const Vec3d& InDisplacement,
                                                              const Vec3d& InHalf,
                                                              const Vec3d& InA,
                                                              const Vec3d& InB,
                                                              const Vec3d& InC) noexcept
        {
            // 盒局部系：三角形顶点相对**起点盒心**，位移也变换进来。
            const Vec3d a{ToBoxLocal(InBasis, Sub(InA, InStart))};
            const Vec3d b{ToBoxLocal(InBasis, Sub(InB, InStart))};
            const Vec3d c{ToBoxLocal(InBasis, Sub(InC, InStart))};
            const Vec3d displacement{ToBoxLocal(InBasis, InDisplacement)};
            const Vec3d boxAxes[3]{MakeVec(1.0, 0.0, 0.0), MakeVec(0.0, 1.0, 0.0), MakeVec(0.0, 0.0, 1.0)};
            const Vec3d edges[3]{Sub(b, a), Sub(c, b), Sub(a, c)};
            const double half[3]{InHalf.X, InHalf.Y, InHalf.Z};

            double enter{0.0};
            double leave{1.0};
            double bestEnter{0.0};
            double bestRadius{0.0};
            double bestOffset{0.0};
            double bestVelocity{0.0};
            Vec3d bestAxis{};
            bool hasBest{false};
            double startOverlap{0.0};
            Vec3d startAxis{};
            bool hasStart{false};

            const auto consider = [&](Vec3d InAxis) -> bool
            {
                const double lengthSquared{LengthSquared(InAxis)};
                if (!(lengthSquared > GeometryEpsilon))
                {
                    // 退化轴（平行叉积）：由盒轴 / 面法线本身覆盖，跳过。
                    return true;
                }
                InAxis = Scale(InAxis, 1.0 / std::sqrt(lengthSquared));
                const double boxRadius{(half[0] * std::fabs(InAxis.X)) + (half[1] * std::fabs(InAxis.Y)) +
                                       (half[2] * std::fabs(InAxis.Z))};
                const double p0{Dot(InAxis, a)};
                const double p1{Dot(InAxis, b)};
                const double p2{Dot(InAxis, c)};
                double triangleMin{p0 < p1 ? p0 : p1};
                triangleMin = triangleMin < p2 ? triangleMin : p2;
                double triangleMax{p0 > p1 ? p0 : p1};
                triangleMax = triangleMax > p2 ? triangleMax : p2;
                const double offset{(triangleMax + triangleMin) * 0.5};
                const double radius{boxRadius + ((triangleMax - triangleMin) * 0.5)};
                // 起点静态重叠：取所有轴里**最小重叠**的那根作 MTV，与 SweepOrientedBoxAabb 同口径。
                const double overlapAtStart{radius - std::fabs(offset)};
                if ((overlapAtStart > 0.0) && (!hasStart || (overlapAtStart < startOverlap)))
                {
                    hasStart = true;
                    startOverlap = overlapAtStart;
                    startAxis = (offset > 0.0) ? Scale(InAxis, -1.0) : InAxis;
                }
                // 相对速度取**三角形相对盒**的方向（-位移），于是形式与 SweepOrientedBoxAabb 完全一致：
                // |offset + velocity·t| ≤ radius。
                const double velocity{-Dot(displacement, InAxis)};
                if (!(std::fabs(velocity) > GeometryEpsilon))
                {
                    return !(std::fabs(offset) > radius);
                }
                double tEnter{(-radius - offset) / velocity};
                double tExit{(radius - offset) / velocity};
                if (tEnter > tExit)
                {
                    const double temporary{tEnter};
                    tEnter = tExit;
                    tExit = temporary;
                }
                if (!hasBest || (tEnter > bestEnter))
                {
                    hasBest = true;
                    bestEnter = tEnter;
                    bestRadius = radius;
                    bestAxis = InAxis;
                    bestOffset = offset;
                    bestVelocity = velocity;
                }
                if (tEnter > enter)
                {
                    enter = tEnter;
                }
                if (tExit < leave)
                {
                    leave = tExit;
                }
                return !(enter > leave);
            };

            for (int index = 0; index < 3; ++index)
            {
                if (!consider(boxAxes[index]))
                {
                    return SweepCandidate{};
                }
            }
            if (!consider(Cross(Sub(b, a), Sub(c, a))))
            {
                return SweepCandidate{};
            }
            for (int boxAxis = 0; boxAxis < 3; ++boxAxis)
            {
                for (int edge = 0; edge < 3; ++edge)
                {
                    if (!consider(Cross(boxAxes[boxAxis], edges[edge])))
                    {
                        return SweepCandidate{};
                    }
                }
            }
            if ((leave < 0.0) || (enter > 1.0) || (enter > leave))
            {
                return SweepCandidate{};
            }

            const double tau{ClampDouble(enter, 0.0, 1.0)};
            Vec3d normal{};
            double penetration{0.0};
            if (hasStart && (enter <= GeometryEpsilon))
            {
                // 起点已互穿：用静态 MTV 轴（最小重叠），不用"最大进入时刻"轴。
                normal = startAxis;
                penetration = startOverlap;
            }
            else if (hasBest)
            {
                // 命中时刻三角区间中点在最佳轴上的投影；它在哪一侧，法线就指向**另一侧**
                // （离开表面、指向盒）——与 OrientedBoxTriangleOverlap 的 bestAxis 约定一致。
                const double projection{bestOffset + (bestVelocity * tau)};
                normal = (projection > 0.0) ? Scale(bestAxis, -1.0) : bestAxis;
                penetration = bestRadius - std::fabs(projection);
            }
            else
            {
                normal = hasStart ? startAxis : MakeVec(0.0, 0.0, 1.0);
                penetration = hasStart ? startOverlap : 0.0;
            }
            if (penetration < 0.0)
            {
                penetration = 0.0;
            }

            // **法线必须转回世界系**：本函数整段在盒局部系里算（盒 = 原点处的 AABB，三角形顶点与位移
            // 都变了进去），所以 @c normal / @c startAxis 都是**局部**轴。@ref OrientedBoxTriangleOverlap
            // 的最后一步就是 @c ToBoxWorld（见其 501 行），这里漏掉了它——于是返回的法线被当成世界系
            // 使用：坡面法线 n 的局部分量是 (n·X̂, n·Ŷ, n·Ẑ)，实测 nz = −0.017 / −0.119（真值 +0.985）。
            // 后果是 §9.7 支撑表的 @c hit.NormalZ > 0 门把命中的坡面判成"不是可站立面"，脚部**永不接地**
            // （余量 = 盒底，实测），而 Step() 的去穿透也按错误法线推（台阶 / 坡上来回横跳）。
            SphereOverlap overlap{};
            overlap.Normal = ToBoxWorld(InBasis, Normalize(normal));
            overlap.Penetration = penetration;
            overlap.Point = ClosestPointOnTriangle(Add(InStart, Scale(InDisplacement, tau)), InA, InB, InC);
            return MakeSweepHit(overlap, tau);
        }

        /** @return 平移定向盒扫掠的最早命中；退化半长视为未命中。盒 vs AABB 精确，其余图元回退外接球。 */
        [[nodiscard]] PrimitiveSweep SweepOrientedBoxDetailed(const ReferenceWorld& InWorld,
                                                              const RefOrientedBox& InBox,
                                                              const KernelRaw3& InTo) noexcept
        {
            const Vec3d half{ToVec(InBox.HalfExtents)};
            if (!(half.X > 0.0) || !(half.Y > 0.0) || !(half.Z > 0.0))
            {
                return PrimitiveSweep{};
            }
            const RotationBasis basis{
                MakeRotationBasis(InBox.OrientationX, InBox.OrientationY, InBox.OrientationZ, InBox.OrientationW)};
            const Vec3d from{ToVec(InBox.Center)};
            const Vec3d to{ToVec(InTo)};
            const Vec3d displacement{Sub(to, from)};
            const Aabb3 swept{OrientedBoxSweptAabb(basis, from, to, half)};

            PrimitiveSweep best{};
            const auto consider = [&best](const SweepCandidate& InCandidate, const SurfaceAttributes& InSurface) -> void
            {
                if (InCandidate.Hit && (!best.Candidate.Hit || (InCandidate.Tau < best.Candidate.Tau)))
                {
                    best.Candidate = InCandidate;
                    best.Surface = InSurface;
                }
            };

            for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
            {
                const RefBox& box{InWorld.Boxes[index]};
                if (!AabbOverlaps(swept, BoxAabb(box)))
                {
                    continue;
                }
                consider(SweepOrientedBoxAabb(basis, from, displacement, half, ToVec(box.Min), ToVec(box.Max)),
                         AttributesOf(box));
            }

            // 三角面同样**精确**（vNext Stage 4，修 D-7）：与 OrientedBoxTriangleOverlap 同一组 13 根轴。
            // 精确是必须的——保守的外接球回退会在坡面上方约 145 mm 早停，把身体托高，使接触层永远拿不到
            // 接触点（实测 pointCount == 0），从而"位置层够不到站立面"（§9.3 的 2·skin 带）。
            for (std::uint32_t index = 0U; index < InWorld.TriangleCount; ++index)
            {
                const RefTriangle& triangle{InWorld.Triangles[index]};
                if (!AabbOverlaps(swept, TriangleAabb(InWorld, index)))
                {
                    continue;
                }
                consider(SweepOrientedBoxTriangle(
                             basis, from, displacement, half, ToVec(triangle.A), ToVec(triangle.B), ToVec(triangle.C)),
                         TriangleOwnerAttributes(InWorld, index));
            }

            // 球 / 胶囊没有 OBB 解析式：外接球保守回退。
            // **必须同时排除 AABB 与三角面**：它们的精确解已在上面算出，保守命中会把它盖掉。
            const std::int64_t sphereRadius{BoxCircumscribedSphereRadiusRaw(InBox.HalfExtents)};
            if (sphereRadius > 0)
            {
                const PrimitiveSweep fallback{
                    SweepSphereAllDetailed(InWorld, from, to, Meters(sphereRadius), false, false)};
                consider(fallback.Candidate, fallback.Surface);
            }
            return best;
        }

        /** @return 球扫掠的最早命中（半径非正视为未命中）；命中带表面属性。 */
        [[nodiscard]] PrimitiveSweep SweepSphereDetailed(const ReferenceWorld& InWorld,
                                                         const KernelRaw3& InFrom,
                                                         const KernelRaw3& InTo,
                                                         std::int64_t InRadius) noexcept
        {
            if (InRadius <= 0)
            {
                return PrimitiveSweep{};
            }
            return SweepSphereAllDetailed(InWorld, ToVec(InFrom), ToVec(InTo), Meters(InRadius));
        }

        /** @return 胶囊扫掠的最早命中（半径非正视为未命中）；命中带表面属性。 */
        [[nodiscard]] PrimitiveSweep SweepCapsuleDetailed(const ReferenceWorld& InWorld,
                                                          const KernelRaw3& InFromA,
                                                          const KernelRaw3& InFromB,
                                                          const KernelRaw3& InToA,
                                                          const KernelRaw3& InToB,
                                                          std::int64_t InRadius) noexcept
        {
            if (InRadius <= 0)
            {
                return PrimitiveSweep{};
            }
            const double radius{Meters(InRadius)};
            // 粗筛只做一次：9 个采样球的扫掠并集 AABB 覆盖整颗胶囊的扫掠体积。
            const Aabb3 capsuleSwept{
                CapsuleSweptAabb(ToVec(InFromA), ToVec(InFromB), ToVec(InToA), ToVec(InToB), radius)};
            std::uint32_t boxMask{0U};
            for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
            {
                if (AabbOverlaps(capsuleSwept, BoxAabb(InWorld.Boxes[index])))
                {
                    boxMask |= (1U << index);
                }
            }
            std::uint64_t triangleMask{0ULL};
            for (std::uint32_t index = 0U; index < InWorld.TriangleCount; ++index)
            {
                if (AabbOverlaps(capsuleSwept, TriangleAabb(InWorld, index)))
                {
                    triangleMask |= (1ULL << index);
                }
            }

            PrimitiveSweep best{};
            for (std::uint32_t sample = 0U; sample < CapsuleSampleCount; ++sample)
            {
                const PrimitiveSweep candidate{
                    SweepSphereAllDetailed(InWorld,
                                           ToVec(CapsuleAxisSample(InFromA, InFromB, sample)),
                                           ToVec(CapsuleAxisSample(InToA, InToB, sample)),
                                           radius,
                                           true,
                                           true,
                                           boxMask,
                                           triangleMask)};
                if (candidate.Candidate.Hit && (!best.Candidate.Hit || (candidate.Candidate.Tau < best.Candidate.Tau)))
                {
                    best = candidate;
                }
            }
            return best;
        }
    }  // namespace

    bool AddBox(ReferenceWorld& InOutWorld,
                const KernelRaw3& InMin,
                const KernelRaw3& InMax,
                std::uint32_t InPrimitiveId,
                std::uint16_t InMaterial,
                std::uint16_t InFlags,
                const KernelRaw3& InSurfaceVelocity) noexcept
    {
        if (InOutWorld.BoxCount >= MaxGeometryBoxes)
        {
            return false;
        }
        if ((InMin.X > InMax.X) || (InMin.Y > InMax.Y) || (InMin.Z > InMax.Z))
        {
            return false;
        }
        RefBox box{};
        box.Header.PrimitiveId = InPrimitiveId;
        box.Header.Material = InMaterial;
        box.Header.Flags = InFlags;
        box.Min = InMin;
        box.Max = InMax;
        // 内核系入口收的已经是 1/2^16 m/s 量子，只做饱和收窄，不做宿主 1/256 换算。
        box.Velocity.X = SaturateToInt32(InSurfaceVelocity.X);
        box.Velocity.Y = SaturateToInt32(InSurfaceVelocity.Y);
        box.Velocity.Z = SaturateToInt32(InSurfaceVelocity.Z);
        InOutWorld.Boxes[InOutWorld.BoxCount] = box;
        ++InOutWorld.BoxCount;
        return true;
    }

    bool AddSphere(ReferenceWorld& InOutWorld,
                   const KernelRaw3& InCenter,
                   std::int64_t InRadius,
                   std::uint32_t InPrimitiveId,
                   std::uint16_t InMaterial,
                   std::uint16_t InFlags,
                   const KernelRaw3& InSurfaceVelocity) noexcept
    {
        if ((InOutWorld.SphereCount >= MaxGeometrySpheres) || (InRadius <= 0))
        {
            return false;
        }
        RefSphere sphere{};
        sphere.Header.PrimitiveId = InPrimitiveId;
        sphere.Header.Material = InMaterial;
        sphere.Header.Flags = InFlags;
        sphere.Center = InCenter;
        sphere.Radius = InRadius;
        sphere.Velocity.X = SaturateToInt32(InSurfaceVelocity.X);
        sphere.Velocity.Y = SaturateToInt32(InSurfaceVelocity.Y);
        sphere.Velocity.Z = SaturateToInt32(InSurfaceVelocity.Z);
        InOutWorld.Spheres[InOutWorld.SphereCount] = sphere;
        ++InOutWorld.SphereCount;
        return true;
    }

    bool AddCapsule(ReferenceWorld& InOutWorld,
                    const KernelRaw3& InA,
                    const KernelRaw3& InB,
                    std::int64_t InRadius,
                    std::uint32_t InPrimitiveId,
                    std::uint16_t InMaterial,
                    std::uint16_t InFlags,
                    const KernelRaw3& InSurfaceVelocity) noexcept
    {
        if ((InOutWorld.CapsuleCount >= MaxGeometryCapsules) || (InRadius <= 0))
        {
            return false;
        }
        if ((InA.X == InB.X) && (InA.Y == InB.Y) && (InA.Z == InB.Z))
        {
            return false;
        }
        RefCapsule capsule{};
        capsule.Header.PrimitiveId = InPrimitiveId;
        capsule.Header.Material = InMaterial;
        capsule.Header.Flags = InFlags;
        capsule.A = InA;
        capsule.B = InB;
        capsule.Radius = InRadius;
        capsule.Velocity.X = SaturateToInt32(InSurfaceVelocity.X);
        capsule.Velocity.Y = SaturateToInt32(InSurfaceVelocity.Y);
        capsule.Velocity.Z = SaturateToInt32(InSurfaceVelocity.Z);
        InOutWorld.Capsules[InOutWorld.CapsuleCount] = capsule;
        ++InOutWorld.CapsuleCount;
        return true;
    }

    std::uint32_t AddMesh(ReferenceWorld& InOutWorld,
                          std::uint32_t InPrimitiveId,
                          std::uint16_t InMaterial,
                          std::uint16_t InFlags,
                          const KernelRaw3& InSurfaceVelocity) noexcept
    {
        if (InOutWorld.MeshCount >= MaxGeometryMeshes)
        {
            return MaxGeometryMeshes;
        }
        RefMesh mesh{};
        mesh.Header.PrimitiveId = InPrimitiveId;
        mesh.Header.Material = InMaterial;
        mesh.Header.Flags = InFlags;
        mesh.FirstTriangle = InOutWorld.TriangleCount;
        mesh.TriangleCount = 0U;
        mesh.Velocity.X = SaturateToInt32(InSurfaceVelocity.X);
        mesh.Velocity.Y = SaturateToInt32(InSurfaceVelocity.Y);
        mesh.Velocity.Z = SaturateToInt32(InSurfaceVelocity.Z);
        const std::uint32_t index{InOutWorld.MeshCount};
        InOutWorld.Meshes[index] = mesh;
        ++InOutWorld.MeshCount;
        return index;
    }

    bool AddMeshTriangle(ReferenceWorld& InOutWorld,
                         std::uint32_t InMeshIndex,
                         const KernelRaw3& InA,
                         const KernelRaw3& InB,
                         const KernelRaw3& InC) noexcept
    {
        if (InMeshIndex >= InOutWorld.MeshCount)
        {
            return false;
        }
        if (InOutWorld.TriangleCount >= MaxGeometryTriangles)
        {
            return false;
        }
        // 只允许按创建顺序、连续地往本实例追加，否则共享数组会被别的实例切断。
        if ((InOutWorld.Meshes[InMeshIndex].FirstTriangle + InOutWorld.Meshes[InMeshIndex].TriangleCount) !=
            InOutWorld.TriangleCount)
        {
            return false;
        }
        RefTriangle triangle{};
        triangle.A = InA;
        triangle.B = InB;
        triangle.C = InC;
        const std::uint32_t index{InOutWorld.TriangleCount};
        InOutWorld.Triangles[index] = triangle;
        InOutWorld.TriangleMin[index] = KernelRaw3{
            std::min({InA.X, InB.X, InC.X}), std::min({InA.Y, InB.Y, InC.Y}), std::min({InA.Z, InB.Z, InC.Z})};
        InOutWorld.TriangleMax[index] = KernelRaw3{
            std::max({InA.X, InB.X, InC.X}), std::max({InA.Y, InB.Y, InC.Y}), std::max({InA.Z, InB.Z, InC.Z})};
        ++InOutWorld.TriangleCount;
        ++InOutWorld.Meshes[InMeshIndex].TriangleCount;
        return true;
    }

    bool SetMaterialFriction(ReferenceWorld& InOutWorld, std::uint32_t InMaterial, std::uint16_t InFrictionRaw) noexcept
    {
        if (InMaterial >= MaxMaterialEntries)
        {
            return false;
        }
        InOutWorld.MaterialFrictionRaw[InMaterial] = InFrictionRaw;
        if ((InMaterial + 1U) > InOutWorld.MaterialCount)
        {
            InOutWorld.MaterialCount = InMaterial + 1U;
        }
        return true;
    }

    void OverlapSphere(const ReferenceWorld& InWorld,
                       const KernelRaw3& InCenter,
                       std::int64_t InRadius,
                       RefContactBuffer& OutContacts) noexcept
    {
        OutContacts.Count = 0U;
        if (InRadius <= 0)
        {
            return;
        }
        const Vec3d center{ToVec(InCenter)};
        const double radius{Meters(InRadius)};
        const Aabb3 bounds{SweptSphereAabb(center, center, radius)};
        SphereOverlap overlap{};
        for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
        {
            const RefBox& box{InWorld.Boxes[index]};
            if (!AabbOverlaps(bounds, BoxAabb(box)))
            {
                continue;
            }
            if (SphereBoxOverlap(box, center, radius, overlap))
            {
                PushContact(OutContacts,
                            MakeContact(box.Header.PrimitiveId,
                                        box.Header.Material,
                                        box.Header.Flags,
                                        overlap,
                                        box.Velocity.X,
                                        box.Velocity.Y,
                                        box.Velocity.Z));
            }
        }
        for (std::uint32_t index = 0U; index < InWorld.SphereCount; ++index)
        {
            const RefSphere& sphere{InWorld.Spheres[index]};
            if (SphereSphereOverlap(center, radius, ToVec(sphere.Center), Meters(sphere.Radius), overlap))
            {
                PushContact(OutContacts,
                            MakeContact(sphere.Header.PrimitiveId,
                                        sphere.Header.Material,
                                        sphere.Header.Flags,
                                        overlap,
                                        sphere.Velocity.X,
                                        sphere.Velocity.Y,
                                        sphere.Velocity.Z));
            }
        }
        for (std::uint32_t index = 0U; index < InWorld.CapsuleCount; ++index)
        {
            const RefCapsule& capsule{InWorld.Capsules[index]};
            if (SphereCapsuleOverlap(
                    ToVec(capsule.A), ToVec(capsule.B), Meters(capsule.Radius), center, radius, overlap))
            {
                PushContact(OutContacts,
                            MakeContact(capsule.Header.PrimitiveId,
                                        capsule.Header.Material,
                                        capsule.Header.Flags,
                                        overlap,
                                        capsule.Velocity.X,
                                        capsule.Velocity.Y,
                                        capsule.Velocity.Z));
            }
        }
        for (std::uint32_t MeshIndex = 0U; MeshIndex < InWorld.MeshCount; ++MeshIndex)
        {
            const RefMesh& mesh{InWorld.Meshes[MeshIndex]};
            for (std::uint32_t triangle = 0U; triangle < mesh.TriangleCount; ++triangle)
            {
                const RefTriangle& geometry{InWorld.Triangles[mesh.FirstTriangle + triangle]};
                if (SphereTriangleOverlap(geometry, center, radius, overlap))
                {
                    PushContact(OutContacts,
                                MakeContact(mesh.Header.PrimitiveId,
                                            mesh.Header.Material,
                                            mesh.Header.Flags,
                                            overlap,
                                            mesh.Velocity.X,
                                            mesh.Velocity.Y,
                                            mesh.Velocity.Z));
                }
            }
        }
    }

    void OverlapCapsule(const ReferenceWorld& InWorld,
                        const KernelRaw3& InA,
                        const KernelRaw3& InB,
                        std::int64_t InRadius,
                        RefContactBuffer& OutContacts) noexcept
    {
        OutContacts.Count = 0U;
        if (InRadius <= 0)
        {
            return;
        }
        RefContactBuffer SampleBuffer{};
        for (std::uint32_t sample = 0U; sample < CapsuleSampleCount; ++sample)
        {
            const KernelRaw3 center{CapsuleAxisSample(InA, InB, sample)};
            OverlapSphere(InWorld, center, InRadius, SampleBuffer);
            for (std::uint32_t index = 0U; index < SampleBuffer.Count; ++index)
            {
                PushContact(OutContacts, SampleBuffer.Contacts[index]);
            }
        }
    }

    void OverlapOrientedBox(const ReferenceWorld& InWorld,
                            const RefOrientedBox& InBox,
                            RefContactBuffer& OutContacts) noexcept
    {
        OutContacts.Count = 0U;
        const Vec3d half{ToVec(InBox.HalfExtents)};
        if (!(half.X > 0.0) || !(half.Y > 0.0) || !(half.Z > 0.0))
        {
            return;
        }
        const RotationBasis basis{
            MakeRotationBasis(InBox.OrientationX, InBox.OrientationY, InBox.OrientationZ, InBox.OrientationW)};
        const Vec3d center{ToVec(InBox.Center)};
        const Aabb3 bounds{OrientedBoxSweptAabb(basis, center, center, half)};

        // 盒在局部系里是 [-half, +half] 的轴对齐盒：静态球与胶囊采样都归约到它，复用球-盒重叠。
        RefBox localBox{};
        localBox.Min = KernelRaw3{-InBox.HalfExtents.X, -InBox.HalfExtents.Y, -InBox.HalfExtents.Z};
        localBox.Max = KernelRaw3{InBox.HalfExtents.X, InBox.HalfExtents.Y, InBox.HalfExtents.Z};

        const auto considerSphere =
            [&OutContacts, &basis, &center, &localBox](
                const Vec3d& InSphereCenter, double InRadius, const SurfaceAttributes& InSurface) -> void
        {
            const Vec3d local{ToBoxLocal(basis, Sub(InSphereCenter, center))};
            SphereOverlap candidate{};
            if (!SphereBoxOverlap(localBox, local, InRadius, candidate))
            {
                return;
            }
            // SphereBoxOverlap 的法线从盒指向球（背离角色）；这里要离开**静态**表面、指向盒。
            candidate.Normal = Scale(candidate.Normal, -1.0);
            const Vec3d pointLocal{Add(local, Scale(candidate.Normal, InRadius))};
            candidate.Normal = ToBoxWorld(basis, candidate.Normal);
            candidate.Point = Add(center, ToBoxWorld(basis, pointLocal));
            PushContact(OutContacts,
                        MakeContact(InSurface.PrimitiveId,
                                    InSurface.Material,
                                    InSurface.Flags,
                                    candidate,
                                    InSurface.VelocityX,
                                    InSurface.VelocityY,
                                    InSurface.VelocityZ));
        };

        SphereOverlap overlap{};
        for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
        {
            const RefBox& box{InWorld.Boxes[index]};
            if (!AabbOverlaps(bounds, BoxAabb(box)))
            {
                continue;
            }
            if (OrientedBoxAabbOverlap(basis, center, half, ToVec(box.Min), ToVec(box.Max), overlap))
            {
                PushContact(OutContacts,
                            MakeContact(box.Header.PrimitiveId,
                                        box.Header.Material,
                                        box.Header.Flags,
                                        overlap,
                                        box.Velocity.X,
                                        box.Velocity.Y,
                                        box.Velocity.Z));
            }
        }
        for (std::uint32_t index = 0U; index < InWorld.SphereCount; ++index)
        {
            const RefSphere& sphere{InWorld.Spheres[index]};
            considerSphere(ToVec(sphere.Center), Meters(sphere.Radius), AttributesOf(sphere));
        }
        for (std::uint32_t index = 0U; index < InWorld.CapsuleCount; ++index)
        {
            const RefCapsule& capsule{InWorld.Capsules[index]};
            const SurfaceAttributes surface{AttributesOf(capsule)};
            const double radius{Meters(capsule.Radius)};
            for (std::uint32_t sample = 0U; sample < CapsuleSampleCount; ++sample)
            {
                considerSphere(ToVec(CapsuleAxisSample(capsule.A, capsule.B, sample)), radius, surface);
            }
        }
        for (std::uint32_t index = 0U; index < InWorld.TriangleCount; ++index)
        {
            const RefTriangle& triangle{InWorld.Triangles[index]};
            if (!AabbOverlaps(bounds, TriangleAabb(InWorld, index)))
            {
                continue;
            }
            if (OrientedBoxTriangleOverlap(
                    basis, center, half, ToVec(triangle.A), ToVec(triangle.B), ToVec(triangle.C), overlap))
            {
                const SurfaceAttributes surface{TriangleOwnerAttributes(InWorld, index)};
                PushContact(OutContacts,
                            MakeContact(surface.PrimitiveId,
                                        surface.Material,
                                        surface.Flags,
                                        overlap,
                                        surface.VelocityX,
                                        surface.VelocityY,
                                        surface.VelocityZ));
            }
        }
    }

    Contacts::SweepHit SweepSphere(const ReferenceWorld& InWorld,
                                   const KernelRaw3& InFrom,
                                   const KernelRaw3& InTo,
                                   std::int64_t InRadius) noexcept
    {
        if (InRadius <= 0)
        {
            return Contacts::SweepHit{};
        }
        return ToSweepHit(SweepSphereDetailed(InWorld, InFrom, InTo, InRadius).Candidate);
    }

    Contacts::SweepHit SweepCapsule(const ReferenceWorld& InWorld,
                                    const KernelRaw3& InFromA,
                                    const KernelRaw3& InFromB,
                                    const KernelRaw3& InToA,
                                    const KernelRaw3& InToB,
                                    std::int64_t InRadius) noexcept
    {
        return ToSweepHit(SweepCapsuleDetailed(InWorld, InFromA, InFromB, InToA, InToB, InRadius).Candidate);
    }

    std::int64_t BoxCircumscribedSphereRadiusRaw(const KernelRaw3& InHalfExtents) noexcept
    {
        // 在**原始定标整数**上开方并向上取整：与旧的 FillSnapshot 盒扫掠回退逐位一致，避免换算到米
        // 再量化回来引入约定相关的舍入差。
        const double x{static_cast<double>(InHalfExtents.X)};
        const double y{static_cast<double>(InHalfExtents.Y)};
        const double z{static_cast<double>(InHalfExtents.Z)};
        return static_cast<std::int64_t>(std::ceil(std::sqrt((x * x) + (y * y) + (z * z))));
    }

    Contacts::SweepHit SweepOrientedBox(const ReferenceWorld& InWorld,
                                        const RefOrientedBox& InBox,
                                        const KernelRaw3& InTo) noexcept
    {
        return ToSweepHit(SweepOrientedBoxDetailed(InWorld, InBox, InTo).Candidate);
    }

    ProbeQueryReport FillSnapshotFromProbeBatch(const ReferenceWorld& InWorld,
                                                const Contacts::ProbeRequestBatch& InBatch,
                                                Contacts::CollisionSnapshot& InOutSnapshot) noexcept
    {
        ProbeQueryReport report{};
        if (!Contacts::IsProbeBatchValid(InBatch))
        {
            return report;
        }
        const std::uint64_t tick{InOutSnapshot.Tick};
        Contacts::ResetSnapshot(InOutSnapshot);
        InOutSnapshot.Tick = tick;
        InOutSnapshot.Flags = Contacts::WithFlag(InOutSnapshot.Flags, Contacts::SnapshotFlag::HasStableIds);

        RefContactBuffer contacts{};
        for (std::uint32_t request = 0U; request < InBatch.Count; ++request)
        {
            ++report.Requests;
            const bool boxShape{InBatch.ShapeKinds[request] == Contacts::ShapeKind::Box};
            const bool hasSize{boxShape
                                   ? ((InBatch.BoxHalfExtentsX[request] > 0) &&
                                      (InBatch.BoxHalfExtentsY[request] > 0) && (InBatch.BoxHalfExtentsZ[request] > 0))
                                   : (InBatch.Radius[request] > 0)};
            // 只跳过 @c Containment（规范 §9.2 role）：@c ContactProbe 与 @c Both 都写接触——
            // @c Both 是"一个子体、两种查询"，包含层的 Sweep 由宿主在位置层另行执行，不在这里。
            if ((InBatch.Role[request] == Contacts::ProbeRole::Containment) || !hasSize)
            {
                continue;
            }
            const KernelRaw3 position{
                InBatch.PositionX[request], InBatch.PositionY[request], InBatch.PositionZ[request]};
            if (InBatch.ShapeKinds[request] == Contacts::ShapeKind::Capsule)
            {
                const std::int64_t HalfHeight{InBatch.CapsuleHalfHeight[request]};
                const KernelRaw3 a{position.X, position.Y, position.Z - HalfHeight};
                const KernelRaw3 b{position.X, position.Y, position.Z + HalfHeight};
                OverlapCapsule(InWorld, a, b, InBatch.Radius[request], contacts);
            }
            else if (boxShape)
            {
                RefOrientedBox box{};
                box.Center = position;
                box.HalfExtents = KernelRaw3{InBatch.BoxHalfExtentsX[request],
                                             InBatch.BoxHalfExtentsY[request],
                                             InBatch.BoxHalfExtentsZ[request]};
                box.OrientationX = InBatch.OrientationX[request];
                box.OrientationY = InBatch.OrientationY[request];
                box.OrientationZ = InBatch.OrientationZ[request];
                box.OrientationW = InBatch.OrientationW[request];
                OverlapOrientedBox(InWorld, box, contacts);
            }
            else
            {
                OverlapSphere(InWorld, position, InBatch.Radius[request], contacts);
            }

            if ((InBatch.QueryKinds[request] == Contacts::QueryKind::Sweep) && (contacts.Count == 0U))
            {
                // 末端重叠为空时，用本步起点 → 终点的解析扫掠补一条接触（薄墙 / 高速的关键路径）。
                // 扫掠**按请求的形状**做：胶囊请求按球扫会漏掉轴线两端各约半个胶囊长度。
                const KernelRaw3 previous{InBatch.PreviousPositionX[request],
                                          InBatch.PreviousPositionY[request],
                                          InBatch.PreviousPositionZ[request]};
                PrimitiveSweep swept{};
                if (InBatch.ShapeKinds[request] == Contacts::ShapeKind::Capsule)
                {
                    const std::int64_t HalfHeight{InBatch.CapsuleHalfHeight[request]};
                    swept = SweepCapsuleDetailed(InWorld,
                                                 KernelRaw3{previous.X, previous.Y, previous.Z - HalfHeight},
                                                 KernelRaw3{previous.X, previous.Y, previous.Z + HalfHeight},
                                                 KernelRaw3{position.X, position.Y, position.Z - HalfHeight},
                                                 KernelRaw3{position.X, position.Y, position.Z + HalfHeight},
                                                 InBatch.Radius[request]);
                }
                else if (boxShape)
                {
                    // 盒扫掠走**精确**的扫掠 SAT（规范 §9.2 localShape: Box）：半长与姿态是查询体积
                    // （物理 + 皮肤）那一行，AABB 精确、其余图元才回落外接球。
                    RefOrientedBox box{};
                    box.Center = previous;
                    box.HalfExtents = KernelRaw3{InBatch.BoxHalfExtentsX[request],
                                                 InBatch.BoxHalfExtentsY[request],
                                                 InBatch.BoxHalfExtentsZ[request]};
                    box.OrientationX = InBatch.OrientationX[request];
                    box.OrientationY = InBatch.OrientationY[request];
                    box.OrientationZ = InBatch.OrientationZ[request];
                    box.OrientationW = InBatch.OrientationW[request];
                    swept = SweepOrientedBoxDetailed(InWorld, box, position);
                }
                else
                {
                    swept = SweepSphereDetailed(InWorld, previous, position, InBatch.Radius[request]);
                }
                if (swept.Candidate.Hit)
                {
                    // 走和重叠路径同一个 MakeContact：材质、标志位、表面速度与量化完全一致，
                    // 否则「停在薄墙前」的接触不 SupportCapable、没有摩擦，也不被移动平台带走。
                    SphereOverlap overlap{};
                    overlap.Normal = swept.Candidate.Normal;
                    overlap.Penetration = swept.Candidate.Penetration;
                    overlap.Point = swept.Candidate.Point;
                    PushContact(contacts,
                                MakeContact(swept.Surface.PrimitiveId,
                                            swept.Surface.Material,
                                            swept.Surface.Flags,
                                            overlap,
                                            swept.Surface.VelocityX,
                                            swept.Surface.VelocityY,
                                            swept.Surface.VelocityZ));
                }
            }

            for (std::uint32_t index = 0U; index < contacts.Count; ++index)
            {
                const RefContact& contact{contacts.Contacts[index]};
                Contacts::ContactHot hot{};
                hot.Key.ProbeIndex = InBatch.ProbeIndex[request];
                hot.Key.PrimitiveId = contact.PrimitiveId;
                hot.NormalX = contact.NormalX;
                hot.NormalY = contact.NormalY;
                hot.NormalZ = contact.NormalZ;
                hot.Penetration = SaturateToInt32(contact.Penetration);
                // 重叠查询发生在步末 ⇒ τ = 1.0；扫掠补写的接触亦取保守步末。
                hot.Tau = 1U << Contacts::TauFractionBits;

                Contacts::ContactCold cold{};
                cold.PointX = contact.Point.X;
                cold.PointY = contact.Point.Y;
                cold.PointZ = contact.Point.Z;
                cold.SurfaceVelocityX = contact.SurfaceVelocityX;
                cold.SurfaceVelocityY = contact.SurfaceVelocityY;
                cold.SurfaceVelocityZ = contact.SurfaceVelocityZ;
                cold.Material = contact.Material;
                cold.Flags = contact.Flags;

                const Contacts::ContactPushResult result{
                    Contacts::PushActorContact(InOutSnapshot, InBatch.ActorId[request], hot, cold)};
                if ((result == Contacts::ContactPushResult::Added) || (result == Contacts::ContactPushResult::Replaced))
                {
                    ++report.ContactsWritten;
                }
                else
                {
                    ++report.ContactsDropped;
                }
            }
        }
        return report;
    }

    Contacts::SupportContext MakeSupportContext(const ReferenceWorld& InWorld,
                                                const Physics::VelocityVector& InActorVelocity,
                                                bool InHasActorVelocity) noexcept
    {
        Contacts::SupportContext context{};
        // Up 全 0 让内核回退到它自己的**精确** +Z（Q0.15 无法表示 1.0，写 32767 会让
        // 恰好 45° 的坡度余弦从 23170 掉到 23169 而被误判为「应滑落」；见 SupportFrame.h）。
        context.UpX = 0;
        context.UpY = 0;
        context.UpZ = 0;
        context.ActorVelocityX = Contacts::QuantizeSurfaceVelocity(InActorVelocity.X);
        context.ActorVelocityY = Contacts::QuantizeSurfaceVelocity(InActorVelocity.Y);
        context.ActorVelocityZ = Contacts::QuantizeSurfaceVelocity(InActorVelocity.Z);
        context.HasActorVelocity = InHasActorVelocity ? 1U : 0U;
        if (InWorld.MaterialCount > 0U)
        {
            context.MaterialFrictionCount = InWorld.MaterialCount;
            context.MaterialFrictionRaw = InWorld.MaterialFrictionRaw;
        }
        return context;
    }

    bool GetPrimitiveSurfaceVelocity(const ReferenceWorld& InWorld,
                                     std::uint32_t InPrimitiveId,
                                     Physics::VelocityVector& OutVelocity) noexcept
    {
        const auto assign = [&OutVelocity](std::int32_t InX, std::int32_t InY, std::int32_t InZ) -> bool
        {
            OutVelocity.X = MetersPerSecond(InX);
            OutVelocity.Y = MetersPerSecond(InY);
            OutVelocity.Z = MetersPerSecond(InZ);
            return true;
        };
        for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
        {
            const RefBox& box{InWorld.Boxes[index]};
            if (box.Header.PrimitiveId == InPrimitiveId)
            {
                return assign(box.Velocity.X, box.Velocity.Y, box.Velocity.Z);
            }
        }
        for (std::uint32_t index = 0U; index < InWorld.SphereCount; ++index)
        {
            const RefSphere& sphere{InWorld.Spheres[index]};
            if (sphere.Header.PrimitiveId == InPrimitiveId)
            {
                return assign(sphere.Velocity.X, sphere.Velocity.Y, sphere.Velocity.Z);
            }
        }
        for (std::uint32_t index = 0U; index < InWorld.CapsuleCount; ++index)
        {
            const RefCapsule& capsule{InWorld.Capsules[index]};
            if (capsule.Header.PrimitiveId == InPrimitiveId)
            {
                return assign(capsule.Velocity.X, capsule.Velocity.Y, capsule.Velocity.Z);
            }
        }
        for (std::uint32_t index = 0U; index < InWorld.MeshCount; ++index)
        {
            const RefMesh& mesh{InWorld.Meshes[index]};
            if (mesh.Header.PrimitiveId == InPrimitiveId)
            {
                return assign(mesh.Velocity.X, mesh.Velocity.Y, mesh.Velocity.Z);
            }
        }
        OutVelocity = Physics::VelocityVector{};
        return false;
    }

    bool AddHostBox(ReferenceWorld& InOutWorld,
                    const Contacts::HostConvention& InConvention,
                    const HostBoxRequest& InRequest) noexcept
    {
        const Contacts::RawVector3 minimum{
            Contacts::TransformPositionToKernel(InConvention, InRequest.Min.X, InRequest.Min.Y, InRequest.Min.Z)};
        const Contacts::RawVector3 maximum{
            Contacts::TransformPositionToKernel(InConvention, InRequest.Max.X, InRequest.Max.Y, InRequest.Max.Z)};
        // 表面速度先按约定换到内核系（仍是 1/2^24 刻度），再降到接触契约的 1/2^16 m/s 量子。
        const Contacts::RawVector3 velocity{Contacts::TransformVectorToKernel(
            InConvention, InRequest.SurfaceVelocity.X, InRequest.SurfaceVelocity.Y, InRequest.SurfaceVelocity.Z)};
        // 轴置换把 min/max 的分量重排后可能翻转次序，这里按分量取小 / 取大恢复 AABB 语义。
        KernelRaw3 low{};
        low.X = minimum.X < maximum.X ? minimum.X : maximum.X;
        low.Y = minimum.Y < maximum.Y ? minimum.Y : maximum.Y;
        low.Z = minimum.Z < maximum.Z ? minimum.Z : maximum.Z;
        KernelRaw3 high{};
        high.X = minimum.X < maximum.X ? maximum.X : minimum.X;
        high.Y = minimum.Y < maximum.Y ? maximum.Y : minimum.Y;
        high.Z = minimum.Z < maximum.Z ? maximum.Z : minimum.Z;
        return AddBox(InOutWorld,
                      low,
                      high,
                      InRequest.PrimitiveId,
                      InRequest.Material,
                      InRequest.Flags,
                      KernelSurfaceVelocity{KernelSurfaceVelocityFromHost(velocity.X),
                                            KernelSurfaceVelocityFromHost(velocity.Y),
                                            KernelSurfaceVelocityFromHost(velocity.Z)});
    }

    bool AddHostSphere(ReferenceWorld& InOutWorld,
                       const Contacts::HostConvention& InConvention,
                       const HostSphereRequest& InRequest) noexcept
    {
        const Contacts::RawVector3 center{Contacts::TransformPositionToKernel(
            InConvention, InRequest.Center.X, InRequest.Center.Y, InRequest.Center.Z)};
        const Contacts::RawVector3 velocity{Contacts::TransformVectorToKernel(
            InConvention, InRequest.SurfaceVelocity.X, InRequest.SurfaceVelocity.Y, InRequest.SurfaceVelocity.Z)};
        const std::int64_t radius{
            Contacts::ScaleRawNearest(InRequest.Radius, InConvention.ScaleNumerator, InConvention.ScaleDenominator)};
        return AddSphere(InOutWorld,
                         KernelRaw3{center.X, center.Y, center.Z},
                         radius,
                         InRequest.PrimitiveId,
                         InRequest.Material,
                         InRequest.Flags,
                         KernelSurfaceVelocity{KernelSurfaceVelocityFromHost(velocity.X),
                                               KernelSurfaceVelocityFromHost(velocity.Y),
                                               KernelSurfaceVelocityFromHost(velocity.Z)});
    }

    bool AddHostCapsule(ReferenceWorld& InOutWorld,
                        const Contacts::HostConvention& InConvention,
                        const HostCapsuleRequest& InRequest) noexcept
    {
        const Contacts::RawVector3 a{
            Contacts::TransformPositionToKernel(InConvention, InRequest.A.X, InRequest.A.Y, InRequest.A.Z)};
        const Contacts::RawVector3 b{
            Contacts::TransformPositionToKernel(InConvention, InRequest.B.X, InRequest.B.Y, InRequest.B.Z)};
        const Contacts::RawVector3 velocity{Contacts::TransformVectorToKernel(
            InConvention, InRequest.SurfaceVelocity.X, InRequest.SurfaceVelocity.Y, InRequest.SurfaceVelocity.Z)};
        const std::int64_t radius{
            Contacts::ScaleRawNearest(InRequest.Radius, InConvention.ScaleNumerator, InConvention.ScaleDenominator)};
        return AddCapsule(InOutWorld,
                          KernelRaw3{a.X, a.Y, a.Z},
                          KernelRaw3{b.X, b.Y, b.Z},
                          radius,
                          InRequest.PrimitiveId,
                          InRequest.Material,
                          InRequest.Flags,
                          KernelSurfaceVelocity{KernelSurfaceVelocityFromHost(velocity.X),
                                                KernelSurfaceVelocityFromHost(velocity.Y),
                                                KernelSurfaceVelocityFromHost(velocity.Z)});
    }

    std::uint32_t AddHostMesh(ReferenceWorld& InOutWorld,
                              const Contacts::HostConvention& InConvention,
                              std::uint32_t InPrimitiveId,
                              std::uint16_t InMaterial,
                              std::uint16_t InFlags,
                              const KernelRaw3& InHostSurfaceVelocity) noexcept
    {
        const Contacts::RawVector3 velocity{Contacts::TransformVectorToKernel(
            InConvention, InHostSurfaceVelocity.X, InHostSurfaceVelocity.Y, InHostSurfaceVelocity.Z)};
        return AddMesh(InOutWorld,
                       InPrimitiveId,
                       InMaterial,
                       InFlags,
                       KernelSurfaceVelocity{KernelSurfaceVelocityFromHost(velocity.X),
                                             KernelSurfaceVelocityFromHost(velocity.Y),
                                             KernelSurfaceVelocityFromHost(velocity.Z)});
    }

    bool AddHostMeshTriangle(ReferenceWorld& InOutWorld,
                             const Contacts::HostConvention& InConvention,
                             std::uint32_t InMeshIndex,
                             const HostTriangleRequest& InRequest) noexcept
    {
        const Contacts::RawVector3 a{
            Contacts::TransformPositionToKernel(InConvention, InRequest.A.X, InRequest.A.Y, InRequest.A.Z)};
        const Contacts::RawVector3 b{
            Contacts::TransformPositionToKernel(InConvention, InRequest.B.X, InRequest.B.Y, InRequest.B.Z)};
        const Contacts::RawVector3 c{
            Contacts::TransformPositionToKernel(InConvention, InRequest.C.X, InRequest.C.Y, InRequest.C.Z)};
        return AddMeshTriangle(
            InOutWorld, InMeshIndex, KernelRaw3{a.X, a.Y, a.Z}, KernelRaw3{b.X, b.Y, b.Z}, KernelRaw3{c.X, c.Y, c.Z});
    }
}  // namespace Cbl::Host::Geometry
