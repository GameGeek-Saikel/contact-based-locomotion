// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceGeometry.cpp
 * @brief 参考几何适配器的实现：解析球扫掠、保守三角回退、探测批 → 快照与支撑上下文。
 *
 * 全部查询是**纯函数**：不分配、不抛异常、不读写全局量、不用超越函数（只用 @c std::sqrt 与
 * @c std::fabs 这类代数 / 绝对值运算）。中间量用 @c double，但运算顺序在源码里固定，因此同一
 * 机器上同一输入逐位相同；进入内核边界的量一律经内核给定的量化函数（Q0.15 法线、1/2^24 m 穿透与
 * 接触点、1/2^20 τ、1/2^16 m/s 表面速度）。
 */

#include <cbl/host/geometry/ReferenceGeometry.h>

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

        /** 三角回退的细分数与二分迭代数。 */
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
            const double length_squared{LengthSquared(InValue)};
            if (!(length_squared > GeometryEpsilon))
            {
                return Vec3d{};
            }
            return Scale(InValue, 1.0 / std::sqrt(length_squared));
        }

        [[nodiscard]] double ClampDouble(double InValue, double InLow, double InHigh) noexcept
        {
            if (InValue < InLow)
            {
                return InLow;
            }
            return InValue > InHigh ? InHigh : InValue;
        }

        /** 一次扫掠的中间结果（米与无量纲 τ）。 */
        struct SweepCandidate
        {
            /** 是否命中。 */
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
            const double distance_squared{LengthSquared(delta)};
            if (distance_squared > (InRadius * InRadius))
            {
                return false;
            }
            if (distance_squared > GeometryEpsilon)
            {
                const double distance{std::sqrt(distance_squared)};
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
            double best_distance{candidates[0]};
            int best_axis{0};
            double best_sign{-1.0};
            for (int index = 1; index < 6; ++index)
            {
                if (candidates[index] < best_distance)
                {
                    best_distance = candidates[index];
                    best_axis = index / 2;
                    best_sign = ((index % 2) == 0) ? -1.0 : 1.0;
                }
            }
            Vec3d normal{};
            if (best_axis == 0)
            {
                normal.X = best_sign;
            }
            else if (best_axis == 1)
            {
                normal.Y = best_sign;
            }
            else
            {
                normal.Z = best_sign;
            }
            OutOverlap.Normal = normal;
            OutOverlap.Penetration = InRadius + best_distance;
            OutOverlap.Point = Sub(InCenter, Scale(normal, best_distance));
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
            const double distance_squared{LengthSquared(delta)};
            if (distance_squared > (sum * sum))
            {
                return false;
            }
            double distance{0.0};
            if (distance_squared > GeometryEpsilon)
            {
                distance = std::sqrt(distance_squared);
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
            const double length_squared{LengthSquared(direction)};
            const Vec3d closest{
                (length_squared > GeometryEpsilon)
                    ? Add(InA,
                          Scale(direction, ClampDouble(Dot(Sub(InCenter, InA), direction) / length_squared, 0.0, 1.0)))
                    : InA};
            return SphereSphereOverlap(InCenter, InRadius, closest, InCapsuleRadius, OutOverlap);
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
                return Add(InA, Scale(ab, d1 / (d1 - d3)));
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
                return Add(InA, Scale(ac, d2 / (d2 - d6)));
            }

            // 边 BC 区：va 是子三角形 (B, C, P) 的两倍有向面积。
            const double va{(d3 * d6) - (d5 * d4)};
            if ((va <= 0.0) && ((d4 - d3) >= 0.0) && ((d5 - d6) >= 0.0))
            {
                return Add(InB, Scale(Sub(InC, InB), (d4 - d3) / ((d4 - d3) + (d5 - d6))));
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

        /** 球与三角形的重叠。 */
        [[nodiscard]] bool SphereTriangleOverlap(const RefTriangle& InTriangle,
                                                 const Vec3d& InCenter,
                                                 double InRadius,
                                                 SphereOverlap& OutOverlap) noexcept
        {
            const Vec3d closest{
                ClosestPointOnTriangle(InCenter, ToVec(InTriangle.A), ToVec(InTriangle.B), ToVec(InTriangle.C))};
            const Vec3d delta{Sub(InCenter, closest)};
            const double distance_squared{LengthSquared(delta)};
            if (distance_squared > (InRadius * InRadius))
            {
                return false;
            }
            if (distance_squared > GeometryEpsilon)
            {
                const double distance{std::sqrt(distance_squared)};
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
            /** 稳定几何编号。 */
            std::uint32_t PrimitiveId{0U};

            /** 材质编号。 */
            std::uint16_t Material{0U};

            /** 表面标志位掩码。 */
            std::uint16_t Flags{0U};

            /** 表面速度 X，1/2^16 m/s。 */
            std::int32_t VelocityX{0};

            /** 表面速度 Y，1/2^16 m/s。 */
            std::int32_t VelocityY{0};

            /** 表面速度 Z，1/2^16 m/s。 */
            std::int32_t VelocityZ{0};
        };

        /**
         * @brief 从四种基本操作里取出表面属性。
         *
         * @param InPrimitive AABB / 球 / 胶囊 / 三角汤实例。
         * @return 该基本操作的编号、材质、标志位与表面速度。
         */
        template<typename TPrimitive>
        [[nodiscard]] SurfaceAttributes AttributesOf(const TPrimitive& InPrimitive) noexcept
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
         * 三角形数组被所有实例共享，命中一个三角形后必须回溯到实例才能拿到材质与表面速度。
         *
         * @param InWorld 世界。
         * @param InTriangle 三角形下标。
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
            /** 命中；未命中时 @c Candidate.Hit == false。 */
            SweepCandidate Candidate{};

            /** 被命中的基本操作；未命中时无意义。 */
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

            const auto overlap_at = [&InBox, &InFrom, &direction, InRadius](double InT, SphereOverlap& Out) -> bool
            { return SphereBoxOverlap(InBox, Add(InFrom, Scale(direction, InT)), InRadius, Out); };

            const double clamped_enter{ClampDouble(enter, 0.0, 1.0)};
            SphereOverlap overlap{};
            if (overlap_at(clamped_enter, overlap))
            {
                return MakeSweepHit(overlap, clamped_enter);
            }

            // 膨胀 AABB 的角点处可能「进入膨胀盒但尚未触到圆角」：细分 + 二分定位真正的首次接触。
            const double span{leave - clamped_enter};
            if (!(span > GeometryEpsilon))
            {
                return SweepCandidate{};
            }
            double previous{clamped_enter};
            for (std::uint32_t step = 1U; step <= AabbRefineSteps; ++step)
            {
                const double t{clamped_enter +
                               (span * static_cast<double>(step) / static_cast<double>(AabbRefineSteps))};
                if (!overlap_at(t, overlap))
                {
                    previous = t;
                    continue;
                }
                double low_t{previous};
                double high_t{t};
                for (std::uint32_t iteration = 0U; iteration < AabbRefineSteps; ++iteration)
                {
                    const double middle{(low_t + high_t) * 0.5};
                    if (overlap_at(middle, overlap))
                    {
                        high_t = middle;
                    }
                    else
                    {
                        low_t = middle;
                    }
                }
                (void)overlap_at(high_t, overlap);
                return MakeSweepHit(overlap, high_t);
            }
            return SweepCandidate{};
        }

        /** 运动的点对静态球。 */
        [[nodiscard]] SweepCandidate SweepSphereSphere(const Vec3d& InCenter,
                                                       double InStaticRadius,
                                                       const Vec3d& InFrom,
                                                       const Vec3d& InTo,
                                                       double InRadius) noexcept
        {
            const double sum{InRadius + InStaticRadius};
            const Vec3d from_relative{Sub(InFrom, InCenter)};
            const Vec3d direction{Sub(InTo, InFrom)};
            const double a{LengthSquared(direction)};
            const double c{LengthSquared(from_relative) - (sum * sum)};

            double t{0.0};
            if (!(c <= 0.0))
            {
                if (!(a > GeometryEpsilon))
                {
                    return SweepCandidate{};
                }
                const double b{2.0 * Dot(from_relative, direction)};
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
            const auto penetration_at = [&InTriangle, &InFrom, &direction, InRadius](double InT) -> double
            {
                SphereOverlap overlap{};
                if (!SphereTriangleOverlap(InTriangle, Add(InFrom, Scale(direction, InT)), InRadius, overlap))
                {
                    return -1.0;
                }
                return overlap.Penetration;
            };

            double previous{InLow};
            if (penetration_at(previous) >= 0.0)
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
                if (penetration_at(t) < 0.0)
                {
                    previous = t;
                    continue;
                }
                double low_t{previous};
                double high_t{t};
                for (std::uint32_t iteration = 0U; iteration < TriangleBisectionSteps; ++iteration)
                {
                    const double middle{(low_t + high_t) * 0.5};
                    if (penetration_at(middle) < 0.0)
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
                                                         const Vec3d& InFrom,
                                                         const Vec3d& InTo,
                                                         double InRadius) noexcept
        {
            const Vec3d direction{Sub(InTo, InFrom)};
            const Vec3d unit_normal{TriangleNormal(InTriangle)};
            if (!(LengthSquared(unit_normal) > GeometryEpsilon))
            {
                return SweepCandidate{};
            }
            const Vec3d a{ToVec(InTriangle.A)};
            const double offset{Dot(unit_normal, a)};
            const double signed_from{Dot(unit_normal, InFrom) - offset};
            const double signed_to{Dot(unit_normal, InTo) - offset};
            const double denominator{signed_to - signed_from};

            if (std::fabs(denominator) > GeometryEpsilon)
            {
                const double first{(InRadius - signed_from) / denominator};
                const double second{(-InRadius - signed_from) / denominator};
                const double low{(first < second) ? first : second};
                const double high{(first < second) ? second : first};
                const double clamped_low{ClampDouble(low, 0.0, 1.0)};
                const double clamped_high{ClampDouble(high, 0.0, 1.0)};
                if (clamped_low > clamped_high)
                {
                    return SweepCandidate{};
                }
                const Vec3d point{Add(InFrom, Scale(direction, clamped_low))};
                const double signed_point{Dot(unit_normal, point) - offset};
                const Vec3d projection{Sub(point, Scale(unit_normal, signed_point))};
                if (PointInTriangle(projection, ToVec(InTriangle.A), ToVec(InTriangle.B), ToVec(InTriangle.C)))
                {
                    SphereOverlap overlap{};
                    overlap.Normal = (signed_from >= 0.0) ? unit_normal : Scale(unit_normal, -1.0);
                    overlap.Penetration = InRadius - std::fabs(signed_point);
                    overlap.Point = projection;
                    return MakeSweepHit(overlap, clamped_low);
                }
                return TriangleSubdivisionSweep(InTriangle, InFrom, InTo, InRadius, clamped_low, clamped_high);
            }

            // 整段与平面平行：只有已在 ±r 平板内才可能掠过边 / 角。
            if (std::fabs(signed_from) > InRadius)
            {
                return SweepCandidate{};
            }
            return TriangleSubdivisionSweep(InTriangle, InFrom, InTo, InRadius, 0.0, 1.0);
        }

        /** @return 球扫掠对所有基本操作的最早命中；未命中时 @c Candidate.Hit == false。 */
        [[nodiscard]] PrimitiveSweep SweepSphereAllDetailed(const ReferenceWorld& InWorld,
                                                            const Vec3d& InFrom,
                                                            const Vec3d& InTo,
                                                            double InRadius) noexcept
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

            for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
            {
                const RefBox& box{InWorld.Boxes[index]};
                consider(SweepSphereBox(box, InFrom, InTo, InRadius), AttributesOf(box));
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
            for (std::uint32_t index = 0U; index < InWorld.TriangleCount; ++index)
            {
                consider(SweepSphereTriangle(InWorld.Triangles[index], InFrom, InTo, InRadius),
                         TriangleOwnerAttributes(InWorld, index));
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
            PrimitiveSweep best{};
            for (std::uint32_t sample = 0U; sample < CapsuleSampleCount; ++sample)
            {
                const PrimitiveSweep candidate{
                    SweepSphereAllDetailed(InWorld,
                                           ToVec(CapsuleAxisSample(InFromA, InFromB, sample)),
                                           ToVec(CapsuleAxisSample(InToA, InToB, sample)),
                                           Meters(InRadius))};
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
        InOutWorld.Triangles[InOutWorld.TriangleCount] = triangle;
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
        SphereOverlap overlap{};
        for (std::uint32_t index = 0U; index < InWorld.BoxCount; ++index)
        {
            const RefBox& box{InWorld.Boxes[index]};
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
        for (std::uint32_t mesh_index = 0U; mesh_index < InWorld.MeshCount; ++mesh_index)
        {
            const RefMesh& mesh{InWorld.Meshes[mesh_index]};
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
        RefContactBuffer sample_buffer{};
        for (std::uint32_t sample = 0U; sample < CapsuleSampleCount; ++sample)
        {
            const KernelRaw3 center{CapsuleAxisSample(InA, InB, sample)};
            OverlapSphere(InWorld, center, InRadius, sample_buffer);
            for (std::uint32_t index = 0U; index < sample_buffer.Count; ++index)
            {
                PushContact(OutContacts, sample_buffer.Contacts[index]);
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
        InOutSnapshot.Flags = Contacts::WithFlag(InOutSnapshot.Flags, Contacts::ESnapshotFlag::HasStableIds);

        RefContactBuffer contacts{};
        for (std::uint32_t request = 0U; request < InBatch.Count; ++request)
        {
            ++report.Requests;
            if ((InBatch.Role[request] == Contacts::EProbeRole::Containment) || (InBatch.Radius[request] <= 0))
            {
                continue;
            }
            const KernelRaw3 position{
                InBatch.PositionX[request], InBatch.PositionY[request], InBatch.PositionZ[request]};
            if (InBatch.ShapeKind[request] == Contacts::EShapeKind::Capsule)
            {
                const std::int64_t half_height{InBatch.CapsuleHalfHeight[request]};
                const KernelRaw3 a{position.X, position.Y, position.Z - half_height};
                const KernelRaw3 b{position.X, position.Y, position.Z + half_height};
                OverlapCapsule(InWorld, a, b, InBatch.Radius[request], contacts);
            }
            else
            {
                OverlapSphere(InWorld, position, InBatch.Radius[request], contacts);
            }

            if ((InBatch.QueryKind[request] == Contacts::EQueryKind::Sweep) && (contacts.Count == 0U))
            {
                // 末端重叠为空时，用本步起点 → 终点的解析扫掠补一条接触（薄墙 / 高速的关键路径）。
                // 扫掠**按请求的形状**做：胶囊请求按球扫会漏掉轴线两端各约半个胶囊长度。
                const KernelRaw3 previous{InBatch.PreviousPositionX[request],
                                          InBatch.PreviousPositionY[request],
                                          InBatch.PreviousPositionZ[request]};
                PrimitiveSweep swept{};
                if (InBatch.ShapeKind[request] == Contacts::EShapeKind::Capsule)
                {
                    const std::int64_t half_height{InBatch.CapsuleHalfHeight[request]};
                    swept = SweepCapsuleDetailed(InWorld,
                                                 KernelRaw3{previous.X, previous.Y, previous.Z - half_height},
                                                 KernelRaw3{previous.X, previous.Y, previous.Z + half_height},
                                                 KernelRaw3{position.X, position.Y, position.Z - half_height},
                                                 KernelRaw3{position.X, position.Y, position.Z + half_height},
                                                 InBatch.Radius[request]);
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
                // 重叠查询发生在步末 ⇒ τ = 1.0；扫掠补写的接触亦取保守步末（见 docs/HostIntegration.md）。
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

                const Contacts::EContactPushResult result{
                    Contacts::PushActorContact(InOutSnapshot, InBatch.ActorId[request], hot, cold)};
                if ((result == Contacts::EContactPushResult::Added) ||
                    (result == Contacts::EContactPushResult::Replaced))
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
