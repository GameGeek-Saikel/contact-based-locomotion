// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoHostCharacter.cpp
 * @brief Demo 无引擎宿主后端的实现：世界装配、多探针快照、接触闭环与容纳扫掠。
 */

#include <Demo/Reference/Host/Backend/DemoHostCharacter.h>

#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Scalars.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace Cbl::Host::Backend
{
    namespace
    {
        /** 规范化位置量子（1/4096 m）与接触量子（1/2^24 m）之间的比例。 */
        constexpr std::int64_t PositionToContactScale{4096};

        /** 地面盒体向下的厚度，1/2^24 m；1 m。 */
        constexpr std::int64_t GroundThicknessRaw{16777216};

        /** @return 规范化位置单轴换算到 1/2^24 m。 */
        [[nodiscard]] std::int64_t PositionToContactRaw(Math::PositionScalar InPosition) noexcept
        {
            return static_cast<std::int64_t>(cnl::to_rep<Math::PositionScalar>{}(InPosition)) * PositionToContactScale;
        }

        /** @return 皮肤厚度：半径的 10%，与参考适配器同口径。 */
        [[nodiscard]] std::int32_t SkinWidthFor(std::int64_t InRadiusRaw) noexcept
        {
            return HostGeometry::SaturateToInt32(InRadiusRaw / 10);
        }

        /**
         * @brief 胶囊在姿态之后的**局部 Z 轴**（单位向量）。
         *
         * 胶囊形状 = 两端球心沿**该轴**的并集。此前容纳扫掠与向下探针都按**内核 Z** 偏移两端球心
         * （见 ContractGaps.md 第 42 条），于是倾斜的胶囊被当成竖直胶囊：`proxy.up` 写进
         * @c LocalRotation 的倾角对物理毫无影响。
         *
         * 四元数分量全零视为单位阵（内核约定）⇒ 轴 = 内核 +Z；非单位时先归一化。
         */
        void CapsuleAxisUnit(std::int16_t InQx,
                             std::int16_t InQy,
                             std::int16_t InQz,
                             std::int16_t InQw,
                             double& OutX,
                             double& OutY,
                             double& OutZ) noexcept
        {
            double x{Contacts::DequantizeNormalAxis(InQx)};
            double y{Contacts::DequantizeNormalAxis(InQy)};
            double z{Contacts::DequantizeNormalAxis(InQz)};
            double w{Contacts::DequantizeNormalAxis(InQw)};
            const double length{std::sqrt((x * x) + (y * y) + (z * z) + (w * w))};
            if (!(length > 0.0))
            {
                OutX = 0.0;
                OutY = 0.0;
                OutZ = 1.0;
                return;
            }
            x /= length;
            y /= length;
            z /= length;
            w /= length;
            // 把 (0,0,1) 用四元数旋转：v' = v + 2w(q×v) + 2q×(q×v)，q = (x, y, z)。
            const double axisX{2.0 * ((w * y) + (z * x))};
            const double axisY{2.0 * ((z * y) - (w * x))};
            const double axisZ{1.0 - (2.0 * ((x * x) + (y * y)))};
            const double axisLength{std::sqrt((axisX * axisX) + (axisY * axisY) + (axisZ * axisZ))};
            if (!(axisLength > 0.0))
            {
                OutX = 0.0;
                OutY = 0.0;
                OutZ = 1.0;
                return;
            }
            OutX = axisX / axisLength;
            OutY = axisY / axisLength;
            OutZ = axisZ / axisLength;
        }

        /** @return 米 → 1/2^24 m 的定标整数（就近取整）；与宿主装配的取整口径一致。 */
        [[nodiscard]] std::int64_t RawFromMeters(double InMeters) noexcept
        {
            return HostGeometry::RawLength(static_cast<std::int64_t>(std::llround(InMeters * 1000.0)), 1000);
        }

        /** @return 盒三轴半长里的最小值，1/2^24 m。 */
        [[nodiscard]] std::int64_t MinHalfExtentRaw(const HostGeometry::KernelRaw3& InHalf) noexcept
        {
            std::int64_t minHalf{InHalf.X};
            minHalf = (InHalf.Y < minHalf) ? InHalf.Y : minHalf;
            return (InHalf.Z < minHalf) ? InHalf.Z : minHalf;
        }

        /** @return 绝对值；只为一处迟滞比较使用，避免引入 <cstdlib>。 */
        [[nodiscard]] constexpr std::int64_t AbsRaw(std::int64_t InValue) noexcept
        {
            return (InValue < 0) ? -InValue : InValue;
        }

        /**
         * @brief 单个子体向下的形状扫掠（规范 §9.7:673 的 @c sweepDown）。
         *
         * 形状由 @c DemoContactProbe::Shape 选定（规范 §9.2 @c localShape）：盒走精确扫掠 SAT、
         * 球 / 胶囊走解析球扫掠（胶囊按轴线采样）。形状是**宿主** @c ContainmentProxy 的义务
         * （@c Cbl/Core/Contacts/Slide.h:213），所以这条查询只能落在宿主侧。
         *
         * 姿态：跟骨骼的子体用本帧姿态 @p InPose（盒局部轴 → 内核系）；根固定子体没有每帧姿态，
         * 回落到探针里 authored 的 @c LocalRotation*。
         */
        [[nodiscard]] Contacts::SweepHit DownProbeSubBody(const HostGeometry::ReferenceWorld& InWorld,
                                                          const DemoContactProbe& InProbe,
                                                          const DemoProbePosition* InPose,
                                                          const HostGeometry::KernelRaw3& InOrigin,
                                                          std::int64_t InRangeRaw) noexcept
        {
            const HostGeometry::KernelRaw3 target{InOrigin.X, InOrigin.Y, InOrigin.Z - InRangeRaw};

            if (InProbe.Shape == Contacts::ShapeKind::Box)
            {
                HostGeometry::RefOrientedBox box{};
                box.Center = InOrigin;
                box.HalfExtents = InProbe.HalfExtents;
                if (InPose != nullptr)
                {
                    box.OrientationX = InPose->OrientationX;
                    box.OrientationY = InPose->OrientationY;
                    box.OrientationZ = InPose->OrientationZ;
                    box.OrientationW = InPose->OrientationW;
                }
                else
                {
                    box.OrientationX = InProbe.LocalRotationX;
                    box.OrientationY = InProbe.LocalRotationY;
                    box.OrientationZ = InProbe.LocalRotationZ;
                    box.OrientationW = InProbe.LocalRotationW;
                }
                return HostGeometry::SweepOrientedBox(InWorld, box, target);
            }

            if ((InProbe.Shape == Contacts::ShapeKind::Capsule) && (InProbe.CapsuleHalfHeightRaw > 0))
            {
                // 两端球心沿**姿态后的局部 Z 轴**（第 42 条修复），不再假定胶囊竖直。
                double axisX{0.0};
                double axisY{0.0};
                double axisZ{1.0};
                CapsuleAxisUnit(InPose != nullptr ? InPose->OrientationX : InProbe.LocalRotationX,
                                InPose != nullptr ? InPose->OrientationY : InProbe.LocalRotationY,
                                InPose != nullptr ? InPose->OrientationZ : InProbe.LocalRotationZ,
                                InPose != nullptr ? InPose->OrientationW : InProbe.LocalRotationW,
                                axisX,
                                axisY,
                                axisZ);
                const double half{static_cast<double>(InProbe.CapsuleHalfHeightRaw)};
                const std::int64_t axisOffsetX{std::llround(half * axisX)};
                const std::int64_t axisOffsetY{std::llround(half * axisY)};
                const std::int64_t axisOffsetZ{std::llround(half * axisZ)};
                return HostGeometry::SweepCapsule(
                    InWorld,
                    HostGeometry::KernelRaw3{
                        InOrigin.X - axisOffsetX, InOrigin.Y - axisOffsetY, InOrigin.Z - axisOffsetZ},
                    HostGeometry::KernelRaw3{
                        InOrigin.X + axisOffsetX, InOrigin.Y + axisOffsetY, InOrigin.Z + axisOffsetZ},
                    HostGeometry::KernelRaw3{target.X - axisOffsetX, target.Y - axisOffsetY, target.Z - axisOffsetZ},
                    HostGeometry::KernelRaw3{target.X + axisOffsetX, target.Y + axisOffsetY, target.Z + axisOffsetZ},
                    InProbe.RadiusRaw);
            }

            return HostGeometry::SweepSphere(InWorld, InOrigin, target, InProbe.RadiusRaw);
        }

        /**
         * @brief 支撑命中点的材质：同一世界、同一命中点上的一次球重叠查询。
         *
         * @c Contacts::SweepHit 只带几何量（法线 / 穿透 / 命中点），不带表面属性——几何扫掠本就不该解释
         * 材质。材质因此由一次半径 1 量子的重叠查询取回：命中点落在图元表面上，半径 1 量子足以命中它。
         * 这不是第二个世界，只是同一世界上的第二次只读查询（§9.1：几何与表面属性都归宿主）。
         *
         * 取法：优先"最朝上"的接触（台阶上命中点同时贴顶面与踢面时，支撑面是顶面），同向再取穿透最深的。
         */
        [[nodiscard]] std::uint16_t MaterialAtSupportPoint(const HostGeometry::ReferenceWorld& InWorld,
                                                           const HostGeometry::KernelRaw3& InPoint) noexcept
        {
            constexpr std::int64_t ProbeRadiusRaw{1};
            HostGeometry::RefContactBuffer buffer{};
            HostGeometry::OverlapSphere(InWorld, InPoint, ProbeRadiusRaw, buffer);

            std::uint16_t material{0U};
            std::int16_t bestNormalZ{-32768};
            std::int64_t bestPenetration{-1};
            for (std::uint32_t index{0U}; index < buffer.Count; ++index)
            {
                const HostGeometry::RefContact& contact{buffer.Contacts[index]};
                if ((contact.NormalZ > bestNormalZ) ||
                    ((contact.NormalZ == bestNormalZ) && (contact.Penetration > bestPenetration)))
                {
                    bestNormalZ = contact.NormalZ;
                    bestPenetration = contact.Penetration;
                    material = contact.Material;
                }
            }
            return material;
        }

        /**
         * @brief 把内核快照里该探针的**朝上支撑接触**合并进支撑条目。
         *
         * 只读 actor 0（本后端一个角色一个 actor）。一个子体同时踩到两级台阶时，支撑面取**最高**的
         * 那条朝上接触——与向下扫掠"最先碰到的是最高的面"同一语义。
         */
        void MergeKernelSupportContact(const Contacts::ActorContacts& InActor,
                                       std::uint32_t InProbeIndex,
                                       const Contacts::SupportPolicy* InPolicy,
                                       DemoSubBodySupport& InOutEntry) noexcept
        {
            if ((InActor.Hot == nullptr) || (InActor.Cold == nullptr))
            {
                return;
            }

            bool found{false};
            std::int64_t bestZ{0};
            const Contacts::ContactHot* bestHot{nullptr};
            const Contacts::ContactCold* bestCold{nullptr};
            for (std::uint32_t index{0U}; index < InActor.Count; ++index)
            {
                const Contacts::ContactHot& hot{InActor.Hot[index]};
                if ((hot.Key.ProbeIndex != InProbeIndex) || (hot.NormalZ <= 0))
                {
                    continue;
                }
                const Contacts::ContactCold& cold{InActor.Cold[index]};
                if (found && (cold.PointZ <= bestZ))
                {
                    continue;
                }
                found = true;
                bestZ = cold.PointZ;
                bestHot = &hot;
                bestCold = &cold;
                InOutEntry.KernelMaterial = cold.Material;
                InOutEntry.KernelPenetrationRaw = hot.Penetration;
            }

            if (!found || (bestHot == nullptr) || (bestCold == nullptr))
            {
                return;
            }
            InOutEntry.KernelContacted = 1U;
            InOutEntry.KernelSupportZRaw = bestZ;

            // 宿主关闭向下查询（量程 0）时，内核接触就是**唯一**的支撑读数：把点、法线、
            // 材质、穿透与坡度判据补齐。量程非 0 时宿主读数优先，这里只做交叉校验，
            // 不覆盖已经采到的面（保持既有权威顺序）。
            if (InOutEntry.HasSupport == 0U)
            {
                InOutEntry.HasSupport = 1U;
                InOutEntry.SupportZRaw = bestZ;
                InOutEntry.Point = HostGeometry::KernelRaw3{bestCold->PointX, bestCold->PointY, bestCold->PointZ};
                InOutEntry.NormalX = bestHot->NormalX;
                InOutEntry.NormalY = bestHot->NormalY;
                InOutEntry.NormalZ = bestHot->NormalZ;
                InOutEntry.PenetrationRaw = bestHot->Penetration;
                InOutEntry.Material = bestCold->Material;
                InOutEntry.ClearanceRaw = InOutEntry.Origin.Z - bestZ;

                if (InPolicy != nullptr)
                {
                    // cosθ = n_z / |n| ≥ MaxSlopeCosRaw / 32768；两边平方避免开方，
                    // 且内核只把朝上的法线（n_z > 0）当作支撑面，平方不会丢符号。
                    const double nx{static_cast<double>(bestHot->NormalX)};
                    const double ny{static_cast<double>(bestHot->NormalY)};
                    const double nz{static_cast<double>(bestHot->NormalZ)};
                    const double lengthSquared{(nx * nx) + (ny * ny) + (nz * nz)};
                    const double cosineRaw{static_cast<double>(InPolicy->MaxSlopeCosRaw)};
                    const double scale{Contacts::NormalScale};
                    const bool slopeOk{(lengthSquared > 0.0) &&
                                       ((nz * nz * scale * scale) >= (cosineRaw * cosineRaw * lengthSquared))};
                    InOutEntry.SlopeOK = slopeOk ? 1U : 0U;
                }
            }
        }

        /** @return 子体在本帧的偏移与姿态：有每帧姿态用它，否则回落探针的静态值。 */
        [[nodiscard]] const DemoProbePosition* FindProbePose(const DemoSubBodySupportInput& InInput,
                                                             std::uint32_t InProbeIndex) noexcept
        {
            // PoseCount 是公开可写字段，表容量固定为 MaxDemoProbes：越界会把相邻字段当成姿态。
            const std::uint32_t poseCount{std::min(InInput.PoseCount, static_cast<std::uint32_t>(MaxDemoProbes))};
            for (std::uint32_t slot{0U}; (InInput.Poses != nullptr) && (slot < poseCount); ++slot)
            {
                if (InInput.Poses[slot].ProbeIndex == InProbeIndex)
                {
                    return &InInput.Poses[slot];
                }
            }
            return nullptr;
        }

        /** 定向盒在竖直 / 水平方向上的保守半长，1/2^24 m。 */
        struct ProjectedBoxExtents
        {
            std::int64_t VerticalHalf{0};

            std::int64_t HorizontalHalfX{0};

            std::int64_t HorizontalHalfY{0};
        };

        /**
         * @brief 定向盒在三个世界轴上的保守投影半长（OBB 的 AABB 半长）。
         *
         * 姿态是 Q0.15 四元数；全零视为单位阵（轴对齐盒）。用 AABB 投影而不是精确支撑函数：
         * 下包络只需要**不高于**真实最低点（保守），AABB 满足该方向（@c VerticalHalf 偏大 ⇒ 包络偏低）。
         */
        [[nodiscard]] ProjectedBoxExtents ProjectOrientedBoxExtents(const HostGeometry::KernelRaw3& InHalf,
                                                                    std::int16_t InX,
                                                                    std::int16_t InY,
                                                                    std::int16_t InZ,
                                                                    std::int16_t InW) noexcept
        {
            double m00{1.0};
            double m01{0.0};
            double m02{0.0};
            double m10{0.0};
            double m11{1.0};
            double m12{0.0};
            double m20{0.0};
            double m21{0.0};
            double m22{1.0};
            if ((InX != 0) || (InY != 0) || (InZ != 0) || (InW != 0))
            {
                const double qx{Contacts::DequantizeNormalAxis(InX)};
                const double qy{Contacts::DequantizeNormalAxis(InY)};
                const double qz{Contacts::DequantizeNormalAxis(InZ)};
                const double qw{Contacts::DequantizeNormalAxis(InW)};
                const double xx{qx * qx};
                const double yy{qy * qy};
                const double zz{qz * qz};
                const double xy{qx * qy};
                const double xz{qx * qz};
                const double yz{qy * qz};
                const double wx{qw * qx};
                const double wy{qw * qy};
                const double wz{qw * qz};
                // 列主序旋转矩阵：第 j 列 = 局部轴 j 在世界系的方向。
                m00 = 1.0 - (2.0 * (yy + zz));
                m01 = 2.0 * (xy - wz);
                m02 = 2.0 * (xz + wy);
                m10 = 2.0 * (xy + wz);
                m11 = 1.0 - (2.0 * (xx + zz));
                m12 = 2.0 * (yz - wx);
                m20 = 2.0 * (xz - wy);
                m21 = 2.0 * (yz + wx);
                m22 = 1.0 - (2.0 * (xx + yy));
            }
            const double hx{static_cast<double>(InHalf.X)};
            const double hy{static_cast<double>(InHalf.Y)};
            const double hz{static_cast<double>(InHalf.Z)};
            ProjectedBoxExtents extents{};
            extents.VerticalHalf = static_cast<std::int64_t>(
                std::llround((std::abs(m20) * hx) + (std::abs(m21) * hy) + (std::abs(m22) * hz)));
            extents.HorizontalHalfX = static_cast<std::int64_t>(
                std::llround((std::abs(m00) * hx) + (std::abs(m01) * hy) + (std::abs(m02) * hz)));
            extents.HorizontalHalfY = static_cast<std::int64_t>(
                std::llround((std::abs(m10) * hx) + (std::abs(m11) * hy) + (std::abs(m12) * hz)));
            return extents;
        }

        /** 包含组在某水平位置处的下包络读数，1/2^24 m。 */
        struct ContainmentEnvelopeSample
        {
            /** 是否存在至少一个包含层子体。 */
            std::uint8_t Valid{0U};

            /** 包含组在该水平位置的局部最低点；没有形状覆盖时回落全局最低点。 */
            std::int64_t LocalBottomZ{0};

            /** 包含组的全局最低点。 */
            std::int64_t GlobalBottomZ{0};

            /**
             * @brief 包含组的水平足迹半径（各形状的最大水平半长），1/2^24 m。
             *
             * 台阶前视用它把探测点放到胶囊**前缘**：前缘一旦越过立面就抬身体，包含层因此不会
             * 先插进踏步里再被推出来（那种"陷入→弹出"是用户能看见的穿模）。
             */
            std::int64_t GlobalFootprintX{0};

            std::int64_t GlobalFootprintY{0};
        };

        /**
         * @brief 采样包含组的下包络（规范 §9.7 的 @c proxyBottomZ / @c proxyBottomOffset）。
         *
         * 遍历 @ref IsDemoContainmentProbe 的子集：偏移与姿态按 @c ProbeIndex 取本帧值、回退静态值，
         * 与包含层扫掠完全同一口径；跟骨骼但拿不到姿态的子体被跳过（扫掠也不看它）。
         * 形状的竖直半长：盒走 OBB 的 AABB 投影，胶囊 = 半高 + 半径，球 = 半径。
         */
        [[nodiscard]] ContainmentEnvelopeSample SampleContainmentEnvelope(const DemoSubBodySupportInput& InInput,
                                                                          std::int64_t InX,
                                                                          std::int64_t InY) noexcept
        {
            ContainmentEnvelopeSample sample{};
            std::int64_t localBottom{0};
            std::uint8_t localFound{0U};
            const std::uint32_t count{
                static_cast<std::uint32_t>((InInput.ProbeCount < MaxDemoProbes) ? InInput.ProbeCount : MaxDemoProbes)};

            for (std::uint32_t index{0U}; (InInput.Probes != nullptr) && (index < count); ++index)
            {
                const DemoContactProbe& probe{InInput.Probes[index]};
                if (!IsDemoContainmentProbe(probe))
                {
                    continue;
                }
                const DemoProbePosition* pose{FindProbePose(InInput, probe.ProbeIndex)};
                if ((pose == nullptr) && (probe.BoneNode >= 0))
                {
                    continue;
                }
                const HostGeometry::KernelRaw3 offset{pose != nullptr ? pose->Offset : probe.Offset};
                const HostGeometry::KernelRaw3 center{HostGeometry::AddRaw(InInput.StateOrigin, offset)};

                std::int64_t verticalHalf{0};
                std::int64_t footprintX{0};
                std::int64_t footprintY{0};
                if (probe.Shape == Contacts::ShapeKind::Box)
                {
                    const ProjectedBoxExtents extents{
                        ProjectOrientedBoxExtents(probe.HalfExtents,
                                                  pose != nullptr ? pose->OrientationX : probe.LocalRotationX,
                                                  pose != nullptr ? pose->OrientationY : probe.LocalRotationY,
                                                  pose != nullptr ? pose->OrientationZ : probe.LocalRotationZ,
                                                  pose != nullptr ? pose->OrientationW : probe.LocalRotationW)};
                    verticalHalf = extents.VerticalHalf;
                    footprintX = extents.HorizontalHalfX;
                    footprintY = extents.HorizontalHalfY;
                }
                else if ((probe.Shape == Contacts::ShapeKind::Capsule) && (probe.CapsuleHalfHeightRaw > 0))
                {
                    verticalHalf = probe.CapsuleHalfHeightRaw + probe.RadiusRaw;
                    footprintX = probe.RadiusRaw;
                    footprintY = probe.RadiusRaw;
                }
                else
                {
                    verticalHalf = probe.RadiusRaw;
                    footprintX = probe.RadiusRaw;
                    footprintY = probe.RadiusRaw;
                }
                if (verticalHalf <= 0)
                {
                    continue;
                }

                const std::int64_t bottom{center.Z - verticalHalf};
                if ((sample.Valid == 0U) || (bottom < sample.GlobalBottomZ))
                {
                    sample.GlobalBottomZ = bottom;
                }
                sample.GlobalFootprintX = (footprintX > sample.GlobalFootprintX) ? footprintX : sample.GlobalFootprintX;
                sample.GlobalFootprintY = (footprintY > sample.GlobalFootprintY) ? footprintY : sample.GlobalFootprintY;
                sample.Valid = 1U;
                if ((AbsRaw(InX - center.X) <= footprintX) && (AbsRaw(InY - center.Y) <= footprintY))
                {
                    if ((localFound == 0U) || (bottom < localBottom))
                    {
                        localBottom = bottom;
                        localFound = 1U;
                    }
                }
            }

            sample.LocalBottomZ = (localFound != 0U) ? localBottom : sample.GlobalBottomZ;
            return sample;
        }

        /** 生效的地面跟随参数：0 值字段换成默认值，@c ProbeUpRaw 回落支撑策略的台阶高。 */
        struct ResolvedGroundFollow
        {
            bool Enabled{false};
            std::int16_t WalkableCosRaw{Contacts::DefaultMaxSlopeCosRaw};
            std::int64_t ProbeUpRaw{0};
            std::int64_t ProbeDownRaw{DefaultGroundProbeDownRaw};
            std::int64_t ProbeRadiusRaw{DefaultGroundProbeRadiusRaw};
            std::int64_t LandToleranceRaw{DefaultGroundLandToleranceRaw};
        };

        /**
         * @brief 解析地面跟随参数：把配置里的 0 值换成默认量。
         *
         * @param InConfig 角色配置；@c Support.MaxStepHeight 是 @c ProbeUpRaw 的默认来源，与内核抬步
         *        同值才不会出现"包含层抬得上、吸附抬不上"。
         */
        [[nodiscard]] ResolvedGroundFollow ResolveGroundFollow(const DemoHostCharacterConfig& InConfig) noexcept
        {
            ResolvedGroundFollow follow{};
            follow.Enabled = InConfig.Ground.Enabled;
            follow.WalkableCosRaw =
                (InConfig.Ground.WalkableCosRaw > 0) ? InConfig.Ground.WalkableCosRaw : Contacts::DefaultMaxSlopeCosRaw;
            follow.ProbeUpRaw = (InConfig.Ground.ProbeUpRaw > 0)
                                    ? InConfig.Ground.ProbeUpRaw
                                    : static_cast<std::int64_t>(InConfig.Support.MaxStepHeight);
            follow.ProbeDownRaw =
                (InConfig.Ground.ProbeDownRaw > 0) ? InConfig.Ground.ProbeDownRaw : DefaultGroundProbeDownRaw;
            follow.ProbeRadiusRaw =
                (InConfig.Ground.ProbeRadiusRaw > 0) ? InConfig.Ground.ProbeRadiusRaw : DefaultGroundProbeRadiusRaw;
            follow.LandToleranceRaw = (InConfig.Ground.LandToleranceRaw > 0) ? InConfig.Ground.LandToleranceRaw
                                                                             : DefaultGroundLandToleranceRaw;
            // 探测量程必须严格大于吸附窗口，否则"台阶以内 / 台阶以外"无法区分（见配置注释）。
            if (follow.ProbeDownRaw <= follow.ProbeUpRaw)
            {
                follow.ProbeDownRaw = follow.ProbeUpRaw + DefaultGroundProbeRadiusRaw;
            }
            // SweepSphere 把半径 ≤ 0 当作未命中：探针半径归零会静默丢掉整条地面通道。
            if (follow.ProbeRadiusRaw < 1)
            {
                follow.ProbeRadiusRaw = 1;
            }
            return follow;
        }

        /** 一次地面探针的读数（世界 Z，1/2^24 m）。 */
        struct GroundSample
        {
            std::uint8_t HasHit{0U};
            std::int16_t NormalX{0};
            std::int16_t NormalY{0};
            std::int16_t NormalZ{0};
            /** 命中点（支撑面）在探针中心水平位置上的世界 Z，1/2^24 m。 */
            std::int64_t SurfaceZRaw{0};
            std::int64_t PenetrationRaw{0};
        };

        /**
         * @brief 从身体中心竖直向下扫一个小球，取支撑面高度。
         *
         * 球半径远小于台阶深度（@ref DefaultGroundProbeRadiusRaw = 2 cm），因此命中点的高度就是
         * "身体中心正下方的支撑面高度"。用球扫掠而不是自造射线：几何层已经提供确定性的解析球扫掠
         * （AABB / 球 / 胶囊 / 三角汤全覆盖），宿主不需要第二条查询路径。
         *
         * @param InStartZRaw 起点球心 Z（= 包含组下包络 + 向上窗口），1/2^24 m。
         * @param InRangeRaw 向下量程，1/2^24 m；≤ 0 时不做查询。
         */
        [[nodiscard]] GroundSample ProbeGroundSurface(const HostGeometry::ReferenceWorld& InWorld,
                                                      std::int64_t InX,
                                                      std::int64_t InY,
                                                      std::int64_t InStartZRaw,
                                                      std::int64_t InRangeRaw,
                                                      std::int64_t InRadiusRaw) noexcept
        {
            GroundSample sample{};
            if (!(InRangeRaw > 0))
            {
                return sample;
            }
            const HostGeometry::KernelRaw3 from{InX, InY, InStartZRaw};
            const HostGeometry::KernelRaw3 to{InX, InY, InStartZRaw - InRangeRaw};
            const Contacts::SweepHit hit{HostGeometry::SweepSphere(InWorld, from, to, InRadiusRaw)};
            if (hit.HasHit == 0U)
            {
                return sample;
            }
            sample.HasHit = 1U;
            sample.NormalX = hit.NormalX;
            sample.NormalY = hit.NormalY;
            sample.NormalZ = hit.NormalZ;
            sample.SurfaceZRaw = hit.HitPoint.Z;
            sample.PenetrationRaw = hit.Penetration;
            // 命中点是**过球心法线**在面上的垂足，落在探针中心的上坡/下坡侧 r·sinθ 处；
            // 直接用它的 Z 会让坡上的身体系统性高 1 cm 量级（32°、r = 2 cm 时约 6.6 mm）。
            // 按命中平面的法线把高度换算回探针中心的水平位置：
            // n·(p − hit) = 0 ⇒ z = hit.z − (nx·Δx + ny·Δy) / nz。
            if (sample.NormalZ > 0)
            {
                const double normalX{Contacts::DequantizeNormalAxis(hit.NormalX)};
                const double normalY{Contacts::DequantizeNormalAxis(hit.NormalY)};
                const double normalZ{Contacts::DequantizeNormalAxis(hit.NormalZ)};
                const double deltaX{static_cast<double>(InX - hit.HitPoint.X)};
                const double deltaY{static_cast<double>(InY - hit.HitPoint.Y)};
                const double alongNormal{((normalX * deltaX) + (normalY * deltaY)) / normalZ};
                sample.SurfaceZRaw = hit.HitPoint.Z - static_cast<std::int64_t>(std::llround(alongNormal));
            }
            return sample;
        }

        /**
         * @brief 包含组的读数（下包络 + 水平足迹）：地面吸附把下包络放到支撑面上。
         *
         * Demo 的 @c stand 装配里下包络就是模型脚底平面（胶囊底 = 状态位置 − (半高 + 半径)），
         * 因此"下包络贴地"与"脚底贴地"是同一件事。没有包含体时下包络回落到状态位置本身。
         */
        [[nodiscard]] ContainmentEnvelopeSample SampleContainment(
            const DemoHostCharacterConfig& InConfig,
            const DemoStepInput& InInput,
            const HostGeometry::KernelRaw3& InStateOrigin) noexcept
        {
            DemoSubBodySupportInput supportInput{};
            supportInput.Probes = InConfig.Probes;
            supportInput.ProbeCount = InConfig.ProbeCount;
            supportInput.Poses = InInput.ProbeOffsets;
            supportInput.PoseCount = InInput.ProbeOffsetCount;
            supportInput.StateOrigin = InStateOrigin;
            ContainmentEnvelopeSample envelope{
                SampleContainmentEnvelope(supportInput, InStateOrigin.X, InStateOrigin.Y)};
            if (envelope.Valid == 0U)
            {
                envelope.GlobalBottomZ = InStateOrigin.Z;
            }
            return envelope;
        }

        /** @return 包含组的下包络（世界 Z，1/2^24 m）；没有包含体时回落到状态位置。 */
        [[nodiscard]] std::int64_t ContainmentBottomRaw(const DemoHostCharacterConfig& InConfig,
                                                        const DemoStepInput& InInput,
                                                        const HostGeometry::KernelRaw3& InStateOrigin) noexcept
        {
            return SampleContainment(InConfig, InInput, InStateOrigin).GlobalBottomZ;
        }

        /** @return 命中法线是否可站立（`n·up ≥ 阈值`，up = 内核 +Z ⇒ 点积就是法线 Z 分量）。 */
        [[nodiscard]] bool IsWalkableGroundNormal(const Contacts::SweepHit& InHit, std::int16_t InCosRaw) noexcept
        {
            return InHit.NormalZ >= InCosRaw;
        }

        /**
         * @brief 台阶判据（Jolt @c mWalkStairsStepForwardTest 的等价物）：这个命中是不是**能跨过去的
         *        低障碍**？
         *
         * 判据分两步，缺一不可：
         *   1. 命中点不高于 `脚底 + 台阶高`——比脚底高一整级的东西是墙 / 高台，照常阻挡；
         *   2. 从命中点沿法线的水平反方向往里挪 @ref DefaultGroundStepAheadRaw，向下探一次支撑面：
         *      它的顶面必须可站立，且落在同一台阶窗口内。
         *
         * 为什么第 2 步必须存在：胶囊底部是球面，陡坡的接触点同样贴近脚底（50° 坡上约 0.11 m），
         * 只看命中点高度会把 50° 坡当成台阶放过去，角色就会沿任意陡的坡面走上去。第 2 步里
         * 陡坡的顶面法线不可站立，判据因此不成立。
         */
        [[nodiscard]] bool IsSteppableLowObstacle(const HostGeometry::ReferenceWorld& InWorld,
                                                  const Contacts::SweepHit& InHit,
                                                  const ResolvedGroundFollow& InFollow,
                                                  std::int64_t InFootBottomZRaw) noexcept
        {
            // 命中点在顶边上：量化、皮肤与球面接触会让它比理论顶面高几个毫米，给一个接触量级的容差。
            if (InHit.HitPoint.Z > (InFootBottomZRaw + InFollow.ProbeUpRaw + DefaultGroundStepAheadRaw))
            {
                return false;
            }
            const double normalX{Contacts::DequantizeNormalAxis(InHit.NormalX)};
            const double normalY{Contacts::DequantizeNormalAxis(InHit.NormalY)};
            const double horizontalLength{std::sqrt((normalX * normalX) + (normalY * normalY))};
            if (!(horizontalLength > 1.0e-3))
            {
                // 法线竖直（顶面 / 底面）：不按低障碍处理，交给可站立面判据与常规阻挡。
                return false;
            }
            const auto Inward = [horizontalLength](std::int64_t InComponent, std::int64_t InPoint) noexcept
            {
                const double unit{(static_cast<double>(InComponent) / 32768.0) / horizontalLength};
                return InPoint -
                       static_cast<std::int64_t>(std::llround(unit * static_cast<double>(DefaultGroundStepAheadRaw)));
            };
            // 探针起点 + 量程都要留出球半径：命中的支撑面可能正好落在窗口上沿。
            const std::int64_t start{InFootBottomZRaw + InFollow.ProbeUpRaw + InFollow.ProbeRadiusRaw};
            const GroundSample ahead{ProbeGroundSurface(InWorld,
                                                        Inward(InHit.NormalX, InHit.HitPoint.X),
                                                        Inward(InHit.NormalY, InHit.HitPoint.Y),
                                                        start,
                                                        InFollow.ProbeUpRaw + InFollow.ProbeRadiusRaw,
                                                        InFollow.ProbeRadiusRaw)};
            // 向里探到的顶面还必须**不低于命中点**：低障碍/踢面时，顶面就是命中棱的顶；
            // 坡体**侧面**时，向里探到的是相邻低坡的顶面（低于命中的侧沿），那不是"能跨过去
            // 的台阶"，而是墙。缺这一条会在坡侧把角色放进实体内，随后卡在坡里穿模。
            return (ahead.HasHit != 0U) && (ahead.NormalZ >= InFollow.WalkableCosRaw) &&
                   (ahead.SurfaceZRaw <= (InFootBottomZRaw + InFollow.ProbeUpRaw)) &&
                   ((ahead.SurfaceZRaw + DefaultGroundStepAheadRaw) >= InHit.HitPoint.Z);
        }
    }  // namespace

    std::int32_t MakeFootSkinWidthRaw(std::int64_t InMinHalfRaw) noexcept
    {
        const std::int64_t tenPercent{(InMinHalfRaw > 0) ? (InMinHalfRaw / 10) : 0};
        const std::int64_t skin{(tenPercent > MinimumFootSkinRaw) ? tenPercent : MinimumFootSkinRaw};
        return HostGeometry::SaturateToInt32(skin);
    }

    std::int32_t EffectiveProbeSkinRaw(const DemoContactProbe& InProbe,
                                       const Contacts::SupportPolicy& InPolicy) noexcept
    {
        return (InProbe.SkinWidthRaw > 0) ? InProbe.SkinWidthRaw : InPolicy.SkinWidth;
    }

    HostGeometry::ReferenceWorld BuildDemoHostWorld(const DemoGroundRegion* InGrounds,
                                                    std::size_t InGroundCount,
                                                    const DemoWorldBox* InBoxes,
                                                    std::size_t InBoxCount,
                                                    std::uint32_t* OutDropped) noexcept
    {
        HostGeometry::ReferenceWorld world{};
        std::uint32_t dropped{0U};

        // 图元编号在**一次**装配里连续分配：地面在前、场景盒体在后。编号是 @c ContactKey::PrimitiveId
        // 的来源，必须唯一且确定；两个数组各编一套会让键在跨帧比较时产生歧义。
        std::uint32_t primitiveId{0U};

        // 地面分区与场景盒体走**同一个** AddBox 路径。内核眼里两者都是 AABB 加材质与标志位
        // （规范 §9.1：接触层只做"多接触判定、逐点发力、力加总"，几何由宿主持有，见 Slide.h:213），
        // 因此"台阶"与"平地"在这里没有任何区别，也就不可能再出现两个互相矛盾的世界。
        for (std::size_t index = 0U; (InGrounds != nullptr) && (index < InGroundCount); ++index)
        {
            const DemoGroundRegion& region{InGrounds[index]};
            const HostGeometry::KernelRaw3 min{region.MinX, region.MinY, region.Height - GroundThicknessRaw};
            const HostGeometry::KernelRaw3 max{region.MaxX, region.MaxY, region.Height};
            if (!HostGeometry::AddBox(world, min, max, ++primitiveId, region.Material, region.Flags))
            {
                ++dropped;
            }
        }

        for (std::size_t index = 0U; (InBoxes != nullptr) && (index < InBoxCount); ++index)
        {
            const DemoWorldBox& box{InBoxes[index]};
            if (!HostGeometry::AddBox(world, box.Min, box.Max, ++primitiveId, box.Material, box.Flags))
            {
                ++dropped;
            }
        }

        if (OutDropped != nullptr)
        {
            *OutDropped = dropped;
        }
        return world;
    }

    HostGeometry::ReferenceWorld BuildDemoHostWorld(const DemoGroundRegion* InGrounds,
                                                    std::size_t InGroundCount,
                                                    std::uint32_t* OutDropped) noexcept
    {
        return BuildDemoHostWorld(InGrounds, InGroundCount, nullptr, 0U, OutDropped);
    }

    std::uint32_t BuildDemoSubBodySupportTable(const DemoSubBodySupportInput& InInput,
                                               const DemoSubBodySupportTable& InPrevious,
                                               DemoSubBodySupportTable& OutTable) noexcept
    {
        // 去抖要读"上一帧"，而调用方通常把同一个表既当 InPrevious 又当 OutTable（状态就存在表里，
        // 内核不引入持久状态，见 ImplementationNotes §9）。因此**先**整块复制上一帧，再清空输出表。
        const DemoSubBodySupportTable previousTable{InPrevious};
        OutTable = DemoSubBodySupportTable{};

        if ((InInput.World == nullptr) || (InInput.Probes == nullptr))
        {
            return 0U;
        }

        const HostGeometry::ReferenceWorld& world{*InInput.World};
        const Contacts::ActorContacts kernelContacts{(InInput.Snapshot != nullptr)
                                                         ? Contacts::GetActorContacts(*InInput.Snapshot, 0U)
                                                         : Contacts::ActorContacts{nullptr, nullptr, 0U}};

        OutTable.RangeRaw = InInput.RangeRaw;
        const std::uint32_t count{
            static_cast<std::uint32_t>((InInput.ProbeCount < MaxDemoProbes) ? InInput.ProbeCount : MaxDemoProbes)};

        // 全角色一个值：包含组下包络的最低点（§9.7 的 @c proxyBottomZ）。
        std::int64_t envelopeMinZ{0};
        std::uint8_t envelopeValid{0U};

        for (std::uint32_t index{0U}; index < count; ++index)
        {
            const DemoContactProbe& probe{InInput.Probes[index]};
            const DemoSubBodySupport previous{(index < previousTable.Count) ? previousTable.Entries[index]
                                                                            : DemoSubBodySupport{}};

            DemoSubBodySupport entry{};
            entry.ProbeIndex = probe.ProbeIndex;
            entry.SubBodyIndex = index;
            entry.Role = probe.Role;
            entry.Kind = probe.Kind;
            entry.BoneNode = probe.BoneNode;
            entry.Shape = probe.Shape;

            // 本帧姿态按 ProbeIndex 精确匹配（不依赖数组顺序）：与接触层查询读**同一份**
            // @ref DemoStepInput::ProbeOffsets。偏移回退也与接触层完全一致（缺姿态时用探针的静态
            // 偏移）——支撑读数必须与内核接触读同一个点，否则两侧会各说各话。
            const DemoProbePosition* pose{FindProbePose(InInput, probe.ProbeIndex)};

            const HostGeometry::KernelRaw3 offset{pose != nullptr ? pose->Offset : probe.Offset};
            entry.Origin = HostGeometry::AddRaw(InInput.StateOrigin, offset);

            // 盒的竖直半长（OBB 的 AABB 投影）：与 @c SampleContainmentEnvelope 的下包络同一口径。
            // 盒底 = Origin.Z − 本值，§9.7 的逐子体 IK 用它把「盒底落到支撑面」折算成竖直目标。
            if (probe.Shape == Contacts::ShapeKind::Box)
            {
                const ProjectedBoxExtents extents{
                    ProjectOrientedBoxExtents(probe.HalfExtents,
                                              pose != nullptr ? pose->OrientationX : probe.LocalRotationX,
                                              pose != nullptr ? pose->OrientationY : probe.LocalRotationY,
                                              pose != nullptr ? pose->OrientationZ : probe.LocalRotationZ,
                                              pose != nullptr ? pose->OrientationW : probe.LocalRotationW)};
                entry.VerticalHalfRaw = extents.VerticalHalf;
            }
            else if (probe.Shape == Contacts::ShapeKind::Sphere)
            {
                entry.VerticalHalfRaw = probe.RadiusRaw;  // 球底 = 球心 − 半径
            }
            else if (probe.Shape == Contacts::ShapeKind::Capsule)
            {
                entry.VerticalHalfRaw = probe.CapsuleHalfHeightRaw + probe.RadiusRaw;
            }

            Contacts::SweepHit hit{};
            if (InInput.RangeRaw > 0)
            {
                hit = DownProbeSubBody(world, probe, pose, entry.Origin, InInput.RangeRaw);
            }

            // 只把法线朝上的命中当作支撑面：竖直墙 / 悬垂不是可站立面。§9.7:679 的 @c slopeOK
            // 在下面单独算（它有独立的 45° 阈值，与"朝上即可承载"不是同一个判据）。
            if ((hit.HasHit != 0U) && (hit.NormalZ > 0))
            {
                entry.HasSupport = 1U;
                entry.SupportZRaw = hit.HitPoint.Z;
                entry.Point = hit.HitPoint;
                entry.NormalX = hit.NormalX;
                entry.NormalY = hit.NormalY;
                entry.NormalZ = hit.NormalZ;
                entry.Material = MaterialAtSupportPoint(world, hit.HitPoint);
                entry.PenetrationRaw = hit.Penetration;
                entry.ClearanceRaw = entry.Origin.Z - hit.HitPoint.Z;
            }

            // 同一帧的内核接触合并：同一个世界、同一个 ProbeIndex，只取"朝上"的支撑接触。
            MergeKernelSupportContact(kernelContacts, probe.ProbeIndex, InInput.Policy, entry);

            // 去抖（规范 §9.7:676 的 @c debounce(nFrames = 2, hysteresis = 2 cm)）：状态落在宿主。
            //   * 连续 @ref SupportDebounceFrames 帧命中才确认（nFrames = 2）；
            //   * 已确认后，命中面与上一次的差在 @ref SupportDebounceHysteresisRaw（2 cm）内视为同一张面，
            //     不打断确认；跳出带则重新计数（新的面同样要连续两帧）；
            //   * 一次未命中即清零（"连续"的字面语义）。
            if (entry.HasSupport != 0U)
            {
                const bool sameSurface{
                    (previous.HasSupport != 0U) &&
                    (AbsRaw(entry.SupportZRaw - previous.SupportZRaw) <= SupportDebounceHysteresisRaw)};
                entry.HitStreak = sameSurface
                                      ? ((previous.HitStreak >= SupportDebounceFrames) ? SupportDebounceFrames
                                                                                       : (previous.HitStreak + 1U))
                                      : 1U;
                const bool keepConfirmed{sameSurface && (previous.Confirmed != 0U)};
                entry.Confirmed = ((entry.HitStreak >= SupportDebounceFrames) || keepConfirmed) ? 1U : 0U;
            }
            else
            {
                entry.HitStreak = 0U;
                entry.Confirmed = 0U;
            }

            // ===== §9.7 的逐子体地面判定量（0c）=====
            // stepMax：与内核冻结的 @c SupportPolicy::MaxStepHeight 同值，避免"包含层抬得上、IK 抬不了"。
            if (InInput.Policy != nullptr)
            {
                entry.StepMaxRaw = InInput.Policy->MaxStepHeight;
            }

            // proxyBottomZ / proxyBottomOffset / stepDown：包含组在该子体水平位置的下包络。
            const ContainmentEnvelopeSample envelope{
                SampleContainmentEnvelope(InInput, entry.Origin.X, entry.Origin.Y)};
            if (envelope.Valid != 0U)
            {
                entry.ProxyBottomZRaw = envelope.LocalBottomZ;
                entry.ProxyBottomOffsetRaw = entry.Origin.Z - envelope.LocalBottomZ;
                if (InInput.RangeRaw > entry.ProxyBottomOffsetRaw)
                {
                    entry.StepDownRaw = InInput.RangeRaw - entry.ProxyBottomOffsetRaw;
                }
                else
                {
                    entry.StepDownRaw = 0;
                }
                if ((envelopeValid == 0U) || (envelope.GlobalBottomZ < envelopeMinZ))
                {
                    envelopeMinZ = envelope.GlobalBottomZ;
                    envelopeValid = 1U;
                }
            }
            else
            {
                // 没有包含层子体（退化配置）：包络退化到子体参考点，stepDown 退化为整段量程。
                entry.ProxyBottomZRaw = entry.Origin.Z;
                entry.ProxyBottomOffsetRaw = 0;
                entry.StepDownRaw = InInput.RangeRaw;
            }

            // slopeOK：normal·up ≥ MaxSlopeCosRaw（cos45°）。up 取内核 +Z ⇒ 点积就是法线 Z 分量，
            // 与 @c AggregateSupport 的 @c ShiftRightRound(N·(0,0,32768), 15) = Nz 完全同口径。
            if ((InInput.Policy != nullptr) && (entry.HasSupport != 0U))
            {
                entry.SlopeOK = (entry.NormalZ >= InInput.Policy->MaxSlopeCosRaw) ? 1U : 0U;
            }

            OutTable.Entries[index] = entry;
            OutTable.Count = index + 1U;
        }

        // ===== §9.7 的 proxyFollowRate：限速后的代理下包络（全角色一个值）=====
        // 一帧延迟 + 步进式地形会让 @c groundZ / 根骨偏移单帧跳变（0.18 m 的台阶 = 10.8 m/s）。
        // 限速作用在**目标**上：物理位置仍由包含层扫掠与接触求解给出，不与 §9.3 的非穿透职责冲突。
        OutTable.ProxyBottomMinZRaw = envelopeValid != 0U ? envelopeMinZ : 0;
        const double deltaSeconds{Time::GetDeltaSeconds(InInput.Delta)};
        std::int64_t followStepRaw{0};
        if ((InInput.ProxyFollowRateRaw > 0) && (deltaSeconds > 0.0))
        {
            followStepRaw =
                static_cast<std::int64_t>(std::llround(static_cast<double>(InInput.ProxyFollowRateRaw) * deltaSeconds));
        }
        if (envelopeValid != 0U)
        {
            OutTable.ProxyFollowValid = 1U;
            OutTable.ProxyFollowZRaw = envelopeMinZ;
            if (previousTable.ProxyFollowValid != 0U)
            {
                // 有限速（followStepRaw > 0）时把单步变化钳到 rate·dt；rate ≤ 0 时直接取目标。
                std::int64_t delta{envelopeMinZ - previousTable.ProxyFollowZRaw};
                if (followStepRaw > 0)
                {
                    if (delta > followStepRaw)
                    {
                        delta = followStepRaw;
                    }
                    if (delta < -followStepRaw)
                    {
                        delta = -followStepRaw;
                    }
                }
                OutTable.ProxyFollowZRaw = previousTable.ProxyFollowZRaw + delta;
                OutTable.ProxyFollowDeltaRaw = delta;
            }
        }

        return OutTable.Count;
    }

    DemoStandAssembly BuildDemoStandProbes(const DemoStandAssemblyInput& InInput,
                                           DemoHostCharacterConfig& InOutConfig) noexcept
    {
        DemoStandAssembly assembly{};
        assembly.BothFeet = InInput.BothFeet;

        std::uint32_t probeCount{0U};

        // ① 躯干胶囊：**根固定**（@c BoneNode < 0），包含层里负责墙 / 柱阻挡与承重的凸体。
        if (InInput.IncludeCapsule && (probeCount < MaxDemoProbes))
        {
            DemoContactProbe& trunk{InOutConfig.Probes[probeCount]};
            trunk = DemoContactProbe{};
            trunk.ProbeIndex = probeCount;
            trunk.Role = InInput.CapsuleRole;
            trunk.Kind = InInput.CapsuleKind;
            trunk.Shape = Contacts::ShapeKind::Capsule;
            trunk.BoneNode = -1;
            trunk.RadiusRaw = RawFromMeters(InInput.CapsuleRadiusMeters);
            trunk.CapsuleHalfHeightRaw = RawFromMeters(InInput.CapsuleHalfHeightMeters);
            // 第 3 项：胶囊中心沿内核 Z 偏移（状态相对）。0 = 中心落在状态位置（旧行为）。
            trunk.Offset = HostGeometry::KernelRaw3{0, 0, RawFromMeters(InInput.CapsuleCenterOffsetMeters)};
            ++probeCount;
        }
        else if (InInput.IncludeCapsule)
        {
            assembly.Truncated = true;
        }

        // ② 足部趾 / 跟盒：跟骨骼，由 @c FitFootBox 逐骨拟合。
        // 同上：FootCount 公开可写，数组容量是 MaxDemoFeet。
        const std::uint32_t footCount{std::min(InInput.FootCount, static_cast<std::uint32_t>(MaxDemoFeet))};
        for (std::uint32_t index{0U}; index < footCount; ++index)
        {
            const DemoFootSubBody& foot{InInput.Feet[index]};
            if (foot.BoneNode < 0)
            {
                continue;
            }
            if (probeCount >= MaxDemoProbes)
            {
                assembly.Truncated = true;
                continue;
            }
            DemoContactProbe& probe{InOutConfig.Probes[probeCount]};
            probe = DemoContactProbe{};
            probe.ProbeIndex = probeCount;
            probe.Role = InInput.BothFeet ? Contacts::ProbeRole::Both : Contacts::ProbeRole::ContactProbe;
            probe.Kind = foot.Kind;
            // **接触层 = 球查询**（规范 §9.1 的分层表：「接触层 `ContactSensor` + `ThrustPoint` → 球 / 射线查询」）。
            // 球半径取该足部盒的**竖直半长**（模型 Y）：绑定姿势下球的底端与盒底重合，因此竖直探测带不变；
            // 但接触形状回到规范允许的球，不再是"跟骨骼的盒"（ContractGaps 第 37 条）。
            probe.Shape = Contacts::ShapeKind::Sphere;
            // 半径取**水平外接**半长（盒在模型 X / Z 上的较大者），球心再沿模型竖直上抬
            // (半径 − 竖直半长)：球底因此与盒底**逐位重合**，但接触面覆盖整只脚的水平足迹——
            // 只用竖直半长当半径会让脚趾球够不到陡坡面（26.57° 楔形实测会溜下去）。
            probe.RadiusRaw = (foot.HalfExtents.X > foot.HalfExtents.Z) ? foot.HalfExtents.X : foot.HalfExtents.Z;
            probe.BoneNode = foot.BoneNode;
            probe.LocalOffset = foot.LocalCenter;
            probe.HalfExtents = foot.HalfExtents;
            probe.LocalRotationX = foot.LocalRotationX;
            probe.LocalRotationY = foot.LocalRotationY;
            probe.LocalRotationZ = foot.LocalRotationZ;
            probe.LocalRotationW = foot.LocalRotationW;
            // **静态回退偏移**（绑定姿势、状态相对）：无骨架的宿主（基准 / 测试）拿不到每帧姿态时用它。
            // 有骨架的宿主每帧用 @c DemoProbePosition::Offset 覆盖它，因此不影响实机口径。
            const double sphereLift{Contacts::DequantizeContactPosition(probe.RadiusRaw) -
                                    Contacts::DequantizeContactPosition(foot.HalfExtents.Y)};
            probe.Offset =
                MakeStateRelativeProbeOffset(Contacts::DequantizeContactPosition(foot.ModelCenter.X),
                                             Contacts::DequantizeContactPosition(foot.ModelCenter.Y) + sphereLift,
                                             Contacts::DequantizeContactPosition(foot.ModelCenter.Z),
                                             InInput.ModelOriginOffsetMeters);
            // 接触层皮肤 = max(球半径的 10%, 8 mm)：下界依据见 HostBackend::MinimumFootSkinRaw。
            probe.SkinWidthRaw = MakeFootSkinWidthRaw(probe.RadiusRaw);
            ++probeCount;
        }

        // ③ **回退档**（默认关闭）：两只脚的根固定包含盒（该脚趾盒 ∪ 跟盒在绑定姿势的模型空间 AABB）。
        //    两盒在绑定姿势下轴对齐（@c FitFootBox 的局部姿态让 骨骼旋转 × 局部姿态 = 单位阵），并集
        //    仍是 AABB。姿态 = 单位阵做一次 Demo(x,y,z)→内核(x,z,y) 的轴序置换（并取反第三列恢复右手性），
        //    即绕内核 X 轴 +90°：四元数 (√2/2, 0, 0, √2/2)。
        if (!InInput.BothFeet && InInput.ContainmentFootBoxes)
        {
            constexpr double SqrtHalf{0.70710678118654752440};
            const std::int16_t bindX{Contacts::QuantizeNormalAxis(SqrtHalf)};
            const std::int16_t bindW{Contacts::QuantizeNormalAxis(SqrtHalf)};

            for (std::uint32_t foot{0U}; foot < 2U; ++foot)
            {
                if (probeCount >= MaxDemoProbes)
                {
                    assembly.Truncated = true;
                    break;
                }
                bool any{false};
                std::int64_t minX{0};
                std::int64_t minY{0};
                std::int64_t minZ{0};
                std::int64_t maxX{0};
                std::int64_t maxY{0};
                std::int64_t maxZ{0};
                for (std::uint32_t sub{0U}; sub < 2U; ++sub)
                {
                    const std::uint32_t footIndex{(foot * 2U) + sub};
                    if ((footIndex >= InInput.FootCount) || (InInput.Feet[footIndex].BoneNode < 0))
                    {
                        continue;
                    }
                    const DemoFootSubBody& fit{InInput.Feet[footIndex]};
                    const std::int64_t loX{fit.ModelCenter.X - fit.HalfExtents.X};
                    const std::int64_t loY{fit.ModelCenter.Y - fit.HalfExtents.Y};
                    const std::int64_t loZ{fit.ModelCenter.Z - fit.HalfExtents.Z};
                    const std::int64_t hiX{fit.ModelCenter.X + fit.HalfExtents.X};
                    const std::int64_t hiY{fit.ModelCenter.Y + fit.HalfExtents.Y};
                    const std::int64_t hiZ{fit.ModelCenter.Z + fit.HalfExtents.Z};
                    if (!any)
                    {
                        minX = loX;
                        minY = loY;
                        minZ = loZ;
                        maxX = hiX;
                        maxY = hiY;
                        maxZ = hiZ;
                        any = true;
                        continue;
                    }
                    minX = (loX < minX) ? loX : minX;
                    minY = (loY < minY) ? loY : minY;
                    minZ = (loZ < minZ) ? loZ : minZ;
                    maxX = (hiX > maxX) ? hiX : maxX;
                    maxY = (hiY > maxY) ? hiY : maxY;
                    maxZ = (hiZ > maxZ) ? hiZ : maxZ;
                }
                if (!any)
                {
                    continue;
                }

                const std::int64_t centerX{(minX + maxX) / 2};
                const std::int64_t centerY{(minY + maxY) / 2};
                const std::int64_t centerZ{(minZ + maxZ) / 2};
                const std::int64_t halfX{(maxX - minX) / 2};
                const std::int64_t halfY{(maxY - minY) / 2};
                const std::int64_t halfZ{(maxZ - minZ) / 2};

                DemoContactProbe& box{InOutConfig.Probes[probeCount]};
                box = DemoContactProbe{};
                box.ProbeIndex = probeCount;
                box.Role = Contacts::ProbeRole::Containment;
                box.Kind = Contacts::ContactKind::FootToe;
                box.Shape = Contacts::ShapeKind::Box;
                box.BoneNode = -1;
                // 根固定：静态偏移（相对状态位置），不写 LocalOffset / 每帧姿态。
                box.Offset = MakeStateRelativeProbeOffset(Contacts::DequantizeContactPosition(centerX),
                                                          Contacts::DequantizeContactPosition(centerY),
                                                          Contacts::DequantizeContactPosition(centerZ),
                                                          InInput.ModelOriginOffsetMeters);
                box.HalfExtents = HostGeometry::KernelRaw3{halfX, halfY, halfZ};
                box.LocalRotationX = bindX;
                box.LocalRotationW = bindW;
                // 包含组按**自身形状尺度的 10%**（§9.3）：不加 8 mm 下界（回退档保留旧口径）。
                const std::int64_t minHalf{MinHalfExtentRaw(box.HalfExtents)};
                box.SkinWidthRaw =
                    HostGeometry::SaturateToInt32(RawFromMeters(Contacts::DequantizeContactPosition(minHalf) * 0.1));
                if (box.SkinWidthRaw <= 0)
                {
                    box.SkinWidthRaw = 1;
                }
                ++probeCount;
            }
        }

        InOutConfig.ProbeCount = probeCount;

        // ===== 两层 skin（规范 §9.3 / §9.7）=====
        // **默认（分层）**：接触层逐子体取 max(形状 10%, 8 mm)（信号连续性下界，已写在探针上）；
        // 包含组取**离散化常量**，整组同值写进 @c SlideConfig::SkinWidth。两层可以不同值——只有同一个
        // 形状 @c role = Both 时才要求同口径，因此 @c BothFeet 档把两层拧成一个值。
        std::int32_t containmentSkinRaw{HostGeometry::SaturateToInt32(RawFromMeters(InInput.ContainmentSkinMeters))};
        std::int32_t contactSkinRaw{0};
        if (InInput.BothFeet)
        {
            contactSkinRaw = containmentSkinRaw;
        }
        else
        {
            for (std::uint32_t index{0U}; index < probeCount; ++index)
            {
                const DemoContactProbe& probe{InOutConfig.Probes[index]};
                if (IsDemoContainmentProbe(probe) || (probe.Shape != Contacts::ShapeKind::Box))
                {
                    continue;
                }
                contactSkinRaw = (probe.SkinWidthRaw > contactSkinRaw) ? probe.SkinWidthRaw : contactSkinRaw;
            }
        }
        if (containmentSkinRaw > 0)
        {
            for (std::uint32_t index{0U}; index < probeCount; ++index)
            {
                if (IsDemoContainmentProbe(InOutConfig.Probes[index]))
                {
                    InOutConfig.Probes[index].SkinWidthRaw = containmentSkinRaw;
                }
            }
            InOutConfig.Support.SkinWidth = containmentSkinRaw;
        }

        for (std::uint32_t index{0U}; index < probeCount; ++index)
        {
            if (IsDemoContainmentProbe(InOutConfig.Probes[index]))
            {
                ++assembly.ContainmentShapeCount;
            }
            else
            {
                ++assembly.ContactProbeCount;
            }
        }
        assembly.ProbeCount = probeCount;
        assembly.ContactSkinRaw = contactSkinRaw;
        assembly.ContainmentSkinRaw = containmentSkinRaw;
        return assembly;
    }

    DemoHostCharacterConfig MakeDemoHostCharacterConfig(double InMassKilograms) noexcept
    {
        DemoHostCharacterConfig config{};
        config.Delta = Time::TickDelta{1U, 60U, 0U};
        config.MassKilograms = (InMassKilograms > 0.0) ? InMassKilograms : 80.0;
        // 标准重力加速度（CGPM 定义的标称值），不用 9.81 这种两位近似。
        config.Gravity = StandardGravityMps2;
        config.PatternFriction = 0.9;
        config.AirPowerBudgetWatts = 520.0;

        config.Support = Contacts::MakeDefaultSupportPolicy();
        // **stepMax 0.30 → 0.18 m**（第 5 项）：内核的 @c Slide 在水平被挡时按"**抬满** MaxStepHeight
        // 再重试"实现抬步（Slide.cpp:512 「Applied = Up × MaxStepHeight」），于是爬 0.18 m 的台阶会被
        // **一次抬 0.30 m**，多出的 0.12 m 再靠重力落回来 —— 这正是"上/下台阶来回抖动"的根。
        // TestScene 的台阶高正是 0.18 m，把 stepMax 对齐到实际台阶高，抬多高就是爬多高。
        // 仍满足 §9.7 的"包含层抬得上、IK 抬得了"：0.18 ≤ 内核冻结值 0.30。
        // **单帧抬升 0.03 m**（照抄 Rapier @c CharacterAutostep 的 @c max_height 精神）：内核的抬步是
        // "抬满 MaxStepHeight 再重试"，单帧抬得越小、跨帧累积越多，就越平滑。0.18 时是**单帧传送**
        // 0.18 m（单帧最大跳 0.1833），0.03 时台阶侧移单帧最大跳降到 0.0378、>5 cm 的跳变从 2 次降到 0 次，
        // 着地 257/300 → 283/300。根骨偏移的门控**已解耦**（DemoContext::RootStepMaxMeters 仍为 0.18），
        // 所以坡上静止落点保持 1.7781。
        // **单帧抬升 0.18 m = 场景实际台阶高**（一帧跨上去），"精确落到台阶面"交给宿主的
        // @c snap_to_ground：抬升后若脚下仍有空档，snap 会在 0.37 m 阈值内按回台阶面并投影掉竖直速度。
        // 0.03 那种"多帧磨上去"会让用户看到"先抖几下再上台阶"。
        config.Support.MaxStepHeight = 3019899U;  // 0.18 m × 2^24
        config.Support.Reaction = Contacts::SupportReaction::Impulse;
        config.Support.SkinWidth = SkinWidthFor(HostGeometry::RawLength(3, 10));

        config.Solve.Budget.Model = Contacts::BudgetModel::LoadShare;
        config.Solve.Budget.MassKilograms = config.MassKilograms;
        config.Solve.Budget.Gravity = config.Gravity;
        config.Solve.DeltaSeconds = Time::GetDeltaSeconds(config.Delta);
        config.Solve.PowerBudgetWatts = config.AirPowerBudgetWatts;
        config.Solve.DefaultMaxForceNewtons = 0.0;

        config.Medium = Physics::MediumResponse{};
        config.Medium.Gravity = config.Gravity;

        config.Pattern = Locomotion::MakeHumanoidGroundPattern(config.MassKilograms);
        config.Pattern.Alpha = 0.0;
        config.Pattern.MuPattern = config.PatternFriction;

        config.WalkProfile.Id = 1U;
        config.WalkProfile.FMaxNewtons = 6.0 * config.MassKilograms;
        config.WalkProfile.TMaxSeconds = 0.2;
        config.WalkProfile.VTargetMps = 3.2;
        config.WalkProfile.Hold = Locomotion::HoldMode::Ramp;
        config.WalkProfile.Budget = Locomotion::BudgetKind::Own;
        // 档位功率预算（规范 §8.1 的 @c budget = own(P)）。@c OwnerBudget::Own 要求 @c BudgetPRaw > 0，
        // 因而这里必须给正值：0 W 会让求解层按契约把主动通道**整条撤销**。
        // 取值口径：取档位自身的机械功率上限 @c P = F_max·v_target（§8.5 的设计换算），它正好覆盖
        // 「力上限 × 目标速率」这个工作点：@c ProjectEnergy 的 ΔE = J·v + J²/(2m) 在 v = v_target 处
        // 首项就是 @c F_max·v_target·dt。走档 480 N × 3.2 m/s = 1536 W；冲刺 640 N × 6 m/s = 3840 W。
        // 旧值 520 W（空中功率档）会把走档主动通道投影到 α ≈ 0.7，实测只能到 ~1.4 m/s。
        config.WalkProfile.BudgetWatts = config.WalkProfile.FMaxNewtons * config.WalkProfile.VTargetMps;

        config.SprintProfile.Id = 2U;
        config.SprintProfile.FMaxNewtons = 8.0 * config.MassKilograms;
        config.SprintProfile.TMaxSeconds = 0.5;
        config.SprintProfile.VTargetMps = 6.0;
        config.SprintProfile.Hold = Locomotion::HoldMode::Ramp;
        config.SprintProfile.Budget = Locomotion::BudgetKind::Own;
        config.SprintProfile.BudgetWatts = config.SprintProfile.FMaxNewtons * config.SprintProfile.VTargetMps;

        config.JumpProfile.Id = 3U;
        config.JumpProfile.FMaxNewtons = 6.0 * config.MassKilograms;
        config.JumpProfile.TMaxSeconds = 0.0;
        config.JumpProfile.VTargetMps = 4.429;
        config.JumpProfile.Hold = Locomotion::HoldMode::Instant;
        config.JumpProfile.Flags = static_cast<std::uint8_t>(Locomotion::ImpulseProfileFlag::InstantCharge);
        config.JumpProfile.Budget = Locomotion::BudgetKind::SharedAir;

        // 默认探针布局：躯干球 + 两个足部接触子体（多足只是探针表更长）。调用方按动画姿态覆盖偏移。
        //
        // 注意 @c Role（规范 §9.2 role）：躯干球在这里是 @c ProbeRole::Both——它既写接触（产生支撑），
        // 又是包含层的唯一子体，正是"一个子体、两种查询"的最小示例；包含层不再有独立的形状数组。
        config.ProbeCount = 3U;
        config.Probes[0].ProbeIndex = 0U;
        config.Probes[0].Role = Contacts::ProbeRole::Both;
        config.Probes[0].Kind = Contacts::ContactKind::Hip;
        config.Probes[0].RadiusRaw = HostGeometry::RawLength(3, 10);

        config.Probes[1].ProbeIndex = 1U;
        config.Probes[1].Role = Contacts::ProbeRole::ContactProbe;
        config.Probes[1].Kind = Contacts::ContactKind::FootToe;
        config.Probes[1].RadiusRaw = HostGeometry::RawLength(12, 100);
        config.Probes[1].Offset = HostGeometry::KernelRaw3{0, 0, -HostGeometry::RawLength(9, 10)};

        config.Probes[2] = config.Probes[1];
        config.Probes[2].ProbeIndex = 2U;
        config.Probes[2].Kind = Contacts::ContactKind::FootHeel;

        config.Thrust.ActId = 1U;
        config.Thrust.Priority = Locomotion::PriorityNormal;
        config.Thrust.Gate = Locomotion::GateKind::Always;
        config.Thrust.Accumulate = Locomotion::AccumulateMode::Override;
        config.Thrust.BudgetScope = Locomotion::OwnerBudget::Own;
        config.Thrust.BudgetPRaw = Locomotion::QuantizePowerRaw(config.Solve.PowerBudgetWatts);
        config.Thrust.VMaxRaw = Locomotion::QuantizeVMaxRaw(config.Pattern.VTargetMps);

        // 默认包含层形状组 = 上面那颗 @c Role == Both 的躯干球：规范 §9.3 形状组里"1 个凸体"的退化
        // 情形。调用方按状态换成组（人形 @c stand = 躯干胶囊 + 每只脚趾 / 跟两个盒，共 5 个包含体），
        // 由 Demo 的 stand 装配函数提供。
        // 扫掠半径 = 物理半径 − 皮肤，由 @ref StepDemoHostCharacter 在扫掠时现算。
        return config;
    }

    HostGeometry::KernelRaw3 MakeStateRelativeProbeOffset(double InModelX,
                                                          double InModelY,
                                                          double InModelZ,
                                                          double InModelOriginOffsetMeters) noexcept
    {
        // 模型空间是 Y 上，内核是 Z 上：内核(X, Y, Z) = (模型 X, 模型 Z, 模型 Y + 原点偏移)。
        const auto ToRaw = [](double InMeters) -> std::int64_t
        { return HostGeometry::RawLength(static_cast<std::int64_t>(std::llround(InMeters * 1000.0)), 1000); };
        return HostGeometry::KernelRaw3{ToRaw(InModelX), ToRaw(InModelZ), ToRaw(InModelY + InModelOriginOffsetMeters)};
    }

    Physics::VelocityVector GetDemoHostVelocity(const DemoHostCharacter& InCharacter) noexcept
    {
        return Physics::GetVelocity(InCharacter.State);
    }

    DemoStepResult StepDemoHostCharacter(DemoHostCharacter& InOutCharacter,
                                         const DemoHostCharacterConfig& InConfig,
                                         const DemoStepInput& InInput) noexcept
    {
        DemoStepResult result{};

        const double deltaSeconds{Time::GetDeltaSeconds(InConfig.Delta)};
        const Physics::VelocityVector velocity{Physics::GetVelocity(InOutCharacter.State)};

        // 状态位置（1/2^24 m）+ 探针偏移。
        const std::int64_t baseX{PositionToContactRaw(InOutCharacter.State.PositionX)};
        const std::int64_t baseY{PositionToContactRaw(InOutCharacter.State.PositionY)};
        const std::int64_t baseZ{PositionToContactRaw(InOutCharacter.State.PositionZ)};

        Contacts::ProbeRequestBatch batch{};
        std::uint32_t requests{0U};
        // ProbeCount 是公开可写的宿主字段，Probes 表的容量固定为 MaxDemoProbes。
        const std::uint32_t hostProbeCount{std::min(InConfig.ProbeCount, static_cast<std::uint32_t>(MaxDemoProbes))};
        for (std::uint32_t index = 0U; index < hostProbeCount; ++index)
        {
            const DemoContactProbe& probe{InConfig.Probes[index]};

            // 接触层子集 = @c Role != @c Containment（规范 §9.2 role）：@c ContactProbe 与 @c Both
            // 都写接触，@c Containment 只做包含层扫掠、不进查询批次。后端
            // @c HostGeometry::FillSnapshotFromProbeBatch 同样只跳过 @c Containment，两边同一口径。
            if (probe.Role == Contacts::ProbeRole::Containment)
            {
                continue;
            }

            // 按 @c ProbeIndex 精确匹配宿主给出的偏移与姿态：宿主可能因为骨骼缺失而跳过某个探针，
            // 按下标顺序取会整体错位（探针就会挂到别的骨骼上）。
            const DemoProbePosition* pose{nullptr};
            const std::uint32_t offsetCount{
                std::min(InInput.ProbeOffsetCount, static_cast<std::uint32_t>(MaxDemoProbes))};
            for (std::uint32_t slot = 0U; slot < offsetCount; ++slot)
            {
                if (InInput.ProbeOffsets[slot].ProbeIndex == probe.ProbeIndex)
                {
                    pose = &InInput.ProbeOffsets[slot];
                    break;
                }
            }
            const HostGeometry::KernelRaw3 offset{pose != nullptr ? pose->Offset : probe.Offset};
            // 接触层查询的 skin = 该子体**自身**的生效 skin（规范 §9.3 的三偏移之一）。
            const std::int32_t skin{EffectiveProbeSkinRaw(probe, InConfig.Support)};

            batch.ActorId[requests] = 0U;
            batch.ProbeIndex[requests] = probe.ProbeIndex;
            batch.Role[requests] = probe.Role;
            batch.ShapeKinds[requests] = probe.Shape;
            batch.PositionX[requests] = baseX + offset.X;
            batch.PositionY[requests] = baseY + offset.Y;
            batch.PositionZ[requests] = baseZ + offset.Z;
            batch.PreviousPositionX[requests] = batch.PositionX[requests];
            batch.PreviousPositionY[requests] = batch.PositionY[requests];
            batch.PreviousPositionZ[requests] = batch.PositionZ[requests];
            batch.QueryKinds[requests] = Contacts::QueryKind::Overlap;
            if (probe.Shape == Contacts::ShapeKind::Box)
            {
                // 查询体积 = 物理半长 + 皮肤（与球/胶囊的"半径 + 皮肤"同一口径）。
                batch.BoxHalfExtentsX[requests] = HostGeometry::SaturateToInt32(probe.HalfExtents.X + skin);
                batch.BoxHalfExtentsY[requests] = HostGeometry::SaturateToInt32(probe.HalfExtents.Y + skin);
                batch.BoxHalfExtentsZ[requests] = HostGeometry::SaturateToInt32(probe.HalfExtents.Z + skin);
                if (pose != nullptr)
                {
                    batch.OrientationX[requests] = pose->OrientationX;
                    batch.OrientationY[requests] = pose->OrientationY;
                    batch.OrientationZ[requests] = pose->OrientationZ;
                    batch.OrientationW[requests] = pose->OrientationW;
                }
            }
            else
            {
                batch.Radius[requests] = HostGeometry::SaturateToInt32(probe.RadiusRaw + skin);
                batch.CapsuleHalfHeight[requests] = HostGeometry::SaturateToInt32(probe.CapsuleHalfHeightRaw + skin);
            }
            ++requests;
        }
        batch.Count = requests;

        // 逐子体支撑表的组装口径只有这一处（规范 §9.7 的逐脚地面判定）：步首状态位置 + 探针表 +
        // 本帧姿态 + **同一个**物理世界；内核快照可选。放在内核查询前后紧邻的位置，是为了让"宿主支撑
        // 读数"与"内核接触"读同一时刻、同一个世界的同一个点（§9.1 把几何留给宿主，Slide.h:213）。
        const auto buildSupport = [&InOutCharacter, &InConfig, &InInput, baseX, baseY, baseZ](
                                      const Contacts::CollisionSnapshot* InSnapshot) noexcept
        {
            DemoSubBodySupportInput supportInput{};
            supportInput.World = &InInput.World;
            supportInput.Probes = InConfig.Probes;
            supportInput.ProbeCount = InConfig.ProbeCount;
            supportInput.Poses = InInput.ProbeOffsets;
            supportInput.PoseCount = InInput.ProbeOffsetCount;
            supportInput.StateOrigin = HostGeometry::KernelRaw3{baseX, baseY, baseZ};
            supportInput.RangeRaw = InConfig.SupportProbeRangeRaw;
            supportInput.Snapshot = InSnapshot;
            // §9.7：策略给出 stepMax / slopeOK 阈值，配置给出 proxyFollowRate 与步长。
            supportInput.Policy = &InConfig.Support;
            supportInput.ProxyFollowRateRaw = InConfig.ProxyFollowRateRaw;
            supportInput.Delta = InConfig.Delta;
            // 去抖状态就存在表里：InPrevious 与 OutTable 是同一个对象，别名安全由实现保证。
            (void)BuildDemoSubBodySupportTable(
                supportInput, InOutCharacter.SubBodySupport, InOutCharacter.SubBodySupport);
        };

        // 接触层查询。**没有接触层探针也要继续往下走**：位置层（重力、包含层 collide-and-slide、
        // 地面吸附）的职责不依赖接触查询，整步早退会让"只有包含层的角色"完全不动。这里只把
        // 上一帧的快照清掉（否则求解层会拿旧接触继续算），支撑表按"无内核接触"重建。
        HostGeometry::ProbeQueryReport report{};
        if (requests == 0U)
        {
            InOutCharacter.Snapshot = Contacts::CollisionSnapshot{};
            result.ContactCount = 0U;
        }
        else
        {
            report = HostGeometry::FillSnapshotFromProbeBatch(InInput.World, batch, InOutCharacter.Snapshot);
            result.ContactCount = report.ContactsWritten;
        }

        // 逐探针附加表面速度（支撑脚的“传送带”）：宿主给出脚相对身体的速度，摩擦因此
        // 作用在脚与地面的真实滑移上，而不是把身体当成在地面上滑动。
        {
            const Contacts::ActorContactIndex* actorIndex{Contacts::GetActorContactIndex(InOutCharacter.Snapshot, 0U)};
            if (actorIndex != nullptr)
            {
                const std::uint32_t first{actorIndex->FirstContact};
                const std::uint32_t count{actorIndex->ContactCount};
                for (std::uint32_t slot{0U}; slot < count; ++slot)
                {
                    const std::uint32_t contactIndex{first + slot};
                    Contacts::ContactHot& hot{InOutCharacter.Snapshot.HotPool[contactIndex]};
                    Contacts::ContactCold& cold{InOutCharacter.Snapshot.ColdPool[contactIndex]};
                    const std::uint32_t poseCount{
                        std::min(InInput.ProbeOffsetCount, static_cast<std::uint32_t>(MaxDemoProbes))};
                    for (std::uint32_t poseIndex{0U}; poseIndex < poseCount; ++poseIndex)
                    {
                        const DemoProbePosition& pose{InInput.ProbeOffsets[poseIndex]};
                        if ((pose.ProbeIndex != hot.Key.ProbeIndex) ||
                            ((pose.SurfaceVelocity.X == 0) && (pose.SurfaceVelocity.Y == 0) &&
                             (pose.SurfaceVelocity.Z == 0)))
                        {
                            continue;
                        }
                        cold.SurfaceVelocityX = HostGeometry::SaturateToInt32(
                            static_cast<std::int64_t>(cold.SurfaceVelocityX) + pose.SurfaceVelocity.X);
                        cold.SurfaceVelocityY = HostGeometry::SaturateToInt32(
                            static_cast<std::int64_t>(cold.SurfaceVelocityY) + pose.SurfaceVelocity.Y);
                        cold.SurfaceVelocityZ = HostGeometry::SaturateToInt32(
                            static_cast<std::int64_t>(cold.SurfaceVelocityZ) + pose.SurfaceVelocity.Z);
                        break;
                    }
                }
            }
        }

        buildSupport(&InOutCharacter.Snapshot);

        const Contacts::SupportContext context{HostGeometry::MakeSupportContext(InInput.World, velocity, true)};
        result.Context = context;

        Contacts::SupportFrame frame{};
        const bool grounded{Contacts::AggregateSupport(Contacts::GetActorContacts(InOutCharacter.Snapshot, 0U),
                                                       Contacts::GetActorContacts(InOutCharacter.PreviousSnapshot, 0U),
                                                       InConfig.Support,
                                                       frame,
                                                       context)};
        frame.Grounded = grounded ? 1U : 0U;
        InOutCharacter.Frame = frame;

        // 落地吸收**不在这里做**：统一接触法则的法向分支已经会吸收入射的法向动量
        // （@c SolvePassivePoint 的 J_hold + m·max(0, −v_n)，受执行器上限钳制），
        // 宿主再插手就会重复吸收。宿主侧只需给接触层正确的探针与预算。

        // 预算单独构造一次：求解层只消费它，但 HUD/调试层要读牵引数据（可用量、消耗）。
        Contacts::ContactBudgetInput budgetInput{};
        budgetInput.Current = Contacts::GetActorContacts(InOutCharacter.Snapshot, 0U);
        budgetInput.Previous = Contacts::GetActorContacts(InOutCharacter.PreviousSnapshot, 0U);
        budgetInput.Policy = InConfig.Support;
        budgetInput.Context = context;
        budgetInput.Config = InConfig.Solve.Budget;
        (void)Contacts::BuildContactBudget(budgetInput, InOutCharacter.Budget);

        // ===== E-A 只读诊断：某子体在 ContactBudget 里的处境（默认关闭）=====
        // 判定「承重形状是否进入 §9.7 的参与集合」：Hip 默认不参与地面判定，若 GateOpen 全 0 则摩擦锥为空。
        if (InInput.TraceBudgetProbe >= 0)
        {
            const Contacts::ContactBudget& budget{InOutCharacter.Budget};
            std::int32_t coneRaw{0};
            std::uint32_t matched{0U};
            for (std::uint32_t index{0U}; index < budget.PointCount; ++index)
            {
                const Contacts::BudgetPoint& point{budget.Points[index]};
                if (static_cast<std::int32_t>(point.Key.ProbeIndex) != InInput.TraceBudgetProbe)
                {
                    continue;
                }
                ++matched;
                coneRaw += point.FrictionForceRaw;
                std::printf("BUDGET probe=%d pt=%u gate=%u Nk_raw=%d Nk=%.4f N mu=%.4f F_raw=%d F=%.4f N nz=%.4f\n",
                            InInput.TraceBudgetProbe,
                            index,
                            static_cast<unsigned int>(point.GateOpen),
                            point.NormalForceRaw,
                            static_cast<double>(point.NormalForceRaw) / 1024.0,
                            static_cast<double>(point.FrictionRaw) / 32768.0,
                            point.FrictionForceRaw,
                            static_cast<double>(point.FrictionForceRaw) / 1024.0,
                            static_cast<double>(Contacts::DequantizeNormalAxis(point.NormalZ)));
            }
            std::printf("BUDGET probe=%d points=%u cone_raw=%d cone=%.4f N participants=%u pointCount=%u\n",
                        InInput.TraceBudgetProbe,
                        matched,
                        coneRaw,
                        static_cast<double>(coneRaw) / 1024.0,
                        budget.ParticipantCount,
                        budget.PointCount);
        }

        Contacts::ContactSolveInput solve{};
        solve.Snapshot = &InOutCharacter.Snapshot;
        solve.PreviousSnapshot = &InOutCharacter.PreviousSnapshot;
        solve.ActorIndex = 0U;
        solve.PreviousActorIndex = 0U;
        solve.Frame = frame;
        solve.Support = InConfig.Support;
        solve.Context = context;
        solve.Velocity = velocity;
        solve.BaseImpulse = InInput.BaseImpulse;
        // 主动通道必须有授权才会被求解层放行（规范 §10.3 规则 ④）；Always 表示不做接触类别门控。
        // 授权声明的功率预算取**本步的**预算，而不是配置里的默认值：预算为 0 的调用必须
        // 真的撤销主动通道（否则"0 W"会被一个隐形的非零授权预算悄悄绕过）。
        Locomotion::AuthorityGrant grant{InConfig.Thrust};
        grant.BudgetPRaw = Locomotion::QuantizePowerRaw(InInput.PowerBudgetWatts);
        solve.Grants = &grant;
        solve.GrantCount =
            (InInput.BaseImpulse.X != 0.0) || (InInput.BaseImpulse.Y != 0.0) || (InInput.BaseImpulse.Z != 0.0) ? 1U
                                                                                                               : 0U;
        solve.Config = InConfig.Solve;
        // 求解层读的是 @c solve.Config.PowerBudgetWatts（不是授权里的裸值）：两处必须同步，
        // 否则"本步 0 W"会被配置里的默认预算悄悄绕过。
        solve.Config.PowerBudgetWatts = InInput.PowerBudgetWatts;

        // 强制位移通道：与接触账本分开记账（规范 §12.2）。
        const Locomotion::ForcedLedger forced{Locomotion::ApplyForcedMomentum(
            InOutCharacter.PendingForced, InOutCharacter.State, InConfig.MassKilograms, deltaSeconds)};
        InOutCharacter.Forced = forced;

        // 求解层必须看到**工位层**速度（含残差），与 StepWithContacts 的装配逐项一致，
        // 否则被动通道会因为丢残差而与旧路径差最后一位。
        Physics::WorkingState solveWorking{InOutCharacter.Working};
        Physics::LoadFromCanonical(InOutCharacter.State, solveWorking);
        solve.Velocity =
            Physics::VelocityVector{solveWorking.VelocityX, solveWorking.VelocityY, solveWorking.VelocityZ};
        solve.Config.Budget.MassKilograms = Math::DequantizeMass(InOutCharacter.State.MassGram);
        solve.Config.DeltaSeconds = deltaSeconds;
        const Contacts::ContactSolveResult solved{
            Contacts::SolveContacts(solve, InInput.ChannelImpulses, InInput.ChannelImpulseCount)};
        result.ActiveTorque = solved.Wrench.TActive;
        InOutCharacter.Ledger = solved.Ledger;
        InOutCharacter.Wrench = solved.Wrench;

        Physics::StepInput step{};
        step.State = InOutCharacter.State;
        step.Working = InOutCharacter.Working;
        step.Delta = InConfig.Delta;
        // 通道分离按**来源**：主动冲量已在求解层按通道投影（含功率预算），强制冲量按契约
        // 既不要求授权、也不参与功率预算，因此在这里直接叠加；被动约束反力走持续通道。
        // 旧实现把强制冲量并进 BaseImpulse，经接触主动通道被门控整条丢掉、又被预算缩放。
        step.Impulse = Physics::ImpulseVector{solved.JActive.X + forced.AppliedImpulse.X,
                                              solved.JActive.Y + forced.AppliedImpulse.Y,
                                              solved.JActive.Z + forced.AppliedImpulse.Z};
        step.SustainedImpulse = solved.JPassive;
        step.Medium = InConfig.Medium;
        step.PowerBudgetWatts = InInput.PowerBudgetWatts;
        step.StepIndex = InOutCharacter.StepIndex;

        const Physics::StepResult stepped{Physics::StepAuthorized(step)};
        InOutCharacter.State = stepped.State;
        InOutCharacter.Working = stepped.Working;

        const HostGeometry::KernelRaw3 start{baseX, baseY, baseZ};
        const std::int64_t endX{PositionToContactRaw(InOutCharacter.State.PositionX)};
        const std::int64_t endY{PositionToContactRaw(InOutCharacter.State.PositionY)};
        const std::int64_t endZ{PositionToContactRaw(InOutCharacter.State.PositionZ)};

        // ===== 地面跟随（坡面 / 台阶）：本步生效参数、起始下包络与"上一步是否站在地上" =====
        // 竖直位置的权威在**吸附**而不是重力：站在地上时水平扫掠只带走水平位移，竖直由支撑面
        // 给出；空中仍走全 3D 扫掠（重力 + 真实几何阻挡）。
        const ResolvedGroundFollow follow{ResolveGroundFollow(InConfig)};
        DemoGroundState ground{};
        ground.FollowEnabled = follow.Enabled ? 1U : 0U;
        const ContainmentEnvelopeSample containment{follow.Enabled ? SampleContainment(InConfig, InInput, start)
                                                                   : ContainmentEnvelopeSample{}};
        const std::int64_t startFootBottom{follow.Enabled ? containment.GlobalBottomZ : baseZ};
        ground.FootBottomZRaw = startFootBottom;
        const bool groundedBefore{follow.Enabled && (InOutCharacter.Ground.Grounded != 0U)};

        HostGeometry::KernelRaw3 displacement{endX - start.X, endY - start.Y, endZ - start.Z};
        if (groundedBefore)
        {
            displacement.Z = 0;
        }
        // 台阶不在这里抬身体：身体由**低通跟随**（见下面的吸附）连续抬上去，前视 / 锁存都不需要。
        // 低通让身体像被"压进地形"一样跟随，踏面的离散跳变被摊成连续上升；脚的差异全部由
        // 逐脚 IK 吸收（先埋后抬）。包含层扫掠本来就放过可站立面与低障碍，身体暂时比踏面低
        // 不会挡住水平位移，也不会把角色卡在立面棱上。
        // 位置层：容纳扫掠是位置非穿透的唯一保证。
        Contacts::SlideConfig slideConfig{Contacts::MakeSlideConfigFromSupportPolicy(InConfig.Support, InConfig.Delta)};
        if (follow.Enabled)
        {
            // 抬步由宿主的**台阶前视**完成（前缘越过立面就把身体抬到踏面，见 @ref ProbeStepAhead）。
            // 内核的"抬满 @c MaxStepHeight 再重试"只会盲抬一整级：0.45 m 的障碍够不着、它的抬升
            // 照样发生，身体被抬到半空再摔回来（实测冲刺撞 0.45 m 障碍时单 tick 竖向瞬移 0.19 m）；
            // 0.18 m 的台阶又多抬 0.12 m 再落回。两条路径同时开就会互相打架。
            slideConfig.MaxStepHeight = 0U;
        }

        // 可站立面**始终**按地面处理（只要开了地面跟随）：身体高度由吸附决定，坡面在任何状态下都
        // 不该把身体沿法线推开。只在"已接地"的步里放过会留下一个死循环——站在坡上时胶囊底部球面
        // 比切点低 r·(1/cosθ − 1)（32° 时 5.4 cm），首个 tick 不接地就只做穿透恢复，于是被推开 5 cm、
        // 超出落地容差、永远接不了地（实测坡上 Idle 180 tick 全部 grounded=0）。
        // 空中也不会因此穿地：吸附探针的窗口覆盖身体上方一个台阶高，逐 tick 的下落量（6 m/s 时 0.1 m）
        // 远小于它。
        const bool passWalkable{follow.Enabled};
        // 抬步的"下扫到接触"阶段（内核 @c SlidePhase::StepDescend）必须看到真实地面，不放行可站立面。
        const std::uint8_t descendPhase{static_cast<std::uint8_t>(Contacts::SlidePhase::StepDescend)};

        Contacts::SlideState slideState{Contacts::MakeSlideState(slideConfig, start, displacement)};
        Contacts::SlideResult slideResult{};
        // A-2 口径：每个包含层子体、每条 Slide 命令各算一次实际几何扫掠
        // （见 @ref DemoStepResult::ShapeSweepCount）。被跳过的子体不计。
        std::uint32_t shapeSweeps{0U};
        if (Contacts::IsSlideDone(slideState))
        {
            slideResult.Position = slideState.Position;
            slideResult.Displacement = displacement;
            slideResult.SweepCount = slideState.SweepCount;
            slideResult.Flags = slideState.Flags;
            slideResult.Done = 1U;
        }
        else
        {
            for (;;)
            {
                const Contacts::SlideCommand command{Contacts::GetNextSlideCommand(slideState)};

                // 包含层是**子体集合的视图**（规范 §9.3 的"按状态选定的固定形状组"）：遍历
                // @c Role != @c ContactProbe 的探针，逐子体扫掠，取**最早**的一次命中交给 Slide。
                // 形状组的扫掠 = 各子体扫掠的并集，"取最早"是保守且确定性的做法（与单个胶囊两端点同一口径）。
                // 扫掠口径：球 / 胶囊半径 = 物理半径 − Support.SkinWidth；盒的逐轴半长同样减去皮肤
                // （Minkowski 内缩）。Slide 命中处再加同一个 SkinWidth，两者相抵后物理形状停在接触面上。
                // 偏移与姿态**直接复用接触层同一帧已经算好的 @c ProbeOffsets**，不再另算一遍。
                Contacts::SweepHit hit{};
                // 同接触层：ProbeCount 公开可写，表容量固定为 MaxDemoProbes。
                const std::uint32_t containmentProbeCount{
                    std::min(InConfig.ProbeCount, static_cast<std::uint32_t>(MaxDemoProbes))};
                for (std::uint32_t probeIndex = 0U; probeIndex < containmentProbeCount; ++probeIndex)
                {
                    const DemoContactProbe& probe{InConfig.Probes[probeIndex]};
                    if (!IsDemoContainmentProbe(probe))
                    {
                        continue;
                    }
                    // C3 修复：包含层扫掠用**该包含子体自己的**生效 skin，与接触层同口径。
                    // 旧实现用"全部探针 skin 的最大值"（@c Support.SkinWidth），接触层用逐探针值，
                    // 两层相对同一张面会差出 `skin_包含 − skin_接触`（见 §3 的三偏移相抵）。
                    // 注意内核 @c Slide 的命中补偿是单个 @c SlideConfig::SkinWidth（= 策略 skin），
                    // 因此宿主必须让**整组**包含子体的生效 skin 都等于它，Demo 侧由 stand 装配函数保证。
                    const std::int64_t skin{EffectiveProbeSkinRaw(probe, InConfig.Support)};
                    // 与接触层同一套匹配口径：按 @c ProbeIndex 取本帧姿态（不依赖数组顺序）。
                    const DemoProbePosition* pose{nullptr};
                    const std::uint32_t containmentOffsetCount{
                        std::min(InInput.ProbeOffsetCount, static_cast<std::uint32_t>(MaxDemoProbes))};
                    for (std::uint32_t slot = 0U; slot < containmentOffsetCount; ++slot)
                    {
                        if (InInput.ProbeOffsets[slot].ProbeIndex == probe.ProbeIndex)
                        {
                            pose = &InInput.ProbeOffsets[slot];
                            break;
                        }
                    }
                    // 本帧姿态缺失时：不跟动画的子体（@c BoneNode < 0）回落到配置里的静态偏移与姿态；
                    // 跟骨骼的子体**必须**由宿主每帧给出，拿不到就跳过（绝不拿骨骼局部偏移当状态相对偏移用）。
                    if ((pose == nullptr) && (probe.BoneNode >= 0))
                    {
                        continue;
                    }
                    const HostGeometry::KernelRaw3 offset{pose != nullptr ? pose->Offset : probe.Offset};

                    Contacts::SweepHit candidate{};
                    if (probe.Shape == Contacts::ShapeKind::Box)
                    {
                        // 形状由子体的 @c Shape 字段决定（规范 §9.2 @c localShape）：盒走**精确**扫掠 SAT，
                        // 不再走外接球保守近似；姿态每帧由骨骼矩阵解出；整步内盒只平移、不旋转。
                        HostGeometry::RefOrientedBox box{};
                        box.Center = HostGeometry::AddRaw(command.From, offset);
                        box.HalfExtents = HostGeometry::KernelRaw3{
                            probe.HalfExtents.X - skin, probe.HalfExtents.Y - skin, probe.HalfExtents.Z - skin};
                        if (!(box.HalfExtents.X > 0) || !(box.HalfExtents.Y > 0) || !(box.HalfExtents.Z > 0))
                        {
                            // 皮肤吃掉了某个半长 ⇒ 扫掠形状退化；与半径 ≤ 0 同一处理（跳过，不静默当成点）。
                            continue;
                        }
                        if (pose != nullptr)
                        {
                            box.OrientationX = pose->OrientationX;
                            box.OrientationY = pose->OrientationY;
                            box.OrientationZ = pose->OrientationZ;
                            box.OrientationW = pose->OrientationW;
                        }
                        else
                        {
                            box.OrientationX = probe.LocalRotationX;
                            box.OrientationY = probe.LocalRotationY;
                            box.OrientationZ = probe.LocalRotationZ;
                            box.OrientationW = probe.LocalRotationW;
                        }
                        candidate = HostGeometry::SweepOrientedBox(
                            InInput.World, box, HostGeometry::AddRaw(command.To, offset));
                    }
                    else
                    {
                        const std::int64_t radius{probe.RadiusRaw - skin};
                        if (radius <= 0)
                        {
                            continue;
                        }
                        const std::int64_t halfHeight{(probe.CapsuleHalfHeightRaw > 0) ? probe.CapsuleHalfHeightRaw
                                                                                       : 0};
                        // 两端球心沿**姿态后的局部 Z 轴**（第 42 条修复）：此前按内核 Z 偏移，倾斜胶囊
                        // （`proxy.up` 写进 @c LocalRotation）被当成竖直胶囊，倾角对物理毫无影响。
                        double axisX{0.0};
                        double axisY{0.0};
                        double axisZ{1.0};
                        CapsuleAxisUnit(pose != nullptr ? pose->OrientationX : probe.LocalRotationX,
                                        pose != nullptr ? pose->OrientationY : probe.LocalRotationY,
                                        pose != nullptr ? pose->OrientationZ : probe.LocalRotationZ,
                                        pose != nullptr ? pose->OrientationW : probe.LocalRotationW,
                                        axisX,
                                        axisY,
                                        axisZ);
                        const std::int64_t axisOffsetX{std::llround(static_cast<double>(halfHeight) * axisX)};
                        const std::int64_t axisOffsetY{std::llround(static_cast<double>(halfHeight) * axisY)};
                        const std::int64_t axisOffsetZ{std::llround(static_cast<double>(halfHeight) * axisZ)};
                        const HostGeometry::KernelRaw3 from{
                            command.From.X + offset.X, command.From.Y + offset.Y, command.From.Z + offset.Z};
                        const HostGeometry::KernelRaw3 to{
                            command.To.X + offset.X, command.To.Y + offset.Y, command.To.Z + offset.Z};
                        const HostGeometry::KernelRaw3 center{
                            from.X - axisOffsetX, from.Y - axisOffsetY, from.Z - axisOffsetZ};
                        const HostGeometry::KernelRaw3 target{
                            to.X - axisOffsetX, to.Y - axisOffsetY, to.Z - axisOffsetZ};
                        candidate = HostGeometry::SweepSphere(InInput.World, center, target, radius);
                        if (halfHeight > 0)
                        {
                            const HostGeometry::KernelRaw3 secondCenter{
                                from.X + axisOffsetX, from.Y + axisOffsetY, from.Z + axisOffsetZ};
                            const HostGeometry::KernelRaw3 secondTarget{
                                to.X + axisOffsetX, to.Y + axisOffsetY, to.Z + axisOffsetZ};
                            const Contacts::SweepHit second{
                                HostGeometry::SweepSphere(InInput.World, secondCenter, secondTarget, radius)};
                            if ((second.HasHit != 0U) && ((candidate.HasHit == 0U) || (second.Tau < candidate.Tau)))
                            {
                                candidate = second;
                            }
                        }
                    }
                    // 一个子体 = 一次几何扫掠（胶囊内部的球采样不算额外的"子体"）。
                    ++shapeSweeps;
                    // **放过两类"地面"，它们不阻挡水平位移。** 依据：包含层是胶囊，底部球面与坡面 /
                    // 踏步棱接触时，解得沿法线的竖直分量会把身体抬起（坡上 r·(1/cosθ−1) = 5.4 cm），
                    // 水平剩余量又被投影到法线上少 sin²θ；竖直由吸附接管之后，这一层阻挡只剩副作用。
                    //   * 可站立面（`n·up ≥ WalkableCosRaw`）——坡面 / 平地；
                    //   * 能跨过去的低障碍（台阶 / 路缘）——顶面可站立且在台阶窗口内，水平直接过去，
                    //     身体高度等中心越过踏面边缘时由吸附抬起（与动画子集的 @c StickToGround 同口径）。
                    // 墙、高台与陡坡（> 可站立角）仍按真实几何阻挡；抬步的**下扫**阶段（@c StepDescend）
                    // 必须看到真实地面，所以那一相不放行。
                    // 只有**脚底台阶窗口以内**的命中才算"地面放行"。角色在坡体下方（下行
                    // 落地、从侧沿掉下）时，包含球会从下面顶到坡的顶面：法线朝上、可站立，
                    // 旧实现把它当"地面"整块放过，角色于是钻进坡体，之后卡在实体里持续
                    // 滑步 / 穿模。命中点高于脚底 + 台阶高 ⇒ 这是墙/坡的顶面，照常阻挡。
                    const bool hitWithinStep{(candidate.HasHit != 0U) &&
                                             (candidate.HitPoint.Z <=
                                              (ground.FootBottomZRaw + follow.ProbeUpRaw + DefaultGroundStepAheadRaw))};
                    const bool groundLike{
                        passWalkable && hitWithinStep && (command.Phase != descendPhase) &&
                        (IsWalkableGroundNormal(candidate, follow.WalkableCosRaw) ||
                         IsSteppableLowObstacle(InInput.World, candidate, follow, ground.FootBottomZRaw))};
                    if (groundLike)
                    {
                        ++ground.WalkableHits;
                        continue;
                    }
                    if ((candidate.HasHit != 0U) && ((hit.HasHit == 0U) || (candidate.Tau < hit.Tau)))
                    {
                        hit = candidate;
                    }
                }
                slideResult = Contacts::ContinueSlide(slideState, hit);
                if (slideResult.Done != 0U)
                {
                    break;
                }
            }
        }
        result.SweepCount = slideResult.SweepCount;
        result.ShapeSweepCount = shapeSweeps;
        result.SlideFlags = slideResult.Flags;

        // ===== 坡体内部的兜底：水平位移后，从脚底上方 2 m 向下探一次 =====
        // 坡面是**可站立**的斜面；角色从下方/侧面挤进坡体后，包含扫掠可能因为"可站立面
        // 放行"而把人留在楔形实体里。这里用一次向下的顶面探针判断"脚下其实在实体内部"：
        // 命中面是斜面（n·up < 0.99）且比脚底高出一级台阶以上 ⇒ 这一步的水平位移不
        // 接受，退回步首 X/Y。它不负责把已经陷进去的身体挖出来（那需要闭合实体/脱困），
        // 但能挡住"从坡侧钻进去"这一帧，避免随后 800 tick 的实体内部滑步。
        if (follow.Enabled)
        {
            const HostGeometry::KernelRaw3 candidatePosition{
                slideResult.Position.X, slideResult.Position.Y, slideResult.Position.Z};
            const GroundSample overhead{ProbeGroundSurface(InInput.World,
                                                           candidatePosition.X,
                                                           candidatePosition.Y,
                                                           startFootBottom + HostGeometry::RawLength(20, 10),
                                                           HostGeometry::RawLength(25, 10),
                                                           follow.ProbeRadiusRaw)};
            const bool insideInclinedSolid{
                (overhead.HasHit != 0U) && (overhead.NormalZ < static_cast<std::int16_t>(0.99 * 32768.0)) &&
                (overhead.SurfaceZRaw > (startFootBottom + follow.ProbeUpRaw + DefaultGroundStepAheadRaw))};
            if (insideInclinedSolid)
            {
                slideResult.Position.X = start.X;
                slideResult.Position.Y = start.Y;
                // 位置退回步首、水平速度清掉：否则下一步仍以原速度撞同一面，表现为原地抖动。
                const Physics::VelocityVector currentVelocity{Physics::GetVelocity(InOutCharacter.State)};
                InOutCharacter.State =
                    Physics::SetVelocity(InOutCharacter.State, Physics::VelocityVector{0.0, 0.0, currentVelocity.Z});
                InOutCharacter.Working.VelocityResidualX = 0.0;
                InOutCharacter.Working.VelocityResidualY = 0.0;
            }
        }

        // ===== 地面跟随（Rapier `snap_to_ground` / Jolt `StickToFloor` / UE `AdjustFloorHeight`）=====
        // 身体竖向 = **实测支撑面**，逐 tick 精确落位，不低通、不限速：
        //   * 坡面：单 tick 坡升 = |v_h|·dt·tanθ（45°、5.5 m/s 时 9.2 cm），远在台阶窗口内；
        //   * 踏面：一级 0.18–0.30 m，也同帧落位；
        //   * 落差超出 ±@c ProbeUpRaw ⇒ **离地**：竖直速度保留，交给重力（走出台沿、跳下）。
        // 身体的竖向因此是地形的一个精确**分段函数**：坡面连续、踏面离散。离散的那一段由显示层
        // （`Animation::UpdateGrounding` 的显示根重基）摊成连续曲线，脚由逐脚 IK 各自落位——
        // 这就是"先埋后抬"里身体与姿态的分工：**身体贴地，姿态连续**。
        // 反向做法（给身体加低通）在上坡等于让胶囊沉进坡面：包含层的可站立面判据与探针法线同时
        // 失效，抬步判据又把下一个踢面量成墙（实测 5.5 m/s 上 32° 坡时 0.16 m 的上下抖动）。
        std::int64_t finalZ{slideResult.Position.Z};
        if (follow.Enabled)
        {
            const HostGeometry::KernelRaw3 after{slideResult.Position.X, slideResult.Position.Y, finalZ};
            // 抬步的 @c StepDescend 已经改过 Z ⇒ 用扫掠后的位置重新取一次下包络。
            const std::int64_t footBottom{ContainmentBottomRaw(InConfig, InInput, after)};
            const double fallDistanceMeters{(velocity.Z < 0.0) ? (-velocity.Z * deltaSeconds) : 0.0};
            const std::int64_t fallStampRaw{static_cast<std::int64_t>(
                std::llround(fallDistanceMeters * static_cast<double>(HostGeometry::RawMeters(1))))};
            // 探针窗口：
            //   * 接地：脚底上方一个台阶高（抬步）到底下 `ProbeDown`（判出"台阶以外");
            //   * 离地：向上要覆盖**一 tick 的下落量**——穿过的面在步末位于包络**上方**，窗口
            //     收不进去就永远落不了地（自由落体直接穿地）；向下只留落地容差，不做提前落地，
            //     否则"落地那一帧"会把本 tick 的下落量与提前对齐量叠成两倍。
            const std::int64_t upWindow{groundedBefore ? follow.ProbeUpRaw : (fallStampRaw + follow.LandToleranceRaw)};
            const std::int64_t downWindow{groundedBefore ? follow.ProbeDownRaw : follow.LandToleranceRaw};
            const GroundSample sample{ProbeGroundSurface(
                InInput.World, after.X, after.Y, footBottom + upWindow, upWindow + downWindow, follow.ProbeRadiusRaw)};
            ground.FootBottomZRaw = footBottom;
            ground.HasProbe = sample.HasHit;
            ground.NormalX = sample.NormalX;
            ground.NormalY = sample.NormalY;
            ground.NormalZ = sample.NormalZ;
            ground.SurfaceZRaw = sample.SurfaceZRaw;
            const bool walkable{(sample.HasHit != 0U) && (sample.NormalZ >= follow.WalkableCosRaw)};
            ground.Walkable = walkable ? 1U : 0U;
            ground.Steep = ((sample.HasHit != 0U) && !walkable) ? 1U : 0U;
            if (walkable)
            {
                const std::int64_t delta{sample.SurfaceZRaw - footBottom};
                ground.SnapDeltaRaw = delta;
                // 接地后上抬窗口由 @c ProbeUpRaw 封顶（探针窗口本身 = 台阶高），下落的窗口
                // 同理：一级台阶以内算"跟着台阶走"，再深的落差是**台沿**，必须真的落下去。
                const bool inReach{(delta <= follow.ProbeUpRaw) && (delta >= -follow.ProbeUpRaw)};
                if (groundedBefore)
                {
                    if (inReach)
                    {
                        finalZ += delta;
                        ground.AppliedDeltaRaw = delta;
                        ground.Grounded = 1U;
                        ground.FollowZRaw = footBottom + delta;
                        if (delta > 0)
                        {
                            ground.SupportLiftWorkJoules += static_cast<float>(
                                InConfig.MassKilograms * InConfig.Gravity * Contacts::DequantizeContactPosition(delta));
                        }
                    }
                    // 落差超出一级台阶：保持接地标记会让身体悬在半空/埋在台沿里，下一 tick 再
                    // 由重力落下去；这里直接放行，竖直速度保持（吸附分支会在零化速度时跳过）。
                }
                else if (((velocity.Z <= 0.0) || (delta >= 0)) && ((delta >= 0) || (-delta <= follow.LandToleranceRaw)))
                {
                    // 空中转落地：本 tick 落到（或已经穿过）支撑面 ⇒ 同帧对齐并清竖直速度。
                    // "穿过"（delta ≥ 0）必须按**一 tick 的下落量**认出来：6 m/s 下落时单 tick 就是
                    // 0.10 m，固定 3 cm 容差会让角色穿地一帧再被推上来。
                    finalZ += delta;
                    ground.AppliedDeltaRaw = delta;
                    ground.Grounded = 1U;
                    ground.FollowZRaw = footBottom + delta;
                    if (delta > 0)
                    {
                        ground.SupportLiftWorkJoules += static_cast<float>(InConfig.MassKilograms * InConfig.Gravity *
                                                                           Contacts::DequantizeContactPosition(delta));
                    }
                }
            }
            else if (groundedBefore && (sample.HasHit != 0U))
            {
                // 探到了面、但法线不可站立（**棱**：踏面棱、坡沿、陡坡接缝）。那不是"离地"：
                // 判成空中会让下一帧走"空中转落地"分支，把一整级踏面在单帧里吸上去。这里保持
                // 接地、高度不动，下一帧探针越过棱之后由正常吸附接管。
                // 注意与"**什么都没探到**"的区别：后者是走出台沿 / 跳下，必须真的开始下落。
                ground.Grounded = 1U;
            }
        }
        result.SweepCount = slideResult.SweepCount;
        result.ShapeSweepCount = shapeSweeps;

        if ((slideResult.SweepCount > 0U) || (finalZ != baseZ))
        {
            InOutCharacter.State.PositionX = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(
                Contacts::ScaleRawNearest(slideResult.Position.X, 1, PositionToContactScale));
            InOutCharacter.State.PositionY = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(
                Contacts::ScaleRawNearest(slideResult.Position.Y, 1, PositionToContactScale));
            InOutCharacter.State.PositionZ = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(
                Contacts::ScaleRawNearest(finalZ, 1, PositionToContactScale));
        }

        // 吸附成立 ⇒ 支撑面法向的速度响应（规范 §9.4 的 @c J_n = m·max(0, −v_n)）。
        //
        // 旧口径清零的是**竖直**分量：斜面上下坡时它把切向动量一起削掉（`v` 沿坡向，清掉 `v_z`
        // 之后 `v·n ≠ 0`，下一 tick 又被约束吃掉一截），落地入射动量也被静默删除、账本上没有记录。
        // 现在沿**支撑面法线**吸收压向地面的那一部分：
        //
        //     v ← v − min(0, v·n)·n
        //
        // 这是一次**法向约束冲量**：法向速度一次到位，切向速度**原样保留**。上坡与下坡同一条
        // 规则——上坡时 `v` 沿坡向，`v·n = 0`，没有可吸收的分量；平地则退化为原来的消 v_z。
        // **不做 maintain-speed 归一化**：把切向速度重新缩放到入射速率等于凭空注入切向动能，
        // 支撑面只做法向约束、不做切向功。平坡入射时损失的那一点速率是法向投影的物理结果
        // （非弹性落面），由驱动在后续 tick 补回。
        //
        // 冲量记在 @ref DemoGroundState::SupportImpulseNewtonSeconds 里（回放与探针可读）；
        // 地面跟随把身体抬上坡 / 台阶的势能功记在 @ref DemoGroundState::SupportLiftWorkJoules。
        //
        // 陡棱帧（探到了面但不可站立）仍按旧口径清 `v_z`：那里的"法线"是棱的，不是支撑面。
        // 工作位层的竖直速度残差一并清掉，否则下一步会把它偷偷加回来。
        if (follow.Enabled && (ground.Grounded != 0U))
        {
            const Physics::VelocityVector current{Physics::GetVelocity(InOutCharacter.State)};
            bool handled{false};
            if ((ground.Walkable != 0U) && InConfig.Ground.ProjectSupportNormal)
            {
                // 法线以 Q0.15 存；归一再投影，避免量化误差让投影后的速度带上毫米级切向抖动。
                const double rawX{static_cast<double>(ground.NormalX) / 32768.0};
                const double rawY{static_cast<double>(ground.NormalY) / 32768.0};
                const double rawZ{static_cast<double>(ground.NormalZ) / 32768.0};
                const double length{std::sqrt((rawX * rawX) + (rawY * rawY) + (rawZ * rawZ))};
                if (length > 1.0e-6)
                {
                    const double nx{rawX / length};
                    const double ny{rawY / length};
                    const double nz{rawZ / length};
                    const double normalSpeed{(current.X * nx) + (current.Y * ny) + (current.Z * nz)};
                    const double absorbed{(normalSpeed < 0.0) ? -normalSpeed : 0.0};
                    if (absorbed > 0.0)
                    {
                        InOutCharacter.State = Physics::SetVelocity(
                            InOutCharacter.State,
                            Physics::VelocityVector{
                                current.X + (absorbed * nx), current.Y + (absorbed * ny), current.Z + (absorbed * nz)});
                    }
                    ground.SupportImpulseNewtonSeconds = static_cast<float>(InConfig.MassKilograms * absorbed);
                    ground.AbsorbedNormalMps = static_cast<float>(absorbed);
                    ground.SupportNormalX = static_cast<float>(nx);
                    ground.SupportNormalY = static_cast<float>(ny);
                    ground.SupportNormalZ = static_cast<float>(nz);
                    handled = true;
                }
            }
            if (!handled && InConfig.Ground.ZeroVerticalSpeed && (current.Z != 0.0))
            {
                InOutCharacter.State =
                    Physics::SetVelocity(InOutCharacter.State, Physics::VelocityVector{current.X, current.Y, 0.0});
                handled = true;
            }
            if (handled)
            {
                InOutCharacter.Working.VelocityResidualZ = 0.0;
            }
        }

        result.Ground = ground;
        result.SlideFlags = static_cast<std::uint32_t>(slideResult.Flags);
        InOutCharacter.Ground = ground;

        InOutCharacter.PreviousSnapshot = InOutCharacter.Snapshot;
        InOutCharacter.LastContactCount = report.ContactsWritten;
        InOutCharacter.LastSweepCount = slideResult.SweepCount;
        InOutCharacter.LastShapeSweepCount = shapeSweeps;
        ++InOutCharacter.StepIndex;

        InOutCharacter.LastResult = stepped;
        InOutCharacter.LastResult.State = InOutCharacter.State;

        result.State = InOutCharacter.State;
        result.Working = InOutCharacter.Working;
        return result;
    }
}  // namespace Cbl::Host::Backend
