// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostHarness.h
 * @brief 宿主一致性套件的场景构造：参考世界、角色步进与扫掠驱动。
 *
 * 场景坐标用 1/2^24 m 定标整数构造，且取 1/4 m 的整数倍——这样 Unreal 的 1 uu = 1/100 m
 * 尺度（25 uu = 0.25 m）可以逐位往返。
 */

#pragma once

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/RawQuantities.h>
#include <Cbl/Tests/SlideSupport.h>

#include <Demo/Reference/Host/Geometry/ReferenceCharacter.h>
#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <Cbl/Core/Contacts/Slide.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/StateOps.h>

#include <array>
#include <cmath>
#include <cstdint>

namespace Cbl::Tests
{
    /**
     * @return 一块水平地面：顶面 z = 0，覆盖 [-half, half]^2。
     *
     * @p InHalfMeters 取整米；底面固定在 z = −1 m，角色无法从下方绕进地面。
     */
    [[nodiscard]] inline HostGeometry::ReferenceWorld MakeFlatGround(std::int64_t InHalfMeters,
                                                                     std::uint32_t InPrimitiveId = 1U) noexcept
    {
        HostGeometry::ReferenceWorld world{};
        (void)HostGeometry::AddBox(world,
                                   Raw3(-RawMeters(InHalfMeters), -RawMeters(InHalfMeters), -RawMeters(1)),
                                   Raw3(RawMeters(InHalfMeters), RawMeters(InHalfMeters), 0),
                                   InPrimitiveId,
                                   0U,
                                   FlagSupportCapable);
        return world;
    }

    /**
     * @brief 加一座从 @p InX0Meters 起、水平 @p InRunMeters / 竖直 @p InRiseMeters 的斜坡。
     *
     * 平面 z = z0 + (rise/run)·(x − x0)，其中起点高度 z0 取 @p InX0Meters 米（不是 0）；
     * 法线 ∝ (−rise, 0, run)。run = rise ⇒ 恰好 45°。
     */
    [[nodiscard]] inline bool AddRamp(HostGeometry::ReferenceWorld& InOutWorld,
                                      std::int64_t InX0Meters,
                                      std::int64_t InRunMeters,
                                      std::int64_t InRiseMeters,
                                      std::int64_t InSpanMeters,
                                      std::uint32_t InPrimitiveId,
                                      std::uint16_t InFlags) noexcept
    {
        const std::uint32_t mesh{HostGeometry::AddMesh(InOutWorld, InPrimitiveId, 0U, InFlags)};
        if (mesh >= HostGeometry::MaxGeometryMeshes)
        {
            return false;
        }
        const std::int64_t x0{RawMeters(InX0Meters)};
        const std::int64_t x1{RawMeters(InX0Meters + InRunMeters)};
        const std::int64_t y0{0};
        const std::int64_t y1{RawMeters(InSpanMeters)};
        const std::int64_t z0{RawMeters(InX0Meters)};
        const std::int64_t z1{RawMeters(InX0Meters + InRiseMeters)};
        // 顶点序让法线指向 +z 一侧：法线 ∝ (-rise, 0, run)。
        const bool first{
            HostGeometry::AddMeshTriangle(InOutWorld, mesh, Raw3(x0, y0, z0), Raw3(x1, y0, z1), Raw3(x1, y1, z1))};
        const bool second{
            HostGeometry::AddMeshTriangle(InOutWorld, mesh, Raw3(x0, y0, z0), Raw3(x1, y1, z1), Raw3(x0, y1, z0))};
        return first && second;
    }

    /** @return 一个从 @p InX 米起的水平台阶：顶面高度 @p InTopRaw，单位 1/2^24 m。 */
    [[nodiscard]] inline bool AddStep(HostGeometry::ReferenceWorld& InOutWorld,
                                      std::int64_t InX,
                                      std::int64_t InTopRaw,
                                      std::uint32_t InPrimitiveId) noexcept
    {
        return HostGeometry::AddBox(InOutWorld,
                                    Raw3(RawMeters(InX), -RawMeters(10), -RawMeters(1)),
                                    Raw3(RawMeters(InX + 10), RawMeters(10), InTopRaw),
                                    InPrimitiveId,
                                    0U,
                                    FlagSupportCapable);
    }

    /** 一次角色运行的可观测汇总。 */
    struct CharacterRunReport
    {
        /** 结束速度，单位 m/s。 */
        Physics::VelocityVector FinalVelocity{};

        /**
         * 最低的状态高度，单位 m（探针中心 = 状态高度 + @c ProbeOffset）。
         *
         * 口径：@c min(入口状态高度, 每一步的状态高度)——零步运行时因此等于入口高度。
         */
        double MinPositionZ{0.0};

        /** 运行期间水平速率峰值，单位 m/s。 */
        double MaxHorizontalSpeed{0.0};

        std::uint32_t GroundedFrames{0U};

        std::uint32_t Steps{0U};
    };

    /**
     * @brief 用参考世界推进一个角色若干物理步。
     *
     * 前置条件：@p InConfig 的探针半径必须与传入场景一致（统一取 @ref ProbeRadiusRaw），
     * 否则「世界里的探针」与查询用的探针几何不同，结果无法解释。@p InSteps 为 0 时只汇总入口状态。
     */
    [[nodiscard]] inline CharacterRunReport RunCharacter(
        HostGeometry::ReferenceCharacter& InOutCharacter,
        const HostGeometry::ReferenceWorld& InWorld,
        const HostGeometry::ReferenceCharacterConfig& InConfig,
        std::uint32_t InSteps,
        const Physics::ImpulseVector& InBaseImpulse = Physics::ImpulseVector{},
        const Physics::MediumResponse& InMedium = HostGeometry::MakeStandardGravity(),
        double InPowerBudgetWatts = 1.0e9) noexcept
    {
        CharacterRunReport report{};
        report.Steps = InSteps;
        // 入口样本计入最低高度：否则零步运行会留下「未观测」的哨兵值，调用方的比较恒真。
        double MinPositionZ{Math::DequantizePosition(InOutCharacter.State.PositionZ)};
        for (std::uint32_t step = 0U; step < InSteps; ++step)
        {
            (void)HostGeometry::StepReferenceCharacter(
                InOutCharacter, InWorld, InConfig, InBaseImpulse, InMedium, InPowerBudgetWatts);
            const Physics::VelocityVector velocity{Physics::GetVelocity(InOutCharacter.State)};
            const double horizontal{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
            if (horizontal > report.MaxHorizontalSpeed)
            {
                report.MaxHorizontalSpeed = horizontal;
            }
            const double z{Math::DequantizePosition(InOutCharacter.State.PositionZ)};
            if (z < MinPositionZ)
            {
                MinPositionZ = z;
            }
            if (InOutCharacter.Frame.Grounded != 0U)
            {
                ++report.GroundedFrames;
            }
        }
        report.MinPositionZ = MinPositionZ;
        report.FinalVelocity = Physics::GetVelocity(InOutCharacter.State);
        return report;
    }

    [[nodiscard]] inline HostGeometry::ReferenceCharacter MakeCharacterAt(double InX,
                                                                          double InY,
                                                                          double InZ,
                                                                          double InMassKilograms = 80.0) noexcept
    {
        HostGeometry::ReferenceCharacter character{};
        Physics::CanonicalStateSpec spec{};
        spec.PositionX = InX;
        spec.PositionY = InY;
        spec.PositionZ = InZ;
        spec.MassKilograms = InMassKilograms;
        character.State = Physics::MakeCanonicalState(spec);
        return character;
    }

    /**
     * @brief 用适配器的解析扫掠驱动内核 collide-and-slide 状态机。
     *
     * @p InStart 与 @p InDisplacement 单位 1/2^24 m；@p InRadiusRaw 必须取 @ref ProbeRadiusRaw
     * （向零截断值 5033164，重新推导 0.3 m 会得到别的数）。
     */
    [[nodiscard]] inline Contacts::SlideResult RunSlide(const HostGeometry::ReferenceWorld& InWorld,
                                                        const Contacts::SlideConfig& InConfig,
                                                        const HostGeometry::KernelRaw3& InStart,
                                                        const HostGeometry::KernelRaw3& InDisplacement,
                                                        std::int64_t InRadiusRaw) noexcept
    {
        const TSlideRun run{RunSlideStateMachine(
            InConfig,
            InStart,
            InDisplacement,
            [&InWorld, InRadiusRaw](const Contacts::SlideCommand& InCommand)
            { return HostGeometry::SweepSphere(InWorld, InCommand.From, InCommand.To, InRadiusRaw); })};
        return run.Result;
    }

    /** 把适配器产出的一条接触按内核契约写进快照（供支撑帧断言）。 */
    [[nodiscard]] inline Contacts::ContactPushResult PushRefContact(Contacts::CollisionSnapshot& InOutSnapshot,
                                                                    std::uint32_t InActor,
                                                                    const HostGeometry::RefContact& InContact,
                                                                    std::uint32_t InProbeIndex) noexcept
    {
        Contacts::ContactHot hot{};
        hot.Key.ProbeIndex = InProbeIndex;
        hot.Key.PrimitiveId = InContact.PrimitiveId;
        hot.NormalX = InContact.NormalX;
        hot.NormalY = InContact.NormalY;
        hot.NormalZ = InContact.NormalZ;
        // 与适配器共用同一个饱和收窄：截断会把大穿透读成负值（求解器误判为「已分离」）。
        hot.Penetration = HostGeometry::SaturateToInt32(InContact.Penetration);
        hot.Tau = 1U << Contacts::TauFractionBits;
        Contacts::ContactCold cold{};
        cold.PointX = InContact.Point.X;
        cold.PointY = InContact.Point.Y;
        cold.PointZ = InContact.Point.Z;
        cold.SurfaceVelocityX = InContact.SurfaceVelocityX;
        cold.SurfaceVelocityY = InContact.SurfaceVelocityY;
        cold.SurfaceVelocityZ = InContact.SurfaceVelocityZ;
        cold.Material = InContact.Material;
        cold.Flags = InContact.Flags;
        return Contacts::PushActorContact(InOutSnapshot, InActor, hot, cold);
    }

    /**
     * @brief 用单探针请求填充探测批（球 / 胶囊），其余分量清零。
     *
     * 前置条件：半径与胶囊半高按 1/2^24 m 给出且落在 @c int32 量程内——超出量程时
     * @ref HostGeometry::SaturateToInt32 饱和而不是回绕（回绕会把大半径读成负值）。
     * @p InFrom 与 @p InTo 分别写入 @c PreviousPosition 与 @c Position。
     */
    inline void FillSingleProbeRequest(HostGeometry::Contacts::ProbeRequestBatch& OutBatch,
                                       HostGeometry::Contacts::ShapeKind InShape,
                                       const HostGeometry::KernelRaw3& InFrom,
                                       const HostGeometry::KernelRaw3& InTo,
                                       std::int64_t InRadiusRaw,
                                       std::int64_t InCapsuleHalfHeightRaw,
                                       HostGeometry::Contacts::QueryKind InQueryKind,
                                       std::uint32_t InProbeIndex = 0U) noexcept
    {
        OutBatch = HostGeometry::Contacts::ProbeRequestBatch{};
        OutBatch.Count = 1U;
        OutBatch.ActorId[0] = 0U;
        OutBatch.ProbeIndex[0] = InProbeIndex;
        OutBatch.Role[0] = HostGeometry::Contacts::ProbeRole::ContactProbe;
        OutBatch.ShapeKinds[0] = InShape;
        OutBatch.Radius[0] = HostGeometry::SaturateToInt32(InRadiusRaw);
        OutBatch.CapsuleHalfHeight[0] = HostGeometry::SaturateToInt32(InCapsuleHalfHeightRaw);
        OutBatch.PositionX[0] = InTo.X;
        OutBatch.PositionY[0] = InTo.Y;
        OutBatch.PositionZ[0] = InTo.Z;
        OutBatch.PreviousPositionX[0] = InFrom.X;
        OutBatch.PreviousPositionY[0] = InFrom.Y;
        OutBatch.PreviousPositionZ[0] = InFrom.Z;
        OutBatch.QueryKinds[0] = InQueryKind;
    }

    /** @return actor 0 段内第一条指定基本操作的热区接触；没有时返回 nullptr。 */
    [[nodiscard]] inline const Contacts::ContactHot* FindActorContactHotByPrimitive(
        const Contacts::CollisionSnapshot& InSnapshot, std::uint32_t InPrimitiveId) noexcept
    {
        const Contacts::ActorContacts contacts{Contacts::GetActorContacts(InSnapshot, 0U)};
        for (std::uint32_t index = 0U; index < contacts.Count; ++index)
        {
            if (contacts.Hot[index].Key.PrimitiveId == InPrimitiveId)
            {
                return &contacts.Hot[index];
            }
        }
        return nullptr;
    }

    /** @return actor 0 段内第一条指定基本操作的冷区接触；没有时返回 nullptr。 */
    [[nodiscard]] inline const Contacts::ContactCold* FindActorContactColdByPrimitive(
        const Contacts::CollisionSnapshot& InSnapshot, std::uint32_t InPrimitiveId) noexcept
    {
        const Contacts::ActorContacts contacts{Contacts::GetActorContacts(InSnapshot, 0U)};
        for (std::uint32_t index = 0U; index < contacts.Count; ++index)
        {
            if (contacts.Hot[index].Key.PrimitiveId == InPrimitiveId)
            {
                return &contacts.Cold[index];
            }
        }
        return nullptr;
    }

    /** @return 单次扫掠的 τ 反量化值。 */
    [[nodiscard]] inline double TauOf(const Contacts::SweepHit& InHit) noexcept
    {
        return Contacts::DequantizeTau(InHit.Tau);
    }

    /** @return 单次扫掠的法线（反量化）。 */
    [[nodiscard]] inline std::array<double, 3U> NormalOf(const Contacts::SweepHit& InHit) noexcept
    {
        return {Contacts::DequantizeNormalAxis(InHit.NormalX),
                Contacts::DequantizeNormalAxis(InHit.NormalY),
                Contacts::DequantizeNormalAxis(InHit.NormalZ)};
    }
}  // namespace Cbl::Tests
