// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostHarness.h
 * @brief 宿主一致性套件（test/host）的公共装配：场景构造、角色步进与扫掠驱动。
 *
 * 只服务测试：把参考几何适配器（demo/src/Geometry）与内核拼成可断言的闭环。所有场景都用
 * 1/2^24 m 定标整数构造，坐标取 1/4 m 的整数倍——这样 Unreal 的 1 uu = 1/100 m 尺度
 * （25 uu = 0.25 m）可以逐位往返，见 @ref ConventionConsistencyTest。
 */

#pragma once

#include <Geometry/ReferenceCharacter.h>
#include <Geometry/ReferenceGeometry.h>

#include <cbl/contact/Slide.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/MediumResponse.h>
#include <cbl/state/StateOps.h>

#include <support/ContactSolveSupport.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace Cbl::Kernel::Tests
{
    /** 参考几何适配器的短别名。 */
    namespace HostGeometry = Cbl::Demo::Geometry;

    /** @ref Contact::ESurfaceFlag::SupportCapable 的位掩码。 */
    inline constexpr std::uint16_t SupportCapableBit{static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable)};

    /** @ref Contact::ESurfaceFlag::Dynamic 的位掩码。 */
    inline constexpr std::uint16_t DynamicBit{static_cast<std::uint16_t>(Contact::ESurfaceFlag::Dynamic)};

    /** 参考角色的名义探针半径 0.3 m，1/2^24 m。 */
    inline constexpr std::int64_t DefaultProbeRadiusRaw{HostGeometry::RawLength(3, 10)};

    /** @return 内核系三分量。 */
    [[nodiscard]] inline HostGeometry::KernelRaw3 Raw3(std::int64_t InX, std::int64_t InY, std::int64_t InZ) noexcept
    {
        return HostGeometry::KernelRaw3{InX, InY, InZ};
    }

    /** @return 整米的 1/2^24 m 定标值。 */
    [[nodiscard]] inline std::int64_t RawMeters(std::int64_t InMeters) noexcept
    {
        return HostGeometry::RawMeters(InMeters);
    }

    /** @return 四分之一米的 1/2^24 m 定标值。 */
    [[nodiscard]] inline std::int64_t RawQuarter(std::int64_t InQuarters) noexcept
    {
        return HostGeometry::RawLength(InQuarters, 4);
    }

    /** @return 「分子 / 分母米」的 1/2^24 m 定标值（分母须整除 2^24）。 */
    [[nodiscard]] inline std::int64_t RawFraction(std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        return HostGeometry::RawLength(InNumerator, InDenominator);
    }

    /** @return 一块水平地面：顶面 z = 0，覆盖 [-half, half]^2，可支撑。 */
    [[nodiscard]] inline HostGeometry::ReferenceWorld MakeFlatGround(std::int64_t InHalfMeters,
                                                                     std::uint32_t InPrimitiveId = 1U) noexcept
    {
        HostGeometry::ReferenceWorld world{};
        (void)HostGeometry::AddBox(world,
                                   Raw3(-RawMeters(InHalfMeters), -RawMeters(InHalfMeters), -RawMeters(1)),
                                   Raw3(RawMeters(InHalfMeters), RawMeters(InHalfMeters), 0),
                                   InPrimitiveId,
                                   0U,
                                   SupportCapableBit);
        return world;
    }

    /**
     * @brief 加一座从 @p InX0Meters 起、@p InRunMeters 水平 / @p InRiseMeters 竖直的斜坡。
     *
     * 平面 z = z0 + (rise/run)·(x − x0)，覆盖 x ∈ [x0, x0+run]、y ∈ [0, span]；
     * 法线 ∝ (−rise, 0, run)，即坡度角 θ 满足 tanθ = rise/run。run = rise ⇒ 恰好 45°。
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

    /** @return 一个从 @p InX 起的水平台阶：顶面高度 @p InTopRaw，竖直立面在 @p InX。 */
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
                                    SupportCapableBit);
    }

    /** 一次角色运行的可观测汇总。 */
    struct CharacterRunReport
    {
        /** 结束速度，单位 m/s。 */
        State::VelocityVector FinalVelocity{};

        /** 运行期间最低的探针中心高度 / 状态高度，单位 m。 */
        double MinPositionZ{0.0};

        /** 运行期间水平速率峰值，单位 m/s。 */
        double MaxHorizontalSpeed{0.0};

        /** 运行期间着地帧数。 */
        std::uint32_t GroundedFrames{0U};

        /** 运行期间的物理步数。 */
        std::uint32_t Steps{0U};
    };

    /**
     * @brief 用参考世界推进一个角色若干物理步。
     *
     * @param InOutCharacter 角色。
     * @param InWorld 世界。
     * @param InConfig 配置。
     * @param InSteps 步数。
     * @param InBaseImpulse 每步的主动冲量（默认零：只留被动支撑）。
     * @param InMedium 介质。
     * @param InPowerBudgetWatts 功率预算。
     * @return 可观测汇总。
     */
    [[nodiscard]] inline CharacterRunReport RunCharacter(
        HostGeometry::ReferenceCharacter& InOutCharacter,
        const HostGeometry::ReferenceWorld& InWorld,
        const HostGeometry::ReferenceCharacterConfig& InConfig,
        std::uint32_t InSteps,
        const Impulse::ImpulseVector& InBaseImpulse = Impulse::ImpulseVector{},
        const Impulse::MediumResponse& InMedium = HostGeometry::MakeStandardGravity(),
        double InPowerBudgetWatts = 1.0e9) noexcept
    {
        CharacterRunReport report{};
        report.Steps = InSteps;
        report.MinPositionZ = std::numeric_limits<double>::max();
        for (std::uint32_t step = 0U; step < InSteps; ++step)
        {
            (void)HostGeometry::StepReferenceCharacter(
                InOutCharacter, InWorld, InConfig, InBaseImpulse, InMedium, InPowerBudgetWatts);
            const State::VelocityVector velocity{State::GetVelocity(InOutCharacter.State)};
            const double horizontal{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
            if (horizontal > report.MaxHorizontalSpeed)
            {
                report.MaxHorizontalSpeed = horizontal;
            }
            const double z{Fixed::DequantizePosition(InOutCharacter.State.PositionZ)};
            if (z < report.MinPositionZ)
            {
                report.MinPositionZ = z;
            }
            if (InOutCharacter.Frame.Grounded != 0U)
            {
                ++report.GroundedFrames;
            }
        }
        report.FinalVelocity = State::GetVelocity(InOutCharacter.State);
        return report;
    }

    /** @return 一个初速度为零、给定位置与质量的参考角色。 */
    [[nodiscard]] inline HostGeometry::ReferenceCharacter MakeCharacterAt(double InX,
                                                                          double InY,
                                                                          double InZ,
                                                                          double InMassKilograms = 80.0) noexcept
    {
        HostGeometry::ReferenceCharacter character{};
        State::CanonicalStateSpec spec{};
        spec.PositionX = InX;
        spec.PositionY = InY;
        spec.PositionZ = InZ;
        spec.MassKilograms = InMassKilograms;
        character.State = State::MakeCanonicalState(spec);
        return character;
    }

    /**
     * @brief 用适配器的解析扫掠驱动内核 collide-and-slide 状态机。
     *
     * @param InWorld 世界。
     * @param InConfig 滑动配置。
     * @param InStart 起点，1/2^24 m。
     * @param InDisplacement 期望位移，1/2^24 m。
     * @param InRadiusRaw 探针半径，1/2^24 m。
     * @return 滑动结果。
     */
    [[nodiscard]] inline Contact::SlideResult RunSlide(const HostGeometry::ReferenceWorld& InWorld,
                                                       const Contact::SlideConfig& InConfig,
                                                       const HostGeometry::KernelRaw3& InStart,
                                                       const HostGeometry::KernelRaw3& InDisplacement,
                                                       std::int64_t InRadiusRaw) noexcept
    {
        Contact::SlideState state{Contact::MakeSlideState(InConfig, InStart, InDisplacement)};
        Contact::SlideResult result{};
        for (;;)
        {
            if (Contact::IsSlideDone(state))
            {
                result.Position = state.Position;
                result.Displacement.X = state.Position.X - InStart.X;
                result.Displacement.Y = state.Position.Y - InStart.Y;
                result.Displacement.Z = state.Position.Z - InStart.Z;
                result.SweepCount = state.SweepCount;
                result.Flags = state.Flags;
                result.Done = 1U;
                return result;
            }
            const Contact::SlideCommand command{Contact::GetNextSlideCommand(state)};
            const Contact::SweepHit hit{HostGeometry::SweepSphere(InWorld, command.From, command.To, InRadiusRaw)};
            result = Contact::ContinueSlide(state, hit);
            if (result.Done != 0U)
            {
                return result;
            }
        }
    }

    /**
     * @brief 从**已有快照**推进一个物理步：支撑聚合 → @c SolveContacts → @c StepAuthorized。
     *
     * 这是 @ref HostGeometry::StepReferenceCharacter 的「快照由调用方给出」版本，供接触日志回放
     * （N10）与恶意几何场景（生成器只产接触、不产几何）使用。
     */
    [[nodiscard]] inline Impulse::StepResult StepFromSnapshot(const Contact::CollisionSnapshot& InCurrent,
                                                              const Contact::CollisionSnapshot& InPrevious,
                                                              const State::CanonicalState& InState,
                                                              const Numeric::WorkingState& InWorking,
                                                              const Contact::SupportPolicy& InPolicy,
                                                              const Contact::SupportContext& InContext,
                                                              const Impulse::ImpulseVector& InImpulse,
                                                              const Impulse::MediumResponse& InMedium,
                                                              double InPowerBudgetWatts,
                                                              std::uint64_t InStepIndex,
                                                              const Authority::AuthorityGrant* InGrants = nullptr,
                                                              std::uint32_t InGrantCount = 0U,
                                                              Contact::SupportFrame* OutFrame = nullptr) noexcept
    {
        Contact::SupportFrame frame{};
        const Contact::ActorContacts current{Contact::GetActorContacts(InCurrent, 0U)};
        const Contact::ActorContacts previous{Contact::GetActorContacts(InPrevious, 0U)};
        const bool grounded{Contact::AggregateSupport(current, previous, InPolicy, frame, InContext)};
        frame.Grounded = grounded ? 1U : 0U;
        if (OutFrame != nullptr)
        {
            *OutFrame = frame;
        }

        Contact::ContactSolveInput solve{};
        solve.Snapshot = &InCurrent;
        solve.PreviousSnapshot = &InPrevious;
        solve.ActorIndex = 0U;
        solve.PreviousActorIndex = 0U;
        solve.Frame = frame;
        solve.Support = InPolicy;
        solve.Context = InContext;
        solve.Velocity = State::GetVelocity(InState);
        solve.BaseImpulse = InImpulse;
        solve.Grants = InGrants;
        solve.GrantCount = InGrantCount;
        solve.Config.Budget.Model = Contact::EBudgetModel::LoadShare;
        solve.Config.Budget.MassKilograms = Fixed::DequantizeMass(InState.MassGram);
        solve.Config.Budget.Gravity = InMedium.Gravity;
        solve.Config.DeltaSeconds = 1.0 / 60.0;
        solve.Config.PowerBudgetWatts = InPowerBudgetWatts;

        Impulse::StepInput step{};
        step.State = InState;
        step.Working = InWorking;
        step.Delta = Time::TickDelta{1U, 60U, 0U};
        step.Impulse = InImpulse;
        step.Medium = InMedium;
        step.PowerBudgetWatts = InPowerBudgetWatts;
        step.StepIndex = InStepIndex;
        return Contact::StepWithContacts(step, solve);
    }

    /** 把适配器产出的一条接触按内核契约写进快照（供支撑帧断言）。 */
    [[nodiscard]] inline Contact::EContactPushResult PushRefContact(Contact::CollisionSnapshot& InOutSnapshot,
                                                                    std::uint32_t InActor,
                                                                    const HostGeometry::RefContact& InContact,
                                                                    std::uint32_t InProbeIndex) noexcept
    {
        Contact::ContactHot hot{};
        hot.Key.ProbeIndex = InProbeIndex;
        hot.Key.PrimitiveId = InContact.PrimitiveId;
        hot.NormalX = InContact.NormalX;
        hot.NormalY = InContact.NormalY;
        hot.NormalZ = InContact.NormalZ;
        const std::int64_t penetration{InContact.Penetration};
        hot.Penetration = static_cast<std::int32_t>(
            penetration > 2147483647LL ? 2147483647LL : (penetration < -2147483648LL ? -2147483648LL : penetration));
        hot.Tau = 1U << Contact::TauFractionBits;
        Contact::ContactCold cold{};
        cold.PointX = InContact.Point.X;
        cold.PointY = InContact.Point.Y;
        cold.PointZ = InContact.Point.Z;
        cold.SurfaceVelocityX = InContact.SurfaceVelocityX;
        cold.SurfaceVelocityY = InContact.SurfaceVelocityY;
        cold.SurfaceVelocityZ = InContact.SurfaceVelocityZ;
        cold.Material = InContact.Material;
        cold.Flags = InContact.Flags;
        return Contact::PushActorContact(InOutSnapshot, InActor, hot, cold);
    }

    /** @return 单次扫掠的 τ 反量化值。 */
    [[nodiscard]] inline double TauOf(const Contact::SweepHit& InHit) noexcept
    {
        return Contact::DequantizeTau(InHit.Tau);
    }

    /** @return 单次扫掠的法线（反量化）。 */
    [[nodiscard]] inline std::array<double, 3U> NormalOf(const Contact::SweepHit& InHit) noexcept
    {
        return {Contact::DequantizeNormalAxis(InHit.NormalX),
                Contact::DequantizeNormalAxis(InHit.NormalY),
                Contact::DequantizeNormalAxis(InHit.NormalZ)};
    }
}  // namespace Cbl::Kernel::Tests
