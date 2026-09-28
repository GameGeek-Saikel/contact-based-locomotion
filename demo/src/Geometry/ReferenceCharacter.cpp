// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceCharacter.cpp
 * @brief 参考角色的实现：探针批次装配、快照回填、支撑聚合与 @c StepWithContacts 闭环。
 */

#include <Geometry/ReferenceCharacter.h>

#include <cbl/numeric/Cnl.h>

#include <cstdint>

namespace Cbl::Demo::Geometry
{
    namespace
    {
        /** 规范化位置量子（1/4096 m）与接触量子（1/2^24 m）之间的比例。 */
        constexpr std::int64_t PositionToContactScale{4096};

        /** @return 规范化位置单轴换算到 1/2^24 m 的原始值。 */
        [[nodiscard]] std::int64_t PositionToContactRaw(Numeric::PositionScalar InPosition) noexcept
        {
            return cnl::to_rep<Numeric::PositionScalar>{}(InPosition)*PositionToContactScale;
        }
    }  // namespace

    ReferenceCharacterConfig MakeReferenceCharacterConfig(double InMassKilograms,
                                                          std::int64_t InProbeRadiusRaw) noexcept
    {
        ReferenceCharacterConfig config{};
        config.Support = Contact::MakeDefaultSupportPolicy();
        config.Support.SkinWidth = Contact::MakeSkinWidthForRadius(static_cast<std::int32_t>(InProbeRadiusRaw));
        config.Solve.Budget.Model = Contact::EBudgetModel::LoadShare;
        config.Solve.Budget.MassKilograms = InMassKilograms;
        config.Solve.Budget.Gravity = 9.81;
        config.Solve.DeltaSeconds = 1.0 / 60.0;
        config.Solve.PowerBudgetWatts = 1.0e9;
        config.Solve.DefaultMaxForceNewtons = 0.0;
        config.Delta = Time::TickDelta{1U, 60U, 0U};
        config.ProbeRadius = InProbeRadiusRaw;
        config.ProbeOffset = State::VelocityVector{};
        config.SurfaceFlags = static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable);
        return config;
    }

    Impulse::MediumResponse MakeStandardGravity() noexcept
    {
        Impulse::MediumResponse medium{};
        medium.Gravity = 9.81;
        return medium;
    }

    KernelRaw3 GetCharacterProbeCenter(const ReferenceCharacter& InCharacter,
                                       const ReferenceCharacterConfig& InConfig) noexcept
    {
        const std::int64_t offset_x{Contact::QuantizeContactPosition(InConfig.ProbeOffset.X)};
        const std::int64_t offset_y{Contact::QuantizeContactPosition(InConfig.ProbeOffset.Y)};
        const std::int64_t offset_z{Contact::QuantizeContactPosition(InConfig.ProbeOffset.Z)};
        KernelRaw3 center{};
        center.X = PositionToContactRaw(InCharacter.State.PositionX) + offset_x;
        center.Y = PositionToContactRaw(InCharacter.State.PositionY) + offset_y;
        center.Z = PositionToContactRaw(InCharacter.State.PositionZ) + offset_z;
        return center;
    }

    State::VelocityVector GetCharacterVelocity(const ReferenceCharacter& InCharacter) noexcept
    {
        return State::GetVelocity(InCharacter.State);
    }

    Impulse::StepResult StepReferenceCharacter(ReferenceCharacter& InOutCharacter,
                                               const ReferenceWorld& InWorld,
                                               const ReferenceCharacterConfig& InConfig,
                                               const Impulse::ImpulseVector& InBaseImpulse,
                                               const Impulse::MediumResponse& InMedium,
                                               double InPowerBudgetWatts) noexcept
    {
        const KernelRaw3 center{GetCharacterProbeCenter(InOutCharacter, InConfig)};
        const KernelRaw3 previous_center{center.X, center.Y, center.Z};

        // 查询半径 = 物理半径 + contactOffset（皮肤）：扫掠在「查询球触到表面」处停下，再留出皮肤，
        // 于是物理球恰好停在表面、而查询球在下一帧仍与表面重叠（穿透 ≈ 皮肤），接触求解器因此
        // 每一帧都能看到支撑接触——这就是 §4 「所有位置都应带 contactOffset 对应的皮肤距离」的口径。
        // 接触/查询半径 = 物理半径 + contactOffset：静置时查询球比物理球多探出 @c SkinWidth，
        // 因此扫掠把物理球停在表面后，下一帧探针仍与表面重叠（穿透 ≈ 接触偏移），支撑接触常在。
        const std::int64_t query_radius{InConfig.ProbeRadius + InConfig.Support.SkinWidth};

        // 扫掠半径 = 物理半径 − 皮肤：@c Slide 在首次触达处**再加**一个 @c SkinWidth 的间隙，
        // 两者相抵后物理球恰好停在表面（探针查询在下一帧仍与之重叠，穿透 ≈ 接触偏移）。
        const std::int64_t sweep_radius{
            InConfig.ProbeRadius > InConfig.Support.SkinWidth ? InConfig.ProbeRadius - InConfig.Support.SkinWidth : 1};

        Contact::ProbeRequestBatch batch{};
        batch.Count = 1U;
        batch.ActorId[0] = 0U;
        batch.ProbeIndex[0] = 0U;
        batch.Role[0] = Contact::EProbeRole::ContactProbe;
        batch.ShapeKind[0] = Contact::EShapeKind::Sphere;
        batch.Radius[0] = static_cast<std::int32_t>(query_radius < 2147483647LL ? query_radius : 2147483647LL);
        batch.PositionX[0] = center.X;
        batch.PositionY[0] = center.Y;
        batch.PositionZ[0] = center.Z;
        batch.PreviousPositionX[0] = previous_center.X;
        batch.PreviousPositionY[0] = previous_center.Y;
        batch.PreviousPositionZ[0] = previous_center.Z;
        batch.QueryKind[0] = Contact::EQueryKind::Overlap;

        (void)FillSnapshotFromProbeBatch(InWorld, batch, InOutCharacter.Snapshot);

        const State::VelocityVector velocity{State::GetVelocity(InOutCharacter.State)};
        const Contact::SupportContext context{MakeSupportContext(InWorld, velocity, true)};
        Contact::SupportFrame frame{};
        const bool grounded{Contact::AggregateSupport(Contact::GetActorContacts(InOutCharacter.Snapshot, 0U),
                                                      Contact::GetActorContacts(InOutCharacter.PreviousSnapshot, 0U),
                                                      InConfig.Support,
                                                      frame,
                                                      context)};
        frame.Grounded = grounded ? 1U : 0U;
        InOutCharacter.Frame = frame;

        Contact::ContactSolveInput solve{};
        solve.Snapshot = &InOutCharacter.Snapshot;
        solve.PreviousSnapshot = &InOutCharacter.PreviousSnapshot;
        solve.ActorIndex = 0U;
        solve.PreviousActorIndex = 0U;
        solve.Frame = frame;
        solve.Support = InConfig.Support;
        solve.Context = context;
        solve.Velocity = velocity;
        solve.BaseImpulse = InBaseImpulse;
        solve.Grants = InConfig.Grants;
        solve.GrantCount = InConfig.GrantCount;
        solve.Config = InConfig.Solve;

        Impulse::StepInput step{};
        step.State = InOutCharacter.State;
        step.Working = InOutCharacter.Working;
        step.Delta = InConfig.Delta;
        step.Impulse = InBaseImpulse;
        step.Medium = InMedium;
        step.PowerBudgetWatts = InPowerBudgetWatts;
        step.StepIndex = InOutCharacter.StepIndex;

        const Impulse::StepResult result{Contact::StepWithContacts(step, solve)};
        InOutCharacter.State = result.State;
        InOutCharacter.Working = result.Working;

        // §4 步骤 5.7：位置推进走 collide-and-slide（内核 @c Slide 状态机 + 宿主扫掠）。
        // **这一步是无穿透的真正来源**：被动支撑冲量 N_k·dt 是「力预算」，它只按每步 m·g·dt
        // 抵消重力的动量，不会按当前法向速度自适应，因此单靠 B5 无法把下落中的角色拉回地面；
        // 位移层的去穿透（每 tick ≤ MaxRecoverySpeed·dt）才是位置层面的非穿透保证。
        const KernelRaw3 end_center{GetCharacterProbeCenter(InOutCharacter, InConfig)};
        const Contact::SlideConfig slide_config{Contact::MakeSlideConfigFromSupportPolicy(InConfig.Support)};
        const KernelRaw3 displacement{end_center.X - center.X, end_center.Y - center.Y, end_center.Z - center.Z};
        Contact::SlideState slide_state{Contact::MakeSlideState(slide_config, center, displacement)};
        Contact::SlideResult slide_result{};
        if (Contact::IsSlideDone(slide_state))
        {
            slide_result.Position = slide_state.Position;
            slide_result.Displacement = displacement;
            slide_result.SweepCount = slide_state.SweepCount;
            slide_result.Flags = slide_state.Flags;
            slide_result.Done = 1U;
        }
        else
        {
            for (;;)
            {
                const Contact::SlideCommand command{Contact::GetNextSlideCommand(slide_state)};
                const Contact::SweepHit hit{SweepSphere(InWorld, command.From, command.To, sweep_radius)};
                slide_result = Contact::ContinueSlide(slide_state, hit);
                if (slide_result.Done != 0U)
                {
                    break;
                }
            }
        }

        if (slide_result.SweepCount > 0U)
        {
            const std::int64_t offset_x{Contact::QuantizeContactPosition(InConfig.ProbeOffset.X)};
            const std::int64_t offset_y{Contact::QuantizeContactPosition(InConfig.ProbeOffset.Y)};
            const std::int64_t offset_z{Contact::QuantizeContactPosition(InConfig.ProbeOffset.Z)};
            InOutCharacter.State.PositionX = cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(
                Contact::ScaleRawNearest(slide_result.Position.X - offset_x, 1, PositionToContactScale));
            InOutCharacter.State.PositionY = cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(
                Contact::ScaleRawNearest(slide_result.Position.Y - offset_y, 1, PositionToContactScale));
            InOutCharacter.State.PositionZ = cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(
                Contact::ScaleRawNearest(slide_result.Position.Z - offset_z, 1, PositionToContactScale));
        }

        InOutCharacter.PreviousSnapshot = InOutCharacter.Snapshot;
        ++InOutCharacter.StepIndex;
        Impulse::StepResult final_result{result};
        final_result.State = InOutCharacter.State;
        return final_result;
    }
}  // namespace Cbl::Demo::Geometry
