// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoHostCharacter.cpp
 * @brief Demo 无引擎宿主后端的实现：世界装配、多探针快照、接触闭环与容纳扫掠。
 */

#include <Host/Backend/DemoHostCharacter.h>

#include <Cbl/Math/Scalars.h>

#include <cstddef>
#include <cstdint>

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
    }  // namespace

    HostGeometry::ReferenceWorld BuildDemoHostWorld(const DemoGroundRegion* InGrounds,
                                                    std::size_t InGroundCount,
                                                    std::uint32_t* OutDropped) noexcept
    {
        HostGeometry::ReferenceWorld world{};
        std::uint32_t dropped{0U};

        if (InGrounds == nullptr)
        {
            if (OutDropped != nullptr)
            {
                *OutDropped = 0U;
            }
            return world;
        }

        for (std::size_t index = 0U; index < InGroundCount; ++index)
        {
            const DemoGroundRegion& region{InGrounds[index]};
            const HostGeometry::KernelRaw3 min{region.MinX, region.MinY, region.Height - GroundThicknessRaw};
            const HostGeometry::KernelRaw3 max{region.MaxX, region.MaxY, region.Height};
            if (!HostGeometry::AddBox(
                    world, min, max, static_cast<std::uint32_t>(index) + 1U, region.Material, region.Flags))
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

        config.SprintProfile.Id = 2U;
        config.SprintProfile.FMaxNewtons = 8.0 * config.MassKilograms;
        config.SprintProfile.TMaxSeconds = 0.5;
        config.SprintProfile.VTargetMps = 6.0;
        config.SprintProfile.Hold = Locomotion::HoldMode::Ramp;
        config.SprintProfile.Budget = Locomotion::BudgetKind::Own;

        config.JumpProfile.Id = 3U;
        config.JumpProfile.FMaxNewtons = 6.0 * config.MassKilograms;
        config.JumpProfile.TMaxSeconds = 0.0;
        config.JumpProfile.VTargetMps = 4.429;
        config.JumpProfile.Hold = Locomotion::HoldMode::Instant;
        config.JumpProfile.Flags = static_cast<std::uint8_t>(Locomotion::ImpulseProfileFlag::InstantCharge);
        config.JumpProfile.Budget = Locomotion::BudgetKind::SharedAir;

        // 默认探针布局：躯干球 + 左右脚趾。调用方按动画姿态覆盖偏移。
        //
        // 注意 @c Role：@c ProbeRole::Containment 只用于把角色包进宿主宽相，**从不写接触**
        // （见 @c FillSnapshotFromProbeBatch），因此躯干球必须是 @c ContactProbe 才会产生支撑。
        config.ProbeCount = 3U;
        config.Probes[0].ProbeIndex = 0U;
        config.Probes[0].Role = Contacts::ProbeRole::ContactProbe;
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

        config.SweepRadiusRaw = HostGeometry::RawLength(3, 10) - config.Support.SkinWidth;
        if (config.SweepRadiusRaw <= 0)
        {
            config.SweepRadiusRaw = HostGeometry::RawLength(1, 1024);
        }
        return config;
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
        for (std::uint32_t index = 0U; index < InConfig.ProbeCount; ++index)
        {
            const DemoContactProbe& probe{InConfig.Probes[index]};
            HostGeometry::KernelRaw3 offset{probe.Offset};

            // 按 @c ProbeIndex 精确匹配宿主给出的偏移：宿主可能因为骨骼缺失而跳过某个探针，
            // 按下标顺序取会整体错位（探针就会挂到别的骨骼上）。
            for (std::uint32_t slot = 0U; slot < InInput.ProbeOffsetCount; ++slot)
            {
                if (InInput.ProbeOffsets[slot].ProbeIndex == probe.ProbeIndex)
                {
                    offset = InInput.ProbeOffsets[slot].Offset;
                    break;
                }
            }

            const std::int64_t queryRadius{probe.RadiusRaw + InConfig.Support.SkinWidth};
            batch.ActorId[requests] = 0U;
            batch.ProbeIndex[requests] = probe.ProbeIndex;
            batch.Role[requests] = probe.Role;
            batch.ShapeKinds[requests] = probe.Shape;
            batch.CapsuleHalfHeight[requests] =
                HostGeometry::SaturateToInt32(probe.CapsuleHalfHeightRaw + InConfig.Support.SkinWidth);
            batch.Radius[requests] = HostGeometry::SaturateToInt32(queryRadius);
            batch.PositionX[requests] = baseX + offset.X;
            batch.PositionY[requests] = baseY + offset.Y;
            batch.PositionZ[requests] = baseZ + offset.Z;
            batch.PreviousPositionX[requests] = batch.PositionX[requests];
            batch.PreviousPositionY[requests] = batch.PositionY[requests];
            batch.PreviousPositionZ[requests] = batch.PositionZ[requests];
            batch.QueryKinds[requests] = Contacts::QueryKind::Overlap;
            ++requests;
        }
        batch.Count = requests;

        if (requests == 0U)
        {
            return result;
        }

        const HostGeometry::ProbeQueryReport report{
            HostGeometry::FillSnapshotFromProbeBatch(InInput.World, batch, InOutCharacter.Snapshot)};
        result.ContactCount = report.ContactsWritten;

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

        // 预算单独构造一次：求解层只消费它，但 HUD/调试层要读牵引数据（可用量、消耗）。
        Contacts::ContactBudgetInput budgetInput{};
        budgetInput.Current = Contacts::GetActorContacts(InOutCharacter.Snapshot, 0U);
        budgetInput.Previous = Contacts::GetActorContacts(InOutCharacter.PreviousSnapshot, 0U);
        budgetInput.Policy = InConfig.Support;
        budgetInput.Context = context;
        budgetInput.Config = InConfig.Solve.Budget;
        (void)Contacts::BuildContactBudget(budgetInput, InOutCharacter.Budget);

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

        // 强制位移通道：与接触账本分开记账，单独加入交给积分器的冲量。
        const Locomotion::ForcedLedger forced{Locomotion::ApplyForcedMomentum(
            InOutCharacter.PendingForced, InOutCharacter.State, InConfig.MassKilograms, deltaSeconds)};
        InOutCharacter.Forced = forced;

        Physics::StepInput step{};
        step.State = InOutCharacter.State;
        step.Working = InOutCharacter.Working;
        step.Delta = InConfig.Delta;
        step.Impulse = Physics::ImpulseVector{InInput.BaseImpulse.X + forced.AppliedImpulse.X,
                                              InInput.BaseImpulse.Y + forced.AppliedImpulse.Y,
                                              InInput.BaseImpulse.Z + forced.AppliedImpulse.Z};
        step.Medium = InConfig.Medium;
        step.PowerBudgetWatts = InInput.PowerBudgetWatts;
        step.StepIndex = InOutCharacter.StepIndex;

        const Contacts::ContactSolveResult solved{Contacts::SolveContacts(solve)};
        InOutCharacter.Ledger = solved.Ledger;
        InOutCharacter.Wrench = solved.Wrench;

        const Physics::StepResult stepped{Contacts::StepWithContacts(step, solve)};
        InOutCharacter.State = stepped.State;
        InOutCharacter.Working = stepped.Working;

        // 位置层：容纳扫掠是位置非穿透的唯一保证。
        const Contacts::SlideConfig slideConfig{Contacts::MakeSlideConfigFromSupportPolicy(InConfig.Support)};
        const HostGeometry::KernelRaw3 start{baseX, baseY, baseZ};
        const std::int64_t endX{PositionToContactRaw(InOutCharacter.State.PositionX)};
        const std::int64_t endY{PositionToContactRaw(InOutCharacter.State.PositionY)};
        const std::int64_t endZ{PositionToContactRaw(InOutCharacter.State.PositionZ)};
        const HostGeometry::KernelRaw3 displacement{endX - start.X, endY - start.Y, endZ - start.Z};

        Contacts::SlideState slideState{Contacts::MakeSlideState(slideConfig, start, displacement)};
        Contacts::SlideResult slideResult{};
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

                // 容体形状：配了胶囊两端就按胶囊扫（贴合躯干），否则退回单球。
                Contacts::SweepHit hit{};
                const bool capsule{(InConfig.SweepCapsuleA.X != 0) || (InConfig.SweepCapsuleA.Y != 0) ||
                                   (InConfig.SweepCapsuleA.Z != 0) || (InConfig.SweepCapsuleB.X != 0) ||
                                   (InConfig.SweepCapsuleB.Y != 0) || (InConfig.SweepCapsuleB.Z != 0)};
                if (capsule)
                {
                    const std::int64_t fromX{command.From.X + InConfig.SweepCapsuleA.X};
                    const std::int64_t fromY{command.From.Y + InConfig.SweepCapsuleA.Y};
                    const std::int64_t fromZ{command.From.Z + InConfig.SweepCapsuleA.Z};
                    const std::int64_t toX{command.To.X + InConfig.SweepCapsuleA.X};
                    const std::int64_t toY{command.To.Y + InConfig.SweepCapsuleA.Y};
                    const std::int64_t toZ{command.To.Z + InConfig.SweepCapsuleA.Z};
                    const std::int64_t secondFromX{command.From.X + InConfig.SweepCapsuleB.X};
                    const std::int64_t secondFromY{command.From.Y + InConfig.SweepCapsuleB.Y};
                    const std::int64_t secondFromZ{command.From.Z + InConfig.SweepCapsuleB.Z};
                    const std::int64_t secondToX{command.To.X + InConfig.SweepCapsuleB.X};
                    const std::int64_t secondToY{command.To.Y + InConfig.SweepCapsuleB.Y};
                    const std::int64_t secondToZ{command.To.Z + InConfig.SweepCapsuleB.Z};

                    // 用两端点各自的扫掠结果取更早的命中：胶囊 = 两球的并集，保守且确定性。
                    const Contacts::SweepHit first{
                        HostGeometry::SweepSphere(InInput.World,
                                                  HostGeometry::KernelRaw3{fromX, fromY, fromZ},
                                                  HostGeometry::KernelRaw3{toX, toY, toZ},
                                                  InConfig.SweepRadiusRaw)};
                    const Contacts::SweepHit second{
                        HostGeometry::SweepSphere(InInput.World,
                                                  HostGeometry::KernelRaw3{secondFromX, secondFromY, secondFromZ},
                                                  HostGeometry::KernelRaw3{secondToX, secondToY, secondToZ},
                                                  InConfig.SweepRadiusRaw)};
                    hit = first;
                    if (second.HasHit != 0U)
                    {
                        if ((hit.HasHit == 0U) || (second.Tau < hit.Tau))
                        {
                            hit = second;
                        }
                    }
                }
                else
                {
                    hit = HostGeometry::SweepSphere(InInput.World, command.From, command.To, InConfig.SweepRadiusRaw);
                }
                slideResult = Contacts::ContinueSlide(slideState, hit);
                if (slideResult.Done != 0U)
                {
                    break;
                }
            }
        }
        result.SweepCount = slideResult.SweepCount;

        if (slideResult.SweepCount > 0U)
        {
            InOutCharacter.State.PositionX = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(
                Contacts::ScaleRawNearest(slideResult.Position.X, 1, PositionToContactScale));
            InOutCharacter.State.PositionY = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(
                Contacts::ScaleRawNearest(slideResult.Position.Y, 1, PositionToContactScale));
            InOutCharacter.State.PositionZ = cnl::from_rep<Math::PositionScalar, std::int64_t>{}(
                Contacts::ScaleRawNearest(slideResult.Position.Z, 1, PositionToContactScale));
        }

        InOutCharacter.PreviousSnapshot = InOutCharacter.Snapshot;
        InOutCharacter.LastContactCount = report.ContactsWritten;
        InOutCharacter.LastSweepCount = slideResult.SweepCount;
        ++InOutCharacter.StepIndex;

        InOutCharacter.LastResult = stepped;
        InOutCharacter.LastResult.State = InOutCharacter.State;

        result.State = InOutCharacter.State;
        result.Working = InOutCharacter.Working;
        return result;
    }
}  // namespace Cbl::Host::Backend
