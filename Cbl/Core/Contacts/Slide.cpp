// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Slide.cpp
 * @brief collide-and-slide 状态机与 TeleportEvent 的实现（纯整数、无分配、无异常）。
 */

#include <Cbl/Core/Contacts/Slide.h>

#include <cstdint>
#include <limits>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>

namespace
{
    using Cbl::Kernel::Contacts::DisplacementLedger;
    using Cbl::Kernel::Contacts::FullTauRaw;
    using Cbl::Kernel::Contacts::MaxSlideIterations;
    using Cbl::Kernel::Contacts::RawVector3;
    using Cbl::Kernel::Contacts::ResolveTeleport;
    using Cbl::Kernel::Contacts::SlideCommand;
    using Cbl::Kernel::Contacts::SlideConfig;
    using Cbl::Kernel::Contacts::SlideFlag;
    using Cbl::Kernel::Contacts::SlideLedgerCapacity;
    using Cbl::Kernel::Contacts::SlideLedgerEntry;
    using Cbl::Kernel::Contacts::SlidePhase;
    using Cbl::Kernel::Contacts::SlideResult;
    using Cbl::Kernel::Contacts::SlideState;
    using Cbl::Kernel::Contacts::SweepHit;
    using Cbl::Kernel::Contacts::TeleportEndpoint;
    using Cbl::Kernel::Contacts::TeleportEvent;
    using Cbl::Kernel::Contacts::TeleportFlag;
    using Cbl::Kernel::Contacts::TeleportResult;
    using Cbl::Kernel::Contacts::TeleportSpeedPolicy;
    using Cbl::Kernel::Contacts::Detail::NormalizeUnitQ15;
    using Cbl::Kernel::Math::DirectionUnitRaw;
    using Cbl::Kernel::Math::IntegerSqrt;
    using Cbl::Kernel::Math::MulDivRound;
    using Cbl::Kernel::Math::ShiftRightRound;

    constexpr std::int64_t Int64Max{std::numeric_limits<std::int64_t>::max()};
    constexpr std::int64_t Int64Min{std::numeric_limits<std::int64_t>::lowest()};

    /** 点积前对角色的位移分量做的安全钳制，保证 3×2^40×2^15 不溢出 int64。 */
    constexpr std::int64_t DotComponentLimit{1LL << 40};

    /** 求模长前对分量做的钳制，保证 3×(2^30)² 不溢出 uint64。 */
    constexpr std::int64_t MagnitudeComponentLimit{1LL << 30};

    /** 台阶判定的余弦平方界：|n·u| ≤ |n||u|/√2（等价于坡度 ≤ 45°）。 */
    constexpr std::int64_t StepHorizontalCosLimit{DirectionUnitRaw * DirectionUnitRaw};

    /** @return 饱和加法，避免极端配置下的有符号溢出（UB）。 */
    [[nodiscard]] std::int64_t AddSaturated(std::int64_t InLeft, std::int64_t InRight) noexcept
    {
        if ((InRight > 0) && (InLeft > (Int64Max - InRight)))
        {
            return Int64Max;
        }
        if ((InRight < 0) && (InLeft < (Int64Min - InRight)))
        {
            return Int64Min;
        }
        return InLeft + InRight;
    }

    [[nodiscard]] RawVector3 AddVectors(const RawVector3& InLeft, const RawVector3& InRight) noexcept
    {
        return RawVector3{
            AddSaturated(InLeft.X, InRight.X), AddSaturated(InLeft.Y, InRight.Y), AddSaturated(InLeft.Z, InRight.Z)};
    }

    [[nodiscard]] RawVector3 SubtractVectors(const RawVector3& InLeft, const RawVector3& InRight) noexcept
    {
        return RawVector3{
            AddSaturated(InLeft.X, -InRight.X), AddSaturated(InLeft.Y, -InRight.Y), AddSaturated(InLeft.Z, -InRight.Z)};
    }

    /** @return 逐分量按 InNumerator / InDenominator 缩放（舍入到最近，饱和）。 */
    [[nodiscard]] RawVector3 ScaleVector(const RawVector3& InValue,
                                         std::int64_t InNumerator,
                                         std::int64_t InDenominator) noexcept
    {
        return RawVector3{MulDivRound(InValue.X, InNumerator, InDenominator),
                          MulDivRound(InValue.Y, InNumerator, InDenominator),
                          MulDivRound(InValue.Z, InNumerator, InDenominator)};
    }

    /** @return 分量被钳到 ±2^40 后的点积，保证 int64 内闭合。 */
    [[nodiscard]] std::int64_t DotClamped(const RawVector3& InLeft, const RawVector3& InRight) noexcept
    {
        const std::int64_t x{std::clamp(InLeft.X, -DotComponentLimit, DotComponentLimit)};
        const std::int64_t y{std::clamp(InLeft.Y, -DotComponentLimit, DotComponentLimit)};
        const std::int64_t z{std::clamp(InLeft.Z, -DotComponentLimit, DotComponentLimit)};
        return (x * InRight.X) + (y * InRight.Y) + (z * InRight.Z);
    }

    /** @return 向量模长（1/2^24 m）；分量先钳到 ±2^30 以保证平方和不溢出。 */
    [[nodiscard]] std::int64_t VectorMagnitude(const RawVector3& InValue) noexcept
    {
        const std::int64_t x{std::clamp(InValue.X, -MagnitudeComponentLimit, MagnitudeComponentLimit)};
        const std::int64_t y{std::clamp(InValue.Y, -MagnitudeComponentLimit, MagnitudeComponentLimit)};
        const std::int64_t z{std::clamp(InValue.Z, -MagnitudeComponentLimit, MagnitudeComponentLimit)};
        const std::uint64_t squared{static_cast<std::uint64_t>((x * x) + (y * y) + (z * z))};
        return static_cast<std::int64_t>(IntegerSqrt(squared));
    }

    [[nodiscard]] bool IsZeroVector(const RawVector3& InValue) noexcept
    {
        return (InValue.X == 0) && (InValue.Y == 0) && (InValue.Z == 0);
    }

    /** @return 非退化时为 true；退化时 @p OutUnit 不被写入。 */
    [[nodiscard]] bool NormalizeQ15(const RawVector3& InValue, RawVector3& OutUnit) noexcept
    {
        return NormalizeUnitQ15(InValue.X, InValue.Y, InValue.Z, OutUnit.X, OutUnit.Y, OutUnit.Z);
    }

    /** @return 解析 up 轴：Q0.15 单位向量；全零或退化时回退到内核约定的 +Z。 */
    [[nodiscard]] RawVector3 ResolveUp(const SlideConfig& InConfig) noexcept
    {
        const RawVector3 configured{InConfig.UpX, InConfig.UpY, InConfig.UpZ};
        if (IsZeroVector(configured))
        {
            return RawVector3{0, 0, DirectionUnitRaw};
        }
        RawVector3 unit{};
        if (!NormalizeQ15(configured, unit))
        {
            return RawVector3{0, 0, DirectionUnitRaw};
        }
        return unit;
    }

    /** @return 钳到 [0, 1] 的 τ 原始值（1/2^20）。 */
    [[nodiscard]] std::uint32_t ClampTau(std::uint32_t InTau) noexcept
    {
        return InTau > FullTauRaw ? FullTauRaw : InTau;
    }

    /** @return 生效的扫掠次数上限（钳到本层容量）。 */
    [[nodiscard]] std::uint32_t ResolveMaxSlides(const SlideConfig& InConfig) noexcept
    {
        return InConfig.MaxSlides < MaxSlideIterations ? InConfig.MaxSlides : MaxSlideIterations;
    }

    /** @return 本 tick 的去穿透位移预算 = MaxRecoverySpeed·dt（1/2^24 m）。 */
    [[nodiscard]] std::int64_t ResolveRecoveryBudget(const SlideConfig& InConfig) noexcept
    {
        if ((InConfig.MaxRecoverySpeed <= 0) || (InConfig.Delta.Numerator == 0U) || (InConfig.Delta.Denominator == 0U))
        {
            return 0;
        }
        return MulDivRound(InConfig.MaxRecoverySpeed,
                           static_cast<std::int64_t>(InConfig.Delta.Numerator),
                           static_cast<std::int64_t>(InConfig.Delta.Denominator));
    }

    /** @return 命中法线的水平分量是否不小于垂直分量（相对 up，等价于表面坡度 ≥ 45°）。 */
    [[nodiscard]] bool IsStepEligibleNormal(const SweepHit& InHit, const RawVector3& InUp) noexcept
    {
        const RawVector3 raw{InHit.NormalX, InHit.NormalY, InHit.NormalZ};
        RawVector3 normal{};
        if (!NormalizeQ15(raw, normal))
        {
            return false;
        }
        const std::int64_t upDot{ShiftRightRound(DotClamped(normal, InUp), 15U)};
        return ((2 * upDot * upDot) <= StepHorizontalCosLimit);
    }

    /** @return 归一化的命中法线；退化时写入 false 且不写输出。 */
    [[nodiscard]] bool ResolveHitNormal(const SweepHit& InHit, RawVector3& OutNormal) noexcept
    {
        const RawVector3 raw{InHit.NormalX, InHit.NormalY, InHit.NormalZ};
        return NormalizeQ15(raw, OutNormal);
    }

    /** 追加一条账本记录；容量满时确定性丢弃（容量 = 扫掠上限 + 1，正常流程不会满）。 */
    void EmitLedgerEntry(SlideState& InOutState, const SlideLedgerEntry& InEntry) noexcept
    {
        if (InOutState.Ledger.EntryCount < SlideLedgerCapacity)
        {
            InOutState.Ledger.Entries[InOutState.Ledger.EntryCount] = InEntry;
            ++InOutState.Ledger.EntryCount;
        }
    }

    void FinishSlide(SlideState& InOutState) noexcept
    {
        InOutState.Ledger.AppliedMagnitude = VectorMagnitude(SubtractVectors(InOutState.Position, InOutState.Start));
        InOutState.Ledger.Flags = InOutState.Flags;
        InOutState.Phase = static_cast<std::uint8_t>(SlidePhase::Done);
        InOutState.RemainingTau = 0U;
        InOutState.Remaining = RawVector3{};
    }

    /** 以「剩余位移被放弃」结束：记入裁剪量并追加一条终止账本记录。 */
    void StopWithUnapplied(SlideState& InOutState, const RawVector3& InUnapplied, SlideFlag InFlag) noexcept
    {
        InOutState.Flags |= static_cast<std::uint32_t>(InFlag);
        if (!IsZeroVector(InUnapplied))
        {
            const std::int64_t magnitude{VectorMagnitude(InUnapplied)};
            InOutState.Ledger.ClippedMagnitude += magnitude;
            InOutState.Flags |= static_cast<std::uint32_t>(SlideFlag::Clipped);
            SlideLedgerEntry entry{};
            entry.Requested = InUnapplied;
            entry.Tau = 0U;
            entry.Flags = static_cast<std::uint32_t>(InFlag) | static_cast<std::uint32_t>(SlideFlag::Clipped);
            entry.Clipped = magnitude;
            EmitLedgerEntry(InOutState, entry);
        }
        FinishSlide(InOutState);
    }

    /** @param InDone 1 表示本 tick 已结束；0 表示还要执行 @c Next。 */
    [[nodiscard]] SlideResult MakeResult(const SlideState& InState,
                                         std::uint8_t InDone,
                                         const RawVector3& InUnapplied = RawVector3{}) noexcept
    {
        SlideResult result{};
        result.Position = InState.Position;
        result.Displacement = SubtractVectors(InState.Position, InState.Start);
        result.Unapplied = InUnapplied;
        result.SweepCount = InState.SweepCount;
        result.Flags = InState.Flags;
        result.Done = InDone;
        if (InDone == 0U)
        {
            result.Next = Cbl::Kernel::Contacts::GetNextSlideCommand(InState);
        }
        return result;
    }

    /**
     * @brief 按命中做一次滑动（消耗 τ、留皮肤、投影剩余），随后结束或给出下一条命令。
     *
     * @param InEmitEntry 是否追加账本记录（台阶重试失败复用原命中时不追加）。
     * @param InRecovered 本次命中已施加的去穿透量（记账用）。
     */
    [[nodiscard]] bool AdvanceAgainstHit(SlideState& InOutState,
                                         const SweepHit& InHit,
                                         std::uint32_t InTau,
                                         bool InEmitEntry,
                                         std::int64_t InRecovered,
                                         SlideResult& OutResult) noexcept
    {
        SlideLedgerEntry entry{};
        entry.Requested = InOutState.Remaining;
        entry.Tau = InTau;
        entry.NormalX = InHit.NormalX;
        entry.NormalY = InHit.NormalY;
        entry.NormalZ = InHit.NormalZ;
        entry.Recovered = InRecovered;
        entry.Flags = static_cast<std::uint32_t>(SlideFlag::Hit);

        RawVector3 normal{};
        if (!ResolveHitNormal(InHit, normal))
        {
            InOutState.Flags |=
                static_cast<std::uint32_t>(SlideFlag::Hit) | static_cast<std::uint32_t>(SlideFlag::DegenerateNormal);
            if (InEmitEntry)
            {
                entry.Flags |= static_cast<std::uint32_t>(SlideFlag::DegenerateNormal);
                EmitLedgerEntry(InOutState, entry);
            }
            const RawVector3 unapplied{InOutState.Remaining};
            StopWithUnapplied(InOutState, unapplied, SlideFlag::DegenerateNormal);
            OutResult = MakeResult(InOutState, 1U, unapplied);
            return true;
        }

        const RawVector3 before{InOutState.Remaining};
        const RawVector3 consumed{
            ScaleVector(before, static_cast<std::int64_t>(InTau), static_cast<std::int64_t>(FullTauRaw))};
        InOutState.Position = AddVectors(InOutState.Position, consumed);
        // 剩余量由 consumed 反算，而不是独立再舍入一次：两条路径各自舍入会让
        // consumed + remaining 偏离 before 最多 1 个位置量子，破坏账本的精确闭合。
        InOutState.Remaining = SubtractVectors(before, consumed);
        InOutState.RemainingTau =
            static_cast<std::uint32_t>(MulDivRound(static_cast<std::int64_t>(InOutState.RemainingTau),
                                                   static_cast<std::int64_t>(FullTauRaw - InTau),
                                                   static_cast<std::int64_t>(FullTauRaw)));
        entry.Applied = consumed;

        // 皮肤厚度：沿法线留在自由侧，避免贴面抖动。
        const std::int64_t skin{InOutState.Config.SkinWidth > 0 ? InOutState.Config.SkinWidth : 0};
        if (skin > 0)
        {
            InOutState.Position = AddVectors(InOutState.Position, ScaleVector(normal, skin, DirectionUnitRaw));
        }

        // 剩余位移投影到接触平面：扣掉法线分量（即滑走损失）。
        const std::int64_t normalComponent{ShiftRightRound(DotClamped(InOutState.Remaining, normal), 15U)};
        const RawVector3 tangential{
            SubtractVectors(InOutState.Remaining, ScaleVector(normal, normalComponent, DirectionUnitRaw))};
        const std::int64_t clipped{normalComponent < 0 ? -normalComponent : normalComponent};
        InOutState.Remaining = tangential;
        entry.Clipped = clipped;
        if (clipped > 0)
        {
            InOutState.Ledger.ClippedMagnitude += clipped;
            InOutState.Flags |= static_cast<std::uint32_t>(SlideFlag::Clipped);
        }
        InOutState.Flags |= static_cast<std::uint32_t>(SlideFlag::Hit);
        if (InEmitEntry)
        {
            EmitLedgerEntry(InOutState, entry);
        }

        const std::uint32_t maxSlides{ResolveMaxSlides(InOutState.Config)};
        if (IsZeroVector(InOutState.Remaining) || (InOutState.RemainingTau == 0U))
        {
            FinishSlide(InOutState);
            OutResult = MakeResult(InOutState, 1U);
            return true;
        }
        if (InOutState.SweepCount >= maxSlides)
        {
            const RawVector3 unapplied{InOutState.Remaining};
            StopWithUnapplied(InOutState, unapplied, SlideFlag::SlideLimitReached);
            OutResult = MakeResult(InOutState, 1U, unapplied);
            return true;
        }

        OutResult = MakeResult(InOutState, 0U);
        return false;
    }
}  // namespace

namespace Cbl::Kernel::Contacts
{
    SlideConfig MakeSlideConfigFromSupportPolicy(const SupportPolicy& InPolicy, const Time::TickDelta& InDelta) noexcept
    {
        SlideConfig config{};
        config.SkinWidth = InPolicy.SkinWidth;
        config.MaxSlides = DefaultMaxSlides;
        config.MaxStepHeight = InPolicy.MaxStepHeight;
        config.MaxRecoverySpeed = InPolicy.MaxRecoverySpeed;
        config.Delta = InDelta;
        config.UpX = 0;
        config.UpY = 0;
        config.UpZ = 0;
        return config;
    }

    SlideState MakeSlideState(const SlideConfig& InConfig,
                              const RawVector3& InStartPosition,
                              const RawVector3& InDesiredDisplacement) noexcept
    {
        SlideState state{};
        state.Config = InConfig;
        state.Up = ResolveUp(InConfig);
        state.Start = InStartPosition;
        state.Position = InStartPosition;
        state.Remaining = InDesiredDisplacement;
        state.RemainingTau = FullTauRaw;
        state.RecoveryBudget = ResolveRecoveryBudget(InConfig);
        state.SweepCount = 0U;
        state.Phase = static_cast<std::uint8_t>(SlidePhase::Move);
        state.StepAttempted = 0U;
        state.Flags = 0U;
        state.Ledger = DisplacementLedger{};
        state.Ledger.RequestedMagnitude = VectorMagnitude(InDesiredDisplacement);

        if (InConfig.MaxSlides > MaxSlideIterations)
        {
            state.Flags |= static_cast<std::uint32_t>(SlideFlag::MaxSlidesClamped);
        }

        if (IsZeroVector(InDesiredDisplacement))
        {
            state.Flags |= static_cast<std::uint32_t>(SlideFlag::ZeroDisplacement);
            FinishSlide(state);
            return state;
        }
        if (ResolveMaxSlides(InConfig) == 0U)
        {
            StopWithUnapplied(state, InDesiredDisplacement, SlideFlag::SlideLimitReached);
            return state;
        }
        return state;
    }

    SlideCommand GetNextSlideCommand(const SlideState& InState) noexcept
    {
        SlideCommand command{};
        command.From = InState.Position;
        command.SweepIndex = InState.SweepCount;
        command.Phase = InState.Phase;
        if (InState.Phase == static_cast<std::uint8_t>(SlidePhase::Done))
        {
            command.To = InState.Position;
            command.RemainingTau = 0U;
            return command;
        }
        command.To = AddVectors(InState.Position, InState.Remaining);
        command.RemainingTau = InState.RemainingTau;
        return command;
    }

    SlideCommand BeginSlide(const SlideConfig& InConfig,
                            const RawVector3& InStartPosition,
                            const RawVector3& InDesiredDisplacement) noexcept
    {
        const SlideState state{MakeSlideState(InConfig, InStartPosition, InDesiredDisplacement)};
        return GetNextSlideCommand(state);
    }

    bool IsSlideDone(const SlideState& InState) noexcept
    {
        return InState.Phase == static_cast<std::uint8_t>(SlidePhase::Done);
    }

    SlideResult ContinueSlide(SlideState& InOutState, const SweepHit& InHit) noexcept
    {
        SlideResult result{};
        if (InOutState.Phase == static_cast<std::uint8_t>(SlidePhase::Done))
        {
            result = MakeResult(InOutState, 1U);
            return result;
        }

        const std::uint32_t maxSlides{ResolveMaxSlides(InOutState.Config)};

        // 台阶**下扫**：抬升 + 前扫成功后向下扫到接触。命中 ⇒ 停在实测顶面；全程无命中 ⇒ 无支撑。
        if (InOutState.Phase == static_cast<std::uint8_t>(SlidePhase::StepDescend))
        {
            ++InOutState.SweepCount;
            ++InOutState.Ledger.SweepCount;
            SlideLedgerEntry descend{};
            descend.Requested = InOutState.Remaining;
            if (InHit.HasHit == 0U)
            {
                descend.Tau = FullTauRaw;
                descend.Applied = InOutState.Remaining;
                InOutState.Position = AddVectors(InOutState.Position, InOutState.Remaining);
            }
            else
            {
                const std::uint32_t landTau{ClampTau(InHit.Tau)};
                descend.Tau = landTau;
                descend.Applied = ScaleVector(InOutState.Remaining, static_cast<std::int64_t>(landTau), FullTauRaw);
                InOutState.Position = AddVectors(InOutState.Position, descend.Applied);
            }
            InOutState.Remaining = RawVector3{};
            EmitLedgerEntry(InOutState, descend);
            FinishSlide(InOutState);
            result = MakeResult(InOutState, 1U);
            return result;
        }

        // 台阶重试：消费本次扫掠，成功则接受抬升，失败则回退并按原命中滑走。
        if (InOutState.Phase == static_cast<std::uint8_t>(SlidePhase::StepRetry))
        {
            ++InOutState.SweepCount;
            ++InOutState.Ledger.SweepCount;

            SlideLedgerEntry retry{};
            retry.Requested = InOutState.Remaining;
            retry.Tau = ClampTau(InHit.Tau);

            if (InHit.HasHit == 0U)
            {
                retry.Applied = InOutState.Remaining;
                retry.Flags = static_cast<std::uint32_t>(SlideFlag::StepUp);
                InOutState.Position = AddVectors(InOutState.Position, InOutState.Remaining);
                InOutState.Remaining = RawVector3{};
                InOutState.Flags |= static_cast<std::uint32_t>(SlideFlag::StepUp);
                EmitLedgerEntry(InOutState, retry);
                // 规范 §9.7:895 第三段：抬升 + 前扫成功后**下扫到接触**。下扫量 = 门槛值，实际消耗由
                // 命中 τ 决定 ⇒ 落在障碍的**实测顶面**上；旧实现停在这里（门槛高度）再靠重力落回，
                // 单帧 dZ = +0.182 的过冲与 m·g·Δh ≈ 141 J 的无功耗势能注入都来自这里。
                InOutState.Remaining = ScaleVector(
                    InOutState.Up, -static_cast<std::int64_t>(InOutState.Config.MaxStepHeight), DirectionUnitRaw);
                InOutState.Phase = static_cast<std::uint8_t>(SlidePhase::StepDescend);
                result = MakeResult(InOutState, 0U);
                result.Next = GetNextSlideCommand(InOutState);
                return result;
            }

            retry.Flags = static_cast<std::uint32_t>(SlideFlag::StepRejected);
            EmitLedgerEntry(InOutState, retry);
            InOutState.Position = InOutState.PreStepPosition;
            InOutState.Flags |= static_cast<std::uint32_t>(SlideFlag::StepRejected);
            InOutState.Phase = static_cast<std::uint8_t>(SlidePhase::Move);
            const SweepHit pending{InOutState.PendingHit};
            (void)AdvanceAgainstHit(InOutState, pending, ClampTau(pending.Tau), false, 0, result);
            return result;
        }

        ++InOutState.SweepCount;
        ++InOutState.Ledger.SweepCount;
        const std::uint32_t tau{ClampTau(InHit.Tau)};

        if (InHit.HasHit == 0U)
        {
            SlideLedgerEntry entry{};
            entry.Requested = InOutState.Remaining;
            entry.Applied = InOutState.Remaining;
            entry.Tau = FullTauRaw;
            InOutState.Position = AddVectors(InOutState.Position, InOutState.Remaining);
            InOutState.Remaining = RawVector3{};
            EmitLedgerEntry(InOutState, entry);
            FinishSlide(InOutState);
            result = MakeResult(InOutState, 1U);
            return result;
        }

        // 有界去穿透：沿命中法线推出 min(Penetration, MaxRecoverySpeed·dt)。
        std::int64_t recovered{0};
        if ((InHit.Penetration > 0) && (InOutState.RecoveryBudget > 0))
        {
            const std::int64_t available{static_cast<std::int64_t>(InHit.Penetration)};
            recovered = available < InOutState.RecoveryBudget ? available : InOutState.RecoveryBudget;
            RawVector3 normal{};
            if (ResolveHitNormal(InHit, normal))
            {
                InOutState.Position = AddVectors(InOutState.Position, ScaleVector(normal, recovered, DirectionUnitRaw));
            }
            InOutState.Ledger.RecoveredMagnitude += recovered;
            // 预算是**每 tick** 的额度（Slide.h：MaxRecoverySpeed·Delta），不是每次命中的额度。
            // 不扣减的话，同一步连续撞上两个带穿透的面就各自恢复满额，总量可达 MaxSlides 倍。
            InOutState.RecoveryBudget -= recovered;
            InOutState.Flags |= static_cast<std::uint32_t>(SlideFlag::PenetrationRecovered);
        }

        const bool StepEligible{(InOutState.Config.MaxStepHeight > 0U) && (InOutState.StepAttempted == 0U) &&
                                (InOutState.SweepCount < maxSlides) && IsStepEligibleNormal(InHit, InOutState.Up)};
        if (StepEligible)
        {
            // 记录抬升尝试：Applied 记抬升量，重试结果由下一条记录给出。
            SlideLedgerEntry entry{};
            entry.Requested = InOutState.Remaining;
            entry.Tau = tau;
            entry.NormalX = InHit.NormalX;
            entry.NormalY = InHit.NormalY;
            entry.NormalZ = InHit.NormalZ;
            entry.Flags = static_cast<std::uint32_t>(SlideFlag::Hit);
            entry.Recovered = recovered;
            entry.Applied = ScaleVector(
                InOutState.Up, static_cast<std::int64_t>(InOutState.Config.MaxStepHeight), DirectionUnitRaw);
            EmitLedgerEntry(InOutState, entry);
            InOutState.Flags |= static_cast<std::uint32_t>(SlideFlag::Hit);
            InOutState.PendingHit = InHit;
            InOutState.PreStepPosition = InOutState.Position;
            InOutState.StepAttempted = 1U;
            InOutState.Phase = static_cast<std::uint8_t>(SlidePhase::StepRetry);
            InOutState.Position = AddVectors(InOutState.Position, entry.Applied);

            result = MakeResult(InOutState, 0U);
            result.Next = GetNextSlideCommand(InOutState);
            return result;
        }

        (void)AdvanceAgainstHit(InOutState, InHit, tau, true, recovered, result);
        return result;
    }

    TeleportResult ResolveTeleport(const Physics::CanonicalState& InState, const TeleportEvent& InEvent) noexcept
    {
        TeleportResult result{};
        result.State = InState;

        const std::int64_t positionX{cnl::to_rep<Math::PositionScalar>{}(InState.PositionX)};
        const std::int64_t positionY{cnl::to_rep<Math::PositionScalar>{}(InState.PositionY)};
        const std::int64_t positionZ{cnl::to_rep<Math::PositionScalar>{}(InState.PositionZ)};
        const std::int64_t rawX{MulDivRound(positionX, ContactToPositionDivisor, 1)};
        const std::int64_t rawY{MulDivRound(positionY, ContactToPositionDivisor, 1)};
        const std::int64_t rawZ{MulDivRound(positionZ, ContactToPositionDivisor, 1)};
        if ((rawX != InEvent.From.X) || (rawY != InEvent.From.Y) || (rawZ != InEvent.From.Z))
        {
            result.Flags |= static_cast<std::uint32_t>(TeleportFlag::FromMismatch);
        }

        // 越界的终点结论按「不可达」处理：不认识的取值既不能当作 Clear（会静默传送），
        // 也不能当作 Clamped（会读到未初始化的 ClampedTo）。拒绝是唯一安全的分支。
        const std::uint8_t endpoint{InEvent.Endpoint};
        const bool UnknownEndpoint{endpoint > static_cast<std::uint8_t>(TeleportEndpoint::Blocked)};
        if (UnknownEndpoint || (endpoint == static_cast<std::uint8_t>(TeleportEndpoint::Blocked)))
        {
            result.Flags |= static_cast<std::uint32_t>(TeleportFlag::Rejected);
            return result;
        }

        const bool Clamped{endpoint == static_cast<std::uint8_t>(TeleportEndpoint::Clamped)};
        const RawVector3 target{Clamped ? InEvent.ClampedTo : InEvent.To};
        result.State.PositionX =
            cnl::from_rep<Math::PositionScalar, std::int64_t>{}(MulDivRound(target.X, 1, ContactToPositionDivisor));
        result.State.PositionY =
            cnl::from_rep<Math::PositionScalar, std::int64_t>{}(MulDivRound(target.Y, 1, ContactToPositionDivisor));
        result.State.PositionZ =
            cnl::from_rep<Math::PositionScalar, std::int64_t>{}(MulDivRound(target.Z, 1, ContactToPositionDivisor));
        result.Flags |= static_cast<std::uint32_t>(TeleportFlag::Applied);
        result.Applied = 1U;
        if (Clamped)
        {
            result.Flags |= static_cast<std::uint32_t>(TeleportFlag::Clamped);
        }

        if (InEvent.SpeedPolicy == static_cast<std::uint32_t>(TeleportSpeedPolicy::Reset))
        {
            result.State.Speed = Math::SpeedScalar{};
            result.State = Physics::NormalizeDirection(result.State);
            result.Flags |= static_cast<std::uint32_t>(TeleportFlag::SpeedReset);
        }
        else
        {
            result.Flags |= static_cast<std::uint32_t>(TeleportFlag::SpeedKept);
        }
        return result;
    }

    Physics::CanonicalState ApplyTeleport(const Physics::CanonicalState& InState, const TeleportEvent& InEvent) noexcept
    {
        return ResolveTeleport(InState, InEvent).State;
    }
}  // namespace Cbl::Kernel::Contacts
