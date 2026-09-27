// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Slide.cpp
 * @brief collide-and-slide 状态机与 TeleportEvent 的实现（纯整数、无分配、无异常）。
 */

#include <cbl/contact/Slide.h>

#include <cbl/fixed/FixedMath.h>
#include <cbl/state/StateOps.h>

#include <cstdint>
#include <limits>

namespace
{
    using Cbl::Kernel::Contact::DirectionUnitQ15;
    using Cbl::Kernel::Contact::DisplacementLedger;
    using Cbl::Kernel::Contact::ESlideFlag;
    using Cbl::Kernel::Contact::ESlidePhase;
    using Cbl::Kernel::Contact::ETeleportEndpoint;
    using Cbl::Kernel::Contact::ETeleportFlag;
    using Cbl::Kernel::Contact::ETeleportSpeedPolicy;
    using Cbl::Kernel::Contact::FullTauRaw;
    using Cbl::Kernel::Contact::MaxSlideIterations;
    using Cbl::Kernel::Contact::RawVector3;
    using Cbl::Kernel::Contact::ResolveTeleport;
    using Cbl::Kernel::Contact::SlideCommand;
    using Cbl::Kernel::Contact::SlideConfig;
    using Cbl::Kernel::Contact::SlideLedgerCapacity;
    using Cbl::Kernel::Contact::SlideLedgerEntry;
    using Cbl::Kernel::Contact::SlideResult;
    using Cbl::Kernel::Contact::SlideState;
    using Cbl::Kernel::Contact::SweepHit;
    using Cbl::Kernel::Contact::TeleportEvent;
    using Cbl::Kernel::Contact::TeleportResult;
    using Cbl::Kernel::Fixed::IntegerSqrt;
    using Cbl::Kernel::Fixed::MulDivRound;
    using Cbl::Kernel::Fixed::ShiftRightRound;

    constexpr std::int64_t Int64Max{std::numeric_limits<std::int64_t>::max()};
    constexpr std::int64_t Int64Min{std::numeric_limits<std::int64_t>::lowest()};

    /** 点积前对角色的位移分量做的安全钳制，保证 3×2^40×2^15 不溢出 int64。 */
    constexpr std::int64_t DotComponentLimit{1LL << 40};

    /** 求模长前对分量做的钳制，保证 3×(2^30)² 不溢出 uint64。 */
    constexpr std::int64_t MagnitudeComponentLimit{1LL << 30};

    /** 台阶判定的余弦平方界：|n·u| ≤ |n||u|/√2（等价于坡度 ≤ 45°）。 */
    constexpr std::int64_t StepHorizontalCosLimit{DirectionUnitQ15 * DirectionUnitQ15};

    /** @return 夹到 [InLow, InHigh]。 */
    [[nodiscard]] std::int64_t ClampInt64(std::int64_t InValue, std::int64_t InLow, std::int64_t InHigh) noexcept
    {
        if (InValue < InLow)
        {
            return InLow;
        }
        if (InValue > InHigh)
        {
            return InHigh;
        }
        return InValue;
    }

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

    /** @return 逐分量饱和加法。 */
    [[nodiscard]] RawVector3 AddVectors(const RawVector3& InLeft, const RawVector3& InRight) noexcept
    {
        return RawVector3{
            AddSaturated(InLeft.X, InRight.X), AddSaturated(InLeft.Y, InRight.Y), AddSaturated(InLeft.Z, InRight.Z)};
    }

    /** @return 逐分量差。 */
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
        const std::int64_t x{ClampInt64(InLeft.X, -DotComponentLimit, DotComponentLimit)};
        const std::int64_t y{ClampInt64(InLeft.Y, -DotComponentLimit, DotComponentLimit)};
        const std::int64_t z{ClampInt64(InLeft.Z, -DotComponentLimit, DotComponentLimit)};
        return (x * InRight.X) + (y * InRight.Y) + (z * InRight.Z);
    }

    /** @return 向量模长（1/2^24 m）；分量先钳到 ±2^30 以保证平方和不溢出。 */
    [[nodiscard]] std::int64_t VectorMagnitude(const RawVector3& InValue) noexcept
    {
        const std::int64_t x{ClampInt64(InValue.X, -MagnitudeComponentLimit, MagnitudeComponentLimit)};
        const std::int64_t y{ClampInt64(InValue.Y, -MagnitudeComponentLimit, MagnitudeComponentLimit)};
        const std::int64_t z{ClampInt64(InValue.Z, -MagnitudeComponentLimit, MagnitudeComponentLimit)};
        const std::uint64_t squared{static_cast<std::uint64_t>((x * x) + (y * y) + (z * z))};
        return static_cast<std::int64_t>(IntegerSqrt(squared));
    }

    /** @return 向量是否为零。 */
    [[nodiscard]] bool IsZeroVector(const RawVector3& InValue) noexcept
    {
        return (InValue.X == 0) && (InValue.Y == 0) && (InValue.Z == 0);
    }

    /**
     * @brief 把 Q0.15 向量归一化为单位长度。
     *
     * @return 非退化时为 true；零向量返回 false 且不写输出。
     */
    [[nodiscard]] bool NormalizeQ15(const RawVector3& InValue, RawVector3& OutUnit) noexcept
    {
        const std::int64_t squared{(InValue.X * InValue.X) + (InValue.Y * InValue.Y) + (InValue.Z * InValue.Z)};
        if (squared <= 0)
        {
            return false;
        }
        const std::uint64_t magnitude{IntegerSqrt(static_cast<std::uint64_t>(squared))};
        if (magnitude == 0U)
        {
            return false;
        }
        const std::int64_t divisor{static_cast<std::int64_t>(magnitude)};
        OutUnit.X = MulDivRound(InValue.X, DirectionUnitQ15, divisor);
        OutUnit.Y = MulDivRound(InValue.Y, DirectionUnitQ15, divisor);
        OutUnit.Z = MulDivRound(InValue.Z, DirectionUnitQ15, divisor);
        return true;
    }

    /** @return 解析 up 轴：Q0.15 单位向量；全零或退化时回退到内核约定的 +Z。 */
    [[nodiscard]] RawVector3 ResolveUp(const SlideConfig& InConfig) noexcept
    {
        const RawVector3 configured{InConfig.UpX, InConfig.UpY, InConfig.UpZ};
        if (IsZeroVector(configured))
        {
            return RawVector3{0, 0, DirectionUnitQ15};
        }
        RawVector3 unit{};
        if (!NormalizeQ15(configured, unit))
        {
            return RawVector3{0, 0, DirectionUnitQ15};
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

    /** @return 命中法线的水平分量是否不小于垂直分量（相对 up，等价于坡度 ≤ 45°）。 */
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

    /** 结束滑动：写净位移、汇总标志、清零剩余。 */
    void FinishSlide(SlideState& InOutState) noexcept
    {
        InOutState.Ledger.AppliedMagnitude = VectorMagnitude(SubtractVectors(InOutState.Position, InOutState.Start));
        InOutState.Ledger.Flags = InOutState.Flags;
        InOutState.Phase = static_cast<std::uint8_t>(ESlidePhase::Done);
        InOutState.RemainingTau = 0U;
        InOutState.Remaining = RawVector3{};
    }

    /** 以「剩余位移被放弃」结束：记入裁剪量并追加一条终止账本记录。 */
    void StopWithUnapplied(SlideState& InOutState, const RawVector3& InUnapplied, ESlideFlag InFlag) noexcept
    {
        InOutState.Flags |= static_cast<std::uint32_t>(InFlag);
        if (!IsZeroVector(InUnapplied))
        {
            const std::int64_t magnitude{VectorMagnitude(InUnapplied)};
            InOutState.Ledger.ClippedMagnitude += magnitude;
            InOutState.Flags |= static_cast<std::uint32_t>(ESlideFlag::Clipped);
            SlideLedgerEntry entry{};
            entry.Requested = InUnapplied;
            entry.Tau = 0U;
            entry.Flags = static_cast<std::uint32_t>(InFlag) | static_cast<std::uint32_t>(ESlideFlag::Clipped);
            entry.Clipped = magnitude;
            EmitLedgerEntry(InOutState, entry);
        }
        FinishSlide(InOutState);
    }

    /**
     * @brief 按命中做一次滑动（消耗 τ、留皮肤、投影剩余），随后结束或给出下一条命令。
     *
     * @param InOutState 状态。
     * @param InHit 命中。
     * @param InTau 已钳制的 τ。
     * @param InEmitEntry 是否追加账本记录（台阶重试失败路径复用原命中时不追加）。
     * @param InRecovered 本次命中已施加的去穿透量（记账用）。
     * @param OutResult 结果。
     * @return true 表示已结束。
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
        entry.Flags = static_cast<std::uint32_t>(ESlideFlag::Hit);

        RawVector3 normal{};
        if (!ResolveHitNormal(InHit, normal))
        {
            InOutState.Flags |=
                static_cast<std::uint32_t>(ESlideFlag::Hit) | static_cast<std::uint32_t>(ESlideFlag::DegenerateNormal);
            if (InEmitEntry)
            {
                entry.Flags |= static_cast<std::uint32_t>(ESlideFlag::DegenerateNormal);
                EmitLedgerEntry(InOutState, entry);
            }
            const RawVector3 unapplied{InOutState.Remaining};
            StopWithUnapplied(InOutState, unapplied, ESlideFlag::DegenerateNormal);
            OutResult = SlideResult{};
            OutResult.Position = InOutState.Position;
            OutResult.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
            OutResult.Unapplied = unapplied;
            OutResult.SweepCount = InOutState.SweepCount;
            OutResult.Flags = InOutState.Flags;
            OutResult.Done = 1U;
            return true;
        }

        const RawVector3 before{InOutState.Remaining};
        const RawVector3 consumed{
            ScaleVector(before, static_cast<std::int64_t>(InTau), static_cast<std::int64_t>(FullTauRaw))};
        InOutState.Position = AddVectors(InOutState.Position, consumed);
        InOutState.Remaining =
            ScaleVector(before, static_cast<std::int64_t>(FullTauRaw - InTau), static_cast<std::int64_t>(FullTauRaw));
        InOutState.RemainingTau =
            static_cast<std::uint32_t>(MulDivRound(static_cast<std::int64_t>(InOutState.RemainingTau),
                                                   static_cast<std::int64_t>(FullTauRaw - InTau),
                                                   static_cast<std::int64_t>(FullTauRaw)));
        entry.Applied = consumed;

        // 皮肤厚度：沿法线留在自由侧，避免贴面抖动。
        const std::int64_t skin{InOutState.Config.SkinWidth > 0 ? InOutState.Config.SkinWidth : 0};
        if (skin > 0)
        {
            InOutState.Position = AddVectors(InOutState.Position, ScaleVector(normal, skin, DirectionUnitQ15));
        }

        // 剩余位移投影到接触平面：扣掉法线分量（即滑走损失）。
        const std::int64_t normalComponent{ShiftRightRound(DotClamped(InOutState.Remaining, normal), 15U)};
        const RawVector3 tangential{
            SubtractVectors(InOutState.Remaining, ScaleVector(normal, normalComponent, DirectionUnitQ15))};
        const std::int64_t clipped{normalComponent < 0 ? -normalComponent : normalComponent};
        InOutState.Remaining = tangential;
        entry.Clipped = clipped;
        if (clipped > 0)
        {
            InOutState.Ledger.ClippedMagnitude += clipped;
            InOutState.Flags |= static_cast<std::uint32_t>(ESlideFlag::Clipped);
        }
        InOutState.Flags |= static_cast<std::uint32_t>(ESlideFlag::Hit);
        if (InEmitEntry)
        {
            EmitLedgerEntry(InOutState, entry);
        }

        const std::uint32_t maxSlides{ResolveMaxSlides(InOutState.Config)};
        if (IsZeroVector(InOutState.Remaining) || (InOutState.RemainingTau == 0U))
        {
            FinishSlide(InOutState);
            OutResult = SlideResult{};
            OutResult.Position = InOutState.Position;
            OutResult.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
            OutResult.SweepCount = InOutState.SweepCount;
            OutResult.Flags = InOutState.Flags;
            OutResult.Done = 1U;
            return true;
        }
        if (InOutState.SweepCount >= maxSlides)
        {
            const RawVector3 unapplied{InOutState.Remaining};
            StopWithUnapplied(InOutState, unapplied, ESlideFlag::SlideLimitReached);
            OutResult = SlideResult{};
            OutResult.Position = InOutState.Position;
            OutResult.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
            OutResult.Unapplied = unapplied;
            OutResult.SweepCount = InOutState.SweepCount;
            OutResult.Flags = InOutState.Flags;
            OutResult.Done = 1U;
            return true;
        }

        OutResult = SlideResult{};
        OutResult.Position = InOutState.Position;
        OutResult.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
        OutResult.SweepCount = InOutState.SweepCount;
        OutResult.Flags = InOutState.Flags;
        OutResult.Done = 0U;
        OutResult.Next = Cbl::Kernel::Contact::GetNextSlideCommand(InOutState);
        return false;
    }
}  // namespace

namespace Cbl::Kernel::Contact
{
    SlideConfig MakeSlideConfigFromSupportPolicy(const SupportPolicy& InPolicy) noexcept
    {
        SlideConfig config{};
        config.SkinWidth = InPolicy.SkinWidth;
        config.MaxSlides = 4U;
        config.MaxStepHeight = InPolicy.MaxStepHeight;
        config.MaxRecoverySpeed = InPolicy.MaxRecoverySpeed;
        config.Delta = Time::TickDelta{1U, 60U, 0U};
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
        state.Phase = static_cast<std::uint8_t>(ESlidePhase::Move);
        state.StepAttempted = 0U;
        state.Flags = 0U;
        state.Ledger = DisplacementLedger{};
        state.Ledger.RequestedMagnitude = VectorMagnitude(InDesiredDisplacement);

        if (InConfig.MaxSlides > MaxSlideIterations)
        {
            state.Flags |= static_cast<std::uint32_t>(ESlideFlag::MaxSlidesClamped);
        }

        if (IsZeroVector(InDesiredDisplacement))
        {
            state.Flags |= static_cast<std::uint32_t>(ESlideFlag::ZeroDisplacement);
            FinishSlide(state);
            return state;
        }
        if (ResolveMaxSlides(InConfig) == 0U)
        {
            StopWithUnapplied(state, InDesiredDisplacement, ESlideFlag::SlideLimitReached);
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
        if (InState.Phase == static_cast<std::uint8_t>(ESlidePhase::Done))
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
        return InState.Phase == static_cast<std::uint8_t>(ESlidePhase::Done);
    }

    SlideResult ContinueSlide(SlideState& InOutState, const SweepHit& InHit) noexcept
    {
        SlideResult result{};
        if (InOutState.Phase == static_cast<std::uint8_t>(ESlidePhase::Done))
        {
            result.Position = InOutState.Position;
            result.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
            result.SweepCount = InOutState.SweepCount;
            result.Flags = InOutState.Flags;
            result.Done = 1U;
            return result;
        }

        const std::uint32_t maxSlides{ResolveMaxSlides(InOutState.Config)};

        // 台阶重试：消费本次扫掠，成功则接受抬升，失败则回退并按原命中滑走。
        if (InOutState.Phase == static_cast<std::uint8_t>(ESlidePhase::StepRetry))
        {
            ++InOutState.SweepCount;
            ++InOutState.Ledger.SweepCount;

            SlideLedgerEntry retry{};
            retry.Requested = InOutState.Remaining;
            retry.Tau = ClampTau(InHit.Tau);

            if (InHit.HasHit == 0U)
            {
                retry.Applied = InOutState.Remaining;
                retry.Flags = static_cast<std::uint32_t>(ESlideFlag::StepUp);
                InOutState.Position = AddVectors(InOutState.Position, InOutState.Remaining);
                InOutState.Remaining = RawVector3{};
                InOutState.Flags |= static_cast<std::uint32_t>(ESlideFlag::StepUp);
                EmitLedgerEntry(InOutState, retry);
                FinishSlide(InOutState);
                result.Position = InOutState.Position;
                result.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
                result.SweepCount = InOutState.SweepCount;
                result.Flags = InOutState.Flags;
                result.Done = 1U;
                return result;
            }

            retry.Flags = static_cast<std::uint32_t>(ESlideFlag::StepRejected);
            EmitLedgerEntry(InOutState, retry);
            InOutState.Position = InOutState.PreStepPosition;
            InOutState.Flags |= static_cast<std::uint32_t>(ESlideFlag::StepRejected);
            InOutState.Phase = static_cast<std::uint8_t>(ESlidePhase::Move);
            const SweepHit pending{InOutState.PendingHit};
            (void)AdvanceAgainstHit(InOutState, pending, ClampTau(pending.Tau), false, 0, result);
            return result;
        }

        // 正常滑动：消费本次扫掠。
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
            result.Position = InOutState.Position;
            result.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
            result.SweepCount = InOutState.SweepCount;
            result.Flags = InOutState.Flags;
            result.Done = 1U;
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
                InOutState.Position = AddVectors(InOutState.Position, ScaleVector(normal, recovered, DirectionUnitQ15));
            }
            InOutState.Ledger.RecoveredMagnitude += recovered;
            InOutState.Flags |= static_cast<std::uint32_t>(ESlideFlag::PenetrationRecovered);
        }

        const bool stepEligible{(InOutState.Config.MaxStepHeight > 0U) && (InOutState.StepAttempted == 0U) &&
                                (InOutState.SweepCount < maxSlides) && IsStepEligibleNormal(InHit, InOutState.Up)};
        if (stepEligible)
        {
            // 记录抬升尝试：Applied 记抬升量，重试结果由下一条记录给出。
            SlideLedgerEntry entry{};
            entry.Requested = InOutState.Remaining;
            entry.Tau = tau;
            entry.NormalX = InHit.NormalX;
            entry.NormalY = InHit.NormalY;
            entry.NormalZ = InHit.NormalZ;
            entry.Flags = static_cast<std::uint32_t>(ESlideFlag::Hit);
            entry.Recovered = recovered;
            entry.Applied = ScaleVector(
                InOutState.Up, static_cast<std::int64_t>(InOutState.Config.MaxStepHeight), DirectionUnitQ15);
            EmitLedgerEntry(InOutState, entry);
            InOutState.Flags |= static_cast<std::uint32_t>(ESlideFlag::Hit);
            InOutState.PendingHit = InHit;
            InOutState.PreStepPosition = InOutState.Position;
            InOutState.StepAttempted = 1U;
            InOutState.Phase = static_cast<std::uint8_t>(ESlidePhase::StepRetry);
            InOutState.Position = AddVectors(InOutState.Position, entry.Applied);

            result.Position = InOutState.Position;
            result.Displacement = SubtractVectors(InOutState.Position, InOutState.Start);
            result.SweepCount = InOutState.SweepCount;
            result.Flags = InOutState.Flags;
            result.Done = 0U;
            result.Next = GetNextSlideCommand(InOutState);
            return result;
        }

        (void)AdvanceAgainstHit(InOutState, InHit, tau, true, recovered, result);
        return result;
    }

    TeleportResult ResolveTeleport(const State::CanonicalState& InState, const TeleportEvent& InEvent) noexcept
    {
        TeleportResult result{};
        result.State = InState;

        const std::int64_t positionX{cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionX)};
        const std::int64_t positionY{cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionY)};
        const std::int64_t positionZ{cnl::to_rep<Numeric::PositionScalar>{}(InState.PositionZ)};
        const std::int64_t rawX{MulDivRound(positionX, ContactToPositionDivisor, 1)};
        const std::int64_t rawY{MulDivRound(positionY, ContactToPositionDivisor, 1)};
        const std::int64_t rawZ{MulDivRound(positionZ, ContactToPositionDivisor, 1)};
        if ((rawX != InEvent.From.X) || (rawY != InEvent.From.Y) || (rawZ != InEvent.From.Z))
        {
            result.Flags |= static_cast<std::uint32_t>(ETeleportFlag::FromMismatch);
        }

        if (InEvent.Endpoint == static_cast<std::uint8_t>(ETeleportEndpoint::Blocked))
        {
            result.Flags |= static_cast<std::uint32_t>(ETeleportFlag::Rejected);
            return result;
        }

        const bool clamped{InEvent.Endpoint == static_cast<std::uint8_t>(ETeleportEndpoint::Clamped)};
        const RawVector3 target{clamped ? InEvent.ClampedTo : InEvent.To};
        result.State.PositionX =
            cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(MulDivRound(target.X, 1, ContactToPositionDivisor));
        result.State.PositionY =
            cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(MulDivRound(target.Y, 1, ContactToPositionDivisor));
        result.State.PositionZ =
            cnl::from_rep<Numeric::PositionScalar, std::int64_t>{}(MulDivRound(target.Z, 1, ContactToPositionDivisor));
        result.Flags |= static_cast<std::uint32_t>(ETeleportFlag::Applied);
        result.Applied = 1U;
        if (clamped)
        {
            result.Flags |= static_cast<std::uint32_t>(ETeleportFlag::Clamped);
        }

        if (InEvent.SpeedPolicy == static_cast<std::uint32_t>(ETeleportSpeedPolicy::Reset))
        {
            result.State.Speed = Numeric::SpeedScalar{};
            result.State = State::NormalizeDirection(result.State);
            result.Flags |= static_cast<std::uint32_t>(ETeleportFlag::SpeedReset);
        }
        else
        {
            result.Flags |= static_cast<std::uint32_t>(ETeleportFlag::SpeedKept);
        }
        return result;
    }

    State::CanonicalState ApplyTeleport(const State::CanonicalState& InState, const TeleportEvent& InEvent) noexcept
    {
        return ResolveTeleport(InState, InEvent).State;
    }
}  // namespace Cbl::Kernel::Contact
