// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Scheduler.cpp
 * @brief 协同层调度实现：整数定点的闩锁、对账与高度请求。
 */

#include <Cbl/Core/Coupling/Scheduler.h>

#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quantization.h>

#include <algorithm>
#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    namespace Math = Cbl::Kernel::Math;

    namespace
    {
        /** 三维定标整数向量；只在编译单元内部流转，不进入契约。 */
        struct RawVector3
        {
            std::int64_t X{0};

            std::int64_t Y{0};

            std::int64_t Z{0};
        };

        [[nodiscard]] std::int64_t PositionRaw(Math::PositionScalar InValue) noexcept
        {
            return static_cast<std::int64_t>(cnl::to_rep<Math::PositionScalar>{}(InValue));
        }

        [[nodiscard]] Math::PositionScalar MakePosition(std::int64_t InRaw) noexcept
        {
            return cnl::from_rep<Math::PositionScalar, std::int64_t>{}(InRaw);
        }

        [[nodiscard]] std::int32_t AngleRaw(Math::AngleScalar InValue) noexcept
        {
            return static_cast<std::int32_t>(cnl::to_rep<Math::AngleScalar>{}(InValue));
        }

        [[nodiscard]] Math::AngleScalar MakeAngle(std::int32_t InRaw) noexcept
        {
            return cnl::from_rep<Math::AngleScalar, std::int32_t>{}(InRaw);
        }

        /** @return 按 Q1.15 比例缩放并舍入到最近的定标整数。 */
        [[nodiscard]] std::int64_t ScaleByFraction(std::int64_t InValue, std::uint16_t InFractionQ) noexcept
        {
            return Math::MulDivRound(InValue, static_cast<std::int64_t>(InFractionQ), FractionDenominator);
        }

        /**
         * @brief 把三维残差按模长夹到上限。
         *
         * @param InOutValue 输入输出：残差原始值。
         * @param InMaxRaw 上限（正数）；≤ 0 表示不裁剪。
         * @return 是否发生了裁剪。
         */
        [[nodiscard]] bool ClampLength(RawVector3& InOutValue, std::int64_t InMaxRaw) noexcept
        {
            if (!(InMaxRaw > 0))
            {
                return false;
            }
            // 分量超过 2^30 个量子（约 262 km）时平方和必然溢出，直接按分量裁剪：
            // 这类数值只可能来自损坏的上行报告，精确模长没有意义。
            constexpr std::uint64_t Guard{1ULL << 30U};
            const std::uint64_t x{Math::Magnitude(InOutValue.X)};
            const std::uint64_t y{Math::Magnitude(InOutValue.Y)};
            const std::uint64_t z{Math::Magnitude(InOutValue.Z)};
            if ((x > Guard) || (y > Guard) || (z > Guard))
            {
                InOutValue.X = std::clamp(InOutValue.X, -InMaxRaw, InMaxRaw);
                InOutValue.Y = std::clamp(InOutValue.Y, -InMaxRaw, InMaxRaw);
                InOutValue.Z = std::clamp(InOutValue.Z, -InMaxRaw, InMaxRaw);
                return true;
            }
            const std::uint64_t length{Math::IntegerSqrt((x * x) + (y * y) + (z * z))};
            if (length <= static_cast<std::uint64_t>(InMaxRaw))
            {
                return false;
            }
            const std::int64_t divisor{static_cast<std::int64_t>(length)};
            InOutValue.X = Math::MulDivRound(InOutValue.X, InMaxRaw, divisor);
            InOutValue.Y = Math::MulDivRound(InOutValue.Y, InMaxRaw, divisor);
            InOutValue.Z = Math::MulDivRound(InOutValue.Z, InMaxRaw, divisor);
            return true;
        }

        /** @return 把定标整数换算成米；量化刻度是 2 的幂，往返无损。 */
        [[nodiscard]] double ToMeters(std::int64_t InRaw) noexcept
        {
            return Math::DequantizePosition(MakePosition(InRaw));
        }

        /** @return 把角度定标整数换算成弧度。 */
        [[nodiscard]] double ToRadians(std::int32_t InRaw) noexcept
        {
            return static_cast<double>(InRaw) * Math::AngleQuantum;
        }
    }  // namespace

    void CouplingScheduler::Reset() noexcept
    {
        ReportLatch = MotionReportLatch{};
        Ledger = MotionLedger{};
        Height = HeightRequest{};
        Pose = PoseAdjustment{};
        PoseOffsetX = 0;
        PoseOffsetY = 0;
        PoseOffsetZ = 0;
        PoseYawRaw = 0;
        PreviousQuery = MotionQuery{};
        Primed = 0U;
    }

    void CouplingScheduler::ResetLedger() noexcept
    {
        Ledger.RootResidualX = MakePosition(0);
        Ledger.RootResidualY = MakePosition(0);
        Ledger.RootResidualZ = MakePosition(0);
        Ledger.RootResidualYaw = MakeAngle(0);
        Ledger.ModeTicks = 0U;
        Height = HeightRequest{};
        Pose = PoseAdjustment{};
        PoseOffsetX = 0;
        PoseOffsetY = 0;
        PoseOffsetZ = 0;
        PoseYawRaw = 0;
        // 传送后位置基准必须重设，否则下一 tick 会把整段传送计成内核位移。
        Primed = 0U;
    }

    const MotionReport& CouplingScheduler::Serve() const noexcept
    {
        // 求解层先于动画执行的 tick 顺序（规范 FramePipeline）：tick N 读到的必须是
        // tick N-1 的产出。闩锁把它存在 Up 里；Served 是“本次 Latch 之前对外可见的
        // 那一份”，仅供动画先行的宿主在 Latch 之后同 tick 读取。
        return ReportLatch.Up;
    }

    const MotionReport& CouplingScheduler::Latch(const MotionReport& InProduced) noexcept
    {
        if (ReportLatch.Primed == 0U)
        {
            ReportLatch.Up = InProduced;
            ReportLatch.Served = MotionReport{};
            ReportLatch.Primed = 1U;
            return ReportLatch.Served;
        }
        ReportLatch.Served = ReportLatch.Up;
        ReportLatch.Up = InProduced;
        return ReportLatch.Served;
    }

    void CouplingScheduler::Prime(const MotionQuery& InQuery) noexcept
    {
        PreviousQuery = InQuery;
        Primed = 1U;
    }

    ReconcileResult CouplingScheduler::Reconcile(const MotionQuery& InQuery,
                                                 const MotionReport& InProduced,
                                                 const CouplingConfig& InConfig) noexcept
    {
        ReconcileResult result{};
        result.Error = ValidateMotionQuery(InQuery);
        if (result.Error == ContractError::None)
        {
            result.Error = ValidateMotionReport(InProduced);
        }
        if (result.Error != ContractError::None)
        {
            return result;
        }

        std::uint32_t events{0U};

        // 传送/回滚：账本、锚点与偏移全部清空（规范 §13 的降级项）。这一 tick 的上行报告
        // 属于旧位置，不能参与对账；位置基准在下面按传送后的查询重新播种。
        const bool discontinuity{HasQueryFlag(InQuery.Flags, QueryFlag::Teleport) ||
                                 HasQueryFlag(InQuery.Flags, QueryFlag::Rollback)};
        if (discontinuity)
        {
            ResetLedger();
            events |= static_cast<std::uint32_t>(CouplingEvent::LedgerReset) |
                      static_cast<std::uint32_t>(CouplingEvent::ReleaseFootLocks);
        }

        // 模式迟滞：连续请求达到阈值才切换，切换 tick 只写一次。
        if (InConfig.RequestedMode != Ledger.Mode)
        {
            ++Ledger.ModeTicks;
            if (Ledger.ModeTicks >= std::max(1U, InConfig.ModeHysteresisTicks))
            {
                Ledger.Mode = InConfig.RequestedMode;
                Ledger.ModeTicks = 0U;
                events |= static_cast<std::uint32_t>(CouplingEvent::ModeSwitched) |
                          static_cast<std::uint32_t>(CouplingEvent::ReleaseFootLocks);
            }
        }
        else
        {
            Ledger.ModeTicks = 0U;
        }

        // 内核本步位移：首个查询没有上一帧，增量按 0 处理。
        RawVector3 kernelDelta{};
        if (Primed != 0U)
        {
            kernelDelta.X = PositionRaw(InQuery.PositionX) - PositionRaw(PreviousQuery.PositionX);
            kernelDelta.Y = PositionRaw(InQuery.PositionY) - PositionRaw(PreviousQuery.PositionY);
            kernelDelta.Z = PositionRaw(InQuery.PositionZ) - PositionRaw(PreviousQuery.PositionZ);
        }
        PreviousQuery = InQuery;
        Primed = 1U;

        // 上行报告比查询旧一个 tick 以上：锚点失效，本 tick 只用查询自身的数据。
        const bool stale{(InProduced.Tick + 1U) < InQuery.Tick};
        if (stale)
        {
            events |= static_cast<std::uint32_t>(CouplingEvent::StaleReport) |
                      static_cast<std::uint32_t>(CouplingEvent::ReleaseFootLocks);
        }

        // 动画位移是角色局部量，先转到世界坐标再与内核位移对账。
        // 传送/回滚 tick 的位移属于旧位置，与失效报告同样处理。
        const bool ignoreReport{stale || discontinuity};
        const bool distanceSource{InProduced.DeltaSource ==
                                  static_cast<std::uint8_t>(MotionDeltaSource::DistanceCurve)};
        RawVector3 animDelta{};
        if (!ignoreReport)
        {
            if (distanceSource)
            {
                // 原地片段没有根位移：距离曲线只沿角色前向推进，竖直交给地面重基。
                RotateLocalToWorld(0,
                                   PositionRaw(InProduced.DistanceDelta),
                                   InQuery.FacingX,
                                   InQuery.FacingY,
                                   animDelta.X,
                                   animDelta.Y);
                animDelta.Z = 0;
                // 同一个口径：内核的竖直位移也不参与这次对账。
                kernelDelta.Z = 0;
            }
            else
            {
                RotateLocalToWorld(PositionRaw(InProduced.RootDeltaX),
                                   PositionRaw(InProduced.RootDeltaY),
                                   InQuery.FacingX,
                                   InQuery.FacingY,
                                   animDelta.X,
                                   animDelta.Y);
                animDelta.Z = PositionRaw(InProduced.RootDeltaZ);
            }
        }

        RawVector3 residual{animDelta.X - kernelDelta.X, animDelta.Y - kernelDelta.Y, animDelta.Z - kernelDelta.Z};
        const std::int32_t yawResidual{ignoreReport ? 0 : AngleRaw(InProduced.RootDeltaYaw)};
        Ledger.RootResidualX = MakePosition(residual.X);
        Ledger.RootResidualY = MakePosition(residual.Y);
        Ledger.RootResidualZ = MakePosition(residual.Z);
        Ledger.RootResidualYaw = MakeAngle(yawResidual);

        RawVector3 clampedResidual{residual};
        bool clamped{ClampLength(clampedResidual, PositionRaw(InConfig.MaxResidual))};
        const std::int32_t yawLimit{AngleRaw(InConfig.MaxYawResidual)};
        std::int32_t clampedYaw{yawResidual};
        if (yawLimit > 0)
        {
            clampedYaw = std::clamp(yawResidual, -yawLimit, yawLimit);
            clamped = clamped || (clampedYaw != yawResidual);
        }
        if (clamped)
        {
            events |= static_cast<std::uint32_t>(CouplingEvent::ResidualClamped) |
                      static_cast<std::uint32_t>(CouplingEvent::ReleaseFootLocks);
        }

        if (Ledger.Mode == AuthorityMode::Coupled)
        {
            // Coupled：根位移作为请求交回求解层，账本不写偏移。
            PoseOffsetX = 0;
            PoseOffsetY = 0;
            PoseOffsetZ = 0;
            PoseYawRaw = 0;
            events |= static_cast<std::uint32_t>(CouplingEvent::CoupledRequest);
        }
        else
        {
            RawVector3 localResidual{};
            RotateWorldToLocal(clampedResidual.X,
                               clampedResidual.Y,
                               InQuery.FacingX,
                               InQuery.FacingY,
                               localResidual.X,
                               localResidual.Y);
            localResidual.Z = clampedResidual.Z;

            const std::uint16_t gain{InConfig.PoseOffsetGain};
            const std::int64_t targetX{ScaleByFraction(localResidual.X, gain)};
            const std::int64_t targetY{ScaleByFraction(localResidual.Y, gain)};
            const std::int64_t targetZ{ScaleByFraction(localResidual.Z, gain)};
            const std::int64_t targetYaw{ScaleByFraction(static_cast<std::int64_t>(clampedYaw), gain)};
            if (Ledger.Mode == AuthorityMode::Blended)
            {
                // 低通到残差，而不是每帧累加：直流增益必须是 1，否则残差会积成 clamp。
                const std::int64_t decay{static_cast<std::int64_t>(InConfig.ResidualDecay)};
                const std::uint16_t blend{
                    static_cast<std::uint16_t>(std::max<std::int64_t>(0, FractionDenominator - decay))};
                PoseOffsetX += ScaleByFraction(targetX - PoseOffsetX, blend);
                PoseOffsetY += ScaleByFraction(targetY - PoseOffsetY, blend);
                PoseOffsetZ += ScaleByFraction(targetZ - PoseOffsetZ, blend);
                PoseYawRaw += static_cast<std::int32_t>(
                    ScaleByFraction(targetYaw - static_cast<std::int64_t>(PoseYawRaw), blend));
            }
            else
            {
                PoseOffsetX = targetX;
                PoseOffsetY = targetY;
                PoseOffsetZ = targetZ;
                PoseYawRaw = static_cast<std::int32_t>(targetYaw);
            }

            RawVector3 offset{PoseOffsetX, PoseOffsetY, PoseOffsetZ};
            (void)ClampLength(offset, PositionRaw(InConfig.MaxResidual));
            PoseOffsetX = offset.X;
            PoseOffsetY = offset.Y;
            PoseOffsetZ = offset.Z;
            if (InConfig.MaxYawResidual > Math::AngleScalar{})
            {
                PoseYawRaw = std::clamp(PoseYawRaw, -yawLimit, yawLimit);
            }
        }

        // 高度请求：已确认支撑平面的加权高度（等权）-> 身体代理下包络目标。
        HeightRequest height{};
        height.Priority = InConfig.HeightPriority;
        std::uint32_t confirmed{0U};
        std::int64_t supportSumZ{0};
        for (std::uint32_t index{0U}; (index < InQuery.SupportCount) && (index < MaxSupportPlanes); ++index)
        {
            const SupportPlane& plane{InQuery.Supports[index]};
            if (!HasSupportPlaneFlag(plane.Flags, SupportPlaneFlag::Confirmed))
            {
                continue;
            }
            supportSumZ += PositionRaw(plane.PointZ);
            ++confirmed;
        }
        if (confirmed == 0U)
        {
            events |= static_cast<std::uint32_t>(CouplingEvent::NoSupport);
        }
        else
        {
            const std::int64_t supportHeight{supportSumZ / static_cast<std::int64_t>(confirmed)};
            const std::int64_t bodyBottom{PositionRaw(InQuery.PositionZ) - PositionRaw(InConfig.ProxyHalfHeight)};
            std::int64_t target{supportHeight + PositionRaw(InConfig.ProxyOffset) - bodyBottom};
            const std::int64_t maxStep{PositionRaw(InConfig.MaxStepHeight)};
            const std::int64_t maxDrop{PositionRaw(InConfig.MaxDropHeight)};
            bool heightClamped{false};
            if (target > maxStep)
            {
                target = maxStep;
                heightClamped = true;
            }
            if (target < -maxDrop)
            {
                target = -maxDrop;
                heightClamped = true;
            }
            if (heightClamped)
            {
                events |= static_cast<std::uint32_t>(CouplingEvent::HeightClamped);
            }
            height.Delta = MakePosition(ScaleByFraction(target, InConfig.HeightRatePerTick));
        }

        // 账本记录本次使用的衰减与上限，回放才能复现同一裁剪。
        Ledger.ResidualDecay = InConfig.ResidualDecay;
        Ledger.MaxResidual = InConfig.MaxResidual;
        Ledger.Flags = events;
        height.Flags = events & (static_cast<std::uint32_t>(CouplingEvent::HeightClamped) |
                                 static_cast<std::uint32_t>(CouplingEvent::NoSupport));

        Height = height;
        Pose.Translation = PoseOffset{ToMeters(PoseOffsetX), ToMeters(PoseOffsetY), ToMeters(PoseOffsetZ)};
        Pose.Yaw = static_cast<float>(ToRadians(PoseYawRaw));

        result.Pose = Pose;
        result.Height = Height;
        result.Events = events;
        return result;
    }

    const MotionLedger& CouplingScheduler::GetLedger() const noexcept
    {
        return Ledger;
    }

    const HeightRequest& CouplingScheduler::GetHeightRequest() const noexcept
    {
        return Height;
    }

    const PoseAdjustment& CouplingScheduler::GetPoseAdjustment() const noexcept
    {
        return Pose;
    }

    bool CouplingScheduler::IsPrimed() const noexcept
    {
        return Primed != 0U;
    }

    CouplingConfig MakeCouplingConfig() noexcept
    {
        CouplingConfig config{};
        config.MaxResidual = Math::QuantizePosition(0.25);
        config.MaxStepHeight = Math::QuantizePosition(0.30);
        config.MaxDropHeight = Math::QuantizePosition(1.00);
        config.ProxyHalfHeight = Math::QuantizePosition(0.875);
        config.ProxyOffset = Math::QuantizePosition(0.0);
        config.MaxYawResidual = Math::QuantizeAngle(0.5);
        // 2^(-1/12) ≈ 0.9439，对应 60 Hz 下 0.2 s 半衰期；Q1.15 取整。
        config.ResidualDecay = static_cast<std::uint16_t>(30930U);
        return config;
    }
}  // namespace Cbl::Kernel::Coupling
