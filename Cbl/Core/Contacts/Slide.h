// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Slide.h
 * @brief 包含层 collide-and-slide 状态机。
 *
 * 内核零几何：本层把「从 from 扫到 to」做成一条扫掠命令，宿主在自己的物理世界里扫掠并交回命中。
 * 剩余位移超过迭代上限或被退化法线截断时裁剪并记入账本，**绝不静默穿过**；台阶命中时沿 up 抬升并
 * 重试一次（与「能否站立」的坡度判据无关）。
 *
 * @note 各结构体的 @c Reserved* 字段是显式保留字段，用来吸收对齐空洞，使「同一内容 ⇒ 逐位相同字节」
 *       不依赖编译器。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Contacts/HostConvention.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Time/TickConfig.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    /**
     * 本层允许的最大宿主扫掠次数/tick（账本条目容量的依据）。
     *
     * 8 足够覆盖「4 次滑动 + 台阶重试」；更大的 @c SlideConfig::MaxSlides 会被钳到本值并置
     * @c SlideFlag::MaxSlidesClamped。
     */
    inline constexpr std::uint32_t MaxSlideIterations{8U};

    /** 账本条目容量：@ref MaxSlideIterations 次扫掠 + 1 条终止残留记录（超限 / 退化法线）。 */
    inline constexpr std::uint32_t SlideLedgerCapacity{MaxSlideIterations + 1U};

    /** τ 的满量程原始值（1.0），即 2^@c TauFractionBits。 */
    inline constexpr std::uint32_t FullTauRaw{1U << TauFractionBits};

    /** 1/2^24 m 刻度与规范化位置刻度（1/4096 m）之间的比例：2^24 / 2^12。 */
    inline constexpr std::int64_t ContactToPositionDivisor{4096};

    /** 滑动状态机阶段。 */
    enum class SlidePhase : std::uint8_t
    {
        /** 正常滑动：命令是「从当前位到当前位 + 剩余位移」的扫掠。 */
        Move = 0U,

        /** 台阶重试：已抬升 @c MaxStepHeight，命令是抬升位置上的同向重试扫掠。 */
        StepRetry = 1U,

        /**
         * 台阶**下扫**（规范 §9.7:895 的第三段）：抬升 + 前扫成功后向下扫掠到接触，
         * 把"多抬的量"精确收回来，于是角色落在障碍的**实测顶面**上（而不是停在门槛高度）。
         */
        StepDescend = 3U,

        /** 已结束：不再产生命令。 */
        Done = 2U,
    };

    /** 滑动诊断标志位掩码；结果与账本共用。 */
    enum class SlideFlag : std::uint32_t
    {
        None = 0U,

        /** 至少发生过一次命中。 */
        Hit = 1U,

        /** 达到 @c MaxSlides，剩余位移被裁剪（有界失败，不是穿墙）。 */
        SlideLimitReached = 2U,

        /** 台阶抬升成功一次。 */
        StepUp = 4U,

        /** 台阶重试仍命中，已回退抬升并按原始命中滑走。 */
        StepRejected = 8U,

        /** 发生了去穿透修正。 */
        PenetrationRecovered = 16U,

        /** 命中法线退化为零向量：停止滑动并裁剪剩余位移（不投影、不猜测方向）。 */
        DegenerateNormal = 32U,

        /** 至少一次剩余位移被接触平面裁剪（滑走造成的位移损失）。 */
        Clipped = 64U,

        /** @c SlideConfig::MaxSlides 超出 @ref MaxSlideIterations，已钳制。 */
        MaxSlidesClamped = 128U,

        /** 请求位移为零：无需扫掠。 */
        ZeroDisplacement = 256U,
    };

    [[nodiscard]] constexpr bool HasSlideFlag(std::uint32_t InFlags, SlideFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** 传送后的速度策略。 */
    enum class TeleportSpeedPolicy : std::uint32_t
    {
        /** 保持速率与方向不变。 */
        Keep = 0U,

        /** 速率清零并做一次规范化回写（方向重归一化）。 */
        Reset = 1U,
    };

    /** 传送起因。 */
    enum class TeleportCause : std::uint32_t
    {
        /** 技能位移。 */
        Skill = 0U,

        /** 脚本 / 剧情。 */
        Script = 1U,

        /** 重生点。 */
        Respawn = 2U,
    };

    /** 终点校验结论：由宿主在自己的物理世界里查询后写入事件。 */
    enum class TeleportEndpoint : std::uint8_t
    {
        /** 终点无阻挡，直接置位到 @c TeleportEvent::To。 */
        Clear = 0U,

        /** 终点被阻挡且宿主给出了重钳制终点，置位到 @c TeleportEvent::ClampedTo。 */
        Clamped = 1U,

        /** 终点不可达且无法重钳制：本次传送被拒绝，状态不变。 */
        Blocked = 2U,
    };

    /** 传送结果标志位掩码。 */
    enum class TeleportFlag : std::uint32_t
    {
        None = 0U,

        /** 已置位（Clear 或 Clamped）。 */
        Applied = 1U,

        /** 终点被阻挡，使用宿主重钳制终点置位（内核不再二次插值，避免缩两次）。 */
        Clamped = 2U,

        /** 终点不可达，传送被拒绝，状态不变。 */
        Rejected = 4U,

        /** @c speedPolicy == Reset，速率已清零并规范化回写。 */
        SpeedReset = 8U,

        /** @c speedPolicy == Keep，速率与方向保持。 */
        SpeedKept = 16U,

        /** 事件 @c From 与状态当前位置不一致（事件可能是过期的）；仅诊断，不拒绝。 */
        FromMismatch = 32U,
    };

    [[nodiscard]] constexpr bool HasTeleportFlag(std::uint32_t InFlags, TeleportFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 滑动配置：从 @ref SupportPolicy 与物理步长装配，逐角色一份。
     *
     * @warning @c Delta 必须是**恒定物理步长**（@c PhysicsConfig::StepsPerSecond 的倒数，默认 1/60 s），
     *          **不是提交率 tick 的时长**；否则每 tick 去穿透量会随提交率变化。
     */
    struct SlideConfig
    {
        /** 皮肤厚度，1/2^24 m；命中后沿法线留出的间隙。 */
        std::int32_t SkinWidth{DefaultSkinWidthRaw};

        /** 本 tick 允许的宿主扫掠次数上限；超过 @ref MaxSlideIterations 会被钳制。 */
        std::uint32_t MaxSlides{DefaultMaxSlides};

        /** 可抬升的台阶高，1/2^24 m；0 表示关闭台阶。样例：0.3 m ⇒ 5,033,165。 */
        std::uint32_t MaxStepHeight{DefaultMaxStepHeightRaw};

        /** 去穿透速率上限，1/2^24 m/s；每 tick 修正量 ≤ @c MaxRecoverySpeed·@c Delta。 */
        std::int32_t MaxRecoverySpeed{DefaultMaxRecoverySpeedRaw};

        /** 恒定物理步长 dt = Numerator / Denominator 秒；用于把去穿透速率折算成每 tick 位移。 */
        Time::TickDelta Delta{};

        /** 参考 up 轴 X，Q0.15；UpX/UpY/UpZ 全 0 时回退到内核约定的 +Z（见 @ref HostConvention.h）。 */
        std::int16_t UpX{0};

        /** 参考 up 轴 Y，Q0.15。 */
        std::int16_t UpY{0};

        /** 参考 up 轴 Z，Q0.15。 */
        std::int16_t UpZ{0};

        std::int16_t Reserved{0};
    };

    static_assert(Math::HasSizeAndAlign<SlideConfig, 36U, 4U>(), "滑动配置必须是 36 字节，按 4 字节对齐");
    static_assert(offsetof(SlideConfig, SkinWidth) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SlideConfig, MaxSlides) == 4U, "字段偏移被冻结");
    static_assert(offsetof(SlideConfig, MaxStepHeight) == 8U, "字段偏移被冻结");
    static_assert(offsetof(SlideConfig, MaxRecoverySpeed) == 12U, "字段偏移被冻结");
    static_assert(offsetof(SlideConfig, Delta) == 16U, "字段偏移被冻结");
    static_assert(offsetof(SlideConfig, UpX) == 28U, "字段偏移被冻结");
    static_assert(offsetof(SlideConfig, UpZ) == 32U, "字段偏移被冻结");
    static_assert(offsetof(SlideConfig, Reserved) == 34U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SlideConfig>(), "滑动配置必须可平凡复制且标准布局");

    /**
     * @brief 一条扫掠命令：宿主请在自己的物理世界里从 @c From 扫到 @c To。
     *
     * 命令不携带形状：形状是宿主 @c ContainmentProxy 的宿主义务，本层只描述轨迹。
     */
    struct SlideCommand
    {
        /** 扫掠起点，1/2^24 m。 */
        RawVector3 From{};

        /** 扫掠终点，1/2^24 m；未命中即走到这里。 */
        RawVector3 To{};

        /** 本 tick 内的扫掠序号，从 0 开始计数。 */
        std::uint32_t SweepIndex{0U};

        /** 本命令覆盖的剩余时间分数，1/2^20。 */
        std::uint32_t RemainingTau{0U};

        /** 命令所处阶段，取值见 @ref SlidePhase。 */
        std::uint8_t Phase{0U};

        std::uint8_t Reserved0{0U};

        /** 显式保留字段：占据 58-59 字节。 */
        std::uint16_t Reserved1{0U};

        /** 显式保留字段：占据 60-63 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved2{0U};
    };

    static_assert(Math::HasSizeAndAlign<SlideCommand, 64U, 8U>(), "扫掠命令必须是 64 字节，按 8 字节对齐");
    static_assert(offsetof(SlideCommand, From) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SlideCommand, To) == 24U, "字段偏移被冻结");
    static_assert(offsetof(SlideCommand, SweepIndex) == 48U, "字段偏移被冻结");
    static_assert(offsetof(SlideCommand, RemainingTau) == 52U, "字段偏移被冻结");
    static_assert(offsetof(SlideCommand, Phase) == 56U, "字段偏移被冻结");
    static_assert(offsetof(SlideCommand, Reserved1) == 58U, "字段偏移被冻结");
    static_assert(offsetof(SlideCommand, Reserved2) == 60U, "字段偏移被冻结");
    static_assert(offsetof(SlideCommand, Reserved2) + sizeof(SlideCommand::Reserved2) == sizeof(SlideCommand),
                  "尾填充必须被 Reserved2 吸收：Reserved2 必须结束在对象末尾");
    static_assert(Math::IsPodContract<SlideCommand>(), "扫掠命令必须可平凡复制且标准布局");

    /**
     * @brief 宿主扫掠结果：无命中即「走到终点」，有命中则给出事件时刻与接触量。
     *
     * @c Normal 指向**离开表面、指向角色**的自由侧（与 @ref Support.h 的接触法线同一约定）；
     * @c Tau 是沿命令轨迹的步内分数（1/2^20，[0, 1]）；@c Penetration > 0 表示已重叠，需要去穿透。
     */
    struct SweepHit
    {
        /** 是否命中；0 = 未命中（走到命令终点）。 */
        std::uint8_t HasHit{0U};

        std::uint8_t Reserved0{0U};

        /** 命中法线 X，Q0.15。 */
        std::int16_t NormalX{0};

        /** 命中法线 Y，Q0.15。 */
        std::int16_t NormalY{0};

        /** 命中法线 Z，Q0.15。 */
        std::int16_t NormalZ{0};

        /** 显式保留字段：占据 8-11 字节，吸收把 Tau 对齐到偏移 12 所需的隐式填充。 */
        std::int32_t Reserved1{0};

        /** 命中处的步内分数 τ，1/2^20；未命中时忽略。 */
        std::uint32_t Tau{0U};

        /** 命中处的穿透深度，1/2^24 m；> 0 触发有界去穿透。 */
        std::int32_t Penetration{0};

        std::int32_t Reserved2{0};

        /** 命中点（世界坐标），1/2^24 m；诊断 / 回放用，本层的位移由 @c Tau 沿命令轨迹计算。 */
        RawVector3 HitPoint{};
    };

    static_assert(Math::HasSizeAndAlign<SweepHit, 48U, 8U>(), "扫掠命中必须是 48 字节，按 8 字节对齐");
    static_assert(offsetof(SweepHit, HasHit) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SweepHit, NormalX) == 2U, "字段偏移被冻结");
    static_assert(offsetof(SweepHit, Reserved1) == 8U, "字段偏移被冻结");
    static_assert(offsetof(SweepHit, Reserved1) + sizeof(SweepHit::Reserved1) == offsetof(SweepHit, Tau),
                  "Reserved1 必须正好吸收 Tau 之前的隐式填充（8-11）");
    static_assert(offsetof(SweepHit, Tau) == 12U, "字段偏移被冻结");
    static_assert(offsetof(SweepHit, Penetration) == 16U, "字段偏移被冻结");
    static_assert(offsetof(SweepHit, HitPoint) == 24U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SweepHit>(), "扫掠命中必须可平凡复制且标准布局");

    /** 位移账本的一条记录：一次宿主扫掠的请求、施加、裁剪与接触量。 */
    struct SlideLedgerEntry
    {
        /** 本条命令的请求位移（命令终点 − 起点），1/2^24 m。 */
        RawVector3 Requested{};

        /** 本条命令实际施加的位移，1/2^24 m。 */
        RawVector3 Applied{};

        /** 命中法线 X，Q0.15；未命中为 0。 */
        std::int16_t NormalX{0};

        /** 命中法线 Y，Q0.15。 */
        std::int16_t NormalY{0};

        /** 命中法线 Z，Q0.15。 */
        std::int16_t NormalZ{0};

        std::int16_t Reserved0{0};

        /** 命中处的步内分数 τ，1/2^20；未命中填 @ref FullTauRaw。 */
        std::uint32_t Tau{0U};

        /** 本条记录的标志位，取值见 @ref SlideFlag。 */
        std::uint32_t Flags{0U};

        /** 本条命令被接触平面裁剪掉的位移量（非负），1/2^24 m。 */
        std::int64_t Clipped{0};

        /** 本条命令施加的去穿透位移量（非负），1/2^24 m。 */
        std::int64_t Recovered{0};
    };

    static_assert(Math::HasSizeAndAlign<SlideLedgerEntry, 80U, 8U>(), "账本条目必须是 80 字节，按 8 字节对齐");
    static_assert(offsetof(SlideLedgerEntry, Requested) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SlideLedgerEntry, Applied) == 24U, "字段偏移被冻结");
    static_assert(offsetof(SlideLedgerEntry, NormalX) == 48U, "字段偏移被冻结");
    static_assert(offsetof(SlideLedgerEntry, Tau) == 56U, "字段偏移被冻结");
    static_assert(offsetof(SlideLedgerEntry, Flags) == 60U, "字段偏移被冻结");
    static_assert(offsetof(SlideLedgerEntry, Clipped) == 64U, "字段偏移被冻结");
    static_assert(offsetof(SlideLedgerEntry, Recovered) == 72U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SlideLedgerEntry>(), "账本条目必须可平凡复制且标准布局");

    /**
     * @brief 位移账本：逐次滑动记录 + 汇总。
     *
     * 汇总口径：@c RequestedMagnitude 是**本次滑动请求的初始位移模长**；@c AppliedMagnitude 是**结束时的
     * 净位移模长**；@c ClippedMagnitude 是各次投影裁剪与超限残留之和；@c RecoveredMagnitude 是去穿透总量。
     */
    struct DisplacementLedger
    {
        /** 逐条记录；前 @c EntryCount 条有效。 */
        SlideLedgerEntry Entries[SlideLedgerCapacity]{};

        /** 有效条目数，取值 [0, @ref SlideLedgerCapacity]。 */
        std::uint32_t EntryCount{0U};

        /** 实际宿主扫掠次数（A-2 计数），恒等于 @ref SlideResult::SweepCount。 */
        std::uint32_t SweepCount{0U};

        /** 总请求位移模长，1/2^24 m。 */
        std::int64_t RequestedMagnitude{0};

        /** 总施加净位移模长，1/2^24 m。 */
        std::int64_t AppliedMagnitude{0};

        /** 被裁剪位移总量，1/2^24 m。 */
        std::int64_t ClippedMagnitude{0};

        /** 去穿透位移总量，1/2^24 m。 */
        std::int64_t RecoveredMagnitude{0};

        /** 汇总标志位，取值见 @ref SlideFlag。 */
        std::uint32_t Flags{0U};

        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<DisplacementLedger, 768U, 8U>(), "位移账本必须是 768 字节，按 8 字节对齐");
    static_assert(offsetof(DisplacementLedger, EntryCount) == 720U, "字段偏移被冻结");
    static_assert(offsetof(DisplacementLedger, SweepCount) == 724U, "字段偏移被冻结");
    static_assert(offsetof(DisplacementLedger, RequestedMagnitude) == 728U, "字段偏移被冻结");
    static_assert(offsetof(DisplacementLedger, AppliedMagnitude) == 736U, "字段偏移被冻结");
    static_assert(offsetof(DisplacementLedger, ClippedMagnitude) == 744U, "字段偏移被冻结");
    static_assert(offsetof(DisplacementLedger, RecoveredMagnitude) == 752U, "字段偏移被冻结");
    static_assert(offsetof(DisplacementLedger, Flags) == 760U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<DisplacementLedger>(), "位移账本必须可平凡复制且标准布局");

    /**
     * @brief 滑动状态机的**纯函数状态**：值成员、无指针、无外部世界。
     *
     * 生命周期：本 tick 起始由 @ref MakeSlideState 构造，每次宿主扫掠后交给 @ref ContinueSlide 推进，直到
     * @ref SlideResult::Done。跨 tick 的持久状态只有宿主的 @c CanonicalState；本状态不写回任何全局量。
     */
    struct SlideState
    {
        /** 配置副本；@ref ContinueSlide 从它取皮肤、上限、台阶与去穿透速率。 */
        SlideConfig Config{};

        /** 显式保留字段：占据 36-39 字节，吸收把 Start 对齐到偏移 40 所需的隐式填充。 */
        std::uint32_t Reserved2{0U};

        /** 本 tick 起始位置（净位移的基准），1/2^24 m。 */
        RawVector3 Start{};

        /** 当前位置，1/2^24 m。 */
        RawVector3 Position{};

        /** 尚未施加的位移，1/2^24 m。 */
        RawVector3 Remaining{};

        /** 台阶抬升前的位置（重试失败时回退目标），1/2^24 m。 */
        RawVector3 PreStepPosition{};

        /** 归一化后的 up 轴，Q0.15；恒为非零。 */
        RawVector3 Up{};

        /** 触发台阶尝试的那次命中，供重试失败后按原命中滑走。 */
        SweepHit PendingHit{};

        /** 本 tick 的去穿透位移预算，1/2^24 m（= MaxRecoverySpeed·dt）。 */
        std::int64_t RecoveryBudget{0};

        DisplacementLedger Ledger{};

        /** 剩余时间分数，1/2^20。 */
        std::uint32_t RemainingTau{0U};

        /** 已消费的宿主扫掠次数。 */
        std::uint32_t SweepCount{0U};

        /** 当前阶段，取值见 @ref SlidePhase。 */
        std::uint8_t Phase{0U};

        /** 本 tick 是否已尝试过台阶抬升（最多一次）。 */
        std::uint8_t StepAttempted{0U};

        std::uint16_t Reserved0{0U};

        /** 诊断标志位，取值见 @ref SlideFlag。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段：占据 1000-1007 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint64_t Reserved1{0U};
    };

    static_assert(Math::HasSizeAndAlign<SlideState, 1008U, 8U>(), "滑动状态必须是 1008 字节，按 8 字节对齐");
    static_assert(offsetof(SlideState, Config) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Reserved2) == 36U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Start) == 40U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Position) == 64U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Remaining) == 88U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, PreStepPosition) == 112U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Up) == 136U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, PendingHit) == 160U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, RecoveryBudget) == 208U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Ledger) == 216U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, RemainingTau) == 984U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, SweepCount) == 988U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Phase) == 992U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, StepAttempted) == 993U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Flags) == 996U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Reserved1) == 1000U, "字段偏移被冻结");
    static_assert(offsetof(SlideState, Reserved1) + sizeof(SlideState::Reserved1) == sizeof(SlideState),
                  "尾填充必须被 Reserved1 吸收：Reserved1 必须结束在对象末尾");
    static_assert(Math::IsPodContract<SlideState>(), "滑动状态必须可平凡复制且标准布局");

    /**
     * @brief 一次 @ref ContinueSlide 的结果：要么结束（@c Done = 1），要么给出下一条扫掠命令。
     *
     * @c Displacement 是本 tick 到目前为止的净位移（= @c Position − @c Start）；@c Unapplied 是超限或退化
     * 法线时被放弃的剩余位移（已计入账本的裁剪量）。
     */
    struct SlideResult
    {
        /** 当前（或最终）位置，1/2^24 m。 */
        RawVector3 Position{};

        /** 净位移 = Position − Start，1/2^24 m。 */
        RawVector3 Displacement{};

        /** 被放弃的剩余位移（超限 / 退化法线），1/2^24 m；正常结束时为零向量。 */
        RawVector3 Unapplied{};

        /** 下一条扫掠命令；仅当 @c Done == 0 时有效。 */
        SlideCommand Next{};

        /** 已消费的宿主扫掠次数。 */
        std::uint32_t SweepCount{0U};

        /** 诊断标志位，取值见 @ref SlideFlag。 */
        std::uint32_t Flags{0U};

        /** 1 表示本 tick 滑动已结束；0 表示必须执行 @c Next 并再次调用 @ref ContinueSlide。 */
        std::uint8_t Done{0U};

        std::uint8_t Reserved0{0U};

        /** 显式保留字段：占据 146-147 字节。 */
        std::uint16_t Reserved1{0U};

        /** 显式保留字段：占据 148-151 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved2{0U};
    };

    static_assert(Math::HasSizeAndAlign<SlideResult, 152U, 8U>(), "滑动结果必须是 152 字节，按 8 字节对齐");
    static_assert(offsetof(SlideResult, Position) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Displacement) == 24U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Unapplied) == 48U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Next) == 72U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, SweepCount) == 136U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Flags) == 140U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Done) == 144U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Reserved0) == 145U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Reserved1) == 146U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Reserved2) == 148U, "字段偏移被冻结");
    static_assert(offsetof(SlideResult, Reserved2) + sizeof(SlideResult::Reserved2) == sizeof(SlideResult),
                  "尾填充必须被 Reserved2 吸收：Reserved2 必须结束在对象末尾");
    static_assert(Math::IsPodContract<SlideResult>(), "滑动结果必须可平凡复制且标准布局");

    /**
     * @brief 传送事件。
     *
     * 位置是 1/2^24 m（宿主查询刻度）；内核在 @ref ApplyTeleport 里换算到规范化位置量子（1/4096 m）。
     *
     * @note 内核禁止几何依赖，终点校验结论由宿主预先查询并写入本事件；@ref TeleportEndpoint::Clamped 时
     *       直接采用宿主给出的 @c ClampedTo，不再二次插值。
     */
    struct TeleportEvent
    {
        /** 事件发生的提交 tick。 */
        std::uint64_t Tick{0U};

        /** 事件声明的起点，1/2^24 m；仅用于 @c FromMismatch 诊断，不参与置位。 */
        RawVector3 From{};

        /** 期望终点，1/2^24 m。 */
        RawVector3 To{};

        /** 宿主给出的重钳制终点，1/2^24 m；仅当 @c Endpoint == Clamped 时使用。 */
        RawVector3 ClampedTo{};

        /** 速度策略，取值见 @ref TeleportSpeedPolicy。 */
        std::uint32_t SpeedPolicy{0U};

        /** 传送起因，取值见 @ref TeleportCause。 */
        std::uint32_t Cause{0U};

        /** 终点校验结论，取值见 @ref TeleportEndpoint。 */
        std::uint8_t Endpoint{0U};

        std::uint8_t Reserved0{0U};

        /** 显式保留字段：占据 90-91 字节。 */
        std::uint16_t Reserved1{0U};

        /** 显式保留字段：占据 92-95 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved2{0U};
    };

    static_assert(Math::HasSizeAndAlign<TeleportEvent, 96U, 8U>(), "传送事件必须是 96 字节，按 8 字节对齐");
    static_assert(offsetof(TeleportEvent, Tick) == 0U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, From) == 8U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, To) == 32U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, ClampedTo) == 56U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, SpeedPolicy) == 80U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, Cause) == 84U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, Endpoint) == 88U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, Reserved2) == 92U, "字段偏移被冻结");
    static_assert(offsetof(TeleportEvent, Reserved2) + sizeof(TeleportEvent::Reserved2) == sizeof(TeleportEvent),
                  "尾填充必须被 Reserved2 吸收：Reserved2 必须结束在对象末尾");
    static_assert(Math::IsPodContract<TeleportEvent>(), "传送事件必须可平凡复制且标准布局");

    /** 传送的解算结果：新状态 + 诊断标志。 */
    struct TeleportResult
    {
        /** 解算后的规范化状态；拒绝时与输入逐位相同。 */
        Physics::CanonicalState State{};

        /** 诊断标志位，取值见 @ref TeleportFlag。 */
        std::uint32_t Flags{0U};

        /** 1 表示状态被修改（@c Applied 或 @c SpeedReset）。 */
        std::uint8_t Applied{0U};

        std::uint8_t Reserved0{0U};

        std::uint16_t Reserved1{0U};
    };

    static_assert(Math::HasSizeAndAlign<TeleportResult, 56U, 8U>(), "传送结果必须是 56 字节，按 8 字节对齐");
    static_assert(offsetof(TeleportResult, State) == 0U, "字段偏移被冻结");
    static_assert(offsetof(TeleportResult, Flags) == 48U, "字段偏移被冻结");
    static_assert(offsetof(TeleportResult, Applied) == 52U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<TeleportResult>(), "传送结果必须可平凡复制且标准布局");

    /**
     * @brief 装配滑动配置：皮肤 / 台阶 / 去穿透速率复用 @ref SupportPolicy，迭代上限默认 4。
     *
     * @param InDelta 恒定物理步长；去穿透预算按 @c MaxRecoverySpeed·Delta 折算。宿主必须传自己的
     *                步长：默认取 1/60 s，非 60 Hz 的宿主沿用默认值会让每 tick 的修正量差一倍。
     */
    [[nodiscard]] SlideConfig MakeSlideConfigFromSupportPolicy(const SupportPolicy& InPolicy,
                                                               const Time::TickDelta& InDelta = Time::TickDelta{
                                                                   1U, 60U, 0U}) noexcept;

    /**
     * @brief 初始化本 tick 的滑动状态机。
     *
     * @return 初始状态；@c MaxSlides == 0 或位移为零时直接进入 Done 并把全部位移记入裁剪量。
     */
    [[nodiscard]] SlideState MakeSlideState(const SlideConfig& InConfig,
                                            const RawVector3& InStartPosition,
                                            const RawVector3& InDesiredDisplacement) noexcept;

    /**
     * @brief 取当前状态应发出的扫掠命令；状态已结束时返回零长度命令。
     */
    [[nodiscard]] SlideCommand GetNextSlideCommand(const SlideState& InState) noexcept;

    /**
     * @brief 计算第一条扫掠命令；等价于 @ref MakeSlideState 后取 @ref GetNextSlideCommand。
     */
    [[nodiscard]] SlideCommand BeginSlide(const SlideConfig& InConfig,
                                          const RawVector3& InStartPosition,
                                          const RawVector3& InDesiredDisplacement) noexcept;

    /**
     * @brief 状态是否已结束（不再产生命令）。
     */
    [[nodiscard]] bool IsSlideDone(const SlideState& InState) noexcept;

    /**
     * @brief 用一次宿主扫掠结果推进状态机；纯整数、无异常、确定性。
     *
     * 函数就地更新 @p InOutState（累加账本、推进位置、消耗扫掠计数），并返回「下一条命令」或「已结束」。
     * 状态已结束时幂等：不再改动账本，直接返回 Done。
     *
     * @pre @p InOutState 由 @ref MakeSlideState 构造；否则按当前字段推进，不越界、不 UB。
     */
    [[nodiscard]] SlideResult ContinueSlide(SlideState& InOutState, const SweepHit& InHit) noexcept;

    /**
     * @brief 解算一次传送：置位 + 终点校验结论 + 重钳制选择 + 速度策略。
     *
     * 纯函数；不读世界、不做几何查询。终点是否可通行由宿主在 @ref TeleportEvent::Endpoint 中给出。
     */
    [[nodiscard]] TeleportResult ResolveTeleport(const Physics::CanonicalState& InState,
                                                 const TeleportEvent& InEvent) noexcept;

    /**
     * @brief @ref ResolveTeleport 的状态视图。
     *
     * @return 传送后的规范化状态；终点不可达时原样返回。
     */
    [[nodiscard]] Physics::CanonicalState ApplyTeleport(const Physics::CanonicalState& InState,
                                                        const TeleportEvent& InEvent) noexcept;
}  // namespace Cbl::Kernel::Contacts
