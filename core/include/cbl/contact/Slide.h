// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Slide.h
 * @brief 包容层 collide-and-slide 状态机（规范 §4 步骤 5.7 / 5.8、§9.1、§9.3；M0-B / B4）。
 *
 * **为什么是状态机而不是回调几何**：内核是纯函数、零几何依赖，扫掠结果必须由**宿主**给出。因此本层把
 * 「从 from 扫到 to」做成一条 @ref SlideCommand（命令），宿主在自己的物理世界里执行扫掠，把
 * @ref SweepHit（命中 / 未命中、法线、步内分数 τ、命中点、穿透）交回来，本层据此推进。内核永远不持有
 * 形状、加速结构或世界指针，也不做任何几何查询；扫掠次数因此可数，直接喂给 §14.1 的 A-2 指标。
 *
 * **事件时刻 τ**：宿主扫掠给出的是**步内分数** τ（1/2^20，定义域 [0, 1]，见 @ref ContactTypes.h）。本层
 * 用它做精确子步位移：命中在 τ 处，则本子步施加 @c Remaining×τ，剩余按 @c (1−τ) 继续。规范 §16.6 的
 * 「步内事件按步首 floor ⇒ 位移误差 ≤ |Δv|·dt」由本层降为**几何精度**（只受 Q0.15 法线与扫掠本身的精度
 * 限制），这是 B4 存在的理由。
 *
 * **无隧穿**：每个子步都只走到 τ 并沿法线留出 @c SkinWidth（规范 §9.3：半径的 10%，0.34 m ⇒ 3.4 cm），
 * 再把剩余位移投影到接触平面。薄墙 + 高速（8 m/s @60 Hz ⇒ 13.3 cm/帧）下宿主给出的 τ 命中会把本帧剩余
 * 位移裁剪掉（记入账本并在结果里置 @c ESlideFlag::Clipped），**绝不静默穿过**。
 *
 * **迭代上限**：@c SlideConfig::MaxSlides（默认 4）是本 tick 允许的**宿主扫掠次数上限**。超限时停止，
 * 把尚未施加的剩余位移记入账本并置 @c ESlideFlag::SlideLimitReached——这是有界失败，不是穿墙。
 *
 * **台阶（45° 硬规则）**：命中法线的**水平分量不小于垂直分量**（相对 @c UpAxis，谓词
 * @c 2·(n·u)² ≤ |n|²·|u|²，等价于坡度 ≤ 45°，无三角函数、无阈值常数）且 @c MaxStepHeight > 0 时，本层沿
 * up 抬升 @c MaxStepHeight 并**重试一次**同向扫掠：重试未命中 ⇒ 抬升成功（置 @c ESlideFlag::StepUp）；
 * 重试仍命中 ⇒ 回退到抬升前位置、按原始命中投影滑走（置 @c ESlideFlag::StepRejected）。更陡的「斜面」
 * （接近地面法线）不满足谓词，直接滑走。**该 45° 上界与 @c SupportPolicy::MaxSlopeCosRaw 无关**：后者判定
 * 「能否站立」，不是「能否抬升」，改策略不会改台阶行为。抬升**每次滑动最多一次**（@c StepAttempted 守卫，
 * 杜绝「抬升—再抬升」循环），且**消耗同一份剩余时间/τ**，不额外白送时间；抬升与重试都**记入位移账本**。
 *
 * **去穿透**：@c SweepHit::Penetration > 0 时，沿命中法线以每 tick 不超过
 * @c MaxRecoverySpeed·dt 的位移修正（dt 取自 @ref SlideConfig::Delta，有理数，不引入浮点），修正量与
 * 剩余量都记入账本。修正**有界**，深穿透（例如 10 cm）在多 tick 内收敛且不超调；不要求分摊到单 tick 内完成。
 *
 * **位移账本** @ref DisplacementLedger：每次扫掠一条 @ref SlideLedgerEntry（请求 / 施加 / 裁剪量 / 法线 /
 * τ / 标志 / 去穿透量），外加汇总（总请求、总施加、被裁剪量、去穿透量、扫掠次数）。@c Ledger.SweepCount
 * 恒等于实际宿主扫掠次数，是 A-2 的可测来源，也是回放的对账依据。
 *
 * **零几何 / 零隐藏状态**：全部类型是 POD（布局由 @c static_assert 冻结），@ref SlideState 是**纯函数状态**：
 * 只有值成员（配置副本、向量、计数器、账本），不含指针、引用或任何外部世界。同一 (state, hit) 序列必然
 * 得到逐位相同的状态，D2 与回放自动成立。
 *
 * **无隐式填充（逐位可比契约）**：所有类型的对齐空洞都由显式 @c Reserved 字段吸收，因此「同一内容 ⇒ 逐位
 * 相同字节」不依赖具体编译器（N10 可回放 / M1 接触日志 / 黄金哈希的口径）。@ref SlideState 的起始空洞由
 * @ref SlideState::Reserved2、尾部空洞由 @ref SlideState::Reserved1 吸收；@ref SweepHit::Reserved1 吸收把
 * @c Tau 对齐到偏移 12 的空洞；@ref SlideCommand / @ref SlideResult / @ref TeleportEvent 的尾空洞同理。
 * `test/contact/PodPaddingTest.cpp` 用 0xCD / 0xAB 垃圾背景的 @c memcmp 枚举守卫这一点。
 *
 * **TeleportEvent（规范 §4 步骤 5.8）**：@ref ApplyTeleport 独立于滑动，纯函数。终点校验所需的几何同样由
 * 宿主完成：事件用 @ref ETeleportEndpoint 携带宿主的校验结论（Clear / Clamped / Blocked）与重钳制终点
 * @c ClampedTo；本层负责置位、选择重钳制终点、拒绝以及 @c speedPolicy 的保持 / 清零。
 *
 * @note 位移与位置都是 1/2^24 m 的定标整数（@ref RawVector3，与 @ref ProbeRequest.h 的查询刻度一致）；
 *       法线 Q0.15；τ 1/2^20；@c MaxRecoverySpeed 为 1/2^24 m/s。与规范 §15.2 的接触刻度同源。
 */

#pragma once

#include <cbl/contact/ContactTypes.h>
#include <cbl/contact/HostConvention.h>
#include <cbl/contact/SupportPolicy.h>
#include <cbl/state/CanonicalState.h>
#include <cbl/time/TickConfig.h>

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Contact
{
    /**
     * 本层允许的最大宿主扫掠次数/tick（账本条目容量的依据）。
     *
     * 规范 §14.2 的「额外扫掠形状（slide / climb 激活时）」按个位数预算，8 足够覆盖「4 次滑动 + 台阶重试」；
     * 更大的 @c SlideConfig::MaxSlides 会被钳到本值并置 @c ESlideFlag::MaxSlidesClamped。
     */
    inline constexpr std::uint32_t MaxSlideIterations{8U};

    /** 账本条目容量：@ref MaxSlideIterations 次扫掠 + 1 条终止残留记录（超限 / 退化法线）。 */
    inline constexpr std::uint32_t SlideLedgerCapacity{MaxSlideIterations + 1U};

    /** τ 的满量程原始值（1.0），即 2^@c TauFractionBits。 */
    inline constexpr std::uint32_t FullTauRaw{1U << TauFractionBits};

    /** Q0.15 的单位长度原始值（int16 装不下，用 int64 做中间量）。 */
    inline constexpr std::int64_t DirectionUnitQ15{32768};

    /** 1/2^24 m 刻度与规范化位置刻度（1/4096 m）之间的比例：2^24 / 2^12。 */
    inline constexpr std::int64_t ContactToPositionDivisor{4096};

    /** 滑动状态机阶段。 */
    enum class ESlidePhase : std::uint8_t
    {
        /** 正常滑动：命令是「从当前位到当前位 + 剩余位移」的扫掠。 */
        Move = 0U,

        /** 台阶重试：已抬升 @c MaxStepHeight，命令是抬升位置上的同向重试扫掠。 */
        StepRetry = 1U,

        /** 已结束：不再产生命令。 */
        Done = 2U,
    };

    /** 滑动诊断标志位掩码；结果与账本共用。 */
    enum class ESlideFlag : std::uint32_t
    {
        /** 无标志。 */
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

    /** @return 标志位 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasSlideFlag(std::uint32_t InFlags, ESlideFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** 传送后的速度策略（规范 §15.1 @c TeleportEvent::speedPolicy）。 */
    enum class ETeleportSpeedPolicy : std::uint32_t
    {
        /** 保持速率与方向不变。 */
        Keep = 0U,

        /** 速率清零并做一次规范化回写（方向重归一化）。 */
        Reset = 1U,
    };

    /** 传送起因（规范 §15.1 @c TeleportEvent::cause）。 */
    enum class ETeleportCause : std::uint32_t
    {
        /** 技能位移。 */
        Skill = 0U,

        /** 脚本 / 剧情。 */
        Script = 1U,

        /** 重生点。 */
        Respawn = 2U,
    };

    /** 终点校验结论：由宿主在自己的物理世界里查询后写入事件。 */
    enum class ETeleportEndpoint : std::uint8_t
    {
        /** 终点无阻挡，直接置位到 @c TeleportEvent::To。 */
        Clear = 0U,

        /** 终点被阻挡且宿主给出了重钳制终点，置位到 @c TeleportEvent::ClampedTo。 */
        Clamped = 1U,

        /** 终点不可达且无法重钳制：本次传送被拒绝，状态不变。 */
        Blocked = 2U,
    };

    /** 传送结果标志位掩码。 */
    enum class ETeleportFlag : std::uint32_t
    {
        /** 无标志。 */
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

    /** @return 标志位 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasTeleportFlag(std::uint32_t InFlags, ETeleportFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 滑动配置：从 @ref SupportPolicy 与物理步长装配，逐角色一份。
     *
     * @warning **对任务字段列表的扩展（已获批准，待规范 §16.6 补写）**：去穿透的每 tick 上界是
     *          @c MaxRecoverySpeed·dt，而 dt 不在任务给出的字段列表里（内核也不允许读挂钟），
     *          因此这里显式加入 @ref Delta。@c Delta 必须是**恒定物理步长**（@c PhysicsConfig::StepsPerSecond
     *          的倒数，默认 1/60 s），**不是提交率 tick 的时长**；否则每 tick 去穿透量会随提交率变化，
     *          破坏 §16.6 的「更新率 / 提交率不改变移动效果」。
     */
    struct SlideConfig
    {
        /** 皮肤厚度，1/2^24 m；命中后沿法线留出的间隙（规范 §9.3：半径的 10%）。 */
        std::int32_t SkinWidth{503316};

        /** 本 tick 允许的宿主扫掠次数上限；默认 4；超过 @ref MaxSlideIterations 会被钳制。 */
        std::uint32_t MaxSlides{4U};

        /** 可抬升的台阶高，1/2^24 m；0 表示关闭台阶。样例：0.3 m ⇒ 5,033,165。 */
        std::uint32_t MaxStepHeight{5033165U};

        /** 去穿透速率上限，1/2^24 m/s；每 tick 修正量 ≤ @c MaxRecoverySpeed·@c Delta。 */
        std::int32_t MaxRecoverySpeed{67108864};

        /**
         * 恒定物理步长 dt = Numerator / Denominator 秒；用于把去穿透速率折算成每 tick 位移。
         *
         * 必须取物理更新率的倒数（@c StepsPerSecond），**不得**填提交率 tick 的时长。
         */
        Time::TickDelta Delta{};

        /** 参考 up 轴 X，Q0.15；UpX/UpY/UpZ 全 0 时回退到内核约定的 +Z（见 @ref HostConvention.h）。 */
        std::int16_t UpX{0};

        /** 参考 up 轴 Y，Q0.15。 */
        std::int16_t UpY{0};

        /** 参考 up 轴 Z，Q0.15。 */
        std::int16_t UpZ{0};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int16_t Reserved{0};
    };

    /** @note 实测 36 字节、4 字节对齐、无隐式填充。 */
    static_assert(sizeof(SlideConfig) == 36U, "滑动配置必须是 36 字节");
    static_assert(alignof(SlideConfig) == 4U, "滑动配置按 4 字节对齐");
    static_assert(offsetof(SlideConfig, SkinWidth) == 0U, "字段序被冻结：SkinWidth 位于第 0 字节");
    static_assert(offsetof(SlideConfig, MaxSlides) == 4U, "字段序被冻结：MaxSlides 位于第 4 字节");
    static_assert(offsetof(SlideConfig, MaxStepHeight) == 8U, "字段序被冻结：MaxStepHeight 位于第 8 字节");
    static_assert(offsetof(SlideConfig, MaxRecoverySpeed) == 12U, "字段序被冻结：MaxRecoverySpeed 位于第 12 字节");
    static_assert(offsetof(SlideConfig, Delta) == 16U, "字段序被冻结：Delta 位于第 16 字节");
    static_assert(offsetof(SlideConfig, UpX) == 28U, "字段序被冻结：UpX 位于第 28 字节");
    static_assert(offsetof(SlideConfig, UpZ) == 32U, "字段序被冻结：UpZ 位于第 32 字节");
    static_assert(offsetof(SlideConfig, Reserved) == 34U, "字段序被冻结：Reserved 位于第 34 字节");
    static_assert(std::is_trivially_copyable_v<SlideConfig>, "滑动配置必须可平凡复制");
    static_assert(std::is_standard_layout_v<SlideConfig>, "滑动配置必须是标准布局");

    /**
     * @brief 一条扫掠命令：宿主请在自己的物理世界里从 @c From 扫到 @c To。
     *
     * 命令不携带形状：形状是宿主 @c ContainmentProxy 的宿主义务（规范 §9.1 / §15.2），本层只描述轨迹。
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

        /** 命令所处阶段，取值见 @ref ESlidePhase。 */
        std::uint8_t Phase{0U};

        /** 显式保留字段。 */
        std::uint8_t Reserved0{0U};

        /** 显式保留字段：占据 58-59 字节。 */
        std::uint16_t Reserved1{0U};

        /** 显式保留字段：占据 60-63 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved2{0U};
    };

    /** @note 实测 64 字节、8 字节对齐、无隐式填充（尾填充由 @c Reserved2 吸收）。 */
    static_assert(sizeof(SlideCommand) == 64U, "扫掠命令必须是 64 字节");
    static_assert(alignof(SlideCommand) == 8U, "扫掠命令按 8 字节对齐");
    static_assert(offsetof(SlideCommand, From) == 0U, "字段序被冻结：From 位于第 0 字节");
    static_assert(offsetof(SlideCommand, To) == 24U, "字段序被冻结：To 位于第 24 字节");
    static_assert(offsetof(SlideCommand, SweepIndex) == 48U, "字段序被冻结：SweepIndex 位于第 48 字节");
    static_assert(offsetof(SlideCommand, RemainingTau) == 52U, "字段序被冻结：RemainingTau 位于第 52 字节");
    static_assert(offsetof(SlideCommand, Phase) == 56U, "字段序被冻结：Phase 位于第 56 字节");
    static_assert(offsetof(SlideCommand, Reserved1) == 58U, "字段序被冻结：Reserved1 位于第 58 字节");
    static_assert(offsetof(SlideCommand, Reserved2) == 60U, "字段序被冻结：Reserved2 位于第 60 字节");
    static_assert(offsetof(SlideCommand, Reserved2) + sizeof(SlideCommand::Reserved2) == sizeof(SlideCommand),
                  "尾填充必须被 Reserved2 吸收：Reserved2 必须结束在对象末尾");
    static_assert(std::is_trivially_copyable_v<SlideCommand>, "扫掠命令必须可平凡复制");
    static_assert(std::is_standard_layout_v<SlideCommand>, "扫掠命令必须是标准布局");

    /**
     * @brief 宿主扫掠结果：无命中即「走到终点」，有命中则给出事件时刻与接触量。
     *
     * @c Normal 指向**离开表面、指向角色**的自由侧（与 @ref SupportFrame.h 的接触法线同一约定）；
     * @c Tau 是沿命令轨迹的步内分数（1/2^20，[0, 1]）；@c Penetration > 0 表示已重叠，需要去穿透。
     */
    struct SweepHit
    {
        /** 是否命中；0 = 未命中（走到命令终点）。 */
        std::uint8_t HasHit{0U};

        /** 显式保留字段。 */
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

        /** 显式保留字段：避免隐式尾填充。 */
        std::int32_t Reserved2{0};

        /** 命中点（世界坐标），1/2^24 m；诊断 / 回放用，本层的位移由 @c Tau 沿命令轨迹计算。 */
        RawVector3 HitPoint{};
    };

    /** @note 实测 48 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(SweepHit) == 48U, "扫掠命中必须是 48 字节");
    static_assert(alignof(SweepHit) == 8U, "扫掠命中按 8 字节对齐");
    static_assert(offsetof(SweepHit, HasHit) == 0U, "字段序被冻结：HasHit 位于第 0 字节");
    static_assert(offsetof(SweepHit, NormalX) == 2U, "字段序被冻结：NormalX 位于第 2 字节");
    static_assert(offsetof(SweepHit, Reserved1) == 8U, "字段序被冻结：Reserved1 位于第 8 字节");
    static_assert(offsetof(SweepHit, Reserved1) + sizeof(SweepHit::Reserved1) == offsetof(SweepHit, Tau),
                  "Reserved1 必须正好吸收 Tau 之前的隐式填充（8-11）");
    static_assert(offsetof(SweepHit, Tau) == 12U, "字段序被冻结：Tau 位于第 12 字节");
    static_assert(offsetof(SweepHit, Penetration) == 16U, "字段序被冻结：Penetration 位于第 16 字节");
    static_assert(offsetof(SweepHit, HitPoint) == 24U, "字段序被冻结：HitPoint 位于第 24 字节");
    static_assert(std::is_trivially_copyable_v<SweepHit>, "扫掠命中必须可平凡复制");
    static_assert(std::is_standard_layout_v<SweepHit>, "扫掠命中必须是标准布局");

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

        /** 显式保留字段。 */
        std::int16_t Reserved0{0};

        /** 命中处的步内分数 τ，1/2^20；未命中填 @ref FullTauRaw。 */
        std::uint32_t Tau{0U};

        /** 本条记录的标志位，取值见 @ref ESlideFlag。 */
        std::uint32_t Flags{0U};

        /** 本条命令被接触平面裁剪掉的位移量（非负），1/2^24 m。 */
        std::int64_t Clipped{0};

        /** 本条命令施加的去穿透位移量（非负），1/2^24 m。 */
        std::int64_t Recovered{0};
    };

    /** @note 实测 80 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(SlideLedgerEntry) == 80U, "账本条目必须是 80 字节");
    static_assert(alignof(SlideLedgerEntry) == 8U, "账本条目按 8 字节对齐");
    static_assert(offsetof(SlideLedgerEntry, Requested) == 0U, "字段序被冻结：Requested 位于第 0 字节");
    static_assert(offsetof(SlideLedgerEntry, Applied) == 24U, "字段序被冻结：Applied 位于第 24 字节");
    static_assert(offsetof(SlideLedgerEntry, NormalX) == 48U, "字段序被冻结：NormalX 位于第 48 字节");
    static_assert(offsetof(SlideLedgerEntry, Tau) == 56U, "字段序被冻结：Tau 位于第 56 字节");
    static_assert(offsetof(SlideLedgerEntry, Flags) == 60U, "字段序被冻结：Flags 位于第 60 字节");
    static_assert(offsetof(SlideLedgerEntry, Clipped) == 64U, "字段序被冻结：Clipped 位于第 64 字节");
    static_assert(offsetof(SlideLedgerEntry, Recovered) == 72U, "字段序被冻结：Recovered 位于第 72 字节");
    static_assert(std::is_trivially_copyable_v<SlideLedgerEntry>, "账本条目必须可平凡复制");
    static_assert(std::is_standard_layout_v<SlideLedgerEntry>, "账本条目必须是标准布局");

    /**
     * @brief 位移账本：逐次滑动记录 + 汇总；供 §14.1 A-2、回放对账与诊断。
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

        /** 汇总标志位，取值见 @ref ESlideFlag。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint32_t Reserved{0U};
    };

    /** @note 实测 768 字节、8 字节对齐。 */
    static_assert(sizeof(DisplacementLedger) == 768U, "位移账本必须是 768 字节");
    static_assert(alignof(DisplacementLedger) == 8U, "位移账本按 8 字节对齐");
    static_assert(offsetof(DisplacementLedger, EntryCount) == 720U, "字段序被冻结：EntryCount 位于第 720 字节");
    static_assert(offsetof(DisplacementLedger, SweepCount) == 724U, "字段序被冻结：SweepCount 位于第 724 字节");
    static_assert(offsetof(DisplacementLedger, RequestedMagnitude) == 728U,
                  "字段序被冻结：RequestedMagnitude 位于第 728 字节");
    static_assert(offsetof(DisplacementLedger, AppliedMagnitude) == 736U,
                  "字段序被冻结：AppliedMagnitude 位于第 736 字节");
    static_assert(offsetof(DisplacementLedger, ClippedMagnitude) == 744U,
                  "字段序被冻结：ClippedMagnitude 位于第 744 字节");
    static_assert(offsetof(DisplacementLedger, RecoveredMagnitude) == 752U,
                  "字段序被冻结：RecoveredMagnitude 位于第 752 字节");
    static_assert(offsetof(DisplacementLedger, Flags) == 760U, "字段序被冻结：Flags 位于第 760 字节");
    static_assert(std::is_trivially_copyable_v<DisplacementLedger>, "位移账本必须可平凡复制");
    static_assert(std::is_standard_layout_v<DisplacementLedger>, "位移账本必须是标准布局");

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

        /** 位移账本。 */
        DisplacementLedger Ledger{};

        /** 剩余时间分数，1/2^20。 */
        std::uint32_t RemainingTau{0U};

        /** 已消费的宿主扫掠次数。 */
        std::uint32_t SweepCount{0U};

        /** 当前阶段，取值见 @ref ESlidePhase。 */
        std::uint8_t Phase{0U};

        /** 本 tick 是否已尝试过台阶抬升（最多一次）。 */
        std::uint8_t StepAttempted{0U};

        /** 显式保留字段。 */
        std::uint16_t Reserved0{0U};

        /** 诊断标志位，取值见 @ref ESlideFlag。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段：占据 1000-1007 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint64_t Reserved1{0U};
    };

    /** @note 实测 1008 字节、8 字节对齐、无隐式填充（首尾填充分别由 Reserved2 / Reserved1 吸收）。 */
    static_assert(sizeof(SlideState) == 1008U, "滑动状态必须是 1008 字节");
    static_assert(alignof(SlideState) == 8U, "滑动状态按 8 字节对齐");
    static_assert(offsetof(SlideState, Config) == 0U, "字段序被冻结：Config 位于第 0 字节");
    static_assert(offsetof(SlideState, Reserved2) == 36U, "字段序被冻结：Reserved2 位于第 36 字节");
    static_assert(offsetof(SlideState, Start) == 40U, "字段序被冻结：Start 位于第 40 字节");
    static_assert(offsetof(SlideState, Position) == 64U, "字段序被冻结：Position 位于第 64 字节");
    static_assert(offsetof(SlideState, Remaining) == 88U, "字段序被冻结：Remaining 位于第 88 字节");
    static_assert(offsetof(SlideState, PreStepPosition) == 112U, "字段序被冻结：PreStepPosition 位于第 112 字节");
    static_assert(offsetof(SlideState, Up) == 136U, "字段序被冻结：Up 位于第 136 字节");
    static_assert(offsetof(SlideState, PendingHit) == 160U, "字段序被冻结：PendingHit 位于第 160 字节");
    static_assert(offsetof(SlideState, RecoveryBudget) == 208U, "字段序被冻结：RecoveryBudget 位于第 208 字节");
    static_assert(offsetof(SlideState, Ledger) == 216U, "字段序被冻结：Ledger 位于第 216 字节");
    static_assert(offsetof(SlideState, RemainingTau) == 984U, "字段序被冻结：RemainingTau 位于第 984 字节");
    static_assert(offsetof(SlideState, SweepCount) == 988U, "字段序被冻结：SweepCount 位于第 988 字节");
    static_assert(offsetof(SlideState, Phase) == 992U, "字段序被冻结：Phase 位于第 992 字节");
    static_assert(offsetof(SlideState, StepAttempted) == 993U, "字段序被冻结：StepAttempted 位于第 993 字节");
    static_assert(offsetof(SlideState, Flags) == 996U, "字段序被冻结：Flags 位于第 996 字节");
    static_assert(offsetof(SlideState, Reserved1) == 1000U, "字段序被冻结：Reserved1 位于第 1000 字节");
    static_assert(offsetof(SlideState, Reserved1) + sizeof(SlideState::Reserved1) == sizeof(SlideState),
                  "尾填充必须被 Reserved1 吸收：Reserved1 必须结束在对象末尾");
    static_assert(std::is_trivially_copyable_v<SlideState>, "滑动状态必须可平凡复制");
    static_assert(std::is_standard_layout_v<SlideState>, "滑动状态必须是标准布局");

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

        /** 诊断标志位，取值见 @ref ESlideFlag。 */
        std::uint32_t Flags{0U};

        /** 1 表示本 tick 滑动已结束；0 表示必须执行 @c Next 并再次调用 @ref ContinueSlide。 */
        std::uint8_t Done{0U};

        /** 显式保留字段。 */
        std::uint8_t Reserved0{0U};

        /** 显式保留字段：占据 146-147 字节。 */
        std::uint16_t Reserved1{0U};

        /** 显式保留字段：占据 148-151 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved2{0U};
    };

    /** @note 实测 152 字节、8 字节对齐、无隐式填充（尾填充由 @c Reserved2 吸收）。 */
    static_assert(sizeof(SlideResult) == 152U, "滑动结果必须是 152 字节");
    static_assert(alignof(SlideResult) == 8U, "滑动结果按 8 字节对齐");
    static_assert(offsetof(SlideResult, Position) == 0U, "字段序被冻结：Position 位于第 0 字节");
    static_assert(offsetof(SlideResult, Displacement) == 24U, "字段序被冻结：Displacement 位于第 24 字节");
    static_assert(offsetof(SlideResult, Unapplied) == 48U, "字段序被冻结：Unapplied 位于第 48 字节");
    static_assert(offsetof(SlideResult, Next) == 72U, "字段序被冻结：Next 位于第 72 字节");
    static_assert(offsetof(SlideResult, SweepCount) == 136U, "字段序被冻结：SweepCount 位于第 136 字节");
    static_assert(offsetof(SlideResult, Flags) == 140U, "字段序被冻结：Flags 位于第 140 字节");
    static_assert(offsetof(SlideResult, Done) == 144U, "字段序被冻结：Done 位于第 144 字节");
    static_assert(offsetof(SlideResult, Reserved0) == 145U, "字段序被冻结：Reserved0 位于第 145 字节");
    static_assert(offsetof(SlideResult, Reserved1) == 146U, "字段序被冻结：Reserved1 位于第 146 字节");
    static_assert(offsetof(SlideResult, Reserved2) == 148U, "字段序被冻结：Reserved2 位于第 148 字节");
    static_assert(offsetof(SlideResult, Reserved2) + sizeof(SlideResult::Reserved2) == sizeof(SlideResult),
                  "尾填充必须被 Reserved2 吸收：Reserved2 必须结束在对象末尾");
    static_assert(std::is_trivially_copyable_v<SlideResult>, "滑动结果必须可平凡复制");
    static_assert(std::is_standard_layout_v<SlideResult>, "滑动结果必须是标准布局");

    /**
     * @brief 传送事件（规范 §4 步骤 5.8 / §15.1）。
     *
     * 位置是 1/2^24 m（宿主查询刻度）；内核在 @ref ApplyTeleport 里换算到规范化位置量子（1/4096 m）。
     *
     * @warning **零几何下的终点校验（已获批准，待规范 §16.6 补写）**：规范 §16.4 的接口签名
     *          @c ApplyTeleport(state, TeleportEvent, world) 需要几何世界，而内核禁止几何依赖。
     *          因此终点校验结果由宿主预先查询并写入本事件：@ref ETeleportEndpoint::Clear 直接置位到 @c To，
     *          @ref ETeleportEndpoint::Clamped 置位到宿主给出的 @c ClampedTo（内核不再二次插值），
     *          @ref ETeleportEndpoint::Blocked 拒绝本次传送（保持原状态 + 置标志，供上层重试 / 取消）。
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

        /** 速度策略，取值见 @ref ETeleportSpeedPolicy。 */
        std::uint32_t SpeedPolicy{0U};

        /** 传送起因，取值见 @ref ETeleportCause。 */
        std::uint32_t Cause{0U};

        /** 终点校验结论，取值见 @ref ETeleportEndpoint。 */
        std::uint8_t Endpoint{0U};

        /** 显式保留字段。 */
        std::uint8_t Reserved0{0U};

        /** 显式保留字段：占据 90-91 字节。 */
        std::uint16_t Reserved1{0U};

        /** 显式保留字段：占据 92-95 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved2{0U};
    };

    /** @note 实测 96 字节、8 字节对齐、无隐式填充（尾填充由 @c Reserved2 吸收）。 */
    static_assert(sizeof(TeleportEvent) == 96U, "传送事件必须是 96 字节");
    static_assert(alignof(TeleportEvent) == 8U, "传送事件按 8 字节对齐");
    static_assert(offsetof(TeleportEvent, Tick) == 0U, "字段序被冻结：Tick 位于第 0 字节");
    static_assert(offsetof(TeleportEvent, From) == 8U, "字段序被冻结：From 位于第 8 字节");
    static_assert(offsetof(TeleportEvent, To) == 32U, "字段序被冻结：To 位于第 32 字节");
    static_assert(offsetof(TeleportEvent, ClampedTo) == 56U, "字段序被冻结：ClampedTo 位于第 56 字节");
    static_assert(offsetof(TeleportEvent, SpeedPolicy) == 80U, "字段序被冻结：SpeedPolicy 位于第 80 字节");
    static_assert(offsetof(TeleportEvent, Cause) == 84U, "字段序被冻结：Cause 位于第 84 字节");
    static_assert(offsetof(TeleportEvent, Endpoint) == 88U, "字段序被冻结：Endpoint 位于第 88 字节");
    static_assert(offsetof(TeleportEvent, Reserved2) == 92U, "字段序被冻结：Reserved2 位于第 92 字节");
    static_assert(offsetof(TeleportEvent, Reserved2) + sizeof(TeleportEvent::Reserved2) == sizeof(TeleportEvent),
                  "尾填充必须被 Reserved2 吸收：Reserved2 必须结束在对象末尾");
    static_assert(std::is_trivially_copyable_v<TeleportEvent>, "传送事件必须可平凡复制");
    static_assert(std::is_standard_layout_v<TeleportEvent>, "传送事件必须是标准布局");

    /** 传送的解算结果：新状态 + 诊断标志。 */
    struct TeleportResult
    {
        /** 解算后的规范化状态；拒绝时与输入逐位相同。 */
        State::CanonicalState State{};

        /** 诊断标志位，取值见 @ref ETeleportFlag。 */
        std::uint32_t Flags{0U};

        /** 1 表示状态被修改（@c Applied 或 @c SpeedReset）。 */
        std::uint8_t Applied{0U};

        /** 显式保留字段。 */
        std::uint8_t Reserved0{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint16_t Reserved1{0U};
    };

    /** @note 实测 56 字节、8 字节对齐。 */
    static_assert(sizeof(TeleportResult) == 56U, "传送结果必须是 56 字节");
    static_assert(alignof(TeleportResult) == 8U, "传送结果按 8 字节对齐");
    static_assert(offsetof(TeleportResult, State) == 0U, "字段序被冻结：State 位于第 0 字节");
    static_assert(offsetof(TeleportResult, Flags) == 48U, "字段序被冻结：Flags 位于第 48 字节");
    static_assert(offsetof(TeleportResult, Applied) == 52U, "字段序被冻结：Applied 位于第 52 字节");
    static_assert(std::is_trivially_copyable_v<TeleportResult>, "传送结果必须可平凡复制");
    static_assert(std::is_standard_layout_v<TeleportResult>, "传送结果必须是标准布局");

    /**
     * @brief 装配滑动配置：皮肤 / 台阶 / 去穿透速率直接复用 @ref SupportPolicy，迭代上限默认 4、步长默认 1/60 s。
     *
     * @param InPolicy 支撑策略（§9）。
     * @return 滑动配置。
     */
    [[nodiscard]] SlideConfig MakeSlideConfigFromSupportPolicy(const SupportPolicy& InPolicy) noexcept;

    /**
     * @brief 初始化本 tick 的滑动状态机。
     *
     * @param InConfig 滑动配置。
     * @param InStartPosition 本 tick 起始位置，1/2^24 m。
     * @param InDesiredDisplacement 本 tick 期望位移（来自 @c EffectiveVelocity × dt），1/2^24 m。
     * @return 初始状态；@c MaxSlides == 0 或位移为零时直接进入 Done 并把全部位移记入裁剪量。
     */
    [[nodiscard]] SlideState MakeSlideState(const SlideConfig& InConfig,
                                            const RawVector3& InStartPosition,
                                            const RawVector3& InDesiredDisplacement) noexcept;

    /**
     * @brief 取当前状态应发出的扫掠命令；状态已结束时返回零长度命令。
     *
     * @param InState 滑动状态。
     * @return 扫掠命令。
     */
    [[nodiscard]] SlideCommand GetNextSlideCommand(const SlideState& InState) noexcept;

    /**
     * @brief 计算第一条扫掠命令；与 @ref MakeSlideState + @ref GetNextSlideCommand 结果一致。
     *
     * @param InConfig 滑动配置。
     * @param InStartPosition 本 tick 起始位置，1/2^24 m。
     * @param InDesiredDisplacement 本 tick 期望位移，1/2^24 m。
     * @return 第一条扫掠命令。
     */
    [[nodiscard]] SlideCommand BeginSlide(const SlideConfig& InConfig,
                                          const RawVector3& InStartPosition,
                                          const RawVector3& InDesiredDisplacement) noexcept;

    /** @return 状态是否已结束（不再产生命令）。 */
    [[nodiscard]] bool IsSlideDone(const SlideState& InState) noexcept;

    /**
     * @brief 用一次宿主扫掠结果推进状态机；纯整数、无异常、确定性。
     *
     * 完整流程见文件头注释。函数会就地更新 @p InOutState（累加账本、推进位置、消耗扫掠计数），并返回
     * 「下一条命令」或「已结束」。状态已结束时本函数是幂等的：不再改动账本，直接返回 Done。
     *
     * @param InOutState 滑动状态；由 @ref MakeSlideState 初始化。
     * @param InHit 宿主扫掠结果。
     * @return 结果：@c Done == 1 表示结束，否则必须执行 @c Next 并再次调用。
     * @pre @p InOutState 由 @ref MakeSlideState 构造；否则行为是「按当前字段推进」，不越界、不 UB。
     */
    [[nodiscard]] SlideResult ContinueSlide(SlideState& InOutState, const SweepHit& InHit) noexcept;

    /**
     * @brief 解算一次传送：置位 + 终点校验结论 + 重钳制选择 + 速度策略。
     *
     * 纯函数；不读世界、不做几何查询。终点是否可通行由宿主在 @ref TeleportEvent::Endpoint 中给出。
     *
     * @param InState 传送前的规范化状态。
     * @param InEvent 传送事件。
     * @return 解算结果（新状态 + 标志）。
     */
    [[nodiscard]] TeleportResult ResolveTeleport(const State::CanonicalState& InState,
                                                 const TeleportEvent& InEvent) noexcept;

    /**
     * @brief @ref ResolveTeleport 的状态视图（规范 §4 步骤 5.8 的「置位 + 终点校验 + 重钳制」）。
     *
     * @param InState 传送前的规范化状态。
     * @param InEvent 传送事件。
     * @return 传送后的规范化状态；终点不可达时原样返回。
     */
    [[nodiscard]] State::CanonicalState ApplyTeleport(const State::CanonicalState& InState,
                                                      const TeleportEvent& InEvent) noexcept;
}  // namespace Cbl::Kernel::Contact
