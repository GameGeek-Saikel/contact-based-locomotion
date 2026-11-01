// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Coupling.h
 * @brief 协同层（\c AnimationCoupling，规范 §2.1 / §13.3 / §13.7）：上行量的**量化快照 + 1 帧闩锁**
 *        与**姿态偏移账**。
 *
 * 边界（规范 §2.1 的"它负责 / 它不负责"表）：
 *   * **负责**：把动画层产出的上行量（§9.13 白名单 = 唯一权威）做量化快照、**延迟 1 帧**交给求解器；
 *     维护姿态偏移账（\c Accumulate / \c Interpolate / \c LockAndConsume / \c LockAndIgnore / \c Release）。
 *   * **不负责**：写 \c MomentumState（**编译期**禁止，§9.13 ②）；决定身体高度；与内环同帧迭代收敛。
 *
 * 本文件只放**契约与纯数据**：姿态求值本身在宿主侧（\c Demo/src/Animation），因为内核不认识骨架资产；
 * 内核只承认"上行量长什么样、什么时候可见"。
 */

#pragma once

#include <Cbl/Math/Detail/PodTraits.h>
#include <Cbl/Math/Scalars.h>

#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    /** 逐通道相位（规范 §13.3 的 \c footPhase[]）：形态中立，人形 / 六足 / 蜈蚣共用同一张表。 */
    enum class FootPhase : std::uint8_t
    {
        None = 0U,

        Swing = 1U,

        Support = 2U,
    };

    /** 上行量通道容量：与规范 §13.3 的 \c MaxProbesPerActor 同口径。 */
    inline constexpr std::uint32_t MaxCouplingChannels{8U};

    /** \ref AnimGaitState 的标志位。 */
    enum class CouplingFlag : std::uint32_t
    {
        None = 0U,

        /** 至少一条通道处于推进相（§4 步骤 5.4b 的锚点集合非空）。 */
        HasPropelAnchor = 1U,

        /** 根骨与代理偏差超过 50°（§13.3：触发原地转身）。 */
        RootBoneDeltaLarge = 2U,
    };

    [[nodiscard]] constexpr bool HasCouplingFlag(std::uint32_t InFlags, CouplingFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 上行量（§9.13 白名单 + §13.3 的 \c AnimGaitState）。
     *
     * 全部字段都是**量化 POD**：位置用 \c PositionScalar（1/4096 m，与位移同一量化域），方向用 Q0.15。
     * 这里**没有**任何 \c MomentumState 字段——协同层对位移状态没有写权限。
     */
    struct AnimGaitState
    {
        std::uint32_t ChannelCount{0U};

        std::uint32_t Flags{0U};

        FootPhase Phases[MaxCouplingChannels]{};

        /** 离线标注的接触相位（曲线索引）。 */
        std::uint8_t ContactChannels[MaxCouplingChannels]{};

        /** 推进相通道的世界锚定位置，\c PositionScalar（1/4096 m）。 */
        Math::PositionScalar AnchorX[MaxCouplingChannels]{};

        Math::PositionScalar AnchorY[MaxCouplingChannels]{};

        Math::PositionScalar AnchorZ[MaxCouplingChannels]{};

        /** 逐通道地面平面：法线 Q0.15 + 平面偏移。 */
        std::int16_t GroundNormalX[MaxCouplingChannels]{};

        std::int16_t GroundNormalY[MaxCouplingChannels]{};

        std::int16_t GroundNormalZ[MaxCouplingChannels]{};

        Math::PositionScalar GroundOffset[MaxCouplingChannels]{};

        /** 着力点世界坐标（与位移同一量化域）。 */
        Math::PositionScalar PlantedPointX{};

        Math::PositionScalar PlantedPointY{};

        Math::PositionScalar PlantedPointZ{};

        /** 根骨与代理偏差（**旋转量**，Q0.15 单位向量）——不是高度通道（§13.3）。 */
        std::int16_t RootBoneDeltaX{0};

        std::int16_t RootBoneDeltaY{0};

        std::int16_t RootBoneDeltaZ{0};

        /** 质心投影的**世界坐标**（与位移同一量化域）；§13.1 的失稳判定用它，不是方向量。 */
        Math::PositionScalar BalanceProjectionX{};

        Math::PositionScalar BalanceProjectionY{};

        Math::PositionScalar BalanceProjectionZ{};

        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<AnimGaitState, 392U, 8U>(), "上行量必须是 392 字节，按 8 字节对齐");
    static_assert(Math::IsPodContract<AnimGaitState>(), "上行量必须可平凡复制且标准布局");

    /** @return \c ChannelCount 是否落在容量内。 */
    [[nodiscard]] constexpr bool IsValidAnimGaitState(const AnimGaitState& InState) noexcept
    {
        return InState.ChannelCount <= MaxCouplingChannels;
    }

    /**
     * @brief **1 帧闩锁**（规范 §2.3 D4 / §13.7）：本 tick 求解器读到的是**上一 tick** 的产出。
     *
     * \c Served 恒为"上一 tick 的 \c Up"；首 tick 没有上一帧，交付全零（求解器看到"无感知量"）。
     */
    struct CouplingLatch
    {
        /** 上一 tick 的产出（本 tick 被消费）。 */
        AnimGaitState Up{};

        /** 本 tick 真正交给求解器的量。 */
        AnimGaitState Served{};

        std::uint8_t Primed{0U};

        std::uint8_t Reserved0{0U};

        std::uint16_t Reserved1{0U};

        std::uint32_t Reserved2{0U};
    };

    static_assert(Math::IsPodContract<CouplingLatch>(), "闩锁必须可平凡复制且标准布局");

    /**
     * @brief 推进 1 帧闩锁并返回本 tick 求解器应当读到的上行量（= 上一 tick 的产出）。
     *
     * 纯函数式的写法：只改 \p InOutLatch，不碰任何位移状态。
     */
    [[nodiscard]] inline const AnimGaitState& CouplingTick(const AnimGaitState& InProduced,
                                                           CouplingLatch& InOutLatch) noexcept
    {
        if (InOutLatch.Primed == 0U)
        {
            InOutLatch.Up = InProduced;
            InOutLatch.Served = AnimGaitState{};
            InOutLatch.Primed = 1U;
            return InOutLatch.Served;
        }
        InOutLatch.Served = InOutLatch.Up;
        InOutLatch.Up = InProduced;
        return InOutLatch.Served;
    }

    /** 三维姿态偏移，单位 m。 */
    struct PoseOffset
    {
        double X{0.0};

        double Y{0.0};

        double Z{0.0};
    };

    /**
     * @brief 姿态偏移账（规范 §2.1）：只输出**姿态偏移**，绝不计入位置来源。
     *
     * 语义：
     *   * \ref Accumulate —— 累加一次偏差（锁定时忽略，姿势被冻结）；
     *   * \ref Interpolate —— 按**半衰期 0.2 s** 衰减待作用量（锁定时不衰减）；
     *   * \ref LockAndConsume —— 冻结并**取出**偏移，同时清零（位置层已消化）；
     *   * \ref LockAndIgnore —— 冻结并取出偏移，**保留**待作用量；
     *   * \ref Release —— 解冻；
     *   * \ref Pending / \ref AccumulatedMeters —— 只读观测。
     */
    class PoseOffsetLedger
    {
    public:
        /** 规范的偏移半衰期，单位 s。 */
        static constexpr double HalfLifeSeconds{0.2};

        void Accumulate(double InX, double InY, double InZ) noexcept;

        void Interpolate(double InDeltaSeconds) noexcept;

        [[nodiscard]] PoseOffset LockAndConsume() noexcept;

        [[nodiscard]] PoseOffset LockAndIgnore() noexcept;

        void Release() noexcept;

        [[nodiscard]] const PoseOffset& Pending() const noexcept;

        [[nodiscard]] bool IsLocked() const noexcept;

        /** 累计接收过的偏移模长（诊断），单位 m。 */
        [[nodiscard]] double AccumulatedMeters() const noexcept;

    private:
        PoseOffset PendingOffset{};

        double TotalAccumulatedMeters{0.0};

        std::uint8_t Locked{0U};
    };
}  // namespace Cbl::Kernel::Coupling
