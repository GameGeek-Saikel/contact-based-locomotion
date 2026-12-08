// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateOps.h
 * @brief 规范化状态的值语义操作。
 *
 * @note 所有函数都是纯函数：输入状态 → 输出状态，不修改外部或全局状态。
 * @note 位置永远不做向下重锁：每个重锁周期会产生 q/2 的单向偏差（10 秒可达毫米量级），
 *       重锁只作用于速率与角速度。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/WorkingState.h>

namespace Cbl::Kernel::Physics
{
    /** 世界坐标速度，单位 m/s；仅用于边界与调试，内核内部不持有浮点状态。 */
    struct VelocityVector
    {
        double X{0.0};
        double Y{0.0};
        double Z{0.0};
    };

    /** 构造规范化状态所需的实数输入。 */
    struct CanonicalStateSpec
    {
        /** 位置 X，单位 m，量子 1/4096 m。 */
        double PositionX{0.0};

        /** 位置 Y，单位 m，量子 1/4096 m。 */
        double PositionY{0.0};

        /** 位置 Z，单位 m，量子 1/4096 m。 */
        double PositionZ{0.0};

        /** 速度，单位 m/s；速率量子 1/65536 m/s，方向量子 Q0.15。 */
        VelocityVector Velocity{};

        /** 质量，单位 kg，量子 1 g。 */
        double MassKilograms{0.0};

        /** 角速度，单位 rad/s，量子 1/65536 rad/s。 */
        double YawRate{0.0};
    };

    /** 向下重锁的输入：工位层（高精度）的速率与角速度，以及当前 tick。 */
    struct RelockInput
    {
        /** 工位层速率，单位 m/s。 */
        double WorkingSpeed{0.0};

        /** 工位层角速度，单位 rad/s。 */
        double WorkingYawRate{0.0};

        /** 当前序号，只在重锁周期边界生效；重锁周期按**物理步**计，不是提交 tick。 */
        std::uint64_t TickIndex{0};
    };

    /**
     * @brief 由实数构造规范化状态。
     *
     * @note 速度退化（模长为 0 或非有限）时方向回退到 +X、速率为 0。
     */
    [[nodiscard]] CanonicalState MakeCanonicalState(const CanonicalStateSpec& InSpec) noexcept;

    /**
     * @brief 只写**速度**（速率 + 方向），位置 / 质量 / 角速度原样保留。
     *
     * 规范 §9.4 的地面投影（工业界 @c snap_to_ground 的另一半：在地面上把速度投到地面切平面）
     * 需要它。走这个入口而不是 @ref MakeCanonicalState：后者会把位置重新量化，实测会让平地
     * 静止高度漂 0.3 mm。
     */
    [[nodiscard]] CanonicalState SetVelocity(const CanonicalState& InState, const VelocityVector& InVelocity) noexcept;

    /**
     * @brief 只写水平速度并清零竖直分量，不缩短输入的水平向量。
     *
     * @ref SetVelocity 把方向量化为 Q0.15 后直接用输入模长作为速率。纯轴向的单位方向无法精确
     * 表示（32767/32768），重建出的向量比输入短约 `|v| / 32768`。地面约束每个 tick 都要清零竖直
     * 速度，若走 @ref SetVelocity，这个缩短会逐 tick 累积成可测的速率衰减。本入口按量化后的方向
     * 长度补偿速率，使 `speed * direction` 在一个速率量子内等于输入的水平向量。
     */
    [[nodiscard]] CanonicalState SetHorizontalVelocity(const CanonicalState& InState,
                                                       const VelocityVector& InVelocity) noexcept;

    [[nodiscard]] VelocityVector GetVelocity(const CanonicalState& InState) noexcept;

    /**
     * @brief 速率限幅，并修复方向退化导致的不一致。
     *
     * @note 速率钳到 [0, InMaxSpeed]；方向为零向量（速度无定义）时速率一并归零，使 v = speed × dir 恒为合法值。
     */
    [[nodiscard]] CanonicalState ClampSpeed(const CanonicalState& InState, double InMaxSpeed) noexcept;

    /**
     * @brief 把方向重新归一化为单位向量（Q0.15）。
     *
     * @note 用整数平方根与整数舍入完成，不依赖浮点，跨平台逐位一致；方向退化为零向量时回退到 +X。
     */
    [[nodiscard]] CanonicalState NormalizeDirection(const CanonicalState& InState) noexcept;

    /**
     * @brief 周期性的向下重锁，只作用于速率与角速度。
     *
     * @note 仅在重锁周期边界生效：速率与角速度改由工位层值向下取整写入，以抵消累积的向上舍入偏置。
     */
    [[nodiscard]] CanonicalState RelockDown(const CanonicalState& InState, const RelockInput& InInput) noexcept;

    /**
     * @brief 方向的整数模长平方，用于不变量检查。
     *
     * @return Q0.15 域的分量平方和；单位方向的理论值约为 2^30。
     */
    [[nodiscard]] std::int64_t GetDirectionLengthSquared(const CanonicalState& InState) noexcept;

    /**
     * @brief 由规范化状态重建工位层并清零全部误差反馈残差。
     *
     * 外部写者（teleport、SetVelocity、网络校正、回滚恢复）改写规范化状态后必须调用它：
     * 误差反馈残差属于被改写的那份状态，保留下来会把过期的速度或位置增量偷偷加回新状态。
     * 内核 Step 的常规路径不调用它，以保留跨 tick 的误差反馈。
     */
    void ResetWorkingState(const CanonicalState& InState, WorkingState& OutWorking) noexcept;
}  // namespace Cbl::Kernel::Physics
