// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateOps.h
 * @brief 规范化状态的值语义操作：构造、速度读取、限速、方向归一化与向下重锁。
 *
 * 所有函数都是纯函数：输入状态 → 输出状态，不持有、不修改外部状态，也不读写全局量
 * （规范 §5.1 A1、§5.2 D1）。
 *
 * @note 位置永远不做向下重锁：位置一旦向下重锁，每个重锁周期都会产生一个单向偏差
 *       （q/2 每周期，10 秒可达毫米量级）。重锁只作用于速率与角速度。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Physics/CanonicalState.h>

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

        /**
         * 当前序号，只在重锁周期边界生效；内核传入的是**物理步**序号
         * （重锁周期按物理步计，不是提交 tick）。
         */
        std::uint64_t TickIndex{0};
    };

    /**
     * @brief 由实数构造规范化状态。
     *
     * 位置按 1/4096 m 量化，速率取速度模长并按 1/65536 m/s 量化，方向取速度方向并
     * 归一化为 Q0.15。速度退化（模长为 0 或非有限）时方向回退到 +X，速率为 0。
     *
     * @param InSpec 位置、速度、质量与角速度。
     * @return 规范化状态。
     */
    [[nodiscard]] CanonicalState MakeCanonicalState(const CanonicalStateSpec& InSpec) noexcept;

    /**
     * @brief 读取世界坐标速度。
     *
     * @param InState 规范化状态。
     * @return 速率 × 方向，单位 m/s。
     */
    [[nodiscard]] VelocityVector GetVelocity(const CanonicalState& InState) noexcept;

    /**
     * @brief 速率限幅，并修复方向退化导致的不一致。
     *
     * 速率被钳到 [0, InMaxSpeed]；若方向向量为零（速度无定义），速率一并归零，
     * 使 v = speed × dir 恒为合法值。
     *
     * @param InState 规范化状态。
     * @param InMaxSpeed 速率上限，单位 m/s。
     * @return 修复后的状态。
     */
    [[nodiscard]] CanonicalState ClampSpeed(const CanonicalState& InState, double InMaxSpeed) noexcept;

    /**
     * @brief 把方向重新归一化为单位向量（Q0.15）。
     *
     * 用整数平方根与整数舍入完成，全程不依赖浮点，保证跨平台逐位一致。
     * 方向退化为零向量时回退到 +X。
     *
     * @param InState 规范化状态。
     * @return 方向已归一化的状态；其他字段不变。
     */
    [[nodiscard]] CanonicalState NormalizeDirection(const CanonicalState& InState) noexcept;

    /**
     * @brief 周期性的向下重锁，只作用于速率与角速度。
     *
     * 仅当 TickIndex 落在重锁周期边界上时生效：速率与角速度改由工位层值向下取整写入，
     * 从而抵消累积的向上舍入偏置；位置不受影响。
     *
     * @param InState 规范化状态。
     * @param InInput 工位层速率与角速度、当前 tick。
     * @return 重锁后的状态；非边界 tick 原样返回。
     */
    [[nodiscard]] CanonicalState RelockDown(const CanonicalState& InState, const RelockInput& InInput) noexcept;

    /**
     * @brief 方向的整数模长平方，用于不变量检查。
     *
     * @param InState 规范化状态。
     * @return Q0.15 域的分量平方和；单位方向的理论值约为 2^30。
     */
    [[nodiscard]] std::int64_t GetDirectionLengthSquared(const CanonicalState& InState) noexcept;
}  // namespace Cbl::Kernel::Physics
