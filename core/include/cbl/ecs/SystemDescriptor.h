// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemDescriptor.h
 * @brief 系统契约：阶段、显式顺序键、读写集合与确定性标记。
 *
 * 执行顺序由 (Stage, OrderKey) 决定，**与注册顺序无关**（规范 §5.2 D4）。
 * 宿主 ECS 用这张表接线：Unity DOTS 映射到 UpdateAfter / job 依赖，Unreal Mass
 * 映射到 processor 顺序与查询读写，Godot 直接按表调用。
 */

#pragma once

#include <cbl/ecs/ComponentId.h>

#include <cstdint>

namespace Cbl::Kernel::Ecs
{
    /** 单帧执行阶段，对应规范 §4 的执行顺序。 */
    enum class EStage : std::uint8_t
    {
        /** 采集与归并：规范化输入快照。 */
        Input = 0,

        /** 意图归并（M0-B）。 */
        Intent = 1,

        /** 权威仲裁（M0-B）。 */
        Authority = 2,

        /** 冲量、预算与积分。 */
        Impulse = 3,

        /** 接触探针与力加总（M0-B）。 */
        Contact = 4,

        /** 动画耦合（M2）。 */
        Animation = 5,

        /** 哨兵。 */
        Count = 6,
    };

    /** 内核系统编号。只允许追加。 */
    enum class ESystemId : std::uint16_t
    {
        /** 空值。 */
        None = 0,

        /** 把一帧的原始输入归并成规范化快照。 */
        MergeInputSnapshot = 1,

        /** 能量预算投影。 */
        ProjectEnergyBudget = 2,

        /** 冲量、介质项与积分推进一个 tick。 */
        IntegrateMomentum = 3,

        /** 周期性的向下重锁（速率与角速度）。 */
        RelockQuantizedState = 4,

        /** 哨兵。 */
        Count = 5,
    };

    /** 单个系统的契约。 */
    struct SystemDescriptor
    {
        /** 系统编号。 */
        ESystemId Id{ESystemId::None};

        /** 系统名（供宿主注册与调试）。 */
        const char* Name{""};

        /** 所属阶段。 */
        EStage Stage{EStage::Input};

        /** 阶段内的显式顺序键；同一阶段内必须唯一。 */
        std::uint32_t OrderKey{0U};

        /** 读取的组件集合。 */
        TAccessMask Reads{0U};

        /** 写入的组件集合。 */
        TAccessMask Writes{0U};

        /** 是否确定性：内核系统必须为 true。 */
        bool bDeterministic{false};
    };
}  // namespace Cbl::Kernel::Ecs
