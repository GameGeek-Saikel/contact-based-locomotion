// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ComponentContract.h
 * @brief 组件契约：编号、访问位掩码与契约表。
 *
 * 内核不实现 ECS，只定义跨引擎稳定的组件编号与字节布局；编号只能追加，不能改写或重排——它是回放文件与宿主映射表的身份依据。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Core/Drive/Energy.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Locomotion/Facing.h>
#include <Cbl/Core/Locomotion/InputSnapshot.h>
#include <Cbl/Core/Locomotion/Intent.h>
#include <Cbl/Core/Physics/CanonicalState.h>

namespace Cbl::Kernel::Ecs
{
    namespace Drive = Cbl::Kernel::Drive;

    enum class ComponentId : std::uint16_t
    {
        None = 0,

        CanonicalState = 1,

        InputSnapshot = 2,

        /** 归并之后的运动意图（@ref Locomotion::MotionIntent）。 */
        Intent = 3,

        /** 提交的驱动指令（@ref Drive::Directive）。 */
        DriveDirective = 4,

        /** 逐肢体植物集合（@ref Drive::PlantSet）。 */
        DrivePlantSet = 5,

        /** 过渡刹车记忆（@ref Drive::DriveMemory）。 */
        DriveMemory = 6,

        /** 计入账的朝向通道（@ref Locomotion::FacingState）。 */
        FacingState = 7,

        /** 十二行能量账本（@ref Drive::EnergyLedger）。 */
        DriveEnergyLedger = 8,

        /** 一 tick 的驱动结果（@ref Drive::StepResult）。 */
        DriveStepResult = 9,

        /** 哨兵：合法编号必须小于它。 */
        Count = 10,
    };

    using AccessMask = std::uint64_t;

    /** 组件编号必须落在它之内，否则无法表达访问集合。 */
    inline constexpr std::uint16_t AccessMaskBits{64U};

    static_assert(static_cast<std::uint16_t>(ComponentId::Count) <= AccessMaskBits,
                  "组件编号数超过访问掩码位宽：新增编号前必须先加宽 AccessMask");

    /** @return 编号越出掩码宽度时返回 0（移动这么多位是未定义行为）。 */
    [[nodiscard]] constexpr AccessMask ToAccessBit(ComponentId InComponent) noexcept
    {
        const auto index{static_cast<std::uint16_t>(InComponent)};
        if (index >= AccessMaskBits)
        {
            return 0U;
        }
        return static_cast<AccessMask>(1) << index;
    }

    [[nodiscard]] constexpr AccessMask CombineAccess(AccessMask InLhs, AccessMask InRhs) noexcept
    {
        return InLhs | InRhs;
    }

    struct ComponentSchema
    {
        ComponentId Id{ComponentId::None};

        /** 与类型名一致。 */
        const char* Name{""};

        std::uint32_t SizeBytes{0U};

        std::uint32_t AlignBytes{0U};

        /** 快照、回放与整块搬运的前提。 */
        bool TriviallyCopyable{false};

        /** 按字段序序列化的前提。 */
        bool StandardLayout{false};

        /** 跨平台逐位一致。 */
        bool CanonicalSerializable{false};

        const char* Unit{""};
    };

    /** 顺序与 ComponentId 一致。 */
    inline constexpr std::array<ComponentSchema, 9U> ComponentSchemas{{
        ComponentSchema{ComponentId::CanonicalState,
                        "CanonicalState",
                        static_cast<std::uint32_t>(sizeof(Physics::CanonicalState)),
                        static_cast<std::uint32_t>(alignof(Physics::CanonicalState)),
                        std::is_trivially_copyable_v<Physics::CanonicalState>,
                        std::is_standard_layout_v<Physics::CanonicalState>,
                        true,
                        "位置 1/4096 m，速率 1/65536 m/s，方向 Q0.15，角速度 1/65536 rad/s，质量 1 g"},
        ComponentSchema{ComponentId::InputSnapshot,
                        "InputSnapshot",
                        static_cast<std::uint32_t>(sizeof(Locomotion::InputSnapshot)),
                        static_cast<std::uint32_t>(alignof(Locomotion::InputSnapshot)),
                        std::is_trivially_copyable_v<Locomotion::InputSnapshot>,
                        std::is_standard_layout_v<Locomotion::InputSnapshot>,
                        true,
                        "归一化轴 [-1,1]，视角偏航 int16，按键位掩码"},
        ComponentSchema{ComponentId::Intent,
                        "MotionIntent",
                        static_cast<std::uint32_t>(sizeof(Locomotion::MotionIntent)),
                        static_cast<std::uint32_t>(alignof(Locomotion::MotionIntent)),
                        std::is_trivially_copyable_v<Locomotion::MotionIntent>,
                        std::is_standard_layout_v<Locomotion::MotionIntent>,
                        true,
                        "意图方向 Q0.15，档位幅度 [0,1]，转向请求 [-1,1]"},
        ComponentSchema{ComponentId::DriveDirective,
                        "DriveDirective",
                        static_cast<std::uint32_t>(sizeof(Drive::Directive)),
                        static_cast<std::uint32_t>(alignof(Drive::Directive)),
                        std::is_trivially_copyable_v<Drive::Directive>,
                        std::is_standard_layout_v<Drive::Directive>,
                        true,
                        "active animation ids, Q16 weights, per-limb contact indices and release ticks"},
        ComponentSchema{ComponentId::DrivePlantSet,
                        "DrivePlantSet",
                        static_cast<std::uint32_t>(sizeof(Drive::PlantSet)),
                        static_cast<std::uint32_t>(alignof(Drive::PlantSet)),
                        std::is_trivially_copyable_v<Drive::PlantSet>,
                        std::is_standard_layout_v<Drive::PlantSet>,
                        true,
                        "per-limb plant: contact index, remaining and delivered impulse vector, flags"},
        ComponentSchema{ComponentId::DriveMemory,
                        "DriveMemory",
                        static_cast<std::uint32_t>(sizeof(Drive::DriveMemory)),
                        static_cast<std::uint32_t>(alignof(Drive::DriveMemory)),
                        std::is_trivially_copyable_v<Drive::DriveMemory>,
                        std::is_standard_layout_v<Drive::DriveMemory>,
                        true,
                        "transition-brake memory: previous intent, movement held, primed"},
        ComponentSchema{ComponentId::FacingState,
                        "FacingState",
                        static_cast<std::uint32_t>(sizeof(Locomotion::FacingState)),
                        static_cast<std::uint32_t>(alignof(Locomotion::FacingState)),
                        std::is_trivially_copyable_v<Locomotion::FacingState>,
                        std::is_standard_layout_v<Locomotion::FacingState>,
                        true,
                        "朝向角 rad 与角速度 rad/s，角动量账本"},
        ComponentSchema{ComponentId::DriveEnergyLedger,
                        "DriveEnergyLedger",
                        static_cast<std::uint32_t>(sizeof(Drive::EnergyLedger)),
                        static_cast<std::uint32_t>(alignof(Drive::EnergyLedger)),
                        std::is_trivially_copyable_v<Drive::EnergyLedger>,
                        std::is_standard_layout_v<Drive::EnergyLedger>,
                        true,
                        "twelve work rows and the closure flags, integer quanta"},
        ComponentSchema{ComponentId::DriveStepResult,
                        "DriveStepResult",
                        static_cast<std::uint32_t>(sizeof(Drive::StepResult)),
                        static_cast<std::uint32_t>(alignof(Drive::StepResult)),
                        std::is_trivially_copyable_v<Drive::StepResult>,
                        std::is_standard_layout_v<Drive::StepResult>,
                        true,
                        "fixed step, plants, resolved limbs, facing, ledger, and flags"},
    }};

    /** 条目数应为 Count − 1：只加编号不加条目，校验函数会静默放行一个没有布局声明的组件。 */
    static_assert(ComponentSchemas.size() == static_cast<std::size_t>(ComponentId::Count) - 1U,
                  "组件契约表必须为每个非 None 的组件编号登记一条");

    enum class ComponentSchemaError : std::uint32_t
    {
        /** 通过。 */
        None = 0,

        /** 编号越界或为哨兵值。 */
        InvalidId = 1,

        /** 编号重复。 */
        DuplicateId = 2,

        /** 组件不可平凡复制。 */
        NotTriviallyCopyable = 3,

        /** 组件不是标准布局。 */
        NotStandardLayout = 4,

        /** 大小为 0。 */
        EmptyLayout = 5,
    };

    /** @return 不存在（含 0 与哨兵）时返回空指针。 */
    [[nodiscard]] const ComponentSchema* FindComponentSchema(ComponentId InId) noexcept;

    [[nodiscard]] ComponentSchemaError ValidateComponentSchemas() noexcept;
}  // namespace Cbl::Kernel::Ecs
