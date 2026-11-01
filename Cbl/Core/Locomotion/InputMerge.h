// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file InputMerge.h
 * @brief 输入归并（规范 §11.1 的 L4）：把一窗原始采样确定性地合并成一个不可变量化快照。
 *
 * 职责边界：采集、去噪与设备归一化（L0–L1）属宿主；本层只做规格 §11.5 的三条实现清单
 * （径向死区、模长归一、相机相对变换由宿主完成）与 §11.7 的「量化在归并时一次完成」。
 *
 * **确定性不变量**：同一窗采样的任意排列产生逐位相同的 @ref InputSnapshot（内部先做固定点整数
 * 累加，再只量化一次）；把同一窗拆成多次调用时，每次调用各自量化，不承诺逐位相同。归并不依赖
 * 时间、累计器或任何跨 tick 状态。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include <Cbl/Core/Locomotion/InputSnapshot.h>

namespace Cbl::Kernel::Locomotion
{
    /** 一条设备采样；轴值为已归一化的 [-1, 1] 实数，蓄力与按键沿用快照的刻度。 */
    struct RawInputSample
    {
        /** 移动轴 X，设备归一化之后、参照系变换之后。 */
        double MoveX{0.0};

        /** 移动轴 Y。 */
        double MoveY{0.0};

        /** 视角偏航增量，量化单位由宿主定义；窗口内求和后饱和到 int16。 */
        double LookYaw{0.0};

        /** 蓄力量，0 或 1（数字按键）与模拟量均可。 */
        double Charge{0.0};

        /** @ref IntentButton 位掩码。 */
        std::uint16_t Buttons{0U};

        /** 显式保留字段：保持 8 字节对齐与整块可比较。 */
        std::uint16_t Reserved{0U};
    };

    /** 归并配置。 */
    struct InputMergeConfig
    {
        /** 径向死区半径，单位与移动轴同刻度（[-1, 1] 域内）。 */
        double RadialDeadZone{0.2};

        /** 蓄力量上限，超出按它归一后再量化。 */
        double MaxCharge{1.0};

        /** 采样率，单位 Hz；仅作诊断记录，不参与归并（采样与提交率解耦）。 */
        std::uint32_t SamplingRateHz{240U};

        /** 状态提交率，单位 tps；仅作诊断记录。 */
        std::uint32_t TicksPerSecond{60U};

        /** 显式保留字段。 */
        std::uint32_t Reserved{0U};
    };

    /** 归并诊断位掩码。 */
    enum class InputMergeFlag : std::uint32_t
    {
        None = 0U,

        /** 窗口为空，输出全零快照。 */
        EmptyWindow = 1U,

        /** 径向死区把移动量置零。 */
        DeadZoneApplied = 2U,

        /** 模长超过 1 并被归一到 1。 */
        MagnitudeClamped = 4U,

        /** 视角偏航增量被 int16 饱和。 */
        LookSaturated = 8U,

        /** 蓄力量被 @ref InputMergeConfig::MaxCharge 截断。 */
        ChargeClamped = 16U,

        /** 死区配置非法（NaN 或负值），按 0 处理。 */
        InvalidDeadZone = 32U,
    };

    [[nodiscard]] constexpr bool HasInputMergeFlag(std::uint32_t InFlags, InputMergeFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** 归并结果：快照本身加上与输入顺序无关的诊断计数。 */
    struct InputMergeResult
    {
        InputSnapshot Snapshot{};

        /** 参与归并的样本数。 */
        std::uint32_t SampleCount{0U};

        /** 归并前的移动轴模长下界与上界（用于定位死区与夹紧），无样本时为 0。 */
        double MinMagnitude{0.0};

        double MaxMagnitude{0.0};

        /** @ref InputMergeFlag 位掩码。 */
        std::uint32_t Flags{0U};
    };

    /**
     * @brief 把一窗原始采样归并成每 tick 一个不可变快照。
     *
     * 规则（与传入顺序无关）：
     * 1. 移动轴在窗口内求和后按模长归一（模长 > 1 时缩放到 1）；
     * 2. 模长 ≤ @ref InputMergeConfig::RadialDeadZone 时移动量置零（径向死区）；
     * 3. 量化只在这里发生一次：移动轴舍入到最近的 [-127, 127]，蓄力到 [0, 255]；
     * 4. 视角偏航增量求和后向零截断并饱和到 int16；
     * 5. 按键按位或累积。
     *
     * @param InSamples 采样数组；为 nullptr 且计数非零时按空窗处理。
     * @param InCount 采样数。
     * @param InConfig 归并配置。
     * @return 归并结果；空窗返回全零快照并置 @ref InputMergeFlag::EmptyWindow。
     */
    [[nodiscard]] InputMergeResult MergeInputSnapshot(const RawInputSample* InSamples,
                                                      std::size_t InCount,
                                                      const InputMergeConfig& InConfig) noexcept;

    /** @return 由快照重建的移动轴 X，[-1, 1]；逐位无损。 */
    [[nodiscard]] double SnapshotMoveX(const InputSnapshot& InSnapshot) noexcept;

    /** @return 由快照重建的移动轴 Y，[-1, 1]；逐位无损。 */
    [[nodiscard]] double SnapshotMoveY(const InputSnapshot& InSnapshot) noexcept;

    /** @return 由快照重建的蓄力量，[0, 1]；逐位无损。 */
    [[nodiscard]] double SnapshotCharge(const InputSnapshot& InSnapshot) noexcept;
}  // namespace Cbl::Kernel::Locomotion
