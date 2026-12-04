// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostConvention.h
 * @brief 宿主坐标约定：带符号轴置换 + 有理尺度，以及精确的定点换算。
 *
 * 内核坐标系恒为左手系、Z 向上（重力沿 −Z）：+X 前、+Y 右、+Z 上。宿主坐标送入前必须完成
 * 轴置换、手性修正与度量换算。
 * 换算全程整数，不引入浮点；除不尽时舍入到最近、半数远离零并饱和到 int64。
 */

#pragma once

#include <cstddef>

#include <Cbl/Math/Detail/PodTraits.h>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace Cbl::Kernel::Contacts
{
    enum class UpAxis : std::uint8_t
    {
        /** Z 轴向上（Unreal、多数 CAD/仿真后端）。 */
        Z = 0,

        /** Y 轴向上（Unity、Godot）。 */
        Y = 1,
    };

    enum class Handedness : std::uint8_t
    {
        /** 宿主是右手系。内核是左手系，因此宿主→内核的 AxisMap 必须是镜像（det = −1）。 */
        Right = 0,

        /** 宿主是左手系。它与内核同手性，因此 AxisMap 必须保手性（det = +1）。 */
        Left = 1,
    };

    struct HostConvention
    {
        /**
         * 带符号轴置换：@c kernel_i = sign(AxisMap[i]) * host_{|AxisMap[i]|−1}。
         * 默认恒等（内核坐标系本身）。
         */
        std::int8_t AxisMap[3]{1, 2, 3};

        /** 声明性 up 轴；校验 AxisMap 的 up 分量是否落到内核 Z。 */
        UpAxis Up{UpAxis::Z};

        /** 声明性手性；校验 AxisMap 的行列式符号。 */
        Handedness Chirality{Handedness::Left};

        /** 尺度分子：1 宿主单位 = Num/Den 米。 */
        std::int32_t ScaleNumerator{1};

        /** 尺度分母：恒为正。 */
        std::int32_t ScaleDenominator{1};
    };

    static_assert(Math::HasSizeAndAlign<HostConvention, 16U, 4U>(),
                  "宿主约定必须是 16 字节（3 + 1 + 1 + 填充 + 2×int32），按 4 字节对齐");
    static_assert(offsetof(HostConvention, AxisMap) == 0U, "字段偏移被冻结");
    static_assert(offsetof(HostConvention, Up) == 3U, "字段偏移被冻结");
    static_assert(offsetof(HostConvention, Chirality) == 4U, "字段偏移被冻结");
    static_assert(offsetof(HostConvention, ScaleNumerator) == 8U, "字段偏移被冻结");
    static_assert(offsetof(HostConvention, ScaleDenominator) == 12U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<HostConvention>(), "宿主约定必须可平凡复制且标准布局");

    /** 定标三分量；输入输出都是 1/2^24 定标整数。 */
    struct RawVector3
    {
        std::int64_t X{0};

        std::int64_t Y{0};

        std::int64_t Z{0};
    };

    static_assert(Math::HasSizeAndAlign<RawVector3, 24U, 8U>(), "定标三分量必须是 24 字节，按 8 字节对齐");
    static_assert(Math::IsPodContract<RawVector3>(), "定标三分量必须可平凡复制且标准布局");

    enum class HostConventionError : std::uint32_t
    {
        None = 0U,

        /** AxisMap 不是合法带符号置换（分量越界或重复）。 */
        InvalidAxisMap = 1U,

        /** up 轴没有映射到内核 up 轴（Z）。 */
        UpAxisMismatch = 2U,

        /** AxisMap 的行列式符号与声明的 Handedness 不符。 */
        HandednessMismatch = 3U,

        /** 尺度分子或分母非正。 */
        InvalidScale = 4U,
    };

    /** @return 分量幅值（1..3）；越界时返回 0。 */
    [[nodiscard]] constexpr std::int32_t GetAxisMagnitude(std::int8_t InAxis) noexcept
    {
        if (InAxis == 0)
        {
            return 0;
        }
        return InAxis < 0 ? -static_cast<std::int32_t>(InAxis) : static_cast<std::int32_t>(InAxis);
    }

    /**
     * @brief 分量幅值转 0 基下标。
     *
     * 非法约定（@ref ValidateConvention 未通过）下退化为下标 0，避免越界读；结果无意义，
     * 但不会触发 UB。变换函数因此可以安全地被宿主在启动期试探性调用。
     */
    [[nodiscard]] constexpr std::int32_t GetAxisIndex(std::int8_t InAxis) noexcept
    {
        const std::int32_t index{GetAxisMagnitude(InAxis) - 1};
        return (index < 0) || (index > 2) ? 0 : index;
    }

    /**
     * @brief 轴置换的行列式，取值 ±1（非法置换时结果无意义）。
     *
     * 行列式 =（置换奇偶性）×（各分量符号之积）。它与宿主手性一起决定伪向量是否取反：
     * 与内核同手性的宿主得 +1，异手性得 −1。
     */
    [[nodiscard]] constexpr std::int32_t GetAxisDeterminant(const HostConvention& InConvention) noexcept
    {
        std::int32_t permutation[3]{0, 0, 0};
        std::int32_t sign{1};
        for (int axis = 0; axis < 3; ++axis)
        {
            const std::int8_t value{InConvention.AxisMap[axis]};
            permutation[axis] = GetAxisMagnitude(value) - 1;
            if (value < 0)
            {
                sign = -sign;
            }
        }

        std::int32_t inversions{0};
        for (int left = 0; left < 3; ++left)
        {
            for (int right = left + 1; right < 3; ++right)
            {
                if (permutation[left] > permutation[right])
                {
                    ++inversions;
                }
            }
        }
        const std::int32_t parity{(inversions % 2) == 0 ? 1 : -1};
        return sign * parity;
    }

    /**
     * @brief 校验约定的轴置换、up 轴、手性与尺度。
     *
     * 校验顺序：AxisMap 合法性 → up 轴落点 → 手性符号 → 尺度。
     *
     * @return 首个不满足的规则；全部满足时返回 @c HostConventionError::None。
     */
    [[nodiscard]] constexpr HostConventionError ValidateConvention(const HostConvention& InConvention) noexcept
    {
        bool Seen[3]{false, false, false};
        for (int axis = 0; axis < 3; ++axis)
        {
            const std::int32_t magnitude{GetAxisMagnitude(InConvention.AxisMap[axis])};
            if ((magnitude < 1) || (magnitude > 3))
            {
                return HostConventionError::InvalidAxisMap;
            }
            if (Seen[magnitude - 1])
            {
                return HostConventionError::InvalidAxisMap;
            }
            Seen[magnitude - 1] = true;
        }

        const std::int32_t upIndex{InConvention.Up == UpAxis::Z ? 2 : 1};
        if ((GetAxisMagnitude(InConvention.AxisMap[2]) - 1) != upIndex)
        {
            return HostConventionError::UpAxisMismatch;
        }

        // 内核是左手系：宿主与内核同手性时置换保手性（+1），异手性时镜像（−1）。
        const std::int32_t expected{InConvention.Chirality == Handedness::Left ? 1 : -1};
        if (GetAxisDeterminant(InConvention) != expected)
        {
            return HostConventionError::HandednessMismatch;
        }

        if ((InConvention.ScaleNumerator <= 0) || (InConvention.ScaleDenominator <= 0))
        {
            return HostConventionError::InvalidScale;
        }
        return HostConventionError::None;
    }

    /** @return 饱和取反；INT64 最小值取反饱和到最大值而不是回绕。 */
    [[nodiscard]] constexpr std::int64_t NegateSaturated(std::int64_t InValue) noexcept
    {
        return InValue == std::numeric_limits<std::int64_t>::lowest() ? std::numeric_limits<std::int64_t>::max()
                                                                      : -InValue;
    }

    /**
     * @brief 有理缩放：原始值 × Num/Den，舍入到最近（半数远离零），饱和到 int64。
     *
     * 全程无符号幅值运算，先整除再处理余数，避免溢出；分子分母非正时返回 0。
     */
    [[nodiscard]] constexpr std::int64_t ScaleRawNearest(std::int64_t InRaw,
                                                         std::int32_t InNumerator,
                                                         std::int32_t InDenominator) noexcept
    {
        if ((InNumerator <= 0) || (InDenominator <= 0))
        {
            return 0;
        }

        const bool Negative{InRaw < 0};
        const std::uint64_t magnitude{Negative ? (0ULL - static_cast<std::uint64_t>(InRaw))
                                               : static_cast<std::uint64_t>(InRaw)};
        const std::uint64_t numerator{static_cast<std::uint64_t>(InNumerator)};
        const std::uint64_t denominator{static_cast<std::uint64_t>(InDenominator)};

        const std::uint64_t quotient{magnitude / denominator};
        const std::uint64_t remainder{magnitude % denominator};
        const std::uint64_t saturated{Negative ? 0x8000000000000000ULL : 0x7FFFFFFFFFFFFFFFULL};
        if (quotient > (0xFFFFFFFFFFFFFFFFULL / numerator))
        {
            return Negative ? std::numeric_limits<std::int64_t>::lowest() : std::numeric_limits<std::int64_t>::max();
        }

        const std::uint64_t whole{quotient * numerator};
        // remainder < denominator ≤ 2^31−1，numerator ≤ 2^31−1 ⇒ 乘积 < 2^62，不会溢出。
        const std::uint64_t tailNumerator{remainder * numerator};
        std::uint64_t rounded{tailNumerator / denominator};
        const std::uint64_t residual{tailNumerator % denominator};
        if (residual >= (denominator - residual))
        {
            // 半数远离零：余数达到半个分母时向上取整。
            ++rounded;
        }

        if (whole > (0xFFFFFFFFFFFFFFFFULL - rounded))
        {
            return Negative ? std::numeric_limits<std::int64_t>::lowest() : std::numeric_limits<std::int64_t>::max();
        }

        const std::uint64_t result{whole + rounded};
        const std::uint64_t clamped{result > saturated ? saturated : result};
        return Negative ? static_cast<std::int64_t>(0ULL - clamped) : static_cast<std::int64_t>(clamped);
    }

    /** @brief 三分量各自有理缩放；@c InNumerator / @c InDenominator 必须为正。 */
    [[nodiscard]] constexpr RawVector3 ScaleRaw3(const RawVector3& InValue,
                                                 std::int32_t InNumerator,
                                                 std::int32_t InDenominator) noexcept
    {
        RawVector3 scaled{};
        scaled.X = ScaleRawNearest(InValue.X, InNumerator, InDenominator);
        scaled.Y = ScaleRawNearest(InValue.Y, InNumerator, InDenominator);
        scaled.Z = ScaleRawNearest(InValue.Z, InNumerator, InDenominator);
        return scaled;
    }

    /**
     * @brief 按 AxisMap 把宿主分量置换到内核系。
     *
     * @return 内核系向量；只做轴置换与逐轴取反，不缩放。
     */
    [[nodiscard]] constexpr RawVector3 SwizzleToKernel(const HostConvention& InConvention,
                                                       const RawVector3& InHost) noexcept
    {
        const std::int64_t input[3]{InHost.X, InHost.Y, InHost.Z};
        std::int64_t output[3]{0, 0, 0};
        for (int axis = 0; axis < 3; ++axis)
        {
            const std::int8_t value{InConvention.AxisMap[axis]};
            const std::int64_t component{input[GetAxisIndex(value)]};
            output[axis] = value < 0 ? NegateSaturated(component) : component;
        }

        RawVector3 kernel{};
        kernel.X = output[0];
        kernel.Y = output[1];
        kernel.Z = output[2];
        return kernel;
    }

    /**
     * @brief 按 AxisMap 的逆把内核分量置换回宿主系。
     *
     * @return 宿主系向量；只做轴置换的逆与逐轴取反，不缩放。
     */
    [[nodiscard]] constexpr RawVector3 SwizzleToHost(const HostConvention& InConvention,
                                                     const RawVector3& InKernel) noexcept
    {
        const std::int64_t input[3]{InKernel.X, InKernel.Y, InKernel.Z};
        std::int64_t output[3]{0, 0, 0};
        for (int axis = 0; axis < 3; ++axis)
        {
            const std::int8_t value{InConvention.AxisMap[axis]};
            output[GetAxisIndex(value)] = value < 0 ? NegateSaturated(input[axis]) : input[axis];
        }

        RawVector3 host{};
        host.X = output[0];
        host.Y = output[1];
        host.Z = output[2];
        return host;
    }

    /**
     * @brief 宿主位置（1/2^24 宿主单位）→ 内核位置（1/2^24 m）。
     *
     * 轴置换精确无误差；有理性缩放除不尽时舍入到最近、半数远离零。
     */
    [[nodiscard]] constexpr RawVector3 TransformPositionToKernel(const HostConvention& InConvention,
                                                                 std::int64_t InHostX,
                                                                 std::int64_t InHostY,
                                                                 std::int64_t InHostZ) noexcept
    {
        RawVector3 host{};
        host.X = InHostX;
        host.Y = InHostY;
        host.Z = InHostZ;
        return ScaleRaw3(
            SwizzleToKernel(InConvention, host), InConvention.ScaleNumerator, InConvention.ScaleDenominator);
    }

    /**
     * @brief 宿主向量 → 内核向量（不含平移，故与位置换算同式）。
     *
     * 分量不重归一化：向量语义（速度、位移差）必须与位置保持同一线性映射。
     */
    [[nodiscard]] constexpr RawVector3 TransformVectorToKernel(const HostConvention& InConvention,
                                                               std::int64_t InHostX,
                                                               std::int64_t InHostY,
                                                               std::int64_t InHostZ) noexcept
    {
        return TransformPositionToKernel(InConvention, InHostX, InHostY, InHostZ);
    }

    /**
     * @brief 内核位置（1/2^24 m）→ 宿主位置（1/2^24 宿主单位）。
     *
     * 先按 Den/Num 缩放，再做轴置换的逆；除不尽时舍入到最近、半数远离零。
     */
    [[nodiscard]] constexpr RawVector3 TransformPositionToHost(const HostConvention& InConvention,
                                                               std::int64_t InKernelX,
                                                               std::int64_t InKernelY,
                                                               std::int64_t InKernelZ) noexcept
    {
        RawVector3 kernel{};
        kernel.X = InKernelX;
        kernel.Y = InKernelY;
        kernel.Z = InKernelZ;
        return SwizzleToHost(InConvention,
                             ScaleRaw3(kernel, InConvention.ScaleDenominator, InConvention.ScaleNumerator));
    }

    /**
     * @brief 内核向量 → 宿主向量（不含平移，故与位置换算同式）。
     */
    [[nodiscard]] constexpr RawVector3 TransformVectorToHost(const HostConvention& InConvention,
                                                             std::int64_t InKernelX,
                                                             std::int64_t InKernelY,
                                                             std::int64_t InKernelZ) noexcept
    {
        return TransformPositionToHost(InConvention, InKernelX, InKernelY, InKernelZ);
    }

    /**
     * @brief 宿主伪向量（角速度 / 角冲量 / 力矩）→ 内核伪向量。
     *
     * 在普通向量换算的基础上额外乘 AxisMap 的行列式：镜像（det = −1）下伪向量相对
     * 向量多一次符号翻转，保证「绕宿主 up 轴的正向旋转」在三个约定下都映到内核 +Z。
     *
     * @note 角速度是无量纲量；若宿主长度刻度不是 1:1，请为它单独使用尺度 1/1 的约定，
     *       或按物理量纲自行分离长度尺度（力矩、角冲量才需要长度尺度）。
     */
    [[nodiscard]] constexpr RawVector3 TransformPseudoVectorToKernel(const HostConvention& InConvention,
                                                                     std::int64_t InHostX,
                                                                     std::int64_t InHostY,
                                                                     std::int64_t InHostZ) noexcept
    {
        RawVector3 host{};
        host.X = InHostX;
        host.Y = InHostY;
        host.Z = InHostZ;
        RawVector3 kernel{SwizzleToKernel(InConvention, host)};
        if (GetAxisDeterminant(InConvention) < 0)
        {
            kernel.X = NegateSaturated(kernel.X);
            kernel.Y = NegateSaturated(kernel.Y);
            kernel.Z = NegateSaturated(kernel.Z);
        }
        return ScaleRaw3(kernel, InConvention.ScaleNumerator, InConvention.ScaleDenominator);
    }

    /**
     * @brief 内核伪向量 → 宿主伪向量；同样额外乘行列式符号。
     *
     * @warning 本函数按**长度一次方**缩放。角速度没有长度量纲，不能使用它；力矩 / 角冲量
     *          含长度二次方，也不能只缩一次。请改用带量纲的 @ref TransformAngularVelocityToKernel /
     *          @ref TransformTorqueToKernel / @ref TransformAngularImpulseToKernel 系列。
     */
    [[nodiscard]] constexpr RawVector3 TransformPseudoVectorToHost(const HostConvention& InConvention,
                                                                   std::int64_t InKernelX,
                                                                   std::int64_t InKernelY,
                                                                   std::int64_t InKernelZ) noexcept
    {
        RawVector3 kernel{};
        kernel.X = InKernelX;
        kernel.Y = InKernelY;
        kernel.Z = InKernelZ;
        if (GetAxisDeterminant(InConvention) < 0)
        {
            kernel.X = NegateSaturated(kernel.X);
            kernel.Y = NegateSaturated(kernel.Y);
            kernel.Z = NegateSaturated(kernel.Z);
        }
        return SwizzleToHost(InConvention,
                             ScaleRaw3(kernel, InConvention.ScaleDenominator, InConvention.ScaleNumerator));
    }

    /**
     * @brief 角速度（rad/s，长度^0）宿主 → 内核：只做轴置换、取反与手性符号，**不缩放**。
     */
    [[nodiscard]] constexpr RawVector3 TransformAngularVelocityToKernel(const HostConvention& InConvention,
                                                                        std::int64_t InHostX,
                                                                        std::int64_t InHostY,
                                                                        std::int64_t InHostZ) noexcept
    {
        RawVector3 host{};
        host.X = InHostX;
        host.Y = InHostY;
        host.Z = InHostZ;
        RawVector3 kernel{SwizzleToKernel(InConvention, host)};
        if (GetAxisDeterminant(InConvention) < 0)
        {
            kernel.X = NegateSaturated(kernel.X);
            kernel.Y = NegateSaturated(kernel.Y);
            kernel.Z = NegateSaturated(kernel.Z);
        }
        return kernel;
    }

    /** @brief 角速度内核 → 宿主：不缩放。 */
    [[nodiscard]] constexpr RawVector3 TransformAngularVelocityToHost(const HostConvention& InConvention,
                                                                      std::int64_t InKernelX,
                                                                      std::int64_t InKernelY,
                                                                      std::int64_t InKernelZ) noexcept
    {
        RawVector3 kernel{};
        kernel.X = InKernelX;
        kernel.Y = InKernelY;
        kernel.Z = InKernelZ;
        if (GetAxisDeterminant(InConvention) < 0)
        {
            kernel.X = NegateSaturated(kernel.X);
            kernel.Y = NegateSaturated(kernel.Y);
            kernel.Z = NegateSaturated(kernel.Z);
        }
        return SwizzleToHost(InConvention, kernel);
    }

    /**
     * @brief 力矩 / 角冲量（长度^2）宿主 → 内核：轴置换、手性符号，再缩放两次。
     *
     * 1 宿主长度单位 = Num/Den m，因此 1 宿主力矩单位 = (Num/Den)^2 内核力矩单位。
     */
    [[nodiscard]] constexpr RawVector3 TransformTorqueToKernel(const HostConvention& InConvention,
                                                               std::int64_t InHostX,
                                                               std::int64_t InHostY,
                                                               std::int64_t InHostZ) noexcept
    {
        RawVector3 host{};
        host.X = InHostX;
        host.Y = InHostY;
        host.Z = InHostZ;
        RawVector3 kernel{SwizzleToKernel(InConvention, host)};
        if (GetAxisDeterminant(InConvention) < 0)
        {
            kernel.X = NegateSaturated(kernel.X);
            kernel.Y = NegateSaturated(kernel.Y);
            kernel.Z = NegateSaturated(kernel.Z);
        }
        return ScaleRaw3(ScaleRaw3(kernel, InConvention.ScaleNumerator, InConvention.ScaleDenominator),
                         InConvention.ScaleNumerator,
                         InConvention.ScaleDenominator);
    }

    /** @brief 力矩 / 角冲量内核 → 宿主：缩放两次，再做轴置换的逆与手性符号。 */
    [[nodiscard]] constexpr RawVector3 TransformTorqueToHost(const HostConvention& InConvention,
                                                             std::int64_t InKernelX,
                                                             std::int64_t InKernelY,
                                                             std::int64_t InKernelZ) noexcept
    {
        RawVector3 kernel{};
        kernel.X = InKernelX;
        kernel.Y = InKernelY;
        kernel.Z = InKernelZ;
        if (GetAxisDeterminant(InConvention) < 0)
        {
            kernel.X = NegateSaturated(kernel.X);
            kernel.Y = NegateSaturated(kernel.Y);
            kernel.Z = NegateSaturated(kernel.Z);
        }
        return SwizzleToHost(InConvention,
                             ScaleRaw3(ScaleRaw3(kernel, InConvention.ScaleDenominator, InConvention.ScaleNumerator),
                                       InConvention.ScaleDenominator,
                                       InConvention.ScaleNumerator));
    }

    /** @brief 角冲量宿主 → 内核；量纲与力矩同为长度^2。 */
    [[nodiscard]] constexpr RawVector3 TransformAngularImpulseToKernel(const HostConvention& InConvention,
                                                                       std::int64_t InHostX,
                                                                       std::int64_t InHostY,
                                                                       std::int64_t InHostZ) noexcept
    {
        return TransformTorqueToKernel(InConvention, InHostX, InHostY, InHostZ);
    }

    /** @brief 角冲量内核 → 宿主；量纲与力矩同为长度^2。 */
    [[nodiscard]] constexpr RawVector3 TransformAngularImpulseToHost(const HostConvention& InConvention,
                                                                     std::int64_t InKernelX,
                                                                     std::int64_t InKernelY,
                                                                     std::int64_t InKernelZ) noexcept
    {
        return TransformTorqueToHost(InConvention, InKernelX, InKernelY, InKernelZ);
    }

    /**
     * @brief Unity 约定：Y 上、左手系、1 单位 = 1 m。
     */
    [[nodiscard]] constexpr HostConvention MakeUnityConvention() noexcept
    {
        // Unity：+X 右、+Y 上、+Z 前。内核 +X 前 = 宿主 +Z，内核 +Y 右 = 宿主 +X，
        // 内核 +Z 上 = 宿主 +Y。
        return HostConvention{{3, 1, 2}, UpAxis::Y, Handedness::Left, 1, 1};
    }

    /**
     * @brief Godot 约定：Y 上、右手系、1 单位 = 1 m。
     */
    [[nodiscard]] constexpr HostConvention MakeGodotConvention() noexcept
    {
        // Godot：+X 右、+Y 上、−Z 前。内核 +X 前 = 宿主 −Z，+Y 右 = 宿主 +X，
        // +Z 上 = 宿主 +Y。
        return HostConvention{{-3, 1, 2}, UpAxis::Y, Handedness::Right, 1, 1};
    }

    /**
     * @brief Unreal 约定：Z 上、左手系、1 uu = 1 cm（1/100 m）。
     */
    [[nodiscard]] constexpr HostConvention MakeUnrealConvention() noexcept
    {
        // Unreal：+X 前、+Y 右、+Z 上，与内核同轴同手性；1 uu = 1 cm。
        return HostConvention{{1, 2, 3}, UpAxis::Z, Handedness::Left, 1, 100};
    }

    /** @return 内核自身约定。 */
    [[nodiscard]] constexpr HostConvention MakeKernelConvention() noexcept
    {
        return HostConvention{{1, 2, 3}, UpAxis::Z, Handedness::Left, 1, 1};
    }
}  // namespace Cbl::Kernel::Contacts
