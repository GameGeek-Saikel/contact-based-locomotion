// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GeometryGenerators.h
 * @brief 恶意几何场景生成器：只生成接触列表，不构造真几何（M0-B / B3 测试专用）。
 *
 * 内核禁止清单只约束 core/，因此这里允许用 sin/cos/sqrt 做**场景生成**；生成器本身不参与内核
 * 判定。四个生成器都只吐 @ref ContactList（热/冷配对数组），并且**确定性**：给定种子/相位/ tick，
 * 逐位相同。随机数用自写 LCG（64 位 Knuth 乘子），禁止 std::random 与 std::rand。
 *
 * 为什么这些场景是「恶意」的：脊状坡面的法线随位置高频变化（考验聚合法线的锥内性与稳定性）；
 * 石子场的法线近似随机并带 ±epsilon 噪声（考验 N14 不产生净加速）；移动支撑面同时平移与下沉
 * （考验 N13 动态支撑语义）；多层支撑给出同 key 不同高度的接触（供后续 N21 使用）。
 */

#pragma once

#include <cbl/contact/ContactTypes.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Tests
{
    using Contact::ContactCold;
    using Contact::ContactHot;
    using Contact::ESurfaceFlag;

    /** 生成器的固定容量；超过容量时确定性截断。 */
    inline constexpr std::uint32_t GeneratorCapacity{16U};

    /** 圆周率字面量；测试侧允许浮点场景生成。 */
    inline constexpr double Pi{3.14159265358979323846};

    /** @ref ESurfaceFlag::SupportCapable 的位掩码。 */
    inline constexpr std::uint16_t FlagSupportCapable{static_cast<std::uint16_t>(ESurfaceFlag::SupportCapable)};

    /** @ref ESurfaceFlag::Dynamic 的位掩码。 */
    inline constexpr std::uint16_t FlagDynamic{static_cast<std::uint16_t>(ESurfaceFlag::Dynamic)};

    /** @ref ESurfaceFlag::OneWay 的位掩码。 */
    inline constexpr std::uint16_t FlagOneWay{static_cast<std::uint16_t>(ESurfaceFlag::OneWay)};

    /** @ref ESurfaceFlag::Slippery 的位掩码。 */
    inline constexpr std::uint16_t FlagSlippery{static_cast<std::uint16_t>(ESurfaceFlag::Slippery)};

    /** 一组配对的接触：热区与冷区按同一索引配对。 */
    struct ContactList
    {
        /** 热区接触。 */
        ContactHot Hot[GeneratorCapacity]{};

        /** 冷区接触。 */
        ContactCold Cold[GeneratorCapacity]{};

        /** 有效条数，取值 [0, @ref GeneratorCapacity]。 */
        std::uint32_t Count{0U};
    };

    /**
     * @brief 自写 64 位线性同余发生器（Knuth MMIX 乘子）。
     *
     * 不用 std::random / std::rand：内核与测试都要求「同种子逐位相同」，标准库分布不保证跨实现一致。
     */
    class Lcg
    {
    public:
        /** @param InSeed 种子；内部先做一次雪崩混合。 */
        explicit Lcg(std::uint64_t InSeed) noexcept
            : State(InSeed ^ 0x9E3779B97F4A7C15ULL)
        {
        }

        /** @return 下一个 32 位无符号随机数。 */
        [[nodiscard]] std::uint32_t Next() noexcept
        {
            State = (State * 6364136223846793005ULL) + 1442695040888963407ULL;
            return static_cast<std::uint32_t>(State >> 33U);
        }

        /** @return [-InRange, InRange] 内的确定性整数。 */
        [[nodiscard]] std::int32_t Range(std::int32_t InRange) noexcept
        {
            const std::uint32_t span{static_cast<std::uint32_t>((2 * InRange) + 1)};
            return static_cast<std::int32_t>(Next() % span) - InRange;
        }

    private:
        /** 当前状态。 */
        std::uint64_t State;
    };

    /** @return 以给定单位方向构造的热区接触。 */
    [[nodiscard]] inline ContactHot MakeGeneratorHot(double InNormalX,
                                                     double InNormalY,
                                                     double InNormalZ,
                                                     std::int32_t InPenetration,
                                                     std::uint32_t InProbeIndex,
                                                     std::uint32_t InPrimitiveId) noexcept
    {
        ContactHot hot{};
        hot.Key.ProbeIndex = InProbeIndex;
        hot.Key.PrimitiveId = InPrimitiveId;
        hot.NormalX = Contact::QuantizeNormalAxis(InNormalX);
        hot.NormalY = Contact::QuantizeNormalAxis(InNormalY);
        hot.NormalZ = Contact::QuantizeNormalAxis(InNormalZ);
        hot.Penetration = InPenetration;
        return hot;
    }

    /** @return 以米、m/s 与标志位构造的冷区接触。 */
    [[nodiscard]] inline ContactCold MakeGeneratorCold(double InPointX,
                                                       double InPointY,
                                                       double InPointZ,
                                                       double InSurfaceVelocityX,
                                                       double InSurfaceVelocityY,
                                                       double InSurfaceVelocityZ,
                                                       std::uint16_t InMaterial,
                                                       std::uint16_t InFlags) noexcept
    {
        ContactCold cold{};
        cold.PointX = Contact::QuantizeContactPosition(InPointX);
        cold.PointY = Contact::QuantizeContactPosition(InPointY);
        cold.PointZ = Contact::QuantizeContactPosition(InPointZ);
        cold.SurfaceVelocityX = Contact::QuantizeSurfaceVelocity(InSurfaceVelocityX);
        cold.SurfaceVelocityY = Contact::QuantizeSurfaceVelocity(InSurfaceVelocityY);
        cold.SurfaceVelocityZ = Contact::QuantizeSurfaceVelocity(InSurfaceVelocityZ);
        cold.Material = InMaterial;
        cold.Flags = InFlags;
        return cold;
    }

    /** 把向量就地归一化；退化时回退到 +Z。 */
    inline void NormalizeGeneratorVector(double& InOutX, double& InOutY, double& InOutZ) noexcept
    {
        const double length{std::sqrt((InOutX * InOutX) + (InOutY * InOutY) + (InOutZ * InOutZ))};
        if (length > 0.0)
        {
            InOutX /= length;
            InOutY /= length;
            InOutZ /= length;
            return;
        }
        InOutX = 0.0;
        InOutY = 0.0;
        InOutZ = 1.0;
    }

    /**
     * @brief 平面支撑：全部接触共用同一个法线（用于「平面输入 ⇒ 聚合法线精确等于平面法线」）。
     *
     * @param InNormalX 平面法线 X（单位向量）。
     * @param InNormalY 平面法线 Y。
     * @param InNormalZ 平面法线 Z。
     * @param InCount 接触数。
     * @param InPenetration 穿透深度，1/2^24 m。
     * @return 接触列表。
     */
    [[nodiscard]] inline ContactList MakeFlatPlane(double InNormalX,
                                                   double InNormalY,
                                                   double InNormalZ,
                                                   std::uint32_t InCount,
                                                   std::int32_t InPenetration) noexcept
    {
        ContactList list{};
        const std::uint32_t count{InCount < GeneratorCapacity ? InCount : GeneratorCapacity};
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            const double step{0.18 * static_cast<double>(index)};
            list.Hot[index] = MakeGeneratorHot(InNormalX, InNormalY, InNormalZ, InPenetration, index, 100U + index);
            list.Cold[index] = MakeGeneratorCold(
                step, 0.11 * static_cast<double>(index % 3U), 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        }
        list.Count = count;
        return list;
    }

    /**
     * @brief 正弦脊斜面：法线随位置高频变化，但保留一个主方向（约 20 度的基础坡）。
     *
     * @param InPhase 相位；逐 tick 递进即可得到「同场景不同噪声」的序列。
     * @param InCount 接触数。
     * @param InAmplitudeRadians 脊的角振幅。
     * @param InBasePenetration 基准穿透深度，1/2^24 m。
     * @return 接触列表。
     */
    [[nodiscard]] inline ContactList MakeRidgedSlope(double InPhase,
                                                     std::uint32_t InCount,
                                                     double InAmplitudeRadians = 0.14,
                                                     std::int32_t InBasePenetration = 4194304) noexcept
    {
        ContactList list{};
        const std::uint32_t count{InCount < GeneratorCapacity ? InCount : GeneratorCapacity};
        constexpr double baseTilt{0.35};
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            const double k{static_cast<double>(index)};
            const double ridge{InAmplitudeRadians * std::sin((1.7 * k) + InPhase)};
            double normalX{std::sin(baseTilt + ridge)};
            double normalY{0.12 * std::sin((0.9 * k) + (0.5 * InPhase))};
            double normalZ{std::cos(baseTilt + ridge)};
            NormalizeGeneratorVector(normalX, normalY, normalZ);
            const std::int32_t penetration{InBasePenetration - static_cast<std::int32_t>(index * 26214U)};
            list.Hot[index] = MakeGeneratorHot(normalX, normalY, normalZ, penetration, index, 200U + index);
            list.Cold[index] = MakeGeneratorCold(0.12 * k,
                                                 0.05 * std::sin(k + InPhase),
                                                 0.02 * std::cos((0.7 * k) + InPhase),
                                                 0.0,
                                                 0.0,
                                                 0.0,
                                                 0U,
                                                 FlagSupportCapable);
        }
        list.Count = count;
        return list;
    }

    /**
     * @brief 泊松分布石子场：抖动网格上的半球凸起，法线近似随机并带 ±epsilon 噪声。
     *
     * 分布用「网格 + 确定性抖动」近似泊松盘（蓝噪声），不是真泊松过程；这是测试场景，够用。
     *
     * @param InSeed 布局与几何种子。
     * @param InCount 接触数。
     * @param InEpsilon 法线分量的 ±epsilon 噪声幅度（0 表示无噪声）。
     * @param InNoiseSeed 噪声种子；同 InSeed 不同 InNoiseSeed 得到「同集合、仅噪声不同」的对照。
     * @return 接触列表。
     */
    [[nodiscard]] inline ContactList MakePebbleField(std::uint64_t InSeed,
                                                     std::uint32_t InCount,
                                                     double InEpsilon = 0.0,
                                                     std::uint64_t InNoiseSeed = 0U) noexcept
    {
        ContactList list{};
        const std::uint32_t count{InCount < GeneratorCapacity ? InCount : GeneratorCapacity};
        Lcg layout{InSeed};
        Lcg noise{InNoiseSeed ^ 0xA5A5A5A5A5A5A5A5ULL};
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            const double cellX{static_cast<double>(index % 4U) * 0.24};
            const double cellY{static_cast<double>(index / 4U) * 0.24};
            const double jitterX{static_cast<double>(layout.Range(1000)) / 50000.0};
            const double jitterY{static_cast<double>(layout.Range(1000)) / 50000.0};
            const double tilt{0.44 * (static_cast<double>(layout.Next() % 1000U) / 1000.0)};
            const double azimuth{2.0 * Pi * (static_cast<double>(layout.Next() % 1000U) / 1000.0)};
            double normalX{(std::sin(tilt) * std::cos(azimuth)) +
                           (InEpsilon * (static_cast<double>(noise.Next() % 2000U) / 1000.0 - 1.0))};
            double normalY{(std::sin(tilt) * std::sin(azimuth)) +
                           (InEpsilon * (static_cast<double>(noise.Next() % 2000U) / 1000.0 - 1.0))};
            double normalZ{std::cos(tilt) + (InEpsilon * (static_cast<double>(noise.Next() % 2000U) / 1000.0 - 1.0))};
            NormalizeGeneratorVector(normalX, normalY, normalZ);
            const std::int32_t penetration{3145728 + static_cast<std::int32_t>(layout.Range(2000000))};
            list.Hot[index] = MakeGeneratorHot(normalX, normalY, normalZ, penetration, index, 300U + index);
            list.Cold[index] = MakeGeneratorCold(cellX + jitterX,
                                                 cellY + jitterY,
                                                 0.02 * static_cast<double>(index),
                                                 0.0,
                                                 0.0,
                                                 0.0,
                                                 static_cast<std::uint16_t>(index % 3U),
                                                 FlagSupportCapable);
        }
        list.Count = count;
        return list;
    }

    /**
     * @brief 可平移 / 下沉的支撑面：法线恒为 +Z，表面速度非零，穿透随 tick 增加。
     *
     * @param InVelocityX 表面速度 X，1/2^16 m/s。
     * @param InVelocityY 表面速度 Y，1/2^16 m/s。
     * @param InVelocityZ 表面速度 Z，1/2^16 m/s。
     * @param InSinkRate 每 tick 下沉的穿透增量，1/2^24 m。
     * @param InTick tick 序号。
     * @param InCount 接触数。
     * @return 接触列表。
     */
    [[nodiscard]] inline ContactList MakeMovingSupport(std::int32_t InVelocityX,
                                                       std::int32_t InVelocityY,
                                                       std::int32_t InVelocityZ,
                                                       std::int32_t InSinkRate,
                                                       std::uint64_t InTick,
                                                       std::uint32_t InCount) noexcept
    {
        ContactList list{};
        const std::uint32_t count{InCount < GeneratorCapacity ? InCount : GeneratorCapacity};
        const std::int64_t sink{static_cast<std::int64_t>(InSinkRate) * static_cast<std::int64_t>(InTick)};
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            const std::int64_t penetration{4194304 + sink};
            const std::int64_t surfaceZ{-sink};
            list.Hot[index] =
                MakeGeneratorHot(0.0, 0.0, 1.0, static_cast<std::int32_t>(penetration), index, 400U + index);
            list.Cold[index] = MakeGeneratorCold(0.2 * static_cast<double>(index),
                                                 0.07 * static_cast<double>(index % 2U),
                                                 Contact::DequantizeContactPosition(surfaceZ),
                                                 Contact::DequantizeSurfaceVelocity(InVelocityX),
                                                 Contact::DequantizeSurfaceVelocity(InVelocityY),
                                                 Contact::DequantizeSurfaceVelocity(InVelocityZ),
                                                 1U,
                                                 static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic));
        }
        list.Count = count;
        return list;
    }

    /**
     * @brief 多层支撑：按奇偶索引放在两个高度的水平面上（供后续 N21 的多层场景使用）。
     *
     * @param InCount 接触数。
     * @param InLayerHeight 层间距，1/2^24 m。
     * @param InPenetration 基准穿透深度，1/2^24 m。
     * @return 接触列表。
     */
    [[nodiscard]] inline ContactList MakeStackedSupport(std::uint32_t InCount,
                                                        std::int32_t InLayerHeight,
                                                        std::int32_t InPenetration) noexcept
    {
        ContactList list{};
        const std::uint32_t count{InCount < GeneratorCapacity ? InCount : GeneratorCapacity};
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            const std::uint32_t layer{index % 2U};
            const std::int64_t height{static_cast<std::int64_t>(InLayerHeight) * static_cast<std::int64_t>(layer)};
            list.Hot[index] = MakeGeneratorHot(
                0.0, 0.0, 1.0, InPenetration - static_cast<std::int32_t>(index * 13107U), index, 500U + index);
            list.Cold[index] = MakeGeneratorCold(0.3 * static_cast<double>(index),
                                                 0.09 * static_cast<double>(index % 4U),
                                                 Contact::DequantizeContactPosition(height),
                                                 0.0,
                                                 0.0,
                                                 0.0,
                                                 static_cast<std::uint16_t>(layer),
                                                 FlagSupportCapable);
        }
        list.Count = count;
        return list;
    }
}  // namespace Cbl::Kernel::Tests
