// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GeometryGenerators.h
 * @brief 恶意几何场景生成器：只产接触列表，不构造真几何。
 *
 * 各场景针对的输入：脊状坡面法线高频变化（聚合法线的锥内性）、石子场法线带 ±epsilon 噪声
 * （是否产生净加速）、移动支撑同时平移与下沉（动态支撑语义）、多层支撑同 key 不同高度。
 * 给定种子 / 相位 / tick 时逐位可复现。
 */

#pragma once

#include <Cbl/Tests/DeterministicRng.h>
#include <Cbl/Tests/KernelAliases.h>

#include <Cbl/Core/Contacts/Types.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Tests
{
    using Contacts::ContactCold;
    using Contacts::ContactHot;
    using Contacts::SurfaceFlag;

    /** 生成器容量；超出时确定性截断。 */
    inline constexpr std::uint32_t GeneratorCapacity{16U};

    /**
     * @brief 去穿透速率上限 4 m/s 的原始值，1/2^24 m/s 刻度。
     *
     * 滑动配置、对等耦合与接触求解共用这一口径；各写一遍字面量会导致改一处漏三处。
     */
    inline constexpr std::int32_t RecoverySpeed4MpsRaw{1 << 26};

    inline constexpr double Pi{3.14159265358979323846};

    inline constexpr std::uint16_t FlagSupportCapable{static_cast<std::uint16_t>(SurfaceFlag::SupportCapable)};

    inline constexpr std::uint16_t FlagDynamic{static_cast<std::uint16_t>(SurfaceFlag::Dynamic)};

    inline constexpr std::uint16_t FlagOneWay{static_cast<std::uint16_t>(SurfaceFlag::OneWay)};

    inline constexpr std::uint16_t FlagSlippery{static_cast<std::uint16_t>(SurfaceFlag::Slippery)};

    /** 一组配对的接触：热区与冷区按同一索引配对。 */
    struct ContactList
    {
        ContactHot Hot[GeneratorCapacity]{};

        ContactCold Cold[GeneratorCapacity]{};

        std::uint32_t Count{0U};
    };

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
        hot.NormalX = Contacts::QuantizeNormalAxis(InNormalX);
        hot.NormalY = Contacts::QuantizeNormalAxis(InNormalY);
        hot.NormalZ = Contacts::QuantizeNormalAxis(InNormalZ);
        hot.Penetration = InPenetration;
        return hot;
    }

    /** @return 由米与 m/s 输入构造的冷区接触（内部量化）。 */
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
        cold.PointX = Contacts::QuantizeContactPosition(InPointX);
        cold.PointY = Contacts::QuantizeContactPosition(InPointY);
        cold.PointZ = Contacts::QuantizeContactPosition(InPointZ);
        cold.SurfaceVelocityX = Contacts::QuantizeSurfaceVelocity(InSurfaceVelocityX);
        cold.SurfaceVelocityY = Contacts::QuantizeSurfaceVelocity(InSurfaceVelocityY);
        cold.SurfaceVelocityZ = Contacts::QuantizeSurfaceVelocity(InSurfaceVelocityZ);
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
     * @brief 平面支撑：全部接触共用同一个法线。
     *
     * @p InPenetration 单位 1/2^24 m。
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
     * @brief 正弦脊斜面：法线随位置高频变化，但保留约 20 度的基础坡。
     *
     * @p InBasePenetration 单位 1/2^24 m。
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
     * @brief 石子场：抖动网格上的半球凸起，法线近似随机并带 ±epsilon 噪声。
     *
     * 用「网格 + 确定性抖动」近似泊松盘，不是真泊松过程；同 @p InSeed 配不同 @p InNoiseSeed
     * 得到同集合、仅噪声不同的对照。
     */
    [[nodiscard]] inline ContactList MakePebbleField(std::uint64_t InSeed,
                                                     std::uint32_t InCount,
                                                     double InEpsilon = 0.0,
                                                     std::uint64_t InNoiseSeed = 0U) noexcept
    {
        ContactList list{};
        const std::uint32_t count{InCount < GeneratorCapacity ? InCount : GeneratorCapacity};
        TDeterministicRng layout{InSeed};
        TDeterministicRng noise{InNoiseSeed ^ 0xA5A5A5A5A5A5A5A5ULL};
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
     * @p InVelocityX/Y/Z 单位 1/2^16 m/s；@p InSinkRate 是每 tick 的穿透增量，单位 1/2^24 m。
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
                                                 Contacts::DequantizeContactPosition(surfaceZ),
                                                 Contacts::DequantizeSurfaceVelocity(InVelocityX),
                                                 Contacts::DequantizeSurfaceVelocity(InVelocityY),
                                                 Contacts::DequantizeSurfaceVelocity(InVelocityZ),
                                                 1U,
                                                 static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic));
        }
        list.Count = count;
        return list;
    }

    /**
     * @brief 多层支撑：按奇偶索引放在两个高度上。
     *
     * @p InLayerHeight 与 @p InPenetration 单位 1/2^24 m。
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
                                                 Contacts::DequantizeContactPosition(height),
                                                 0.0,
                                                 0.0,
                                                 0.0,
                                                 static_cast<std::uint16_t>(layer),
                                                 FlagSupportCapable);
        }
        list.Count = count;
        return list;
    }
}  // namespace Cbl::Tests
