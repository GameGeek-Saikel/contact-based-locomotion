// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ConventionConsistencyTest.cpp
 * @brief M0-B / B6b 宿主一致性套件：**三套坐标约定逐位一致**（Unity / Godot / Unreal）。
 *
 * 同一个逻辑场景分别用三种宿主约定表达，经 @c HostConvention 换算后：
 *   1. 内核系世界**逐位相同**（整块 @c memcmp，含伪向量表面速度的额外行列式符号）；
 *   2. 内核跑出的状态哈希序列**逐位相同**；
 *   3. 伪向量（角速度）在镜像约定下相对普通向量**多一次符号翻转**。
 *
 * 「同机一致」的前提正是：约定换算是整数的，三种宿主表达先变成逐位相同的内核系输入，
 * 再进入同一段查询与同一段内核演算。
 */

#include <support/ContactSolveSupport.h>

#include <host/HostHarness.h>

#include <cbl/consistency/StateHash.h>

#include <gtest/gtest.h>

#include <cstring>
#include <cstdint>

namespace Cbl::Kernel::Tests
{
    namespace
    {
        /** 在内核系构造一个覆盖盒 / 球 / 胶囊 / 三角汤 / 移动平台 / 表面速度的场景。 */
        void AddSceneKernel(HostGeometry::ReferenceWorld& InOutWorld) noexcept
        {
            (void)HostGeometry::AddBox(InOutWorld,
                                       Raw3(-RawMeters(10), -RawMeters(10), -RawMeters(1)),
                                       Raw3(RawMeters(10), RawMeters(10), 0),
                                       1U,
                                       0U,
                                       SupportCapableBit);
            (void)AddRamp(InOutWorld, 0, 4, 4, 4, 3U, SupportCapableBit);
            (void)HostGeometry::AddSphere(
                InOutWorld, Raw3(-RawMeters(3), 0, RawQuarter(1)), RawQuarter(1), 4U, 0U, SupportCapableBit);
            (void)HostGeometry::AddCapsule(InOutWorld,
                                           Raw3(0, -RawMeters(4), 0),
                                           Raw3(0, -RawMeters(4), RawMeters(1)),
                                           RawFraction(1, 5),
                                           5U,
                                           0U,
                                           SupportCapableBit);
            (void)HostGeometry::AddBox(InOutWorld,
                                       Raw3(RawMeters(6), -RawMeters(2), -RawMeters(1)),
                                       Raw3(RawMeters(7), -RawMeters(1), 0),
                                       6U,
                                       0U,
                                       static_cast<std::uint16_t>(SupportCapableBit | DynamicBit),
                                       Raw3(16384, 0, 0));
        }

        /** 用宿主约定把同一个逻辑场景构造到宿主系再换算回内核系。 */
        void AddSceneHost(HostGeometry::ReferenceWorld& InOutWorld,
                          const Contact::HostConvention& InConvention) noexcept
        {
            const auto to_host = [&InConvention](const HostGeometry::KernelRaw3& InKernel)
            {
                const Contact::RawVector3 host{
                    Contact::TransformPositionToHost(InConvention, InKernel.X, InKernel.Y, InKernel.Z)};
                return HostGeometry::KernelRaw3{host.X, host.Y, host.Z};
            };
            const auto velocity_to_host = [&InConvention](const HostGeometry::KernelRaw3& InKernelQuantum16)
            {
                const Contact::RawVector3 host{Contact::TransformVectorToHost(
                    InConvention, InKernelQuantum16.X * 256, InKernelQuantum16.Y * 256, InKernelQuantum16.Z * 256)};
                return HostGeometry::KernelRaw3{host.X, host.Y, host.Z};
            };
            const auto radius_to_host = [&InConvention](std::int64_t InKernelRaw)
            {
                return Contact::ScaleRawNearest(
                    InKernelRaw, InConvention.ScaleDenominator, InConvention.ScaleNumerator);
            };

            const auto add_box = [&](const HostGeometry::KernelRaw3& InMin,
                                     const HostGeometry::KernelRaw3& InMax,
                                     std::uint32_t InId,
                                     std::uint16_t InFlags,
                                     const HostGeometry::KernelRaw3& InVelocity16)
            {
                HostGeometry::HostBoxRequest request{};
                request.Min = to_host(InMin);
                request.Max = to_host(InMax);
                request.PrimitiveId = InId;
                request.Flags = InFlags;
                request.SurfaceVelocity = velocity_to_host(InVelocity16);
                return HostGeometry::AddHostBox(InOutWorld, InConvention, request);
            };

            (void)add_box(Raw3(-RawMeters(10), -RawMeters(10), -RawMeters(1)),
                          Raw3(RawMeters(10), RawMeters(10), 0),
                          1U,
                          SupportCapableBit,
                          Raw3(0, 0, 0));

            const std::uint32_t mesh{HostGeometry::AddHostMesh(InOutWorld, InConvention, 3U, 0U, SupportCapableBit)};
            struct Vertex
            {
                std::int64_t X, Y, Z;
            };
            const Vertex quad[6]{
                {0, 0, 0},
                {RawMeters(4), 0, RawMeters(4)},
                {RawMeters(4), RawMeters(4), RawMeters(4)},
                {0, 0, 0},
                {RawMeters(4), RawMeters(4), RawMeters(4)},
                {0, RawMeters(4), 0},
            };
            for (std::uint32_t triangle = 0U; triangle < 2U; ++triangle)
            {
                HostGeometry::HostTriangleRequest request{};
                request.A = to_host(Raw3(quad[triangle * 3U].X, quad[triangle * 3U].Y, quad[triangle * 3U].Z));
                request.B = to_host(
                    Raw3(quad[(triangle * 3U) + 1U].X, quad[(triangle * 3U) + 1U].Y, quad[(triangle * 3U) + 1U].Z));
                request.C = to_host(
                    Raw3(quad[(triangle * 3U) + 2U].X, quad[(triangle * 3U) + 2U].Y, quad[(triangle * 3U) + 2U].Z));
                (void)HostGeometry::AddHostMeshTriangle(InOutWorld, InConvention, mesh, request);
            }

            HostGeometry::HostSphereRequest sphere{};
            sphere.Center = to_host(Raw3(-RawMeters(3), 0, RawQuarter(1)));
            sphere.Radius = radius_to_host(RawQuarter(1));
            sphere.PrimitiveId = 4U;
            sphere.Flags = SupportCapableBit;
            (void)HostGeometry::AddHostSphere(InOutWorld, InConvention, sphere);

            HostGeometry::HostCapsuleRequest capsule{};
            capsule.A = to_host(Raw3(0, -RawMeters(4), 0));
            capsule.B = to_host(Raw3(0, -RawMeters(4), RawMeters(1)));
            capsule.Radius = radius_to_host(RawFraction(1, 5));
            capsule.PrimitiveId = 5U;
            capsule.Flags = SupportCapableBit;
            (void)HostGeometry::AddHostCapsule(InOutWorld, InConvention, capsule);

            (void)add_box(Raw3(RawMeters(6), -RawMeters(2), -RawMeters(1)),
                          Raw3(RawMeters(7), -RawMeters(1), 0),
                          6U,
                          static_cast<std::uint16_t>(SupportCapableBit | DynamicBit),
                          Raw3(16384, 0, 0));
        }

        /** @return 给定世界跑 30 步后的状态哈希。 */
        [[nodiscard]] std::uint64_t RunScenarioHash(const HostGeometry::ReferenceWorld& InWorld) noexcept
        {
            HostGeometry::ReferenceCharacter character{MakeCharacterAt(-3.0, 0.0, 0.3)};
            const HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(80.0, DefaultProbeRadiusRaw)};
            (void)RunCharacter(character, InWorld, config, 30U);
            return Consistency::HashState(character.State, 0U);
        }
    }  // namespace

    TEST(HostConvention, PseudoVectorGetsExtraDeterminantSign)
    {
        const Contact::HostConvention conventions[3]{
            Contact::MakeUnityConvention(), Contact::MakeGodotConvention(), Contact::MakeUnrealConvention()};
        const std::int64_t host_up[3][3]{{0, 65536, 0}, {0, 65536, 0}, {0, 0, 65536}};  // 绕宿主 up 的 +1 rad/s
        for (int index = 0; index < 3; ++index)
        {
            const Contact::HostConvention& convention{conventions[index]};
            ASSERT_EQ(Contact::ValidateConvention(convention), Contact::EHostConventionError::None);

            // 普通向量：三种约定都把宿主 up 映到内核 +Z。
            const Contact::RawVector3 ordinary{
                Contact::TransformVectorToKernel(convention, host_up[index][0], host_up[index][1], host_up[index][2])};
            EXPECT_EQ(ordinary.X, 0);
            EXPECT_EQ(ordinary.Y, 0);
            EXPECT_GT(ordinary.Z, 0);

            // 伪向量：镜像（det = −1）额外翻转一次符号。
            const Contact::RawVector3 pseudo{Contact::TransformPseudoVectorToKernel(
                convention, host_up[index][0], host_up[index][1], host_up[index][2])};
            const std::int32_t determinant{Contact::GetAxisDeterminant(convention)};
            EXPECT_EQ(pseudo.X, 0);
            EXPECT_EQ(pseudo.Y, 0);
            EXPECT_EQ(pseudo.Z, determinant * ordinary.Z);
        }
    }

    TEST(HostConvention, ThreeConventionsProduceBitIdenticalWorldsAndResults)
    {
        HostGeometry::ReferenceWorld reference{};
        AddSceneKernel(reference);
        const std::uint64_t reference_hash{RunScenarioHash(reference)};
        std::printf("HOSTCONV kernel_reference_state_hash=%016llx\n", static_cast<unsigned long long>(reference_hash));

        const Contact::HostConvention conventions[3]{
            Contact::MakeUnityConvention(), Contact::MakeGodotConvention(), Contact::MakeUnrealConvention()};
        for (const Contact::HostConvention& convention : conventions)
        {
            ASSERT_EQ(Contact::ValidateConvention(convention), Contact::EHostConventionError::None);

            HostGeometry::ReferenceWorld reconstructed{};
            AddSceneHost(reconstructed, convention);

            // ① 内核系世界逐位相同。
            EXPECT_EQ(std::memcmp(&reference, &reconstructed, sizeof(HostGeometry::ReferenceWorld)), 0)
                << "约定 det=" << Contact::GetAxisDeterminant(convention);

            // ② 内核结果逐位相同。
            const std::uint64_t convention_hash{RunScenarioHash(reconstructed)};
            std::printf("HOSTCONV det=%d convention_state_hash=%016llx\n",
                        Contact::GetAxisDeterminant(convention),
                        static_cast<unsigned long long>(convention_hash));
            EXPECT_EQ(convention_hash, reference_hash);
        }
    }

    TEST(HostConvention, OrdinaryVectorRoundTripIsLossless)
    {
        const Contact::HostConvention conventions[3]{
            Contact::MakeUnityConvention(), Contact::MakeGodotConvention(), Contact::MakeUnrealConvention()};
        const std::int64_t samples[4][3]{
            {RawMeters(3), -RawMeters(2), RawQuarter(1)},
            {-RawQuarter(3), RawMeters(5), 0},
            {RawFraction(7, 4), RawFraction(1, 2), -RawMeters(9)},
            {0, 0, 0},
        };
        for (const Contact::HostConvention& convention : conventions)
        {
            for (const auto& sample : samples)
            {
                const Contact::RawVector3 host{
                    Contact::TransformPositionToHost(convention, sample[0], sample[1], sample[2])};
                const Contact::RawVector3 kernel{
                    Contact::TransformPositionToKernel(convention, host.X, host.Y, host.Z)};
                EXPECT_EQ(kernel.X, sample[0]);
                EXPECT_EQ(kernel.Y, sample[1]);
                EXPECT_EQ(kernel.Z, sample[2]);
            }
        }
    }
}  // namespace Cbl::Kernel::Tests
