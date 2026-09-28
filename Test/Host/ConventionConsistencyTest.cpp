// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ConventionConsistencyTest.cpp
 * @brief 三套宿主坐标约定（Unity / Godot / Unreal）换算后必须得到逐位相同的内核世界与状态哈希。
 */

#include <Cbl/Tests/ContactSolveSupport.h>

#include <Cbl/Tests/HostHarness.h>

#include <Cbl/Core/Replay/StateHash.h>

#include <gtest/gtest.h>

#include <cstring>
#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        void AddSceneKernel(HostGeometry::ReferenceWorld& InOutWorld) noexcept
        {
            (void)HostGeometry::AddBox(InOutWorld,
                                       Raw3(-RawMeters(10), -RawMeters(10), -RawMeters(1)),
                                       Raw3(RawMeters(10), RawMeters(10), 0),
                                       1U,
                                       0U,
                                       FlagSupportCapable);
            (void)AddRamp(InOutWorld, 0, 4, 4, 4, 3U, FlagSupportCapable);
            (void)HostGeometry::AddSphere(
                InOutWorld, Raw3(-RawMeters(3), 0, RawQuarter(1)), RawQuarter(1), 4U, 0U, FlagSupportCapable);
            (void)HostGeometry::AddCapsule(InOutWorld,
                                           Raw3(0, -RawMeters(4), 0),
                                           Raw3(0, -RawMeters(4), RawMeters(1)),
                                           RawFraction(1, 5),
                                           5U,
                                           0U,
                                           FlagSupportCapable);
            (void)HostGeometry::AddBox(InOutWorld,
                                       Raw3(RawMeters(6), -RawMeters(2), -RawMeters(1)),
                                       Raw3(RawMeters(7), -RawMeters(1), 0),
                                       6U,
                                       0U,
                                       static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic),
                                       Raw3(16384, 0, 0));
        }

        void AddSceneHost(HostGeometry::ReferenceWorld& InOutWorld,
                          const Contacts::HostConvention& InConvention) noexcept
        {
            const auto ToHost = [&InConvention](const HostGeometry::KernelRaw3& InKernel)
            {
                const Contacts::RawVector3 host{
                    Contacts::TransformPositionToHost(InConvention, InKernel.X, InKernel.Y, InKernel.Z)};
                return HostGeometry::KernelRaw3{host.X, host.Y, host.Z};
            };
            // 内核量子（1/2^16 m/s）→ 宿主入口要求的 1/2^24 宿主单位/秒：恰好 ×256，
            // 再按约定换轴；宿主入口自己会把这 256 倍除回去，往返因此逐位无损。
            const auto VelocityToHost = [&InConvention](const HostGeometry::KernelSurfaceVelocity& InKernelQuantum16)
            {
                const Contacts::RawVector3 host{Contacts::TransformVectorToHost(
                    InConvention, InKernelQuantum16.X * 256, InKernelQuantum16.Y * 256, InKernelQuantum16.Z * 256)};
                return HostGeometry::MakeHostSurfaceVelocity(host.X, host.Y, host.Z);
            };
            const auto RadiusToHost = [&InConvention](std::int64_t InKernelRaw)
            {
                return Contacts::ScaleRawNearest(
                    InKernelRaw, InConvention.ScaleDenominator, InConvention.ScaleNumerator);
            };

            const auto MakeBox = [&](const HostGeometry::KernelRaw3& InMin,
                                     const HostGeometry::KernelRaw3& InMax,
                                     std::uint32_t InId,
                                     std::uint16_t InFlags,
                                     const HostGeometry::KernelSurfaceVelocity& InVelocity16)
            {
                HostGeometry::HostBoxRequest request{};
                request.Min = ToHost(InMin);
                request.Max = ToHost(InMax);
                request.PrimitiveId = InId;
                request.Flags = InFlags;
                request.SurfaceVelocity = VelocityToHost(InVelocity16);
                return HostGeometry::AddHostBox(InOutWorld, InConvention, request);
            };

            (void)MakeBox(Raw3(-RawMeters(10), -RawMeters(10), -RawMeters(1)),
                          Raw3(RawMeters(10), RawMeters(10), 0),
                          1U,
                          FlagSupportCapable,
                          Raw3(0, 0, 0));

            const std::uint32_t mesh{HostGeometry::AddHostMesh(InOutWorld, InConvention, 3U, 0U, FlagSupportCapable)};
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
                request.A = ToHost(Raw3(quad[triangle * 3U].X, quad[triangle * 3U].Y, quad[triangle * 3U].Z));
                request.B = ToHost(
                    Raw3(quad[(triangle * 3U) + 1U].X, quad[(triangle * 3U) + 1U].Y, quad[(triangle * 3U) + 1U].Z));
                request.C = ToHost(
                    Raw3(quad[(triangle * 3U) + 2U].X, quad[(triangle * 3U) + 2U].Y, quad[(triangle * 3U) + 2U].Z));
                (void)HostGeometry::AddHostMeshTriangle(InOutWorld, InConvention, mesh, request);
            }

            HostGeometry::HostSphereRequest sphere{};
            sphere.Center = ToHost(Raw3(-RawMeters(3), 0, RawQuarter(1)));
            sphere.Radius = RadiusToHost(RawQuarter(1));
            sphere.PrimitiveId = 4U;
            sphere.Flags = FlagSupportCapable;
            (void)HostGeometry::AddHostSphere(InOutWorld, InConvention, sphere);

            HostGeometry::HostCapsuleRequest capsule{};
            capsule.A = ToHost(Raw3(0, -RawMeters(4), 0));
            capsule.B = ToHost(Raw3(0, -RawMeters(4), RawMeters(1)));
            capsule.Radius = RadiusToHost(RawFraction(1, 5));
            capsule.PrimitiveId = 5U;
            capsule.Flags = FlagSupportCapable;
            (void)HostGeometry::AddHostCapsule(InOutWorld, InConvention, capsule);

            (void)MakeBox(Raw3(RawMeters(6), -RawMeters(2), -RawMeters(1)),
                          Raw3(RawMeters(7), -RawMeters(1), 0),
                          6U,
                          static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic),
                          Raw3(16384, 0, 0));
        }

        [[nodiscard]] std::uint64_t RunScenarioHash(const HostGeometry::ReferenceWorld& InWorld) noexcept
        {
            HostGeometry::ReferenceCharacter character{MakeCharacterAt(-3.0, 0.0, 0.3)};
            const HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
            (void)RunCharacter(character, InWorld, config, 30U);
            return Replay::HashState(character.State, 0U);
        }
    }  // namespace

    TEST(HostConvention, PseudoVectorGetsExtraDeterminantSign)
    {
        const Contacts::HostConvention conventions[3]{
            Contacts::MakeUnityConvention(), Contacts::MakeGodotConvention(), Contacts::MakeUnrealConvention()};
        // 三个约定各自的宿主 up 轴方向（1/2^24 定标整数；绝对值无关紧要，断言只比较
        // 普通向量与伪向量之间的关系）。
        const std::int64_t HostUp[3][3]{{0, 65536, 0}, {0, 65536, 0}, {0, 0, 65536}};
        for (int index = 0; index < 3; ++index)
        {
            const Contacts::HostConvention& convention{conventions[index]};
            ASSERT_EQ(Contacts::ValidateConvention(convention), Contacts::HostConventionError::None);

            // 普通向量：三种约定都把宿主 up 映到内核 +Z。
            const Contacts::RawVector3 ordinary{
                Contacts::TransformVectorToKernel(convention, HostUp[index][0], HostUp[index][1], HostUp[index][2])};
            EXPECT_EQ(ordinary.X, 0);
            EXPECT_EQ(ordinary.Y, 0);
            EXPECT_GT(ordinary.Z, 0);

            // 伪向量：镜像（det = −1）额外翻转一次符号。
            const Contacts::RawVector3 pseudo{Contacts::TransformPseudoVectorToKernel(
                convention, HostUp[index][0], HostUp[index][1], HostUp[index][2])};
            const std::int32_t determinant{Contacts::GetAxisDeterminant(convention)};
            EXPECT_EQ(pseudo.X, 0);
            EXPECT_EQ(pseudo.Y, 0);
            EXPECT_EQ(pseudo.Z, determinant * ordinary.Z);
        }
    }

    TEST(HostConvention, ThreeConventionsProduceBitIdenticalWorldsAndResults)
    {
        HostGeometry::ReferenceWorld reference{};
        AddSceneKernel(reference);
        const std::uint64_t ReferenceHash{RunScenarioHash(reference)};
        std::printf("HOSTCONV kernel_reference_state_hash=%016llx\n", static_cast<unsigned long long>(ReferenceHash));

        const Contacts::HostConvention conventions[3]{
            Contacts::MakeUnityConvention(), Contacts::MakeGodotConvention(), Contacts::MakeUnrealConvention()};
        for (const Contacts::HostConvention& convention : conventions)
        {
            ASSERT_EQ(Contacts::ValidateConvention(convention), Contacts::HostConventionError::None);

            HostGeometry::ReferenceWorld reconstructed{};
            AddSceneHost(reconstructed, convention);

            EXPECT_EQ(std::memcmp(&reference, &reconstructed, sizeof(HostGeometry::ReferenceWorld)), 0)
                << "约定 det=" << Contacts::GetAxisDeterminant(convention);

            const std::uint64_t ConventionHash{RunScenarioHash(reconstructed)};
            std::printf("HOSTCONV det=%d convention_state_hash=%016llx\n",
                        Contacts::GetAxisDeterminant(convention),
                        static_cast<unsigned long long>(ConventionHash));
            EXPECT_EQ(ConventionHash, ReferenceHash);
        }
    }

    TEST(HostConvention, OrdinaryVectorRoundTripIsLossless)
    {
        const Contacts::HostConvention conventions[3]{
            Contacts::MakeUnityConvention(), Contacts::MakeGodotConvention(), Contacts::MakeUnrealConvention()};
        const std::int64_t samples[4][3]{
            {RawMeters(3), -RawMeters(2), RawQuarter(1)},
            {-RawQuarter(3), RawMeters(5), 0},
            {RawFraction(7, 4), RawFraction(1, 2), -RawMeters(9)},
            {0, 0, 0},
        };
        for (const Contacts::HostConvention& convention : conventions)
        {
            for (const auto& sample : samples)
            {
                const Contacts::RawVector3 host{
                    Contacts::TransformPositionToHost(convention, sample[0], sample[1], sample[2])};
                const Contacts::RawVector3 kernel{
                    Contacts::TransformPositionToKernel(convention, host.X, host.Y, host.Z)};
                EXPECT_EQ(kernel.X, sample[0]);
                EXPECT_EQ(kernel.Y, sample[1]);
                EXPECT_EQ(kernel.Z, sample[2]);
            }
        }
    }
}  // namespace Cbl::Tests
