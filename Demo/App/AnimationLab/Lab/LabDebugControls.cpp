// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabDebugControls.cpp
 * @brief 调试面板的运行期控制：物理/非物理切换、材质摩擦表与启动默认恢复。
 *
 * 与 LabTuning.cpp 分开：这里需要内核装配与参考世界，纯片段调参的单元测试只编译
 * LabTuning.cpp，不会拉进内核链接闭包。
 */

#include <AnimationLab/Lab/LabTuning.h>

#include <Demo/Kit/Scene/SceneCollision.h>

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>
#include <Cbl/Math/Quantization.h>

#include <algorithm>
#include <cstdint>

namespace Cbl::Demo::AnimationLab
{
    namespace HostGeometry = Cbl::Host::Geometry;

    namespace
    {
        /** 材质表里实际使用的条目数；场景只定义 0..5 六个 SurfaceId。 */
        constexpr std::uint32_t SurfaceMaterialCount{6U};

        /** @return 把摩擦系数写进内核参考世界时使用的定点编码。 */
        [[nodiscard]] std::uint16_t FrictionRaw(float InFriction) noexcept
        {
            const std::int64_t raw{
                Cbl::Kernel::Math::QuantizeToRawBits(static_cast<double>(InFriction), 32768.0, 0, 32767)};
            return static_cast<std::uint16_t>(std::clamp<std::int64_t>(raw, 0, 32767));
        }
    }  // namespace

    [[nodiscard]] LabKernelSettings MakeLabDebugKernelSettings(const LabApp& InApp) noexcept
    {
        const LabMoveConfig defaults{};
        LabKernelSettings settings{};
        settings.Enabled = true;
        settings.ContactGating = InApp.Settings.ContactGating;
        settings.MaterialFriction = InApp.Settings.MaterialFriction;
        settings.SlipGovernor = InApp.Settings.SlipGovernor;
        settings.FootLock = InApp.Settings.FootLock;
        settings.TraceContact = InApp.Settings.TraceContact;
        settings.PerFootSurfaceVelocity = InApp.Settings.PerFootSurfaceVelocity;
        settings.GroundFollow = InApp.Settings.GroundFollow;
        settings.SupportImpulse = InApp.Settings.SupportImpulse;
        settings.HeightMeters = static_cast<double>(defaults.HeightMeters);
        settings.StepHeightMeters = static_cast<double>(defaults.StepHeightMeters);
        settings.CapsuleRadiusMeters = static_cast<double>(defaults.RadiusMeters);
        return settings;
    }

    void SetLabMaterialFrictionMode(LabApp& InOutApp, bool InMaterialFriction) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        kernel.Settings.MaterialFriction = InMaterialFriction;
        if (!kernel.Ready)
        {
            return;
        }
        for (std::uint32_t material{0U}; material < SurfaceMaterialCount; ++material)
        {
            const auto surface{static_cast<Scene::SurfaceMaterial>(material)};
            const float friction{InMaterialFriction ? Scene::SceneCollision::FrictionOf(surface)
                                                    : static_cast<float>(kernel.Settings.PatternFriction)};
            const float kinetic{InMaterialFriction ? Scene::SceneCollision::KineticFrictionOf(surface)
                                                   : static_cast<float>(kernel.Settings.PatternFriction)};
            const float resistance{InMaterialFriction ? Scene::SceneCollision::ResistanceOf(surface) : 0.0F};
            kernel.MaterialFriction[material] = friction;
            kernel.MaterialKinetic[material] = kinetic;
            kernel.MaterialResistance[material] = resistance;
            (void)HostGeometry::SetMaterialFriction(kernel.World, material, FrictionRaw(friction));
        }
        // 步进输入持有的是参考世界的副本（避免逐 tick 复制 12 KB），改表后必须同步，
        // 否则求解层还在用旧摩擦，而 Lab 的力拆分已经用新表。
        kernel.StepInput.World = kernel.World;
    }

    void ApplyLabDebugSettings(LabApp& InOutApp) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        if (!kernel.Ready)
        {
            return;
        }
        const bool materialChanged{kernel.Settings.MaterialFriction != InOutApp.Settings.MaterialFriction};
        kernel.Settings.ContactGating = InOutApp.Settings.ContactGating;
        kernel.Settings.SlipGovernor = InOutApp.Settings.SlipGovernor;
        kernel.Settings.PerFootSurfaceVelocity = InOutApp.Settings.PerFootSurfaceVelocity;
        kernel.Settings.FootLock = InOutApp.Settings.FootLock;
        kernel.Settings.GroundFollow = InOutApp.Settings.GroundFollow;
        kernel.Settings.SupportImpulse = InOutApp.Settings.SupportImpulse;
        kernel.Settings.TraceContact = InOutApp.Settings.TraceContact;
        kernel.HostConfig.Ground.Enabled = kernel.Settings.GroundFollow;
        kernel.HostConfig.Ground.ProjectSupportNormal = kernel.Settings.SupportImpulse;
        if (materialChanged)
        {
            SetLabMaterialFrictionMode(InOutApp, InOutApp.Settings.MaterialFriction);
        }
    }

    [[nodiscard]] bool SetLabContactLocomotion(LabApp& InOutApp, bool InEnabled) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        if (InEnabled)
        {
            if (!kernel.Ready)
            {
                const LabKernelSettings settings{MakeLabDebugKernelSettings(InOutApp)};
                if (!InitializeLabKernel(InOutApp, settings))
                {
                    InOutApp.Settings.ContactLocomotion = false;
                    kernel.Active = false;
                    return false;
                }
            }
            kernel.Active = true;
            InOutApp.Settings.ContactLocomotion = true;
            ApplyLabDebugSettings(InOutApp);
            SetLabMaterialFrictionMode(InOutApp, InOutApp.Settings.MaterialFriction);
            return true;
        }
        InOutApp.Settings.ContactLocomotion = false;
        kernel.Active = false;
        return false;
    }

    void ResetLabDebugState(LabApp& InOutApp) noexcept
    {
        InOutApp.Settings = InOutApp.StartupSettings;
        ResetLabClipTuning(InOutApp);
        InOutApp.FootDecals = LabFootDecalState{};
        ResetPivot(InOutApp);
        InOutApp.SecondaryLock.Reset();
        InOutApp.TurnPivotLock.Reset();
        InOutApp.Kernel.FollowThroughRemaining.fill(0.0F);
        if (InOutApp.Kernel.Ready)
        {
            // 启动默认也意味着清掉 §13.6 的累计窗口；否则 A/B 调参后旧的越界计数会留在面板里。
            ResetLabKernelSlipWindow(InOutApp);
            InOutApp.Kernel.Settings = InOutApp.StartupKernelSettings;
            InOutApp.Kernel.Settings.Enabled = true;
            InOutApp.Kernel.Active = InOutApp.Settings.ContactLocomotion;
            ApplyLabDebugSettings(InOutApp);
            SetLabMaterialFrictionMode(InOutApp, InOutApp.Settings.MaterialFriction);
        }
        else
        {
            // 启动时没装配内核（--mode internal-reference-animation / 装配失败）时不能声称物理位移。
            InOutApp.Settings.ContactLocomotion = false;
        }
    }
}  // namespace Cbl::Demo::AnimationLab
