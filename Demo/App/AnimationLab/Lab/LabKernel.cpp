// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabKernel.cpp
 * @brief 动画 Lab 内核位移层实现：世界装配、足部探针、接地门控与脚滑测量。
 *
 * 坐标约定：Demo 是 Y 上、模型原点在脚底；内核是 Z 上、状态位置在包含胶囊中心。
 * 两者只差一次轴序置换与一个竖直偏移 \c ModelOriginOffsetMeters，本文件是这条换算的
 * 唯一入口，避免各调用点各自加减半个身高。
 */

#include <AnimationLab/Lab/LabInternal.h>
#include <AnimationLab/Lab/LabTuning.h>

#include <Animation/FootLock.h>

#include <Demo/Animation/FootProbeFit.h>
#include <Demo/Kit/Scene/SceneCollision.h>

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Locomotion/ImpulseProfile.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Demo/Reference/Host/Backend/HostInput.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    namespace Contacts = Cbl::Kernel::Contacts;
    namespace Locomotion = Cbl::Kernel::Locomotion;
    namespace Physics = Cbl::Kernel::Physics;
    namespace Time = Cbl::Kernel::Time;
    namespace HostAnim = Cbl::Demo::Animation;

    namespace
    {
        constexpr double StandardGravityMps2{9.80665};

        /**
         * @brief 斜面球心抬升量的比例（1 = 正好把球底放回鞋底平面）。
         *
         * 取满值时接触点偏置消失得最干净（32° 位移漂移 0.365 → 0.124 m、屋脊横穿 0.002）。
         * 0.8 实测两项都更差（32° 直行 3.688 m / 漂移 0.536 m），因此保留满值；代价是
         * 去掉原先那 5.4 cm 的"伪穿透"，32° 直行行程随之降约 3%（见探针的 travel 门限注释）。
         */
        constexpr float kSphereSlopeLiftScale{1.0F};

        /** @brief 坡上横向阻尼与沿坡推进方向的最大夹角（rad）：0.50 约为 29 度。 */
        constexpr double MaxLateralDampingRadians{0.50};

        /** 足部子体表：趾盒与跟盒分别绑定，合起来才是“一只脚”。 */
        struct FootBoneBinding
        {
            const char* Primary;
            const char* Fallback;
            Contacts::ContactKind Kind;
            std::uint32_t FootIndex;
            bool Toe;
        };

        constexpr FootBoneBinding FootBoneBindings[4]{
            {"ball_l", "foot_l", Contacts::ContactKind::FootToe, 0U, true},
            {"foot_l", "ball_l", Contacts::ContactKind::FootHeel, 0U, false},
            {"ball_r", "foot_r", Contacts::ContactKind::FootToe, 1U, true},
            {"foot_r", "ball_r", Contacts::ContactKind::FootHeel, 1U, false},
        };

        /** @return 米 → 1/2^24 m 的定标整数（就近取整）。 */
        [[nodiscard]] std::int64_t RawFromMeters(double InMeters) noexcept
        {
            return HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(InMeters * 1000.0)), 1000);
        }

        [[nodiscard]] double MetersFromRaw(std::int64_t InRaw) noexcept
        {
            return Contacts::DequantizeContactPosition(InRaw);
        }

        /** @return 内核点（Z 上）→ Demo 世界点（Y 上），单位 m。 */
        [[nodiscard]] Anim::Vec3 KernelPointToDemo(const HostGeometry::KernelRaw3& InPoint) noexcept
        {
            return Anim::Vec3{static_cast<float>(MetersFromRaw(InPoint.X)),
                              static_cast<float>(MetersFromRaw(InPoint.Z)),
                              static_cast<float>(MetersFromRaw(InPoint.Y))};
        }

        /** @return 内核法线（Q0.15，Z 上）→ Demo 世界法线（Y 上）。 */
        [[nodiscard]] Anim::Vec3 KernelNormalToDemo(std::int16_t InX, std::int16_t InY, std::int16_t InZ) noexcept
        {
            return Anim::Vec3{static_cast<float>(Contacts::DequantizeNormalAxis(InX)),
                              static_cast<float>(Contacts::DequantizeNormalAxis(InZ)),
                              static_cast<float>(Contacts::DequantizeNormalAxis(InY))};
        }

        /** @return 模型空间旋转 → 内核系姿态（轴序置换 + 第三列取反，恢复真旋转）。 */
        [[nodiscard]] Math::Quat KernelOrientationOf(const Math::Quat& InModelRotation) noexcept
        {
            const glm::mat3 worldRotation{glm::mat3_cast(Math::SafeNormalize(InModelRotation))};
            glm::mat3 kernelRotation{worldRotation[0].x,
                                     worldRotation[0].z,
                                     worldRotation[0].y,
                                     worldRotation[1].x,
                                     worldRotation[1].z,
                                     worldRotation[1].y,
                                     worldRotation[2].x,
                                     worldRotation[2].z,
                                     worldRotation[2].y};
            kernelRotation[2] = -kernelRotation[2];
            return Math::SafeNormalize(glm::quat_cast(kernelRotation));
        }

        /** @return 胶囊半高（两球心到中心的距离），单位 m。 */
        [[nodiscard]] double CapsuleHalfHeight(const LabKernelSettings& InSettings) noexcept
        {
            return std::max(0.10, (InSettings.HeightMeters * 0.5) - InSettings.CapsuleRadiusMeters);
        }

        /** @return 状态位置（胶囊中心）相对模型原点（脚底）的竖直偏移，单位 m（负值）。 */
        [[nodiscard]] double MakeModelOriginOffset(const LabKernelSettings& InSettings) noexcept
        {
            return -(CapsuleHalfHeight(InSettings) + InSettings.CapsuleRadiusMeters);
        }

        /** @brief 把 authored 场景装进内核参考世界（与渲染读同一份 \c SceneCollision）。 */
        void BuildReferenceWorld(const Scene::SceneCollision& InCollision,
                                 const LabKernelSettings& InSettings,
                                 HostGeometry::ReferenceWorld& OutWorld,
                                 std::array<float, HostGeometry::MaxMaterialEntries>& OutMaterialFriction,
                                 std::array<float, HostGeometry::MaxMaterialEntries>& OutMaterialKinetic,
                                 std::array<float, HostGeometry::MaxMaterialEntries>& OutMaterialResistance,
                                 std::uint32_t& OutGroundCount) noexcept
        {
            OutWorld = HostGeometry::ReferenceWorld{};
            OutMaterialFriction.fill(static_cast<float>(InSettings.PatternFriction));
            OutMaterialKinetic.fill(static_cast<float>(InSettings.PatternFriction));
            OutMaterialResistance.fill(0.0F);
            OutGroundCount = 0U;

            std::vector<HostBackend::DemoGroundRegion> regions;
            InCollision.ForEachGroundRegion(
                [&regions](float InMinX,
                           float InMaxX,
                           float InMinZ,
                           float InMaxZ,
                           float InHeight,
                           Scene::SurfaceMaterial InMaterial)
                {
                    HostBackend::DemoGroundRegion region{};
                    region.MinX = RawFromMeters(static_cast<double>(InMinX));
                    region.MaxX = RawFromMeters(static_cast<double>(InMaxX));
                    region.MinY = RawFromMeters(static_cast<double>(InMinZ));
                    region.MaxY = RawFromMeters(static_cast<double>(InMaxZ));
                    region.Height = RawFromMeters(static_cast<double>(InHeight));
                    region.Material = static_cast<std::uint16_t>(InMaterial);
                    region.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
                    regions.push_back(region);
                });
            OutGroundCount = static_cast<std::uint32_t>(regions.size());

            std::vector<HostBackend::DemoWorldBox> sceneBoxes;
            InCollision.ForEachBox(
                [&sceneBoxes](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial InMaterial)
                {
                    HostBackend::DemoWorldBox box{};
                    box.Min = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InMin.x)),
                                                       RawFromMeters(static_cast<double>(InMin.z)),
                                                       RawFromMeters(static_cast<double>(InMin.y))};
                    box.Max = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InMax.x)),
                                                       RawFromMeters(static_cast<double>(InMax.z)),
                                                       RawFromMeters(static_cast<double>(InMax.y))};
                    box.Material = static_cast<std::uint16_t>(InMaterial);
                    box.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
                    sceneBoxes.push_back(box);
                });

            OutWorld = HostBackend::BuildDemoHostWorld(
                regions.data(), regions.size(), sceneBoxes.data(), sceneBoxes.size(), nullptr);

            // 三角面与盒体进**同一个**参考世界：坡体的顶面由三角面给出，侧面由内核坡度判据挡。
            if (InCollision.GetTriangleCount() > 0U)
            {
                const std::uint32_t mesh{
                    HostGeometry::AddMesh(OutWorld,
                                          OutWorld.BoxCount + 1U,
                                          static_cast<std::uint16_t>(Scene::SurfaceMaterial::Structure),
                                          static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
                if (mesh < HostGeometry::MaxGeometryMeshes)
                {
                    InCollision.ForEachTriangle(
                        [&OutWorld, mesh](const Math::Vec3& InA,
                                          const Math::Vec3& InB,
                                          const Math::Vec3& InC,
                                          Scene::SurfaceMaterial) noexcept
                        {
                            (void)HostGeometry::AddMeshTriangle(
                                OutWorld,
                                mesh,
                                HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InA.x)),
                                                         RawFromMeters(static_cast<double>(InA.z)),
                                                         RawFromMeters(static_cast<double>(InA.y))},
                                HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InB.x)),
                                                         RawFromMeters(static_cast<double>(InB.z)),
                                                         RawFromMeters(static_cast<double>(InB.y))},
                                HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InC.x)),
                                                         RawFromMeters(static_cast<double>(InC.z)),
                                                         RawFromMeters(static_cast<double>(InC.y))});
                        });
                }
            }

            // 全局表面表：索引 = SurfaceId。每行只存 μ_s / μ_k / ρ 三个数（AAA 的
            // “材质一个 ID + 全局表”做法）；MaterialFriction 关闭时全部写设计牵引，
            // 地形差异因此只剩几何（对比 A/B 用）。
            for (std::uint32_t material = 0U; material < 6U; ++material)
            {
                const auto surface{static_cast<Scene::SurfaceMaterial>(material)};
                const float friction{InSettings.MaterialFriction ? Scene::SceneCollision::FrictionOf(surface)
                                                                 : static_cast<float>(InSettings.PatternFriction)};
                const float kinetic{InSettings.MaterialFriction ? Scene::SceneCollision::KineticFrictionOf(surface)
                                                                : static_cast<float>(InSettings.PatternFriction)};
                const float resistance{InSettings.MaterialFriction ? Scene::SceneCollision::ResistanceOf(surface)
                                                                   : 0.0F};
                OutMaterialFriction[material] = friction;
                OutMaterialKinetic[material] = kinetic;
                OutMaterialResistance[material] = resistance;
                (void)HostGeometry::SetMaterialFriction(OutWorld,
                                                        material,
                                                        static_cast<std::uint16_t>(Cbl::Kernel::Math::QuantizeToRawBits(
                                                            static_cast<double>(friction), 32768.0, 0, 32767)));
            }
        }

        /** @brief 装配 stand 形状组：躯干胶囊（只做包含层）+ 每只脚趾/跟两个接触盒。 */
        [[nodiscard]] bool AssembleFootProbes(
            LabApp& InOutApp,
            const LabKernelSettings& InSettings,
            HostBackend::DemoHostCharacterConfig& OutConfig,
            std::array<std::int32_t, HostBackend::MaxDemoProbes>& OutJoints,
            LabKernelState::FootProbeBinding* OutBindings,
            std::uint32_t& OutBindingCount,
            std::uint32_t& OutFootCount,
            std::array<std::uint8_t, HostBackend::MaxDemoProbes>& OutProbeFoot) noexcept
        {
            const Asset::GltfAsset& asset{InOutApp.Asset};
            OutBindingCount = 0U;
            OutFootCount = 0U;

            const auto findNode = [&asset](const char* InPrimary, const char* InFallback) noexcept -> std::int32_t
            {
                const std::int32_t primary{asset.FindNode(InPrimary)};
                return (primary >= 0) ? primary : asset.FindNode(InFallback);
            };

            // 骨架关节映射：探针跟随的是**动画关节**，不是资产节点；两者由蒙皮关节表对应。
            const std::vector<std::int32_t>& jointNodes{InOutApp.MotionAssets.JointNodes};
            const auto jointOf = [&jointNodes](std::int32_t InNode) noexcept -> std::int32_t
            {
                for (std::size_t joint{0U}; joint < jointNodes.size(); ++joint)
                {
                    if (jointNodes[joint] == InNode)
                    {
                        return static_cast<std::int32_t>(joint);
                    }
                }
                return -1;
            };

            HostBackend::DemoStandAssemblyInput standInput{};
            standInput.IncludeCapsule = true;
            standInput.CapsuleRole = Contacts::ProbeRole::Containment;
            standInput.CapsuleKind = Contacts::ContactKind::Hip;
            standInput.CapsuleRadiusMeters = InSettings.CapsuleRadiusMeters;
            standInput.CapsuleHalfHeightMeters = CapsuleHalfHeight(InSettings);
            standInput.ModelOriginOffsetMeters = MakeModelOriginOffset(InSettings);
            standInput.FootCount = 4U;

            for (std::size_t index{0U}; index < 4U; ++index)
            {
                const FootBoneBinding& binding{FootBoneBindings[index]};
                const std::int32_t node{findNode(binding.Primary, binding.Fallback)};
                const HostAnim::FootProbeFit fit{HostAnim::FitFootProbeBox(asset, node)};
                if (!fit.Valid)
                {
                    return false;
                }
                HostBackend::DemoFootSubBody& foot{standInput.Feet[index]};
                foot.BoneNode = node;
                foot.Kind = binding.Kind;
                foot.LocalCenter = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(fit.LocalCenter.x)),
                                                            RawFromMeters(static_cast<double>(fit.LocalCenter.y)),
                                                            RawFromMeters(static_cast<double>(fit.LocalCenter.z))};
                foot.ModelCenter = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(fit.ModelCenter.x)),
                                                            RawFromMeters(static_cast<double>(fit.ModelCenter.y)),
                                                            RawFromMeters(static_cast<double>(fit.ModelCenter.z))};
                foot.HalfExtents = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(fit.HalfExtents.x)),
                                                            RawFromMeters(static_cast<double>(fit.HalfExtents.y)),
                                                            RawFromMeters(static_cast<double>(fit.HalfExtents.z))};
                foot.LocalRotationX = Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.x));
                foot.LocalRotationY = Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.y));
                foot.LocalRotationZ = Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.z));
                foot.LocalRotationW = Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.w));
            }

            (void)HostBackend::BuildDemoStandProbes(standInput, OutConfig);

            // 探针 → 骨骼关节：躯干胶囊是根固定子体，关节为 -1；ProbeFoot 供推进/表面速度
            // 判断“这个盒子属于哪只脚”。
            OutJoints.fill(-1);
            for (std::uint8_t& foot : OutProbeFoot)
            {
                foot = 0xFFU;
            }
            for (std::uint32_t probe{0U}; probe < OutConfig.ProbeCount; ++probe)
            {
                const HostBackend::DemoContactProbe& entry{OutConfig.Probes[probe]};
                if (entry.BoneNode < 0)
                {
                    continue;
                }
                OutJoints[probe] = jointOf(entry.BoneNode);
                if (OutJoints[probe] < 0)
                {
                    return false;
                }
                for (const FootBoneBinding& binding : FootBoneBindings)
                {
                    if ((entry.Kind != binding.Kind) || (OutBindingCount >= 8U) ||
                        (entry.BoneNode != findNode(binding.Primary, binding.Fallback)))
                    {
                        continue;
                    }
                    LabKernelState::FootProbeBinding out{};
                    out.ProbeIndex = entry.ProbeIndex;
                    out.FootIndex = binding.FootIndex;
                    out.Toe = binding.Toe;
                    OutBindings[OutBindingCount++] = out;
                    OutProbeFoot[entry.ProbeIndex] =
                        static_cast<std::uint8_t>(std::min<std::uint32_t>(binding.FootIndex, 0xFEU));
                    OutFootCount = std::max(OutFootCount, binding.FootIndex + 1U);
                }
            }
            return (OutBindingCount >= 2U) && (OutFootCount >= 1U);
        }

        /**
         * @brief 用最终显示姿态的关节矩阵写本帧探针偏移（状态位置相对，内核系）。
         *
         * 同时给出每个跟骨骼探针的**接触面速度**：脚在模型空间里向后走（支撑相），
         * 世界里的地面相对脚就是向前走——把脚相对身体的速度取反写进表面速度，摩擦
         * 才作用在真实滑移上。脚与地面同步时摩擦为零，身体跑得比步幅快时摩擦把
         * 速度差按 μ·N 拉回来。
         */
        void WriteProbeOffsets(LabApp& InOutApp, float InDeltaSeconds) noexcept
        {
            LabKernelState& kernel{InOutApp.Kernel};
            HostBackend::DemoStepInput& step{kernel.StepInput};
            step.ProbeOffsetCount = 0U;
            const std::size_t jointCount{InOutApp.JointMatrices.size()};
            (void)InDeltaSeconds;
            // **探针偏移必须是世界轴**：显示姿态的关节矩阵在模型空间求值（模型前向 = +Z），
            // 机身朝向由 c Movement.Yaw 在渲染时施加。把模型空间的盒中心直接当代价偏移写进
            // 内核，等于把"前向"当成了"侧向"：平地看不出差别（地面水平），坡面 / 台阶上偏差
            // 正好落在高度变化最大的方向上——奔跑的大跨步（0.6–0.8 m）因此把脚盒放到坡面
            // 上方 0.4 m，接触层一个点都探不到，上坡的推进力随之整段丢失。关节坐标系里的
            // 盒姿态同理，必须一起转。
            const float yawCos{std::cos(InOutApp.Movement.Yaw)};
            const float yawSin{std::sin(InOutApp.Movement.Yaw)};
            // 绕 +Y 转 yaw 的点变换矩阵：x' = x·cos + z·sin，z' = −x·sin + z·cos。
            const glm::mat3 yawMatrix{yawCos, 0.0F, -yawSin, 0.0F, 1.0F, 0.0F, yawSin, 0.0F, yawCos};
            std::uint32_t stanceCount{0U};
            for (const LabFootContact& foot : kernel.Feet)
            {
                stanceCount += foot.Stance ? 1U : 0U;
            }
            for (std::uint32_t probe{0U};
                 (probe < kernel.HostConfig.ProbeCount) && (step.ProbeOffsetCount < HostBackend::MaxDemoProbes);
                 ++probe)
            {
                const HostBackend::DemoContactProbe& entry{kernel.HostConfig.Probes[probe]};
                const std::int32_t joint{kernel.ProbeJoints[probe]};
                HostBackend::DemoProbePosition position{};
                position.ProbeIndex = entry.ProbeIndex;
                if (joint < 0)
                {
                    // 根固定子体（躯干胶囊）：偏移就是装配期写下的状态相对量。
                    position.Offset = entry.Offset;
                    step.ProbeOffsets[step.ProbeOffsetCount++] = position;
                    continue;
                }
                if (static_cast<std::size_t>(joint) >= jointCount)
                {
                    continue;
                }
                const Math::Mat4& bone{InOutApp.JointMatrices[static_cast<std::size_t>(joint)]};
                const Math::Vec4 local{static_cast<float>(MetersFromRaw(entry.LocalOffset.X)),
                                       static_cast<float>(MetersFromRaw(entry.LocalOffset.Y)),
                                       static_cast<float>(MetersFromRaw(entry.LocalOffset.Z)),
                                       1.0F};
                Math::Vec4 model{bone * local};
                // **接触几何取运行时骨架，不取显示姿态**：显示姿态里的逐脚 IK（抬脚量、脚掌
                // 俯仰、坡上早期锚定）只服务观感，把它喂回内核会让接触探针随步态相位横向
                // 挪动——实测 32° 坡直行每 3 m 横漂 0.28 m（关掉接地时 0.001 m）。
                // 做法：把显示姿态下的探针中心退回**关节局部**坐标，再用运行时姿态的关节
                // 全局变换送出；两步的逆绑定互相抵消，因此不需要资产的 InverseBind。
                // 探针是球（DemoContactProbe::Shape == Sphere），朝向不参与接触，故只换位置。
                {
                    const Anim::Pose& runtimePose{InOutApp.MotionRuntime.GetFinalPose()};
                    const Anim::Pose& displayPose{InOutApp.DisplayPose};
                    const std::size_t jointIndex{static_cast<std::size_t>(joint)};
                    if (runtimePose.IsValid(InOutApp.JointMatrices.size()) &&
                        displayPose.IsValid(InOutApp.JointMatrices.size()) &&
                        (jointIndex < runtimePose.Global.size()) && (jointIndex < displayPose.Global.size()))
                    {
                        const Anim::Transform& displayed{displayPose.Global[jointIndex]};
                        const Anim::Transform& runtime{runtimePose.Global[jointIndex]};
                        const Anim::Vec3 shown{model.x, model.y, model.z};
                        const Anim::Vec3 inJoint{
                            Anim::Rotate(Anim::Conjugate(displayed.Rotation), shown - displayed.Translation)};
                        const Anim::Vec3 tracked{runtime.Translation + Anim::Rotate(runtime.Rotation, inJoint)};
                        // **水平取运行时、竖直取显示**。纯运行时（X/Y/Z 全换）实测把上坡的接触
                        // 整个丢掉：authored 的脚在坡面**以下** 20–30 cm，探针钻进地里后内核
                        // 判不出可用支撑，32° 直行行程 4.28 → 1.78 m。竖直方向本来就不是
                        // "观感修正"——逐脚 IK 的抬脚量正是"脚实际站在坡面哪一层"的答案；
                        // 而水平方向的锚定/俯仰位移只是让画面对齐，正是它把接触探针横着拖走。
                        model = Math::Vec4{tracked.X, shown.Y, tracked.Z, 1.0F};
                    }
                }
                Math::Vec3 worldModel{
                    (model.x * yawCos) + (model.z * yawSin), model.y, (-model.x * yawSin) + (model.z * yawCos)};
                // ===== 球探针的斜面接触点偏置 =====
                // 球与斜面接触时，切点的**竖直**距离是 r/cosθ（不是 r），球心正下方因此比切点
                // 高 r·(1/cosθ − 1)——32°、r = 0.11 m 时 5.4 cm。内核拿到的接触点于是落在
                // 鞋底平面的下方、沿法线偏向坡的下坡侧，接触反作用力带上横向分量，身体被推着
                // 横走（实测 32° 直行每 3 m 漂 0.28–0.37 m）。把球心沿支撑法线**竖直**抬起
                // 同样的量，球底重新落在鞋底平面上；平地上这项恒为 0（逐位不变）。
                {
                    const double radius{MetersFromRaw(entry.RadiusRaw)};
                    double supportNormalZ{1.0};
                    if (radius > 0.0)
                    {
                        for (std::uint32_t support{0U}; support < kernel.Character.SubBodySupport.Count; ++support)
                        {
                            const HostBackend::DemoSubBodySupport& sample{
                                kernel.Character.SubBodySupport.Entries[support]};
                            if ((sample.ProbeIndex == entry.ProbeIndex) && (sample.HasSupport != 0U))
                            {
                                supportNormalZ = Contacts::DequantizeNormalAxis(sample.NormalZ);
                                break;
                            }
                        }
                    }
                    if ((radius > 0.0) && (supportNormalZ > 0.30) && (supportNormalZ < 0.995))
                    {
                        worldModel.y +=
                            static_cast<float>(radius * ((1.0 / supportNormalZ) - 1.0) * kSphereSlopeLiftScale);
                    }
                }
                position.Offset = HostBackend::MakeStateRelativeProbeOffset(static_cast<double>(worldModel.x),
                                                                            static_cast<double>(worldModel.y),
                                                                            static_cast<double>(worldModel.z),
                                                                            kernel.ModelOriginOffsetMeters);

                // 表面速度：只有**步态支撑相**的脚是传送带，取请求速度；摆动/刚擦地但
                // 还没进入 Support 的脚取身体速度（相对滑移为 0），不参与推进也不拖拽。
                // 旧实现把所有探针都写成请求速度：脚还没踩实，身体就被“地面传送带”
                // 拉着走，主动冲量还没开始前脚已经在滑，这正是发力前摇对不上动画的来源。
                // 落地首帧仍不写 0：非支撑脚取身体速度，避免 μ·N 把 2.8 m/s 一 tick 刹停。
                const std::uint32_t footIndex{(probe < kernel.ProbeFoot.size()) ? kernel.ProbeFoot[probe] : 0xFFU};
                const bool driving{(footIndex != 0xFFU) && (footIndex < kernel.FootCount) &&
                                   kernel.Feet[footIndex].Stance};
                const Math::Vec3 requestVelocity{InOutApp.Movement.RequestedVelocity};
                const bool stopping{(requestVelocity.x * requestVelocity.x) + (requestVelocity.z * requestVelocity.z) <
                                    1.0e-4F};
                // 落脚第一帧只建立接触：表面速度仍跟随身体，不让传送带先把身体拖走。
                // 之后完全由实际 StanceTicks（动画支撑时间）决定发力前摇，不再用输入保持时间。
                const bool stanceReady{driving && (kernel.Feet[footIndex].StanceTicks > 1U)};
                // 支撑脚：每个探针给它自己的 -FootModelVelocity 作为表面速度，
                // 内核因此按真实脚速分别求摩擦/接触力，而不是把所有脚当成同一个
                // 身体速度的传送带。这是双接触能独立结算的关键。
                Math::Vec3 stanceSurface{requestVelocity};
                // 直接力覆盖（调试直测）：不再给该腿写 authored 步幅的表面速度，
                // 否则地面“传送带”会把身体锁在原速度上，推进力只剩打滑、看起来不生效。
                const LabClipTuning* forceTuning{ActiveClipTuning(InOutApp)};
                const bool forceOverride{(forceTuning != nullptr) && (footIndex < 2U) &&
                                         (LegTuningForFoot(*forceTuning, footIndex).ForceNewtons >= 0.0F)};
                const bool sideInput{
                    (std::fabs(InOutApp.Movement.CleanInput.x) > 0.15F) &&
                    (std::fabs(InOutApp.Movement.CleanInput.x) > (std::fabs(InOutApp.Movement.CleanInput.y) * 1.20F))};
                // 坡上**不**混入 foot-model 速度：authored 片段在 8 向混合里的横向脚速会被
                // 当成"地面在动"，在 32° 上把身体往侧面推（实测 W 直行时出现 0.5–0.9 m/s
                // 的横向速度，最后从坡侧滑出去）。坡上地面速度只取请求方向；横向纠偏交给
                // 主动冲量与被动摩擦。
                const bool walkContact{kernel.Settings.PerFootSurfaceVelocity && !sideInput && (stanceCount >= 2U) &&
                                       !InOutApp.Movement.Sprint.Active() && !InOutApp.Movement.Intent.Braking &&
                                       !InOutApp.MotionReport.TransitionActive && !kernel.SlopeDrive &&
                                       (glm::length(InOutApp.Movement.Velocity) > 0.55F) &&
                                       (InOutApp.Movement.GaitTarget <= 1.5F)};
                if (walkContact && stanceReady && (kernel.FootValid[footIndex] != 0U))
                {
                    const Math::Vec3 modelFootVelocity{-kernel.FootModelVelocity[footIndex]};
                    const Math::Vec3 footSurface{(modelFootVelocity.x * yawCos) + (modelFootVelocity.z * yawSin),
                                                 0.0F,
                                                 (-modelFootVelocity.x * yawSin) + (modelFootVelocity.z * yawCos)};
                    stanceSurface = glm::mix(requestVelocity, footSurface, 0.25F);
                }
                // 非支撑脚：正常移动时跟随身体速度（不拖不推）；玩家请求停止/急停时
                // 取 0，让仍然接触地面的脚也参与制动。否则跑步腾空后只剩支撑脚能刹，
                // 快速换向会多滑半米。
                const Math::Vec3 bodySurface{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
                const Math::Vec3 surfaceVelocity{
                    InOutApp.Movement.WindupHold ? Math::Vec3{0.0F, 0.0F, 0.0F}
                                                 : (kernel.Settings.ContactImpulseDrive
                                                        ? bodySurface
                                                        : (stanceReady ? (forceOverride ? bodySurface : stanceSurface)
                                                                       : (stopping ? Math::Vec3{0.0F, 0.0F, 0.0F}
                                                                                   : InOutApp.Movement.Velocity)))};
                if ((surfaceVelocity.x * surfaceVelocity.x) + (surfaceVelocity.z * surfaceVelocity.z) > 1.0e-4F)
                {
                    position.SurfaceVelocity =
                        HostGeometry::KernelSurfaceVelocity{Contacts::QuantizeSurfaceVelocity(surfaceVelocity.x),
                                                            Contacts::QuantizeSurfaceVelocity(surfaceVelocity.z),
                                                            0};
                }
                const Math::Vec3 center{model.x, model.y, model.z};
                kernel.ProbeModelCenters[probe] = center;
                kernel.ProbeModelValid[probe] = 1U;

                glm::mat3 basis{bone};
                basis[0] = Math::SafeNormalize(basis[0], Math::Vec3{1.0F, 0.0F, 0.0F});
                basis[1] = Math::SafeNormalize(basis[1], Math::Vec3{0.0F, 1.0F, 0.0F});
                basis[2] = Math::SafeNormalize(basis[2], Math::Vec3{0.0F, 0.0F, 1.0F});
                const Math::Quat localRotation{
                    Math::FromXyzw(static_cast<float>(Contacts::DequantizeNormalAxis(entry.LocalRotationX)),
                                   static_cast<float>(Contacts::DequantizeNormalAxis(entry.LocalRotationY)),
                                   static_cast<float>(Contacts::DequantizeNormalAxis(entry.LocalRotationZ)),
                                   static_cast<float>(Contacts::DequantizeNormalAxis(entry.LocalRotationW)))};
                const Math::Quat kernelOrientation{
                    KernelOrientationOf(glm::quat_cast(yawMatrix * basis) * localRotation)};
                position.OrientationX = Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.x));
                position.OrientationY = Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.y));
                position.OrientationZ = Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.z));
                position.OrientationW = Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.w));
                step.ProbeOffsets[step.ProbeOffsetCount++] = position;
            }
        }

        /** @brief 由内核支撑表与接触预算刷新逐脚接地读数。 */
        void RefreshFootContacts(LabApp& InOutApp) noexcept
        {
            LabKernelState& kernel{InOutApp.Kernel};
            kernel.SupportedFootCount = 0U;
            for (LabFootContact& foot : kernel.Feet)
            {
                foot.Supported = false;
                foot.ToeSupported = false;
                foot.HeelSupported = false;
                foot.Touching = false;
                foot.KernelTouched = false;
                foot.LoadShare = 0.0F;
                foot.ClearanceMeters = 0.0F;
                foot.HasClearanceSample = false;
                foot.ContactClearance = 0.0F;
                foot.Friction = static_cast<float>(kernel.Settings.PatternFriction);
            }

            // 载荷份额 = 该子体的 N_k ÷ 参与集总和。预算条目已按 ContactKey 升序排列。
            double totalLoad{0.0};
            for (std::uint32_t index{0U}; index < kernel.Character.Budget.PointCount; ++index)
            {
                const Contacts::BudgetPoint& point{kernel.Character.Budget.Points[index]};
                if (point.GateOpen != 0U)
                {
                    totalLoad += static_cast<double>(point.NormalForceRaw);
                }
            }

            const HostBackend::DemoSubBodySupportTable& table{kernel.Character.SubBodySupport};
            for (std::uint32_t bindingIndex{0U}; bindingIndex < kernel.BindingCount; ++bindingIndex)
            {
                const LabKernelState::FootProbeBinding& binding{kernel.Bindings[bindingIndex]};
                if (binding.FootIndex >= Anim::MaxFeet)
                {
                    continue;
                }
                LabFootContact& foot{kernel.Feet[binding.FootIndex]};
                for (std::uint32_t supportIndex{0U}; supportIndex < table.Count; ++supportIndex)
                {
                    const HostBackend::DemoSubBodySupport& entry{table.Entries[supportIndex]};
                    if (entry.ProbeIndex != binding.ProbeIndex)
                    {
                        continue;
                    }
                    const float clearance{
                        static_cast<float>(MetersFromRaw(entry.ClearanceRaw) - MetersFromRaw(entry.VerticalHalfRaw))};
                    // 支撑面读数回答“脚下有什么面”，不是“有没有踩到”。要不要算接地必须
                    // 再看两件事：本帧内核是否真的接触（@c KernelContacted），或者鞋底盒底
                    // 已经进入容差。只看 @c HasSupport 会把抬起的摆动脚也算成接地的。
                    const bool touching{(entry.KernelContacted != 0U) ||
                                        (clearance <= kernel.Settings.ContactToleranceMeters)};
                    const bool supported{(entry.Confirmed != 0U) && (entry.HasSupport != 0U) && (entry.SlopeOK != 0U) &&
                                         touching};
                    foot.Touching = foot.Touching || touching;
                    foot.KernelTouched = foot.KernelTouched || (entry.KernelContacted != 0U);
                    if (!foot.HasClearanceSample || (clearance < foot.ClearanceMeters))
                    {
                        foot.ClearanceMeters = clearance;
                        foot.HasClearanceSample = true;
                    }
                    if (supported)
                    {
                        if (binding.Toe)
                        {
                            foot.ToeSupported = true;
                        }
                        else
                        {
                            foot.HeelSupported = true;
                        }
                        // 接触点取“更贴近地面”的那一端；趾端优先只在同样贴地时生效。
                        if (!foot.Supported || (entry.KernelContacted != 0U) || (clearance <= foot.ContactClearance))
                        {
                            foot.ContactWorld = KernelPointToDemo(entry.Point);
                            foot.NormalWorld = KernelNormalToDemo(entry.NormalX, entry.NormalY, entry.NormalZ);
                            foot.Material = entry.Material;
                            foot.ContactClearance = clearance;
                        }
                        foot.Supported = true;
                    }
                    break;
                }
                if (totalLoad > 0.0)
                {
                    for (std::uint32_t index{0U}; index < kernel.Character.Budget.PointCount; ++index)
                    {
                        const Contacts::BudgetPoint& point{kernel.Character.Budget.Points[index]};
                        if ((point.Key.ProbeIndex != binding.ProbeIndex) || (point.GateOpen == 0U))
                        {
                            continue;
                        }
                        foot.LoadShare += static_cast<float>(static_cast<double>(point.NormalForceRaw) / totalLoad);
                    }
                }
            }

            for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
            {
                LabFootContact& foot{kernel.Feet[footIndex]};
                if (!foot.Supported)
                {
                    continue;
                }
                ++kernel.SupportedFootCount;
                // μ 取**装配时写进内核世界的那张表**，不另查 SceneCollision：两个来源一旦
                // 分叉，HUD 的 μ 与内核摩擦锥就会各说各话。
                const std::size_t materialIndex{std::min<std::size_t>(static_cast<std::size_t>(foot.Material),
                                                                      kernel.MaterialFriction.size() - 1U)};
                foot.Friction = kernel.Settings.MaterialFriction ? kernel.MaterialFriction[materialIndex]
                                                                 : static_cast<float>(kernel.Settings.PatternFriction);
            }
        }

        /** @return 状态（胶囊中心）→ 模型原点（脚底）的 Demo 世界位置。 */
        [[nodiscard]] Math::Vec3 StateToModelOrigin(const LabKernelState& InKernel,
                                                    const Physics::CanonicalState& InState) noexcept
        {
            return Math::Vec3{static_cast<float>(Cbl::Kernel::Math::DequantizePosition(InState.PositionX)),
                              static_cast<float>(Cbl::Kernel::Math::DequantizePosition(InState.PositionZ) +
                                                 InKernel.ModelOriginOffsetMeters),
                              static_cast<float>(Cbl::Kernel::Math::DequantizePosition(InState.PositionY))};
        }

        /** @brief 预处理净接触冲量直接施加；身体速度只由 J/m 积分。 */
        void StepContactImpulseDrive(LabApp& InOutApp, double InDeltaSeconds) noexcept
        {
            LabKernelState& kernel{InOutApp.Kernel};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t clip{InOutApp.MotionReport.SelectedClip};
            const std::uint32_t frameIndex{InOutApp.MotionReport.SelectedFrame};
            const float yaw{InOutApp.Movement.Yaw};
            const Anim::Quat rotation{Anim::FromAxisAngle(Anim::UpAxis, yaw)};
            std::uint32_t localFrame{0U};
            const bool hasFrame{(clip < database.Clips.size()) && (frameIndex < database.Frames.size()) &&
                                (database.Frames[frameIndex].ClipIndex == clip)};
            if (hasFrame)
            {
                localFrame = frameIndex - database.Clips[clip].FirstFrame;
            }

            // 起步：循环动画的净冲量在稳态周期内互相抵消，必须给一个来自动画的
            // 初始速度（不是每 tick 的速度目标/上限）。之后只加净接触冲量。
            const Physics::VelocityVector before{Physics::GetVelocity(kernel.Character.State)};
            const float beforeSpeed{static_cast<float>(std::sqrt(before.X * before.X + before.Y * before.Y))};
            // 蓄力段不允许用动画接触事件给身体播种速度（会冒出 0.15 m/s 的起步漂移）。
            if (hasFrame && InOutApp.Movement.HasMoveInput && (beforeSpeed < 0.20F) && !InOutApp.Movement.WindupHold)
            {
                for (std::uint32_t foot{0U}; foot < kernel.FootCount; ++foot)
                {
                    if (const Anim::ContactEvent* event{database.FindContactEvent(clip, foot, localFrame)};
                        (event != nullptr) && (event->SpeedMps > 0.10F))
                    {
                        Math::Vec3 direction{
                            InOutApp.Movement.RequestedVelocity.x, 0.0F, InOutApp.Movement.RequestedVelocity.z};
                        if (glm::length(direction) < 0.05F)
                        {
                            const Anim::Vec3 body{Anim::Rotate(rotation, event->BodyVelocityLocal)};
                            direction = Math::Vec3{body.X, 0.0F, body.Z};
                        }
                        direction = glm::normalize(direction);
                        const Math::Vec3 seed{direction * event->SpeedMps};
                        kernel.Character.State = Physics::SetVelocity(
                            kernel.Character.State,
                            Physics::VelocityVector{static_cast<double>(seed.x), 0.0, static_cast<double>(seed.z)});
                        // SetVelocity 只改规范化状态；工位层的速度残差会把种子抵消。
                        // 清零残差并从状态重载，下一步才真的以 seed 速度起步。
                        kernel.Character.Working.PositionResidualX = 0.0;
                        kernel.Character.Working.PositionResidualY = 0.0;
                        kernel.Character.Working.PositionResidualZ = 0.0;
                        kernel.Character.Working.VelocityResidualX = 0.0;
                        kernel.Character.Working.VelocityResidualY = 0.0;
                        kernel.Character.Working.VelocityResidualZ = 0.0;
                        Physics::LoadFromCanonical(kernel.Character.State, kernel.Character.Working);
                        InOutApp.Movement.Velocity = seed;
                        break;
                    }
                }
            }

            // 先播种速度，再写探针表面速度：否则表面速度还是播种前的旧值，
            // 被动摩擦会把刚播下的速度按 μN 拉回去。
            WriteProbeOffsets(InOutApp, static_cast<float>(InDeltaSeconds));
            Math::Vec3 impulse{0.0F, 0.0F, 0.0F};
            float weightSum{0.0F};
            if (hasFrame)
            {
                // 双支撑时两只脚的锚点会给出相反的身体修正，互相抵消。
                // 每 tick 只让最低/最贴地的一只支撑脚驱动身体，另一只留给动画。
                std::uint32_t driveFoot{0xFFFFFFFFU};
                float lowestClearance{std::numeric_limits<float>::max()};
                for (std::uint32_t foot{0U}; foot < kernel.FootCount; ++foot)
                {
                    if (kernel.Feet[foot].Stance && kernel.Feet[foot].HasAnkleAnchor &&
                        (kernel.Feet[foot].ClearanceMeters < lowestClearance))
                    {
                        lowestClearance = kernel.Feet[foot].ClearanceMeters;
                        driveFoot = foot;
                    }
                }
                for (std::uint32_t foot{0U}; foot < kernel.FootCount; ++foot)
                {
                    if (foot != driveFoot)
                    {
                        continue;
                    }
                    // 脚锁约束：支撑脚的踝/腿根世界锚点固定，身体必须走到让踝回到锚点。
                    // 这是动画-only 的腿部约束近似，不依赖动画 COM 里的推进相。
                    if (!kernel.Feet[foot].Stance || !kernel.Feet[foot].HasAnkleAnchor)
                    {
                        continue;
                    }
                    const Anim::Vec3 ankleModel{kernel.AnkleModelPosition[foot].x,
                                                kernel.AnkleModelPosition[foot].y,
                                                kernel.AnkleModelPosition[foot].z};
                    const Anim::Vec3 ankleWorld{Anim::Rotate(rotation, ankleModel)};
                    const Math::Vec3 current{
                        InOutApp.Movement.Position.x + ankleWorld.X, 0.0F, InOutApp.Movement.Position.z + ankleWorld.Z};
                    const Anim::Vec3 anchor{kernel.Feet[foot].AnkleAnchorWorld};
                    const Math::Vec3 error{
                        current.x - static_cast<float>(anchor.X), 0.0F, current.z - static_cast<float>(anchor.Z)};
                    // 身体目标取预处理的踝线速度，不取运行时显示姿态的踝速度：
                    // 显示脚锁会把踝按住，形成“脚锁→踝速变小→身体更慢”的反馈。
                    Math::Vec3 desiredBody{0.0F, 0.0F, 0.0F};
                    if (const Anim::ContactFrame* frame{database.FindContactFrame(clip, foot, localFrame)};
                        frame != nullptr)
                    {
                        const Anim::Vec3 desired{Anim::Rotate(
                            rotation, Anim::Vec3{frame->BodyVelocityLocal.X, 0.0F, frame->BodyVelocityLocal.Z})};
                        desiredBody = Math::Vec3{desired.X, 0.0F, desired.Z};
                    }
                    const Math::Vec3 relative{static_cast<float>(before.X - desiredBody.x),
                                              0.0F,
                                              static_cast<float>(before.Y - desiredBody.z)};
                    const float inverseDelta{1.0F / std::max(static_cast<float>(InDeltaSeconds), 1.0e-4F)};
                    const Math::Vec3 correction{relative.x + (error.x * 0.02F * inverseDelta),
                                                0.0F,
                                                relative.z + (error.z * 0.02F * inverseDelta)};
                    const Math::Vec3 footJ{-correction.x * static_cast<float>(kernel.HostConfig.MassKilograms) * 0.15F,
                                           0.0F,
                                           -correction.z * static_cast<float>(kernel.HostConfig.MassKilograms) * 0.15F};
                    impulse += footJ;
                    weightSum += 1.0F;
                }
            }
            kernel.StrideFootCount = (weightSum > 0.0F) ? kernel.FootCount : 0U;
            kernel.StrideVelocity = InOutApp.Movement.Velocity;

            // 预处理净冲量原样走强制冲量通道：主动通道的能量投影会按功率预算
            // 缩放正冲量、却完整放行负冲量，均值零的振荡会被整流成净刹车。
            // 这里不缩放、不投影；速度只由 ΣJ/m 积分。
            const Math::Vec3 appliedImpulse{impulse};
            kernel.Character.PendingForced = Locomotion::ForcedMomentum{};
            kernel.Character.PendingForced.Impulse = Physics::ImpulseVector{
                static_cast<double>(appliedImpulse.x), static_cast<double>(appliedImpulse.z), 0.0};
            kernel.Character.PendingForced.DecayPerSecond = 0.0;
            impulse = Math::Vec3{0.0F, 0.0F, 0.0F};
            kernel.AvailableTractionNewtons = 0.0;
            kernel.AvailableAccelMps2 = 0.0;
            kernel.RequestedAccelMps2 = 0.0;
            kernel.AppliedAccelMps2 = 0.0;
            kernel.PropulsionAccelMps2 = 0.0;
            kernel.HostConfig.Solve.Budget = Locomotion::MakeContactBudgetConfig(
                kernel.HostConfig.MassKilograms, kernel.HostConfig.Gravity, 0.0, 0.0);
            kernel.HostConfig.Solve.PowerBudgetWatts = kernel.PowerBudgetWatts;
            kernel.HostConfig.Thrust = HostBackend::MakeThrustGrant(
                kernel.PowerBudgetWatts, std::max(1.0, kernel.HostConfig.PatternFriction * 6.0), 1U);
            kernel.StepInput.BaseImpulse =
                Physics::ImpulseVector{static_cast<double>(impulse.x), static_cast<double>(impulse.z), 0.0};
            kernel.StepInput.ChannelImpulseCount = 0U;
            kernel.StepInput.PowerBudgetWatts = kernel.PowerBudgetWatts;

            const HostBackend::DemoStepResult result{
                HostBackend::StepDemoHostCharacter(kernel.Character, kernel.HostConfig, kernel.StepInput)};
            kernel.ContactCount = result.ContactCount;
            kernel.ShapeSweepCount = result.ShapeSweepCount;
            kernel.SlideFlags = result.SlideFlags;
            kernel.Ground = result.Ground;
            kernel.ActiveTorqueZ = result.ActiveTorque.Z;
            InOutApp.Movement.Position = StateToModelOrigin(kernel, kernel.Character.State);
            const Physics::VelocityVector after{Physics::GetVelocity(kernel.Character.State)};
            InOutApp.Movement.Velocity = Math::Vec3{static_cast<float>(after.X), 0.0F, static_cast<float>(after.Y)};
            kernel.LastSpeedMps = static_cast<float>(std::sqrt(after.X * after.X + after.Y * after.Y));
            RefreshFootContacts(InOutApp);
        }

        [[nodiscard]] const Anim::Skeleton& LabSkeleton(const LabApp& InApp) noexcept
        {
            return InApp.MotionMatchingReady ? InApp.MotionRuntime.GetDatabase().SkeletonData
                                             : InApp.MotionAssets.Skeleton;
        }
    }  // namespace

    [[nodiscard]] bool IsLabKernelActive(const LabApp& InApp) noexcept
    {
        return InApp.Kernel.Ready && InApp.Kernel.Active;
    }

    [[nodiscard]] bool InitializeLabKernel(LabApp& InOutApp, const LabKernelSettings& InSettings) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        kernel = LabKernelState{};
        kernel.Settings = InSettings;
        if (!InSettings.Enabled)
        {
            return false;
        }

        kernel.ModelOriginOffsetMeters = MakeModelOriginOffset(InSettings);
        std::uint32_t groundCount{0U};
        BuildReferenceWorld(InOutApp.Scene.GetCollision(),
                            InSettings,
                            kernel.World,
                            kernel.MaterialFriction,
                            kernel.MaterialKinetic,
                            kernel.MaterialResistance,
                            groundCount);
        if (kernel.World.BoxCount == 0U)
        {
            std::fprintf(stderr, "kernel locomotion: reference world is empty\n");
            return false;
        }

        kernel.HostConfig = HostBackend::MakeDemoHostCharacterConfig(InSettings.MassKilograms);
        std::uint32_t footCount{0U};
        if (!AssembleFootProbes(InOutApp,
                                InSettings,
                                kernel.HostConfig,
                                kernel.ProbeJoints,
                                kernel.Bindings.data(),
                                kernel.BindingCount,
                                footCount,
                                kernel.ProbeFoot))
        {
            std::fprintf(stderr, "kernel locomotion: foot probe assembly failed\n");
            return false;
        }
        kernel.FootCount = footCount;
        const Anim::Skeleton& soleSkeleton{LabSkeleton(InOutApp)};
        for (std::uint32_t foot{0U};
             (foot < kernel.FootCount) && (foot < soleSkeleton.Feet.size()) && (foot < Anim::MaxFeet);
             ++foot)
        {
            kernel.SoleFrames[foot] = Anim::ComputeFootSoleFrame(soleSkeleton, soleSkeleton.Feet[foot]);
        }

        // 设计牵引从地形材质来：alpha = 0 时 B_eff = B_actual = Σ μ_k·N_k，没有接地就没有推进。
        kernel.HostConfig.Pattern.Alpha = 0.0;
        kernel.HostConfig.Pattern.MuPattern = InSettings.PatternFriction;
        kernel.HostConfig.PatternFriction = InSettings.PatternFriction;
        kernel.HostConfig.MassKilograms = InSettings.MassKilograms;
        kernel.HostConfig.Gravity = StandardGravityMps2;
        kernel.HostConfig.Solve.DeltaSeconds = Time::GetDeltaSeconds(kernel.HostConfig.Delta);
        kernel.HostConfig.Solve.Budget =
            Locomotion::MakeContactBudgetConfig(InSettings.MassKilograms, StandardGravityMps2, 0.0, 0.0);
        kernel.HostConfig.Support.MaxStepHeight =
            static_cast<std::uint32_t>(RawFromMeters(InSettings.StepHeightMeters));
        // 身体高度由**支撑面**决定，而不是胶囊底部球面：坡面不再把身体沿法线抬起（32° 坡上
        // 球面切点比中线高 5.4 cm），台阶上也不会在踢面棱前 0.27 m 就被顶住。
        // 可站立面不进包含层阻挡 + 水平扫掠后向下吸附一次，与内核抬步（抬满台阶高再下扫）互补：
        // 抬步负责越过踢面，吸附负责精确落到踏面。
        kernel.HostConfig.Ground.Enabled = InSettings.GroundFollow;
        kernel.HostConfig.Ground.ProjectSupportNormal = InSettings.SupportImpulse;
        kernel.HostConfig.Ground.WalkableCosRaw = kernel.HostConfig.Support.MaxSlopeCosRaw;
        kernel.HostConfig.Ground.ProbeUpRaw = static_cast<std::int64_t>(kernel.HostConfig.Support.MaxStepHeight);
        kernel.HostConfig.Ground.ProbeDownRaw = HostBackend::DefaultGroundProbeDownRaw;
        // 支撑面读数改由**内核接触**提供（同一世界、同一点、同一帧）：Lab 不再对每只脚
        // 额外做一次向下扫掠。内核接触点就是脚真的踩到的那一点，接地门控与支撑平面都读它。
        kernel.HostConfig.SupportProbeRangeRaw = 0;
        kernel.StepInput = HostBackend::DemoStepInput{};
        // 参考世界装配后不可变：这里绑一次，步进循环里不再逐 tick 复制（ReferenceWorld
        // 约 12 KB，按值复制是热路径上纯浪费的带宽）。重建世界时必须同时重绑。
        kernel.StepInput.World = kernel.World;

        // 主动通道的功率预算：P = m · a · v。取设计加速度与目标速率，避免 ProjectEnergy 把
        // 正常加速度当成超额能量整条撤销。
        kernel.PowerBudgetWatts = InSettings.PowerPerKilogram * InSettings.MassKilograms;
        kernel.HostConfig.Thrust =
            HostBackend::MakeThrustGrant(kernel.PowerBudgetWatts, std::max(1.0, InSettings.PatternFriction * 6.0), 1U);

        kernel.Feet = {};
        kernel.SlipTrackers = {};
        kernel.SlipContactPoint.fill(0xFFFFFFFFU);
        kernel.FootCount = std::min<std::uint32_t>(kernel.FootCount, Anim::MaxFeet);

        // 初始状态：胶囊中心 = 模型原点 + 半身高。水平位置沿用 Movement（出生点已落地）。
        Physics::CanonicalStateSpec spec{};
        spec.PositionX = static_cast<double>(InOutApp.Movement.Position.x);
        spec.PositionY = static_cast<double>(InOutApp.Movement.Position.z);
        spec.PositionZ = static_cast<double>(InOutApp.Movement.Position.y) - kernel.ModelOriginOffsetMeters;
        spec.MassKilograms = InSettings.MassKilograms;
        kernel.Character.State = Physics::MakeCanonicalState(spec);
        kernel.Character.StepIndex = 0U;

        kernel.Ready = true;
        kernel.Active = true;

        std::printf("kernel locomotion: scene=%s mass=%.1f kg radius=%.2f m probes=%u feet=%u ground=%u boxes=%u "
                    "triangles=%zu originOffset=%.3f m\n",
                    ToString(InOutApp.SceneKind),
                    InSettings.MassKilograms,
                    InSettings.CapsuleRadiusMeters,
                    kernel.HostConfig.ProbeCount,
                    kernel.FootCount,
                    groundCount,
                    kernel.World.BoxCount,
                    InOutApp.Scene.GetCollision().GetTriangleCount(),
                    kernel.ModelOriginOffsetMeters);
        (void)std::fflush(stdout);
        return true;
    }

    void ResetLabKernelSlipWindow(LabApp& InOutApp) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        kernel.SlipAccumulator = Cbl::Kernel::Coupling::FootSlipAccumulator{};
        kernel.SlipSample = Cbl::Kernel::Coupling::FootSlipSample{};
        kernel.CodeDistanceMeters = 0.0;
        kernel.AnimationDistanceMeters = 0.0;
        kernel.BodyDistanceMeters = 0.0;
        kernel.SlipDistanceMeters = 0.0;
        kernel.SlipAlarmWindows = 0U;
        kernel.DistanceSlipRatio = 1.0;
        kernel.MaxSlipMeters = 0.0F;
        kernel.MeanSlipMeters = 0.0F;
        kernel.MaxPeakSlipMeters = 0.0F;
        kernel.MaxSlipSpeedMps = 0.0F;
        kernel.MaxSlipRatio = 0.0F;
        kernel.MeanSlipRatio = 0.0F;
        kernel.SlipSampleCount = 0U;
        kernel.SlipGateEligibleCount = 0U;
        kernel.SlipTeleportCount = 0U;
        kernel.SlipRollCount = 0U;
        kernel.SlipLimitEffectiveMeters = std::max(0.0F, kernel.Settings.PerLegSlipLimitMeters);
        kernel.FootWorldSlipMps = 0.0F;
        kernel.FootSlipRatio = 0.0F;
        // 探针的测量窗口从当前姿势重新建锚：保留旧锚点会把窗口开始前已累计的峰值
        // 带进来（预热段一次 5 cm 落脚会让整个窗口看起来一直超标）。清锚点后下一
        // 帧从当前接触点重新开始，宽限期照常生效。
        kernel.SlipTrackers = {};
        kernel.SlipContactPoint.fill(0xFFFFFFFFU);
        for (LabFootContact& foot : kernel.Feet)
        {
            foot.SlipMeters = 0.0F;
            foot.PeakSlipMeters = 0.0F;
            foot.SlipPlantTicks = 0U;
            foot.SlipGateEligible = false;
            foot.SlipTeleported = false;
            foot.SlipRollSwitch = false;
            foot.SlipTeleportCount = 0U;
            foot.SlipRollCount = 0U;
            foot.SlipSpeedMps = 0.0F;
            foot.SlipRatio = 0.0F;
            foot.SlipSampleValid = false;
            foot.HasAnkleAnchor = false;
        }
        kernel.PreviousBodyPosition = Anim::Vec3{InOutApp.Movement.Position.x, 0.0F, InOutApp.Movement.Position.z};
    }

    void SyncLabKernelFromMovement(LabApp& InOutApp) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        if (!kernel.Ready)
        {
            return;
        }
        kernel.Character.State.PositionX =
            Cbl::Kernel::Math::QuantizePosition(static_cast<double>(InOutApp.Movement.Position.x));
        kernel.Character.State.PositionY =
            Cbl::Kernel::Math::QuantizePosition(static_cast<double>(InOutApp.Movement.Position.z));
        kernel.Character.State.PositionZ = Cbl::Kernel::Math::QuantizePosition(
            static_cast<double>(InOutApp.Movement.Position.y) - kernel.ModelOriginOffsetMeters);
        // 传送/落位不继承上一段的速度：不归零的话，探针换场景或重置后的前几步已经带着
        // 上一段 1.5 m/s 的动量，摩擦 A/B 与接地门控读数都会失真。
        kernel.Character.State = Physics::SetVelocity(kernel.Character.State, Physics::VelocityVector{0.0, 0.0, 0.0});
        kernel.Character.Snapshot = Contacts::CollisionSnapshot{};
        kernel.Character.PreviousSnapshot = Contacts::CollisionSnapshot{};
        kernel.Character.Budget = Contacts::ContactBudget{};
        // 地面跟随的"上一步是否站在地上"同样属于旧位置：传送/落位后必须重新判定，否则
        // 新位置的第一 tick 会拿旧位置的可站立面放行包含层扫掠。
        kernel.Character.Ground = HostBackend::DemoGroundState{};
        kernel.SpeedScale = 1.0F;
        kernel.ProbeModelCenters.fill(Math::Vec3{0.0F, 0.0F, 0.0F});
        kernel.ProbeModelValid.fill(0U);
        kernel.FootModelPosition.fill(Math::Vec3{0.0F, 0.0F, 0.0F});
        kernel.FootModelVelocity.fill(Math::Vec3{0.0F, 0.0F, 0.0F});
        kernel.FootValid.fill(0U);
        kernel.AnkleModelPosition.fill(Math::Vec3{0.0F, 0.0F, 0.0F});
        kernel.AnkleModelVelocity.fill(Math::Vec3{0.0F, 0.0F, 0.0F});
        kernel.AnkleValid.fill(0U);
        kernel.ToeModelPosition.fill(Math::Vec3{0.0F, 0.0F, 0.0F});
        kernel.ToeModelVelocity.fill(Math::Vec3{0.0F, 0.0F, 0.0F});
        kernel.ToeValid.fill(0U);
        kernel.StrideVelocity = Math::Vec3{0.0F, 0.0F, 0.0F};
        kernel.StrideFootCount = 0U;
        kernel.SlipDistanceMeters = 0.0;
        kernel.BodyDistanceMeters = 0.0;
        kernel.PreviousBodyPosition = Anim::Vec3{InOutApp.Movement.Position.x, 0.0F, InOutApp.Movement.Position.z};
        for (LabFootContact& foot : kernel.Feet)
        {
            foot.SlipMeters = 0.0F;
            foot.PeakSlipMeters = 0.0F;
            foot.SlipPlantTicks = 0U;
            foot.SlipGateEligible = false;
            foot.SlipTeleported = false;
            foot.SlipRollSwitch = false;
            foot.SlipTeleportCount = 0U;
            foot.SlipRollCount = 0U;
            foot.SlipSpeedMps = 0.0F;
            foot.SlipRatio = 0.0F;
            foot.SlipSampleValid = false;
            foot.RequestedForceNewtons = 0.0F;
            foot.BodyForceNewtons = 0.0F;
            foot.ForceCharge = 1.0F;
            foot.SlipLimitMeters = std::max(0.0F, kernel.Settings.PerLegSlipLimitMeters);
        }
        kernel.SlipTrackers = {};
        kernel.SlipContactPoint.fill(0xFFFFFFFFU);
        kernel.MaxSlipMeters = 0.0F;
        kernel.MeanSlipMeters = 0.0F;
        kernel.MaxPeakSlipMeters = 0.0F;
        kernel.MaxSlipSpeedMps = 0.0F;
        kernel.MaxSlipRatio = 0.0F;
        kernel.MeanSlipRatio = 0.0F;
        kernel.SlipSampleCount = 0U;
        kernel.SlipGateEligibleCount = 0U;
        kernel.SlipTeleportCount = 0U;
        kernel.SlipRollCount = 0U;
        kernel.SlipLimitEffectiveMeters = std::max(0.0F, kernel.Settings.PerLegSlipLimitMeters);
        kernel.BrakeCoefficientEffective = kernel.Settings.BrakeCoefficient;
        kernel.FollowThroughRemaining.fill(0.0F);
        kernel.PropulsionAccelMps2 = 0.0;
        kernel.PropulsionForceNewtons = 0.0;
        kernel.ResistanceForceNewtons = 0.0;
        kernel.SlipForceNewtons = 0.0;
        kernel.SlipFraction = 0.0F;
        kernel.ResistanceFraction = 0.0F;
        kernel.ContactLagSeconds = 0.0F;
        kernel.WindupSeconds = 0.0F;
        kernel.ForceCharge = 1.0F;
        kernel.ForceWindupTicks = 0U;
        kernel.ForceWindupFoot = 0xFFFFFFFFU;
        kernel.CodeDistanceMeters = 0.0;
        kernel.AnimationDistanceMeters = 0.0;
        kernel.DistanceSlipRatio = 1.0;
        kernel.SlipAccumulator = Cbl::Kernel::Coupling::FootSlipAccumulator{};
        kernel.SlipSample = Cbl::Kernel::Coupling::FootSlipSample{};
        kernel.SlipAlarmWindows = 0U;
        kernel.FootWorldSlipMps = 0.0F;
        kernel.FootSlipRatio = 0.0F;
        kernel.PlaybackAlign = 1.0F;
        for (LabFootContact& foot : kernel.Feet)
        {
            foot.ContactTicks = 0U;
            foot.ContactLagSeconds = 0.0F;
        }
    }

    void StepLabKernelMovement(LabApp& InOutApp,
                               const Scene::SceneCollision& InCollision,
                               float InDeltaSeconds,
                               const LabMoveConfig& InConfig) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        if (!kernel.Ready || !kernel.Active)
        {
            return;
        }
        const double deltaSeconds{std::max(static_cast<double>(InDeltaSeconds), 1.0e-5)};

        // 起跑蓄力：查询目标仍是冲刺速度（动画选 Jog/Enter），但身体必须完全静止。
        // 只清请求不够——上一 tick 的冲量/接触残余会让身体继续漂 0.1–0.2 m/s；
        // 这里每个蓄力 tick 都把物理速度与残差清零。
        if (InOutApp.Movement.WindupHold)
        {
            kernel.Character.State =
                Physics::SetVelocity(kernel.Character.State, Physics::VelocityVector{0.0, 0.0, 0.0});
            kernel.Character.Working.VelocityResidualX = 0.0;
            kernel.Character.Working.VelocityResidualY = 0.0;
        }

        // 传送/重置/探针落位：Movement 被外部改写后与内核状态相差一整个身位，
        // 这时按 Movement 重建内核状态，而不是把角色拽回上一帧的位置。
        const Math::Vec3 kernelOrigin{StateToModelOrigin(kernel, kernel.Character.State)};
        const Math::Vec3 offset{InOutApp.Movement.Position - kernelOrigin};
        if (glm::length(offset) > 0.25F)
        {
            SyncLabKernelFromMovement(InOutApp);
        }

        if (kernel.Settings.ContactImpulseDrive)
        {
            StepContactImpulseDrive(InOutApp, deltaSeconds);
            return;
        }

        WriteProbeOffsets(InOutApp, InDeltaSeconds);

        // 逐片段调参：调试面板写的是**内核输入侧物理量**（N/s/deg/μ/比值），不是
        // 动画倍率。所有覆盖都用 -1 表示自动值，因此默认路径与原实现逐位一致。
        const LabClipTuning* clipTuning{ActiveClipTuning(InOutApp)};
        const auto legTuningOf = [clipTuning](std::uint32_t InFoot) noexcept -> const LabLegTuning&
        {
            static const LabLegTuning fallback{};
            return (clipTuning != nullptr) ? LegTuningForFoot(*clipTuning, InFoot) : fallback;
        };
        bool perLegForceOverrides{false};
        bool perLegWindupOverrides{false};
        bool perLegDirectionOverrides{false};
        bool perLegBrakeOverrides{false};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            const LabLegTuning& leg{legTuningOf(foot)};
            perLegForceOverrides = perLegForceOverrides || (leg.ForceNewtons >= 0.0F);
            perLegWindupOverrides = perLegWindupOverrides || (leg.WindupSeconds >= 0.0F);
            perLegDirectionOverrides = perLegDirectionOverrides || (std::fabs(leg.DirectionDegrees) > 1.0e-3F);
            perLegBrakeOverrides = perLegBrakeOverrides || (leg.BrakeCoefficient >= 0.0F);
        }
        // 后摇计时按腿独立：支撑相里重置为该腿的后摇值，离开支撑相后线性衰减；只有
        // 仍与地面接触的脚才允许继续出力（接触驱动不变，见下面的 forceEligible）。
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            const float followThrough{std::max(legTuningOf(footIndex).FollowThroughSeconds, 0.0F)};
            if (kernel.Feet[footIndex].Stance)
            {
                kernel.FollowThroughRemaining[footIndex] = followThrough;
            }
            else
            {
                kernel.FollowThroughRemaining[footIndex] =
                    std::max(0.0F, kernel.FollowThroughRemaining[footIndex] - InDeltaSeconds);
            }
        }

        // 纯侧移的支撑相很短，单帧鞋底速度与周期平均差别大；前向/对角则相反，
        // 用单帧尖峰会把对角片段拽停（实测 SA 掉到 0.08 m/s）。这里先判定，
        // 让权威层按步态选择速度源。
        const Math::Vec3 strideWish{InOutApp.Movement.Intent.WishDirection()};
        const float strideCos{std::cos(InOutApp.Movement.Yaw)};
        const float strideSin{std::sin(InOutApp.Movement.Yaw)};
        const float strideLocalX{(strideCos * strideWish.x) - (strideSin * strideWish.z)};
        const float strideLocalZ{(strideSin * strideWish.x) + (strideCos * strideWish.z)};
        const bool sideLocomotion{(std::fabs(strideLocalX) > 0.15F) &&
                                  (std::fabs(strideLocalX) > (std::fabs(strideLocalZ) * 1.20F))};

        // 移动状态权威快照：身体速度 + 当前主支撑脚 + 接触时间。输入不在这个结构里。
        LabMovementAuthority& authority{InOutApp.Movement.MovementAuthority};
        authority.BodyVelocity = InOutApp.Movement.Velocity;
        authority.HasSupport = false;
        authority.SupportFoot = 0xFFFFFFFFU;
        authority.ContactSeconds = 0.0F;
        authority.SupportModelVelocity = Math::Vec3{0.0F, 0.0F, 0.0F};
        float authorityLoad{0.0F};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            const LabFootContact& foot{kernel.Feet[footIndex]};
            if (!foot.Stance || (kernel.FootValid[footIndex] == 0U) || (foot.StanceTicks < 2U))
            {
                continue;
            }
            // 侧移取**本帧**鞋底速度（支撑相短，周期平均跟不上换脚）；前向/对角取
            // 接触事件平均（单帧尖峰会把对角步态拽停）。缺数据时互相兜底。
            //
            // 符号：@c FootModelVelocity 是鞋底在**模型空间**的速度，支撑相里脚相对身体
            // 向后走，因此身体的前进步幅是它的**相反数**。本文件其余三处（表面速度、
            // 双支撑校正、逐脚滑移）都已是这个口径；这里漏了取反，兜底路径给出的
            // "步幅速度"于是指向身后。平地看不出（脚速≈0 或走接触事件），坡上它在
            // 连续方向层生效时直接决定切平面方向：意图被判成下坡，重力前馈变成
            // 沿坡往下推、伺服目标速度也跟着错——整段上坡的推进力就是这样丢的。
            Math::Vec3 supportVelocity{kernel.FootModelVelocity[footIndex]};
            // 连续方向层显示的是 8 段加权姿态，主帧只是一条方向片段。用主帧的
            // 脚速当步幅方向，90° 换向时身体仍会被告知“向前跑”——姿态已经侧移，
            // 位移却还朝前，前向漂移与滑步都从这里来。连续层生效时步幅方向必须
            // 取**显示姿态**的支撑脚速度（FootModelVelocity，上一 tick 的最终姿态）。
            const bool continuousGait{InOutApp.MotionMatchingReady &&
                                      InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery)};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t clip{InOutApp.MotionReport.SelectedClip};
            const std::uint32_t frameIndex{InOutApp.MotionReport.SelectedFrame};
            if (!continuousGait && (clip < database.Clips.size()) && (frameIndex < database.Frames.size()) &&
                (database.Frames[frameIndex].ClipIndex == clip))
            {
                const std::uint32_t localFrame{frameIndex - database.Clips[clip].FirstFrame};
                const Anim::ContactEvent* event{database.FindContactEvent(clip, footIndex, localFrame)};
                const Anim::MotionFrame* frame{database.GetFrame(frameIndex)};
                const bool hasFrame{(frame != nullptr) && (footIndex < frame->FootCount)};
                if (sideLocomotion && hasFrame)
                {
                    const Anim::Vec3& velocity{frame->Feet[footIndex].VelocityLocal};
                    supportVelocity = Math::Vec3{velocity.X, velocity.Y, velocity.Z};
                }
                else if (event != nullptr)
                {
                    supportVelocity = Math::Vec3{-event->BodyVelocityLocal.X, 0.0F, -event->BodyVelocityLocal.Z};
                }
                else if (hasFrame)
                {
                    const Anim::Vec3& velocity{frame->Feet[footIndex].VelocityLocal};
                    supportVelocity = Math::Vec3{velocity.X, velocity.Y, velocity.Z};
                }
            }
            const float score{glm::length(supportVelocity)};
            if (!authority.HasSupport || (score > authorityLoad))
            {
                authority.HasSupport = true;
                authority.SupportFoot = footIndex;
                authority.ContactSeconds = static_cast<float>(foot.StanceTicks) * InDeltaSeconds;
                authority.SupportModelVelocity = -supportVelocity;
                authorityLoad = score;
            }
        }

        const Physics::VelocityVector velocity{Physics::GetVelocity(kernel.Character.State)};
        const double currentX{velocity.X};
        const double currentY{velocity.Y};
        const double currentZ{velocity.Z};

        // Run/Jog 非侧移由**支撑脚的实际步幅**驱动：鞋底在模型空间向后走多少，
        // 身体就走多少；腾空时没有支撑脚，请求速度等于当前速度（只保留惯性）。
        // Walk/侧移走输入目标 + 双支撑校正（见下）；为什么不让主脚速度当身体速度
        // 见 Docs/Architecture/Kernel.md 的 A/B 记录。
        Math::Vec3 requested{authority.HasSupport ? InOutApp.Movement.RequestedVelocity : InOutApp.Movement.Velocity};
        // Lean 快速转向（相机转向 / 冲刺大角度切向）：**请求速度**按状态意图的转速逐步
        // 转过去、保持当前速度大小，而不是直接请求目标方向——直接请求时伺服会把旧方向
        // 的分量当多余速度刹掉，135° 切向的向量和弦让身体速度在中点掉到 0.3 m/s。
        // 注意这里只处理**身体位移**：显示姿态的方向由连续方向层按意图当帧直切
        // （SnapAngleRadians + inertialization），不会跟着速度慢慢转。
        {
            const LabMoveState::LabSteeringIntent& intent{InOutApp.Movement.Steering};
            const float motionSpeed{
                static_cast<float>(std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y)))};
            const bool braking{InOutApp.Movement.Intent.Braking || (InOutApp.Movement.BrakeHoldSeconds > 0.0F)};
            if (intent.Valid && intent.FastTurn && !braking && (motionSpeed > 1.0F) && (intent.RateRadPerSec > 0.0F))
            {
                const float currentYaw{static_cast<float>(std::atan2(velocity.X, velocity.Y))};
                const float deltaYaw{static_cast<float>(std::remainder(intent.Yaw - currentYaw, 6.2831853F))};
                const float maxStep{intent.RateRadPerSec * InDeltaSeconds};
                const float steeredYaw{currentYaw + std::clamp(deltaYaw, -maxStep, maxStep)};
                requested = Math::Vec3{std::sin(steeredYaw) * motionSpeed, 0.0F, std::cos(steeredYaw) * motionSpeed};
            }
        }
        // Walk 稳定双支撑：用两只支撑脚的接触速度做加权校正，只在起步/输入边沿/
        // 冲刺/过渡之外启用，避免破坏前摇和输入缓冲。
        // 为什么不直接改成“主发力脚速度就是身体速度”见 Docs/Architecture/Kernel.md：
        // 原地八向片段在换向过渡中支撑脚速度滞后于输入方向，单脚约束会让身体朝向/位移对不上。
        //
        // **坡上必须关掉**：这条校正把身体请求拉向"支撑脚在模型空间的反速"，而坡上那只脚
        // 的速度里混着接地层的 IK（抬脚量 + 脚掌俯仰 + 早期锚定），方向不是步幅方向——
        // 32° 无输入侧向的直行实测每 3 m 横漂 0.25 m（用户报的"行走左右滑移"）。平地的脚
        // 速就是步幅本身，这条校正才有意义。
        const bool walkGaitForContact{!InOutApp.Movement.Sprint.Active() && !InOutApp.Movement.Sprint.Intent &&
                                      (InOutApp.Movement.GaitTarget <= 1.5F) && !InOutApp.Movement.Intent.Braking &&
                                      InOutApp.Movement.HasMoveInput && !InOutApp.MotionReport.TransitionActive &&
                                      // **坡上必须关掉**：这条校正把身体请求拉向"支撑脚在模型空间的反速"。
                                      // 平地那正好是步幅方向；坡上补步时动画可能已经是侧向片段
                                      // （`Walk_R/L`），脚的横摆速度于是被当成身体请求，叠上切平面驱动
                                      // 形成"越走越横、越横越切侧向片段"的自激——录像里速度与意图夹角
                                      // 均值 60°、峰值 102°。
                                      !kernel.SlopeDrive};
        if (walkGaitForContact)
        {
            Math::Vec3 contactSum{0.0F, 0.0F, 0.0F};
            float contactWeight{0.0F};
            std::uint32_t contactCount{0U};
            for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
            {
                const LabFootContact& foot{kernel.Feet[footIndex]};
                if (!foot.Stance || (kernel.FootValid[footIndex] == 0U) || (foot.StanceTicks < 6U))
                {
                    continue;
                }
                const float weight{std::max(0.01F, foot.LoadShare)};
                const Math::Vec3 modelVelocity{-kernel.FootModelVelocity[footIndex]};
                const float yawCos{std::cos(InOutApp.Movement.Yaw)};
                const float yawSin{std::sin(InOutApp.Movement.Yaw)};
                contactSum += Math::Vec3{(modelVelocity.x * yawCos) + (modelVelocity.z * yawSin),
                                         0.0F,
                                         (-modelVelocity.x * yawSin) + (modelVelocity.z * yawCos)} *
                              weight;
                contactWeight += weight;
                ++contactCount;
            }
            if ((contactCount >= 2U) && (contactWeight > 1.0e-4F))
            {
                const Math::Vec3 contactVelocity{contactSum / contactWeight};
                // 侧移：支撑相占空比高、两只脚几乎一直在地面上，输入目标只给方向、
                // 不保证鞋底在世界里静止；把支撑脚反速的权重从 0.5 提到 0.75，身体
                // 更跟实际步幅，种植脚的净漂移（--direction-probe 的 plantDrift）下降
                // （A 0.236→0.172 m）。权重 1.0 实测反而在换脚帧把身体拉偏（速度掉到
                // 0.48），所以保留 0.25 的输入目标。前向/对角仍 0.5。
                const float contactBlend{sideLocomotion ? 0.75F : 0.5F};
                requested = glm::mix(requested, contactVelocity, contactBlend);
            }
        }
        // 过渡状态：Run/Jog 非侧移已由支撑脚接触状态反推请求速度（movement-state
        // authority），腾空保持当前速度。Walk 仍保留输入目标；纯侧移 Jog 暂用
        // 主发力脚目标速度，避免双脚换步时两个支撑速度不同把身体拉偏。
        const bool runGait{(InOutApp.Movement.GaitTarget > 1.5F) || InOutApp.Movement.Sprint.Active()};
        // 纯侧移也走支撑脚步幅权威：侧移目标是整周期中位速度，逐 tick 的换脚/交叉
        // 支撑相会偏离它；用支撑脚瞬时速度才能把落地脚按住。
        // 侧移由输入层的**主发力脚速度表**驱动（1.0–1.3 m/s），不走步幅权威：
        // 单帧脚速会把身体拉到 2 m/s 以上，和主脚的实际踩踏速度脱节。
        // Enter 是一次性起跑片段，步幅权威从 Loop 才开始接管；否则 Enter 阶段会用
        // 还在 Walk/Idle 的支撑脚速度（约 0.1 m/s）盖掉冲刺输入，身体卡在起步速度。
        // 无移动输入时必须关掉步幅权威，否则支撑脚速度（5.5）会拖着身体不停，
        // 停步阶段永远进不了 Idle。
        // 收油减速的 Walk 按身体速度重定时：支撑脚速度 ≈ 身体速度，不能再当步幅
        // 权威（否则身体被“自己当前的脚速”锁住，减速变慢）。让位给输入请求。
        // 急停保持段（Intent.Braking / BrakeWalk）的契约是“请求 0、只制动”：步幅
        // 权威接管后会把 0 覆盖成支撑脚后扫速度（正向推进），这就是切向制动段
        // “腿还在跑、身体刹不住”的来源。保持段只走 μ/被动摩擦。
        const bool runStrideAuthority{!sideLocomotion && runGait && InOutApp.Movement.HasMoveInput &&
                                      (InOutApp.Movement.Sprint.Phase != LabSprintPhase::Enter) &&
                                      !InOutApp.Movement.GaitTransition && !InOutApp.Movement.Intent.Braking &&
                                      !InOutApp.Movement.Sprint.BrakeWalk};
        kernel.StrideFootCount = 0U;
        for (const LabFootContact& foot : kernel.Feet)
        {
            if (foot.Stance)
            {
                ++kernel.StrideFootCount;
            }
        }
        const std::uint32_t strideFoot{(runStrideAuthority && authority.HasSupport) ? authority.SupportFoot
                                                                                    : 0xFFFFFFFFU};
        if (runStrideAuthority)
        {
            if (strideFoot != 0xFFFFFFFFU)
            {
                const Math::Vec3 modelStride{authority.SupportModelVelocity};
                const float yawCosine{std::cos(InOutApp.Movement.Yaw)};
                const float yawSine{std::sin(InOutApp.Movement.Yaw)};
                const Math::Vec3 worldStride{(modelStride.x * yawCosine) + (modelStride.z * yawSine),
                                             0.0F,
                                             (-modelStride.x * yawSine) + (modelStride.z * yawCosine)};
                // 侧移支撑相只有 ~0.1 s，低通会把单帧脚速抹成周期平均，身体跟不
                // 上换脚；侧移直接取本帧速度。前向/对角仍用低通压尖峰。
                if (sideLocomotion)
                {
                    kernel.StrideVelocity = worldStride;
                }
                else
                {
                    // 0.012 s：转向时步幅方向变化要尽快写进请求速度，否则身体比动画
                    // 慢半拍、支撑脚在世界里横拖。旧值 0.05 s 实测转向脚滑 0.67–1.84，
                    // 0.012 s 降到 0.52–1.07；再短会把换脚尖峰带进身体速度（抖动）。
                    const float strideAlpha{1.0F - std::exp(-InDeltaSeconds / std::max(0.008F, 0.012F))};
                    kernel.StrideVelocity = glm::mix(kernel.StrideVelocity, worldStride, strideAlpha);
                }
            }
            else
            {
                // 腾空：没有支撑相，不请求推进；保持当前速度让惯性接管。
                // 例外：脚已经贴地（有接触）却没有任何 authored 支撑相——相位与姿态错位、
                // 刚落地或反向急停后的恢复帧。用输入请求把身体重新推动起来。
                kernel.StrideVelocity =
                    (kernel.SupportedFootCount > 0U) ? InOutApp.Movement.RequestedVelocity : InOutApp.Movement.Velocity;
            }
            requested = kernel.StrideVelocity;
            // 坡上**不**用步幅权威：方向与大小都取输入意图（authored 步幅速度）。
            // 坡上的提前接地把脚按在世界里，@c FootModelVelocity 于是变成"身体相对被
            // 按住的脚"的反馈量：方向可能指向身后（切平面因此被判成下坡、重力前馈
            // 变成往下推），大小又恒等于当前速度（目标=当前速度，自锁，加速不起来）。
            // 切平面伺服要的是"玩家想往哪儿跑"，那是输入意图，不是被锚住的脚的残差。
            if (runStrideAuthority && kernel.SlopeDrive)
            {
                requested = InOutApp.Movement.RequestedVelocity;
            }
        }
        else
        {
            kernel.StrideVelocity = requested;
        }
        if (InOutApp.Movement.WalkOneX && InOutApp.Movement.RootDistanceValid)
        {
            const float rootCap{InOutApp.Movement.RootDistanceMps * 1.02F};
            const float requestedSpeed{glm::length(Math::Vec3{requested.x, 0.0F, requested.z})};
            if ((requestedSpeed > rootCap) && (rootCap > 0.05F))
            {
                requested *= rootCap / requestedSpeed;
            }
        }
        // 相机转向的刹车入弯：请求速度按 a_turn / 需求角速度收住。步幅权威会把
        // 请求速度写成支撑脚速度（5.5 m/s），必须在它**之后**收，否则跑步里转视角
        // 时身体仍被要求按全速前进，接触力只能靠横向滑动去凑方向。
        if (InOutApp.Movement.TurnSpeedLimitMps > 0.0F)
        {
            const float limit{InOutApp.Movement.TurnSpeedLimitMps};
            const float requestedSpeed{glm::length(Math::Vec3{requested.x, 0.0F, requested.z})};
            if (requestedSpeed > (limit + 0.02F))
            {
                requested *= limit / requestedSpeed;
            }
        }
        // ===== 支撑面法向 / 切向分解（规范 §9.4.1，上下坡）=====
        // 身体支撑面（上一 tick 的地面跟随结果）给出法线 n；把水平意图投影到切平面得到
        // 切向 t。驱动沿 t 施加，而不是沿水平方向：水平冲量的法向分量会被支撑约束吸掉
        // （32° 时只有 cosθ 的力落在切平面内），而重力沿 t 的分量由前馈抵消。
        double supportNormalX{0.0};
        double supportNormalY{0.0};
        double supportNormalZ{1.0};
        if (kernel.Ground.Walkable != 0U)
        {
            const double rawX{static_cast<double>(kernel.Ground.NormalX) / 32768.0};
            const double rawY{static_cast<double>(kernel.Ground.NormalY) / 32768.0};
            const double rawZ{static_cast<double>(kernel.Ground.NormalZ) / 32768.0};
            const double length{std::sqrt((rawX * rawX) + (rawY * rawY) + (rawZ * rawZ))};
            if (length > 1.0e-6)
            {
                supportNormalX = rawX / length;
                supportNormalY = rawY / length;
                supportNormalZ = rawZ / length;
            }
        }
        double intentHorizontalX{static_cast<double>(requested.x)};
        double intentHorizontalY{static_cast<double>(requested.z)};
        const double intentHorizontalLength{
            std::sqrt((intentHorizontalX * intentHorizontalX) + (intentHorizontalY * intentHorizontalY))};
        if (intentHorizontalLength > 1.0e-6)
        {
            intentHorizontalX /= intentHorizontalLength;
            intentHorizontalY /= intentHorizontalLength;
        }
        else
        {
            const double currentHorizontalSpeed{std::sqrt((currentX * currentX) + (currentY * currentY))};
            if (currentHorizontalSpeed > 1.0e-6)
            {
                intentHorizontalX = currentX / currentHorizontalSpeed;
                intentHorizontalY = currentY / currentHorizontalSpeed;
            }
        }
        const double horizontalNormal{(intentHorizontalX * supportNormalX) + (intentHorizontalY * supportNormalY)};
        // **切向目标必须保持水平方向 = 玩家意图**。把 3D 意图投到切平面（旧实现）在
        // 斜向行进时会把水平方向拧偏：32° 坡上斜 45° 走，水平方向偏 25°（法线在 X 上的
        // 分量把 X 减得比 Z 多）。玩家看到的就是"上坡一直往左右飘"——录像里 44–61°。
        // 正解是按法线的**竖直分量**归一：v = wish_h − up·(wish_h·n_h)/n_up，这样水平部分
        // 与意图严格同向，竖直部分自然落在坡面上。沿坡线直行时两式恒等，读数不变。
        double slopeTangentX{intentHorizontalX};
        double slopeTangentY{intentHorizontalY};
        double slopeTangentZ{0.0};
        if (supportNormalZ > 1.0e-3)
        {
            slopeTangentZ = -horizontalNormal / supportNormalZ;
        }
        const double slopeTangentLength{std::sqrt((slopeTangentX * slopeTangentX) + (slopeTangentY * slopeTangentY) +
                                                  (slopeTangentZ * slopeTangentZ))};
        // 只在**沿坡向上 / 向下**时切到切向伺服；沿等高线横移（t_z ≈ 0）保持原水平伺服，
        // 那里的坡度不改变步幅方向，切过去只会把已经调好的侧移门禁重新标定一次。
        const bool slopeDrive{(slopeTangentLength > 1.0e-6) && (std::fabs(slopeTangentZ) > 0.05) &&
                              (supportNormalZ > 0.0) && (intentHorizontalLength > 1.0e-6)};
        if (slopeDrive)
        {
            slopeTangentX /= slopeTangentLength;
            slopeTangentY /= slopeTangentLength;
            slopeTangentZ /= slopeTangentLength;
        }

        const double currentSpeed{std::sqrt((currentX * currentX) + (currentY * currentY))};
        const double requestedSpeed{std::sqrt((static_cast<double>(requested.x) * requested.x) +
                                              (static_cast<double>(requested.z) * requested.z))};
        // 斜坡速率取自输入层本 tick 选中的档位：冲刺 Enter/Exit 的速率由片段时间反算，
        // 固定用走路的 6/8 m/s² 会把冲刺加速与制动截短，片段时长和位移随之脱节。
        const float fallbackRate{(requestedSpeed >= currentSpeed) ? InConfig.AccelerationMps2
                                                                  : InConfig.DecelerationMps2};
        const double rate{static_cast<double>(std::max(
            (InOutApp.Movement.RequestRateMps2 > 0.0F) ? InOutApp.Movement.RequestRateMps2 : fallbackRate, 0.1F))};
        // 速度伺服用**比例 + 死区**，不是“一 tick 追平”：旧实现取 delta/dt，误差再小也
        // 永远顶着 rate 上限推/刹（bang-bang），接触摩擦再叠加一次就形成 2 tick 极限环——
        // 侧移实测身体速度 0.55↔0.62 m/s 每帧交替，整身和播放率一起抖。响应时间让推力在
        // 目标附近衰减，死区吃掉毫米级误差。
        constexpr double VelocityDeadbandMps{0.02};
        const double responseSeconds{static_cast<double>(InConfig.VelocityResponseSeconds)};
        double directionX{0.0};
        double directionY{0.0};
        double directionZ{0.0};
        double requestedAcceleration{0.0};
        double slopeServoAccel{0.0};
        double slopeFeedForward{0.0};
        double slopeSinTheta{0.0};
        double slopeTangentSpeed{0.0};
        double slopeRunDuty{1.0};
        if (slopeDrive)
        {
            // 伺服目标 = **沿坡速率**（片段的 authored 步幅速度），不是水平速率：
            // 沿坡 1.07 m/s 的水平进度是 1.07·cosθ，拿水平误差去伺服会一路顶到静摩擦锥。
            const double speedAlongSlope{(currentX * slopeTangentX) + (currentY * slopeTangentY) +
                                         (currentZ * slopeTangentZ)};
            slopeTangentSpeed = speedAlongSlope;
            const double signedError{requestedSpeed - speedAlongSlope};
            slopeServoAccel = (responseSeconds > 1.0e-3)
                                  ? (std::min(std::max(0.0, signedError - VelocityDeadbandMps) / responseSeconds, rate))
                                  : std::min(std::max(0.0, signedError), rate);
            // 重力前馈：g·t = −g·t_z。抵消它需要 +g·t_z；上坡为正、下坡为负（重力帮忙）。
            // 前馈**不乘蓄力**：它抵消的是重力，不是推进力；乘上 charge 会让角色在蓄力
            // 期间顺着坡往下滑，脚一离地 charge 归零、再滑，形成"站不住"的循环。
            //
            // 跑步的支撑相只占 12–14%，前馈若只给 g·t_z，按周期平均只剩 duty·g·t_z，
            // 必然被重力拉回。这里按**实际支撑占空比**放大前馈：duty 0.14 时单脚
            // 给 g·t_z/0.14，周期平均正好抵掉重力；行走 duty≈1，口径不变。这不是
            // maintain-speed，也不补额外水平速度，只是把同一份支撑力集中在触地帧。
            const double runDuty{InOutApp.Movement.Sprint.Active()
                                     ? std::clamp(static_cast<double>(kernel.StanceDuty), 0.10, 0.90)
                                     : 1.0};
            slopeRunDuty = runDuty;
            slopeFeedForward = (static_cast<double>(kernel.HostConfig.Gravity) * slopeTangentZ) / runDuty;
            requestedAcceleration = std::max(0.0, slopeServoAccel);
            slopeSinTheta = std::max(0.0, slopeTangentZ);
            directionX = slopeTangentX;
            directionY = slopeTangentY;
            directionZ = slopeTangentZ;
            // ===== 切平面内的横向阻尼 =====
            //
            // 沿坡伺服只看 "沿 t 的速率"（`speedAlongSlope`），t 的**垂直分量**完全交给被动
            // 摩擦。可上坡时驱动几乎占满静/动摩擦锥（实测 `req` 长期顶在 7.33 m/s²），横向
            // 滑移没有摩擦预算可衰减：转向、W+D 换向留下的侧向动量一直挂着，身体每 2 s 横移
            // 1 m（录像里速度与意图夹角均值 60°、侧向 0.4–0.8 m/s）。这里把它作为**同一个**
            // 请求预算的一部分补上：把速度在切平面内分解成 t 与 t⊥，对 t⊥ 请求反向加速度；
            // 总量仍走 @c requestedAcceleration，因此仍被摩擦锥与功率预算封顶，不是瞬移。
            {
                const double normalLengthSquared{(supportNormalX * supportNormalX) + (supportNormalY * supportNormalY) +
                                                 (supportNormalZ * supportNormalZ)};
                if (normalLengthSquared > 1.0e-6)
                {
                    const double normalSpeed{(currentX * supportNormalX) + (currentY * supportNormalY) +
                                             (currentZ * supportNormalZ)};
                    const double tangentX{currentX - (normalSpeed * supportNormalX)};
                    const double tangentY{currentY - (normalSpeed * supportNormalY)};
                    const double tangentZ{currentZ - (normalSpeed * supportNormalZ)};
                    const double alongSpeed{(tangentX * slopeTangentX) + (tangentY * slopeTangentY) +
                                            (tangentZ * slopeTangentZ)};
                    const double lateralX{tangentX - (alongSpeed * slopeTangentX)};
                    const double lateralY{tangentY - (alongSpeed * slopeTangentY)};
                    const double lateralZ{tangentZ - (alongSpeed * slopeTangentZ)};
                    const double lateralSpeed{
                        std::sqrt((lateralX * lateralX) + (lateralY * lateralY) + (lateralZ * lateralZ))};
                    // 只处理超过死区的横向速度；响应用同一 @c VelocityResponseSeconds，
                    // 上限用同一 @c rate，和沿坡伺服完全同口径。
                    if (lateralSpeed > (3.0 * VelocityDeadbandMps))
                    {
                        const double lateralAccel{
                            std::min((lateralSpeed - VelocityDeadbandMps) / std::max(responseSeconds, 1.0e-3), rate)};
                        const double inverse{1.0 / lateralSpeed};
                        directionX = (slopeTangentX * requestedAcceleration) - (lateralX * inverse * lateralAccel);
                        directionY = (slopeTangentY * requestedAcceleration) - (lateralY * inverse * lateralAccel);
                        directionZ = (slopeTangentZ * requestedAcceleration) - (lateralZ * inverse * lateralAccel);
                        requestedAcceleration = std::sqrt((directionX * directionX) + (directionY * directionY) +
                                                          (directionZ * directionZ));
                        const double inverseAccel{requestedAcceleration > 1.0e-6 ? (1.0 / requestedAcceleration) : 0.0};
                        directionX *= inverseAccel;
                        directionY *= inverseAccel;
                        directionZ *= inverseAccel;
                        // 横向阻尼不能抢掉沿坡推进的牵引预算：预算是同一份，合成方向偏得越多，
                        // 沿 t 的分量越小。32 度坡上锥面只剩约 8% 余量，所以把合成方向限制在
                        // 离 t 至多 MaxLateralDampingRadians 的锥内：横向仍被压住，推进力不至于
                        // 被腰斩（实测录像里的前进速度因此回升）。
                        const double alongDot{(directionX * slopeTangentX) + (directionY * slopeTangentY) +
                                              (directionZ * slopeTangentZ)};
                        if (std::acos(std::clamp(alongDot, -1.0, 1.0)) > MaxLateralDampingRadians)
                        {
                            const double tangentShare{(alongDot > 1.0e-6) ? alongDot : 1.0e-6};
                            const double lateralShare{std::sqrt(std::max(0.0, 1.0 - (alongDot * alongDot)))};
                            const double allowedLateral{tangentShare * std::tan(MaxLateralDampingRadians)};
                            if (lateralShare > 1.0e-9)
                            {
                                const double scale{std::min(1.0, allowedLateral / lateralShare)};
                                directionX = (slopeTangentX * tangentShare) +
                                             ((directionX - (slopeTangentX * tangentShare)) * scale);
                                directionY = (slopeTangentY * tangentShare) +
                                             ((directionY - (slopeTangentY * tangentShare)) * scale);
                                directionZ = (slopeTangentZ * tangentShare) +
                                             ((directionZ - (slopeTangentZ * tangentShare)) * scale);
                                const double length{std::sqrt((directionX * directionX) + (directionY * directionY) +
                                                              (directionZ * directionZ))};
                                if (length > 1.0e-6)
                                {
                                    requestedAcceleration *= length;
                                    directionX /= length;
                                    directionY /= length;
                                    directionZ /= length;
                                }
                            }
                        }
                    }
                }
            }
        }
        else
        {
            // 内核系 (X, Y) = Demo (X, Z)。
            const double deltaKernelX{static_cast<double>(requested.x) - currentX};
            const double deltaKernelY{static_cast<double>(requested.z) - currentY};
            const double deltaMagnitude{std::sqrt((deltaKernelX * deltaKernelX) + (deltaKernelY * deltaKernelY))};
            if (deltaMagnitude > 1.0e-6)
            {
                directionX = deltaKernelX / deltaMagnitude;
                directionY = deltaKernelY / deltaMagnitude;
            }
            const double speedError{std::max(0.0, deltaMagnitude - VelocityDeadbandMps)};
            const double responseRate{(responseSeconds > 1.0e-3) ? (speedError / responseSeconds)
                                                                 : (deltaMagnitude / deltaSeconds)};
            requestedAcceleration = std::min(responseRate, rate);
        }

        // CBL §8.2 的 charge：按移动输入保持时间蓄力，方向输入归零/制动时清零。
        // 蓄力本身不按支撑相重置——跑步的支撑帧很短，逐帧重置会让每步都到不了满力；
        // 支撑相只负责“脚没踩实不发力”的门控和第一帧落脚。
        float forceCharge{1.0F};
        const bool windupConfigured{kernel.Settings.ContactGating && !perLegWindupOverrides &&
                                    (kernel.Settings.ForceWindupSeconds > 0.0F)};
        // 主导支撑脚只用于“第一帧落脚”门控与诊断；max 取已建立的支撑脚，避免
        // 双支撑换脚时把已经在承重的脚误判成刚落脚。
        std::uint32_t windupTicks{0U};
        std::uint32_t windupFoot{0xFFFFFFFFU};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            const LabFootContact& foot{kernel.Feet[footIndex]};
            if (foot.Stance && (foot.StanceTicks > windupTicks))
            {
                windupTicks = foot.StanceTicks;
                windupFoot = footIndex;
            }
        }
        if (windupConfigured)
        {
            // 没有进入 Support：不发力。已经进入 Support：前摇按**实际动画支撑时间**
            // 从 0 线性升到 1，不再看输入保持时间；脚一离地就归零。
            if (windupFoot == 0xFFFFFFFFU)
            {
                forceCharge = 0.0F;
            }
            else
            {
                const float contactSeconds{static_cast<float>(windupTicks) * InDeltaSeconds};
                forceCharge =
                    std::clamp(contactSeconds / std::max(0.01F, kernel.Settings.ForceWindupSeconds), 0.0F, 1.0F);
            }
        }
        const bool propelling{(requestedSpeed + 0.02) >= currentSpeed};
        if (!propelling)
        {
            forceCharge = 1.0F;
        }
        // 后摇尾段没有支撑相，前摇会把 charge 压到 0；这里给仍贴地的尾段解除前摇门控，
        // 衰减由逐脚的 shareScale 负责（逐腿前摇覆盖时由逐腿 charge 处理）。
        if (!perLegWindupOverrides && (forceCharge <= 0.0F))
        {
            for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
            {
                if ((legTuningOf(footIndex).FollowThroughSeconds > 0.0F) &&
                    (kernel.FollowThroughRemaining[footIndex] > 0.0F) && kernel.Feet[footIndex].Touching)
                {
                    forceCharge = 1.0F;
                    break;
                }
            }
        }
        // 逐腿前摇：全局 charge 不再缩放请求，改由每个接触点按所属腿的支撑时间蓄力。
        // 默认路径（没有逐腿覆盖）完全保留上面的全局 charge 语义。
        std::array<float, Anim::MaxFeet> legCharge{};
        legCharge.fill(forceCharge);
        // 步幅驱动的 Run/Jog：支撑相只有 0.1 s 左右，0.1 s 的起步前摇几乎占满整个
        // 支撑相，脚已踩实但力还没上来，落地脚就会滑。支撑脚本身已经提供目标速度，
        // 这里不再叠加前摇；Walk/原地起步仍保留 charge。
        const bool strideDriven{
            (runStrideAuthority && (strideFoot != 0xFFFFFFFFU)) ||
            ((InOutApp.Movement.Sprint.Phase == LabSprintPhase::Enter) && !InOutApp.Movement.WindupHold)};
        if (strideDriven)
        {
            forceCharge = 1.0F;
            legCharge.fill(1.0F);
            kernel.ForceCharge = 1.0F;
        }
        else if (perLegWindupOverrides)
        {
            bool hasStanceFoot{false};
            float minimumCharge{1.0F};
            for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
            {
                const float configuredWindup{legTuningOf(footIndex).WindupSeconds};
                const float windup{configuredWindup >= 0.0F ? configuredWindup : kernel.Settings.ForceWindupSeconds};
                const LabFootContact& foot{kernel.Feet[footIndex]};
                float charge{0.0F};
                if (foot.Stance)
                {
                    charge =
                        (windup > 1.0e-4F)
                            ? std::clamp(static_cast<float>(foot.StanceTicks) * InDeltaSeconds / windup, 0.0F, 1.0F)
                            : 1.0F;
                    hasStanceFoot = true;
                    minimumCharge = std::min(minimumCharge, charge);
                }
                else if ((kernel.FollowThroughRemaining[footIndex] > 0.0F) && foot.Touching)
                {
                    charge = 1.0F;
                    minimumCharge = std::min(minimumCharge, charge);
                }
                legCharge[footIndex] = charge;
            }
            kernel.ForceCharge = hasStanceFoot ? minimumCharge : 0.0F;
        }
        if (!perLegWindupOverrides)
        {
            requestedAcceleration *= static_cast<double>(forceCharge);
            kernel.ForceCharge = forceCharge;
        }
        // 坡度重力前馈在蓄力之后叠加（见上：它不随 charge 缩放）。
        if (slopeDrive)
        {
            requestedAcceleration = std::max(0.0, requestedAcceleration + slopeFeedForward);
        }
        // 起步第一只支撑脚：请求速度还在 GaitSpeed 的 0.5 m/s 斜坡上，接触力
        // 会被压到几十牛；这里给一个短促的起步力下限，防止脚一落地就滑。
        // 只作用于 Sprint 已激活、第一次支撑且速度仍低的情况，其他步态不变。
        if (!slopeDrive && InOutApp.Movement.Sprint.Active() && (InOutApp.Movement.GaitTarget > 1.5F) &&
            (currentSpeed < 2.0))
        {
            // 人类起跑峰值约 5.77 m/s²；8 m/s² 会让身体 0.6 s 就冲到 5.5，观感过猛。
            requestedAcceleration =
                std::max(requestedAcceleration, static_cast<double>(std::min(InConfig.SprintAccelerationMps2, 6.0F)));
        }
        // 起跑蓄力：动画查询保持冲刺目标（MM 仍选 Jog/Enter），但身体不移动。
        if (InOutApp.Movement.WindupHold)
        {
            requestedAcceleration = 0.0;
            kernel.StrideVelocity = InOutApp.Movement.Velocity;
            kernel.ForceCharge = 0.0F;
        }
        // Enter 的推出段：片段按 1× 播，脚速 5.5，而身体还在 1.5 左右时脚落不到
        // 身体下方，接触一丢推进就被清零，身体卡在中速。推出段按输入补一个启动
        // 冲量（仅在无支撑时），让身体在片段结束前跟上循环速度。
        // 推出段：有 authored 支撑相时只走接触力（Enter 速率 6 m/s²）；没有支撑相
        // （Enter 片段常见的 stance=0）才补同样 6 m/s² 的启动冲量，避免两者叠加。
        std::uint32_t enterStanceCount{0U};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            if (kernel.Feet[footIndex].Stance)
            {
                ++enterStanceCount;
            }
        }
        const bool enterPush{(InOutApp.Movement.Sprint.Phase == LabSprintPhase::Enter) &&
                             !InOutApp.Movement.WindupHold && (currentSpeed < 5.6) && (enterStanceCount == 0U)};
        if (enterPush)
        {
            const Math::Vec3 enterWish{InOutApp.Movement.Intent.WishDirection()};
            double enterX{static_cast<double>(enterWish.x)};
            double enterY{static_cast<double>(enterWish.z)};
            const double enterAccel{9.2};
            const double enterImpulse{kernel.HostConfig.MassKilograms * enterAccel * deltaSeconds};
            kernel.Character.PendingForced.Impulse.X += enterImpulse * enterX;
            kernel.Character.PendingForced.Impulse.Y += enterImpulse * enterY;
        }

        const Contacts::TractionBudget traction{Contacts::MakeTractionBudget(kernel.Character.Budget,
                                                                             kernel.HostConfig.MassKilograms,
                                                                             kernel.HostConfig.Gravity,
                                                                             kernel.HostConfig.Pattern.Alpha,
                                                                             kernel.HostConfig.PatternFriction)};
        kernel.AvailableTractionNewtons = traction.ActualTractionNewtons;

        // 发力/阻力/打滑：把请求的推进力按 N_k 分到各接触点（规范 §9.4 的推进形态）。
        //   粘着  T_k = F_req,k                       （F_req,k ≤ μ_s·N_k）
        //   打滑  T_k = μ_k·N_k,  F_slip = F_req,k − T_k
        //   阻力  R_k = ρ_k·N_k
        //   净推进 F_body,k = max(0, T_k − R_k)
        // 打滑的力进腿（腿空转，播放率加快），阻力把推进吃掉（腿变沉，播放率放慢）。
        const double mass{kernel.HostConfig.MassKilograms};
        kernel.PropulsionAccelMps2 = 0.0;
        kernel.AdhesionForceNewtons = 0.0;
        kernel.ResistanceForceNewtons = 0.0;
        kernel.SlipForceNewtons = 0.0;
        kernel.PropulsionForceNewtons = 0.0;
        kernel.SlipFraction = 0.0F;
        kernel.ResistanceFraction = 0.0F;
        std::array<double, HostBackend::MaxDemoProbes> probeForces{};
        for (LabFootContact& foot : kernel.Feet)
        {
            foot.RequestedForceNewtons = 0.0F;
            foot.BodyForceNewtons = 0.0F;
            foot.ForceCharge = forceCharge;
        }

        // ===== 侧移的主发力脚门控 =====
        // UAL 的侧移 Jog 是交叉发力：左移由左腿主导、右移由右腿主导。主动冲量按
        // 载荷份额分给**所有**支撑脚时，制动后的再加速会落在另一只脚的支撑相上，
        // 动画上看不出“蹬地”（实测反向侧移 11% 的推进 tick 落在副脚）。
        // 加速段（以及片段过渡期）只让主发力脚承担推进；到速后恢复双脚分担。
        // 主发力脚由**输入意图**（局部 wish 的左右）决定，而不是当前片段相位：
        // 过渡期旧片段的支撑相还指着旧方向。
        const Math::Vec3 gateWish{InOutApp.Movement.Intent.WishDirection()};
        const float gateWishLength{glm::length(Math::Vec3{gateWish.x, 0.0F, gateWish.z})};
        float wishError{0.0F};
        if (gateWishLength > 1.0e-4F)
        {
            const float wishYaw{std::atan2(gateWish.x, gateWish.z)};
            const float velocityYaw{std::atan2(static_cast<float>(currentX), static_cast<float>(currentY))};
            wishError = std::fabs(std::remainder(wishYaw - velocityYaw, 6.2831853F));
        }
        const bool sideDriveGate{
            sideLocomotion && (runGait || InOutApp.Movement.Sprint.Intent || (InOutApp.Movement.GaitTarget > 1.5F)) &&
            InOutApp.Movement.HasMoveInput && !InOutApp.Movement.Intent.Braking &&
            (InOutApp.Movement.Sprint.Phase != LabSprintPhase::Enter) &&
            ((currentSpeed + 0.15 < requestedSpeed) || InOutApp.MotionReport.TransitionActive || (wishError > 0.45F) ||
             (InOutApp.Movement.BrakeReleaseSeconds > 0.0F))};
        // 局部 +X 是角色的**左侧**：左移（strideLocalX > 0）由左腿（脚 0）主导，
        // 右移由右腿（脚 1）主导。写反会让门控把推进压在副腿上，比不门控更糟。
        const std::uint32_t driveFoot{(strideLocalX > 0.0F) ? 0U : 1U};
        // 后摇只延长“仍在地面上的那只脚”的出力窗口：eligible 默认等于支撑相，
        // 只有逐片段调参把 FollowThroughSeconds 调高时才把尾段算进来。
        std::array<bool, Anim::MaxFeet> forceEligible{};
        std::array<float, Anim::MaxFeet> forceShareScale{};
        forceShareScale.fill(1.0F);
        std::uint32_t forceEligibleCount{0U};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            const LabFootContact& foot{kernel.Feet[footIndex]};
            const float followThrough{std::max(legTuningOf(footIndex).FollowThroughSeconds, 0.0F)};
            if (foot.Stance)
            {
                forceEligible[footIndex] = true;
            }
            else if ((followThrough > 0.0F) && (kernel.FollowThroughRemaining[footIndex] > 0.0F) && foot.Touching)
            {
                forceEligible[footIndex] = true;
                forceShareScale[footIndex] =
                    std::clamp(kernel.FollowThroughRemaining[footIndex] / followThrough, 0.0F, 1.0F);
            }
            if (forceEligible[footIndex])
            {
                ++forceEligibleCount;
            }
        }
        // 材质摩擦开关在运行中可切：力拆分始终按当前开关选表，不依赖装配时的缓存。
        const auto staticFrictionOf = [&kernel](std::uint32_t InMaterial) noexcept -> double
        {
            return static_cast<double>(kernel.Settings.MaterialFriction ? kernel.MaterialFriction[InMaterial]
                                                                        : kernel.Settings.PatternFriction);
        };
        std::array<double, Anim::MaxFeet> eligibleNormal{};
        double totalNormal{0.0};
        double carriedNormal{0.0};
        double supportStaticCapacity{0.0};
        double carriedStaticCapacity{0.0};
        for (std::uint32_t index{0U}; index < kernel.Character.Budget.PointCount; ++index)
        {
            const Contacts::BudgetPoint& point{kernel.Character.Budget.Points[index]};
            if (point.GateOpen == 0U)
            {
                continue;
            }
            const double normal{Contacts::DequantizeForceRaw(point.NormalForceRaw)};
            // 预算的 @c LoadShare 按**所有接触点**等分体重；摆动脚、包含层胶囊即使不参与
            // 发力也会分走 N_k。发力门控只留支撑脚之后，支撑脚就只剩一部分体重，静摩擦锥
            // 跟着变小——上坡时连重力切向分量都托不住。物理上体重由支撑脚承担：把未参与
            // 发力的接触份额**转移**给支撑脚（只在支撑脚之间按 N_k 比例重分配），
            // 转移倍率封顶 4（最大脚数）。
            carriedNormal += normal;
            const std::uint32_t probe{point.Key.ProbeIndex};
            if ((probe >= kernel.ProbeFoot.size()) || (kernel.ProbeFoot[probe] == 0xFFU))
            {
                continue;
            }
            const std::uint32_t footIndex{kernel.ProbeFoot[probe]};
            if (footIndex >= kernel.FootCount)
            {
                continue;
            }
            const std::uint32_t material{
                std::min<std::uint32_t>(kernel.Feet[footIndex].Material, HostGeometry::MaxMaterialEntries - 1U)};
            carriedStaticCapacity += staticFrictionOf(material) * normal;
            if (kernel.Settings.ContactGating && !forceEligible[footIndex])
            {
                // 摆动脚/刚擦地但还没进入 Support 的脚不承担主动冲量：否则身体
                // 会被一只还在抬离/落下的脚推走，支撑脚相对地面滑动。
                continue;
            }
            if (sideDriveGate && (footIndex != driveFoot))
            {
                continue;
            }
            totalNormal += normal;
            eligibleNormal[footIndex] += normal;
            supportStaticCapacity += staticFrictionOf(material) * normal;
        }
        const double loadTransfer{(totalNormal > 1.0e-6) ? std::clamp(carriedNormal / totalNormal, 1.0, 4.0) : 1.0};
        // 奔跑上坡：支撑相 GRF 是动态的，静力 m·g·cosθ 不是上限；只放大支撑载荷，
        // 不补水平速度，功率预算仍会限制坡上跑速。
        // 奔跑的动态支撑载荷（物理口径）：支撑相法向冲量必须托住整整一个周期的体重，
        // 因此支撑相内的**平均**法向力是 m·g/duty，摩擦锥 μ·N 随之放大 1/duty 倍。
        // 重力前馈用的也是同一个 duty（见上），两者必须同源：前馈按 1/duty 集中到触地帧、
        // 锥面却按静力体重给，请求就永远被锥面截在 duty·g·sinθ 上——32° 实测每个支撑帧
        // 都被压到 18.3 m/s²，周期平均只剩 3.2，补不满 5.2 的重力切向分量。倍率取
        // @c RunSlopeLoadScale（1 = 纯物理；>1 是刻意超配的调参档）。
        const bool runSlopeLoad{slopeDrive && (slopeTangentZ > 0.05) && InOutApp.Movement.Sprint.Active() &&
                                (kernel.Settings.RunSlopeLoadScale > 0.0)};
        const double runLoadScale{
            runSlopeLoad ? (kernel.Settings.RunSlopeLoadScale / std::clamp(slopeRunDuty, 0.10, 0.90)) : 1.0};
        const double staticCapacity{supportStaticCapacity * loadTransfer * runLoadScale};
        kernel.BudgetParticipantCount = 0U;
        for (std::uint32_t index{0U}; index < kernel.Character.Budget.PointCount; ++index)
        {
            kernel.BudgetParticipantCount += (kernel.Character.Budget.Points[index].GateOpen != 0U) ? 1U : 0U;
        }
        kernel.BudgetPointCount = kernel.Character.Budget.PointCount;
        kernel.CarriedNormalNewtons = carriedNormal;
        kernel.SupportNormalNewtons = totalNormal;
        kernel.LoadTransfer = loadTransfer;
        // **请求力按静摩擦锥封顶**（规范 §9.4.1）：上坡的请求一旦超过 μ_s·ΣN_k，逐点判据会整体
        // 掉进动摩擦分支，富余被 slip 吃掉（32° 实测请求 10.4、实际 5.99 m/s²，位置卡住）。
        // 在**分配之前**把沿切平面的总请求压到 0.98·μ_s·ΣN_k/m，解始终停在粘着分支。
        // 0.98 是数值余量：逐点份额按 N_k 分配，浮点舍入不应让某一点刚好越过锥面。
        double slopeStaticLimit{0.0};
        if (slopeDrive && (mass > 0.0))
        {
            // 有支撑脚时用转移后的支撑载荷；没有支撑脚但仍有几何接触时用全部接触载荷，
            // 只允许重力前馈（见 @c slopeFeedForwardOnly），不开放推进。
            const double capacity{(staticCapacity > 0.0) ? staticCapacity : carriedStaticCapacity};
            if (capacity > 0.0)
            {
                slopeStaticLimit = 0.98 * capacity / mass;
                if (requestedAcceleration > slopeStaticLimit)
                {
                    requestedAcceleration = slopeStaticLimit;
                }
            }
        }
        kernel.SlopeDrive = slopeDrive;
        kernel.SlopeCosTheta = supportNormalZ;
        kernel.SlopeSinTheta = slopeSinTheta;
        kernel.SlopeFeedForwardMps2 = slopeFeedForward;
        kernel.SlopeStaticLimitMps2 = slopeStaticLimit;
        kernel.SlopeTangentSpeedMps = slopeTangentSpeed;
        kernel.SlopeServoAccelMps2 = slopeServoAccel;
        // 门控用**步态支撑相 + 实际法向载荷**：Stance 是内核接触与动画 Support 相位的
        // 交集，且带一 tick 的接触闩锁；没有支撑脚（腾空/落地过渡）不施加主动冲量。
        // 蓄力按输入保持时间（不按 StanceTicks），跑步的短支撑帧才能达到满力。
        const bool gated{kernel.Settings.ContactGating &&
                         ((forceEligibleCount == 0U) || (forceCharge <= 0.0F) || !(totalNormal > 0.0))};
        bool slopeFeedForwardOnly{false};
        if (gated)
        {
            // 支撑相相位与几何接触错开（换步 / 过渡帧）时，推进必须关掉；但坡度重力前馈
            // 仍要施加——否则每个换步间隙身体都被 g·sinθ 拉下去，32° 上坡会反复
            // "上一步、滑回来"。前馈只抵消重力、不产生推进；门控用**几何接触**
            // （@c carriedNormal 或支撑表 @c SupportedFootCount）而不是 authored Support。
            // 支撑表已确认、但接触预算还在两帧迟滞里的帧也要给前馈，否则 32° 每步都
            // 在"支撑表有脚、B=0"的过渡帧掉速。
            if (slopeDrive && (slopeFeedForward > 0.0) && ((carriedNormal > 0.0) || (kernel.SupportedFootCount > 0U)))
            {
                requestedAcceleration =
                    std::min(slopeFeedForward, (slopeStaticLimit > 0.0) ? slopeStaticLimit : slopeFeedForward);
                slopeFeedForwardOnly = true;
            }
            else
            {
                requestedAcceleration = 0.0;
            }
        }
        kernel.SlopeFeedForwardOnly = slopeFeedForwardOnly;
        kernel.RequestedAccelMps2 = requestedAcceleration;
        const double requestedForce{mass * requestedAcceleration};
        std::array<double, Anim::MaxFeet> legRequestedForce{};
        double totalRequestedForce{requestedForce};
        if (!gated && ((requestedForce > 0.0) || perLegForceOverrides) && (totalNormal > 0.0))
        {
            double adhesion{0.0};
            double resistance{0.0};
            double slipForce{0.0};
            double propulsion{0.0};
            totalRequestedForce = 0.0;
            for (std::uint32_t index{0U}; index < kernel.Character.Budget.PointCount; ++index)
            {
                const Contacts::BudgetPoint& point{kernel.Character.Budget.Points[index]};
                if (point.GateOpen == 0U)
                {
                    continue;
                }
                const std::uint32_t probe{point.Key.ProbeIndex};
                if ((probe >= kernel.ProbeFoot.size()) || (kernel.ProbeFoot[probe] == 0xFFU))
                {
                    continue;
                }
                const std::uint32_t footIndex{kernel.ProbeFoot[probe]};
                if ((footIndex >= kernel.FootCount) || (kernel.Settings.ContactGating && !forceEligible[footIndex]) ||
                    (sideDriveGate && (footIndex != driveFoot)))
                {
                    continue;
                }
                const std::uint32_t material{
                    std::min<std::uint32_t>(kernel.Feet[footIndex].Material, HostGeometry::MaxMaterialEntries - 1U)};
                const double normal{Contacts::DequantizeForceRaw(point.NormalForceRaw)};
                const double muStatic{staticFrictionOf(material)};
                const double muKinetic{static_cast<double>(kernel.Settings.MaterialFriction
                                                               ? kernel.MaterialKinetic[material]
                                                               : kernel.Settings.PatternFriction)};
                const double rho{
                    static_cast<double>(kernel.Settings.MaterialFriction ? kernel.MaterialResistance[material] : 0.0F)};
                // 逐点再按**转移后**的本点锥面封顶：异质材质时"总容量"是加权平均，单点 μ 可能更低。
                // 粘着判据必须用同一个锥面——拿未转移的 μ_s·N_k 判会把转移后的请求误判成打滑，
                // 又退回 μ_k·N_k，载荷转移就白做了。
                const double staticCone{muStatic * normal * loadTransfer * runLoadScale};
                const double shareScale{static_cast<double>(forceShareScale[footIndex])};
                const LabLegTuning& leg{legTuningOf(footIndex)};
                double rawRequest{requestedForce * (normal / totalNormal) * shareScale};
                // 逐腿直接力：该腿的 N 按自己的接触点法向份额分配；-1 继续走伺服份额。
                if (perLegForceOverrides && (leg.ForceNewtons >= 0.0F))
                {
                    const double footNormal{eligibleNormal[footIndex]};
                    rawRequest = (footNormal > 1.0e-9) ? std::max(0.0, static_cast<double>(leg.ForceNewtons)) *
                                                             (normal / footNormal) * shareScale
                                                       : 0.0;
                }
                if (perLegWindupOverrides)
                {
                    rawRequest *= static_cast<double>(legCharge[footIndex]);
                }
                else if (perLegForceOverrides && (leg.ForceNewtons >= 0.0F))
                {
                    // 直接力替换了已经按全局 charge 缩放过的伺服份额，必须补回同一段
                    // 前摇；否则一打开覆盖就把起步前摇绕过去了。
                    rawRequest *= static_cast<double>(forceCharge);
                }
                // 逐腿绝对滑移限制：本次落脚点到当前实际接触点的距离超过门限时，
                // 只衰减这条腿的推进力。门禁只读距离，不读速率；落地宽限内的帧
                // （SlipGateEligible=false）只测量、不改力，避免把落地修正当成滑移。
                if (kernel.Feet[footIndex].SlipSampleValid && kernel.Feet[footIndex].SlipGateEligible)
                {
                    rawRequest *= HostBackend::FootAnchorSlipDerateFactor(
                        static_cast<double>(kernel.Feet[footIndex].SlipMeters),
                        static_cast<double>(kernel.Feet[footIndex].SlipLimitMeters));
                }
                // 默认路径保留原来的“先按静摩擦锥封顶再判定”口径（逐位不变）；直接力
                // 覆盖时保留原始请求，超过锥面的部分如实进入打滑账本。
                const double request{perLegForceOverrides ? rawRequest : std::min(rawRequest, staticCone)};
                kernel.Feet[footIndex].RequestedForceNewtons += static_cast<float>(request);
                kernel.Feet[footIndex].ForceCharge = perLegWindupOverrides ? legCharge[footIndex] : forceCharge;
                legRequestedForce[footIndex] += request;
                totalRequestedForce += request;
                const bool sticks{request <= staticCone};
                const double transmitted{sticks ? request : (muKinetic * normal * loadTransfer * runLoadScale)};
                const double groundResistance{rho * normal};
                adhesion += transmitted;
                resistance += groundResistance;
                slipForce += std::max(0.0, request - transmitted);
                const double bodyForce{std::max(0.0, transmitted - groundResistance)};
                propulsion += bodyForce;
                probeForces[std::min<std::uint32_t>(probe, HostBackend::MaxDemoProbes - 1U)] += bodyForce;
                kernel.Feet[footIndex].BodyForceNewtons += static_cast<float>(bodyForce);
            }
            // 默认路径的分母仍是原始请求力（原来的 slip 记账口径）；直接力路径用
            // 逐腿实际请求之和。
            if (!perLegForceOverrides)
            {
                totalRequestedForce = requestedForce;
            }
            const double bodyAcceleration{(mass > 0.0) ? (propulsion / mass) : 0.0};
            kernel.PropulsionAccelMps2 = bodyAcceleration;
            kernel.AdhesionForceNewtons = adhesion;
            kernel.ResistanceForceNewtons = resistance;
            kernel.SlipForceNewtons = slipForce;
            kernel.PropulsionForceNewtons = propulsion;
            kernel.SlipFraction =
                (totalRequestedForce > 0.0) ? static_cast<float>(slipForce / totalRequestedForce) : 0.0F;
            kernel.ResistanceFraction = (staticCapacity > 0.0) ? static_cast<float>(resistance / staticCapacity) : 0.0F;
            // 直接逐腿力必须把实际合力写回身体请求；默认路径仍按旧的 min(请求, 实际) 口径。
            requestedAcceleration =
                perLegForceOverrides ? bodyAcceleration : std::min(requestedAcceleration, bodyAcceleration);
        }
        else
        {
            totalRequestedForce = 0.0;
        }
        if (perLegForceOverrides)
        {
            kernel.RequestedForceNewtons = totalRequestedForce;
            kernel.RequestedAccelMps2 = (mass > 0.0) ? (totalRequestedForce / mass) : 0.0;
        }
        else
        {
            kernel.RequestedForceNewtons = mass * requestedAcceleration;
        }
        // 逐腿发力方向：按每条腿的请求力加权旋转基准方向。只有存在非零覆盖时才
        // 进入这条路径，默认方向和冲量逐位不变。
        if (perLegDirectionOverrides)
        {
            constexpr double DegreesToRadians{3.14159265358979323846 / 180.0};
            double sumX{0.0};
            double sumY{0.0};
            double sumZ{0.0};
            double weightSum{0.0};
            for (std::uint32_t foot{0U}; (foot < kernel.FootCount) && (foot < Anim::MaxFeet); ++foot)
            {
                const double weight{legRequestedForce[foot]};
                if (weight <= 1.0e-9)
                {
                    continue;
                }
                const double radians{static_cast<double>(legTuningOf(foot).DirectionDegrees) * DegreesToRadians};
                const double cosine{std::cos(radians)};
                const double sine{std::sin(radians)};
                sumX += weight * ((directionX * cosine) - (directionY * sine));
                sumY += weight * ((directionX * sine) + (directionY * cosine));
                sumZ += weight * directionZ;
                weightSum += weight;
            }
            if (weightSum > 1.0e-9)
            {
                const double length{std::sqrt((sumX * sumX) + (sumY * sumY) + (sumZ * sumZ))};
                if (length > 1.0e-9)
                {
                    directionX = sumX / length;
                    directionY = sumY / length;
                    directionZ = sumZ / length;
                }
            }
        }
        kernel.AvailableAccelMps2 = kernel.PropulsionAccelMps2;

        // 斜面上冲量**沿切平面**（含竖直分量）：水平冲量的法向分量会被支撑约束吃掉，
        // 那正是"请求 479 N、只有 406 N 落在切平面内"的来源。
        //
        // 斜面上**不再**套用 @c MakeTractionBudget 的 @c EffectiveAccelMps2：那个预算按
        // 接触预算的 @c ΣμN 算，摆动脚擦地时同样只给支撑脚一半载荷；本 tick 的静摩擦锥
        // 已经按支撑脚载荷转移后的 @c staticCapacity 封顶，再套一层会重复打折。
        // 平地 / 无坡仍走原路径，逐位不变。
        const Physics::VelocityVector intentDir{directionX, directionY, directionZ};
        Physics::ImpulseVector impulse{};
        if (slopeDrive)
        {
            const double magnitude{requestedAcceleration * kernel.HostConfig.MassKilograms * deltaSeconds};
            impulse = Physics::ImpulseVector{directionX * magnitude, directionY * magnitude, directionZ * magnitude};
        }
        else if (perLegForceOverrides)
        {
            // 直接力已经按逐接触点静摩擦锥/载荷转移算成 bodyAcceleration；不要再套
            // MakeTractionBudget 的旧预算，否则同一份摩擦被二次打折，力调大也推不动。
            const double magnitude{requestedAcceleration * kernel.HostConfig.MassKilograms * deltaSeconds};
            impulse = Physics::ImpulseVector{directionX * magnitude, directionY * magnitude, directionZ * magnitude};
        }
        else
        {
            impulse = Locomotion::ComputeBlendedTractionImpulse(
                traction, intentDir, requestedAcceleration, kernel.HostConfig.MassKilograms, deltaSeconds);
        }
        if (slopeDrive)
        {
            kernel.AvailableTractionNewtons = staticCapacity;
        }
        kernel.AppliedAccelMps2 =
            (deltaSeconds > 0.0)
                ? (std::sqrt((impulse.X * impulse.X) + (impulse.Y * impulse.Y) + (impulse.Z * impulse.Z)) /
                   (kernel.HostConfig.MassKilograms * deltaSeconds))
                : 0.0;

        // 牵引账本：伺服项走 @c RequestedAcceleration，重力切向项走 @c SlopeSinTheta，
        // 两者相加才是这一 tick 的切向需求；把前馈重复记进伺服项会误报"超预算"。
        double budgetAcceleration{requestedAcceleration};
        double budgetSlopeSin{0.0};
        if (slopeDrive)
        {
            const double feedForward{static_cast<double>(kernel.HostConfig.Gravity) * slopeTangentZ};
            budgetAcceleration = std::max(0.0, requestedAcceleration - std::max(0.0, feedForward));
            budgetSlopeSin = slopeSinTheta;
        }
        kernel.HostConfig.Solve.Budget = Locomotion::MakeContactBudgetConfig(
            kernel.HostConfig.MassKilograms, kernel.HostConfig.Gravity, budgetAcceleration, 0.0);
        kernel.HostConfig.Solve.Budget.SlopeSinTheta = budgetSlopeSin;
        kernel.HostConfig.Solve.PowerBudgetWatts = kernel.PowerBudgetWatts;
        kernel.HostConfig.Thrust = HostBackend::MakeThrustGrant(
            kernel.PowerBudgetWatts, std::max(1.0, kernel.HostConfig.PatternFriction * 6.0), 1U);
        kernel.StepInput.BaseImpulse = impulse;
        // 制动法向取**所有实际接触点**，不只动画 Support：脚刚落地、腿还没进入
        // 发力相时同样应该用 μ_b 吃掉旧动量；推进仍只给 Stance。
        double brakeNormal{0.0};
        std::uint32_t touchingFeet{0U};
        for (std::uint32_t foot{0U}; foot < kernel.FootCount; ++foot)
        {
            touchingFeet += kernel.Feet[foot].Touching ? 1U : 0U;
        }
        for (std::uint32_t index{0U}; index < kernel.Character.Budget.PointCount; ++index)
        {
            const Contacts::BudgetPoint& point{kernel.Character.Budget.Points[index]};
            if (point.GateOpen != 0U)
            {
                brakeNormal += Contacts::DequantizeForceRaw(point.NormalForceRaw);
            }
        }
        if ((brakeNormal <= 0.0) && (touchingFeet > 0U))
        {
            // 脚已经贴地但内核还没建立 Support（落地首帧/摆动末期）时，预算里没有
            // 法向载荷。制动不能等下一帧：按体重给这些接触脚一个等效 N，仍用 μ_b
            // 产生反向冲量；推进仍只走 Stance，不会被这个等效载荷加速。
            brakeNormal = kernel.HostConfig.MassKilograms * kernel.HostConfig.Gravity;
        }
        // 逐腿 μ_b：按接触脚的载荷份额加权成身体级系数；默认路径仍用全局值。
        double brakeCoefficient{kernel.Settings.BrakeCoefficient};
        if (perLegBrakeOverrides)
        {
            double weightedCoefficient{0.0};
            double weightSum{0.0};
            for (std::uint32_t foot{0U}; foot < kernel.FootCount; ++foot)
            {
                const LabFootContact& contact{kernel.Feet[foot]};
                if (!contact.Touching && !contact.Stance)
                {
                    continue;
                }
                const LabLegTuning& leg{legTuningOf(foot)};
                const double coefficient{leg.BrakeCoefficient >= 0.0F
                                             ? std::clamp(static_cast<double>(leg.BrakeCoefficient), 0.0, 2.0)
                                             : static_cast<double>(kernel.Settings.BrakeCoefficient)};
                const double weight{std::max(static_cast<double>(contact.LoadShare), 1.0e-3)};
                weightedCoefficient += coefficient * weight;
                weightSum += weight;
            }
            if (weightSum > 1.0e-9)
            {
                brakeCoefficient = weightedCoefficient / weightSum;
            }
        }
        kernel.BrakeCoefficientEffective = static_cast<float>(brakeCoefficient);
        const double bodySpeed{std::sqrt((currentX * currentX) + (currentY * currentY))};
        const bool runBrake{InOutApp.Movement.Sprint.Active() || InOutApp.Movement.Sprint.BrakeWalk ||
                            InOutApp.Movement.Sprint.RunBraking};
        // ===== 腿部制动通道（μ_b）=====
        // 主动推进只能沿“合速度误差”方向施加力，能吃掉旧动量的分量被地形牵引
        // （μ_k·N）与伺服速率同时限制。换向、相机转向刹车、急停保持段都需要**额外**
        // 一份沿旧速度方向的强制冲量：这就是 μ_b·N，标定用的就是“腿部制动系数”。
        // 旧实现只在奔跑段给这份力，走路换向与前后反向只剩主动通道，观感是刹不住。
        const double requestX{static_cast<double>(requested.x)};
        const double requestY{static_cast<double>(requested.z)};
        const double requestLength{std::sqrt((requestX * requestX) + (requestY * requestY))};
        double directionError{0.0};
        if ((bodySpeed > 1.0e-6) && (requestLength > 1.0e-6))
        {
            const double dot{(currentX * requestX) + (currentY * requestY)};
            directionError = std::acos(std::clamp(dot / (bodySpeed * requestLength), -1.0, 1.0));
        }
        const bool speedBrake{
            (runBrake || InOutApp.Movement.Intent.Braking || (InOutApp.Movement.TurnSpeedLimitMps > 0.0F)) &&
            (requestedSpeed < (bodySpeed - 0.05))};
        const bool directionBrake{(bodySpeed > 0.30) && (requestLength > 0.05) &&
                                  (directionError > static_cast<double>(InConfig.LegBrakeAngleRad))};
        if (((speedBrake || directionBrake) && (brakeCoefficient > 0.0)) && (bodySpeed > 1.0e-6) && (brakeNormal > 0.0))
        {
            // 需要的反向减速度 = 速度误差在旧速度方向上的分量 ÷ 伺服响应时间。
            // 用逐 tick 差值直接除 dt 会把任何 20° 的转向都算成饱和（一步转完），
            // 制动通道就会在正常巡航里一直踩着刹车。
            const double brakeResponseSeconds{
                std::max(static_cast<double>(InConfig.VelocityResponseSeconds), std::max(deltaSeconds, 1.0e-6))};
            const double opposingError{std::max(
                0.0,
                -((requestX - currentX) * (currentX / bodySpeed) + (requestY - currentY) * (currentY / bodySpeed)))};
            const double desiredDeceleration{opposingError / brakeResponseSeconds};
            double brakeForce{
                std::min({brakeCoefficient * brakeNormal,
                          kernel.HostConfig.MassKilograms * desiredDeceleration,
                          (kernel.HostConfig.MassKilograms * bodySpeed) / std::max(deltaSeconds, 1.0e-6)})};
            // 主动通道和腿部制动通道用的是**同一份**地面摩擦：两路各自按摩擦上限给力
            // 时总减速度会到 1.7×μ·g（实测奔跑急停 ~15 m/s²、0.37 s 就停住，比
            // μ≈1.2 允许的 ~11.8 m/s² 还高）。这里给两路之和封顶，急停回到
            // “~0.5 s 缓冲”的物理量级。
            constexpr double MaxBrakeDecelerationMps2{11.0};
            const double maxTotalForce{kernel.HostConfig.MassKilograms * MaxBrakeDecelerationMps2};
            brakeForce = std::min(brakeForce, std::max(0.0, maxTotalForce - kernel.PropulsionForceNewtons));
            const double brakeImpulse{brakeForce * deltaSeconds};
            kernel.Character.PendingForced.Impulse.X += -brakeImpulse * (currentX / bodySpeed);
            kernel.Character.PendingForced.Impulse.Y += -brakeImpulse * (currentY / bodySpeed);
        }
        // 5.4b：把总主动冲量按各探针的净推进份额拆成通道冲量，求解层施加在接触锚点上，
        // 而不是全部压在质心。冰/泥上各脚份额不同，偏航力矩因此由推力差涌现。
        kernel.StepInput.ChannelImpulseCount = 0U;
        if (kernel.PropulsionForceNewtons > 1.0e-6)
        {
            for (std::uint32_t probe{0U}; (probe < HostBackend::MaxDemoProbes) &&
                                          (kernel.StepInput.ChannelImpulseCount < HostBackend::MaxDemoProbes);
                 ++probe)
            {
                if (probeForces[probe] <= 1.0e-9)
                {
                    continue;
                }
                const double share{probeForces[probe] / kernel.PropulsionForceNewtons};
                Contacts::ChannelImpulse& channel{
                    kernel.StepInput.ChannelImpulses[kernel.StepInput.ChannelImpulseCount]};
                channel.ProbeIndex = probe;
                channel.Impulse = Physics::ImpulseVector{impulse.X * share, impulse.Y * share, 0.0};
                ++kernel.StepInput.ChannelImpulseCount;
            }
        }
        kernel.StepInput.PowerBudgetWatts = kernel.PowerBudgetWatts;

        const std::chrono::steady_clock::time_point stepStart{std::chrono::steady_clock::now()};
        const HostBackend::DemoStepResult result{
            HostBackend::StepDemoHostCharacter(kernel.Character, kernel.HostConfig, kernel.StepInput)};
        kernel.LastStepMicroseconds = static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                              std::chrono::steady_clock::now() - stepStart)
                                                              .count()) /
                                      1000.0;
        kernel.ContactCount = result.ContactCount;
        kernel.ShapeSweepCount = result.ShapeSweepCount;
        kernel.SlideFlags = result.SlideFlags;
        kernel.Ground = result.Ground;
        kernel.ActiveTorqueZ = result.ActiveTorque.Z;

        // 地面投影（规范 §9.4 / StateOps::SetVelocity 的用途注释）：本宿主的胶囊是包含层
        // 形状，脚步腾空时没有任何接触点承担体重。重力会在奔跑腾空相把竖直速度累计到
        // −4 m/s（位置由包含层压住，速度没有出口）；落地首帧的被动通道把这份入射动量
        // 当成法向冲量吸收，摩擦锥 μ·J_n 随同一份冲量放大，一帧就能吃掉 3–4 m/s 水平
        // 动量——这正是“奔跑转行走/停止一帧刹死、而继续奔跑却要缓冲”的非物理来源
        // （实测单帧减速 185 m/s²）。胶囊贴地时竖直速度由位置层吸收，不进入接触账本；
        // 真正离地（下台阶/坠落）时保留重力，落地冲击仍按入射动量吸收。
        //
        // 地面跟随打开时，这件事已经搬到宿主后端：吸附成立时
        // 竖直速度在那里清零，且判据是**实测支撑面**而不是"脚底在面高 2 cm 以内"——坡面上
        // 胶囊底部球面比坡面高 5.4 cm（32°），旧补丁的 2 cm 阈值根本不会触发，重力因此逐 tick
        // 累积成"推开→拉回"的高度极限环。这里只在关闭地面跟随时保留旧补丁。
        if (!kernel.HostConfig.Ground.Enabled)
        {
            const Math::Vec3 steppedOrigin{StateToModelOrigin(kernel, kernel.Character.State)};
            const Scene::SurfaceHit ground{
                InCollision.RaycastDown(Math::Vec3{steppedOrigin.x, steppedOrigin.y + 1.0F, steppedOrigin.z}, 3.0F)};
            const Physics::VelocityVector postStep{Physics::GetVelocity(kernel.Character.State)};
            if (ground.HasHit && (steppedOrigin.y <= (ground.Point.y + 0.02F)) && (postStep.Z < 0.0))
            {
                kernel.Character.State =
                    Physics::SetVelocity(kernel.Character.State, Physics::VelocityVector{postStep.X, postStep.Y, 0.0});
                kernel.Character.Working.VelocityZ = 0.0;
                kernel.Character.Working.VelocityResidualZ = 0.0;
            }
        }

        // ===== 零脚滑：运动循环的步幅速度权威 =====
        // 方向层已把目标方向限速到 a_turn/v；把身体水平速度直接写成支撑脚步幅后，
        // 支撑脚的世界速度≈0（转向时不再靠摩擦追平）。只锁 Walk/Jog 循环：Enter/Exit
        // 一次性片段与制动段的速度由输入/制动通道给，锁了会互相拖。目标做 0.03 s
        // 低通，避免换脚瞬态（单帧步幅方向跳变）被直接写进身体速度。
        //
        // 奔跑的相机转向额外走这条锁：5.5 m/s 下接触预算只允许 0.64 rad/s（8.6 m
        // 半径），而 90°/0.6 s 需要 14 m/s² 横向加速度，支撑相占空比 12–14% 根本给
        // 不出。这里按 Lean 前导的步幅方向直接写速度（身体领先速度的倾角就是 Lean
        // 的观感），鞋底与步幅同步、不再被接触拖着扫；只在用户主动转视角时启用。
        if (InOutApp.Settings.StrideLockedVelocity && runStrideAuthority && (strideFoot != 0xFFFFFFFFU) &&
            !InOutApp.Movement.Intent.Braking && (InOutApp.Movement.Sprint.Phase != LabSprintPhase::Enter) &&
            (InOutApp.Movement.Sprint.Phase != LabSprintPhase::Exit))
        {
            const Anim::MotionDatabase& lockDatabase{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t lockClip{InOutApp.MotionReport.SelectedClip};
            const bool loopClip{(lockClip < lockDatabase.Clips.size()) &&
                                Anim::HasTag(lockDatabase.Clips[lockClip].Tags, Anim::ClipTag::Loop) &&
                                !Anim::HasTag(lockDatabase.Clips[lockClip].Tags, Anim::ClipTag::RunEnter) &&
                                !Anim::HasTag(lockDatabase.Clips[lockClip].Tags, Anim::ClipTag::RunExit)};
            if (loopClip && (glm::length(kernel.StrideVelocity) > 0.30F))
            {
                const float lockAlpha{1.0F - std::exp(-InDeltaSeconds / 0.03F)};
                kernel.StrideLockVelocity = glm::mix(kernel.StrideLockVelocity, kernel.StrideVelocity, lockAlpha);
                const Physics::VelocityVector stepped{Physics::GetVelocity(kernel.Character.State)};
                // 限速追赶：直接在换脚那一帧写入新步幅方向，身体会横向瞬移 0.2 m。
                const Math::Vec3 current{static_cast<float>(stepped.X), 0.0F, static_cast<float>(stepped.Y)};
                Math::Vec3 target{kernel.StrideLockVelocity.x, 0.0F, kernel.StrideLockVelocity.z};
                const Math::Vec3 delta{target - current};
                const float deltaLength{glm::length(delta)};
                const float maxStep{std::max(1.0F, InConfig.StrideLockAccelerationMps2) * InDeltaSeconds};
                if (deltaLength > maxStep)
                {
                    target = current + (delta * (maxStep / deltaLength));
                }
                kernel.Character.State = Physics::SetVelocity(
                    kernel.Character.State,
                    Physics::VelocityVector{static_cast<double>(target.x), static_cast<double>(target.z), stepped.Z});
            }
        }

        // ===== Lean 快速转向：相机转向时速度按**状态意图**旋转 =====
        // 5.5 m/s 下接触预算只允许 0.64 rad/s（8.6 m 半径），90°/0.6 s 需要
        // 14 m/s² 横向加速度，12–14% 的支撑占空比给不出。这里在**用户主动转视角**
        // 时把水平速度绕目标方向旋转（保持速度大小，转速上限 RunCameraTurnRate），
        // 由 Jog_Fwd_LeanL/R 的倾角承接观感；不转视角时仍完全由接触预算支配。
        //
        // 目标取状态意图（`Movement.Steering`：输入在移动层解析一次），不是身体朝向：
        // 横移时身体朝控制帧（≈正前方），速度在侧面 90°，绕身体转等于把速度拽向
        // 正前方——相机与移动同向转时每秒 2.5 rad 的“回正”和侧移动画互相打架，
        // 表现就是滑步 + 腿部动画跳变。
        const LabMoveState::LabSteeringIntent& steering{InOutApp.Movement.Steering};
        if (steering.Valid && steering.FastTurn)
        {
            const Physics::VelocityVector stepped{Physics::GetVelocity(kernel.Character.State)};
            const float speed{static_cast<float>(std::sqrt((stepped.X * stepped.X) + (stepped.Y * stepped.Y)))};
            if (speed > 0.50F)
            {
                const float velocityYaw{static_cast<float>(std::atan2(stepped.X, stepped.Y))};
                const float deltaYaw{static_cast<float>(std::remainder(steering.Yaw - velocityYaw, 6.2831853F))};
                const float maxStep{std::max(0.0F, steering.RateRadPerSec) * InDeltaSeconds};
                if ((maxStep > 0.0F) && (std::fabs(deltaYaw) > 1.0e-4F))
                {
                    const float steeredYaw{velocityYaw + std::clamp(deltaYaw, -maxStep, maxStep)};
                    kernel.Character.State =
                        Physics::SetVelocity(kernel.Character.State,
                                             Physics::VelocityVector{static_cast<double>(std::sin(steeredYaw) * speed),
                                                                     static_cast<double>(std::cos(steeredYaw) * speed),
                                                                     stepped.Z});
                }
            }
        }

        // 回写：位移由内核决定；LabMoveState 只持有模型原点位置与水平速度。
        InOutApp.Movement.Position = StateToModelOrigin(kernel, kernel.Character.State);
        const Physics::VelocityVector after{Physics::GetVelocity(kernel.Character.State)};
        InOutApp.Movement.Velocity = Math::Vec3{static_cast<float>(after.X), 0.0F, static_cast<float>(after.Y)};
        kernel.LastSpeedMps = static_cast<float>(std::sqrt((after.X * after.X) + (after.Y * after.Y)));

        RefreshFootContacts(InOutApp);

        if (kernel.Settings.TraceContact)
        {
            const Math::Vec3 position{InOutApp.Movement.Position};
            std::printf("CONTACT t=%llu pos=(%.2f,%.3f,%.2f) v=%.2f support=%u stance=%u B=%.1fN aeq=%.2f aavail=%.2f "
                        "aapp=%.2f gov=%.2f slip=%.3f slipM=%.3f/%.3f drive=%.2f/%.2f "
                        "gnd=%u/%u/%u wkh=%u gsnap=%+.3f gsurf=%.3f gfoot=%.3f nb=%.2f sf=0x%x sw=%u "
                        "T=%.0f R=%.0f Fb=%.0f fs=%.0f s=%.2f r=%.2f tcon=%.2f tramp=%.2f charge=%.2f "
                        "wf=%u/%u sr=%.3f fws=%.2f fsr=%.2f align=%.2f tqz=%.2f us=%.0f",
                        static_cast<unsigned long long>(kernel.Character.StepIndex),
                        static_cast<double>(position.x),
                        static_cast<double>(position.y),
                        static_cast<double>(position.z),
                        static_cast<double>(kernel.LastSpeedMps),
                        kernel.SupportedFootCount,
                        kernel.StanceFootCount,
                        kernel.AvailableTractionNewtons,
                        kernel.RequestedAccelMps2,
                        kernel.AvailableAccelMps2,
                        kernel.AppliedAccelMps2,
                        static_cast<double>(kernel.SpeedScale),
                        static_cast<double>(kernel.MaxSlipRatio),
                        static_cast<double>(kernel.MaxSlipMeters),
                        static_cast<double>(kernel.MaxPeakSlipMeters),
                        static_cast<double>(glm::length(kernel.StrideVelocity)),
                        static_cast<double>(InOutApp.Movement.GaitSpeed),
                        kernel.Ground.Grounded,
                        kernel.Ground.HasProbe,
                        kernel.Ground.Walkable,
                        kernel.Ground.WalkableHits,
                        MetersFromRaw(kernel.Ground.AppliedDeltaRaw),
                        MetersFromRaw(kernel.Ground.SurfaceZRaw),
                        MetersFromRaw(kernel.Ground.FootBottomZRaw),
                        static_cast<double>(Contacts::DequantizeNormalAxis(kernel.Ground.NormalZ)),
                        kernel.SlideFlags,
                        kernel.ShapeSweepCount,
                        kernel.AdhesionForceNewtons,
                        kernel.ResistanceForceNewtons,
                        kernel.PropulsionForceNewtons,
                        kernel.SlipForceNewtons,
                        static_cast<double>(kernel.SlipFraction),
                        static_cast<double>(kernel.ResistanceFraction),
                        static_cast<double>(kernel.ContactLagSeconds),
                        static_cast<double>(kernel.WindupSeconds),
                        static_cast<double>(kernel.ForceCharge),
                        kernel.ForceWindupFoot,
                        kernel.ForceWindupTicks,
                        kernel.DistanceSlipRatio,
                        static_cast<double>(kernel.FootWorldSlipMps),
                        static_cast<double>(kernel.FootSlipRatio),
                        static_cast<double>(kernel.PlaybackAlign),
                        kernel.ActiveTorqueZ,
                        kernel.LastStepMicroseconds);
            for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
            {
                const LabFootContact& foot{kernel.Feet[footIndex]};
                const std::uint32_t lock{
                    (footIndex < InOutApp.MotionReport.FootCount)
                        ? static_cast<std::uint32_t>(InOutApp.MotionReport.Feet[footIndex].LockPhase)
                        : 9U};
                std::printf(" | f%u s%u t%u h%u k%u st%u av=%.2f tv=%.2f lock=%u mu=%.2f load=%.2f fb=%.0f clr=%+.3f "
                            "slip=%u g=%.3fm v=%.2f",
                            footIndex,
                            foot.Supported ? 1U : 0U,
                            foot.ToeSupported ? 1U : 0U,
                            foot.HeelSupported ? 1U : 0U,
                            foot.KernelTouched ? 1U : 0U,
                            foot.Stance ? 1U : 0U,
                            static_cast<double>(glm::length(kernel.FootModelVelocity[footIndex])),
                            static_cast<double>(glm::length(kernel.ToeModelVelocity[footIndex])),
                            lock,
                            static_cast<double>(foot.Friction),
                            static_cast<double>(foot.LoadShare),
                            static_cast<double>(foot.BodyForceNewtons),
                            static_cast<double>(foot.ClearanceMeters),
                            foot.SlipSampleValid ? 1U : 0U,
                            static_cast<double>(foot.SlipMeters),
                            static_cast<double>(foot.SlipSpeedMps));
            }
            std::printf("\n");
            if (InOutApp.MotionReport.TransitionActive || (InOutApp.MotionReport.TransitionWeight > 0.01F))
            {
                const Anim::MotionDatabase& traceDatabase{InOutApp.MotionRuntime.GetDatabase()};
                const std::uint32_t traceClip{InOutApp.MotionReport.SelectedClip};
                const char* traceName{
                    (traceClip < traceDatabase.Clips.size()) ? traceDatabase.Clips[traceClip].Name.c_str() : "?"};
                std::printf("TRANS t=%llu clip=%s weight=%.3f rate=%.3f ts=%.3f angle=%.2f\n",
                            static_cast<unsigned long long>(kernel.Character.StepIndex),
                            traceName,
                            static_cast<double>(InOutApp.MotionReport.TransitionWeight),
                            static_cast<double>(InOutApp.MotionReport.PlaybackScale),
                            static_cast<double>(InOutApp.MotionQuery.TimeScale),
                            static_cast<double>(InOutApp.MotionRuntime.GetLocomotionBlendAngle()));
            }
        }
    }

    void SampleLabKernelContacts(LabApp& InOutApp, float InDeltaSeconds) noexcept
    {
        LabKernelState& kernel{InOutApp.Kernel};
        if (!kernel.Ready)
        {
            return;
        }
        const Anim::Skeleton& skeleton{LabSkeleton(InOutApp)};
        const Anim::Pose& pose{InOutApp.DisplayPose};
        if (!pose.IsValid(skeleton.Joints.size()) || (kernel.FootCount == 0U))
        {
            return;
        }

        const double deltaSeconds{std::max(static_cast<double>(InDeltaSeconds), 1.0e-5)};
        const float slipDenominator{std::max(0.20F, kernel.LastSpeedMps)};
        const LabClipTuning* clipTuning{ActiveClipTuning(InOutApp)};
        const auto legTuningOf = [clipTuning](std::uint32_t InFoot) noexcept -> const LabLegTuning&
        {
            static const LabLegTuning fallback{};
            return (clipTuning != nullptr) ? LegTuningForFoot(*clipTuning, InFoot) : fallback;
        };
        // 两只支撑脚都建锚并量滑移，供逐腿读数/门限使用；身体级统计仍只取驱动脚，
        // 保持原来的 §13.6/调速器口径。
        // 累计口径（规范 §13.6）：种植脚累计漂移 ÷ 身体累计位移。单帧比值会被换步、IK
        // 夹紧的毫米级修正放大成一个尖峰，累计比值才是“这段路一共滑了多少”。
        const Anim::Vec3 bodyNow{InOutApp.Movement.Position.x, 0.0F, InOutApp.Movement.Position.z};
        const float bodyDx{bodyNow.X - kernel.PreviousBodyPosition.X};
        const float bodyDz{bodyNow.Z - kernel.PreviousBodyPosition.Z};
        const double codeDelta{
            std::sqrt((static_cast<double>(bodyDx) * bodyDx) + (static_cast<double>(bodyDz) * bodyDz))};
        kernel.BodyDistanceMeters += codeDelta;
        kernel.PreviousBodyPosition = bodyNow;

        // 规范 §13.6：代码累计位移 / 动画距离累计推进，每秒比较一次，±5%。
        // 分母取**支撑脚鞋底的动画行程**：原地片段的根是 1.10、脚只有 0.88，用根当分母
        // 会把真实脚滑藏掉；播放率已按承重脚对齐到身体，脚的动画行程才是这个比的物理量。
        double animationDelta{0.0};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            if (kernel.Feet[footIndex].Stance && (kernel.FootValid[footIndex] != 0U))
            {
                animationDelta =
                    std::max(animationDelta,
                             static_cast<double>(glm::length(kernel.FootModelVelocity[footIndex])) * deltaSeconds);
            }
        }
        // §13.6 只在**有支撑脚**的 tick 累计：腾空段身体靠惯性前进，没有对应的动画
        // 行程；把它计进分母/分子会把跑步的比值放大到 1.5–2.2（看起来像滑步，实际只是
        // 腾空）。走路没有腾空，这一条不改变原有读数。
        const bool grounded{animationDelta > 1.0e-6};
        const double slipCodeDelta{grounded ? codeDelta : 0.0};
        if (grounded)
        {
            kernel.CodeDistanceMeters += codeDelta;
            kernel.AnimationDistanceMeters += animationDelta;
        }
        const Cbl::Kernel::Coupling::FootSlipSample slipSample{
            Cbl::Kernel::Coupling::FootSlipTick(kernel.SlipAccumulator, slipCodeDelta, animationDelta, deltaSeconds)};
        if (slipSample.WindowClosed != 0U)
        {
            kernel.SlipSample = slipSample;
            kernel.DistanceSlipRatio = slipSample.Ratio;
            if (Cbl::Kernel::Coupling::FootSlipExceedsTolerance(slipSample.Ratio))
            {
                ++kernel.SlipAlarmWindows;
            }
        }
        const float yawCosine{std::cos(InOutApp.Movement.Yaw)};
        const float yawSine{std::sin(InOutApp.Movement.Yaw)};

        // 1) 逐脚：步态支撑相、踝/趾的模型速度、鞋底世界位置。
        struct FootSample
        {
            Math::Vec3 World{};
            /** 鞋底实际接触候选点：趾/跟在世界里的位置；用于绝对滑移的“最低点”。 */
            Math::Vec3 ContactToeWorld{};
            Math::Vec3 ContactHeelWorld{};
            bool HasContactPair{false};
            float AnkleSpeed{0.0F};
        };
        std::array<FootSample, Anim::MaxFeet> samples{};
        for (LabFootContact& foot : kernel.Feet)
        {
            foot.Stance = false;
            foot.SlipMeters = 0.0F;
            foot.PeakSlipMeters = 0.0F;
            foot.SlipPlantTicks = 0U;
            foot.SlipGateEligible = false;
            foot.SlipTeleported = false;
            foot.SlipRollSwitch = false;
            foot.SlipSpeedMps = 0.0F;
            foot.SlipRatio = 0.0F;
            foot.SlipSampleValid = false;
        }
        for (std::uint32_t footIndex{0U}; (footIndex < kernel.FootCount) && (footIndex < Anim::MaxFeet); ++footIndex)
        {
            const LabLegTuning& leg{legTuningOf(footIndex)};
            kernel.Feet[footIndex].SlipLimitMeters = (leg.SlipLimitMeters >= 0.0F)
                                                         ? std::clamp(leg.SlipLimitMeters, 0.0F, 0.50F)
                                                         : std::max(0.0F, kernel.Settings.PerLegSlipLimitMeters);
        }
        kernel.StanceFootCount = 0U;
        // 方向过渡的混合相位可能让两只脚都低于 0.5 而判 Swing，但几何接触仍在。
        // 只让**最低的那只接触脚**发力：双脚都当支撑会互相拉扯，显示层加速度会炸。
        const Math::Vec3 transitionDesired{InOutApp.Movement.DesiredVelocity};
        const float transitionDesiredLength{
            std::sqrt((transitionDesired.x * transitionDesired.x) + (transitionDesired.z * transitionDesired.z))};
        const float backpedalDot{(std::sin(InOutApp.Movement.Yaw) * transitionDesired.x) +
                                 (std::cos(InOutApp.Movement.Yaw) * transitionDesired.z)};
        const Math::Vec3 transitionVelocity{InOutApp.Movement.Velocity};
        const float transitionVelocityLength{
            std::sqrt((transitionVelocity.x * transitionVelocity.x) + (transitionVelocity.z * transitionVelocity.z))};
        const bool opposingTransition{
            (transitionDesiredLength > 0.10F) && (transitionVelocityLength > 0.10F) &&
            (((transitionDesired.x * transitionVelocity.x) + (transitionDesired.z * transitionVelocity.z)) /
                 (transitionDesiredLength * transitionVelocityLength) <
             -0.30F)};
        const bool foreAftTransition{InOutApp.MotionReport.TransitionActive && (transitionDesiredLength > 0.10F) &&
                                     (std::fabs(backpedalDot / transitionDesiredLength) > 0.70F) &&
                                     (opposingTransition || ((backpedalDot / transitionDesiredLength) < -0.70F))};
        std::int32_t transitionSupportFoot{-1};
        if (foreAftTransition)
        {
            float lowestClearance{std::numeric_limits<float>::max()};
            for (std::uint32_t candidate{0U}; candidate < kernel.FootCount; ++candidate)
            {
                if (kernel.Feet[candidate].Supported && (kernel.Feet[candidate].ClearanceMeters < lowestClearance))
                {
                    lowestClearance = kernel.Feet[candidate].ClearanceMeters;
                    transitionSupportFoot = static_cast<std::int32_t>(candidate);
                }
            }
        }
        for (std::uint32_t footIndex{0U}; (footIndex < kernel.FootCount) && (footIndex < skeleton.Feet.size());
             ++footIndex)
        {
            LabFootContact& foot{kernel.Feet[footIndex]};
            // 步态支撑相 = 内核接触 + 帧标注 Support。摆动脚在离地几毫米时也会被查询 skin
            // 判成接触，但它不该推进、不该算滑移。
            // 支撑相 = 内核接触 + 帧标注 Support。帧标注在 8 向混合里取自主帧，但它仍是
            // 唯一不会被落地/离地滚转污染的判据；纯几何判据会把离地几毫米的脚算进来。
            // 支撑相判据来自 §9.13 的白名单快照（MotionReport 的投影），而不是直接读
            // 动画报告：求解层、滑移统计与表面速度因此共用同一条上行链路。
            bool authoredSupport{(footIndex < InOutApp.ServedGait.ChannelCount) &&
                                 (InOutApp.ServedGait.Phases[footIndex] == CouplingKernel::FootPhase::Support)};
            if (!authoredSupport && (static_cast<std::int32_t>(footIndex) == transitionSupportFoot))
            {
                authoredSupport = true;
            }
            // 坡上**几何提前接地**也算支撑相：上坡时大跨步的摆动脚会被升高的坡面提前
            // 接住，FootGrounding 首次接触即锚定；这里连内核已接触（KernelTouched）也算，
            // 不再等 authored Support 或 Confirmed 去抖。平地仍要求 authored Support。
            const bool earlySlopeStance{kernel.SlopeDrive && InOutApp.Movement.Sprint.Active() && foot.Touching &&
                                        foot.KernelTouched};
            foot.Stance = earlySlopeStance || (foot.Supported && authoredSupport);
            foot.ContactTicks = foot.Supported ? (foot.ContactTicks + 1U) : 0U;
            foot.StanceTicks = foot.Stance ? (foot.StanceTicks + 1U) : 0U;
            if (foot.Stance)
            {
                ++kernel.StanceFootCount;
                if (foot.StanceTicks == 1U)
                {
                    // 第一段前摇：从首次确认支撑到脚真正能发力（进入步态支撑相）。
                    foot.ContactLagSeconds = static_cast<float>(foot.ContactTicks) * InDeltaSeconds;
                }
            }

            // 鞋底参考点的模型空间速度：下一 tick 的身体期望速度取自它。
            const Anim::FootDefinition& definition{skeleton.Feet[footIndex]};
            const Anim::Vec3 sole{FootContactPoint(pose, definition)};
            if (kernel.FootValid[footIndex] != 0U)
            {
                kernel.FootModelVelocity[footIndex] =
                    Math::Vec3{static_cast<float>((sole.X - kernel.FootModelPosition[footIndex].x) / deltaSeconds),
                               0.0F,
                               static_cast<float>((sole.Z - kernel.FootModelPosition[footIndex].z) / deltaSeconds)};
            }
            kernel.FootModelPosition[footIndex] = Math::Vec3{sole.X, 0.0F, sole.Z};
            kernel.FootValid[footIndex] = 1U;
            // 踝线速度：逐腿接触冲量的身体目标；与鞋底材料点速度分开。
            if (definition.Ankle >= 0)
            {
                const Anim::Vec3 ankle{pose.JointPosition(definition.Ankle)};
                if (kernel.AnkleValid[footIndex] != 0U)
                {
                    kernel.AnkleModelVelocity[footIndex] = Math::Vec3{
                        static_cast<float>((ankle.X - kernel.AnkleModelPosition[footIndex].x) / deltaSeconds),
                        0.0F,
                        static_cast<float>((ankle.Z - kernel.AnkleModelPosition[footIndex].z) / deltaSeconds)};
                }
                kernel.AnkleModelPosition[footIndex] = Math::Vec3{ankle.X, 0.0F, ankle.Z};
                kernel.AnkleValid[footIndex] = 1U;
            }
            // 趾骨速度（诊断）：支撑相的趾应当相对身体向后走 ≈ 身体速度。
            if (definition.Toe >= 0)
            {
                const Anim::Vec3 toe{pose.JointPosition(definition.Toe)};
                kernel.ToeModelVelocity[footIndex] =
                    (kernel.ToeValid[footIndex] != 0U)
                        ? Math::Vec3{static_cast<float>((toe.X - kernel.ToeModelPosition[footIndex].x) / deltaSeconds),
                                     0.0F,
                                     static_cast<float>((toe.Z - kernel.ToeModelPosition[footIndex].z) / deltaSeconds)}
                        : Math::Vec3{0.0F, 0.0F, 0.0F};
                kernel.ToeModelPosition[footIndex] = Math::Vec3{toe.X, 0.0F, toe.Z};
                kernel.ToeValid[footIndex] = 1U;
            }

            const Anim::Vec3 local{sole};
            samples[footIndex].World =
                Math::Vec3{InOutApp.Movement.Position.x + (local.X * yawCosine) + (local.Z * yawSine),
                           InOutApp.Movement.Position.y + local.Y,
                           InOutApp.Movement.Position.z - (local.X * yawSine) + (local.Z * yawCosine)};
            // 绝对滑移量的是**实际最低的鞋底接触点**，不是鞋底中点：脚掌俯仰时中点会随
            // 踝转动自己移动，只有趾/跟两点能回答“脚在地面上滑没滑”。两点的世界位置
            // 与接地层同一套鞋底帧（SoleFrames），脚掌滚动时仍取真正贴地的一端。
            const Anim::FootSoleFrame& soleFrame{kernel.SoleFrames[footIndex]};
            if (soleFrame.Valid && (definition.Ankle >= 0) &&
                (static_cast<std::size_t>(definition.Ankle) < pose.Global.size()))
            {
                const Anim::Vec3 ankle{pose.JointPosition(definition.Ankle)};
                const Anim::Quat ankleRotation{pose.Global[static_cast<std::size_t>(definition.Ankle)].Rotation};
                const auto worldOf = [&](const Anim::Vec3& InLocalPoint) noexcept -> Math::Vec3
                {
                    const Anim::Vec3 model{ankle + Anim::Rotate(ankleRotation, InLocalPoint)};
                    return Math::Vec3{InOutApp.Movement.Position.x + (model.X * yawCosine) + (model.Z * yawSine),
                                      InOutApp.Movement.Position.y + model.Y,
                                      InOutApp.Movement.Position.z - (model.X * yawSine) + (model.Z * yawCosine)};
                };
                samples[footIndex].ContactToeWorld = worldOf(soleFrame.ToeLocal);
                samples[footIndex].ContactHeelWorld = worldOf(soleFrame.HeelLocal);
                samples[footIndex].HasContactPair = true;
            }
            samples[footIndex].AnkleSpeed = glm::length(kernel.FootModelVelocity[footIndex]);
        }

        // 奔跑支撑占空比低通：陡坡前馈按 1/duty 集中到触地帧。
        {
            const float stanceTarget{(kernel.StanceFootCount > 0U) ? 1.0F : 0.0F};
            const float dutyRate{std::min(1.0F, InDeltaSeconds * 2.0F)};
            kernel.StanceDuty += (stanceTarget - kernel.StanceDuty) * dutyRate;
        }

        // 2) 步幅驱动脚 = 后移最快的支撑脚。滑移只量它：另一只脚在双支撑/离地阶段
        //    本来就在滚脚或抬脚，量它只会把 authored 动作记成滑步。
        std::uint32_t driveFoot{0xFFFFFFFFU};
        float driveSpeed{0.05F};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            if (kernel.Feet[footIndex].Stance && (samples[footIndex].AnkleSpeed > driveSpeed))
            {
                driveSpeed = samples[footIndex].AnkleSpeed;
                driveFoot = footIndex;
            }
        }

        // 玩家看到的滑步 = 支撑脚鞋底在世界里的速度沿行进方向的分量。根距离比只说明
        // 代码 vs 根曲线，量不到“脚在支撑相里滑了 15%”。这里按鞋底模型速度 + 身体速度
        // 还原脚的世界速度，并把误差慢速回灌到播放率（只在高牵引时）。
        const Math::Vec3 bodyVelocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
        const float bodySpeedNow{glm::length(bodyVelocity)};
        const Math::Vec3 travelDirection{(bodySpeedNow > 0.20F) ? (bodyVelocity / bodySpeedNow)
                                                                : Math::Vec3{0.0F, 0.0F, 0.0F}};
        // 只量**已 settled、且模型速度最快**的那只支撑脚：它才是真正在蹬地/被身体越过的
        // 脚；双支撑里另一只脚正在抬离，量它只会把 toe-off 当成滑步。
        // 选**载荷份额最大**的已 settled 支撑脚：它才是真正承重、被身体越过的脚；
        // 双支撑里另一只脚正在抬离，按模型速度选会选到 toe-off 的那只。
        std::uint32_t slipFoot{Anim::MaxFeet};
        float bestLoadShare{-1.0F};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            if (!kernel.Feet[footIndex].Stance || (kernel.FootValid[footIndex] == 0U) ||
                (kernel.Feet[footIndex].StanceTicks < 4U))
            {
                continue;
            }
            if (kernel.Feet[footIndex].LoadShare > bestLoadShare)
            {
                bestLoadShare = kernel.Feet[footIndex].LoadShare;
                slipFoot = footIndex;
            }
        }
        float signedFootSlip{0.0F};
        if (slipFoot < Anim::MaxFeet)
        {
            const Math::Vec3& modelVelocity{kernel.FootModelVelocity[slipFoot]};
            const Math::Vec3 worldFoot{bodyVelocity.x + (modelVelocity.x * yawCosine) + (modelVelocity.z * yawSine),
                                       0.0F,
                                       bodyVelocity.z - (modelVelocity.x * yawSine) + (modelVelocity.z * yawCosine)};
            signedFootSlip = glm::dot(worldFoot, travelDirection);
            // 鞋底中心会随脚掌滚动移动；真正与地面接触的是趾/跟中更静止的那个点。
            // 用趾骨世界速度修正，避免把 toe-off 的脚掌滚动误记成整脚滑移。
            if (kernel.ToeValid[slipFoot] != 0U)
            {
                const Math::Vec3& toeVelocity{kernel.ToeModelVelocity[slipFoot]};
                const Math::Vec3 worldToe{bodyVelocity.x + (toeVelocity.x * yawCosine) + (toeVelocity.z * yawSine),
                                          0.0F,
                                          bodyVelocity.z - (toeVelocity.x * yawSine) + (toeVelocity.z * yawCosine)};
                const float toeSlip{glm::dot(worldToe, travelDirection)};
                if (std::fabs(toeSlip) < std::fabs(signedFootSlip))
                {
                    signedFootSlip = toeSlip;
                }
            }
        }
        kernel.FootWorldSlipMps = signedFootSlip;
        kernel.FootSlipRatio = (bodySpeedNow > 0.20F) ? (signedFootSlip / bodySpeedNow) : 0.0F;
        // 高牵引（s 小）时把播放率对齐到“支撑脚鞋底速度 = 身体速度”；冰/泥不打补丁。
        // 目标 = 当前对齐 × 身体速度 / 脚速：脚比身体慢就加速播放，脚比身体快就减速。
        //
        // 脚速取**所有已 settled 支撑脚的最大值**，与 §13.6 分母同口径（每 tick 取支撑脚
        // 最大鞋底速度），这样对齐收敛后比值直接回到 1。旧实现按载荷最大脚选脚，双支撑
        // 换脚时播放率会跳（侧移 0.95–1.14）；现在低通 3/s 把换脚尖峰滤掉。
        if ((kernel.StanceFootCount > 0U) && (kernel.SlipFraction < 0.15F) && (bodySpeedNow > 0.20F))
        {
            float footModelSpeed{0.0F};
            for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
            {
                if (!kernel.Feet[footIndex].Stance || (kernel.Feet[footIndex].StanceTicks < 4U) ||
                    (kernel.FootValid[footIndex] == 0U))
                {
                    continue;
                }
                footModelSpeed = std::max(footModelSpeed, glm::length(kernel.FootModelVelocity[footIndex]));
            }
            if (footModelSpeed > 0.20F)
            {
                // 上下界对称：片段被高估时播放率要能降到 1 以下（侧移/后退），被低估时
                // 要能升上去（斜向）。旧实现下界锁死 1.0，快脚永远无处纠正。
                const float targetAlign{
                    std::clamp(kernel.PlaybackAlign * (bodySpeedNow / footModelSpeed), 0.80F, 1.35F)};
                // 增益放慢到 3/s，滤掉换步瞬间的脚速尖峰。
                kernel.PlaybackAlign += (targetAlign - kernel.PlaybackAlign) * std::min(1.0F, InDeltaSeconds * 3.0F);
            }
        }
        else
        {
            kernel.PlaybackAlign += (1.0F - kernel.PlaybackAlign) * std::min(1.0F, InDeltaSeconds * 2.0F);
        }

        // 绝对滑移的权威口径：当前**实际最低**鞋底接触点到本次落脚锚点的水平距离。
        // 速率只作诊断；门禁、探针与面板都读 distance，避免把一 tick 的 2 cm 修正
        // 误判成 1.2 m/s 的滑移，也避免漏掉 1 mm/tick、持续一秒的 5 cm 慢拖。
        const HostBackend::FootAnchorSlipConfig slipConfig{
            std::max(0.0, static_cast<double>(kernel.Settings.SlipTeleportMeters)), kernel.Settings.SlipGraceTicks};
        float maxSlipMeters{0.0F};
        float sumSlipMeters{0.0F};
        float maxPeakSlipMeters{0.0F};
        float maxSlipSpeed{0.0F};
        float maxSlipRatio{0.0F};
        float sumSlipRatio{0.0F};
        std::uint32_t slipSamples{0U};
        std::uint32_t gateEligible{0U};
        std::uint32_t teleportCount{0U};
        std::uint32_t rollCount{0U};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            LabFootContact& foot{kernel.Feet[footIndex]};
            const bool stanceNow{foot.Stance};

            // 先选这一帧的**实际最低鞋底接触点**：脚掌俯仰时鞋底中点会随踝转动
            // 自己移动，只有趾/跟两点能回答“脚在地面上滑没滑”。两点的世界位置与
            // 接地层同一套鞋底帧。不能用内核支撑表的单点做锚：那个点会沿鞋底/支撑面
            // 滚动，把脚掌滚动读成 10 cm 级滑移。
            Math::Vec3 world{samples[footIndex].World};
            std::uint32_t point{2U};
            const std::uint32_t previousPoint{kernel.SlipContactPoint[footIndex]};
            if (samples[footIndex].HasContactPair)
            {
                const Math::Vec3& toe{samples[footIndex].ContactToeWorld};
                const Math::Vec3& heel{samples[footIndex].ContactHeelWorld};
                point = ((heel.y + 0.001F) < toe.y) ? 1U : 0U;
                if ((previousPoint < 2U) && (previousPoint != point))
                {
                    const float previousY{(previousPoint == 0U) ? toe.y : heel.y};
                    const float lowestY{(point == 0U) ? toe.y : heel.y};
                    if (previousY <= (lowestY + 0.002F))
                    {
                        point = previousPoint;
                    }
                }
                world = (point == 0U) ? toe : heel;
            }

            // 脚锁 A/B 时沿用锁的种植集合；默认看内核+动画的步态支撑相。建锚还要等
            // 显示鞋底点真正落到支撑面附近（12 mm）：支撑相可以从接触余量开始，而显示
            // 姿态的脚可能还悬在前方 5 cm，把那一帧当锚点会把落地前的接近量记成滑移。
            // 建锚后整段支撑相继续测量，不再要求每帧贴近地面。
            const bool displayTouching{
                foot.Supported &&
                (glm::dot(world - Math::Vec3{foot.ContactWorld.X, foot.ContactWorld.Y, foot.ContactWorld.Z},
                          Math::Vec3{foot.NormalWorld.X, foot.NormalWorld.Y, foot.NormalWorld.Z}) <=
                 kernel.Settings.SlipAnchorContactMeters)};
            const bool lockPlanted{((footIndex < InOutApp.MotionReport.FootCount) && kernel.Settings.FootLock) &&
                                   (InOutApp.MotionReport.Feet[footIndex].LockPhase == Anim::FootLockPhase::Planted) &&
                                   ((InOutApp.MotionReport.Feet[footIndex].Flags & 1U) != 0U)};
            const bool planted{kernel.Settings.FootLock
                                   ? lockPlanted
                                   : (stanceNow && (kernel.SlipTrackers[footIndex].HasAnchor() || displayTouching))};
            if (!planted)
            {
                (void)kernel.SlipTrackers[footIndex].Update(0.0, 0.0, false, deltaSeconds, slipConfig);
                kernel.SlipContactPoint[footIndex] = 0xFFFFFFFFU;
                foot.SlipSampleValid = false;
                foot.SlipMeters = 0.0F;
                foot.PeakSlipMeters = 0.0F;
                foot.SlipPlantTicks = 0U;
                foot.SlipGateEligible = false;
                foot.SlipTeleported = false;
                foot.SlipRollSwitch = false;
                foot.SlipSpeedMps = 0.0F;
                foot.SlipRatio = 0.0F;
                foot.HasAnkleAnchor = false;
                continue;
            }

            const auto captureAnkleAnchor = [&]() noexcept
            {
                const Anim::Quat yawRotation{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                const Anim::Vec3 ankleModel{kernel.AnkleModelPosition[footIndex].x,
                                            kernel.AnkleModelPosition[footIndex].y,
                                            kernel.AnkleModelPosition[footIndex].z};
                const Anim::Vec3 ankleWorld{Anim::Rotate(yawRotation, ankleModel)};
                foot.AnkleAnchorWorld = Anim::Vec3{
                    InOutApp.Movement.Position.x + ankleWorld.X, 0.0F, InOutApp.Movement.Position.z + ankleWorld.Z};
                foot.HasAnkleAnchor = true;
            };
            if (!foot.HasAnkleAnchor)
            {
                captureAnkleAnchor();
            }

            if ((point < 2U) && (previousPoint < 2U) && (previousPoint != point))
            {
                // 趾/跟接触点切换是脚掌滚动，不是脚在地上的滑移：把锚点移到新点。
                kernel.SlipTrackers[footIndex].Reanchor(world.x, world.z);
                foot.SlipRollSwitch = true;
                ++foot.SlipRollCount;
            }
            kernel.SlipContactPoint[footIndex] = (point < 2U) ? point : 0xFFFFFFFFU;

            const HostBackend::FootAnchorSlipSample sample{
                kernel.SlipTrackers[footIndex].Update(world.x, world.z, true, deltaSeconds, slipConfig)};
            foot.SlipMeters = static_cast<float>(sample.SlipMeters);
            foot.PeakSlipMeters = static_cast<float>(sample.PeakMeters);
            foot.SlipPlantTicks = sample.PlantTicks;
            foot.SlipGateEligible = sample.GateEligible;
            foot.SlipTeleported = sample.Teleported;
            foot.SlipTeleportCount = sample.TeleportCount;
            foot.SlipSpeedMps = static_cast<float>(sample.RateMps);
            foot.SlipRatio = (slipDenominator > 0.0F) ? (foot.SlipSpeedMps / slipDenominator) : 0.0F;
            foot.SlipSampleValid = sample.Valid;
            if (!sample.Valid)
            {
                continue;
            }
            maxSlipMeters = std::max(maxSlipMeters, foot.SlipMeters);
            sumSlipMeters += foot.SlipMeters;
            maxPeakSlipMeters = std::max(maxPeakSlipMeters, foot.PeakSlipMeters);
            maxSlipSpeed = std::max(maxSlipSpeed, foot.SlipSpeedMps);
            maxSlipRatio = std::max(maxSlipRatio, foot.SlipRatio);
            sumSlipRatio += foot.SlipRatio;
            if (sample.GateEligible)
            {
                ++gateEligible;
            }
            if (footIndex == driveFoot)
            {
                // 累计口径只取驱动脚，保持 §13.6/调速器原来的统计范围。
                kernel.SlipDistanceMeters += sample.RateMps * deltaSeconds;
            }
            ++slipSamples;
        }
        kernel.MaxSlipMeters = maxSlipMeters;
        kernel.MeanSlipMeters = (slipSamples > 0U) ? (sumSlipMeters / static_cast<float>(slipSamples)) : 0.0F;
        kernel.MaxPeakSlipMeters = std::max(kernel.MaxPeakSlipMeters, maxPeakSlipMeters);
        kernel.MaxSlipSpeedMps = maxSlipSpeed;
        kernel.MaxSlipRatio = maxSlipRatio;
        kernel.MeanSlipRatio = (slipSamples > 0U) ? (sumSlipRatio / static_cast<float>(slipSamples)) : 0.0F;
        kernel.SlipSampleCount = slipSamples;
        kernel.SlipGateEligibleCount = gateEligible;
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            teleportCount += kernel.Feet[footIndex].SlipTeleportCount;
            rollCount += kernel.Feet[footIndex].SlipRollCount;
        }
        kernel.SlipTeleportCount = teleportCount;
        kernel.SlipRollCount = rollCount;
        // 调速器的门限取**全部支撑脚**的平均；绝对滑移采样同样覆盖双脚。
        float sumStanceSlipLimit{0.0F};
        std::uint32_t stanceSlipLimitCount{0U};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            if (kernel.Feet[footIndex].Stance)
            {
                sumStanceSlipLimit += kernel.Feet[footIndex].SlipLimitMeters;
                ++stanceSlipLimitCount;
            }
        }
        kernel.SlipLimitEffectiveMeters = (stanceSlipLimitCount > 0U)
                                              ? (sumStanceSlipLimit / static_cast<float>(stanceSlipLimitCount))
                                              : std::max(0.0F, kernel.Settings.PerLegSlipLimitMeters);

        // 两段前摇的读数：t_contact（支撑确认）与 t_ramp = v_target / a_body。
        float contactLag{0.0F};
        for (std::uint32_t footIndex{0U}; footIndex < kernel.FootCount; ++footIndex)
        {
            if (kernel.Feet[footIndex].Stance)
            {
                contactLag = std::max(contactLag, kernel.Feet[footIndex].ContactLagSeconds);
            }
        }
        if (kernel.StanceFootCount > 0U)
        {
            kernel.ContactLagSeconds = contactLag;
        }
        kernel.WindupSeconds =
            ((kernel.PropulsionAccelMps2 > 0.05) && (kernel.LastSpeedMps < 0.25F) &&
             (InOutApp.Movement.GaitTarget > 0.30F) && (InOutApp.Movement.GaitSpeed < 0.60F))
                ? std::min(5.0F, static_cast<float>(InOutApp.Movement.GaitTarget / kernel.PropulsionAccelMps2))
                : 0.0F;

        // 防滑调速器：**平均绝对滑移**持续超门限（门限的 2 倍、0.12 s）才压速度。
        // 单帧换步、落脚滚动和起步加速都会带来短促尖峰；绝对距离用最大值触发会把
        // 正常落脚误压到 0.55 倍，因此仍取已过宽限期的支撑脚均值。
        const bool governorExcess{kernel.Settings.SlipGovernor && (kernel.StanceFootCount > 0U) &&
                                  (kernel.SlipGateEligibleCount > 0U) &&
                                  (kernel.MeanSlipMeters > (kernel.Settings.SlipGovernorLimitMeters * 2.0F))};
        if (governorExcess)
        {
            kernel.SlipExcessSeconds += InDeltaSeconds;
        }
        else
        {
            kernel.SlipExcessSeconds = std::max(0.0F, kernel.SlipExcessSeconds - InDeltaSeconds);
        }
        if (kernel.SlipExcessSeconds > 0.12F)
        {
            kernel.SpeedScale = std::max(0.55F, kernel.SpeedScale - (2.0F * InDeltaSeconds));
        }
        else
        {
            kernel.SpeedScale =
                std::min(1.0F, kernel.SpeedScale + (kernel.Settings.SlipGovernorRecoveryPerSecond * InDeltaSeconds));
        }
    }

    void BuildLabKernelSupportPlanes(const LabApp& InApp, Anim::MotionQuery& OutQuery) noexcept
    {
        const LabKernelState& kernel{InApp.Kernel};
        if (!kernel.Ready)
        {
            return;
        }
        OutQuery.SupportCount = 0U;
        const float yawCosine{std::cos(InApp.Movement.Yaw)};
        const float yawSine{std::sin(InApp.Movement.Yaw)};
        for (std::uint32_t footIndex{0U}; (footIndex < kernel.FootCount) && (OutQuery.SupportCount < Anim::MaxSupports);
             ++footIndex)
        {
            const LabFootContact& foot{kernel.Feet[footIndex]};
            if (!foot.Supported)
            {
                continue;
            }
            const float dx{foot.ContactWorld.X - InApp.Movement.Position.x};
            const float dz{foot.ContactWorld.Z - InApp.Movement.Position.z};
            Anim::SupportPlane& plane{OutQuery.Supports[OutQuery.SupportCount++]};
            plane.Point = Anim::Vec3{(dx * yawCosine) - (dz * yawSine),
                                     foot.ContactWorld.Y - InApp.Movement.Position.y,
                                     (dx * yawSine) + (dz * yawCosine)};
            plane.Normal = Anim::Vec3{(foot.NormalWorld.X * yawCosine) - (foot.NormalWorld.Z * yawSine),
                                      foot.NormalWorld.Y,
                                      (foot.NormalWorld.X * yawSine) + (foot.NormalWorld.Z * yawCosine)};
            plane.Friction = foot.Friction;
            plane.FootIndex = footIndex;
            plane.Flags = static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Confirmed);
            if (foot.ToeSupported)
            {
                plane.Flags |= static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Toe);
            }
            if (foot.HeelSupported)
            {
                plane.Flags |= static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Heel);
            }
        }
        OutQuery.Grounded = (OutQuery.SupportCount > 0U) ? 1U : 0U;
    }
}  // namespace Cbl::Demo::AnimationLab
