// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CharacterDebugView.cpp
 * @brief 角色调试视图的实现。
 */

#include <Debug/CharacterDebugView.h>

#include <Cbl/Core/Contacts/Types.h>

#include <cstdio>

namespace
{
    namespace Math = Cbl::Demo::Math;
    namespace Scene = Cbl::Demo::Scene;
    namespace Kernel = Cbl::Kernel;

    using DebugDraw = Cbl::Demo::Debug::DebugDraw;
    using FootProbe = Cbl::Demo::Debug::FootProbe;

    /** 材质对应的探针配色，与场景地面分区一致。 */
    [[nodiscard]] Math::Vec3 ColorOfMaterial(Scene::SurfaceMaterial InMaterial) noexcept
    {
        switch (InMaterial)
        {
            case Scene::SurfaceMaterial::Asphalt:
                return Math::Vec3{0.70F, 0.72F, 0.75F};
            case Scene::SurfaceMaterial::WetGrass:
                return Math::Vec3{0.30F, 0.85F, 0.35F};
            case Scene::SurfaceMaterial::Sand:
                return Math::Vec3{0.95F, 0.85F, 0.35F};
            case Scene::SurfaceMaterial::Ice:
                return Math::Vec3{0.45F, 0.85F, 0.95F};
            case Scene::SurfaceMaterial::Structure:
                return Math::Vec3{0.85F, 0.82F, 0.70F};
            case Scene::SurfaceMaterial::Obstacle:
                return Math::Vec3{0.85F, 0.55F, 0.35F};
        }
        return Math::Vec3{1.0F, 1.0F, 1.0F};
    }

    /** 取变换矩阵的平移分量（glm 列主序的第 3 列）。 */
    [[nodiscard]] Math::Vec3 TranslationOf(const Math::Mat4& InMatrix) noexcept
    {
        return Math::Vec3{InMatrix[3]};
    }

    // 单个足端的探针探测距离，单位 m。
    constexpr float ProbeDistance{0.8F};

    constexpr Math::Vec3 SkeletonColor{0.30F, 0.75F, 0.95F};
    constexpr Math::Vec3 JointColor{0.95F, 0.85F, 0.30F};
    constexpr Math::Vec3 MissColor{0.95F, 0.25F, 0.25F};
    constexpr Math::Vec3 LeftTrailColor{0.95F, 0.45F, 0.20F};
    constexpr Math::Vec3 RightTrailColor{0.25F, 0.70F, 0.95F};

    // 物理可视化配色：检测体为青色、包含层胶囊为蓝色、支撑与接触为洋红/绿色。
    constexpr Math::Vec3 CollisionColor{0.20F, 0.95F, 0.95F};
    constexpr Math::Vec3 SupportColor{0.95F, 0.30F, 0.85F};
    constexpr Math::Vec3 ContactColor{0.35F, 0.95F, 0.45F};
    constexpr Math::Vec3 StateColor{0.95F, 0.95F, 0.95F};
    constexpr Math::Vec3 CapsuleColor{0.35F, 0.55F, 0.95F};

    void DrawProbe(DebugDraw& InOutDraw, const FootProbe& InProbe) noexcept
    {
        if (!InProbe.HasHit)
        {
            InOutDraw.AddLine(InProbe.Origin,
                              Math::Vec3{InProbe.Origin.x, InProbe.Origin.y - ProbeDistance, InProbe.Origin.z},
                              MissColor);
            return;
        }

        const Math::Vec3 MaterialColor{ColorOfMaterial(InProbe.Material)};

        InOutDraw.AddLine(InProbe.Origin, InProbe.Point, MaterialColor);
        InOutDraw.AddCross(InProbe.Point, 0.03F, MaterialColor);
        InOutDraw.AddArrow(InProbe.Point, InProbe.Point + (InProbe.Normal * 0.25F), MaterialColor, 0.05F);
    }

}  // namespace

namespace Cbl::Demo::Debug
{

    void CharacterDebugView::BuildBoneSegments(const Asset::GltfAsset& InAsset) noexcept
    {
        BoneSegments.clear();

        for (const int32_t JointNode : JointNodes)
        {
            if ((JointNode < 0) || (JointNode >= static_cast<int32_t>(InAsset.NodeParents.size())))
            {
                continue;
            }

            const int32_t Parent{InAsset.NodeParents[static_cast<size_t>(JointNode)]};
            if (Parent >= 0)
            {
                BoneSegments.emplace_back(Parent, JointNode);
            }
        }
    }

    void CharacterDebugView::ResolveDisplayNodes(const Asset::GltfAsset& InAsset) noexcept
    {
        // 探针优先取足尖（ball），没有则退回踝部（foot）。
        const int32_t LeftBall{InAsset.FindNode("ball_l")};
        const int32_t RightBall{InAsset.FindNode("ball_r")};
        LeftProbeNode = (LeftBall >= 0) ? LeftBall : InAsset.FindNode("foot_l");
        RightProbeNode = (RightBall >= 0) ? RightBall : InAsset.FindNode("foot_r");

        // 姿态轴只画在少量关键节点上，避免画面被淹没。
        AxisNodes.clear();
        for (const char* Name : {"root", "pelvis", "spine_03", "Head", "ball_l", "ball_r"})
        {
            const int32_t Node{InAsset.FindNode(Name)};
            if (Node >= 0)
            {
                AxisNodes.push_back(Node);
            }
        }
    }

    void CharacterDebugView::Initialize(const Asset::GltfAsset& InAsset) noexcept
    {
        AssetPtr = &InAsset;
        JointNodes = InAsset.Skin.JointNodes;

        BuildBoneSegments(InAsset);
        ResolveDisplayNodes(InAsset);
        ResetTrails();

        std::printf("调试视图: %zu 个骨骼段、%zu 个关节；足端探针节点 左=%d 右=%d\n",
                    BoneSegments.size(),
                    JointNodes.size(),
                    LeftProbeNode,
                    RightProbeNode);
    }

    void CharacterDebugView::SetOptions(const DebugViewOptions& InOptions) noexcept
    {
        ViewOptions = InOptions;
    }

    const DebugViewOptions& CharacterDebugView::GetOptions() const noexcept
    {
        return ViewOptions;
    }

    void CharacterDebugView::ResetTrails() noexcept
    {
        LeftTrail.clear();
        RightTrail.clear();
    }

    void CharacterDebugView::PushTrail(std::vector<Math::Vec3>& InOutTrail, const Math::Vec3& InPoint) noexcept
    {
        if (InOutTrail.size() >= TrailCapacity)
        {
            InOutTrail.erase(InOutTrail.begin());
        }
        InOutTrail.push_back(InPoint);
    }

    void CharacterDebugView::UpdateProbe(FootProbe& OutProbe, int32_t InNode, const EmitInput& InInput) noexcept
    {
        OutProbe = FootProbe{};

        if ((InInput.NodeGlobals == nullptr) || (InNode < 0) ||
            (InNode >= static_cast<int32_t>(InInput.NodeGlobals->size())))
        {
            return;
        }

        // 骨骼求值是模型空间的：必须乘上渲染同一个模型矩阵，否则探针与骨架都会差一个位移。
        OutProbe.Origin = TranslationOf(InInput.ModelTransform * (*InInput.NodeGlobals)[static_cast<size_t>(InNode)]);

        if (InInput.Collision == nullptr)
        {
            return;
        }

        const Scene::SurfaceHit Hit{InInput.Collision->RaycastDown(OutProbe.Origin, ProbeDistance)};
        if (Hit.HasHit)
        {
            OutProbe.HasHit = true;
            OutProbe.Point = Hit.Point;
            OutProbe.Normal = Hit.Normal;
            OutProbe.Material = Hit.Material;
            OutProbe.Clearance = OutProbe.Origin.y - Hit.Point.y;
        }
    }

    void CharacterDebugView::EmitTrail(DebugDraw& InOutDraw,
                                       const std::vector<Math::Vec3>& InTrail,
                                       const Math::Vec3& InColor) const noexcept
    {
        for (size_t Index{1}; Index < InTrail.size(); ++Index)
        {
            InOutDraw.AddLine(InTrail[Index - 1], InTrail[Index], InColor);
        }
    }

    void CharacterDebugView::EmitBones(DebugDraw& InOutDraw,
                                       const std::vector<Math::Mat4>& InGlobals,
                                       const Math::Mat4& InModel) const noexcept
    {
        for (const auto& Segment : BoneSegments)
        {
            const int32_t Parent{Segment.first};
            const int32_t Child{Segment.second};

            if ((Parent < 0) || (Parent >= static_cast<int32_t>(InGlobals.size())) || (Child < 0) ||
                (Child >= static_cast<int32_t>(InGlobals.size())))
            {
                continue;
            }

            InOutDraw.AddLine(TranslationOf(InModel * InGlobals[static_cast<size_t>(Parent)]),
                              TranslationOf(InModel * InGlobals[static_cast<size_t>(Child)]),
                              SkeletonColor);
        }
    }

    void CharacterDebugView::EmitJoints(DebugDraw& InOutDraw,
                                        const std::vector<Math::Mat4>& InGlobals,
                                        const Math::Mat4& InModel) const noexcept
    {
        for (const int32_t Joint : JointNodes)
        {
            if ((Joint < 0) || (Joint >= static_cast<int32_t>(InGlobals.size())))
            {
                continue;
            }

            InOutDraw.AddCross(TranslationOf(InModel * InGlobals[static_cast<size_t>(Joint)]), 0.02F, JointColor);
        }
    }

    void CharacterDebugView::EmitAxes(DebugDraw& InOutDraw,
                                      const std::vector<Math::Mat4>& InGlobals,
                                      const Math::Mat4& InModel) const noexcept
    {
        for (const int32_t Node : AxisNodes)
        {
            if ((Node < 0) || (Node >= static_cast<int32_t>(InGlobals.size())))
            {
                continue;
            }

            InOutDraw.AddAxes(InModel * InGlobals[static_cast<size_t>(Node)], 0.12F);
        }
    }

    void CharacterDebugView::EmitFootRays(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept
    {
        // 探针结果无论是否绘制都要更新：HUD 显示的是它们。
        UpdateProbe(LeftProbe, LeftProbeNode, InInput);
        UpdateProbe(RightProbe, RightProbeNode, InInput);

        // 兼容旧的 --debug probes：两者任一开启都画地面射线。
        if (!ViewOptions.DrawProbes && !ViewOptions.DrawFootRays)
        {
            return;
        }

        DrawProbe(InOutDraw, LeftProbe);
        DrawProbe(InOutDraw, RightProbe);
    }

    void CharacterDebugView::EmitWireSphere(DebugDraw& InOutDraw,
                                            const Math::Vec3& InCenter,
                                            float InRadius,
                                            const Math::Vec3& InColor) noexcept
    {
        if (!(InRadius > 0.0F))
        {
            return;
        }

        // 三个正交圆环拼出线框球：段数固定，避免因视角/帧率变化而抖动。
        constexpr int32_t Segments{16};
        constexpr float TwoPi{6.28318530718F};
        for (int32_t segment = 0; segment < Segments; ++segment)
        {
            const float a0{TwoPi * static_cast<float>(segment) / static_cast<float>(Segments)};
            const float a1{TwoPi * static_cast<float>(segment + 1) / static_cast<float>(Segments)};

            // XY 环（法线 +Z）
            InOutDraw.AddLine(InCenter + Math::Vec3{std::cos(a0) * InRadius, std::sin(a0) * InRadius, 0.0F},
                              InCenter + Math::Vec3{std::cos(a1) * InRadius, std::sin(a1) * InRadius, 0.0F},
                              InColor);
            // XZ 环（法线 +Y）
            InOutDraw.AddLine(InCenter + Math::Vec3{std::cos(a0) * InRadius, 0.0F, std::sin(a0) * InRadius},
                              InCenter + Math::Vec3{std::cos(a1) * InRadius, 0.0F, std::sin(a1) * InRadius},
                              InColor);
            // YZ 环（法线 +X）
            InOutDraw.AddLine(InCenter + Math::Vec3{0.0F, std::cos(a0) * InRadius, std::sin(a0) * InRadius},
                              InCenter + Math::Vec3{0.0F, std::cos(a1) * InRadius, std::sin(a1) * InRadius},
                              InColor);
        }
    }

    void CharacterDebugView::EmitCollisionSpheres(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept
    {
        if (!ViewOptions.DrawCollisionSpheres)
        {
            return;
        }

        // 包含层：一根线框胶囊（上下两个球 + 四条母线），一眼看出角色代理的体形。
        if (InInput.CapsuleRadius > 0.0F)
        {
            const Math::Vec3 a{InInput.CharacterPosition + InInput.CapsuleA};
            const Math::Vec3 b{InInput.CharacterPosition + InInput.CapsuleB};
            const Math::Vec3 side{InInput.CapsuleRadius, 0.0F, 0.0F};
            const Math::Vec3 up{0.0F, InInput.CapsuleRadius, 0.0F};
            EmitWireSphere(InOutDraw, a, InInput.CapsuleRadius, CapsuleColor);
            EmitWireSphere(InOutDraw, b, InInput.CapsuleRadius, CapsuleColor);
            InOutDraw.AddLine(a + side, b + side, CapsuleColor);
            InOutDraw.AddLine(a - side, b - side, CapsuleColor);
            InOutDraw.AddLine(a + up, b + up, CapsuleColor);
            InOutDraw.AddLine(a - up, b - up, CapsuleColor);
        }

        if ((InInput.Spheres == nullptr) || (InInput.SphereCount == 0U))
        {
            return;
        }

        constexpr double ContactQuantum{1.0 / 16777216.0};

        for (std::uint32_t index = 0U; index < InInput.SphereCount; ++index)
        {
            const CollisionSphere& sphere{InInput.Spheres[index]};
            if (sphere.RadiusRaw <= 0)
            {
                continue;
            }

            // 内核是 Z 上、Demo 是 Y 上：(x, y, z)_kernel → (x, z, y)_demo。
            const Math::Vec3 offset{static_cast<float>(static_cast<double>(sphere.OffsetX) * ContactQuantum),
                                    static_cast<float>(static_cast<double>(sphere.OffsetZ) * ContactQuantum),
                                    static_cast<float>(static_cast<double>(sphere.OffsetY) * ContactQuantum)};
            const float radius{static_cast<float>(static_cast<double>(sphere.RadiusRaw) * ContactQuantum)};
            const Math::Vec3 center{InInput.CharacterPosition + offset};

            // 简化：一个检测体只画一个球（物理半径）。查询半径 = 物理半径 + 皮肤是内核内部的事，
            // 叠圈只会让画面难读。
            EmitWireSphere(InOutDraw, center, radius, CollisionColor);
        }
    }

    void CharacterDebugView::EmitSupport(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept
    {
        if (!ViewOptions.DrawSupport)
        {
            return;
        }

        if (InInput.HasSupport)
        {
            // 支撑法线：从角色胸口朝法线方向画一根箭头，长度固定便于比较朝向。
            const Math::Vec3 origin{InInput.CharacterPosition + Math::Vec3{0.0F, 0.8F, 0.0F}};
            InOutDraw.AddArrow(origin, origin + (InInput.SupportNormal * 0.6F), SupportColor, 0.08F);
        }

        if ((InInput.ContactPoints != nullptr) && (InInput.ContactPointCount > 0U))
        {
            for (std::uint32_t index = 0U; index < InInput.ContactPointCount; ++index)
            {
                InOutDraw.AddCross(InInput.ContactPoints[index], 0.04F, ContactColor);
            }
        }
    }

    void CharacterDebugView::EmitStateFrame(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept
    {
        if (!ViewOptions.DrawStateFrame || (InInput.Spheres == nullptr))
        {
            return;
        }

        // 规范化状态位置 = 角色世界位置；坐标轴长度 0.4 m 便于看清朝向。
        InOutDraw.AddCross(InInput.CharacterPosition, 0.12F, StateColor);
        InOutDraw.AddAxes(glm::translate(Math::Mat4{1.0F}, InInput.CharacterPosition), 0.4F);
    }

    void CharacterDebugView::EmitTrails(DebugDraw& InOutDraw) noexcept
    {
        if (!ViewOptions.DrawTrails)
        {
            return;
        }

        if (LeftProbe.HasHit)
        {
            PushTrail(LeftTrail, LeftProbe.Point);
        }
        if (RightProbe.HasHit)
        {
            PushTrail(RightTrail, RightProbe.Point);
        }

        EmitTrail(InOutDraw, LeftTrail, LeftTrailColor);
        EmitTrail(InOutDraw, RightTrail, RightTrailColor);
    }

    void CharacterDebugView::Emit(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept
    {
        if ((AssetPtr == nullptr) || (InInput.NodeGlobals == nullptr))
        {
            return;
        }

        const std::vector<Math::Mat4>& Globals{*InInput.NodeGlobals};

        const Math::Mat4& Model{InInput.ModelTransform};

        if (ViewOptions.DrawSkeleton)
        {
            EmitBones(InOutDraw, Globals, Model);
        }

        if (ViewOptions.DrawJoints)
        {
            EmitJoints(InOutDraw, Globals, Model);
        }

        if (ViewOptions.DrawAxes)
        {
            EmitAxes(InOutDraw, Globals, Model);
        }

        EmitFootRays(InOutDraw, InInput);
        // 碰撞代理球图层已移除：探针几何由宿主的数据结构表达，不再画一层可能错位的代理。
        EmitSupport(InOutDraw, InInput);
        EmitStateFrame(InOutDraw, InInput);
        EmitTrails(InOutDraw);
    }

    const FootProbe& CharacterDebugView::GetLeftProbe() const noexcept
    {
        return LeftProbe;
    }

    const FootProbe& CharacterDebugView::GetRightProbe() const noexcept
    {
        return RightProbe;
    }
}  // namespace Cbl::Demo::Debug
