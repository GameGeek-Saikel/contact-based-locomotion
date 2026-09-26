// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CharacterDebugView.cpp
 * @brief 角色调试视图的实现。
 */

#include <Debug/CharacterDebugView.h>

#include <cstdio>

namespace Cbl::Demo::Debug
{
    namespace
    {
        /** 材质对应的探针配色，与场景地面分区一致。 */
        [[nodiscard]] Math::Vec3 ColorOfMaterial(Scene::ESurfaceMaterial InMaterial) noexcept
        {
            switch (InMaterial)
            {
                case Scene::ESurfaceMaterial::Asphalt:
                    return Math::Vec3{0.70F, 0.72F, 0.75F};
                case Scene::ESurfaceMaterial::WetGrass:
                    return Math::Vec3{0.30F, 0.85F, 0.35F};
                case Scene::ESurfaceMaterial::Sand:
                    return Math::Vec3{0.95F, 0.85F, 0.35F};
                case Scene::ESurfaceMaterial::Ice:
                    return Math::Vec3{0.45F, 0.85F, 0.95F};
                case Scene::ESurfaceMaterial::Structure:
                    return Math::Vec3{0.85F, 0.82F, 0.70F};
                case Scene::ESurfaceMaterial::Obstacle:
                    return Math::Vec3{0.85F, 0.55F, 0.35F};
            }
            return Math::Vec3{1.0F, 1.0F, 1.0F};
        }

        /** 从变换矩阵中取出平移分量。 */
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

        /** 画出一只足端的探针结果。 */
        void DrawProbe(DebugDraw& InOutDraw, const FootProbe& InProbe) noexcept
        {
            if (!InProbe.bHit)
            {
                InOutDraw.AddLine(InProbe.Origin,
                                  Math::Vec3{InProbe.Origin.x, InProbe.Origin.y - ProbeDistance, InProbe.Origin.z},
                                  MissColor);
                return;
            }

            const Math::Vec3 MaterialColor{ColorOfMaterial(InProbe.Material)};

            // 射线本体：由足端指向命中点；再补命中点十字与地面法线。
            InOutDraw.AddLine(InProbe.Origin, InProbe.Point, MaterialColor);
            InOutDraw.AddCross(InProbe.Point, 0.03F, MaterialColor);
            InOutDraw.AddArrow(InProbe.Point, InProbe.Point + (InProbe.Normal * 0.25F), MaterialColor, 0.05F);
        }

    }  // namespace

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

        OutProbe.Origin = TranslationOf((*InInput.NodeGlobals)[static_cast<size_t>(InNode)]);

        if (InInput.Collision == nullptr)
        {
            return;
        }

        const Scene::SurfaceHit Hit{InInput.Collision->RaycastDown(OutProbe.Origin, ProbeDistance)};
        if (Hit.bHit)
        {
            OutProbe.bHit = true;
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

    void CharacterDebugView::EmitBones(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept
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

            InOutDraw.AddLine(TranslationOf(InGlobals[static_cast<size_t>(Parent)]),
                              TranslationOf(InGlobals[static_cast<size_t>(Child)]),
                              SkeletonColor);
        }
    }

    void CharacterDebugView::EmitJoints(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept
    {
        for (const int32_t Joint : JointNodes)
        {
            if ((Joint < 0) || (Joint >= static_cast<int32_t>(InGlobals.size())))
            {
                continue;
            }

            InOutDraw.AddCross(TranslationOf(InGlobals[static_cast<size_t>(Joint)]), 0.02F, JointColor);
        }
    }

    void CharacterDebugView::EmitAxes(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept
    {
        for (const int32_t Node : AxisNodes)
        {
            if ((Node < 0) || (Node >= static_cast<int32_t>(InGlobals.size())))
            {
                continue;
            }

            InOutDraw.AddAxes(InGlobals[static_cast<size_t>(Node)], 0.12F);
        }
    }

    void CharacterDebugView::EmitProbes(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept
    {
        UpdateProbe(LeftProbe, LeftProbeNode, InInput);
        UpdateProbe(RightProbe, RightProbeNode, InInput);

        if (!ViewOptions.bDrawProbes)
        {
            return;
        }

        DrawProbe(InOutDraw, LeftProbe);
        DrawProbe(InOutDraw, RightProbe);
    }

    void CharacterDebugView::EmitTrails(DebugDraw& InOutDraw) noexcept
    {
        if (!ViewOptions.bDrawTrails)
        {
            return;
        }

        if (LeftProbe.bHit)
        {
            PushTrail(LeftTrail, LeftProbe.Point);
        }
        if (RightProbe.bHit)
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

        if (ViewOptions.bDrawSkeleton)
        {
            EmitBones(InOutDraw, Globals);
        }

        if (ViewOptions.bDrawJoints)
        {
            EmitJoints(InOutDraw, Globals);
        }

        if (ViewOptions.bDrawAxes)
        {
            EmitAxes(InOutDraw, Globals);
        }

        EmitProbes(InOutDraw, InInput);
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
