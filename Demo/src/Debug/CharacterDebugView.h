// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CharacterDebugView.h
 * @brief 角色调试视图：骨架、足端探针与足端轨迹。
 */

#pragma once

#include <Asset/GltfAsset.h>
#include <Debug/DebugDraw.h>
#include <Math/Types.h>
#include <Scene/SceneCollision.h>

#include <cstdint>
#include <utility>
#include <vector>

namespace Cbl::Demo::Debug
{
    struct FootProbe
    {
        bool HasHit{false};
        Math::Vec3 Origin{};
        Math::Vec3 Point{};
        Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        Scene::SurfaceMaterial Material{Scene::SurfaceMaterial::Asphalt};

        // 足端到命中面的高度差，单位 m。
        float Clearance{0.0F};
    };

    struct EmitInput
    {
        // 全部节点的全局变换，索引与资产节点一致。
        const std::vector<Math::Mat4>* NodeGlobals{nullptr};

        const Scene::SceneCollision* Collision{nullptr};

        // 本帧步长，单位秒。
        float DeltaSeconds{0.0F};
    };

    struct DebugViewOptions
    {
        bool DrawSkeleton{true};
        bool DrawJoints{true};
        bool DrawAxes{false};
        bool DrawProbes{true};
        bool DrawTrails{true};
    };

    /**
     * 生成角色相关的调试图元。
     *
     * @note 不持有资产所有权；资产必须在视图生命周期内保持有效。
     */
    class CharacterDebugView
    {
    public:
        void Initialize(const Asset::GltfAsset& InAsset) noexcept;

        void SetOptions(const DebugViewOptions& InOptions) noexcept;

        void ResetTrails() noexcept;

        void Emit(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept;

        [[nodiscard]] const FootProbe& GetLeftProbe() const noexcept;

        [[nodiscard]] const FootProbe& GetRightProbe() const noexcept;

    private:
        // 足端轨迹的保留点数，约 6 秒 @60fps。
        static constexpr size_t TrailCapacity{360};

        void BuildBoneSegments(const Asset::GltfAsset& InAsset) noexcept;

        void ResolveDisplayNodes(const Asset::GltfAsset& InAsset) noexcept;

        void EmitBones(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept;

        void EmitJoints(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept;

        void EmitAxes(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept;

        /** 先更新两只足的探针结果，再按开关绘制。 */
        void EmitProbes(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept;

        /** 累积本帧足端轨迹，并按开关绘制。 */
        void EmitTrails(DebugDraw& InOutDraw) noexcept;

        void UpdateProbe(FootProbe& OutProbe, int32_t InNode, const EmitInput& InInput) noexcept;
        void PushTrail(std::vector<Math::Vec3>& InOutTrail, const Math::Vec3& InPoint) noexcept;
        void EmitTrail(DebugDraw& InOutDraw,
                       const std::vector<Math::Vec3>& InTrail,
                       const Math::Vec3& InColor) const noexcept;

        const Asset::GltfAsset* AssetPtr{nullptr};
        DebugViewOptions ViewOptions{};
        std::vector<std::pair<int32_t, int32_t>> BoneSegments;
        std::vector<int32_t> JointNodes;
        std::vector<int32_t> AxisNodes;
        int32_t LeftProbeNode{-1};
        int32_t RightProbeNode{-1};
        FootProbe LeftProbe{};
        FootProbe RightProbe{};
        std::vector<Math::Vec3> LeftTrail;
        std::vector<Math::Vec3> RightTrail;
    };
}  // namespace Cbl::Demo::Debug
