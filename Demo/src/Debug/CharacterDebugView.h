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
    /** 单个足端的探针结果。 */
    struct FootProbe
    {
        bool bHit{false};
        Math::Vec3 Origin{};
        Math::Vec3 Point{};
        Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        Scene::ESurfaceMaterial Material{Scene::ESurfaceMaterial::Asphalt};

        // 足端到命中面的高度差，单位 m。
        float Clearance{0.0F};
    };

    /** 一帧的调试输入。 */
    struct EmitInput
    {
        // 全部节点的全局变换，索引与资产节点一致。
        const std::vector<Math::Mat4>* NodeGlobals{nullptr};

        // 场景碰撞表示，用于足端探针。
        const Scene::SceneCollision* Collision{nullptr};

        // 本帧步长，单位秒。
        float DeltaSeconds{0.0F};
    };

    /** 角色调试视图的显示开关。 */
    struct DebugViewOptions
    {
        bool bDrawSkeleton{true};
        bool bDrawJoints{true};
        bool bDrawAxes{false};
        bool bDrawProbes{true};
        bool bDrawTrails{true};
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

        /** 设置显示开关。 */
        void SetOptions(const DebugViewOptions& InOptions) noexcept;

        /** 清空足端轨迹。 */
        void ResetTrails() noexcept;

        /** 生成当前帧的调试图元。 */
        void Emit(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept;

        /** @return 左足探针结果。 */
        [[nodiscard]] const FootProbe& GetLeftProbe() const noexcept;

        /** @return 右足探针结果。 */
        [[nodiscard]] const FootProbe& GetRightProbe() const noexcept;

    private:
        // 足端轨迹的保留点数，约 6 秒 @60fps。
        static constexpr size_t TrailCapacity{360};

        /** 由关节父子关系构造骨骼段列表。 */
        void BuildBoneSegments(const Asset::GltfAsset& InAsset) noexcept;

        /** 解析足端探针与姿态轴所用的节点。 */
        void ResolveDisplayNodes(const Asset::GltfAsset& InAsset) noexcept;

        /** 画出骨骼连线。 */
        void EmitBones(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept;

        /** 画出关节点。 */
        void EmitJoints(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept;

        /** 画出关键节点的姿态轴。 */
        void EmitAxes(DebugDraw& InOutDraw, const std::vector<Math::Mat4>& InGlobals) const noexcept;

        /** 探测并画出足端探针。 */
        void EmitProbes(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept;

        /** 累积并画出足端轨迹。 */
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
