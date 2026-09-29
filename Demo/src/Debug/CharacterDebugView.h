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

    /** 一个碰撞代理球：内核配置里的探针（位置与半径都是内核系 Z 上、1/2^24 m）。 */
    struct CollisionSphere
    {
        /** 内核系位置 X，1/2^24 m（相对角色状态位置）。 */
        std::int64_t OffsetX{0};

        std::int64_t OffsetY{0};

        std::int64_t OffsetZ{0};

        /** 半径，1/2^24 m（不含皮肤；绘制时按查询半径另加皮肤）。 */
        std::int64_t RadiusRaw{0};

        /** 皮肤厚度，1/2^24 m。 */
        std::int64_t SkinWidthRaw{0};

        /** 接触类别，用于配色（@ref Cbl::Kernel::Contacts::ContactKind 的序号）。 */
        std::uint8_t Kind{0U};

        /** 角色内探针序号。 */
        std::uint32_t ProbeIndex{0U};
    };

    struct EmitInput
    {
        // 全部节点的全局变换，索引与资产节点一致（模型空间）。
        const std::vector<Math::Mat4>* NodeGlobals{nullptr};

        const Scene::SceneCollision* Collision{nullptr};

        // 本帧步长，单位秒。
        float DeltaSeconds{0.0F};

        /**
         * 角色在世界空间的变换（与渲染模型用的是同一个矩阵）。
         *
         * 骨骼求值给出的是**模型空间**的节点变换，而模型在渲染时还会乘以这个矩阵；
         * 调试层必须乘同一个矩阵，否则骨架与模型会差一个位移（这是"骨骼没贴合"的根因）。
         */
        Math::Mat4 ModelTransform{1.0F};

        /** 内核驱动的角色：供碰撞代理、支撑与接触点可视化读取。 */
        const Debug::CollisionSphere* Spheres{nullptr};

        std::uint32_t SphereCount{0U};

        /** 角色规范化状态的世界位置（Demo 系、单位 m）。 */
        Math::Vec3 CharacterPosition{};

        /** 包含层胶囊：两端球心（相对状态位置，Demo 系、单位 m）与半径。 */
        Math::Vec3 CapsuleA{};

        Math::Vec3 CapsuleB{};

        float CapsuleRadius{0.0F};

        /** 支撑法线（Demo 系、单位向量）；@c HasSupport 为假时忽略。 */
        Math::Vec3 SupportNormal{0.0F, 1.0F, 0.0F};

        bool HasSupport{false};

        /** 接触点（Demo 系、世界坐标 m），来自内核快照的冷区。 */
        const Math::Vec3* ContactPoints{nullptr};

        std::uint32_t ContactPointCount{0U};
    };

    struct DebugViewOptions
    {
        bool DrawSkeleton{true};
        bool DrawJoints{true};
        bool DrawAxes{false};
        bool DrawProbes{true};
        bool DrawTrails{true};

        /** 逐脚地面射线（原「足端探针」的射线与命中点）。 */
        bool DrawFootRays{true};

        /** 内核碰撞代理：探针球（查询半径 = 半径 + 皮肤）。 */
        bool DrawCollisionSpheres{false};

        /** 支撑法线与接触点。 */
        bool DrawSupport{false};

        /** 状态位置十字与坐标轴。 */
        bool DrawStateFrame{false};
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

        /** @return 当前显示开关；HUD 切换时以读改写的方式更新。 */
        [[nodiscard]] const DebugViewOptions& GetOptions() const noexcept;

        void ResetTrails() noexcept;

        void Emit(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept;

        [[nodiscard]] const FootProbe& GetLeftProbe() const noexcept;

        [[nodiscard]] const FootProbe& GetRightProbe() const noexcept;

    private:
        // 足端轨迹的保留点数，约 6 秒 @60fps。
        static constexpr size_t TrailCapacity{360};

        void BuildBoneSegments(const Asset::GltfAsset& InAsset) noexcept;

        void ResolveDisplayNodes(const Asset::GltfAsset& InAsset) noexcept;

        void EmitBones(DebugDraw& InOutDraw,
                       const std::vector<Math::Mat4>& InGlobals,
                       const Math::Mat4& InModel) const noexcept;

        void EmitJoints(DebugDraw& InOutDraw,
                        const std::vector<Math::Mat4>& InGlobals,
                        const Math::Mat4& InModel) const noexcept;

        void EmitAxes(DebugDraw& InOutDraw,
                      const std::vector<Math::Mat4>& InGlobals,
                      const Math::Mat4& InModel) const noexcept;

        /** 先更新两只足的探针结果，再按开关绘制地面射线。 */
        void EmitFootRays(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept;

        /** 内核碰撞代理球与皮肤提示。 */
        void EmitCollisionSpheres(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 支撑法线与接触点。 */
        void EmitSupport(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 状态位置十字与坐标轴。 */
        void EmitStateFrame(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 累积本帧足端轨迹，并按开关绘制。 */
        void EmitTrails(DebugDraw& InOutDraw) noexcept;

        /** 世界空间线框球：三个正交圆环。 */
        static void EmitWireSphere(DebugDraw& InOutDraw,
                                   const Math::Vec3& InCenter,
                                   float InRadius,
                                   const Math::Vec3& InColor) noexcept;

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
