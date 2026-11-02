// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CharacterDebugView.h
 * @brief 角色调试视图：骨架、逐子体支撑探针与轨迹。
 *
 * **本视图不做任何几何查询**：脚下的支撑面来自宿主侧 @c Host::Backend::DemoSubBodySupportTable
 * （规范 §9.7 的逐脚地面判定产在宿主，见 @ref EmitInput::Support）。依赖方向是 @c debug → host → core
 * （规范 §16.3）：调试层只消费游戏逻辑要用的同一份数据，可视化因此不可能与逻辑各说各话。
 */

#pragma once

#include <Demo/Asset/GltfAsset.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Cbl/Host/Backend/DemoHostCharacter.h>
#include <Demo/Kit/Math/Types.h>

#include <cstdint>
#include <utility>
#include <vector>

namespace Cbl::Demo::Debug
{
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

    /** 一个定向碰撞代理盒：位置与逐轴半长都是内核系 Z 上、1/2^24 m；姿态 Q0.15（局部 → 内核系）。 */
    struct CollisionBox
    {
        /** 相对角色状态位置的内核系偏移，1/2^24 m。 */
        std::int64_t OffsetX{0};

        std::int64_t OffsetY{0};

        std::int64_t OffsetZ{0};

        /** 逐轴半长（盒局部轴），1/2^24 m（不含皮肤；绘制时按查询半长另加皮肤）。 */
        std::int64_t HalfExtentsX{0};

        std::int64_t HalfExtentsY{0};

        std::int64_t HalfExtentsZ{0};

        /** 盒局部轴 → 内核系 的姿态四元数，Q0.15，分量序 (x, y, z, w)。 */
        std::int16_t OrientationX{0};

        std::int16_t OrientationY{0};

        std::int16_t OrientationZ{0};

        std::int16_t OrientationW{0};

        /** 皮肤厚度，1/2^24 m。 */
        std::int64_t SkinWidthRaw{0};

        /** 接触类别，用于配色（@ref Cbl::Kernel::Contacts::ContactKind 的序号）。 */
        std::uint8_t Kind{0U};

        /** 角色内探针序号。 */
        std::uint32_t ProbeIndex{0U};
    };

    /**
     * 一个容纳层形状（规范 §9.3 的"按状态选定的固定形状组"）：状态相对偏移 + 半径 / 胶囊半高 / 盒。
     *
     * 形状由字段存在性选定，与宿主子体 @c Cbl::Host::Backend::DemoContactProbe 的 @c Shape 同一口径
     * （盒 > 胶囊 > 球）：@ref HalfExtents 任一分量 > 0 即盒，其次 @ref CapsuleHalfHeightRaw > 0 即胶囊，
     * 否则球。填充方只挑 @c Role != @c ContactProbe 的子体，因此画的正是包含层扫掠的形状。
     *
     * 放在 @ref EmitInput 里而不是配置里：跟骨骼的子体（脚底盒）的偏移与姿态**每帧**都由骨骼矩阵解出。
     */
    struct ContainmentShape
    {
        /** 相对角色状态位置的内核系偏移，1/2^24 m。 */
        std::int64_t OffsetX{0};

        std::int64_t OffsetY{0};

        std::int64_t OffsetZ{0};

        /** 半径，1/2^24 m（物理，不含皮肤）。 */
        std::int64_t RadiusRaw{0};

        /** 胶囊半高，1/2^24 m；0 表示球。 */
        std::int64_t CapsuleHalfHeightRaw{0};

        /** 盒的逐轴半长，1/2^24 m（物理，不含皮肤）；任一分量 > 0 时按盒。 */
        std::int64_t HalfExtentsX{0};

        std::int64_t HalfExtentsY{0};

        std::int64_t HalfExtentsZ{0};

        /** 盒局部轴 → 内核系 的姿态，Q0.15；全零视为单位四元数（轴对齐盒）。 */
        std::int16_t OrientationX{0};

        std::int16_t OrientationY{0};

        std::int16_t OrientationZ{0};

        std::int16_t OrientationW{0};
    };

    struct EmitInput
    {
        // 全部节点的全局变换，索引与资产节点一致（模型空间）。
        const std::vector<Math::Mat4>* NodeGlobals{nullptr};

        /**
         * 宿主逐子体支撑表（规范 §9.7 的逐脚地面判定）：调试视图**只读**它。
         *
         * 射线起点 / 命中点 / 法线 / 材质全部来自宿主，视图自己不再查几何——这就是消除分层倒挂的那一步：
         * 数据在宿主侧只有一份，debug 与 HUD 都是它的消费者（规范 §16.3 的 @c debug → core 只读方向）。
         */
        const Cbl::Host::Backend::DemoSubBodySupportTable* Support{nullptr};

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

        /** 定向碰撞代理盒（与 @ref Spheres 二选一或并存）。 */
        const Debug::CollisionBox* Boxes{nullptr};

        std::uint32_t BoxCount{0U};

        /** 角色规范化状态的世界位置（Demo 系、单位 m）。 */
        Math::Vec3 CharacterPosition{};

        /** 包含层形状组（规范 §9.3）：躯干胶囊 + 脚底球等。 */
        const ContainmentShape* Containment{nullptr};

        std::uint32_t ContainmentCount{0U};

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

        /** 逐子体支撑探针：把宿主向下查询的起点 / 命中点 / 法线画出来（数据源在宿主侧）。 */
        bool DrawFootRays{true};

        /** 接触层探针球（查询半径 = 半径 + 皮肤）。 */
        bool DrawCollisionSpheres{false};

        /** 接触层探针盒（定向，含朝向与皮肤）。 */
        bool DrawCollisionBoxes{false};

        /** 包含层形状组（躯干胶囊 + 脚底球）。 */
        bool DrawContainment{false};

        /** 支撑法线与接触点。 */
        bool DrawSupport{false};

        /** 状态位置十字与坐标轴。 */
        bool DrawStateFrame{false};

        /** Motion Matching 查询轨迹 / 候选未来轨迹预览。 */
        bool DrawMotionMatching{true};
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

        /** 按子体列表绘制宿主给出的支撑探针（未命中时画满量程线段）。 */
        void EmitSupportProbes(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 内核碰撞代理球与皮肤提示。 */
        void EmitCollisionSpheres(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 接触层探针盒（定向）与皮肤提示。 */
        void EmitCollisionBoxes(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 包含层形状组（规范 §9.3）：球或胶囊。 */
        void EmitContainment(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 支撑法线与接触点。 */
        void EmitSupport(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 状态位置十字与坐标轴。 */
        void EmitStateFrame(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept;

        /** 按子体列表累积本帧支撑命中点的轨迹，并按开关绘制。 */
        void EmitTrails(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept;

        /** 世界空间线框球：三个正交圆环。 */
        static void EmitWireSphere(DebugDraw& InOutDraw,
                                   const Math::Vec3& InCenter,
                                   float InRadius,
                                   const Math::Vec3& InColor) noexcept;

        /** 世界空间线框盒：8 个角 + 12 条棱。 */
        static void EmitWireBox(DebugDraw& InOutDraw,
                                const Math::Vec3& InCenter,
                                const glm::mat3& InRotation,
                                const Math::Vec3& InHalfExtents,
                                const Math::Vec3& InColor) noexcept;

        void PushTrail(std::vector<Math::Vec3>& InOutTrail, const Math::Vec3& InPoint) noexcept;
        void EmitTrail(DebugDraw& InOutDraw,
                       const std::vector<Math::Vec3>& InTrail,
                       const Math::Vec3& InColor) const noexcept;

        const Asset::GltfAsset* AssetPtr{nullptr};
        DebugViewOptions ViewOptions{};
        std::vector<std::pair<int32_t, int32_t>> BoneSegments;
        std::vector<int32_t> JointNodes;
        std::vector<int32_t> AxisNodes;

        /**
         * 逐子体轨迹，按探针表下标索引（@c MaxDemoProbes 条，多足只是多几条）。
         *
         * 与旧实现的两条 @c LeftTrail / @c RightTrail 不同：这里没有任何左右概念，只有子体序号。
         */
        std::vector<Math::Vec3> Trails[Cbl::Host::Backend::MaxDemoProbes];
    };
}  // namespace Cbl::Demo::Debug
