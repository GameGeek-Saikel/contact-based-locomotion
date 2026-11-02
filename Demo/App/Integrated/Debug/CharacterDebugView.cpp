// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CharacterDebugView.cpp
 * @brief 角色调试视图的实现。
 */

#include <Integrated/Debug/CharacterDebugView.h>

#include <Cbl/Core/Contacts/Types.h>
#include <Demo/Kit/Scene/SceneCollision.h>

#include <cstdio>

namespace
{
    namespace Math = Cbl::Demo::Math;
    namespace Scene = Cbl::Demo::Scene;
    namespace Kernel = Cbl::Kernel;
    namespace HostGeometry = Cbl::Host::Geometry;

    using DebugDraw = Cbl::Demo::Debug::DebugDraw;
    using SubBodySupport = Cbl::Host::Backend::DemoSubBodySupport;

    /** @return 1/2^24 m 的定标整数（内核系）→ 米。 */
    [[nodiscard]] float MetersOf(std::int64_t InRaw) noexcept
    {
        return static_cast<float>(Kernel::Contacts::DequantizeContactPosition(InRaw));
    }

    /**
     * @brief 内核系定标点 (X, Y, Z) → Demo 系米 (x, y, z)。
     *
     * 内核是 Z 上、Demo 是 Y 上：@c Demo(X, Y, Z) = 内核(X, Z, Y)（与渲染用的 @c KernelToDemoPosition 同一口径）。
     */
    [[nodiscard]] Math::Vec3 KernelToDemoPoint(const HostGeometry::KernelRaw3& InRaw) noexcept
    {
        return Math::Vec3{MetersOf(InRaw.X), MetersOf(InRaw.Z), MetersOf(InRaw.Y)};
    }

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

    /**
     * @brief 内核系姿态四元数（Q0.15）→ Demo 系旋转矩阵。
     *
     * 内核是 Z 上、Demo 是 Y 上，向量轴序为 Demo(x, y, z) = 内核(x, z, y)：对旋转矩阵的**列**做同样的
     * 轴换即可（等价于共轭 P·R·P）。
     */
    [[nodiscard]] glm::mat3 KernelOrientationToDemo(std::int16_t InX,
                                                    std::int16_t InY,
                                                    std::int16_t InZ,
                                                    std::int16_t InW) noexcept
    {
        const Math::Quat kernel{
            Math::SafeNormalize(Math::FromXyzw(static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InX)),
                                               static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InY)),
                                               static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InZ)),
                                               static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InW))))};
        const glm::mat3 rotation{glm::mat3_cast(kernel)};
        return glm::mat3(rotation[0].x,
                         rotation[0].z,
                         rotation[0].y,
                         rotation[1].x,
                         rotation[1].z,
                         rotation[1].y,
                         rotation[2].x,
                         rotation[2].z,
                         rotation[2].y);
    }

    constexpr Math::Vec3 SkeletonColor{0.30F, 0.75F, 0.95F};
    constexpr Math::Vec3 JointColor{0.95F, 0.85F, 0.30F};
    constexpr Math::Vec3 MissColor{0.95F, 0.25F, 0.25F};

    /** 逐子体轨迹配色，按子体序号循环取用；没有左右之分。 */
    constexpr Math::Vec3 TrailPalette[3]{{0.95F, 0.45F, 0.20F}, {0.25F, 0.70F, 0.95F}, {0.45F, 0.95F, 0.45F}};

    // 物理可视化配色：检测体为青色、包含层胶囊为蓝色、支撑与接触为洋红/绿色。
    constexpr Math::Vec3 CollisionColor{0.20F, 0.95F, 0.95F};
    constexpr Math::Vec3 PhysicalCollisionColor{0.95F, 0.60F, 0.20F};
    constexpr Math::Vec3 SupportColor{0.95F, 0.30F, 0.85F};
    constexpr Math::Vec3 ContactColor{0.35F, 0.95F, 0.45F};
    constexpr Math::Vec3 StateColor{0.95F, 0.95F, 0.95F};
    constexpr Math::Vec3 CapsuleColor{0.35F, 0.55F, 0.95F};

    /**
     * @brief 画一个子体的支撑探针：宿主给出的起点 / 命中点 / 法线，视图不再自己查几何。
     *
     * 真值在宿主侧（规范 §9.7 的 @c sweepDown 产在宿主），这里只是把它画出来；未命中时按宿主用的
     * 量程画一条空线段，读起来就是"脚下 0.8 m 内没有可承载面"。
     */
    void DrawSupportProbe(DebugDraw& InOutDraw, const SubBodySupport& InSupport, std::int64_t InRangeRaw) noexcept
    {
        const Math::Vec3 origin{KernelToDemoPoint(InSupport.Origin)};
        if (InSupport.HasSupport == 0U)
        {
            InOutDraw.AddLine(origin, origin - Math::Vec3{0.0F, MetersOf(InRangeRaw), 0.0F}, MissColor);
            return;
        }

        const Math::Vec3 point{KernelToDemoPoint(InSupport.Point)};
        const Math::Vec3 normal{static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InSupport.NormalX)),
                                static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InSupport.NormalZ)),
                                static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InSupport.NormalY))};
        const Math::Vec3 materialColor{ColorOfMaterial(static_cast<Scene::SurfaceMaterial>(InSupport.Material))};

        InOutDraw.AddLine(origin, point, materialColor);
        InOutDraw.AddCross(point, 0.03F, materialColor);
        InOutDraw.AddArrow(point, point + (normal * 0.25F), materialColor, 0.05F);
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
        // 这里**不再解析任何"左 / 右探针节点"**：子体集合与它的支撑数据完全来自宿主探针表
        // （@ref EmitInput::Support），视图按子体列表遍历即可。姿态轴只画在少量关键节点上。
        AxisNodes.clear();
        for (const char* Name : {"root", "pelvis", "spine_03", "Head"})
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

        std::printf("调试视图: %zu 个骨骼段、%zu 个关节；逐子体支撑来自宿主（debug 只画不查）\n",
                    BoneSegments.size(),
                    JointNodes.size());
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
        for (std::vector<Math::Vec3>& trail : Trails)
        {
            trail.clear();
        }
    }

    void CharacterDebugView::PushTrail(std::vector<Math::Vec3>& InOutTrail, const Math::Vec3& InPoint) noexcept
    {
        if (InOutTrail.size() >= TrailCapacity)
        {
            InOutTrail.erase(InOutTrail.begin());
        }
        InOutTrail.push_back(InPoint);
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

    void CharacterDebugView::EmitSupportProbes(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept
    {
        // 数据源是宿主逐子体支撑表（规范 §9.7）：视图只画，不查几何，也不持有"哪个子体是哪条腿"的概念。
        if ((InInput.Support == nullptr) || (!ViewOptions.DrawProbes && !ViewOptions.DrawFootRays))
        {
            return;
        }

        const std::uint32_t capacity{static_cast<std::uint32_t>(Cbl::Host::Backend::MaxDemoProbes)};
        const std::uint32_t count{(InInput.Support->Count < capacity) ? InInput.Support->Count : capacity};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            DrawSupportProbe(InOutDraw, InInput.Support->Entries[index], InInput.Support->RangeRaw);
        }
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

    void CharacterDebugView::EmitWireBox(DebugDraw& InOutDraw,
                                         const Math::Vec3& InCenter,
                                         const glm::mat3& InRotation,
                                         const Math::Vec3& InHalfExtents,
                                         const Math::Vec3& InColor) noexcept
    {
        Math::Vec3 corner[8]{};
        for (int index = 0; index < 8; ++index)
        {
            const float signX{((index & 1) != 0) ? 1.0F : -1.0F};
            const float signY{((index & 2) != 0) ? 1.0F : -1.0F};
            const float signZ{((index & 4) != 0) ? 1.0F : -1.0F};
            corner[index] =
                InCenter +
                (InRotation * Math::Vec3{signX * InHalfExtents.x, signY * InHalfExtents.y, signZ * InHalfExtents.z});
        }
        constexpr int Edges[12][2]{
            {0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
        for (const auto& edge : Edges)
        {
            InOutDraw.AddLine(corner[edge[0]], corner[edge[1]], InColor);
        }
    }

    /**
     * @brief 世界空间线框胶囊：两端半球经线 + 圆柱母线 + 两条赤道圆。
     *
     * 胶囊轴由 @p InA → @p InB 给出（不假定竖直），所以母线必须**绕轴**均匀分布。
     */
    void EmitWireCapsule(DebugDraw& InOutDraw,
                         const Math::Vec3& InA,
                         const Math::Vec3& InB,
                         float InRadius,
                         const Math::Vec3& InColor) noexcept
    {
        {
            const Math::Vec3 a{InA};
            const Math::Vec3 b{InB};
            const Math::Vec3 axisVector{b - a};
            const float axisLengthSquared{(axisVector.x * axisVector.x) + (axisVector.y * axisVector.y) +
                                          (axisVector.z * axisVector.z)};
            if (axisLengthSquared > 1.0e-10F)
            {
                const float inverseAxis{1.0F / std::sqrt(axisLengthSquared)};
                const Math::Vec3 axis{
                    axisVector.x * inverseAxis, axisVector.y * inverseAxis, axisVector.z * inverseAxis};
                // 与轴垂直的一对正交基：先挑一个与轴不平行的参考向量，两次叉乘即可。
                const Math::Vec3 reference{(std::fabs(axis.y) < 0.9F) ? Math::Vec3{0.0F, 1.0F, 0.0F}
                                                                      : Math::Vec3{1.0F, 0.0F, 0.0F}};
                const Math::Vec3 basisU{Math::SafeNormalize(Math::Vec3{(reference.y * axis.z) - (reference.z * axis.y),
                                                                       (reference.z * axis.x) - (reference.x * axis.z),
                                                                       (reference.x * axis.y) - (reference.y * axis.x)},
                                                            Math::Vec3{1.0F, 0.0F, 0.0F})};
                const Math::Vec3 basisV{Math::Vec3{(axis.y * basisU.z) - (axis.z * basisU.y),
                                                   (axis.z * basisU.x) - (axis.x * basisU.z),
                                                   (axis.x * basisU.y) - (axis.y * basisU.x)}};

                const float radius{InRadius};
                constexpr int32_t Segments{16};
                constexpr int32_t Meridians{8};
                constexpr float TwoPi{6.28318530718F};
                constexpr float HalfPi{1.57079632679F};

                for (int32_t meridian = 0; meridian < Meridians; ++meridian)
                {
                    const float angle{TwoPi * static_cast<float>(meridian) / static_cast<float>(Meridians)};
                    const Math::Vec3 radial{(basisU * std::cos(angle)) + (basisV * std::sin(angle))};
                    const Math::Vec3 equatorA{a + (radial * radius)};
                    const Math::Vec3 equatorB{b + (radial * radius)};

                    // 圆柱母线。
                    InOutDraw.AddLine(equatorA, equatorB, InColor);

                    // 两端半球经线：从赤道按极角扫到极点，逐段折线。
                    Math::Vec3 previousA{equatorA};
                    Math::Vec3 previousB{equatorB};
                    for (int32_t step = 1; step <= Segments / 2; ++step)
                    {
                        const float polar{HalfPi * static_cast<float>(step) / static_cast<float>(Segments / 2)};
                        const float radialScale{std::cos(polar) * radius};
                        const float axisScale{std::sin(polar) * radius};
                        const Math::Vec3 nextA{a + (radial * radialScale) - (axis * axisScale)};
                        const Math::Vec3 nextB{b + (radial * radialScale) + (axis * axisScale)};
                        InOutDraw.AddLine(previousA, nextA, InColor);
                        InOutDraw.AddLine(previousB, nextB, InColor);
                        previousA = nextA;
                        previousB = nextB;
                    }
                }

                // 两条赤道圆：半球与圆柱的分界，缺了它只看得见"两个球"。
                for (int32_t segment = 0; segment < Segments; ++segment)
                {
                    const float a0{TwoPi * static_cast<float>(segment) / static_cast<float>(Segments)};
                    const float a1{TwoPi * static_cast<float>(segment + 1) / static_cast<float>(Segments)};
                    const Math::Vec3 r0{(basisU * std::cos(a0)) + (basisV * std::sin(a0))};
                    const Math::Vec3 r1{(basisU * std::cos(a1)) + (basisV * std::sin(a1))};
                    InOutDraw.AddLine(a + (r0 * radius), a + (r1 * radius), InColor);
                    InOutDraw.AddLine(b + (r0 * radius), b + (r1 * radius), InColor);
                }
            }
        }
    }

    void CharacterDebugView::EmitContainment(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept
    {
        if (!ViewOptions.DrawContainment || (InInput.Containment == nullptr) || (InInput.ContainmentCount == 0U))
        {
            return;
        }

        constexpr double ContactQuantum{1.0 / 16777216.0};
        for (std::uint32_t index = 0U; index < InInput.ContainmentCount; ++index)
        {
            const ContainmentShape& shape{InInput.Containment[index]};
            const float radius{static_cast<float>(static_cast<double>(shape.RadiusRaw) * ContactQuantum)};

            // 内核是 Z 上、Demo 是 Y 上：(x, y, z)_kernel → (x, z, y)_demo。
            const Math::Vec3 center{
                InInput.CharacterPosition +
                Math::Vec3{static_cast<float>(static_cast<double>(shape.OffsetX) * ContactQuantum),
                           static_cast<float>(static_cast<double>(shape.OffsetZ) * ContactQuantum),
                           static_cast<float>(static_cast<double>(shape.OffsetY) * ContactQuantum)}};
            if ((shape.HalfExtentsX > 0) || (shape.HalfExtentsY > 0) || (shape.HalfExtentsZ > 0))
            {
                // 盒：与位置层扫掠用的是**同一行数字**（逐轴半长 + 每帧姿态），画出来即扫掠的形状。
                const Math::Vec3 half{static_cast<float>(static_cast<double>(shape.HalfExtentsX) * ContactQuantum),
                                      static_cast<float>(static_cast<double>(shape.HalfExtentsY) * ContactQuantum),
                                      static_cast<float>(static_cast<double>(shape.HalfExtentsZ) * ContactQuantum)};
                EmitWireBox(InOutDraw,
                            center,
                            KernelOrientationToDemo(
                                shape.OrientationX, shape.OrientationY, shape.OrientationZ, shape.OrientationW),
                            half,
                            CapsuleColor);
                continue;
            }
            if (radius <= 0.0F)
            {
                continue;
            }
            if (shape.CapsuleHalfHeightRaw > 0)
            {
                const float half{static_cast<float>(static_cast<double>(shape.CapsuleHalfHeightRaw) * ContactQuantum)};
                EmitWireCapsule(InOutDraw,
                                center + Math::Vec3{0.0F, half, 0.0F},
                                center - Math::Vec3{0.0F, half, 0.0F},
                                radius,
                                CapsuleColor);
            }
            else
            {
                EmitWireSphere(InOutDraw, center, radius, CapsuleColor);
            }
        }
    }

    void CharacterDebugView::EmitCollisionSpheres(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept
    {
        if (!ViewOptions.DrawCollisionSpheres)
        {
            return;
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
            const float skin{static_cast<float>(static_cast<double>(sphere.SkinWidthRaw) * ContactQuantum)};
            // 球心 = 状态位置 + 状态相对偏移：与内核查询用的是**同一行数据**，不再各画各的。
            const Math::Vec3 center{InInput.CharacterPosition + offset};

            // 外圈 = 内核真正查询的半径（物理半径 + 皮肤），内圈 = 物理半径；两圈同心，便于读皮肤厚度。
            EmitWireSphere(InOutDraw, center, radius + skin, CollisionColor);
            if (skin > 0.0F)
            {
                EmitWireSphere(InOutDraw, center, radius, PhysicalCollisionColor);
            }
        }
    }

    void CharacterDebugView::EmitCollisionBoxes(DebugDraw& InOutDraw, const EmitInput& InInput) const noexcept
    {
        if (!ViewOptions.DrawCollisionBoxes || (InInput.Boxes == nullptr) || (InInput.BoxCount == 0U))
        {
            return;
        }

        constexpr double ContactQuantum{1.0 / 16777216.0};
        for (std::uint32_t index = 0U; index < InInput.BoxCount; ++index)
        {
            const CollisionBox& box{InInput.Boxes[index]};
            if ((box.HalfExtentsX <= 0) || (box.HalfExtentsY <= 0) || (box.HalfExtentsZ <= 0))
            {
                continue;
            }

            // 内核是 Z 上、Demo 是 Y 上：(x, y, z)_kernel → (x, z, y)_demo。
            const Math::Vec3 offset{static_cast<float>(static_cast<double>(box.OffsetX) * ContactQuantum),
                                    static_cast<float>(static_cast<double>(box.OffsetZ) * ContactQuantum),
                                    static_cast<float>(static_cast<double>(box.OffsetY) * ContactQuantum)};
            const Math::Vec3 center{InInput.CharacterPosition + offset};
            const Math::Vec3 half{static_cast<float>(static_cast<double>(box.HalfExtentsX) * ContactQuantum),
                                  static_cast<float>(static_cast<double>(box.HalfExtentsY) * ContactQuantum),
                                  static_cast<float>(static_cast<double>(box.HalfExtentsZ) * ContactQuantum)};
            const float skin{static_cast<float>(static_cast<double>(box.SkinWidthRaw) * ContactQuantum)};
            const glm::mat3 rotation{
                KernelOrientationToDemo(box.OrientationX, box.OrientationY, box.OrientationZ, box.OrientationW)};
            // 外框 = 内核真正查询的半长（物理 + 皮肤），内框 = 物理；同姿态便于读皮肤厚度。
            EmitWireBox(InOutDraw, center, rotation, half + Math::Vec3{skin, skin, skin}, CollisionColor);
            if (skin > 0.0F)
            {
                EmitWireBox(InOutDraw, center, rotation, half, PhysicalCollisionColor);
            }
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
        if (!ViewOptions.DrawStateFrame)
        {
            return;
        }

        // CharacterPosition 就是规范化状态位置（胶囊中心）；坐标轴长度 0.4 m 便于看清朝向。
        InOutDraw.AddCross(InInput.CharacterPosition, 0.12F, StateColor);
        InOutDraw.AddAxes(glm::translate(Math::Mat4{1.0F}, InInput.CharacterPosition), 0.4F);
    }

    void CharacterDebugView::EmitTrails(DebugDraw& InOutDraw, const EmitInput& InInput) noexcept
    {
        if (!ViewOptions.DrawTrails || (InInput.Support == nullptr))
        {
            return;
        }

        constexpr std::uint32_t PaletteSize{static_cast<std::uint32_t>(std::size(TrailPalette))};
        const std::uint32_t capacity{static_cast<std::uint32_t>(Cbl::Host::Backend::MaxDemoProbes)};
        const std::uint32_t count{(InInput.Support->Count < capacity) ? InInput.Support->Count : capacity};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            const SubBodySupport& support{InInput.Support->Entries[index]};
            std::vector<Math::Vec3>& trail{Trails[index]};
            if (support.HasSupport != 0U)
            {
                PushTrail(trail, KernelToDemoPoint(support.Point));
            }
            EmitTrail(InOutDraw, trail, TrailPalette[index % PaletteSize]);
        }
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

        EmitSupportProbes(InOutDraw, InInput);
        EmitContainment(InOutDraw, InInput);
        EmitCollisionSpheres(InOutDraw, InInput);
        EmitCollisionBoxes(InOutDraw, InInput);
        EmitSupport(InOutDraw, InInput);
        EmitStateFrame(InOutDraw, InInput);
        EmitTrails(InOutDraw, InInput);
    }
}  // namespace Cbl::Demo::Debug
