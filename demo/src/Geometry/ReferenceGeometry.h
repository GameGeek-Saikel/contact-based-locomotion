// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceGeometry.h
 * @brief 参考几何适配器：一份宿主可以照抄的、无 GPU / 无第三方的确定性几何世界（M0-B / B6b）。
 *
 * 内核是**零几何**的：它只吃 @ref Cbl::Kernel::Contact::CollisionSnapshot（宿主探针的产物）与
 * @ref Cbl::Kernel::Contact::SweepHit（宿主扫掠的结果），吐冲量与位移。本文件把
 * docs/HostIntegration.md 的「宿主必须提供什么」落成一个**可运行**的最小实现：
 *
 * - **形状**：AABB、球、胶囊、三角汤（mesh）；
 * - **查询三件套**：探测批 → 快照、扫掠 → @c SweepHit、支撑上下文 → @c SupportContext；
 * - **约定**：世界内部与内核一致用 **1/2^24 m 定标整数 + 内核系（右手、Z 上）**；
 *   宿主系通过 @ref Cbl::Kernel::Contact::HostConvention 换算（见 @ref AddHostBox 等入口）。
 *
 * **表面速度单位**：内核系 @ref AddBox / @ref AddSphere / @ref AddCapsule / @ref AddMesh 的
 * @c InSurfaceVelocity 直接就是 @ref Contact::ContactCold::SurfaceVelocity 的量子 **1/2^16 m/s**；
 * @ref AddHostBox / @ref AddHostSphere / @ref AddHostMesh 等宿主入口接受 **1/2^24 宿主单位/秒**，
 * 先按约定换算到内核系（1/2^24 m/s）再降到 1/2^16 量子。
 *
 * **设计约束（与内核同口径）**：全部存储都是 POD 定标整数、定容数组、零分配、无异常。
 * 几何查询的中间量用 @c double，只出现在**宿主侧**，并按固定运算顺序求值；步骤顺序固定 ⇒
 * 同一台机器上同一输入逐位相同（三套坐标约定的「同机一致」正是建立在这条之上：约定换算
 * 是整数的，所以三种宿主表达会先变成**逐位相同的内核系场景**，再进入同一段查询）。
 *
 * **扫掠的防隧穿口径**：
 * - **球 vs AABB / 球 vs 球**：解析扫掠（Minkowski 膨胀 + 平板检验），**完全防隧穿**——薄墙
 *   （0.02 m）让 8 m/s @60 Hz 的球（13.3 cm/帧）也停在墙前；
 * - **球 vs 三角**：先做平面 ±r 平板的解析求交与「投影落在三角形内」的面命中；面命中失败
 *   （掠边 / 掠角）时退化为**确定性细分回退**（@ref TriangleSubdivisionSteps 段，命中后再二分），
 *   细分步长 = 平板区间长度 / 步数，最坏误差即该步长；
 * - **胶囊扫掠**：把胶囊轴线段均匀采样成 @ref CapsuleSampleCount 个球分别解析扫掠，取最早命中；
 *   这是**保守**近似，最坏漏检 = 相邻采样点间距（见 @ref CapsuleSampleSpacingWarning）。
 *
 * @note 这不是一个通用碰撞引擎，而是一份**参考实现**：它故意保持「每个探针遍历所有几何」的
 *       朴素结构，便于宿主逐行对照自己引擎的 broadphase / narrowphase 该产出什么。
 */

#pragma once

#include <cbl/contact/CollisionSnapshot.h>
#include <cbl/contact/ContactTypes.h>
#include <cbl/contact/HostConvention.h>
#include <cbl/contact/ProbeRequest.h>
#include <cbl/contact/Slide.h>
#include <cbl/contact/SupportFrame.h>
#include <cbl/state/StateOps.h>

#include <cstddef>
#include <cstdint>

namespace Cbl::Demo::Geometry
{
    /** 内核接触契约的命名空间别名（宿主命名空间里没有 @c Contact，必须显式指向内核）。 */
    namespace Contact = Cbl::Kernel::Contact;

    /** 内核规范状态的命名空间别名。 */
    namespace State = Cbl::Kernel::State;

    /** 世界系三分量：1/2^24 m 的定标整数，与接触契约同刻度。 */
    using KernelRaw3 = Contact::RawVector3;

    /** 参考世界的 AABB 容量。 */
    inline constexpr std::uint32_t MaxGeometryBoxes{32U};

    /** 参考世界的球容量。 */
    inline constexpr std::uint32_t MaxGeometrySpheres{16U};

    /** 参考世界的胶囊容量。 */
    inline constexpr std::uint32_t MaxGeometryCapsules{16U};

    /** 参考世界的三角汤（mesh）实例容量。 */
    inline constexpr std::uint32_t MaxGeometryMeshes{4U};

    /** 参考世界共享三角汤的三角形总容量。 */
    inline constexpr std::uint32_t MaxGeometryTriangles{64U};

    /** 材质摩擦表容量。 */
    inline constexpr std::uint32_t MaxMaterialEntries{16U};

    /** 单个探针一次查询最多产出的接触数（= @c MaxContactsPerProbe）。 */
    inline constexpr std::uint32_t MaxPrimitiveContacts{Contact::MaxContactsPerProbe};

    /** 胶囊轴线的采样点数（含两端）。 */
    inline constexpr std::uint32_t CapsuleSampleCount{9U};

    /**
     * 三角汤命中退化时的确定性细分步数。
     *
     * 只用于「平面平板求交成功但投影不落在三角形内」或「整段未跨平面」的掠边 / 掠角情形；
     * 面命中路径是解析的，不经过细分。
     */
    inline constexpr std::uint32_t TriangleSubdivisionSteps{32U};

    /**
     * @brief 由「分子 / 分母米」构造 1/2^24 m 定标整数。
     *
     * @pre @p InDenominator 整除 2^24（例如 1、2、4、8 与它们的乘积），否则结果被截断。
     */
    [[nodiscard]] constexpr std::int64_t RawLength(std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        return (InNumerator * (1LL << 24)) / InDenominator;
    }

    /** @return 整米对应的 1/2^24 m 定标整数。 */
    [[nodiscard]] constexpr std::int64_t RawMeters(std::int64_t InMeters) noexcept
    {
        return InMeters * (1LL << 24);
    }

    /** AABB 图元。 */
    struct RefBox
    {
        /** 稳定几何编号，写入 @c ContactKey::PrimitiveId。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码，取值见 @ref Contact::ESurfaceFlag。 */
        std::uint16_t Flags{0U};

        /** 最小角。 */
        KernelRaw3 Min{};

        /** 最大角。 */
        KernelRaw3 Max{};

        /** 表面速度 X，1/2^16 m/s（移动平台）。 */
        std::int32_t SurfaceVelocityX{0};

        /** 表面速度 Y，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityY{0};

        /** 表面速度 Z，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityZ{0};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int32_t Reserved{0};
    };

    /** 球图元。 */
    struct RefSphere
    {
        /** 稳定几何编号。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码。 */
        std::uint16_t Flags{0U};

        /** 球心。 */
        KernelRaw3 Center{};

        /** 半径，1/2^24 m。 */
        std::int64_t Radius{0};

        /** 表面速度 X，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityX{0};

        /** 表面速度 Y，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityY{0};

        /** 表面速度 Z，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityZ{0};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int32_t Reserved{0};
    };

    /** 胶囊图元：轴线 [A, B] 与半径。 */
    struct RefCapsule
    {
        /** 稳定几何编号。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码。 */
        std::uint16_t Flags{0U};

        /** 轴线端点 A。 */
        KernelRaw3 A{};

        /** 轴线端点 B。 */
        KernelRaw3 B{};

        /** 半径，1/2^24 m。 */
        std::int64_t Radius{0};

        /** 表面速度 X，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityX{0};

        /** 表面速度 Y，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityY{0};

        /** 表面速度 Z，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityZ{0};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int32_t Reserved{0};
    };

    /** 三角汤里的一个三角形（顶点序决定法线朝向）。 */
    struct RefTriangle
    {
        /** 顶点 A。 */
        KernelRaw3 A{};

        /** 顶点 B。 */
        KernelRaw3 B{};

        /** 顶点 C。 */
        KernelRaw3 C{};
    };

    /** 三角汤实例：引用共享三角形数组的一段。 */
    struct RefMesh
    {
        /** 稳定几何编号。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码。 */
        std::uint16_t Flags{0U};

        /** 起始三角形下标。 */
        std::uint32_t FirstTriangle{0U};

        /** 三角形数量。 */
        std::uint32_t TriangleCount{0U};

        /** 表面速度 X，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityX{0};

        /** 表面速度 Y，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityY{0};

        /** 表面速度 Z，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityZ{0};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int32_t Reserved{0};
    };

    /**
     * @brief 参考几何世界：内核系、定容、POD、零分配、**无隐式填充**。
     *
     * 每个计数后面都跟一个显式 @c Reserved，把下一段 8 字节对齐的图元数组顶到 8 的倍数偏移，
     * 因此 @c ReferenceWorld 的每一个字节都由值初始化写定——可以整块 @c memcmp 比较
     * 「同一逻辑场景的三种坐标约定表达是否落到逐位相同的世界」。
     */
    struct ReferenceWorld
    {
        /** AABB 数量。 */
        std::uint32_t BoxCount{0U};

        /** 显式保留字段：占位对齐空洞。 */
        std::uint32_t Reserved0{0U};

        /** AABB 数组。 */
        RefBox Boxes[MaxGeometryBoxes]{};

        /** 球数量。 */
        std::uint32_t SphereCount{0U};

        /** 显式保留字段：占位对齐空洞。 */
        std::uint32_t Reserved1{0U};

        /** 球数组。 */
        RefSphere Spheres[MaxGeometrySpheres]{};

        /** 胶囊数量。 */
        std::uint32_t CapsuleCount{0U};

        /** 显式保留字段：占位对齐空洞。 */
        std::uint32_t Reserved2{0U};

        /** 胶囊数组。 */
        RefCapsule Capsules[MaxGeometryCapsules]{};

        /** 三角汤实例数量。 */
        std::uint32_t MeshCount{0U};

        /** 显式保留字段：占位对齐空洞。 */
        std::uint32_t Reserved3{0U};

        /** 三角汤实例数组。 */
        RefMesh Meshes[MaxGeometryMeshes]{};

        /** 三角形总数。 */
        std::uint32_t TriangleCount{0U};

        /** 显式保留字段：占位对齐空洞。 */
        std::uint32_t Reserved4{0U};

        /** 三角形数组（被所有三角汤实例共享）。 */
        RefTriangle Triangles[MaxGeometryTriangles]{};

        /** 材质摩擦表条目数。 */
        std::uint32_t MaterialCount{0U};

        /** 材质摩擦表，Q0.15；索引 = @c ContactCold::Material。 */
        std::uint16_t MaterialFrictionRaw[MaxMaterialEntries]{};

        /** 显式保留字段：吸收尾对齐空洞。 */
        std::uint32_t Reserved5{0U};
    };

    /** @note 无隐式填充：每一处对齐空洞都由显式 @c Reserved 吸收（可由整块 memcmp 比较）。 */
    static_assert(sizeof(ReferenceWorld) % alignof(ReferenceWorld) == 0U, "参考世界必须无隐式尾填充");

    /** 一条查询产出的接触（内核系、定标整数）。 */
    struct RefContact
    {
        /** 稳定几何编号。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码。 */
        std::uint16_t Flags{0U};

        /** 法线 X，Q0.15（离开表面、指向角色）。 */
        std::int16_t NormalX{0};

        /** 法线 Y，Q0.15。 */
        std::int16_t NormalY{0};

        /** 法线 Z，Q0.15。 */
        std::int16_t NormalZ{0};

        /** 显式保留字段：避免隐式填充。 */
        std::int16_t Reserved0{0};

        /** 表面速度 X，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityX{0};

        /** 表面速度 Y，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityY{0};

        /** 表面速度 Z，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityZ{0};

        /** 显式保留字段：避免隐式填充。 */
        std::int32_t Reserved1{0};

        /** 穿透深度，1/2^24 m。 */
        std::int64_t Penetration{0};

        /** 世界坐标接触点，1/2^24 m。 */
        KernelRaw3 Point{};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int64_t Reserved2{0};
    };

    /** 一次重叠查询的接触输出（定容、无分配）。 */
    struct RefContactBuffer
    {
        /** 接触数组；前 @c Count 条有效。 */
        RefContact Contacts[MaxPrimitiveContacts]{};

        /** 有效条数。 */
        std::uint32_t Count{0U};

        /** 显式保留字段：吸收尾对齐空洞。 */
        std::uint32_t Reserved{0U};
    };

    /** @return 内核系两点的分量差。 */
    [[nodiscard]] constexpr KernelRaw3 SubtractRaw(const KernelRaw3& InLeft, const KernelRaw3& InRight) noexcept
    {
        return KernelRaw3{InLeft.X - InRight.X, InLeft.Y - InRight.Y, InLeft.Z - InRight.Z};
    }

    /** @return 内核系两点的分量和。 */
    [[nodiscard]] constexpr KernelRaw3 AddRaw(const KernelRaw3& InLeft, const KernelRaw3& InRight) noexcept
    {
        return KernelRaw3{InLeft.X + InRight.X, InLeft.Y + InRight.Y, InLeft.Z + InRight.Z};
    }

    /** 追加一个 AABB；容量满或退化（Min > Max）时返回 false。 */
    [[nodiscard]] bool AddBox(ReferenceWorld& InOutWorld,
                              const KernelRaw3& InMin,
                              const KernelRaw3& InMax,
                              std::uint32_t InPrimitiveId,
                              std::uint16_t InMaterial,
                              std::uint16_t InFlags,
                              const KernelRaw3& InSurfaceVelocity = KernelRaw3{}) noexcept;

    /** 追加一个球；容量满或半径非正时返回 false。 */
    [[nodiscard]] bool AddSphere(ReferenceWorld& InOutWorld,
                                 const KernelRaw3& InCenter,
                                 std::int64_t InRadius,
                                 std::uint32_t InPrimitiveId,
                                 std::uint16_t InMaterial,
                                 std::uint16_t InFlags,
                                 const KernelRaw3& InSurfaceVelocity = KernelRaw3{}) noexcept;

    /** 追加一个胶囊；容量满、半径非正或轴线退化时返回 false。 */
    [[nodiscard]] bool AddCapsule(ReferenceWorld& InOutWorld,
                                  const KernelRaw3& InA,
                                  const KernelRaw3& InB,
                                  std::int64_t InRadius,
                                  std::uint32_t InPrimitiveId,
                                  std::uint16_t InMaterial,
                                  std::uint16_t InFlags,
                                  const KernelRaw3& InSurfaceVelocity = KernelRaw3{}) noexcept;

    /** @return 新建三角汤实例的下标；容量满时返回 @c MaxGeometryMeshes。 */
    [[nodiscard]] std::uint32_t AddMesh(ReferenceWorld& InOutWorld,
                                        std::uint32_t InPrimitiveId,
                                        std::uint16_t InMaterial,
                                        std::uint16_t InFlags,
                                        const KernelRaw3& InSurfaceVelocity = KernelRaw3{}) noexcept;

    /** 往三角汤实例追加一个三角形；下标越界或容量满时返回 false。 */
    [[nodiscard]] bool AddMeshTriangle(ReferenceWorld& InOutWorld,
                                       std::uint32_t InMeshIndex,
                                       const KernelRaw3& InA,
                                       const KernelRaw3& InB,
                                       const KernelRaw3& InC) noexcept;

    /** 设置材质摩擦系数（Q0.15）；索引越界时返回 false。 */
    [[nodiscard]] bool SetMaterialFriction(ReferenceWorld& InOutWorld,
                                           std::uint32_t InMaterial,
                                           std::uint16_t InFrictionRaw) noexcept;

    /** 球重叠查询：产出与所有图元的接触（按穿透降序取前 @ref MaxPrimitiveContacts 条）。 */
    void OverlapSphere(const ReferenceWorld& InWorld,
                       const KernelRaw3& InCenter,
                       std::int64_t InRadius,
                       RefContactBuffer& OutContacts) noexcept;

    /** 胶囊重叠查询：沿轴线采样球后合并（保守近似，见 @ref CapsuleSampleCount）。 */
    void OverlapCapsule(const ReferenceWorld& InWorld,
                        const KernelRaw3& InA,
                        const KernelRaw3& InB,
                        std::int64_t InRadius,
                        RefContactBuffer& OutContacts) noexcept;

    /**
     * @brief 球对静态几何的解析扫掠。
     *
     * @return 宿主扫掠结果；未命中时 @c HasHit == 0。
     */
    [[nodiscard]] Contact::SweepHit SweepSphere(const ReferenceWorld& InWorld,
                                                const KernelRaw3& InFrom,
                                                const KernelRaw3& InTo,
                                                std::int64_t InRadius) noexcept;

    /**
     * @brief 胶囊对静态几何的扫掠。
     *
     * 把轴线均匀采样成 @ref CapsuleSampleCount 个球，各自解析扫掠后取最早命中。这是保守近似：
     * 相邻采样点之间的几何可能漏检，间距 = 轴长 / (@ref CapsuleSampleCount − 1)。
     */
    [[nodiscard]] Contact::SweepHit SweepCapsule(const ReferenceWorld& InWorld,
                                                 const KernelRaw3& InFromA,
                                                 const KernelRaw3& InFromB,
                                                 const KernelRaw3& InToA,
                                                 const KernelRaw3& InToB,
                                                 std::int64_t InRadius) noexcept;

    /** 探针批查询的统计（供 A-2 计数与诊断）。 */
    struct ProbeQueryReport
    {
        /** 处理的请求数。 */
        std::uint32_t Requests{0U};

        /** 实际写入快照的接触数。 */
        std::uint32_t ContactsWritten{0U};

        /** 被段内 / 全局溢出拒绝的接触数。 */
        std::uint32_t ContactsDropped{0U};
    };

    /**
     * @brief 探测批 → 快照：在末端位置做重叠查询，按 @ref Contact::PushActorContact 写入。
     *
     * @pre 调用方已把位置换算到内核系（@ref Contact::TransformPositionToKernel）。
     */
    [[nodiscard]] ProbeQueryReport FillSnapshotFromProbeBatch(const ReferenceWorld& InWorld,
                                                              const Contact::ProbeRequestBatch& InBatch,
                                                              Contact::CollisionSnapshot& InOutSnapshot) noexcept;

    /** @return 适配器产出的支撑上下文：内核 +Z、角色速度与材质摩擦表。 */
    [[nodiscard]] Contact::SupportContext MakeSupportContext(const ReferenceWorld& InWorld,
                                                             const State::VelocityVector& InActorVelocity,
                                                             bool InHasActorVelocity) noexcept;

    /**
     * @brief 取某图元编号的表面速度。
     *
     * @param InWorld 世界。
     * @param InPrimitiveId 稳定几何编号。
     * @param OutVelocity 输出的表面速度，单位 m/s。
     * @return 是否找到该编号。
     */
    [[nodiscard]] bool GetPrimitiveSurfaceVelocity(const ReferenceWorld& InWorld,
                                                   std::uint32_t InPrimitiveId,
                                                   State::VelocityVector& OutVelocity) noexcept;

    /** 宿主系 AABB 描述：坐标与表面速度都是 1/2^24 宿主单位，由约定换算到内核系。 */
    struct HostBoxRequest
    {
        /** 宿主系最小角。 */
        KernelRaw3 Min{};

        /** 宿主系最大角。 */
        KernelRaw3 Max{};

        /** 稳定几何编号。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码。 */
        std::uint16_t Flags{0U};

        /** 宿主系表面速度（1/2^24 宿主单位/... 由调用方保证刻度）。 */
        KernelRaw3 SurfaceVelocity{};
    };

    /** 用宿主约定把 AABB 请求换算到内核系并加入世界。 */
    [[nodiscard]] bool AddHostBox(ReferenceWorld& InOutWorld,
                                  const Contact::HostConvention& InConvention,
                                  const HostBoxRequest& InRequest) noexcept;

    /** 宿主系球描述。 */
    struct HostSphereRequest
    {
        /** 宿主系球心。 */
        KernelRaw3 Center{};

        /** 半径，1/2^24 宿主单位。 */
        std::int64_t Radius{0};

        /** 稳定几何编号。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码。 */
        std::uint16_t Flags{0U};

        /** 宿主系表面速度。 */
        KernelRaw3 SurfaceVelocity{};
    };

    /** 用宿主约定把球请求换算到内核系并加入世界。 */
    [[nodiscard]] bool AddHostSphere(ReferenceWorld& InOutWorld,
                                     const Contact::HostConvention& InConvention,
                                     const HostSphereRequest& InRequest) noexcept;

    /** 宿主系胶囊描述。 */
    struct HostCapsuleRequest
    {
        /** 宿主系轴线端点 A。 */
        KernelRaw3 A{};

        /** 宿主系轴线端点 B。 */
        KernelRaw3 B{};

        /** 半径，1/2^24 宿主单位。 */
        std::int64_t Radius{0};

        /** 稳定几何编号。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码。 */
        std::uint16_t Flags{0U};

        /** 宿主系表面速度（1/2^24 宿主单位/秒）。 */
        KernelRaw3 SurfaceVelocity{};
    };

    /** 用宿主约定把胶囊请求换算到内核系并加入世界。 */
    [[nodiscard]] bool AddHostCapsule(ReferenceWorld& InOutWorld,
                                      const Contact::HostConvention& InConvention,
                                      const HostCapsuleRequest& InRequest) noexcept;

    /** 宿主系三角汤三角形描述。 */
    struct HostTriangleRequest
    {
        /** 宿主系顶点 A。 */
        KernelRaw3 A{};

        /** 宿主系顶点 B。 */
        KernelRaw3 B{};

        /** 宿主系顶点 C。 */
        KernelRaw3 C{};
    };

    /** 新建宿主系三角汤并换算到内核系。 */
    [[nodiscard]] std::uint32_t AddHostMesh(ReferenceWorld& InOutWorld,
                                            const Contact::HostConvention& InConvention,
                                            std::uint32_t InPrimitiveId,
                                            std::uint16_t InMaterial,
                                            std::uint16_t InFlags,
                                            const KernelRaw3& InHostSurfaceVelocity = KernelRaw3{}) noexcept;

    /** 往宿主系三角汤追加三角形（换算到内核系）。 */
    [[nodiscard]] bool AddHostMeshTriangle(ReferenceWorld& InOutWorld,
                                           const Contact::HostConvention& InConvention,
                                           std::uint32_t InMeshIndex,
                                           const HostTriangleRequest& InRequest) noexcept;
}  // namespace Cbl::Demo::Geometry
