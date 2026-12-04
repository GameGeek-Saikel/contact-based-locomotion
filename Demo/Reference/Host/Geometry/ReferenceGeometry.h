// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceGeometry.h
 * @brief 参考几何适配器：宿主可直接照抄的确定性几何世界实现。
 *
 * 内部一律用内核系（左手、Z 上、X 前、Y 右）与 1/2^24 m 定标整数；宿主系经 @ref Contacts::HostConvention 换算。
 * 表面速度有两套刻度，相差 2^8 = 256 倍：内核入口收 1/2^16 m/s（@ref KernelSurfaceVelocity），
 * 宿主入口收 1/2^24 宿主单位/秒（@ref HostSurfaceVelocity），喂错不会报错、只会差 256 倍。
 */

#pragma once

#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Core/Contacts/HostConvention.h>
#include <Cbl/Core/Contacts/ProbeRequest.h>
#include <Cbl/Core/Contacts/Slide.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Physics/StateOps.h>

#include <cstddef>
#include <cstdint>

namespace Cbl::Host::Geometry
{
    namespace Contacts = Cbl::Kernel::Contacts;

    namespace Physics = Cbl::Kernel::Physics;

    /** 世界系三分量：1/2^24 m 的定标整数，与接触契约同刻度。 */
    using KernelRaw3 = Contacts::RawVector3;

    /**
     * 内核系表面速度三分量：**1/2^16 m/s**（= @ref Contacts::ContactCold::SurfaceVelocityX 的量子）。
     *
     * @ref AddBox 一族的入参用它；宿主入口 @ref AddHostBox 一族收的是 @ref HostSurfaceVelocity，
     * 两套刻度相差 2^8 = 256 倍。
     */
    using KernelSurfaceVelocity = KernelRaw3;

    /**
     * 宿主系表面速度三分量：**1/2^24 宿主单位/秒**。
     *
     * 只用于 @ref HostBoxRequest / @ref HostSphereRequest / @ref HostCapsuleRequest 与
     * @ref AddHostMesh 的输入；换算到内核 1/2^16 m/s 由 @ref KernelSurfaceVelocityFromHost 负责。
     */
    using HostSurfaceVelocity = KernelRaw3;

    inline constexpr std::uint32_t MaxGeometryBoxes{32U};

    inline constexpr std::uint32_t MaxGeometrySpheres{16U};

    inline constexpr std::uint32_t MaxGeometryCapsules{16U};

    inline constexpr std::uint32_t MaxGeometryMeshes{4U};

    /** 所有三角汤实例共享的三角形总容量。 */
    inline constexpr std::uint32_t MaxGeometryTriangles{64U};

    inline constexpr std::uint32_t MaxMaterialEntries{16U};

    inline constexpr std::uint32_t MaxPrimitiveContacts{Contacts::MaxContactsPerProbe};

    /** 胶囊轴线采样点数，含两端。 */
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
     * 分母是 2 的幂时结果精确；否则向零截断。中间量 @c InNumerator × 2^24 按
     * @ref Contacts::ScaleRawNearest 饱和到 @c int64，因此超大分子只会**饱和**，不会回绕成
     * 符号相反的坐标。
     *
     * @param InNumerator 分子，单位 m；取负表示反方向的长度。
     * @param InDenominator 分母，单位无量纲；**必须非零**（例如 1、2、4、8 与它们的乘积）。
     *        传 0 时返回 0——整数除零是未定义行为，这里换成确定性的「无长度」。
     * @return 1/2^24 m 的定标整数；分子过大时饱和到 @c int64 极值。
     */
    [[nodiscard]] constexpr std::int64_t RawLength(std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        if (InDenominator == 0)
        {
            return 0;
        }
        return Contacts::ScaleRawNearest(InNumerator, 1 << 24, 1) / InDenominator;
    }

    /**
     * @brief 整米 → 1/2^24 m 定标整数。
     *
     * @param InMeters 整米数；取负表示反方向。
     * @return 1/2^24 m 的定标整数；|@p InMeters| 大到 @c int64 放不下时饱和到极值而不是回绕。
     */
    [[nodiscard]] constexpr std::int64_t RawMeters(std::int64_t InMeters) noexcept
    {
        return Contacts::ScaleRawNearest(InMeters, 1 << 24, 1);
    }

    /**
     * @brief 把 @c int64 原始量饱和到 @c int32 量程（内核 32 位字段的宽度，如穿透与半径）。
     *
     * 超出量程时饱和到极值而不是截断：截断会把「深埋」的大穿透读成负值，让求解器把它当成
     * 「已分离」；大速度收窄时同样会翻转符号。收窄点只需这一处，各调用点不必再抄写比较。
     *
     * @param InValue 待收窄的原始值。
     * @return 落在 [−2^31, 2^31−1] 内的值。
     */
    [[nodiscard]] constexpr std::int32_t SaturateToInt32(std::int64_t InValue) noexcept
    {
        if (InValue > 2147483647LL)
        {
            return 2147483647;
        }
        if (InValue < (-2147483647LL - 1LL))
        {
            return -2147483647 - 1;
        }
        return static_cast<std::int32_t>(InValue);
    }

    /**
     * @brief 宿主系表面速度单分量（1/2^24 宿主单位/秒）→ 内核系 1/2^16 m/s 量子。
     *
     * 两套刻度恰好差 2^8 = 256，所以这里就是一次饱和的「除以 256、就近舍入」。**只有宿主入口
     * @ref AddHostBox 一族可以调用它**：内核入口（@ref AddBox 一族）的入参已经是 1/2^16 m/s
     * 量子，再调用一次会把速度缩到 1/256。
     *
     * @param InHostRaw 宿主系表面速度分量，1/2^24 宿主单位/秒。
     * @return @ref Contacts::ContactCold::SurfaceVelocityX 的量子值。
     */
    [[nodiscard]] constexpr std::int32_t KernelSurfaceVelocityFromHost(std::int64_t InHostRaw) noexcept
    {
        return SaturateToInt32(Contacts::ScaleRawNearest(InHostRaw, 1, 256));
    }

    /** 组装内核系表面速度，三个分量均为 1/2^16 m/s。 */
    [[nodiscard]] constexpr KernelSurfaceVelocity MakeKernelSurfaceVelocity(std::int64_t InX,
                                                                            std::int64_t InY,
                                                                            std::int64_t InZ) noexcept
    {
        return KernelSurfaceVelocity{InX, InY, InZ};
    }

    /** 组装宿主系表面速度，三个分量均为 1/2^24 宿主单位/秒。 */
    [[nodiscard]] constexpr HostSurfaceVelocity MakeHostSurfaceVelocity(std::int64_t InX,
                                                                        std::int64_t InY,
                                                                        std::int64_t InZ) noexcept
    {
        return HostSurfaceVelocity{InX, InY, InZ};
    }

    /** AABB / 球 / 胶囊 / 三角汤实例共有的头部。 */
    struct RefPrimitiveHeader
    {
        /** 稳定几何编号，写入 @c ContactKey::PrimitiveId。 */
        std::uint32_t PrimitiveId{0U};

        /** 材质编号，索引 @c ReferenceWorld::MaterialFrictionRaw。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码，取值见 @ref Contacts::SurfaceFlag。 */
        std::uint16_t Flags{0U};
    };

    /** @note 8 字节恰是两个 32 位字的宽度，因此后面接 @c int64 分量不会引入隐式填充。 */
    static_assert(sizeof(RefPrimitiveHeader) == 8U, "共有头部必须是 8 字节");
    static_assert(offsetof(RefPrimitiveHeader, PrimitiveId) == 0U, "共有头部字段序被冻结");
    static_assert(offsetof(RefPrimitiveHeader, Material) == 4U, "共有头部字段序被冻结");
    static_assert(offsetof(RefPrimitiveHeader, Flags) == 6U, "共有头部字段序被冻结");

    /**
     * @brief 四种基本操作共有的表面速度尾块：**1/2^16 m/s**（移动平台）。
     *
     * 尾块固定 16 字节，末尾的 @c Reserved 吸收尾对齐空洞，使「静止表面」（速度全 0）与
     * 「移动表面」逐位都确定，@c ReferenceWorld 才能整块 @c memcmp。
     */
    struct RefSurfaceVelocity
    {
        std::int32_t X{0};

        std::int32_t Y{0};

        std::int32_t Z{0};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int32_t Reserved{0};
    };

    static_assert(sizeof(RefSurfaceVelocity) == 16U, "表面速度尾块必须是 16 字节");

    struct RefBox
    {
        RefPrimitiveHeader Header{};

        KernelRaw3 Min{};

        KernelRaw3 Max{};

        RefSurfaceVelocity Velocity{};
    };

    static_assert(sizeof(RefBox) == 72U, "RefBox 必须是 72 字节（字段序被冻结）");
    static_assert(offsetof(RefBox, Min) == 8U, "字段序被冻结：Min 位于第 8 字节");
    static_assert(offsetof(RefBox, Max) == 32U, "字段序被冻结：Max 位于第 32 字节");
    static_assert(offsetof(RefBox, Velocity) == 56U, "字段序被冻结：表面速度位于第 56 字节");

    struct RefSphere
    {
        RefPrimitiveHeader Header{};

        KernelRaw3 Center{};

        /** 半径，1/2^24 m。 */
        std::int64_t Radius{0};

        RefSurfaceVelocity Velocity{};
    };

    static_assert(sizeof(RefSphere) == 56U, "RefSphere 必须是 56 字节（字段序被冻结）");
    static_assert(offsetof(RefSphere, Center) == 8U, "字段序被冻结：Center 位于第 8 字节");
    static_assert(offsetof(RefSphere, Radius) == 32U, "字段序被冻结：Radius 位于第 32 字节");
    static_assert(offsetof(RefSphere, Velocity) == 40U, "字段序被冻结：表面速度位于第 40 字节");

    struct RefCapsule
    {
        RefPrimitiveHeader Header{};

        KernelRaw3 A{};

        KernelRaw3 B{};

        /** 半径，1/2^24 m。 */
        std::int64_t Radius{0};

        RefSurfaceVelocity Velocity{};
    };

    static_assert(sizeof(RefCapsule) == 80U, "RefCapsule 必须是 80 字节（字段序被冻结）");
    static_assert(offsetof(RefCapsule, A) == 8U, "字段序被冻结：A 位于第 8 字节");
    static_assert(offsetof(RefCapsule, B) == 32U, "字段序被冻结：B 位于第 32 字节");
    static_assert(offsetof(RefCapsule, Radius) == 56U, "字段序被冻结：Radius 位于第 56 字节");
    static_assert(offsetof(RefCapsule, Velocity) == 64U, "字段序被冻结：表面速度位于第 64 字节");

    struct RefTriangle
    {
        KernelRaw3 A{};

        KernelRaw3 B{};

        KernelRaw3 C{};
    };

    /** 三角汤实例：引用共享三角形数组的一段。 */
    struct RefMesh
    {
        RefPrimitiveHeader Header{};

        std::uint32_t FirstTriangle{0U};

        std::uint32_t TriangleCount{0U};

        RefSurfaceVelocity Velocity{};
    };

    static_assert(sizeof(RefMesh) == 32U, "RefMesh 必须是 32 字节（字段序被冻结）");
    static_assert(offsetof(RefMesh, FirstTriangle) == 8U, "字段序被冻结：FirstTriangle 位于第 8 字节");
    static_assert(offsetof(RefMesh, TriangleCount) == 12U, "字段序被冻结：TriangleCount 位于第 12 字节");
    static_assert(offsetof(RefMesh, Velocity) == 16U, "字段序被冻结：表面速度位于第 16 字节");

    /**
     * @brief 参考几何世界：内核系、定容、零分配、**无隐式填充**。
     *
     * 每段计数后的显式 @c Reserved 把下一段 8 字节对齐的数组顶到 8 的倍数偏移，末尾的
     * @c Reserved5 吸收尾部空洞，使整块 @c memcmp 可以比较同一场景的不同坐标约定表达。
     */
    struct ReferenceWorld
    {
        std::uint32_t BoxCount{0U};

        std::uint32_t Reserved0{0U};

        RefBox Boxes[MaxGeometryBoxes]{};

        std::uint32_t SphereCount{0U};

        std::uint32_t Reserved1{0U};

        RefSphere Spheres[MaxGeometrySpheres]{};

        std::uint32_t CapsuleCount{0U};

        std::uint32_t Reserved2{0U};

        RefCapsule Capsules[MaxGeometryCapsules]{};

        std::uint32_t MeshCount{0U};

        std::uint32_t Reserved3{0U};

        RefMesh Meshes[MaxGeometryMeshes]{};

        std::uint32_t TriangleCount{0U};

        std::uint32_t Reserved4{0U};

        RefTriangle Triangles[MaxGeometryTriangles]{};

        /**
         * @brief 逐三角形的世界 AABB（原始定标），与 @c Triangles 同步写入。
         *
         * 查询用它做一次粗筛；不预存时每次查询都要把三个端点换成米再取 min/max，
         * 课程地形（64 个三角面 × 每 tick 数百次查询）里这一项是热路径上的主要常数成本。
         */
        KernelRaw3 TriangleMin[MaxGeometryTriangles]{};

        KernelRaw3 TriangleMax[MaxGeometryTriangles]{};

        std::uint32_t MaterialCount{0U};

        /** 材质摩擦表，Q0.15；索引 = @c ContactCold::Material。 */
        std::uint16_t MaterialFrictionRaw[MaxMaterialEntries]{};

        std::uint32_t Reserved5{0U};
    };

    static_assert(sizeof(ReferenceWorld) % alignof(ReferenceWorld) == 0U, "参考世界必须无隐式尾填充");

    /**
     * 一条查询产出的接触（内核系、定标整数）。
     *
     * @note 三处 @c Reserved 分别吸收法线尾、表面速度尾与结构体尾的空洞。
     */
    struct RefContact
    {
        std::uint32_t PrimitiveId{0U};

        std::uint16_t Material{0U};

        std::uint16_t Flags{0U};

        /** 法线 X，Q0.15（离开表面、指向角色）。 */
        std::int16_t NormalX{0};

        std::int16_t NormalY{0};

        std::int16_t NormalZ{0};

        std::int16_t Reserved0{0};

        /** 表面速度 X，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityX{0};

        std::int32_t SurfaceVelocityY{0};

        std::int32_t SurfaceVelocityZ{0};

        std::int32_t Reserved1{0};

        /** 穿透深度，1/2^24 m。 */
        std::int64_t Penetration{0};

        /** 世界坐标接触点，1/2^24 m。 */
        KernelRaw3 Point{};

        std::int64_t Reserved2{0};
    };

    /** 一次重叠查询的接触输出：定容、无分配。 */
    struct RefContactBuffer
    {
        /** 接触数组；前 @c Count 条有效。 */
        RefContact Contacts[MaxPrimitiveContacts]{};

        std::uint32_t Count{0U};

        std::uint32_t Reserved{0U};
    };

    /**
     * @brief 定向盒（OBB）查询形状：中心 + 逐轴半长（内核系、1/2^24 m）+ 姿态四元数。
     *
     * 盒在**自身局部系**里轴对齐，逐轴半长沿局部轴 X / Y / Z；姿态把局部轴映射到内核系，Q0.15
     * 分量序 (x, y, z, w)。全零四元数视为单位（轴对齐盒），因此不想写朝向的调用方可以留空。
     *
     * 用途：逐骨骼子碰撞体（规范 §9.2 的 @c localShape @c Box）。脚部这类细长形状用盒比用球贴合，
     * 但**必须带朝向**——脚骨一转，轴对齐的盒就不再贴脚。
     */
    struct RefOrientedBox
    {
        /** 盒心，1/2^24 m。 */
        KernelRaw3 Center{};

        /** 逐轴半长，1/2^24 m；非正视为退化（查询不产生接触）。 */
        KernelRaw3 HalfExtents{};

        /** 姿态 X，Q0.15。 */
        std::int16_t OrientationX{0};

        /** 姿态 Y，Q0.15。 */
        std::int16_t OrientationY{0};

        /** 姿态 Z，Q0.15。 */
        std::int16_t OrientationZ{0};

        /** 姿态 W，Q0.15；全零四元数回退为单位四元数。 */
        std::int16_t OrientationW{0};
    };

    static_assert(Cbl::Kernel::Math::HasSizeAndAlign<RefOrientedBox, 56U, 8U>(),
                  "定向盒查询形状必须是 56 字节，按 8 字节对齐");

    /**
     * @brief 内核系两点的分量差。
     *
     * @return 分量差；整数溢出由调用方保证不发生（坐标量级远小于 @c int64 上限）。
     */
    [[nodiscard]] constexpr KernelRaw3 SubtractRaw(const KernelRaw3& InLeft, const KernelRaw3& InRight) noexcept
    {
        return KernelRaw3{InLeft.X - InRight.X, InLeft.Y - InRight.Y, InLeft.Z - InRight.Z};
    }

    /**
     * @brief 内核系两点的分量和。
     *
     * @return 分量和；溢出条件同 @ref SubtractRaw。
     */
    [[nodiscard]] constexpr KernelRaw3 AddRaw(const KernelRaw3& InLeft, const KernelRaw3& InRight) noexcept
    {
        return KernelRaw3{InLeft.X + InRight.X, InLeft.Y + InRight.Y, InLeft.Z + InRight.Z};
    }

    /**
     * @brief 追加一个 AABB。
     *
     * 表面速度是 @ref KernelSurfaceVelocity（1/2^16 m/s），不是宿主刻度 @ref HostSurfaceVelocity。
     *
     * @param InOutWorld 目标世界；容量不足时不被修改。
     * @param InMin 最小角，1/2^24 m。
     * @param InMax 最大角，1/2^24 m。
     * @param InPrimitiveId 稳定几何编号，写入 @c ContactKey::PrimitiveId。
     * @param InMaterial 材质编号，索引 @ref SetMaterialFriction 写下的摩擦表。
     * @param InFlags 表面标志位掩码，取值见 @ref Contacts::SurfaceFlag。
     * @param InSurfaceVelocity 表面速度，1/2^16 m/s；默认零（静止表面）。
     * @return 是否写入成功；容量满或退化（任一轴上 @p InMin > @p InMax）时返回 false。
     */
    [[nodiscard]] bool AddBox(ReferenceWorld& InOutWorld,
                              const KernelRaw3& InMin,
                              const KernelRaw3& InMax,
                              std::uint32_t InPrimitiveId,
                              std::uint16_t InMaterial,
                              std::uint16_t InFlags,
                              const KernelSurfaceVelocity& InSurfaceVelocity = KernelSurfaceVelocity{}) noexcept;

    /**
     * @brief 追加一个球。
     *
     * @param InOutWorld 目标世界；容量不足时不被修改。
     * @param InCenter 球心，1/2^24 m。
     * @param InRadius 半径，1/2^24 m。
     * @param InSurfaceVelocity 表面速度，1/2^16 m/s；默认零（静止表面）。
     * @return 是否写入成功；容量满或 @p InRadius ≤ 0 时返回 false。
     */
    [[nodiscard]] bool AddSphere(ReferenceWorld& InOutWorld,
                                 const KernelRaw3& InCenter,
                                 std::int64_t InRadius,
                                 std::uint32_t InPrimitiveId,
                                 std::uint16_t InMaterial,
                                 std::uint16_t InFlags,
                                 const KernelSurfaceVelocity& InSurfaceVelocity = KernelSurfaceVelocity{}) noexcept;

    /**
     * @brief 追加一个胶囊。
     *
     * @param InOutWorld 目标世界；容量不足时不被修改。
     * @param InA 轴线端点 A，1/2^24 m。
     * @param InB 轴线端点 B，1/2^24 m。
     * @param InRadius 半径，1/2^24 m。
     * @param InSurfaceVelocity 表面速度，1/2^16 m/s；默认零（静止表面）。
     * @return 是否写入成功；容量满、@p InRadius ≤ 0 或 @p InA == @p InB（轴线退化）时返回 false。
     */
    [[nodiscard]] bool AddCapsule(ReferenceWorld& InOutWorld,
                                  const KernelRaw3& InA,
                                  const KernelRaw3& InB,
                                  std::int64_t InRadius,
                                  std::uint32_t InPrimitiveId,
                                  std::uint16_t InMaterial,
                                  std::uint16_t InFlags,
                                  const KernelSurfaceVelocity& InSurfaceVelocity = KernelSurfaceVelocity{}) noexcept;

    /**
     * @brief 新建一个三角汤实例。
     *
     * 实例本身不含三角形：随后用 @ref AddMeshTriangle 按创建顺序连续追加。
     *
     * @param InOutWorld 目标世界；容量不足时不被修改。
     * @param InSurfaceVelocity 表面速度，1/2^16 m/s；默认零（静止表面）。
     * @return 新实例的下标；容量满（≥ @ref MaxGeometryMeshes）时返回 @c MaxGeometryMeshes。
     */
    [[nodiscard]] std::uint32_t AddMesh(
        ReferenceWorld& InOutWorld,
        std::uint32_t InPrimitiveId,
        std::uint16_t InMaterial,
        std::uint16_t InFlags,
        const KernelSurfaceVelocity& InSurfaceVelocity = KernelSurfaceVelocity{}) noexcept;

    /**
     * @brief 往三角汤实例追加一个三角形。
     *
     * 顶点序决定法线朝向（逆时针为正面）。
     *
     * @param InOutWorld 目标世界；追加失败时不被修改。
     * @param InMeshIndex @ref AddMesh 返回的实例下标。
     * @param InA 顶点 A，1/2^24 m。
     * @param InB 顶点 B，1/2^24 m。
     * @param InC 顶点 C，1/2^24 m。
     * @return 是否写入成功；下标越界、三角形数组满，或本实例不是当前数组末尾（共享数组会被
     *         别的实例切断）时返回 false。
     */
    [[nodiscard]] bool AddMeshTriangle(ReferenceWorld& InOutWorld,
                                       std::uint32_t InMeshIndex,
                                       const KernelRaw3& InA,
                                       const KernelRaw3& InB,
                                       const KernelRaw3& InC) noexcept;

    /**
     * @brief 设置材质摩擦系数（Q0.15）。
     *
     * 同时把 @c ReferenceWorld::MaterialCount 抬到 @p InMaterial + 1，支撑上下文因此能看见该条目。
     *
     * @param InOutWorld 目标世界。
     * @param InMaterial 材质编号。
     * @param InFrictionRaw 摩擦系数，Q0.15（1.0 ⇒ 32768 会被截到 32767）。
     * @return 是否写入成功；@p InMaterial ≥ @ref MaxMaterialEntries 时返回 false。
     */
    [[nodiscard]] bool SetMaterialFriction(ReferenceWorld& InOutWorld,
                                           std::uint32_t InMaterial,
                                           std::uint16_t InFrictionRaw) noexcept;

    /**
     * @brief 球重叠查询：产出与所有基本操作的接触。
     *
     * 输出按穿透降序保留前 @ref MaxPrimitiveContacts 条（@c OutContacts.Count = 0 表示无接触）。
     *
     * @param InCenter 球心，1/2^24 m。
     * @param InRadius 半径，1/2^24 m。
     * @param OutContacts 输出缓冲区；函数内先清零再写入。
     */
    void OverlapSphere(const ReferenceWorld& InWorld,
                       const KernelRaw3& InCenter,
                       std::int64_t InRadius,
                       RefContactBuffer& OutContacts) noexcept;

    /**
     * @brief 胶囊重叠查询：沿轴线采样球后合并。
     *
     * 保守近似，采样点数见 @ref CapsuleSampleCount；同一基本操作可能因多个采样点命中共振出
     * 多条接触，由 @ref Contacts::PushActorContact 在写入快照时按接触键收敛。
     *
     * @param InA 轴线端点 A，1/2^24 m。
     * @param InB 轴线端点 B，1/2^24 m。
     * @param InRadius 半径，1/2^24 m。
     * @param OutContacts 输出缓冲区；函数内先清零再写入。
     */
    void OverlapCapsule(const ReferenceWorld& InWorld,
                        const KernelRaw3& InA,
                        const KernelRaw3& InB,
                        std::int64_t InRadius,
                        RefContactBuffer& OutContacts) noexcept;

    /**
     * @brief 定向盒（OBB）重叠查询：产出与所有基本操作的接触。
     *
     * 覆盖 AABB / 静态球 / 静态胶囊 / 三角汤；法线离开静态表面、指向盒（与 @ref OverlapSphere 同约定）。
     * 胶囊按轴线采样成 @ref CapsuleSampleCount 个球处理，与 @ref OverlapCapsule 同一保守口径。
     *
     * @param InBox 定向盒查询形状；半长非正或姿态退化时按轴对齐盒处理。
     * @param OutContacts 输出缓冲区；函数内先清零再写入。
     */
    void OverlapOrientedBox(const ReferenceWorld& InWorld,
                            const RefOrientedBox& InBox,
                            RefContactBuffer& OutContacts) noexcept;

    /**
     * @brief 球对静态几何的解析扫掠。
     *
     * @param InFrom 起点球心，1/2^24 m。
     * @param InTo 终点球心，1/2^24 m。
     * @param InRadius 半径，1/2^24 m。
     * @return 宿主扫掠结果；未命中时 @c HasHit == 0。@c HitPoint 是膨胀面上的接触点，
     *         @c Tau 是命中处的步内分数（1/2^20）。
     * @pre @p InRadius > 0：半径非正时返回「未命中」，避免把退化探针当成穿透世界。
     */
    [[nodiscard]] Contacts::SweepHit SweepSphere(const ReferenceWorld& InWorld,
                                                 const KernelRaw3& InFrom,
                                                 const KernelRaw3& InTo,
                                                 std::int64_t InRadius) noexcept;

    /**
     * @brief 胶囊对静态几何的扫掠。
     *
     * 把轴线均匀采样成 @ref CapsuleSampleCount 个球，各自解析扫掠后取最早命中。这是保守近似：
     * 相邻采样点之间的几何可能漏检，间距 = 轴长 / (@ref CapsuleSampleCount − 1)。
     *
     * @param InFromA 起点轴线端点 A，1/2^24 m。
     * @param InFromB 起点轴线端点 B，1/2^24 m。
     * @param InToA 终点轴线端点 A，1/2^24 m。
     * @param InToB 终点轴线端点 B，1/2^24 m。
     * @param InRadius 半径，1/2^24 m。
     * @return 最早命中的宿主扫掠结果；未命中时 @c HasHit == 0。
     * @pre @p InRadius > 0：半径非正时返回「未命中」。
     */
    [[nodiscard]] Contacts::SweepHit SweepCapsule(const ReferenceWorld& InWorld,
                                                  const KernelRaw3& InFromA,
                                                  const KernelRaw3& InFromB,
                                                  const KernelRaw3& InToA,
                                                  const KernelRaw3& InToB,
                                                  std::int64_t InRadius) noexcept;

    /**
     * @brief 定向盒的外接球半径：把逐轴半长折算成一个包含整盒的球半径。
     *
     * 只用于**非 AABB 图元**（球 / 胶囊 / 三角汤）的回退扫掠：球包含盒 ⇒ 不漏检，代价是命中偏早。
     * AABB 已由 @ref SweepOrientedBox 精确求解，不再经过这里。向上取整（宁大勿小）是与旧实现
     * 逐位一致的保守口径。
     *
     * @param InHalfExtents 逐轴半长，1/2^24 m。
     * @return 外接球半径，1/2^24 m；任一分量为负时按 0 参与平方和（结果仍是确定性的）。
     */
    [[nodiscard]] std::int64_t BoxCircumscribedSphereRadiusRaw(const KernelRaw3& InHalfExtents) noexcept;

    /**
     * @brief 平移的定向盒对静态几何的**精确**扫掠：盒 vs AABB 走扫掠 SAT，其余图元回退外接球。
     *
     * 盒在扫掠期间**只平移、不旋转**：半长与姿态取自 @p InBox（@c InBox.Center 是**起点**盒心），
     * 终点盒心由 @p InTo 给出。对世界里的每个 AABB，在与 @ref OverlapOrientedBox **完全相同的 15 根
     * 轴**（3 根盒轴 + 3 根世界轴 + 9 根叉积）上解区间：`x(t) = s + v·t`、`R = r_box + r_aabb`。
     * 闭式、不迭代、确定性——轴序固定，平局按固定顺序裁决（先到先得）。
     *
     * 命中时刻 = 各轴上最大进入时刻（钳到 [0, 1]）；命中法线 = 取到该最大进入时刻的那根轴，方向
     * 取与运动相对，使其指向盒（角色）。这是规范 §9.2 `localShape: Box` 的宿主实现口径，也是
     * 规范 §9.3 包含层形状组用盒的前提。
     *
     * 球 / 胶囊（按轴线采样）与三角汤没有 OBB 解析式，回退到 @ref BoxCircumscribedSphereRadiusRaw
     * 的外接球扫掠——这是**保守近似**，理由与边界写进
     * [Docs/Reference/KernelArchitecture.md](../../../Docs/Reference/KernelArchitecture.md) §16。Demo 的静态世界全是 AABB，
     * 因此参考场景不会触发这条回退。
     *
     * @param InBox 起点处的定向盒；半长任一非正时返回「未命中」（退化形状不产生扫掠），
     *             姿态全零视为轴对齐盒。
     * @param InTo 终点盒心，1/2^24 m。
     * @return 宿主扫掠结果；未命中时 @c HasHit == 0。@c HitPoint 取静态 AABB 上离命中时刻盒心最近的点。
     */
    [[nodiscard]] Contacts::SweepHit SweepOrientedBox(const ReferenceWorld& InWorld,
                                                      const RefOrientedBox& InBox,
                                                      const KernelRaw3& InTo) noexcept;

    /** 探针批查询的统计。 */
    struct ProbeQueryReport
    {
        std::uint32_t Requests{0U};

        std::uint32_t ContactsWritten{0U};

        /** 被段内 / 全局溢出拒绝的接触数。 */
        std::uint32_t ContactsDropped{0U};
    };

    /**
     * @brief 探测批 → 快照：在末端位置做重叠查询，按 @ref Contacts::PushActorContact 写入。
     *
     * @c QueryKind::Sweep 且末端重叠为空的请求，再补一条「起点 → 终点」的扫掠接触（薄墙 /
     * 高速的关键路径）；补写的接触走与重叠完全相同的装配路径，因此材质、标志位与表面速度
     * 与重叠路径一致，@c PrimitiveId 也取被命中基本操作的稳定编号。
     *
     * @param InBatch 探针批次；@c Role == @c Containment 或半径非正的请求被跳过——@c ContactProbe 与
     *        @c Both 都写接触（规范 §9.2 role：@c Both 是一个子体两种查询，包含层的 Sweep 由宿主另行负责）。
     * @param InOutSnapshot 输出快照；函数内重置并置 @c SnapshotFlag::HasStableIds，
     *        @c Tick 保留调用方写入的值。
     * @return 请求数 / 写入数 / 丢弃数统计。
     * @pre 批次里的位置已经是内核系定标整数（@ref Contacts::TransformPositionToKernel），
     *      且 @ref Contacts::IsProbeBatchValid 为真（否则不写任何接触）。
     */
    [[nodiscard]] ProbeQueryReport FillSnapshotFromProbeBatch(const ReferenceWorld& InWorld,
                                                              const Contacts::ProbeRequestBatch& InBatch,
                                                              Contacts::CollisionSnapshot& InOutSnapshot) noexcept;

    /**
     * @brief 组装适配器的支撑上下文：内核 +Z、角色速度与材质摩擦表。
     *
     * @param InWorld 世界；材质摩擦表按引用写入上下文（生命周期由调用方保证）。
     * @param InActorVelocity 角色速度，单位 m/s；@p InHasActorVelocity 为 false 时忽略。
     * @param InHasActorVelocity 是否给出角色速度。
     * @return 支撑上下文；@c Up 全 0 表示内核约定的精确 +Z（Q0.15 无法表示 1.0）。
     */
    [[nodiscard]] Contacts::SupportContext MakeSupportContext(const ReferenceWorld& InWorld,
                                                              const Physics::VelocityVector& InActorVelocity,
                                                              bool InHasActorVelocity) noexcept;

    /**
     * @brief 取某基本操作的表面速度。
     *
     * @param OutVelocity 输出的表面速度，单位 m/s；未找到时被清零。
     * @return 是否找到该编号。
     */
    [[nodiscard]] bool GetPrimitiveSurfaceVelocity(const ReferenceWorld& InWorld,
                                                   std::uint32_t InPrimitiveId,
                                                   Physics::VelocityVector& OutVelocity) noexcept;

    /** 宿主系 AABB 描述：坐标与表面速度都是 1/2^24 宿主单位，由约定换算到内核系。 */
    struct HostBoxRequest
    {
        KernelRaw3 Min{};

        KernelRaw3 Max{};

        std::uint32_t PrimitiveId{0U};

        std::uint16_t Material{0U};

        std::uint16_t Flags{0U};

        HostSurfaceVelocity SurfaceVelocity{};
    };

    /**
     * @brief 用宿主约定把 AABB 请求换算到内核系并加入世界。
     *
     * @param InConvention 宿主约定；轴置换可能翻转 min / max，函数内按分量重排恢复 AABB 语义。
     * @return 与 @ref AddBox 相同的成功条件。
     * @pre @p InConvention 已通过 @ref Contacts::ValidateConvention（否则换算结果无意义）。
     */
    [[nodiscard]] bool AddHostBox(ReferenceWorld& InOutWorld,
                                  const Contacts::HostConvention& InConvention,
                                  const HostBoxRequest& InRequest) noexcept;

    /** 宿主系球描述：球心与半径均为 1/2^24 宿主单位，表面速度为 1/2^24 宿主单位/秒。 */
    struct HostSphereRequest
    {
        KernelRaw3 Center{};

        std::int64_t Radius{0};

        std::uint32_t PrimitiveId{0U};

        std::uint16_t Material{0U};

        std::uint16_t Flags{0U};

        HostSurfaceVelocity SurfaceVelocity{};
    };

    /**
     * @brief 用宿主约定把球请求换算到内核系并加入世界。
     *
     * @return 与 @ref AddSphere 相同的成功条件。
     * @pre @p InConvention 已通过 @ref Contacts::ValidateConvention。
     */
    [[nodiscard]] bool AddHostSphere(ReferenceWorld& InOutWorld,
                                     const Contacts::HostConvention& InConvention,
                                     const HostSphereRequest& InRequest) noexcept;

    /** 宿主系胶囊描述：轴线端点与半径均为 1/2^24 宿主单位，表面速度为 1/2^24 宿主单位/秒。 */
    struct HostCapsuleRequest
    {
        KernelRaw3 A{};

        KernelRaw3 B{};

        std::int64_t Radius{0};

        std::uint32_t PrimitiveId{0U};

        std::uint16_t Material{0U};

        std::uint16_t Flags{0U};

        HostSurfaceVelocity SurfaceVelocity{};
    };

    /**
     * @brief 用宿主约定把胶囊请求换算到内核系并加入世界。
     *
     * @return 与 @ref AddCapsule 相同的成功条件。
     * @pre @p InConvention 已通过 @ref Contacts::ValidateConvention。
     */
    [[nodiscard]] bool AddHostCapsule(ReferenceWorld& InOutWorld,
                                      const Contacts::HostConvention& InConvention,
                                      const HostCapsuleRequest& InRequest) noexcept;

    /** 宿主系三角汤三角形描述：三个顶点均为 1/2^24 宿主单位。 */
    struct HostTriangleRequest
    {
        KernelRaw3 A{};

        KernelRaw3 B{};

        KernelRaw3 C{};
    };

    /**
     * @brief 新建宿主系三角汤并换算到内核系。
     *
     * @param InHostSurfaceVelocity 宿主系表面速度，1/2^24 宿主单位/秒；默认零（静止表面）。
     * @return 与 @ref AddMesh 相同：新实例下标，容量满时为 @c MaxGeometryMeshes。
     * @pre @p InConvention 已通过 @ref Contacts::ValidateConvention。
     */
    [[nodiscard]] std::uint32_t AddHostMesh(
        ReferenceWorld& InOutWorld,
        const Contacts::HostConvention& InConvention,
        std::uint32_t InPrimitiveId,
        std::uint16_t InMaterial,
        std::uint16_t InFlags,
        const HostSurfaceVelocity& InHostSurfaceVelocity = HostSurfaceVelocity{}) noexcept;

    /**
     * @brief 往宿主系三角汤追加三角形（换算到内核系）。
     *
     * @param InMeshIndex @ref AddHostMesh 返回的实例下标。
     * @return 与 @ref AddMeshTriangle 相同的成功条件。
     * @pre @p InConvention 已通过 @ref Contacts::ValidateConvention。
     */
    [[nodiscard]] bool AddHostMeshTriangle(ReferenceWorld& InOutWorld,
                                           const Contacts::HostConvention& InConvention,
                                           std::uint32_t InMeshIndex,
                                           const HostTriangleRequest& InRequest) noexcept;
}  // namespace Cbl::Host::Geometry
