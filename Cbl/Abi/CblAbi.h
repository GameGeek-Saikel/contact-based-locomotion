// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblAbi.h
 * @brief 稳定的原生 C 门面：把内核纯函数暴露成 POD 接口，供跨语言绑定调用。
 *
 * 本头文件必须能作为纯 C11（无扩展）编译；无全局状态，调用方不共享缓冲区时任意线程可并发调用。
 * @c CblXxx 与内核 @c Xxx 逐字段对应，偏移由 @c CblAbi.cpp 的 @c static_assert 冻结；各
 * @c Reserved* 字段吸收对齐空洞，使同一内容逐位相同、不依赖编译器。
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

/* ===== 导出宏与调用约定 ===== */

#if !defined(CBL_API)
#if defined(CBL_ABI_SHARED) && defined(_WIN32)
#if defined(CBL_ABI_EXPORTS)
#define CBL_API __declspec(dllexport)
#else
#define CBL_API __declspec(dllimport)
#endif
#elif defined(CBL_ABI_SHARED) && (defined(__GNUC__) || defined(__clang__))
#define CBL_API __attribute__((visibility("default")))  // CBL-ALLOW: 非 Windows 平台的动态导出可见性宏
#else
#define CBL_API
#endif
#endif

#if !defined(CBL_CALL)
#if defined(_WIN32) && defined(CBL_ABI_STDCALL)
#define CBL_CALL __stdcall
#elif defined(_WIN32)
#define CBL_CALL __cdecl
#else
#define CBL_CALL
#endif
#endif

/* ===== ABI 版本 ===== */

/** ABI 主版本：不兼容变更（字段顺序/宽度/语义）。 */
#define CBL_ABI_VERSION_MAJOR 0

/** ABI 次版本：只追加字段/函数，向后兼容。 */
#define CBL_ABI_VERSION_MINOR 3

/** ABI 补丁号：文档/实现修订，不影响布局。 */
#define CBL_ABI_VERSION_PATCH 0

#define CBL_ABI_VERSION_ENCODE(major, minor, patch)                                                                    \
    ((((uint32_t)(major)) << 16) | (((uint32_t)(minor)) << 8) | ((uint32_t)(patch)))

#define CBL_ABI_VERSION_CURRENT                                                                                        \
    CBL_ABI_VERSION_ENCODE(CBL_ABI_VERSION_MAJOR, CBL_ABI_VERSION_MINOR, CBL_ABI_VERSION_PATCH)

/* ===== 名字叫得出口的契约常量 ===== */

#define CBL_DEFAULT_MAX_ACTORS 64U

#define CBL_DEFAULT_MAX_CONTACTS 512U

/** actor 段满时保留其中最深的这么多条。 */
#define CBL_MAX_CONTACTS_PER_ACTOR 32U

#define CBL_MAX_SUPPORT_CONTACTS 32U

#define CBL_MAX_ARBITRATION_CANDIDATES 32U

#define CBL_MAX_SUPPORT_POLYGON_VERTICES 8U

#define CBL_SNAPSHOT_SCHEMA_VERSION 1U

/* ===== 定标量子（宿主换算用；全部是 2 的幂） ===== */

#define CBL_POSITION_SCALE 4096.0 /**< 规范化位置：1/4096 m。 */
#define CBL_POSITION_QUANTUM (1.0 / 4096.0)
#define CBL_WORKING_SCALE 16777216.0 /**< 工位层位置 / 接触点：1/2^24 m。 */
#define CBL_WORKING_QUANTUM (1.0 / 16777216.0)
#define CBL_SPEED_SCALE 65536.0 /**< 速率 / 角速度：1/65536 m·s^-1。 */
#define CBL_SPEED_QUANTUM (1.0 / 65536.0)
#define CBL_DIRECTION_SCALE 32768.0 /**< 方向 / 法线：Q0.15。 */
#define CBL_DIRECTION_QUANTUM (1.0 / 32768.0)
#define CBL_MASS_SCALE 1000.0 /**< 质量：1 g。 */
#define CBL_MASS_QUANTUM 0.001
#define CBL_IMPULSE_SCALE 65536.0 /**< 冲量：1/65536 kg·m/s。 */
#define CBL_IMPULSE_QUANTUM (1.0 / 65536.0)
#define CBL_POWER_SCALE 1024.0 /**< 功率：1/1024 W。 */
#define CBL_POWER_QUANTUM (1.0 / 1024.0)
#define CBL_FORCE_SCALE 1024.0 /**< 力：1/1024 N。 */
#define CBL_FORCE_QUANTUM (1.0 / 1024.0)
#define CBL_TAU_SCALE 1048576.0 /**< 步内分数 τ：1/2^20。 */
#define CBL_TAU_QUANTUM (1.0 / 1048576.0)
#define CBL_TIMELINE_SCALE 1048576.0 /**< 前后摇时间轴：1/2^20 s。 */
#define CBL_TIMELINE_QUANTUM (1.0 / 1048576.0)

#ifdef __cplusplus
extern "C"
{
#endif

    /* ===== 错误码 ===== */

    /**
     * @brief 所有 @c cbl_* 函数的返回码。
     *
     * 例外：@ref cbl_hash_state / @ref cbl_hash_snapshot 返回哈希值、尺寸查询返回字节数，二者以 0 表示失败。
     */
    typedef enum CblStatus
    {
        CblStatus_Ok = 0,
        CblStatus_NullArgument = 1,
        CblStatus_StructSizeMismatch = 2, /**< struct_size 小于库期望尺寸。 */
        CblStatus_AbiVersionMismatch = 3, /**< 仅主版本不同；次版本与补丁号不参与拒绝。 */
        CblStatus_CountOutOfRange = 4,
        CblStatus_BufferTooSmall = 5,
        CblStatus_InvalidArgument = 6, /**< 内核逐条校验拒绝。 */
        CblStatus_InternalError = 7
    } CblStatus;

    /* ===== 尺寸自检种类 ===== */

    /** @brief @ref cbl_get_struct_size 的类型编号；数值一经发布不再改动。 */
    typedef enum CblStructKind
    {
        CblStructKind_CanonicalState = 0,
        CblStructKind_WorkingState = 1,
        CblStructKind_VelocityVector = 2,
        CblStructKind_ImpulseVector = 3,
        CblStructKind_MediumResponse = 4,
        CblStructKind_TickDelta = 5,
        CblStructKind_StepInput = 6,
        CblStructKind_StepResult = 7,
        CblStructKind_ContactKey = 8,
        CblStructKind_ContactHot = 9,
        CblStructKind_ContactCold = 10,
        CblStructKind_ActorContactIndex = 11,
        CblStructKind_SnapshotCapacity = 12,
        CblStructKind_CollisionSnapshot = 13,
        CblStructKind_TractionBasis = 14,
        CblStructKind_SupportFrame = 15,
        CblStructKind_SupportPolicy = 16,
        CblStructKind_SupportContext = 17,
        CblStructKind_LocomotionTimeline = 18,
        CblStructKind_AuthorityGrant = 19,
        CblStructKind_ArbitrationReport = 20,
        CblStructKind_BudgetPoint = 21,
        CblStructKind_TractionAccount = 22,
        CblStructKind_ContactBudget = 23,
        CblStructKind_ContactBudgetConfig = 24,
        CblStructKind_ThrustLimit = 25,
        CblStructKind_ContactSolveConfig = 26,
        CblStructKind_ContactWrench = 27,
        CblStructKind_ContactLedger = 28,
        CblStructKind_ContactSolveInput = 29,
        CblStructKind_ContactSolveResult = 30,
        CblStructKind_Count = 31 /**< 哨兵：不是合法 kind，@ref cbl_get_struct_size 对它返回 0。 */
    } CblStructKind;

    /* ===== 值域常量（仅取值语义；结构体字段一律用固定宽度整数，绝不用 C enum 作字段类型） ===== */

    typedef enum CblProbeRole
    {
        CblProbeRole_Containment = 0,
        CblProbeRole_ContactProbe = 1,
        CblProbeRole_Both = 2
    } CblProbeRole;

    /** @ref CblAuthorityGrant::GateMask 按本枚举的序号取位。 */
    typedef enum CblContactKind
    {
        CblContactKind_FootToe = 0,
        CblContactKind_FootHeel = 1,
        CblContactKind_Hand = 2,
        CblContactKind_Knee = 3,
        CblContactKind_Hip = 4,
        CblContactKind_Tail = 5,
        CblContactKind_Anchor = 6,
        CblContactKind_Water = 7,
        CblContactKind_Wall = 8,
        CblContactKind_OneWay = 9
    } CblContactKind;

    typedef enum CblSurfaceFlag
    {
        CblSurfaceFlag_None = 0,
        CblSurfaceFlag_OneWay = 1,
        CblSurfaceFlag_Dynamic = 2,
        CblSurfaceFlag_Slippery = 4,
        CblSurfaceFlag_SupportCapable = 8
    } CblSurfaceFlag;

    typedef enum CblSupportReaction
    {
        CblSupportReaction_None = 0,
        CblSupportReaction_Impulse = 1,
        CblSupportReaction_Attract = 2 /**< 吸附：法线可背向 up，反作用沿 −n（能力 C1）。 */
    } CblSupportReaction;

    typedef enum CblSupportQuality
    {
        CblSupportQuality_Unsupported = 0,
        CblSupportQuality_Dynamic = 1,
        CblSupportQuality_Stable = 2,
        CblSupportQuality_Marginal = 3
    } CblSupportQuality;

    typedef enum CblSupportFlag
    {
        CblSupportFlag_None = 0,
        CblSupportFlag_ConeClamped = 1,
        CblSupportFlag_Retained = 2,
        CblSupportFlag_OneWayGated = 4,
        CblSupportFlag_SlopeRejected = 8,
        CblSupportFlag_DynamicSurface = 16,
        CblSupportFlag_Slippery = 32,
        CblSupportFlag_NotSupportCapable = 64,
        CblSupportFlag_PolygonDegenerate = 128,
        CblSupportFlag_HysteresisStepsClamped = 256,
        CblSupportFlag_IdentityFriction = 512,
        CblSupportFlag_MissingActorVelocity = 1024
    } CblSupportFlag;

    typedef enum CblBudgetModel
    {
        CblBudgetModel_StaticallyDeterminate = 0,
        CblBudgetModel_LoadShare = 1,
        CblBudgetModel_Equilibrium = 2
    } CblBudgetModel;

    typedef enum CblBudgetFlag
    {
        CblBudgetFlag_None = 0,
        CblBudgetFlag_IdentityFriction = 1,
        CblBudgetFlag_MissingActorVelocity = 2,
        CblBudgetFlag_OneWayGated = 4,
        CblBudgetFlag_HysteresisDeferred = 8,
        CblBudgetFlag_TractionOverBudget = 16,
        CblBudgetFlag_InvalidModel = 32,
        CblBudgetFlag_NoParticipants = 64,
        CblBudgetFlag_NotSupportCapable = 128,
        CblBudgetFlag_NormalRejected = 256,
        /** @brief 使用了静不定载荷模型：@c N_k 不变，宿主可据此自行推算单点牵引上界。 */
        CblBudgetFlag_TractionUpperBound = 512,
        /** @brief 材质摩擦表缺失（配置错误，宿主应断言）。 */
        CblBudgetFlag_MaterialTableMissing = 1024,
        /** @brief 材质索引越界（数据缺口）。 */
        CblBudgetFlag_MaterialIndexOutOfRange = 2048
    } CblBudgetFlag;

    typedef enum CblContactSolveFlag
    {
        CblContactSolveFlag_None = 0,
        CblContactSolveFlag_NoContacts = 1,
        CblContactSolveFlag_NoParticipants = 2,
        CblContactSolveFlag_FrictionSaturated = 4,
        CblContactSolveFlag_ActuatorSaturated = 8,
        CblContactSolveFlag_EnergyProjected = 16,
        CblContactSolveFlag_GateClosed = 32,
        CblContactSolveFlag_NoSupportFrame = 64,
        CblContactSolveFlag_NonFiniteRejected = 128,
        CblContactSolveFlag_EquilibriumActive = 256,
        CblContactSolveFlag_EquilibriumFallback = 512
    } CblContactSolveFlag;

    typedef enum CblSnapshotFlag
    {
        CblSnapshotFlag_None = 0,
        CblSnapshotFlag_Truncated = 1,
        CblSnapshotFlag_HasStableIds = 2,
        CblSnapshotFlag_CorruptIndex = 4
    } CblSnapshotFlag;

    typedef enum CblOwnerKind
    {
        CblOwnerKind_None = 0,
        CblOwnerKind_ActId = 1,
        CblOwnerKind_Player = 2,
        CblOwnerKind_AI = 3,
        CblOwnerKind_External = 4
    } CblOwnerKind;

    typedef enum CblAccumulateMode
    {
        CblAccumulateMode_Override = 0,
        CblAccumulateMode_Additive = 1,
        CblAccumulateMode_Set = 2,
        CblAccumulateMode_Ignore = 3
    } CblAccumulateMode;

    typedef enum CblOwnerBudget
    {
        CblOwnerBudget_Own = 0,
        CblOwnerBudget_SharedAir = 1,
        CblOwnerBudget_VMaxOnly = 2,
        CblOwnerBudget_None = 3
    } CblOwnerBudget;

    typedef enum CblGateKind
    {
        CblGateKind_Respect = 0,
        CblGateKind_Always = 1
    } CblGateKind;

    typedef enum CblTimelinePhase
    {
        CblTimelinePhase_Windup = 0,
        CblTimelinePhase_Impulse = 1,
        CblTimelinePhase_Sustain = 2,
        CblTimelinePhase_Recovery = 3
    } CblTimelinePhase;

    typedef enum CblAuthorityFlag
    {
        CblAuthorityFlag_None = 0,
        CblAuthorityFlag_HasTimeline = 1
    } CblAuthorityFlag;

    typedef enum CblAuthorityError
    {
        CblAuthorityError_None = 0,
        CblAuthorityError_NullInput = 1,
        CblAuthorityError_CountOverflow = 2,
        CblAuthorityError_BufferTooSmall = 3,
        CblAuthorityError_InvalidActId = 4,
        CblAuthorityError_InvalidOwnerKind = 5,
        CblAuthorityError_InvalidAccumulateMode = 6,
        CblAuthorityError_InvalidGateKind = 7,
        CblAuthorityError_InvalidContactGate = 8,
        CblAuthorityError_InvalidPhaseMask = 9,
        CblAuthorityError_InvalidBudget = 10,
        CblAuthorityError_InvalidSpeedLimit = 11,
        CblAuthorityError_InvalidTimeline = 12,
        CblAuthorityError_InvalidContactKind = 13,
        CblAuthorityError_InvalidTimelinePhase = 14,
        CblAuthorityError_InvalidBudgetScope = 15,
        CblAuthorityError_DuplicateActId = 16,
        CblAuthorityError_DuplicateLinearOwner = 17,
        CblAuthorityError_DuplicateAngularOwner = 18,
        CblAuthorityError_DuplicateBudgetOwner = 19
    } CblAuthorityError;

    typedef enum CblAuthorityConflict
    {
        CblAuthorityConflict_None = 0,
        CblAuthorityConflict_DuplicateActId = 1,
        CblAuthorityConflict_DuplicateLinearOwner = 2,
        CblAuthorityConflict_DuplicateAngularOwner = 4,
        CblAuthorityConflict_DuplicateBudgetOwner = 8,
        CblAuthorityConflict_RejectedInvalid = 16,
        CblAuthorityConflict_ThrustCancelled = 32
    } CblAuthorityConflict;

    typedef enum CblAuthorityDiagnostic
    {
        CblAuthorityDiagnostic_None = 0,
        CblAuthorityDiagnostic_PriorityOutOfBand = 1
    } CblAuthorityDiagnostic;

    typedef enum CblPushResult
    {
        CblPushResult_Added = 0,       /**< 已插入，未截断。 */
        CblPushResult_Replaced = 1,    /**< actor 段满，替换了段尾更浅的一条。 */
        CblPushResult_Rejected = 2,    /**< actor 段满且新接触更浅，被丢弃。 */
        CblPushResult_PoolFull = 3,    /**< 全局池满，确定性拒绝。 */
        CblPushResult_InvalidActor = 4 /**< actor 下标越界，未写入。 */
    } CblPushResult;

    /* ===== POD 镜像类型（与内核逐字段对应；无 struct_size） ===== */

    /** @brief 镜像 @c Cbl::Kernel::Physics::CanonicalState（48 字节）。 */
    typedef struct CblCanonicalState
    {
        int64_t PositionX;  /**< 位置 X，1/4096 m。 */
        int64_t PositionY;  /**< 位置 Y，1/4096 m。 */
        int64_t PositionZ;  /**< 位置 Z，1/4096 m。 */
        int32_t Speed;      /**< 速率，1/65536 m/s；恒为非负。 */
        int32_t YawRate;    /**< 角速度，1/65536 rad/s。 */
        uint32_t MassGram;  /**< 质量，1 g。 */
        uint32_t Flags;     /**< 预留标志位。 */
        int16_t DirectionX; /**< 方向 X，Q0.15。 */
        int16_t DirectionY; /**< 方向 Y，Q0.15。 */
        int16_t DirectionZ; /**< 方向 Z，Q0.15。 */
        int16_t Reserved;   /**< 保证 48 字节无隐式填充。 */
    } CblCanonicalState;

    /** @brief 三分量向量，镜像 @c Cbl::Kernel::Physics::VelocityVector（单位 m/s）。 */
    typedef struct CblVelocityVector
    {
        double X;
        double Y;
        double Z;
    } CblVelocityVector;

    /** @brief 工位层状态，镜像 @c Cbl::Kernel::Physics::WorkingState（96 字节）。 */
    typedef struct CblWorkingState
    {
        double PositionX;         /**< 位置 X，m。 */
        double PositionY;         /**< 位置 Y，m。 */
        double PositionZ;         /**< 位置 Z，m。 */
        double VelocityX;         /**< 速度 X，m/s。 */
        double VelocityY;         /**< 速度 Y，m/s。 */
        double VelocityZ;         /**< 速度 Z，m/s。 */
        double PositionResidualX; /**< 位置残差 X，m。 */
        double PositionResidualY; /**< 位置残差 Y，m。 */
        double PositionResidualZ; /**< 位置残差 Z，m。 */
        double VelocityResidualX; /**< 速度残差 X，m/s。 */
        double VelocityResidualY; /**< 速度残差 Y，m/s。 */
        double VelocityResidualZ; /**< 速度残差 Z，m/s。 */
    } CblWorkingState;

    /** @brief 冲量，镜像 @c Cbl::Kernel::Physics::ImpulseVector（kg·m/s）。 */
    typedef struct CblImpulseVector
    {
        double X;
        double Y;
        double Z;
    } CblImpulseVector;

    /** @brief 介质参数，镜像 @c Cbl::Kernel::Physics::MediumResponse。 */
    typedef struct CblMediumResponse
    {
        double Gravity;       /**< 重力加速度，m/s²，沿 -Z。 */
        double LinearDamping; /**< 线性阻尼系数，1/s。 */
        double Density;       /**< 介质密度，kg/m³。 */
        double DragCoefficient;
        double Area;                       /**< 迎风面积，m²。 */
        double LiftCoefficient;            /**< 升力系数（规范 §6.1 的 `Cl`）。 */
        double DisplacedVolumeCubicMeters; /**< 排开体积 V，m³；浮力 B = ρ·V·g。 */
        double StaticFriction;             /**< 介质自身静摩擦系数。 */
        double KineticFriction;            /**< 介质自身动摩擦系数。 */
        double TransitionSeconds;          /**< 介质切换宽限窗口，s。 */
    } CblMediumResponse;

    /** @brief 有理步长，镜像 @c Cbl::Kernel::Time::TickDelta（dt = Numerator / Denominator 秒）。 */
    typedef struct CblTickDelta
    {
        uint32_t Numerator;   /**< 分子，恒为正。 */
        uint32_t Denominator; /**< 分母，恒为正。 */
        uint32_t Reserved;
    } CblTickDelta;

    /** @brief 接触键，镜像 @c Cbl::Kernel::Contacts::ContactKey。 */
    typedef struct CblContactKey
    {
        uint32_t ProbeIndex;  /**< 角色内探针序号。 */
        uint32_t PrimitiveId; /**< 宿主几何体稳定编号或量化位置回退值。 */
    } CblContactKey;

    /** @brief 热区接触，镜像 @c Cbl::Kernel::Contacts::ContactHot（24 字节）。 */
    typedef struct CblContactHot
    {
        CblContactKey Key;
        int16_t NormalX; /**< 法线 X，Q0.15。 */
        int16_t NormalY; /**< 法线 Y，Q0.15。 */
        int16_t NormalZ; /**< 法线 Z，Q0.15。 */
        int16_t Reserved;
        int32_t Penetration; /**< 穿透深度，1/2^24 m。 */
        uint32_t Tau;        /**< 步内事件分数 τ，1/2^20。 */
    } CblContactHot;

    /** @brief 冷区接触，镜像 @c Cbl::Kernel::Contacts::ContactCold（48 字节）。 */
    typedef struct CblContactCold
    {
        int64_t PointX;           /**< 接触点 X，1/2^24 m。 */
        int64_t PointY;           /**< 接触点 Y，1/2^24 m。 */
        int64_t PointZ;           /**< 接触点 Z，1/2^24 m。 */
        int32_t SurfaceVelocityX; /**< 表面速度 X，1/2^16 m/s。 */
        int32_t SurfaceVelocityY; /**< 表面速度 Y，1/2^16 m/s。 */
        int32_t SurfaceVelocityZ; /**< 表面速度 Z，1/2^16 m/s。 */
        uint16_t Material;        /**< 宿主材质编号。 */
        uint16_t Flags;           /**< 表面标志位，见 @ref CblSurfaceFlag。 */
        int32_t NormalImpulse;    /**< 法线冲量，1/65536 kg·m/s（求解层写回）。 */
        int32_t Reserved;
    } CblContactCold;

    /** @brief 每 actor 接触索引，镜像 @c Cbl::Kernel::Contacts::ActorContactIndex（16 字节）。 */
    typedef struct CblActorContactIndex
    {
        uint32_t FirstContact; /**< 段起点（热/冷池公共下标）。 */
        uint32_t ContactCount; /**< 段内接触数。 */
        uint32_t Flags;
        uint32_t Reserved;
    } CblActorContactIndex;

    /** @brief 快照容量规格，镜像 @c Cbl::Kernel::Contacts::SnapshotCapacity（8 字节）。 */
    typedef struct CblSnapshotCapacity
    {
        uint32_t MaxActors;   /**< 最大角色数，必须 ≥ 1。 */
        uint32_t MaxContacts; /**< 接触池总大小，必须 ≥ 1。 */
    } CblSnapshotCapacity;

    /** @brief 牵引基，镜像 @c Cbl::Kernel::Contacts::TractionBasis（16 字节）。 */
    typedef struct CblTractionBasis
    {
        int32_t SumWeightRaw;         /**< sum(w_k)，Q0.15。 */
        int32_t SumFrictionWeightRaw; /**< sum(mu_k * w_k)，Q0.30。 */
        uint32_t ContactCount;        /**< 可牵引接触数。 */
        uint32_t ParticipantCount;    /**< 参与聚合的接触数。 */
    } CblTractionBasis;

    /** @brief 支撑帧，镜像 @c Cbl::Kernel::Contacts::SupportFrame（160 字节）。 */
    typedef struct CblSupportFrame
    {
        int16_t NormalX;              /**< 聚合法线 X，Q0.15。 */
        int16_t NormalY;              /**< 聚合法线 Y，Q0.15。 */
        int16_t NormalZ;              /**< 聚合法线 Z，Q0.15。 */
        int16_t MaxSlopeCosRaw;       /**< 坡度余弦，Q0.15。 */
        int32_t SumWeightRaw;         /**< 参与权重之和。 */
        uint32_t ContactCount;        /**< 参与聚合的接触数。 */
        uint32_t SupportContactCount; /**< 通过门控的可支撑接触数。 */
        uint32_t Flags;               /**< 诊断位，见 @ref CblSupportFlag。 */
        int16_t TangentUX;            /**< 切基 U，Q0.15。 */
        int16_t TangentUY;            /**< 切基 U，Q0.15。 */
        int16_t TangentUZ;            /**< 切基 U，Q0.15。 */
        int16_t Reserved0;
        int16_t TangentVX; /**< 切基 V，Q0.15。 */
        int16_t TangentVY; /**< 切基 V，Q0.15。 */
        int16_t TangentVZ; /**< 切基 V，Q0.15。 */
        int16_t Reserved1;
        int64_t OriginX; /**< 多边形原点 X，1/2^24 m。 */
        int64_t OriginY; /**< 多边形原点 Y，1/2^24 m。 */
        int64_t OriginZ; /**< 多边形原点 Z，1/2^24 m。 */
        CblTractionBasis Traction;
        int32_t PolygonU[CBL_MAX_SUPPORT_POLYGON_VERTICES]; /**< 顶点 U，1/2^24 m。 */
        int32_t PolygonV[CBL_MAX_SUPPORT_POLYGON_VERTICES]; /**< 顶点 V，1/2^24 m。 */
        int64_t PolygonAreaRaw;                             /**< 多边形面积，1/2^48 m²。 */
        uint8_t Grounded;                                   /**< 是否着地（0/1）。 */
        uint8_t SupportQuality;                             /**< 支撑质量，见 @ref CblSupportQuality。 */
        uint8_t PolygonVertexCount;
        uint8_t Reaction; /**< 反作用形式透传，见 @ref CblSupportReaction。 */
        uint32_t Reserved3;
    } CblSupportFrame;

    /** @brief 支撑判定策略，镜像 @c Cbl::Kernel::Contacts::SupportPolicy（24 字节）。 */
    typedef struct CblSupportPolicy
    {
        uint8_t Reaction;             /**< 反作用形式，见 @ref CblSupportReaction。 */
        uint8_t NormalFromKinematics; /**< 法向力由运动学需求给出（0 = 旧口径，1 = 统一式）。 */
        int16_t MaxSlopeCosRaw;       /**< 可站立坡度最大余弦，Q0.15。 */
        uint32_t MaxStepHeight;       /**< 最大台阶高，1/2^24 m。 */
        int32_t SkinWidth;            /**< 皮肤厚度，1/2^24 m。 */
        uint32_t HysteresisSteps;     /**< 去抖帧数。 */
        int32_t HysteresisDepth;      /**< 迟滞深度，1/2^24 m。 */
        int32_t MaxRecoverySpeed;     /**< 去穿透速率上限，1/2^24 m/s。 */
    } CblSupportPolicy;

    /** @brief 支撑上下文，镜像 @c Cbl::Kernel::Contacts::SupportContext（64 字节）。 */
    typedef struct CblSupportContext
    {
        int16_t UpX; /**< 参考 up 轴 X，Q0.15。 */
        int16_t UpY; /**< 参考 up 轴 Y，Q0.15。 */
        int16_t UpZ; /**< 参考 up 轴 Z，Q0.15。 */
        int16_t Reserved;
        int32_t ActorVelocityX;              /**< 角色速度 X，1/2^16 m/s。 */
        int32_t ActorVelocityY;              /**< 角色速度 Y，1/2^16 m/s。 */
        int32_t ActorVelocityZ;              /**< 角色速度 Z，1/2^16 m/s。 */
        uint32_t MaterialFrictionCount;      /**< 材质摩擦表条目数。 */
        const uint16_t* MaterialFrictionRaw; /**< 材质摩擦表（Q0.15）；可空。 */
        uint8_t HasActorVelocity;            /**< 是否提供角色速度（0/1）。 */
        uint8_t Reserved2;
        uint16_t Reserved3;
        uint32_t Reserved4;
        uint32_t MaterialFrictionSecondaryCount;      /**< C2：逐材质 μ₂ 表条目数。 */
        uint32_t MaterialGrainAxisCount;              /**< C2：逐材质主轴元素数（材质数 × 3）。 */
        const uint16_t* MaterialFrictionSecondaryRaw; /**< C2：逐材质 μ₂ 表（Q0.15）；可空。 */
        const int16_t* MaterialGrainAxisRaw;          /**< C2：逐材质摩擦主轴（Q0.15 ×3）；可空。 */
    } CblSupportContext;

    /** @brief 前后摇时间轴，镜像 @c Cbl::Kernel::Locomotion::LocomotionTimeline（16 字节）。 */
    typedef struct CblLocomotionTimeline
    {
        uint32_t WindupRaw;   /**< 前摇，1/2^20 s。 */
        uint32_t ImpulseRaw;  /**< 冲量，1/2^20 s。 */
        uint32_t SustainRaw;  /**< 持续，1/2^20 s。 */
        uint32_t RecoveryRaw; /**< 后摇，1/2^20 s。 */
    } CblLocomotionTimeline;

    /** @brief 位移权威授权，镜像 @c Cbl::Kernel::Locomotion::AuthorityGrant（44 字节）。 */
    typedef struct CblAuthorityGrant
    {
        uint32_t ActId;     /**< act 编号；0 为保留值。 */
        int32_t Priority;   /**< 优先级（降序排序第一键）。 */
        int32_t BudgetPRaw; /**< 功率预算，1/1024 W。 */
        int32_t VMaxRaw;    /**< 速率上限，1/65536 m/s。 */
        CblLocomotionTimeline Timeline;
        uint16_t GateMask;    /**< 接触类别门控位掩码，按 @ref CblContactKind 的序号取位。 */
        uint16_t Flags;       /**< 标志位，见 @ref CblAuthorityFlag。 */
        uint8_t LinearOwner;  /**< 线动量归属，见 @ref CblOwnerKind。 */
        uint8_t AngularOwner; /**< 角动量归属，见 @ref CblOwnerKind。 */
        uint8_t Gate;         /**< 门控模式，见 @ref CblGateKind。 */
        uint8_t Accumulate;   /**< 合成模式，见 @ref CblAccumulateMode。 */
        uint8_t BudgetScope;  /**< 预算归属，见 @ref CblOwnerBudget。 */
        uint8_t PhaseMask;    /**< 时间轴相位门控位掩码，按 @ref CblTimelinePhase 的序号取位。 */
        uint16_t Reserved;
    } CblAuthorityGrant;

    /** @brief 逐接触点预算条目，镜像 @c Cbl::Kernel::Contacts::BudgetPoint（64 字节）。 */
    typedef struct CblBudgetPoint
    {
        CblContactKey Key;
        int64_t PointX;       /**< 接触点 X，1/2^24 m。 */
        int64_t PointY;       /**< 接触点 Y，1/2^24 m。 */
        int64_t PointZ;       /**< 接触点 Z，1/2^24 m。 */
        int16_t NormalX;      /**< 法线 X，Q0.15。 */
        int16_t NormalY;      /**< 法线 Y，Q0.15。 */
        int16_t NormalZ;      /**< 法线 Z，Q0.15。 */
        uint16_t FrictionRaw; /**< 摩擦系数 μ_k，Q0.15。 */
        uint8_t GateOpen;     /**< 是否参与分配（0/1）。 */
        uint8_t Retained;     /**< 是否迟滞保留（0/1）。 */
        uint16_t Reserved0;
        int32_t NormalForceRaw;   /**< 法向力 N_k = m·g·cos(theta_k)·s_k，1/2^10 N。 */
        int32_t FrictionForceRaw; /**< 摩擦牵引 μ_k·N_k，1/2^10 N。 */
        uint8_t GeometryValid;    /**< 几何有效（只过几何门槛、与去抖无关）；第 5 项入射动量分摊用。 */
        uint8_t Reserved1a;
        uint16_t Reserved1b;
        uint16_t FrictionSecondaryRaw; /**< 第二摩擦系数 μ₂，Q0.15；0 = 各向同性（能力 C2）。 */
        int16_t GrainAxisX;            /**< 摩擦主轴 X，Q0.15（切平面内）。 */
        int16_t GrainAxisY;            /**< 摩擦主轴 Y，Q0.15。 */
        int16_t GrainAxisZ;            /**< 摩擦主轴 Z，Q0.15。 */
    } CblBudgetPoint;

    /** @brief 牵引消耗记账，镜像 @c Cbl::Kernel::Contacts::TractionAccount（32 字节）。 */
    typedef struct CblTractionAccount
    {
        int32_t AvailableRaw;            /**< 可用牵引，1/2^10 N。 */
        int32_t ConsumedAccelerationRaw; /**< 主动加速消耗。 */
        int32_t ConsumedSlopeRaw;        /**< 顺坡重力分量消耗。 */
        int32_t ConsumedLateralRaw;      /**< 转向侧向力消耗。 */
        int32_t ConsumedMediumRaw;       /**< 介质阻力消耗。 */
        int32_t ConsumedTotalRaw;        /**< 四项之和。 */
        int32_t RemainingRaw;            /**< 可用 − 已消耗。 */
        uint32_t Flags;                  /**< 诊断位，见 @ref CblBudgetFlag。 */
    } CblTractionAccount;

    /** @brief 接触预算，镜像 @c Cbl::Kernel::Contacts::ContactBudget（2104 字节）。 */
    typedef struct CblContactBudget
    {
        uint32_t PointCount;       /**< 列出的预算条目数。 */
        uint32_t ParticipantCount; /**< 参与发力的接触点数。 */
        int32_t TotalForceRaw;     /**< N_total，1/2^10 N。 */
        int32_t TractionForceRaw;  /**< F_traction，1/2^10 N。 */
        uint8_t Model;             /**< 分配模型，见 @ref CblBudgetModel。 */
        uint8_t HasPrevious;       /**< 是否提供了上一帧接触段（0/1）。 */
        uint16_t Reserved0;
        uint32_t Flags; /**< 诊断位，见 @ref CblBudgetFlag。 */
        CblTractionAccount Traction;
        CblBudgetPoint Points[CBL_MAX_CONTACTS_PER_ACTOR];
    } CblContactBudget;

    /** @brief 预算配置，镜像 @c Cbl::Kernel::Contacts::ContactBudgetConfig（56 字节）。 */
    typedef struct CblContactBudgetConfig
    {
        uint8_t Model; /**< 分配模型，见 @ref CblBudgetModel。 */
        uint8_t Reserved0;
        uint16_t Reserved1;
        uint32_t Reserved2;
        double MassKilograms;         /**< 角色质量，kg。 */
        double Gravity;               /**< 重力加速度，m/s²。 */
        double RequestedAcceleration; /**< 请求加速度，m/s²。 */
        double SlopeSinTheta;
        double LateralAcceleration; /**< 侧向加速度，m/s²。 */
        double MediumDragNewtons;   /**< 介质阻力，N。 */
    } CblContactBudgetConfig;

    /** @brief 执行器上限，镜像 @c Cbl::Kernel::Contacts::ThrustLimit（16 字节）。 */
    typedef struct CblThrustLimit
    {
        uint32_t ProbeIndex;
        uint32_t Reserved0;
        double MaxForceNewtons; /**< 上限，N；≤ 0 表示不限。 */
    } CblThrustLimit;

    /** @brief 求解配置，镜像 @c Cbl::Kernel::Contacts::ContactSolveConfig（112 字节）。 */
    typedef struct CblContactSolveConfig
    {
        CblContactBudgetConfig Budget;
        double DeltaSeconds;           /**< 物理步长，s。 */
        double PowerBudgetWatts;       /**< 功率预算，W。 */
        double ComX;                   /**< 质心 X，m。 */
        double ComY;                   /**< 质心 Y，m。 */
        double ComZ;                   /**< 质心 Z，m。 */
        double DefaultMaxForceNewtons; /**< 默认执行器上限，N；≤ 0 表示不限。 */
        uint8_t Kind;                  /**< 门控接触类别，见 @ref CblContactKind。 */
        uint8_t Phase;                 /**< 门控相位，见 @ref CblTimelinePhase。 */
        uint16_t Reserved0;
        uint32_t Reserved1;
    } CblContactSolveConfig;

    /** @brief 力旋量，镜像 @c Cbl::Kernel::Contacts::ContactWrench（144 字节）。 */
    typedef struct CblContactWrench
    {
        CblImpulseVector J; /**< 合力，kg·m/s。 */
        CblImpulseVector T; /**< 合力矩，N·m。 */
        CblImpulseVector JActive;
        CblImpulseVector TActive; /**< 主动通道力矩（恒为 0）。 */
        CblImpulseVector JPassive;
        CblImpulseVector TPassive;
    } CblContactWrench;

    /** @brief 求解账本，镜像 @c Cbl::Kernel::Contacts::ContactLedger（144 字节）。 */
    typedef struct CblContactLedger
    {
        CblImpulseVector TotalImpulse; /**< JActive + JPassive。 */
        CblImpulseVector ActiveImpulse;
        CblImpulseVector PassiveImpulse;
        CblImpulseVector TotalTorque;
        double ProjectedScale;           /**< 主动通道投影系数 α ∈ [0, 1]。 */
        double EnergyDeltaJoules;        /**< 主动通道投影前能量增量，J。 */
        double PassiveEnergyDeltaJoules; /**< 被动通道能量增量，J。 */
        uint32_t ContactCount;
        uint32_t AppliedCount;           /**< 实际产生非零被动冲量的点数。 */
        uint32_t FrictionSaturatedCount; /**< 摩擦锥饱和点数。 */
        uint32_t ActuatorSaturatedCount;
        uint32_t Flags; /**< 诊断位，见 @ref CblContactSolveFlag。 */
        uint32_t Reserved0;
    } CblContactLedger;

    /**
     * @brief 默认容量碰撞快照（64 actor / 512 接触），镜像
     *        @c Cbl::Kernel::Contacts::CollisionSnapshotT<64, 512>（37,928 字节）。
     *
     * 零拷贝映射的前提：必须保持标准布局、无指针、无虚函数，且与内核快照逐位一致。@c cbl_* 门面
     * 按同地址重解释；为避免严格别名下的 UB，内核在非 MSVC 上以 @c -fno-strict-aliasing 编译
     * （见 @c CMake/CBLHelpers.cmake）。
     */
    typedef struct CblCollisionSnapshot
    {
        uint64_t ContentHash;   /**< 内容哈希；由 @ref cbl_hash_snapshot 计算。 */
        uint64_t Tick;          /**< 对应的提交 tick。 */
        uint32_t SchemaVersion; /**< 必须为 @ref CBL_SNAPSHOT_SCHEMA_VERSION。 */
        uint32_t ActorCount;    /**< 有效角色索引数。 */
        uint32_t Flags;         /**< 快照标志位，见 @ref CblSnapshotFlag。 */
        uint32_t ContactCount;  /**< 已使用的接触数。 */
        uint64_t Reserved;
        CblActorContactIndex ActorIndex[CBL_DEFAULT_MAX_ACTORS]; /**< 每 actor 的接触段索引。 */
        CblContactHot HotPool[CBL_DEFAULT_MAX_CONTACTS];         /**< 热区连续池。 */
        CblContactCold ColdPool[CBL_DEFAULT_MAX_CONTACTS];       /**< 冷区连续池。 */
    } CblCollisionSnapshot;
    /* ===== 调用边界信封（首字段 struct_size；调用方填 sizeof） ===== */

    /** @brief 单个恒定物理步的输入，镜像 @c Cbl::Kernel::Physics::StepInput（+ 头部 8 字节）。 */
    typedef struct CblStepInput
    {
        size_t struct_size; /**< 必须为 @c sizeof(CblStepInput)。 */
        CblCanonicalState State;
        CblWorkingState Working; /**< 工位层与残差。 */
        CblTickDelta Delta;
        uint32_t Reserved0;                /**< 占内核 @c StepInput 对齐空洞（Delta 与 Impulse 之间）。 */
        CblImpulseVector Impulse;          /**< 已仲裁汇总的瞬时冲量，kg·m/s。 */
        CblImpulseVector SustainedImpulse; /**< 本 tick 的持续冲量（接触约束反力），kg·m/s。 */
        CblMediumResponse Medium;
        double PowerBudgetWatts; /**< 功率预算，W。 */
        uint64_t StepIndex;
    } CblStepInput;

    /** @brief 单个恒定物理步的输出，镜像 @c Cbl::Kernel::Physics::StepResult（+ 头部 8 字节）。 */
    typedef struct CblStepResult
    {
        size_t struct_size;                  /**< 必须为 @c sizeof(CblStepResult)。 */
        CblCanonicalState State;             /**< 更新后的规范化状态。 */
        CblWorkingState Working;             /**< 更新后的工位层。 */
        CblVelocityVector EffectiveVelocity; /**< 本步有效速度，m/s。 */
    } CblStepResult;

    /** @brief 接触求解输入，镜像 @c Cbl::Kernel::Contacts::ContactSolveInput（+ 头部 8 字节）。 */
    typedef struct CblContactSolveInput
    {
        size_t struct_size;                           /**< 必须为 @c sizeof(CblContactSolveInput)。 */
        const CblCollisionSnapshot* Snapshot;         /**< 本 tick 快照；可空。 */
        const CblCollisionSnapshot* PreviousSnapshot; /**< 上一 tick 快照；可空。 */
        uint32_t ActorIndex;
        uint32_t PreviousActorIndex;
        const CblAuthorityGrant* Grants; /**< 已仲裁授权列表；可空。 */
        uint32_t GrantCount;
        uint32_t Reserved0;
        const CblThrustLimit* Limits; /**< 执行器上限表；可空。 */
        uint32_t LimitCount;
        uint8_t Reserved1;
        uint8_t Reserved2;
        uint16_t Reserved3;
        CblSupportFrame Frame;
        CblSupportPolicy Support;
        CblSupportContext Context;
        CblVelocityVector Velocity;   /**< 角色速度，m/s。 */
        CblImpulseVector BaseImpulse; /**< 主动通道输入冲量，kg·m/s。 */
        CblContactSolveConfig Config;
    } CblContactSolveInput;

    /** @brief 接触求解结果，镜像 @c Cbl::Kernel::Contacts::ContactSolveResult（+ 头部 8 字节）。 */
    typedef struct CblContactSolveResult
    {
        size_t struct_size;      /**< 必须为 @c sizeof(CblContactSolveResult)。 */
        CblContactBudget Budget; /**< 本次使用的接触预算。 */
        CblContactWrench Wrench;
        CblContactLedger Ledger;
        CblImpulseVector JActive;
        CblImpulseVector JPassive;
        CblImpulseVector JInt; /**< 交给积分器的总量。 */
    } CblContactSolveResult;

    /** @brief 仲裁报告，镜像 @c Cbl::Kernel::Locomotion::ArbitrationReport（+ 头部 8 字节）。 */
    typedef struct CblArbitrationReport
    {
        size_t struct_size; /**< 必须为 @c sizeof(CblArbitrationReport)。 */
        size_t CandidateCount;
        size_t AcceptedCount; /**< 输出列表长度。 */
        size_t RejectedCount;
        size_t InputTouches;      /**< 输入数组被读取次数（单次遍历探针）。 */
        uint32_t ConflictFlags;   /**< 冲突位，见 @ref CblAuthorityConflict。 */
        uint32_t DiagnosticFlags; /**< 诊断位，见 @ref CblAuthorityDiagnostic。 */
        uint8_t FirstError;       /**< 首个校验错误，见 @ref CblAuthorityError。 */
        uint8_t Reserved0[7];     /**< 显式保留字段：补齐内核报告的隐式尾填充。 */
    } CblArbitrationReport;

    /* ===== ABI 函数 ===== */

    /**
     * @brief 取本库的打包 ABI 版本。
     *
     * @return @c (major << 16) | (minor << 8) | patch。
     */
    CBL_API uint32_t CBL_CALL cbl_get_abi_version(void);

    /**
     * @brief 兼容性判定：宿主版本与本库是否可协作。
     *
     * 主版本必须相同；次版本与补丁号不参与拒绝（只追加的演进靠 @c struct_size 兜底）。
     */
    CBL_API CblStatus CBL_CALL cbl_check_abi_version(uint32_t in_host_abi_version);

    /**
     * @brief 按 @ref CblStructKind 返回 ABI 类型的字节数，供绑定启动期自检。
     *
     * @return 未知 kind 返回 0。
     */
    CBL_API uint32_t CBL_CALL cbl_get_struct_size(uint32_t in_kind);

    /**
     * @brief 指定容量快照的字节数（与 @c sizeof(CollisionSnapshotT<A, C>) 一致）。
     *
     * 只按容量做算术，不解释指针，因此任意正容量都可用；但把结果当快照传给其余入口时，那些入口
     * 仍按 @ref CblCollisionSnapshot 的编译期容量重解释指针。
     *
     * @return 字节数；任一容量为 0 时返回 0。
     */
    CBL_API uint64_t CBL_CALL cbl_snapshot_bytes(uint32_t in_max_actors, uint32_t in_max_contacts);

    /**
 * @brief 默认容量快照（64/512）的字节数；等于 @c sizeof(CblCollisionSnapshot)。
 * @return 37,928。
 */
    CBL_API uint64_t CBL_CALL cbl_default_snapshot_bytes(void);

    /**
     * @brief 推进一个恒定物理步，含能量预算投影。
     */
    CBL_API CblStatus CBL_CALL cbl_step(const CblStepInput* in_input, CblStepResult* out_result);

    /**
     * @brief 推进一个恒定物理步，不做能量预算投影：冲量由调用方按通道自行投影。
     */
    CBL_API CblStatus CBL_CALL cbl_step_authorized(const CblStepInput* in_input, CblStepResult* out_result);

    /**
     * @brief 带接触的物理步：接触求解的两通道冲量交给不投影的 @c StepAuthorized。
     *
     * @param in_solve 快照为空或该 actor 无接触时退化为 @ref cbl_step 的等价路径。
     */
    CBL_API CblStatus CBL_CALL cbl_step_with_contacts(const CblStepInput* in_step,
                                                      const CblContactSolveInput* in_solve,
                                                      CblStepResult* out_result);

    /**
     * @brief 求解接触冲量与力旋量（主动 / 被动两条通道）。
     */
    CBL_API CblStatus CBL_CALL cbl_solve_contacts(const CblContactSolveInput* in_input,
                                                  CblContactSolveResult* out_result);

    /**
     * @brief 把一份接触列表（含上一帧）聚合为支撑帧。
     *
     * @param in_current_hot 本帧热区段首；@p in_current_count 为 0 时可空。
     * @param in_current_cold 本帧冷区段首；与热区同索引配对。
     * @param in_current_count 至多 @ref CBL_MAX_SUPPORT_CONTACTS。
     * @param in_previous_hot 上一帧热区段首；可空。
     * @param in_previous_cold 上一帧冷区段首；可空。
     * @param in_previous_count 至多 @ref CBL_MAX_SUPPORT_CONTACTS。
     * @param in_context 可空；按中性上下文处理。
     * @return @c Grounded 在 @p out_frame 内，调用方取 @ref CblSupportFrame::Grounded。
     */
    CBL_API CblStatus CBL_CALL cbl_aggregate_support(const CblContactHot* in_current_hot,
                                                     const CblContactCold* in_current_cold,
                                                     uint32_t in_current_count,
                                                     const CblContactHot* in_previous_hot,
                                                     const CblContactCold* in_previous_cold,
                                                     uint32_t in_previous_count,
                                                     const CblSupportPolicy* in_policy,
                                                     const CblSupportContext* in_context,
                                                     CblSupportFrame* out_frame);

    /**
     * @brief 仲裁一批候选授权。
     *
     * @param in_candidates 候选数组；@p in_count 为 0 时可空。
     * @param in_count 至多 @ref CBL_MAX_ARBITRATION_CANDIDATES。
     * @param out_sorted 输出缓冲；@p in_count 为 0 时可空。
     * @param in_capacity 输出缓冲容量（元素个数）。
     * @param out_count 实际写出的授权数；不可空。
     * @return @ref CblStatus_InvalidArgument 对应内核逐条校验拒绝；细节见 @ref cbl_arbitrate_ex。
     */
    CBL_API CblStatus CBL_CALL cbl_arbitrate(const CblAuthorityGrant* in_candidates,
                                             uint32_t in_count,
                                             CblAuthorityGrant* out_sorted,
                                             uint32_t in_capacity,
                                             uint32_t* out_count);

    /**
     * @brief 与 @ref cbl_arbitrate 相同，但额外回填内核仲裁报告（冲突位、剔除计数、首错）。
     */
    CBL_API CblStatus CBL_CALL cbl_arbitrate_ex(const CblAuthorityGrant* in_candidates,
                                                uint32_t in_count,
                                                CblAuthorityGrant* out_sorted,
                                                uint32_t in_capacity,
                                                uint32_t* out_count,
                                                CblArbitrationReport* out_report);

    /**
     * @brief 计算规范化状态的稳定哈希（XXH64，显式字段序 + 小端）。
     *
     * @return 哈希值；@p in_state 为空时返回 0。
     */
    CBL_API uint64_t CBL_CALL cbl_hash_state(const CblCanonicalState* in_state, uint64_t in_seed);

    /**
     * @brief 计算快照的内容哈希（与写入顺序无关）。
     *
     * @return 内容哈希；@p in_snapshot 为空时返回 0。
     */
    CBL_API uint64_t CBL_CALL cbl_hash_snapshot(const CblCollisionSnapshot* in_snapshot, uint64_t in_seed);

    /**
     * @brief 校验快照自身的 schema 版本、计数与段区间。
     *
     * 内核在读取快照时已按池容量兜底（非法段按空段处理，不会越界），但没有入口能让宿主
     * 自查；这个函数把 @c ValidateSnapshot 暴露给 C 侧，宿主可以在提交快照前断言。
     *
     * @return @ref CblStatus_Ok 表示自洽；快照不自洽返回 @ref CblStatus_InvalidArgument；
     *         空指针返回 @ref CblStatus_NullArgument。
     */
    CBL_API CblStatus CBL_CALL cbl_validate_snapshot(const CblCollisionSnapshot* in_snapshot);

    /**
     * @brief 把快照重置为可用的空快照（只清已用范围）。
     */
    CBL_API CblStatus CBL_CALL cbl_reset_snapshot(CblCollisionSnapshot* in_out_snapshot);

    /**
     * @brief 宿主写入一条接触（段增长、段内全序与两级溢出由内核负责）。
     *
     * @param in_actor_index 越界返回 @ref CblStatus_CountOutOfRange，并令 @p out_push_result 为
     *                       @ref CblPushResult_InvalidActor。
     */
    CBL_API CblStatus CBL_CALL cbl_push_actor_contact(CblCollisionSnapshot* in_out_snapshot,
                                                      uint32_t in_actor_index,
                                                      const CblContactHot* in_hot,
                                                      const CblContactCold* in_cold,
                                                      CblPushResult* out_push_result);

/*
 * ABI 函数清单（X 宏）：单点维护全部导出符号，供符号清单测试与绑定生成器枚举。
 * 新增 @c cbl_* 函数时**必须**在这里补一行。
 */
#define CBL_ABI_FUNCTIONS(X)                                                                                           \
    X(cbl_get_abi_version)                                                                                             \
    X(cbl_check_abi_version)                                                                                           \
    X(cbl_get_struct_size)                                                                                             \
    X(cbl_snapshot_bytes)                                                                                              \
    X(cbl_default_snapshot_bytes)                                                                                      \
    X(cbl_step)                                                                                                        \
    X(cbl_step_authorized)                                                                                             \
    X(cbl_step_with_contacts)                                                                                          \
    X(cbl_solve_contacts)                                                                                              \
    X(cbl_aggregate_support)                                                                                           \
    X(cbl_arbitrate)                                                                                                   \
    X(cbl_arbitrate_ex)                                                                                                \
    X(cbl_hash_state)                                                                                                  \
    X(cbl_hash_snapshot)                                                                                               \
    X(cbl_validate_snapshot)                                                                                           \
    X(cbl_reset_snapshot)                                                                                              \
    X(cbl_push_actor_contact)

#ifdef __cplusplus
}  // extern "C"
#endif
