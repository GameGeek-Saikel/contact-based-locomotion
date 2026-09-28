// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblAbi.h
 * @brief 稳定的原生 C 门面（M0-B / B6a）：把内核的纯函数暴露成 POD 接口，供 Unity @c [DllImport]、
 *        Godot GDExtension、Unreal 插件、Rust 等跨语言/跨编译器绑定直接调用。
 *
 * **这不是第二个内核**。本头文件只声明一层**薄薄的转发**：每个 @c cbl_* 函数逐字段映射到
 * @c cbl/ 下既有的 C++ 纯函数，不重写任何物理、不缓存任何中间量。C++ API 仍是权威；C ABI
 * 与它逐位一致（回归锁见 @c test/capi/CblAbiTest.cpp）。
 *
 * **本文件必须是合法 C**（C11，无扩展）。只用 @c <stddef.h> / @c <stdint.h> 的 C 类型、POD
 * 结构体与函数声明；没有 STL、模板、命名空间、引用、异常、默认参数、重载与 @c bool。
 * 验证方式：@c test/capi/cbl_abi_c_test.c 是一个**纯 C 编译单元**，只包含本头并调用它。
 *
 * **无全局状态（硬承诺）**：本 ABI **没有** @c cbl_last_error()、**没有** errno 式全局，
 * 也不维护任何跨调用的可变状态——所有错误只经返回值传递，所有输出只经调用方提供的缓冲区。
 * 因此内核对「无共享可变状态 ⇒ 线程安全、可并发」的价值在 C ABI 上原样保留：只要调用方不
 * 共享同一份输入/输出缓冲区，任意线程可以并发调用任意 @c cbl_* 函数。
 *
 * **版本与尺寸自描述（前向兼容的关键）**：
 *   1. 编译期版本宏 @ref CBL_ABI_VERSION_MAJOR / @ref CBL_ABI_VERSION_MINOR /
 *      @ref CBL_ABI_VERSION_PATCH；运行期 @ref cbl_get_abi_version 返回同一打包值；
 *      @ref cbl_check_abi_version 做兼容性判定（主版本必须相同）。
 *   2. 每个**调用边界**结构体（输入/输出信封）首字段是 @c size_t @c struct_size，调用方填
 *      @c sizeof；库内校验 @c struct_size >= 期望值，不满足即返回
 *      @ref ECblStatus_StructSizeMismatch，**绝不按错误尺寸读取**。
 *   3. @ref cbl_get_struct_size 按 @ref ECblStructKind 返回每个 ABI 类型的字节数，供语言绑定在
 *      启动期做自检（与本地 @c sizeof 对照）。
 *
 * **镜像类型 = 逐字段对应**：@c CblXxx 的成员顺序、类型宽度与内核 @c Xxx 完全一致，偏移由
 * @c core/src/capi/CblAbi.cpp 里的 @c static_assert 在编译期冻结（任何一方漂移都会编译失败）。
 * **不属于 ABI 的东西**：模板快照容量（@c CollisionSnapshotT<A, C> 的任意实例化）、内核内部
 * 类型与实现细节、池的物理写入顺序（快照字节与 @c ContentHash 已与顺序无关）。默认容量快照
 * @c CollisionSnapshotT<64, 512> 以 @ref CblCollisionSnapshot 固定进 ABI。
 *
 * @section startup 启动期自检（三步）
 * @code
 *   1. 版本：cbl_get_abi_version() 的打包值 vs 本地 CBL_ABI_VERSION_*；
 *      或直接 cbl_check_abi_version(CBL_ABI_VERSION_CURRENT) == ECblStatus_Ok。
 *   2. 尺寸：对每个用到的 kind 断言 cbl_get_struct_size(kind) == sizeof(本地镜像类型)；
 *      任何一项不等就换库，绝不要带着尺寸不一致继续跑。
 *   3. 空接触回归：填一份默认 CblStepInput（struct_size = sizeof，Delta = 1/60，Medium 默认），
 *      分别调用 cbl_step 与（开发期的）C++ Impulse::Step，断言 cbl_hash_state 相等；
 *      生产环境把该哈希与构建期发布的黄金常量对照。
 * @endcode
 *
 * @section csharp C# `[DllImport]` 参考
 * @code
 *   using System;
 *   using System.Runtime.InteropServices;
 *
 *   internal static class CblNative
 *   {
 *       private const string Dll = "CBLKernel";
 *
 *       [StructLayout(LayoutKind.Sequential)]
 *       internal struct CblCanonicalState
 *       {
 *           public long PositionX, PositionY, PositionZ;   // 1/4096 m
 *           public int Speed;                              // 1/65536 m/s
 *           public int YawRate;                            // 1/65536 rad/s
 *           public uint MassGram;                          // 1 g
 *           public uint Flags;
 *           public short DirectionX, DirectionY, DirectionZ; // Q0.15
 *           public short Reserved;
 *       }
 *
 *       [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
 *       internal static extern uint cbl_get_abi_version();
 *
 *       [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
 *       internal static extern uint cbl_get_struct_size(uint kind);
 *
 *       [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
 *       internal static extern ulong cbl_hash_state(ref CblCanonicalState state, ulong seed);
 *   }
 *
 *   // 启动期：Marshal.SizeOf<CblCanonicalState>() == cbl_get_struct_size(CBL_STRUCT_CANONICAL_STATE)
 * @endcode
 *
 * @note 本文件由 human 维护；改成员顺序/宽度即破坏 ABI，必须同时升 @ref CBL_ABI_VERSION_MAJOR。
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

/* ===== 导出宏与调用约定 ===== */

/*
 * CBL_API：符号导出宏。默认构建（静态库）展开为空；定义 CBL_ABI_SHARED 才启用动态导出。
 * Windows 用 __declspec，其它平台用默认可见性属性。
 */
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

/*
 * CBL_CALL：调用约定。默认 __cdecl（Windows）/ 平台默认（其它）；定义 CBL_ABI_STDCALL 可切 __stdcall。
 * 绑定侧必须与本地一致（C# 用 CallingConvention.Cdecl / StdCall）。
 */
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

/** ABI 主版本：不兼容变更（字段顺序/宽度/语义）。绑定与本库必须相同。 */
#define CBL_ABI_VERSION_MAJOR 0

/** ABI 次版本：只追加字段/函数（向后兼容）。绑定与本库可不同。 */
#define CBL_ABI_VERSION_MINOR 1

/** ABI 补丁号：文档/实现修订，不影响布局。 */
#define CBL_ABI_VERSION_PATCH 0

/** 把三段版本打包成 @ref cbl_get_abi_version 的返回值：@c (major << 16) | (minor << 8) | patch。 */
#define CBL_ABI_VERSION_ENCODE(major, minor, patch)                                                                    \
    ((((uint32_t)(major)) << 16) | (((uint32_t)(minor)) << 8) | ((uint32_t)(patch)))

/** 本头文件对应的打包版本值。 */
#define CBL_ABI_VERSION_CURRENT                                                                                        \
    CBL_ABI_VERSION_ENCODE(CBL_ABI_VERSION_MAJOR, CBL_ABI_VERSION_MINOR, CBL_ABI_VERSION_PATCH)

/* ===== 名字叫得出口的契约常量 ===== */

/** 默认容量快照的最大角色数。 */
#define CBL_DEFAULT_MAX_ACTORS 64U

/** 默认容量快照的接触池总大小。 */
#define CBL_DEFAULT_MAX_CONTACTS 512U

/** 单个角色的接触段容量上限（actor 内溢出保留最深的这么多条）。 */
#define CBL_MAX_CONTACTS_PER_ACTOR 32U

/** 单个角色参与支撑聚合的接触上限。 */
#define CBL_MAX_SUPPORT_CONTACTS 32U

/** 一次仲裁的候选授权上限。 */
#define CBL_MAX_ARBITRATION_CANDIDATES 32U

/** 支撑多边形顶点上限。 */
#define CBL_MAX_SUPPORT_POLYGON_VERTICES 8U

/** 快照 schema 版本（@ref CblCollisionSnapshot 的 SchemaVersion 必须等于它）。 */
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
 * @brief 所有 @c cbl_* 函数的返回码（只用返回值传递，无全局错误状态）。
 *
 * 除 @ref cbl_hash_state / @ref cbl_hash_snapshot（返回哈希值，空指针返回 0）与尺寸查询
 * （返回字节数，未知 kind 返回 0）外，其余函数一律返回本枚举。
 */
    typedef enum ECblStatus
    {
        ECblStatus_Ok = 0,                 /**< 成功。 */
        ECblStatus_NullArgument = 1,       /**< 必需的指针参数为空。 */
        ECblStatus_StructSizeMismatch = 2, /**< struct_size 小于本库期望的尺寸。 */
        ECblStatus_AbiVersionMismatch = 3, /**< 主版本与 @ref cbl_check_abi_version 的输入不一致。 */
        ECblStatus_CountOutOfRange = 4,    /**< 计数/下标超出契约上限。 */
        ECblStatus_BufferTooSmall = 5,     /**< 输出缓冲容量不足。 */
        ECblStatus_InvalidArgument = 6,    /**< 参数非法（内核校验拒绝）。 */
        ECblStatus_InternalError = 7       /**< 不应发生的内部状态。 */
    } ECblStatus;

    /* ===== 尺寸自检种类 ===== */

    /** @brief @ref cbl_get_struct_size 的类型编号；数值一经发布不再改动。 */
    typedef enum ECblStructKind
    {
        ECblStructKind_CanonicalState = 0,
        ECblStructKind_WorkingState = 1,
        ECblStructKind_VelocityVector = 2,
        ECblStructKind_ImpulseVector = 3,
        ECblStructKind_MediumResponse = 4,
        ECblStructKind_TickDelta = 5,
        ECblStructKind_StepInput = 6,
        ECblStructKind_StepResult = 7,
        ECblStructKind_ContactKey = 8,
        ECblStructKind_ContactHot = 9,
        ECblStructKind_ContactCold = 10,
        ECblStructKind_ActorContactIndex = 11,
        ECblStructKind_SnapshotCapacity = 12,
        ECblStructKind_CollisionSnapshot = 13,
        ECblStructKind_TractionBasis = 14,
        ECblStructKind_SupportFrame = 15,
        ECblStructKind_SupportPolicy = 16,
        ECblStructKind_SupportContext = 17,
        ECblStructKind_LocomotionTimeline = 18,
        ECblStructKind_AuthorityGrant = 19,
        ECblStructKind_ArbitrationReport = 20,
        ECblStructKind_BudgetPoint = 21,
        ECblStructKind_TractionAccount = 22,
        ECblStructKind_ContactBudget = 23,
        ECblStructKind_ContactBudgetConfig = 24,
        ECblStructKind_ThrustLimit = 25,
        ECblStructKind_ContactSolveConfig = 26,
        ECblStructKind_ContactWrench = 27,
        ECblStructKind_ContactLedger = 28,
        ECblStructKind_ContactSolveInput = 29,
        ECblStructKind_ContactSolveResult = 30,
        ECblStructKind_Count = 31 /**< 哨兵：不是合法 kind，@ref cbl_get_struct_size 对它返回 0。 */
    } ECblStructKind;

    /* ===== 值域常量（仅取值语义；结构体字段一律用固定宽度整数，绝不用 C enum 作字段类型） ===== */

    /** 探针角色，对应内核 @c EProbeRole。 */
    typedef enum ECblProbeRole
    {
        ECblProbeRole_Containment = 0,
        ECblProbeRole_ContactProbe = 1,
        ECblProbeRole_Both = 2
    } ECblProbeRole;

    /** 接触点语义分类，对应内核 @c EContactKind（门控位掩码按同序号取位）。 */
    typedef enum ECblContactKind
    {
        ECblContactKind_FootToe = 0,
        ECblContactKind_FootHeel = 1,
        ECblContactKind_Hand = 2,
        ECblContactKind_Knee = 3,
        ECblContactKind_Hip = 4,
        ECblContactKind_Tail = 5,
        ECblContactKind_Anchor = 6,
        ECblContactKind_Water = 7,
        ECblContactKind_Wall = 8,
        ECblContactKind_OneWay = 9
    } ECblContactKind;

    /** 表面标志位，对应内核 @c ESurfaceFlag（按位或）。 */
    typedef enum ECblSurfaceFlag
    {
        ECblSurfaceFlag_None = 0,
        ECblSurfaceFlag_OneWay = 1,
        ECblSurfaceFlag_Dynamic = 2,
        ECblSurfaceFlag_Slippery = 4,
        ECblSurfaceFlag_SupportCapable = 8
    } ECblSurfaceFlag;

    /** 支撑反作用形式，对应内核 @c ESupportReaction（@ref CblSupportPolicy::Reaction）。 */
    typedef enum ECblSupportReaction
    {
        ECblSupportReaction_None = 0,
        ECblSupportReaction_Impulse = 1
    } ECblSupportReaction;

    /** 支撑质量，对应内核 @c ESupportQuality（@ref CblSupportFrame::SupportQuality）。 */
    typedef enum ECblSupportQuality
    {
        ECblSupportQuality_Unsupported = 0,
        ECblSupportQuality_Dynamic = 1,
        ECblSupportQuality_Stable = 2,
        ECblSupportQuality_Marginal = 3
    } ECblSupportQuality;

    /** 支撑诊断位，对应内核 @c ESupportFlag（@ref CblSupportFrame::Flags）。 */
    typedef enum ECblSupportFlag
    {
        ECblSupportFlag_None = 0,
        ECblSupportFlag_ConeClamped = 1,
        ECblSupportFlag_Retained = 2,
        ECblSupportFlag_OneWayGated = 4,
        ECblSupportFlag_SlopeRejected = 8,
        ECblSupportFlag_DynamicSurface = 16,
        ECblSupportFlag_Slippery = 32,
        ECblSupportFlag_NotSupportCapable = 64,
        ECblSupportFlag_PolygonDegenerate = 128,
        ECblSupportFlag_HysteresisStepsClamped = 256,
        ECblSupportFlag_IdentityFriction = 512,
        ECblSupportFlag_MissingActorVelocity = 1024
    } ECblSupportFlag;

    /** 法向力分配模型，对应内核 @c EBudgetModel（@ref CblContactBudgetConfig::Model）。 */
    typedef enum ECblBudgetModel
    {
        ECblBudgetModel_StaticallyDeterminate = 0,
        ECblBudgetModel_LoadShare = 1
    } ECblBudgetModel;

    /** 预算诊断位，对应内核 @c EBudgetFlag（@ref CblContactBudget::Flags）。 */
    typedef enum ECblBudgetFlag
    {
        ECblBudgetFlag_None = 0,
        ECblBudgetFlag_IdentityFriction = 1,
        ECblBudgetFlag_MissingActorVelocity = 2,
        ECblBudgetFlag_OneWayGated = 4,
        ECblBudgetFlag_HysteresisDeferred = 8,
        ECblBudgetFlag_TractionOverBudget = 16,
        ECblBudgetFlag_InvalidModel = 32,
        ECblBudgetFlag_NoParticipants = 64,
        ECblBudgetFlag_NotSupportCapable = 128,
        ECblBudgetFlag_NormalRejected = 256
    } ECblBudgetFlag;

    /** 接触求解诊断位，对应内核 @c EContactSolveFlag（@ref CblContactLedger::Flags）。 */
    typedef enum ECblContactSolveFlag
    {
        ECblContactSolveFlag_None = 0,
        ECblContactSolveFlag_NoContacts = 1,
        ECblContactSolveFlag_NoParticipants = 2,
        ECblContactSolveFlag_FrictionSaturated = 4,
        ECblContactSolveFlag_ActuatorSaturated = 8,
        ECblContactSolveFlag_EnergyProjected = 16,
        ECblContactSolveFlag_GateClosed = 32,
        ECblContactSolveFlag_NoSupportFrame = 64,
        ECblContactSolveFlag_NonFiniteRejected = 128
    } ECblContactSolveFlag;

    /** 快照标志位，对应内核 @c ESnapshotFlag。 */
    typedef enum ECblSnapshotFlag
    {
        ECblSnapshotFlag_None = 0,
        ECblSnapshotFlag_Truncated = 1,
        ECblSnapshotFlag_HasStableIds = 2
    } ECblSnapshotFlag;

    /** 线/角动量与预算归属类别，对应内核 @c EOwnerKind。 */
    typedef enum ECblOwnerKind
    {
        ECblOwnerKind_None = 0,
        ECblOwnerKind_ActId = 1,
        ECblOwnerKind_Player = 2,
        ECblOwnerKind_AI = 3,
        ECblOwnerKind_External = 4
    } ECblOwnerKind;

    /** 动量合成模式，对应内核 @c EAccumulateMode。 */
    typedef enum ECblAccumulateMode
    {
        ECblAccumulateMode_Override = 0,
        ECblAccumulateMode_Additive = 1,
        ECblAccumulateMode_Set = 2,
        ECblAccumulateMode_Ignore = 3
    } ECblAccumulateMode;

    /** 预算归属，对应内核 @c EOwnerBudget。 */
    typedef enum ECblOwnerBudget
    {
        ECblOwnerBudget_Own = 0,
        ECblOwnerBudget_SharedAir = 1,
        ECblOwnerBudget_VMaxOnly = 2,
        ECblOwnerBudget_None = 3
    } ECblOwnerBudget;

    /** 门控模式，对应内核 @c EGateKind。 */
    typedef enum ECblGateKind
    {
        ECblGateKind_Respect = 0,
        ECblGateKind_Always = 1
    } ECblGateKind;

    /** 时间轴相位，对应内核 @c ETimelinePhase。 */
    typedef enum ECblTimelinePhase
    {
        ECblTimelinePhase_Windup = 0,
        ECblTimelinePhase_Impulse = 1,
        ECblTimelinePhase_Sustain = 2,
        ECblTimelinePhase_Recovery = 3
    } ECblTimelinePhase;

    /** 授权标志位，对应内核 @c EAuthorityFlag。 */
    typedef enum ECblAuthorityFlag
    {
        ECblAuthorityFlag_None = 0,
        ECblAuthorityFlag_HasTimeline = 1
    } ECblAuthorityFlag;

    /** 授权校验错误码，对应内核 @c EAuthorityError（@ref CblArbitrationReport::FirstError）。 */
    typedef enum ECblAuthorityError
    {
        ECblAuthorityError_None = 0,
        ECblAuthorityError_NullInput = 1,
        ECblAuthorityError_CountOverflow = 2,
        ECblAuthorityError_BufferTooSmall = 3,
        ECblAuthorityError_InvalidActId = 4,
        ECblAuthorityError_InvalidOwnerKind = 5,
        ECblAuthorityError_InvalidAccumulateMode = 6,
        ECblAuthorityError_InvalidGateKind = 7,
        ECblAuthorityError_InvalidContactGate = 8,
        ECblAuthorityError_InvalidPhaseMask = 9,
        ECblAuthorityError_InvalidBudget = 10,
        ECblAuthorityError_InvalidSpeedLimit = 11,
        ECblAuthorityError_InvalidTimeline = 12,
        ECblAuthorityError_InvalidContactKind = 13,
        ECblAuthorityError_InvalidTimelinePhase = 14,
        ECblAuthorityError_InvalidBudgetScope = 15,
        ECblAuthorityError_DuplicateActId = 16,
        ECblAuthorityError_DuplicateLinearOwner = 17,
        ECblAuthorityError_DuplicateAngularOwner = 18,
        ECblAuthorityError_DuplicateBudgetOwner = 19
    } ECblAuthorityError;

    /** 仲裁冲突位，对应内核 @c EAuthorityConflict。 */
    typedef enum ECblAuthorityConflict
    {
        ECblAuthorityConflict_None = 0,
        ECblAuthorityConflict_DuplicateActId = 1,
        ECblAuthorityConflict_DuplicateLinearOwner = 2,
        ECblAuthorityConflict_DuplicateAngularOwner = 4,
        ECblAuthorityConflict_DuplicateBudgetOwner = 8,
        ECblAuthorityConflict_RejectedInvalid = 16,
        ECblAuthorityConflict_ThrustCancelled = 32
    } ECblAuthorityConflict;

    /** 仲裁诊断位，对应内核 @c EAuthorityDiagnostic。 */
    typedef enum ECblAuthorityDiagnostic
    {
        ECblAuthorityDiagnostic_None = 0,
        ECblAuthorityDiagnostic_PriorityOutOfBand = 1
    } ECblAuthorityDiagnostic;

    /** 快照写入结果，对应内核 @c EContactPushResult。 */
    typedef enum ECblPushResult
    {
        ECblPushResult_Added = 0,       /**< 已插入，未截断。 */
        ECblPushResult_Replaced = 1,    /**< actor 段满，替换了段尾更浅的一条。 */
        ECblPushResult_Rejected = 2,    /**< actor 段满且新接触更浅，被丢弃。 */
        ECblPushResult_PoolFull = 3,    /**< 全局池满，确定性拒绝。 */
        ECblPushResult_InvalidActor = 4 /**< actor 下标越界，未写入。 */
    } ECblPushResult;

    /* ===== POD 镜像类型（与内核逐字段对应；无 struct_size） ===== */

    /** @brief 镜像 @c Cbl::Kernel::State::CanonicalState（48 字节）。 */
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
        int16_t Reserved;   /**< 显式保留字段：保证 48 字节无隐式填充。 */
    } CblCanonicalState;

    /** @brief 三分量向量，镜像 @c Cbl::Kernel::State::VelocityVector（单位 m/s）。 */
    typedef struct CblVelocityVector
    {
        double X;
        double Y;
        double Z;
    } CblVelocityVector;

    /** @brief 工位层状态，镜像 @c Cbl::Kernel::Numeric::WorkingState（96 字节）。 */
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

    /** @brief 冲量，镜像 @c Cbl::Kernel::Impulse::ImpulseVector（kg·m/s）。 */
    typedef struct CblImpulseVector
    {
        double X;
        double Y;
        double Z;
    } CblImpulseVector;

    /** @brief 介质参数，镜像 @c Cbl::Kernel::Impulse::MediumResponse。 */
    typedef struct CblMediumResponse
    {
        double Gravity;         /**< 重力加速度，m/s²，沿 -Z。 */
        double LinearDamping;   /**< 线性阻尼系数，1/s。 */
        double Density;         /**< 介质密度，kg/m³。 */
        double DragCoefficient; /**< 阻力系数。 */
        double Area;            /**< 迎风面积，m²。 */
    } CblMediumResponse;

    /** @brief 有理步长，镜像 @c Cbl::Kernel::Time::TickDelta（dt = Numerator / Denominator 秒）。 */
    typedef struct CblTickDelta
    {
        uint32_t Numerator;   /**< 分子，恒为正。 */
        uint32_t Denominator; /**< 分母，恒为正。 */
        uint32_t Reserved;    /**< 保留字段。 */
    } CblTickDelta;

    /** @brief 接触键，镜像 @c Cbl::Kernel::Contact::ContactKey。 */
    typedef struct CblContactKey
    {
        uint32_t ProbeIndex;  /**< 角色内探针序号。 */
        uint32_t PrimitiveId; /**< 宿主几何体稳定编号或量化位置回退值。 */
    } CblContactKey;

    /** @brief 热区接触，镜像 @c Cbl::Kernel::Contact::ContactHot（24 字节）。 */
    typedef struct CblContactHot
    {
        CblContactKey Key;   /**< 接触键。 */
        int16_t NormalX;     /**< 法线 X，Q0.15。 */
        int16_t NormalY;     /**< 法线 Y，Q0.15。 */
        int16_t NormalZ;     /**< 法线 Z，Q0.15。 */
        int16_t Reserved;    /**< 显式保留字段。 */
        int32_t Penetration; /**< 穿透深度，1/2^24 m。 */
        uint32_t Tau;        /**< 步内事件分数 τ，1/2^20。 */
    } CblContactHot;

    /** @brief 冷区接触，镜像 @c Cbl::Kernel::Contact::ContactCold（48 字节）。 */
    typedef struct CblContactCold
    {
        int64_t PointX;           /**< 接触点 X，1/2^24 m。 */
        int64_t PointY;           /**< 接触点 Y，1/2^24 m。 */
        int64_t PointZ;           /**< 接触点 Z，1/2^24 m。 */
        int32_t SurfaceVelocityX; /**< 表面速度 X，1/2^16 m/s。 */
        int32_t SurfaceVelocityY; /**< 表面速度 Y，1/2^16 m/s。 */
        int32_t SurfaceVelocityZ; /**< 表面速度 Z，1/2^16 m/s。 */
        uint16_t Material;        /**< 宿主材质编号。 */
        uint16_t Flags;           /**< 表面标志位，见 @ref ECblSurfaceFlag。 */
        int32_t NormalImpulse;    /**< 法线冲量，1/65536 kg·m/s（求解层写回）。 */
        int32_t Reserved;         /**< 显式保留字段。 */
    } CblContactCold;

    /** @brief 每 actor 接触索引，镜像 @c Cbl::Kernel::Contact::ActorContactIndex（16 字节）。 */
    typedef struct CblActorContactIndex
    {
        uint32_t FirstContact; /**< 段起点（热/冷池公共下标）。 */
        uint32_t ContactCount; /**< 段内接触数。 */
        uint32_t Flags;        /**< per-actor 标志位。 */
        uint32_t Reserved;     /**< 显式保留字段。 */
    } CblActorContactIndex;

    /** @brief 快照容量规格，镜像 @c Cbl::Kernel::Contact::SnapshotCapacity（8 字节）。 */
    typedef struct CblSnapshotCapacity
    {
        uint32_t MaxActors;   /**< 最大角色数，必须 ≥ 1。 */
        uint32_t MaxContacts; /**< 接触池总大小，必须 ≥ 1。 */
    } CblSnapshotCapacity;

    /** @brief 牵引基，镜像 @c Cbl::Kernel::Contact::TractionBasis（16 字节）。 */
    typedef struct CblTractionBasis
    {
        int32_t SumWeightRaw;         /**< sum(w_k)，Q0.15。 */
        int32_t SumFrictionWeightRaw; /**< sum(mu_k * w_k)，Q0.30。 */
        uint32_t ContactCount;        /**< 可牵引接触数。 */
        uint32_t ParticipantCount;    /**< 参与聚合的接触数。 */
    } CblTractionBasis;

    /** @brief 支撑帧，镜像 @c Cbl::Kernel::Contact::SupportFrame（160 字节）。 */
    typedef struct CblSupportFrame
    {
        int16_t NormalX;                                    /**< 聚合法线 X，Q0.15。 */
        int16_t NormalY;                                    /**< 聚合法线 Y，Q0.15。 */
        int16_t NormalZ;                                    /**< 聚合法线 Z，Q0.15。 */
        int16_t MaxSlopeCosRaw;                             /**< 坡度余弦，Q0.15。 */
        int32_t SumWeightRaw;                               /**< 参与权重之和。 */
        uint32_t ContactCount;                              /**< 参与聚合的接触数。 */
        uint32_t SupportContactCount;                       /**< 通过门控的可支撑接触数。 */
        uint32_t Flags;                                     /**< 诊断位，见 @ref ECblSupportFlag。 */
        int16_t TangentUX;                                  /**< 切基 U，Q0.15。 */
        int16_t TangentUY;                                  /**< 切基 U，Q0.15。 */
        int16_t TangentUZ;                                  /**< 切基 U，Q0.15。 */
        int16_t Reserved0;                                  /**< 显式保留字段。 */
        int16_t TangentVX;                                  /**< 切基 V，Q0.15。 */
        int16_t TangentVY;                                  /**< 切基 V，Q0.15。 */
        int16_t TangentVZ;                                  /**< 切基 V，Q0.15。 */
        int16_t Reserved1;                                  /**< 显式保留字段。 */
        int64_t OriginX;                                    /**< 多边形原点 X，1/2^24 m。 */
        int64_t OriginY;                                    /**< 多边形原点 Y，1/2^24 m。 */
        int64_t OriginZ;                                    /**< 多边形原点 Z，1/2^24 m。 */
        CblTractionBasis Traction;                          /**< 牵引基。 */
        int32_t PolygonU[CBL_MAX_SUPPORT_POLYGON_VERTICES]; /**< 顶点 U，1/2^24 m。 */
        int32_t PolygonV[CBL_MAX_SUPPORT_POLYGON_VERTICES]; /**< 顶点 V，1/2^24 m。 */
        int64_t PolygonAreaRaw;                             /**< 多边形面积，1/2^48 m²。 */
        uint8_t Grounded;                                   /**< 是否着地（0/1）。 */
        uint8_t SupportQuality;                             /**< 支撑质量，见 @ref ECblSupportQuality。 */
        uint8_t PolygonVertexCount;                         /**< 多边形顶点数。 */
        uint8_t Reaction;                                   /**< 反作用形式透传，见 @ref ECblSupportReaction。 */
        uint32_t Reserved3;                                 /**< 显式保留字段。 */
    } CblSupportFrame;

    /** @brief 支撑判定策略，镜像 @c Cbl::Kernel::Contact::SupportPolicy（24 字节）。 */
    typedef struct CblSupportPolicy
    {
        uint8_t Reaction;         /**< 反作用形式，见 @ref ECblSupportReaction。 */
        uint8_t Reserved0;        /**< 显式保留字段。 */
        int16_t MaxSlopeCosRaw;   /**< 可站立坡度最大余弦，Q0.15。 */
        uint32_t MaxStepHeight;   /**< 最大台阶高，1/2^24 m。 */
        int32_t SkinWidth;        /**< 皮肤厚度，1/2^24 m。 */
        uint32_t HysteresisSteps; /**< 去抖帧数。 */
        int32_t HysteresisDepth;  /**< 迟滞深度，1/2^24 m。 */
        int32_t MaxRecoverySpeed; /**< 去穿透速率上限，1/2^24 m/s。 */
    } CblSupportPolicy;

    /** @brief 支撑上下文，镜像 @c Cbl::Kernel::Contact::SupportContext（40 字节）。 */
    typedef struct CblSupportContext
    {
        int16_t UpX;                         /**< 参考 up 轴 X，Q0.15。 */
        int16_t UpY;                         /**< 参考 up 轴 Y，Q0.15。 */
        int16_t UpZ;                         /**< 参考 up 轴 Z，Q0.15。 */
        int16_t Reserved;                    /**< 显式保留字段。 */
        int32_t ActorVelocityX;              /**< 角色速度 X，1/2^16 m/s。 */
        int32_t ActorVelocityY;              /**< 角色速度 Y，1/2^16 m/s。 */
        int32_t ActorVelocityZ;              /**< 角色速度 Z，1/2^16 m/s。 */
        uint32_t MaterialFrictionCount;      /**< 材质摩擦表条目数。 */
        const uint16_t* MaterialFrictionRaw; /**< 材质摩擦表（Q0.15）；可空。 */
        uint8_t HasActorVelocity;            /**< 是否提供角色速度（0/1）。 */
        uint8_t Reserved2;                   /**< 显式保留字段。 */
        uint16_t Reserved3;                  /**< 显式保留字段。 */
        uint32_t Reserved4;                  /**< 显式保留字段。 */
    } CblSupportContext;

    /** @brief 前后摇时间轴，镜像 @c Cbl::Kernel::Authority::LocomotionTimeline（16 字节）。 */
    typedef struct CblLocomotionTimeline
    {
        uint32_t WindupRaw;   /**< 前摇，1/2^20 s。 */
        uint32_t ImpulseRaw;  /**< 冲量，1/2^20 s。 */
        uint32_t SustainRaw;  /**< 持续，1/2^20 s。 */
        uint32_t RecoveryRaw; /**< 后摇，1/2^20 s。 */
    } CblLocomotionTimeline;

    /** @brief 位移权威授权，镜像 @c Cbl::Kernel::Authority::AuthorityGrant（44 字节）。 */
    typedef struct CblAuthorityGrant
    {
        uint32_t ActId;                 /**< act 编号；0 为保留值。 */
        int32_t Priority;               /**< 优先级（降序排序第一键）。 */
        int32_t BudgetPRaw;             /**< 功率预算，1/1024 W。 */
        int32_t VMaxRaw;                /**< 速率上限，1/65536 m/s。 */
        CblLocomotionTimeline Timeline; /**< 前后摇时间轴。 */
        uint16_t GateMask;              /**< 接触门控位掩码。 */
        uint16_t Flags;                 /**< 标志位，见 @ref ECblAuthorityFlag。 */
        uint8_t LinearOwner;            /**< 线动量归属，见 @ref ECblOwnerKind。 */
        uint8_t AngularOwner;           /**< 角动量归属，见 @ref ECblOwnerKind。 */
        uint8_t GateKind;               /**< 门控模式，见 @ref ECblGateKind。 */
        uint8_t Accumulate;             /**< 合成模式，见 @ref ECblAccumulateMode。 */
        uint8_t BudgetScope;            /**< 预算归属，见 @ref ECblOwnerBudget。 */
        uint8_t PhaseMask;              /**< 相位门控位掩码。 */
        uint16_t Reserved;              /**< 显式保留字段。 */
    } CblAuthorityGrant;

    /** @brief 逐接触点预算条目，镜像 @c Cbl::Kernel::Contact::BudgetPoint（56 字节）。 */
    typedef struct CblBudgetPoint
    {
        CblContactKey Key;        /**< 接触键。 */
        int64_t PointX;           /**< 接触点 X，1/2^24 m。 */
        int64_t PointY;           /**< 接触点 Y，1/2^24 m。 */
        int64_t PointZ;           /**< 接触点 Z，1/2^24 m。 */
        int16_t NormalX;          /**< 法线 X，Q0.15。 */
        int16_t NormalY;          /**< 法线 Y，Q0.15。 */
        int16_t NormalZ;          /**< 法线 Z，Q0.15。 */
        uint16_t FrictionRaw;     /**< 摩擦系数 μ_k，Q0.15。 */
        uint8_t GateOpen;         /**< 是否参与分配（0/1）。 */
        uint8_t Retained;         /**< 是否迟滞保留（0/1）。 */
        uint16_t Reserved0;       /**< 显式保留字段。 */
        int32_t NormalForceRaw;   /**< 法向力 N_k，1/2^10 N。 */
        int32_t FrictionForceRaw; /**< 摩擦牵引 μ_k·N_k，1/2^10 N。 */
        int32_t Reserved1;        /**< 显式保留字段。 */
    } CblBudgetPoint;

    /** @brief 牵引消耗记账，镜像 @c Cbl::Kernel::Contact::TractionAccount（32 字节）。 */
    typedef struct CblTractionAccount
    {
        int32_t AvailableRaw;            /**< 可用牵引，1/2^10 N。 */
        int32_t ConsumedAccelerationRaw; /**< 主动加速消耗。 */
        int32_t ConsumedSlopeRaw;        /**< 顺坡重力分量消耗。 */
        int32_t ConsumedLateralRaw;      /**< 转向侧向力消耗。 */
        int32_t ConsumedMediumRaw;       /**< 介质阻力消耗。 */
        int32_t ConsumedTotalRaw;        /**< 四项之和。 */
        int32_t RemainingRaw;            /**< 可用 − 已消耗。 */
        uint32_t Flags;                  /**< 诊断位，见 @ref ECblBudgetFlag。 */
    } CblTractionAccount;

    /** @brief 接触预算，镜像 @c Cbl::Kernel::Contact::ContactBudget（1848 字节）。 */
    typedef struct CblContactBudget
    {
        uint32_t PointCount;                               /**< 列出的预算条目数。 */
        uint32_t ParticipantCount;                         /**< 参与发力的接触点数。 */
        int32_t TotalForceRaw;                             /**< N_total，1/2^10 N。 */
        int32_t TractionForceRaw;                          /**< F_traction，1/2^10 N。 */
        uint8_t Model;                                     /**< 分配模型，见 @ref ECblBudgetModel。 */
        uint8_t HasPrevious;                               /**< 是否提供了上一帧接触段（0/1）。 */
        uint16_t Reserved0;                                /**< 显式保留字段。 */
        uint32_t Flags;                                    /**< 诊断位，见 @ref ECblBudgetFlag。 */
        CblTractionAccount Traction;                       /**< 牵引记账。 */
        CblBudgetPoint Points[CBL_MAX_CONTACTS_PER_ACTOR]; /**< 逐点条目。 */
    } CblContactBudget;

    /** @brief 预算配置，镜像 @c Cbl::Kernel::Contact::ContactBudgetConfig（56 字节）。 */
    typedef struct CblContactBudgetConfig
    {
        uint8_t Model;                /**< 分配模型，见 @ref ECblBudgetModel。 */
        uint8_t Reserved0;            /**< 显式保留字段。 */
        uint16_t Reserved1;           /**< 显式保留字段。 */
        uint32_t Reserved2;           /**< 显式保留字段。 */
        double MassKilograms;         /**< 角色质量，kg。 */
        double Gravity;               /**< 重力加速度，m/s²。 */
        double RequestedAcceleration; /**< 请求加速度，m/s²。 */
        double SlopeSinTheta;         /**< 顺坡角正弦。 */
        double LateralAcceleration;   /**< 侧向加速度，m/s²。 */
        double MediumDragNewtons;     /**< 介质阻力，N。 */
    } CblContactBudgetConfig;

    /** @brief 执行器上限，镜像 @c Cbl::Kernel::Contact::ThrustLimit（16 字节）。 */
    typedef struct CblThrustLimit
    {
        uint32_t ProbeIndex;    /**< 探针序号。 */
        uint32_t Reserved0;     /**< 显式保留字段。 */
        double MaxForceNewtons; /**< 上限，N；≤ 0 表示不限。 */
    } CblThrustLimit;

    /** @brief 求解配置，镜像 @c Cbl::Kernel::Contact::ContactSolveConfig（112 字节）。 */
    typedef struct CblContactSolveConfig
    {
        CblContactBudgetConfig Budget; /**< 接触预算配置。 */
        double DeltaSeconds;           /**< 物理步长，s。 */
        double PowerBudgetWatts;       /**< 功率预算，W。 */
        double ComX;                   /**< 质心 X，m。 */
        double ComY;                   /**< 质心 Y，m。 */
        double ComZ;                   /**< 质心 Z，m。 */
        double DefaultMaxForceNewtons; /**< 默认执行器上限，N；≤ 0 表示不限。 */
        uint8_t ContactKind;           /**< 门控接触类别，见 @ref ECblContactKind。 */
        uint8_t Phase;                 /**< 门控相位，见 @ref ECblTimelinePhase。 */
        uint16_t Reserved0;            /**< 显式保留字段。 */
        uint32_t Reserved1;            /**< 显式保留字段。 */
    } CblContactSolveConfig;

    /** @brief 力旋量，镜像 @c Cbl::Kernel::Contact::ContactWrench（144 字节）。 */
    typedef struct CblContactWrench
    {
        CblImpulseVector J;        /**< 合力，kg·m/s。 */
        CblImpulseVector T;        /**< 合力矩，N·m。 */
        CblImpulseVector JActive;  /**< 主动通道合力。 */
        CblImpulseVector TActive;  /**< 主动通道力矩（恒为 0）。 */
        CblImpulseVector JPassive; /**< 被动通道合力。 */
        CblImpulseVector TPassive; /**< 被动通道力矩。 */
    } CblContactWrench;

    /** @brief 求解账本，镜像 @c Cbl::Kernel::Contact::ContactLedger（144 字节）。 */
    typedef struct CblContactLedger
    {
        CblImpulseVector TotalImpulse;   /**< JActive + JPassive。 */
        CblImpulseVector ActiveImpulse;  /**< 主动通道冲量。 */
        CblImpulseVector PassiveImpulse; /**< 被动通道冲量。 */
        CblImpulseVector TotalTorque;    /**< 总力矩。 */
        double ProjectedScale;           /**< 主动通道投影系数 α ∈ [0, 1]。 */
        double EnergyDeltaJoules;        /**< 主动通道投影前能量增量，J。 */
        double PassiveEnergyDeltaJoules; /**< 被动通道能量增量，J。 */
        uint32_t ContactCount;           /**< 接触点数。 */
        uint32_t AppliedCount;           /**< 实际产生非零被动冲量的点数。 */
        uint32_t FrictionSaturatedCount; /**< 摩擦锥饱和点数。 */
        uint32_t ActuatorSaturatedCount; /**< 执行器饱和点数。 */
        uint32_t Flags;                  /**< 诊断位，见 @ref ECblContactSolveFlag。 */
        uint32_t Reserved0;              /**< 显式保留字段。 */
    } CblContactLedger;

    /**
 * @brief 默认容量碰撞快照（64 actor / 512 接触），镜像
 *        @c Cbl::Kernel::Contact::CollisionSnapshotT<64, 512>（37,928 字节）。
 *
 * **无 struct_size**：快照尺寸由 @ref cbl_snapshot_bytes 与 @ref cbl_get_struct_size 给出，
 * 内部 @c SchemaVersion 负责内容模式校验。宿主用 @ref cbl_reset_snapshot 初始化。
 *
 * **零拷贝映射的前提**：本类型必须保持**标准布局、无指针、无虚函数**，字段顺序/宽度与内核镜像
 * 逐字段一致（由 @c core/src/capi/CblAbi.cpp 的 @c static_assert 冻结）。@c cbl_* 门面在两处直接
 * 按同地址重解释；为避免严格别名下的 UB，@c CBLKernel 在非 MSVC 上以 @c -fno-strict-aliasing 编译
 * （见 @c cmake/CBLHelpers.cmake 的 @c cbl_apply_kernel_settings）。
 */
    typedef struct CblCollisionSnapshot
    {
        uint64_t ContentHash;                                    /**< 内容哈希；由 @ref cbl_hash_snapshot 计算。 */
        uint64_t Tick;                                           /**< 对应的提交 tick。 */
        uint32_t SchemaVersion;                                  /**< 必须为 @ref CBL_SNAPSHOT_SCHEMA_VERSION。 */
        uint32_t ActorCount;                                     /**< 有效角色索引数。 */
        uint32_t Flags;                                          /**< 快照标志位，见 @ref ECblSnapshotFlag。 */
        uint32_t ContactCount;                                   /**< 已使用的接触数。 */
        uint64_t Reserved;                                       /**< 显式保留字段。 */
        CblActorContactIndex ActorIndex[CBL_DEFAULT_MAX_ACTORS]; /**< 每 actor 的接触段索引。 */
        CblContactHot HotPool[CBL_DEFAULT_MAX_CONTACTS];         /**< 热区连续池。 */
        CblContactCold ColdPool[CBL_DEFAULT_MAX_CONTACTS];       /**< 冷区连续池。 */
    } CblCollisionSnapshot;
    /* ===== 调用边界信封（首字段 struct_size；调用方填 sizeof） ===== */

    /** @brief 单个恒定物理步的输入，镜像 @c Cbl::Kernel::Impulse::StepInput（+ 头部 8 字节）。 */
    typedef struct CblStepInput
    {
        size_t struct_size;       /**< 必须为 @c sizeof(CblStepInput)。 */
        CblCanonicalState State;  /**< 规范化状态。 */
        CblWorkingState Working;  /**< 工位层与残差。 */
        CblTickDelta Delta;       /**< 本 tick 的有理步长。 */
        uint32_t Reserved0;       /**< 占内核 @c StepInput 对齐空洞（Delta 与 Impulse 之间）。 */
        CblImpulseVector Impulse; /**< 已仲裁汇总的冲量，kg·m/s。 */
        CblMediumResponse Medium; /**< 介质参数。 */
        double PowerBudgetWatts;  /**< 功率预算，W。 */
        uint64_t StepIndex;       /**< 物理步序号。 */
    } CblStepInput;

    /** @brief 单个恒定物理步的输出，镜像 @c Cbl::Kernel::Impulse::StepResult（+ 头部 8 字节）。 */
    typedef struct CblStepResult
    {
        size_t struct_size;                  /**< 必须为 @c sizeof(CblStepResult)。 */
        CblCanonicalState State;             /**< 更新后的规范化状态。 */
        CblWorkingState Working;             /**< 更新后的工位层。 */
        CblVelocityVector EffectiveVelocity; /**< 本步有效速度，m/s。 */
    } CblStepResult;

    /** @brief 接触求解输入，镜像 @c Cbl::Kernel::Contact::ContactSolveInput（+ 头部 8 字节）。 */
    typedef struct CblContactSolveInput
    {
        size_t struct_size;                           /**< 必须为 @c sizeof(CblContactSolveInput)。 */
        const CblCollisionSnapshot* Snapshot;         /**< 本 tick 快照；可空。 */
        const CblCollisionSnapshot* PreviousSnapshot; /**< 上一 tick 快照；可空。 */
        uint32_t ActorIndex;                          /**< 求解的 actor 下标。 */
        uint32_t PreviousActorIndex;                  /**< 上一 tick 的 actor 下标。 */
        const CblAuthorityGrant* Grants;              /**< 已仲裁授权列表；可空。 */
        uint32_t GrantCount;                          /**< 授权数量。 */
        uint32_t Reserved0;                           /**< 显式保留字段。 */
        const CblThrustLimit* Limits;                 /**< 执行器上限表；可空。 */
        uint32_t LimitCount;                          /**< 上限表条目数。 */
        uint8_t Reserved1;                            /**< 显式保留字段。 */
        uint8_t Reserved2;                            /**< 显式保留字段。 */
        uint16_t Reserved3;                           /**< 显式保留字段。 */
        CblSupportFrame Frame;                        /**< 支撑帧。 */
        CblSupportPolicy Support;                     /**< 支撑策略。 */
        CblSupportContext Context;                    /**< 支撑上下文。 */
        CblVelocityVector Velocity;                   /**< 角色速度，m/s。 */
        CblImpulseVector BaseImpulse;                 /**< 主动通道输入冲量，kg·m/s。 */
        CblContactSolveConfig Config;                 /**< 求解配置。 */
    } CblContactSolveInput;

    /** @brief 接触求解结果，镜像 @c Cbl::Kernel::Contact::ContactSolveResult（+ 头部 8 字节）。 */
    typedef struct CblContactSolveResult
    {
        size_t struct_size;        /**< 必须为 @c sizeof(CblContactSolveResult)。 */
        CblContactBudget Budget;   /**< 本次使用的接触预算。 */
        CblContactWrench Wrench;   /**< 力旋量。 */
        CblContactLedger Ledger;   /**< 求解账本。 */
        CblImpulseVector JActive;  /**< 主动通道冲量。 */
        CblImpulseVector JPassive; /**< 被动通道冲量。 */
        CblImpulseVector JInt;     /**< 交给积分器的总量。 */
    } CblContactSolveResult;

    /** @brief 仲裁报告，镜像 @c Cbl::Kernel::Authority::ArbitrationReport（+ 头部 8 字节）。 */
    typedef struct CblArbitrationReport
    {
        size_t struct_size;       /**< 必须为 @c sizeof(CblArbitrationReport)。 */
        size_t CandidateCount;    /**< 输入候选数。 */
        size_t AcceptedCount;     /**< 输出列表长度。 */
        size_t RejectedCount;     /**< 被剔除的候选数。 */
        size_t InputTouches;      /**< 输入数组被读取次数（单次遍历探针）。 */
        uint32_t ConflictFlags;   /**< 冲突位，见 @ref ECblAuthorityConflict。 */
        uint32_t DiagnosticFlags; /**< 诊断位，见 @ref ECblAuthorityDiagnostic。 */
        uint8_t FirstError;       /**< 首个校验错误，见 @ref ECblAuthorityError。 */
        uint8_t Reserved0[7];     /**< 显式保留字段：补齐内核报告的隐式尾填充。 */
    } CblArbitrationReport;

    /* ===== ABI 函数 ===== */

    /**
 * @brief 取本库的打包 ABI 版本（@ref CBL_ABI_VERSION_ENCODE 口径）。
 * @return @c (major << 16) | (minor << 8) | patch。
 */
    CBL_API uint32_t CBL_CALL cbl_get_abi_version(void);

    /**
 * @brief 兼容性判定：宿主版本与本库是否可协作。
 *
 * 判定规则：**主版本必须相同**；次版本与补丁号不参与拒绝（只追加的演进靠 struct_size 兜底）。
 *
 * @param in_host_abi_version 宿主编译期版本（@ref CBL_ABI_VERSION_CURRENT）。
 * @return @ref ECblStatus_Ok 或 @ref ECblStatus_AbiVersionMismatch。
 */
    CBL_API ECblStatus CBL_CALL cbl_check_abi_version(uint32_t in_host_abi_version);

    /**
 * @brief 按 @ref ECblStructKind 返回 ABI 类型的字节数，供绑定启动期自检。
 * @param in_kind 类型编号。
 * @return 字节数；未知 kind 返回 0。
 */
    CBL_API uint32_t CBL_CALL cbl_get_struct_size(uint32_t in_kind);

    /**
 * @brief 指定容量快照的字节数（与 @c sizeof(CollisionSnapshotT<A, C>) 一致）。
 * @param in_max_actors 最大角色数，必须 ≥ 1。
 * @param in_max_contacts 接触池大小，必须 ≥ 1。
 * @return 字节数；任一参数为 0 时返回 0。
 */
    CBL_API uint64_t CBL_CALL cbl_snapshot_bytes(uint32_t in_max_actors, uint32_t in_max_contacts);

    /**
 * @brief 默认容量快照（64/512）的字节数；等于 @c sizeof(CblCollisionSnapshot)。
 * @return 37,928。
 */
    CBL_API uint64_t CBL_CALL cbl_default_snapshot_bytes(void);

    /**
 * @brief 推进一个恒定物理步（含 §7.1 能量预算投影）。
 * @param in_input 输入；@c struct_size 必须为 @c sizeof(CblStepInput)。
 * @param out_result 输出；@c struct_size 必须为 @c sizeof(CblStepResult)。
 * @return 状态码。
 */
    CBL_API ECblStatus CBL_CALL cbl_step(const CblStepInput* in_input, CblStepResult* out_result);

    /**
 * @brief 推进一个恒定物理步，**不做**能量预算投影（冲量由调用方按通道投影）。
 * @param in_input 输入；@c struct_size 必须为 @c sizeof(CblStepInput)。
 * @param out_result 输出；@c struct_size 必须为 @c sizeof(CblStepResult)。
 * @return 状态码。
 */
    CBL_API ECblStatus CBL_CALL cbl_step_authorized(const CblStepInput* in_input, CblStepResult* out_result);

    /**
 * @brief 带接触的物理步：接触求解的两通道冲量交给不投影的 @c StepAuthorized。
 * @param in_step 原物理步输入。
 * @param in_solve 接触求解输入；快照为空或该 actor 无接触时退化为 @ref cbl_step 的等价路径。
 * @param out_result 输出。
 * @return 状态码。
 */
    CBL_API ECblStatus CBL_CALL cbl_step_with_contacts(const CblStepInput* in_step,
                                                       const CblContactSolveInput* in_solve,
                                                       CblStepResult* out_result);

    /**
 * @brief 求解接触冲量与力旋量（主动 / 被动两条通道）。
 * @param in_input 输入；@c struct_size 必须为 @c sizeof(CblContactSolveInput)。
 * @param out_result 输出；@c struct_size 必须为 @c sizeof(CblContactSolveResult)。
 * @return 状态码。
 */
    CBL_API ECblStatus CBL_CALL cbl_solve_contacts(const CblContactSolveInput* in_input,
                                                   CblContactSolveResult* out_result);

    /**
 * @brief 把一份接触列表（含上一帧）聚合为支撑帧。
 * @param in_current_hot 本帧热区段首；@p in_current_count 为 0 时可空。
 * @param in_current_cold 本帧冷区段首；与热区同索引配对。
 * @param in_current_count 本帧接触数，至多 @ref CBL_MAX_SUPPORT_CONTACTS。
 * @param in_previous_hot 上一帧热区段首；可空。
 * @param in_previous_cold 上一帧冷区段首；可空。
 * @param in_previous_count 上一帧接触数，至多 @ref CBL_MAX_SUPPORT_CONTACTS。
 * @param in_policy 支撑策略；不可空。
 * @param in_context 支撑上下文；可空（按中性上下文处理）。
 * @param out_frame 输出支撑帧；不可空。
 * @return 状态码。@c Grounded 在 @p out_frame 内。
 */
    CBL_API ECblStatus CBL_CALL cbl_aggregate_support(const CblContactHot* in_current_hot,
                                                      const CblContactCold* in_current_cold,
                                                      uint32_t in_current_count,
                                                      const CblContactHot* in_previous_hot,
                                                      const CblContactCold* in_previous_cold,
                                                      uint32_t in_previous_count,
                                                      const CblSupportPolicy* in_policy,
                                                      const CblSupportContext* in_context,
                                                      CblSupportFrame* out_frame);

    /**
 * @brief 按 §10.3 四条规则仲裁一批候选授权。
 * @param in_candidates 候选数组；@p in_count 为 0 时可空。
 * @param in_count 候选数量，至多 @ref CBL_MAX_ARBITRATION_CANDIDATES。
 * @param out_sorted 输出缓冲；@p in_count 为 0 时可空。
 * @param in_capacity 输出缓冲容量（元素个数）。
 * @param out_count 输出实际写出的授权数；不可空。
 * @return 状态码（@ref ECblStatus_InvalidArgument 对应内核的逐条校验拒绝；细节见 @ref cbl_arbitrate_ex）。
 */
    CBL_API ECblStatus CBL_CALL cbl_arbitrate(const CblAuthorityGrant* in_candidates,
                                              uint32_t in_count,
                                              CblAuthorityGrant* out_sorted,
                                              uint32_t in_capacity,
                                              uint32_t* out_count);

    /**
 * @brief 与 @ref cbl_arbitrate 相同，但额外回填内核仲裁报告（冲突位、剔除计数、首错）。
 * @param out_report 报告输出；@c struct_size 必须为 @c sizeof(CblArbitrationReport)。
 * @return 状态码。
 */
    CBL_API ECblStatus CBL_CALL cbl_arbitrate_ex(const CblAuthorityGrant* in_candidates,
                                                 uint32_t in_count,
                                                 CblAuthorityGrant* out_sorted,
                                                 uint32_t in_capacity,
                                                 uint32_t* out_count,
                                                 CblArbitrationReport* out_report);

    /**
 * @brief 计算规范化状态的稳定哈希（XXH64，显式字段序 + 小端）。
 * @param in_state 规范化状态；为空时返回 0。
 * @param in_seed 折叠种子。
 * @return 64 位哈希。
 */
    CBL_API uint64_t CBL_CALL cbl_hash_state(const CblCanonicalState* in_state, uint64_t in_seed);

    /**
 * @brief 计算快照的内容哈希（与写入顺序无关）。
 * @param in_snapshot 快照；为空时返回 0。
 * @param in_seed 折叠种子。
 * @return 64 位内容哈希。
 */
    CBL_API uint64_t CBL_CALL cbl_hash_snapshot(const CblCollisionSnapshot* in_snapshot, uint64_t in_seed);

    /**
 * @brief 把快照重置为可用的空快照（只清已用范围）。
 * @param in_out_snapshot 目标快照；不可空。
 * @return 状态码。
 */
    CBL_API ECblStatus CBL_CALL cbl_reset_snapshot(CblCollisionSnapshot* in_out_snapshot);

    /**
 * @brief 宿主写入一条接触（段增长、段内全序与两级溢出由内核负责）。
 * @param in_out_snapshot 目标快照；不可空。
 * @param in_actor_index 角色下标；越界返回 @ref ECblStatus_CountOutOfRange。
 * @param in_hot 热区接触；不可空。
 * @param in_cold 冷区接触；不可空。
 * @param out_push_result 写入结果，见 @ref ECblPushResult；不可空。
 * @return 状态码。
 */
    CBL_API ECblStatus CBL_CALL cbl_push_actor_contact(CblCollisionSnapshot* in_out_snapshot,
                                                       uint32_t in_actor_index,
                                                       const CblContactHot* in_hot,
                                                       const CblContactCold* in_cold,
                                                       ECblPushResult* out_push_result);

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
    X(cbl_reset_snapshot)                                                                                              \
    X(cbl_push_actor_contact)

#ifdef __cplusplus
}  // extern "C"
#endif
