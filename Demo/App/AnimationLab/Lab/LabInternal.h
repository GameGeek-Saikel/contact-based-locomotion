// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabInternal.h
 * @brief 动画 Lab 内部翻译单元之间的共享入口。
 *
 * 只允许 `Demo/App/AnimationLab` 下的实现文件包含。可视化主循环、探针与录制
 * 都走这里声明的同一个 `TickLab` 路径，避免各写一套仿真。
 */

#pragma once

#include <AnimationLab/Lab/LabState.h>

#include <array>
#include <cstdint>
#include <initializer_list>

namespace Cbl::Demo::AnimationLab
{
    /** @return 第一个存在的关节名；UAL 用 `Head`，部分导出工具用 `head`/`head_01`。 */
    [[nodiscard]] std::int32_t FindJointAny(const Anim::Skeleton& InSkeleton,
                                            std::initializer_list<const char*> InNames) noexcept;

    /** @return 当前播放器片段名；无效片段返回 `?`。 */
    [[nodiscard]] const char* CurrentClipName(const LabApp& InApp) noexcept;

    /** @return 朝目标点移动最多 InMaxDelta 米后的位置。 */
    [[nodiscard]] Math::Vec3 MoveTowards(const Math::Vec3& InCurrent,
                                         const Math::Vec3& InTarget,
                                         float InMaxDelta) noexcept;

    /** @return 朝目标角旋转最多 InMaxDelta 弧度后的角，走最短弧。 */
    [[nodiscard]] float ApproachAngle(float InCurrent, float InTarget, float InMaxDelta) noexcept;

    /** 水平圆 vs AABB 的 collide-and-slide；低台阶跳过。@return 本 tick 是否发生碰撞。 */
    [[nodiscard]] bool ResolveHorizontalCollisions(LabMoveState& InOutState,
                                                   const Scene::SceneCollision& InCollision,
                                                   const LabMoveConfig& InConfig) noexcept;

    /**
     * @brief 用本 tick 的实际水平位移更新 Blocked 状态。
     *
     * @param InWantsMove 本 tick 是否有移动输入。
     * @param InCollisionBlocked 本 tick 的水平解算是否真的撞到墙/障碍。没有碰撞时
     *        不论沿 wish 的位移投影多低都不能算 Blocked（平地换向的假阳性）。
     * @param InExpectedMeters 无阻挡时应完成的水平位移（指令/根位移）。
     * @param InActualMeters 碰撞与地面吸附后实际完成的水平位移。
     *
     * 只有真实碰撞存在时，实际位移连续 0.10 s 低于指令的 25% 才判定 Blocked；
     * 脱离时立即产生 BlockReleased 沿。
     */
    void UpdateMovementBlocked(LabMoveState& InOutState,
                               bool InWantsMove,
                               bool InCollisionBlocked,
                               float InExpectedMeters,
                               float InActualMeters,
                               float InDeltaSeconds) noexcept;

    /** @return 相机视线的水平偏航。 */
    [[nodiscard]] float ViewYawOf(const Scene::Camera& InCamera) noexcept;

    /** @return 按朝向误差分档后的移动转向速率（rad/s）。 */
    [[nodiscard]] float EvaluateMovingTurnRate(const LabMoveConfig& InConfig, float InErrorRad) noexcept;

    /** @return Run 的转向角速度：用目标转弯半径把速度换算成角速度，再做上下限。 */
    [[nodiscard]] float EvaluateRunTurnRate(const LabMoveConfig& InConfig, float InSpeedMps) noexcept;

    /**
     * @brief 腿部横向牵引允许的身体/控制帧转向角速度上限，单位 rad/s。
     *
     * @f$ \omega = a_{turn} / v @f$（@c TurnDirectionTractionMps2 ）。控制帧、身体与
     * 8 向方向层共用这条上限，转向时三者转速一致、速度方向也追得上，脚不会在两层
     * 之间被拧。（旧实现的 1 rad/s 下限在高速下高于接触预算，速度方向永远落后。）
     */
    [[nodiscard]] float LegTurnRateLimit(const LabMoveConfig& InConfig, float InSpeedMps, bool InCameraTurn) noexcept;

    /** 更新相机相对控制帧；相机快转时按配置冻结。 */
    void UpdateControlYaw(LabMoveState& InOutState,
                          const Scene::Camera& InCamera,
                          float InDeltaSeconds,
                          const LabMoveConfig& InConfig,
                          bool InMoving) noexcept;

    /** 把角色贴到脚下支撑面，并拦住不可行走的陡坡。 */
    void StickToGround(LabMoveState& InOutState,
                       const Scene::SceneCollision& InCollision,
                       const LabMoveConfig& InConfig,
                       const Math::Vec3& InPreviousPosition,
                       float InDeltaSeconds) noexcept;

    /**
     * @brief 输入采样 → 位移权威分派。
     *
     * 融合档（\c IsLabKernelActive）把期望速度交给内核并回写状态；纯动画档沿用
     * 输入积分 + 水平碰撞 + 地面吸附。两条路径的手感参数完全共用。
     */
    void StepMovement(LabApp& InOutApp,
                      const Scene::SceneCollision& InCollision,
                      const bool* InKeys,
                      float InDeltaSeconds,
                      const LabMoveConfig& InConfig) noexcept;

    /** 把出生点向下投射到地形表面。 */
    void SnapSpawnToGround(LabApp& InOutApp) noexcept;

    /** 从主资产解析 Idle 与 Run/Jog 片段。 */
    [[nodiscard]] LabAnimationSet BuildAnimationSet(const Asset::GltfAsset& InAsset) noexcept;

    // ===== 奔跑/冲刺步态 =====

    /**
     * @brief 修正 RM 数据库中的 Run/Jog/Sprint 速度，并把步态改回输入积分。
     *
     * UAL1_RM/UAL2_RM 的 Jog 根骨速度与原地步幅不一致；直接消费这条根位移会让
     * 步态滑步。Lab 在 --rm 下仍加载 RM 资产（Walk/Turn 继续消费根位移），但
     * Jog 片段按原地播放：帧速度为 0（one-shot）或 2.8 m/s（loop），位置由输入积分。
     *
     * 必须在 MotionRuntime::Initialize 之前调用。
     */
    void PrepareSprintDatabaseForRootMotion(Anim::MotionDatabase& InOutDatabase) noexcept;

    /**
     * @brief 把八向运动循环的落脚步相位对齐到片段起点（原地循环按帧循环旋转）。
     *
     * 运行时的 8 向混合按同一归一化相位采样所有方向片段；片段的落脚步不同步时，
     * 混合姿态里的脚位会错开（UAL 的后退 Jog 比前进晚 ~0.32 周期）。旋转发生在
     * DB 构建后、运行时初始化前，采样/主片段帧/根增量都随之自洽。
     */
    void NormalizeLocomotionPhase(Anim::MotionDatabase& InOutDatabase) noexcept;

    /** 从动画集与数据库解析 Run/Jog/Sprint 片段、时长和速度；加载后调用一次。 */
    void ResolveSprintProfile(LabApp& InOutApp) noexcept;

    /**
     * @brief 奔跑/冲刺输入沿与阶段切换：Shift/移动的按下、松开，以及收跑阶段的重新进入。
     *
     * 只改意图与阶段，不推进阶段时钟；Enter→Loop / Exit→None 由动画播放进度决定。
     */
    void UpdateSprintIntent(LabMoveState& InOutState,
                            const LabMoveConfig& InConfig,
                            bool InSprintHeld,
                            bool InWantsMove,
                            float InCurrentSpeedMps,
                            float InDeltaSeconds) noexcept;

    /** 按当前播放片段推进 Enter/Exit 阶段；Motion Matching 每 tick 调用一次。 */
    void AdvanceSprintPhaseFromAnimation(LabApp& InOutApp, float InDeltaSeconds) noexcept;

    /** @return 阶段应播放的片段；无对应片段返回 -1。 */
    [[nodiscard]] std::int32_t SprintClipForPhase(const LabSprintProfile& InProfile, LabSprintPhase InPhase) noexcept;

    /** 把奔跑/冲刺阶段的候选标签、one-shot 起点窗口与选择锁写入查询。 */
    void ApplySprintQueryTags(const LabSprintProfile& InProfile,
                              const LabSprintState& InState,
                              Anim::MotionQuery& InOutQuery) noexcept;

    /**
     * @brief 计算身体期望偏航。
     *
     * 奔跑/冲刺阶段以实际速度方向为准（低速时回落到 wish），保证前向步态的脚与
     * 位移一致；普通移动仍跟控制帧，站立跟视角。
     */
    [[nodiscard]] float ResolveDesiredYaw(const LabMoveState& InState, float InViewYaw) noexcept;

    /** @return 角色的模型矩阵（位置 + 偏航）。 */
    [[nodiscard]] Math::Mat4 MakeModelTransform(const LabMoveState& InState) noexcept;

    /** 绕 Y 轴旋转水平向量。 */
    [[nodiscard]] Math::Vec3 RotateY(const Math::Vec3& InValue, float InYaw) noexcept;

    /** 只扭 spine/neck/head，骨盆和脚不动。 */
    void ApplyUpperBodyTwist(Anim::Pose& InOutPose,
                             const std::array<std::int32_t, 5>& InJoints,
                             float InYawRadians) noexcept;

    /** @return 处于 Support 相、脚底最低的脚；没有返回 -1。 */
    [[nodiscard]] std::int32_t SelectPivotFoot(const LabApp& InApp, const Anim::Pose& InPose) noexcept;

    /** 站立 Turn 的单脚 pivot 软锁；只改显示姿态。 */
    void UpdatePivotLock(LabApp& InOutApp, Anim::Pose& InOutPose, bool InSelectedTurn, float InDeltaSeconds) noexcept;

    /** 双支撑副脚锚定；只改显示姿态，主脚仍由 MovementAuthority 约束。 */
    void UpdateSecondaryFootLock(LabApp& InOutApp, Anim::Pose& InOutPose, float InDeltaSeconds) noexcept;

    /**
     * @brief 移动相机转向的支撑脚 pivot 锁：身体绕支撑脚转，鞋底按住。
     *
     * 只改显示姿态；换脚时由 c FootAnchorLock 的交叉淡化处理。纯 WASD 换向时
     * 身体偏航速率为 0，不触发（8 向步态自己覆盖方向）。
     */
    void UpdateTurnPivotLock(LabApp& InOutApp, Anim::Pose& InOutPose, float InDeltaSeconds) noexcept;

    /** 控制帧/身体朝向与上身先导。 */
    void StepFacing(LabMoveState& InOutState,
                    const Scene::Camera& InCamera,
                    float InDeltaSeconds,
                    float InTurnRateRadPerSec,
                    bool InTurnClip,
                    bool InRootMotionTurn,
                    float InMovingLeadRad) noexcept;

    /** 预测器使用的地形查询回调。 */
    [[nodiscard]] Anim::TrajectoryGroundSample ProbeTrajectoryGround(const Anim::Vec3& InPosition,
                                                                     const void* InUserData) noexcept;

    /** 组装一次 Motion Matching 查询（支撑面、环境代理、前向轨迹）。 */
    void BuildMotionQuery(LabApp& InApp,
                          const Scene::SceneCollision& InCollision,
                          float InDeltaSeconds,
                          const LabMoveConfig& InConfig,
                          Anim::MotionQuery& OutQuery) noexcept;

    /** Motion Matching 的逐 tick 推进：面向、查询、运行时、脚部修正、姿态回写。 */
    void TickMotionMatching(LabApp& InOutApp,
                            const Scene::SceneCollision& InCollision,
                            const Scene::Camera& InCamera,
                            float InDeltaSeconds,
                            const LabMoveConfig& InConfig) noexcept;
}  // namespace Cbl::Demo::AnimationLab
