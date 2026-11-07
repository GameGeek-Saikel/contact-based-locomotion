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

    /** 水平圆 vs AABB 的 collide-and-slide；低台阶跳过。 */
    void ResolveHorizontalCollisions(LabMoveState& InOutState,
                                     const Scene::SceneCollision& InCollision,
                                     const LabMoveConfig& InConfig) noexcept;

    /** @return 相机视线的水平偏航。 */
    [[nodiscard]] float ViewYawOf(const Scene::Camera& InCamera) noexcept;

    /** @return 按朝向误差分档后的移动转向速率（rad/s）。 */
    [[nodiscard]] float EvaluateMovingTurnRate(const LabMoveConfig& InConfig, float InErrorRad) noexcept;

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

    /** 输入积分 + 水平碰撞 + 地面吸附。 */
    void StepMovement(LabMoveState& InOutState,
                      const Scene::SceneCollision& InCollision,
                      const bool* InKeys,
                      float InDeltaSeconds,
                      const LabMoveConfig& InConfig) noexcept;

    /** 把出生点向下投射到地形表面。 */
    void SnapSpawnToGround(LabApp& InOutApp) noexcept;

    /** 从主资产解析 Idle / 八向 Walk / Turn 片段。 */
    [[nodiscard]] LabAnimationSet BuildAnimationSet(const Asset::GltfAsset& InAsset) noexcept;

    /** 硬切换状态机的八向片段选择。 */
    [[nodiscard]] std::int32_t SelectWalkClip(const LabAnimationSet& InSet,
                                              const Math::Vec3& InVelocity,
                                              float InYaw) noexcept;

    /** 硬切片段并回到片段起点。 */
    void SetClipHard(LabApp& InOutApp, std::int32_t InClip) noexcept;

    /** 开始一次 Turn 片段播放；无效片段返回 false。 */
    [[nodiscard]] bool StartTurn(LabApp& InOutApp, std::int32_t InClip, float InDeltaYaw) noexcept;

    /** --no-mm 的硬切换状态机：Idle / 八向 Walk / Turn90 / Turn180。 */
    void StepAnimationState(LabApp& InOutApp, const Scene::Camera& InCamera, float InDeltaSeconds) noexcept;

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
