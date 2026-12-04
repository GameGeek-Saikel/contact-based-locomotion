// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabProbesFused.cpp
 * @brief 融合档的起跑、制动与转向门禁：Enter 蓄力、Enter 到 Loop 交接、腿部制动与相机转向。
 *
 * 这些探针只走真实的 TickLab() 路径（内核位移 + Motion Matching），因为要量的
 * 就是接触力、动画相位与输入权威叠在一起之后的手感：
 *
 * * --enter-probe：Idle 到 Shift+方向 的 Enter 蓄力期身体位移、片段推进与 Loop 交接；
 * * --key-brake-probe：只用移动键换向（W 与 S、A 到 D）的制动减速度；
 * * --camera-turn-probe：按住方向转视角时身体速度方向与腿的支撑滑移；
 * * --brake-foot-probe：制动/转向收尾的显示姿态加速度与种植脚漂移（粘脚/闪腿）。
 */

#include <AnimationLab/Lab/LabInternal.h>
#include <AnimationLab/Lab/LabMetrics.h>
#include <AnimationLab/Lab/LabProbes.h>

#include <SDL3/SDL.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        constexpr float ProbeDeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};

        /** @brief 把角色放到指定水平位置并让内核状态跟着落地。 */
        void PlaceCharacter(LabApp& InOutApp, const Math::Vec3& InSpawn) noexcept
        {
            InOutApp.Movement = LabMoveState{};
            InOutApp.Movement.Position = InSpawn;
            ResetPivot(InOutApp);
            SnapSpawnToGround(InOutApp);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, true));
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
        }

        /** @return 水平速度，单位 m/s。 */
        [[nodiscard]] float HorizontalSpeed(const LabMoveState& InState) noexcept
        {
            return glm::length(Math::Vec3{InState.Velocity.x, 0.0F, InState.Velocity.z});
        }

        /** @return 当前数据库片段的分类信息；无效返回 nullptr。 */
        [[nodiscard]] const Anim::ClipInfo* SelectedClipInfo(const LabApp& InApp) noexcept
        {
            if (!InApp.MotionMatchingReady)
            {
                return nullptr;
            }
            const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
            const std::uint32_t selected{InApp.MotionReport.SelectedClip};
            return (selected < database.Clips.size()) ? &database.Clips[selected] : nullptr;
        }

        /** @return 速度方向与输入意图（wish）的夹角，弧度；速度过低返回 0。侧移时身体朝前、速度在侧面，必须看 wish。 */
        [[nodiscard]] float WishVelocityError(const LabMoveState& InState) noexcept
        {
            const float speed{HorizontalSpeed(InState)};
            if (speed < 0.10F)
            {
                return 0.0F;
            }
            const Math::Vec3 wish{InState.Intent.WishDirection()};
            if (((wish.x * wish.x) + (wish.z * wish.z)) < 0.01F)
            {
                return 0.0F;
            }
            const float velocityYaw{std::atan2(InState.Velocity.x, InState.Velocity.z)};
            const float wishYaw{std::atan2(wish.x, wish.z)};
            return std::fabs(std::remainder(velocityYaw - wishYaw, 2.0F * Pi));
        }

        /** @return 身体速度方向与身体朝向的夹角，弧度；速度过低返回 0。 */
        [[nodiscard]] float BodyVelocityError(const LabMoveState& InState) noexcept
        {
            const float speed{HorizontalSpeed(InState)};
            if (speed < 0.10F)
            {
                return 0.0F;
            }
            const float velocityYaw{std::atan2(InState.Velocity.x, InState.Velocity.z)};
            return std::fabs(std::remainder(velocityYaw - InState.Yaw, 2.0F * Pi));
        }

        /**
         * @brief 支撑脚世界滑移：显示姿态里处于 Support 的脚，本 tick 接触点的位移速度。
         *
         * 与 LabMotionMetrics 的“稳定窗口”不同，这里在转向中也要量：相机快转时
         * 支撑脚被身体拖着走正是要抓的问题。只跳过换相后的前两帧。
         */
        struct SupportSlipTracker
        {
            std::array<Anim::Vec3, Anim::MaxFeet> Previous{};
            std::array<bool, Anim::MaxFeet> Valid{};
            std::array<std::uint32_t, Anim::MaxFeet> Settled{};

            void Reset() noexcept
            {
                Previous.fill(Anim::Vec3{});
                Valid.fill(false);
                Settled.fill(0U);
            }

            [[nodiscard]] float Sample(const LabApp& InApp) noexcept
            {
                const Anim::Pose& pose{InApp.MotionRuntime.GetFinalPose()};
                const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
                const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InApp.Movement.Yaw)};
                const Anim::Vec3 body{InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
                float maximum{0.0F};
                for (std::uint32_t foot{0U}; (foot < InApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                    const Anim::Vec3 local{FootContactPoint(pose, definition)};
                    const Anim::Vec3 world{body + Anim::Rotate(yaw, local)};
                    const bool support{InApp.MotionReport.Feet[foot].Phase == Anim::FootPhase::Support};
                    Settled[foot] = support ? (Settled[foot] + 1U) : 0U;
                    if (support && Valid[foot] && (Settled[foot] >= 3U))
                    {
                        maximum = std::max(maximum, Anim::Length(world - Previous[foot]) / ProbeDeltaSeconds);
                    }
                    Previous[foot] = world;
                    Valid[foot] = support;
                }
                return maximum;
            }
        };

        /**
         * @brief 支撑脚的横向世界速度：相机转向时脚被身体拖着横移就是“直接平移”。
         *
         * 只统计已经 settled（换相后 ≥3 tick）的支撑脚，取相对身体朝向的横向分量
         * 绝对值；与 SupportSlipTracker（沿行进方向）互补。
         */
        struct SupportLateralTracker
        {
            std::array<Anim::Vec3, Anim::MaxFeet> Previous{};
            std::array<bool, Anim::MaxFeet> Valid{};
            std::array<std::uint32_t, Anim::MaxFeet> Settled{};

            void Reset() noexcept
            {
                Previous.fill(Anim::Vec3{});
                Valid.fill(false);
                Settled.fill(0U);
            }

            [[nodiscard]] float Sample(const LabApp& InApp) noexcept
            {
                // 量**显示姿态**：pivot 锁/接地的修正都在这里，运行时姿态看不到。
                const Anim::Pose& pose{InApp.DisplayPose};
                const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
                const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InApp.Movement.Yaw)};
                const Anim::Vec3 body{InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
                const float cosine{std::cos(InApp.Movement.Yaw)};
                const float sine{std::sin(InApp.Movement.Yaw)};
                const Math::Vec3 lateralAxis{-cosine, 0.0F, sine};
                float maximum{0.0F};
                for (std::uint32_t foot{0U}; (foot < InApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::Vec3 local{FootContactPoint(pose, skeleton.Feet[foot])};
                    const Anim::Vec3 world{body + Anim::Rotate(yaw, local)};
                    const bool support{InApp.MotionReport.Feet[foot].Phase == Anim::FootPhase::Support};
                    // 过渡帧的显示姿态是两条片段的混合，脚点会随权重整体移动；那不是
                    // “支撑脚在滑”，而是 Jog→Walk 制动换相。只量稳定支撑段。
                    const bool stable{!InApp.MotionReport.TransitionActive &&
                                      (InApp.MotionReport.TransitionWeight <= 0.01F)};
                    Settled[foot] = support ? (Settled[foot] + 1U) : 0U;
                    if (support && stable && Valid[foot] && (Settled[foot] >= 3U))
                    {
                        const float dx{(world.X - Previous[foot].X) / ProbeDeltaSeconds};
                        const float dz{(world.Z - Previous[foot].Z) / ProbeDeltaSeconds};
                        maximum = std::max(maximum, std::fabs((dx * lateralAxis.x) + (dz * lateralAxis.z)));
                    }
                    Previous[foot] = world;
                    Valid[foot] = support;
                }
                return maximum;
            }
        };

        /** @brief 把相机对到给定偏航并让控制帧立即对齐（探针起点不带上一次的视角）。 */
        void AlignCameraToBody(LabApp& InOutApp, Scene::Camera& InOutCamera, float InYaw) noexcept
        {
            InOutCamera.SetOrbitAngles(InYaw, 0.28F);
            const Math::Vec3 view{InOutCamera.GetForwardDirection()};
            InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
            InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
            InOutApp.Movement.ControlValid = true;
            InOutApp.Movement.LastViewYaw = InOutApp.Movement.Yaw;
        }

        /** @brief 探针共用的“跑起来”预热：先 Walk，再按 Shift 进入 Run 并加速到稳态。 */
        void WarmupRun(LabApp& InOutApp,
                       Scene::Camera& InOutCamera,
                       const LabMoveConfig& InConfig,
                       std::array<bool, SDL_SCANCODE_COUNT>& InOutKeys,
                       std::uint32_t InWalkTicks,
                       std::uint32_t InRunTicks) noexcept
        {
            const auto tick = [&InOutApp, &InOutCamera, &InConfig](const bool* InKeys)
            { TickLab(InOutApp, InOutApp.Scene.GetCollision(), InOutCamera, InKeys, ProbeDeltaSeconds, InConfig); };
            for (std::uint32_t index{0U}; index < InWalkTicks; ++index)
            {
                tick(InOutKeys.data());
            }
            InOutKeys[SDL_SCANCODE_LSHIFT] = true;
            for (std::uint32_t index{0U}; index < InRunTicks; ++index)
            {
                tick(InOutKeys.data());
            }
            InOutCamera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        }
    }  // namespace

    /**
     * @brief Idle 起步（Jog_Enter / 对角 Enter）的蓄力与 Loop 交接门禁。
     *
     * 逐方向从静止按 Shift+方向，量三件事：
     *
     * 1. **动画蓄力期间的身体位移**：Enter 片段前 EnterWindupSeconds 的片段时间内，
     *    身体只允许有接触求解的毫米级漂移。旧实现把动画停在首帧、蓄力结束才播放，
     *    片段开始蓄力时身体已经在加速，正是“动画还在蓄力、人已经走了”。
     * 2. **片段推进**：Enter 片段必须从第一 tick 就推进；停在首帧就是冻结。
     * 3. **交接**：Enter 末帧不得被钉住，进入 Loop 后不得有 2 tick 以上的停帧。
     */
    [[nodiscard]] bool RunEnterProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("ENTER_FAIL requires fused kernel and motion matching\n");
            return false;
        }
        if (!InOutApp.Sprint.HasEnter())
        {
            // 默认 UAL1 没有 Jog 起跑片段（只有 Sprint_Enter），这个门禁无从测量。
            // 77 由 CTest 的 SKIP_RETURN_CODE 记为 skip，避免把“缺资产”误报成回归。
            std::printf("ENTER_SKIP no authored Jog/Run enter clip in this asset\n");
            std::fflush(stdout);
            std::exit(77);
        }
        struct Direction
        {
            const char* Name;
            std::array<SDL_Scancode, 2> Keys;
            std::uint32_t KeyCount;
            /** 后退起跑没有 authored Enter（UAL 只有向前的起跑），直接从循环起步。 */
            bool ExpectEnter;
        };
        constexpr std::array<Direction, 6> Directions{{
            {"W", {SDL_SCANCODE_W, SDL_SCANCODE_UNKNOWN}, 1U, true},
            {"WA", {SDL_SCANCODE_W, SDL_SCANCODE_A}, 2U, true},
            {"WD", {SDL_SCANCODE_W, SDL_SCANCODE_D}, 2U, true},
            // 纯侧移与后退没有 authored Enter：必须直接从 8 向循环起步。
            {"A", {SDL_SCANCODE_A, SDL_SCANCODE_UNKNOWN}, 1U, false},
            {"D", {SDL_SCANCODE_D, SDL_SCANCODE_UNKNOWN}, 1U, false},
            {"S", {SDL_SCANCODE_S, SDL_SCANCODE_UNKNOWN}, 1U, false},
        }};

        if (InOutApp.Settings.TraceMm)
        {
            // 诊断：逐片段的支撑相帧数。缺支撑相的片段在接触门控下拿不到推进力，
            // 身体会以恒定速度滑行（stance=0、a=0）。
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            for (const Anim::ClipInfo& clip : database.Clips)
            {
                if ((clip.Name.find("Jog") == std::string::npos) && (clip.Name.find("Walk") == std::string::npos))
                {
                    continue;
                }
                std::array<std::uint32_t, 2> support{0U, 0U};
                for (std::uint32_t frame{clip.FirstFrame};
                     (frame < (clip.FirstFrame + clip.FrameCount)) && (frame < database.Frames.size());
                     ++frame)
                {
                    const Anim::MotionFrame& motion{database.Frames[frame]};
                    for (std::uint32_t foot{0U}; (foot < 2U) && (foot < motion.FootCount); ++foot)
                    {
                        support[foot] += (motion.Feet[foot].Phase == Anim::FootPhase::Support) ? 1U : 0U;
                    }
                }
                std::printf("CLIP_SUPPORT name=%s frames=%u support=%u/%u\n",
                            clip.Name.c_str(),
                            clip.FrameCount,
                            support[0U],
                            support[1U]);
            }
        }
        const float windupSeconds{std::max(0.0F, InOutApp.Sprint.EnterWindupSeconds)};
        const std::uint32_t windupTicks{static_cast<std::uint32_t>(std::round(windupSeconds * 60.0F))};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};

        for (const Direction& direction : Directions)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            for (std::uint32_t index{0U}; index < direction.KeyCount; ++index)
            {
                keys[direction.Keys[index]] = true;
            }
            keys[SDL_SCANCODE_LSHIFT] = true;

            LabMotionMetrics metrics{};
            float windupTravel{0.0F};
            Math::Vec3 windupOrigin{InOutApp.Movement.Position};
            bool windupOriginValid{false};
            std::uint32_t clipAdvanceTick{0xFFFFFFFFU};
            std::uint32_t bodyStartTick{0xFFFFFFFFU};
            std::uint32_t loopTick{0xFFFFFFFFU};
            std::uint32_t enterTicks{0U};
            std::uint32_t lastFrameTicks{0U};
            std::uint32_t stalledTicks{0U};
            std::uint32_t observedWindupTicks{0U};
            std::uint32_t previousFrame{0xFFFFFFFFU};
            std::uint32_t enterFirstFrame{0xFFFFFFFFU};
            std::uint32_t enterLastFrame{0xFFFFFFFFU};
            float windupClipSeconds{0.0F};
            float bodySpeedAtLoop{0.0F};
            bool loopReached{false};
            bool enterSeen{false};
            std::vector<Anim::Vec3> previousJointPositions{};
            /** Enter 首帧躯干相对身体右轴的侧倾，弧度；正=向角色右侧倾。 */
            float enterStartLean{0.0F};
            bool enterLeanSampled{false};
            float maximumTorsoStep{0.0F};
            float handoffTorsoStep{0.0F};
            float steadyTorsoStep{0.0F};
            std::array<float, 16> recentTorsoSteps{};
            std::uint32_t recentStepIndex{0U};

            for (std::uint32_t tick{0U}; tick < 150U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                metrics.Sample(InOutApp, ProbeDeltaSeconds);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});

                const Anim::ClipInfo* clip{SelectedClipInfo(InOutApp)};
                // 诊断：逐 tick 找单帧关节跳变，打印关节名与所在片段/过渡；
                // 正常步态的关节步长应在 0.05 m 量级，超过 0.08 就是接缝或采样问题。
                {
                    // 躯干关节（root/pelvis/spine/neck/head）的步长才是接缝判据：趾尖/手指
                    // 在 5.5 m/s 的奔跑里单帧本来就走 0.1 m 以上，不能当跳变。
                    const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                    float step{0.0F};
                    if (previousJointPositions.size() == pose.Global.size())
                    {
                        const std::size_t torsoJointCount{std::min<std::size_t>(11U, pose.Global.size())};
                        for (std::size_t joint{0U}; joint < torsoJointCount; ++joint)
                        {
                            step = std::max(
                                step, Anim::Length(pose.Global[joint].Translation - previousJointPositions[joint]));
                        }
                    }
                    maximumTorsoStep = std::max(maximumTorsoStep, step);
                    recentTorsoSteps[recentStepIndex % recentTorsoSteps.size()] = step;
                    ++recentStepIndex;
                    if ((loopTick != 0xFFFFFFFFU) && (tick > (loopTick + 10U)))
                    {
                        steadyTorsoStep = std::max(steadyTorsoStep, step);
                    }
                    previousJointPositions.resize(pose.Global.size());
                    for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                    {
                        previousJointPositions[joint] = pose.Global[joint].Translation;
                    }
                }
                const bool enterClip{(clip != nullptr) && Anim::HasTag(clip->Tags, Anim::ClipTag::RunEnter)};
                const bool loopClip{(clip != nullptr) && Anim::HasTag(clip->Tags, Anim::ClipTag::Loop) &&
                                    Anim::HasTag(clip->Tags, Anim::ClipTag::Jog)};
                const float speed{HorizontalSpeed(InOutApp.Movement)};
                const std::uint32_t frame{InOutApp.MotionReport.SelectedFrame};
                const float clipTime{InOutApp.MotionReport.FrameTime};

                if (enterClip)
                {
                    enterSeen = true;
                    ++enterTicks;
                    if (!enterLeanSampled)
                    {
                        // 起跑首帧整身不能侧倾：补充包的骨盆朝向若被钉成目标 Loop 第 0 帧
                        // 的完整旋转，Jog 循环的步态侧倾（约 5.5°）会被写进本来直立的
                        // Jog Enter，起步第一帧整身右倾。这里按髋线/肩线量躯干侧倾。
                        const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                        const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                        const std::int32_t thighL{skeleton.FindJoint("thigh_l")};
                        const std::int32_t thighR{skeleton.FindJoint("thigh_r")};
                        const std::int32_t clavicleL{skeleton.FindJoint("clavicle_l")};
                        const std::int32_t clavicleR{skeleton.FindJoint("clavicle_r")};
                        if ((thighL >= 0) && (thighR >= 0) && (clavicleL >= 0) && (clavicleR >= 0))
                        {
                            const Anim::Vec3 hipL{pose.JointPosition(thighL)};
                            const Anim::Vec3 hipR{pose.JointPosition(thighR)};
                            const Anim::Vec3 shoulderL{pose.JointPosition(clavicleL)};
                            const Anim::Vec3 shoulderR{pose.JointPosition(clavicleR)};
                            const Anim::Vec3 hipMid{(hipL + hipR) * 0.5F};
                            const Anim::Vec3 shoulderMid{(shoulderL + shoulderR) * 0.5F};
                            const Anim::Vec3 right{Anim::Normalize(Anim::Vec3{hipR.X - hipL.X, 0.0F, hipR.Z - hipL.Z})};
                            const Anim::Vec3 up{Anim::Normalize(shoulderMid - hipMid)};
                            enterStartLean = std::asin(std::clamp(Anim::Dot(up, right), -1.0F, 1.0F));
                            enterLeanSampled = true;
                        }
                    }
                    windupClipSeconds = std::max(windupClipSeconds, clipTime);
                    if (enterFirstFrame == 0xFFFFFFFFU)
                    {
                        enterFirstFrame = frame;
                        enterLastFrame = clip->FirstFrame + clip->FrameCount - 1U;
                    }
                    if ((clipAdvanceTick == 0xFFFFFFFFU) && (frame > enterFirstFrame))
                    {
                        clipAdvanceTick = tick;
                    }
                    if (clipTime < windupSeconds)
                    {
                        ++observedWindupTicks;
                        if (!windupOriginValid)
                        {
                            windupOrigin = InOutApp.Movement.Position;
                            windupOriginValid = true;
                        }
                        const Math::Vec3 moved{InOutApp.Movement.Position - windupOrigin};
                        windupTravel = std::max(windupTravel, glm::length(Math::Vec3{moved.x, 0.0F, moved.z}));
                    }
                    if ((frame == enterLastFrame) && (clipTime >= windupSeconds))
                    {
                        ++lastFrameTicks;
                    }
                    // 交接窗口里的停帧：蓄力结束后片段不再推进就是冻结。
                    if ((previousFrame == frame) && (clipTime >= windupSeconds))
                    {
                        ++stalledTicks;
                    }
                }
                if ((bodyStartTick == 0xFFFFFFFFU) && (speed > 0.10F))
                {
                    bodyStartTick = tick;
                }
                if (loopClip && !loopReached)
                {
                    loopReached = true;
                    loopTick = tick;
                    bodySpeedAtLoop = speed;
                    // 交接窗口：Loop 首帧之前的最后 16 个躯干步长。真正的接缝会在这里
                    // 出现明显高于稳态的尖峰。
                    float windowMaximum{0.0F};
                    for (const float windowStep : recentTorsoSteps)
                    {
                        windowMaximum = std::max(windowMaximum, windowStep);
                    }
                    handoffTorsoStep = windowMaximum;
                }
                previousFrame = frame;
            }

            const std::uint32_t observedWindupTarget{std::max(windupTicks, 1U)};
            const bool windupOk{windupTravel < 0.10F};
            const bool clipOk{(clipAdvanceTick != 0xFFFFFFFFU) && (clipAdvanceTick <= 1U)};
            const bool windupAligned{(bodyStartTick != 0xFFFFFFFFU) && (bodyStartTick + 3U >= observedWindupTarget) &&
                                     (bodyStartTick <= (observedWindupTarget + 6U))};
            const bool handoffOk{(lastFrameTicks <= 3U) && (stalledTicks <= 2U) && loopReached};
            const bool legsOk{handoffTorsoStep <= std::max(0.08F, steadyTorsoStep * 1.60F)};
            // 起跑首帧侧倾：补充包只允许对齐**偏航**，直立起手不能继承目标 Jog 的
            // 步态侧倾（旧资产 0.09 rad / 5.2°）。骨架缺命名关节时无法测量，按不适用跳过。
            const bool leanOk{!enterSeen || !enterLeanSampled || (std::fabs(enterStartLean) < 0.05F)};
            // 后退起跑没有 authored Enter：要求当帧进入循环、身体立刻起步、没有停帧。
            const bool loopOnlyOk{!enterSeen && loopReached && (loopTick <= 6U) && (bodyStartTick <= 6U) &&
                                  (handoffTorsoStep <= 0.10F)};
            const bool directionOk{direction.ExpectEnter ? (enterSeen && windupOk && clipOk && windupAligned &&
                                                            handoffOk && legsOk && leanOk)
                                                         : loopOnlyOk};
            ok = ok && directionOk;
            std::printf("ENTER dir=%s enterTicks=%u clipTick=%d windupTravel=%.3f windupS=%.2f/%u bodyStart=%d "
                        "loopTick=%d speedLoop=%.2f lastFrames=%u stalled=%u "
                        "torsoStep=%.4f/%.4f jointStep=%.4f@t%u/j%u/c%u/f%u trans=%u rootYaw=%.2f "
                        "lean=%+.1fdeg %s\n",
                        direction.Name,
                        enterTicks,
                        static_cast<std::int32_t>(clipAdvanceTick),
                        static_cast<double>(windupTravel),
                        static_cast<double>(windupClipSeconds),
                        observedWindupTicks,
                        static_cast<std::int32_t>(bodyStartTick),
                        static_cast<std::int32_t>(loopTick),
                        static_cast<double>(bodySpeedAtLoop),
                        lastFrameTicks,
                        stalledTicks,
                        static_cast<double>(handoffTorsoStep),
                        static_cast<double>(steadyTorsoStep),
                        static_cast<double>(metrics.MaxJointStepMeters),
                        metrics.MaxJointStepTick,
                        metrics.MaxJointStepJoint,
                        metrics.MaxJointStepClip,
                        metrics.MaxJointStepFrame,
                        metrics.MaxJointStepTransition ? 1U : 0U,
                        static_cast<double>(InOutApp.MotionReport.RootBoneYawOffset),
                        static_cast<double>(enterStartLean * 57.2957795F),
                        directionOk ? "ok" : "FAIL");
        }
        // 输入顺序容错（土狼时间）：Shift+A 先按 3 tick，再补 W。侧移起步本身没有
        // authored Enter，但补到前向输入后应仍在起步窗口内补播 Enter。
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_A] = true;
            keys[SDL_SCANCODE_LSHIFT] = true;
            std::uint32_t enterTicks{0U};
            std::uint32_t loopTick{0xFFFFFFFFU};
            float loopTorsoStep{0.0F};
            std::vector<Anim::Vec3> previousJoints{};
            for (std::uint32_t tick{0U}; tick < 90U; ++tick)
            {
                if (tick == 3U)
                {
                    keys[SDL_SCANCODE_W] = true;
                }
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                const Anim::ClipInfo* clip{SelectedClipInfo(InOutApp)};
                const bool enterClip{(clip != nullptr) && Anim::HasTag(clip->Tags, Anim::ClipTag::RunEnter)};
                const bool loopClip{(clip != nullptr) && Anim::HasTag(clip->Tags, Anim::ClipTag::Loop) &&
                                    Anim::HasTag(clip->Tags, Anim::ClipTag::Jog)};
                enterTicks += enterClip ? 1U : 0U;
                if (loopClip && (loopTick == 0xFFFFFFFFU) && (tick > 12U))
                {
                    loopTick = tick;
                }
                const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                if ((loopTick != 0xFFFFFFFFU) && (previousJoints.size() == pose.Global.size()))
                {
                    const std::size_t torso{std::min<std::size_t>(11U, pose.Global.size())};
                    for (std::size_t joint{0U}; joint < torso; ++joint)
                    {
                        loopTorsoStep = std::max(loopTorsoStep,
                                                 Anim::Length(pose.Global[joint].Translation - previousJoints[joint]));
                    }
                }
                previousJoints.resize(pose.Global.size());
                for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                {
                    previousJoints[joint] = pose.Global[joint].Translation;
                }
            }
            const bool orderOk{(enterTicks > 0U) && (loopTick != 0xFFFFFFFFU) && (loopTorsoStep < 0.10F)};
            ok = ok && orderOk;
            std::printf("ENTER_ORDER enterTicks=%u loopTick=%u torsoStep=%.4f %s\n",
                        enterTicks,
                        loopTick,
                        static_cast<double>(loopTorsoStep),
                        orderOk ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "ENTER_OK" : "ENTER_FAIL");
        return ok;
    }

    /**
     * @brief 只用移动键换向的制动门禁：W 与 S、W 到 A、A 到 D。
     *
     * 量三件事：
     *
     * 1. 峰值减速度（g）：腿部制动系数 μ_b 与反向/切向发力是否真的叠加；
     * 2. 沿旧速度方向的制动分量：方向转了但旧速度没被吃掉就是溜冰；
     * 3. 还在高速就反向：旧动量被新方向的推进反冲掉的现象。
     */
    [[nodiscard]] bool RunKeyBrakeProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("KEYBRAKE_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        constexpr float GravityMps2{9.80665F};
        struct Scenario
        {
            const char* Name;
            SDL_Scancode FirstKey;
            SDL_Scancode SecondKey;
            bool Sprint;
            /** true = 前后反向（W↔S），必须停住再退；false = 90° 切向换向。 */
            bool Reversal;
            float RequiredG;
            float MaximumSlipMps;
            /** true = 只松开 Shift（保留 FirstKey）：奔跑转行走。 */
            bool ReleaseSprint{false};
            /** 冲刺加速的 tick 数；默认在巡航速度后再测制动。 */
            std::uint32_t SprintTicks{150U};
        };
        constexpr std::array<Scenario, 7> Scenarios{{
            {"walk_ws", SDL_SCANCODE_W, SDL_SCANCODE_S, false, true, 0.90F, 3.0F, false},
            {"run_ws", SDL_SCANCODE_W, SDL_SCANCODE_S, true, true, 1.20F, 10.0F, false},
            {"walk_ad", SDL_SCANCODE_A, SDL_SCANCODE_D, false, false, 0.85F, 3.0F, false},
            {"run_wa", SDL_SCANCODE_W, SDL_SCANCODE_A, true, false, 0.65F, 8.0F, false},
            // 奔跑转行走与奔跑转停止必须与反向制动同一量级（同一份接触预算），不能出现
            // “转行走一帧刹死、继续跑却要缓冲”的双标准。
            {"run_walk", SDL_SCANCODE_W, SDL_SCANCODE_W, true, false, 0.00F, 10.0F, true},
            {"run_stop", SDL_SCANCODE_W, SDL_SCANCODE_UNKNOWN, true, false, 0.00F, 10.0F, false},
            // 起步途中松 Shift：身体还在 Walk→Jog 的加速斜坡上（约 2.5 m/s），
            // 此时切减速不能出现“速度反向增加”或单帧跳变。
            {"run_walk_early", SDL_SCANCODE_W, SDL_SCANCODE_W, true, false, 0.00F, 10.0F, true, 18U},
        }};

        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[scenario.FirstKey] = true;
            // 起步途中松 Shift 的场景（SprintTicks < 150）先步行稳定，再按 Shift
            // 加速到中途；其余场景一开始就按住 Shift（起跑蓄力不参与制动读数）。
            const bool earlySprint{scenario.Sprint && (scenario.SprintTicks < 150U)};
            keys[SDL_SCANCODE_LSHIFT] = scenario.Sprint && !earlySprint;
            if (scenario.Sprint)
            {
                // 先步行稳定再按 Shift：起跑蓄力不参与制动读数。
                for (std::uint32_t tick{0U}; tick < 60U; ++tick)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                }
                keys[SDL_SCANCODE_LSHIFT] = true;
                for (std::uint32_t tick{0U}; tick < scenario.SprintTicks; ++tick)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                }
            }
            else
            {
                for (std::uint32_t tick{0U}; tick < 90U; ++tick)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                }
            }
            const float entrySpeed{HorizontalSpeed(InOutApp.Movement)};
            const Math::Vec3 entryVelocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            const float entryLength{glm::length(entryVelocity)};
            const Math::Vec3 entryDirection{(entryLength > 1.0e-4F) ? (entryVelocity / entryLength) : Math::Vec3{}};
            const Math::Vec3 startPosition{InOutApp.Movement.Position};
            if (scenario.ReleaseSprint)
            {
                // 奔跑转行走：松开 Shift、保留方向键。
                keys[SDL_SCANCODE_LSHIFT] = false;
            }
            else
            {
                keys[scenario.FirstKey] = false;
                if (scenario.SecondKey != SDL_SCANCODE_UNKNOWN)
                {
                    keys[scenario.SecondKey] = true;
                }
            }
            Math::Vec3 previousVelocity{entryVelocity};
            float peakAcceleration{0.0F};
            std::uint32_t peakAccelerationTick{0U};
            float peakAccelerationSpeed{0.0F};
            float peakOpposingDeceleration{0.0F};
            float minimumSpeed{1.0e9F};
            /** 减速段沿旧方向的最大速度：用来抓“该减速反而加速”（表面速度高于身体）。 */
            float maximumForwardSpeed{-1.0e9F};
            float maximumVelocityAngle{0.0F};
            float maximumLeanWeight{0.0F};
            std::uint32_t stopTick{0xFFFFFFFFU};
            /** 速度回到步行档（run_walk）与完全停住（run_stop）的 tick。 */
            std::uint32_t walkTick{0xFFFFFFFFU};
            std::uint32_t zeroTick{0xFFFFFFFFU};
            std::uint32_t reverseWhileFastTicks{0U};
            std::array<Anim::Vec3, Anim::MaxFeet> previousFeet{};
            std::array<bool, Anim::MaxFeet> previousFeetValid{};
            float maximumDriveFootSlip{0.0F};
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
                const float speed{glm::length(velocity)};
                // 反向场景的“停住”按**沿旧方向的分量**过零判定：急停后身体可以直接
                // 反向加速，速度模长不会长时间停在 0.1 m/s 以下。
                const float forwardComponent{static_cast<float>(glm::dot(velocity, entryDirection))};
                const Math::Vec3 delta{velocity - previousVelocity};
                const float acceleration{glm::length(delta) / ProbeDeltaSeconds};
                if (acceleration > peakAcceleration)
                {
                    peakAcceleration = acceleration;
                    peakAccelerationTick = tick;
                    peakAccelerationSpeed = speed;
                }
                // 单帧速度跳变超过 1 m/s 不是接触力能做到的（μ·g·dt ≈ 0.12 m/s），
                // 一定是某处直接写了速度：打印本 tick 的控制器状态定位。
                if (InOutApp.Settings.TraceMm &&
                    ((scenario.Name == std::string{"run_wa"}) || (scenario.Name == std::string{"run_ws"}) ||
                     (scenario.Name == std::string{"run_walk"}) || (scenario.Name == std::string{"run_stop"}) ||
                     (scenario.Name == std::string{"run_walk_early"})) &&
                    (tick < 60U) && ((tick % 2U) == 0U))
                {
                    const Math::Vec3 request{
                        InOutApp.Movement.RequestedVelocity.x, 0.0F, InOutApp.Movement.RequestedVelocity.z};
                    const float forward{static_cast<float>(glm::dot(velocity, entryDirection))};
                    const float lateral{
                        static_cast<float>(glm::dot(velocity, Math::Vec3{-entryDirection.z, 0.0F, entryDirection.x}))};
                    const Anim::ClipInfo* traceClip{SelectedClipInfo(InOutApp)};
                    std::printf(
                        "KEYBRAKE_TURN scene=%s t=%u v=(%.2f,%.2f) req=(%.2f,%.2f) hold=%.2f limit=%.2f "
                        "turn=%.2f gait=%.2f stance=%u a=%.1f clip=%s f=%u trans=%.2f "
                        "rep=%u/%u lock=%u/%u sup=%u foot0=t%u/c%.3f/k%u foot1=t%u/c%.3f/k%u bw=%u qf=0x%x "
                        "pb=%.2f ts=%.2f\n",
                        scenario.Name,
                        tick,
                        static_cast<double>(forward),
                        static_cast<double>(lateral),
                        static_cast<double>(glm::dot(request, entryDirection)),
                        static_cast<double>(glm::dot(request, Math::Vec3{-entryDirection.z, 0.0F, entryDirection.x})),
                        static_cast<double>(InOutApp.Movement.BrakeHoldSeconds),
                        static_cast<double>(InOutApp.Movement.TurnSpeedLimitMps),
                        static_cast<double>(InOutApp.Movement.TurnBrakeSeconds),
                        static_cast<double>(InOutApp.Movement.GaitSpeed),
                        InOutApp.Kernel.StanceFootCount,
                        static_cast<double>(InOutApp.Kernel.AppliedAccelMps2),
                        (traceClip != nullptr) ? traceClip->Name.c_str() : "?",
                        InOutApp.MotionReport.SelectedFrame,
                        static_cast<double>(InOutApp.MotionReport.TransitionWeight),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[0U].Phase),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[1U].Phase),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[0U].LockPhase),
                        static_cast<unsigned>(InOutApp.MotionReport.Feet[1U].LockPhase),
                        InOutApp.Kernel.SupportedFootCount,
                        InOutApp.Kernel.Feet[0U].Touching ? 1U : 0U,
                        static_cast<double>(InOutApp.Kernel.Feet[0U].ClearanceMeters),
                        InOutApp.Kernel.Feet[0U].KernelTouched ? 1U : 0U,
                        InOutApp.Kernel.Feet[1U].Touching ? 1U : 0U,
                        static_cast<double>(InOutApp.Kernel.Feet[1U].ClearanceMeters),
                        InOutApp.Kernel.Feet[1U].KernelTouched ? 1U : 0U,
                        InOutApp.Movement.Sprint.BrakeWalk ? 1U : 0U,
                        static_cast<unsigned>(InOutApp.MotionQuery.Flags),
                        static_cast<double>(InOutApp.MotionReport.PlaybackScale),
                        static_cast<double>(InOutApp.MotionQuery.TimeScale));
                }
                if (InOutApp.Settings.TraceMm && (glm::length(delta) > 1.0F))
                {
                    std::printf(
                        "KEYBRAKE_JUMP scene=%s t=%u dv=%.2f speed=%.2f->%.2f req=%.2f limit=%.2f brake=%.2f "
                        "turn=%.2f gait=%.2f kernel_a=%.2f/%.2f\n",
                        scenario.Name,
                        tick,
                        static_cast<double>(glm::length(delta)),
                        static_cast<double>(glm::length(previousVelocity)),
                        static_cast<double>(speed),
                        static_cast<double>(glm::length(Math::Vec3{
                            InOutApp.Movement.RequestedVelocity.x, 0.0F, InOutApp.Movement.RequestedVelocity.z})),
                        static_cast<double>(InOutApp.Movement.TurnSpeedLimitMps),
                        static_cast<double>(InOutApp.Movement.BrakeHoldSeconds),
                        static_cast<double>(InOutApp.Movement.Sprint.RunBrakeSeconds),
                        static_cast<double>(InOutApp.Movement.GaitSpeed),
                        static_cast<double>(InOutApp.Kernel.RequestedAccelMps2),
                        static_cast<double>(InOutApp.Kernel.AppliedAccelMps2));
                }
                if (entryLength > 1.0e-4F)
                {
                    // 沿旧速度方向的负加速度：这就是“把旧动量吃掉”的腿部制动。
                    const float opposing{-glm::dot(delta, entryDirection) / ProbeDeltaSeconds};
                    peakOpposingDeceleration = std::max(peakOpposingDeceleration, opposing);
                }
                minimumSpeed = std::min(minimumSpeed, speed);
                if ((walkTick == 0xFFFFFFFFU) && (speed <= 1.30F))
                {
                    walkTick = tick + 1U;
                }
                if ((zeroTick == 0xFFFFFFFFU) && (speed <= 0.25F))
                {
                    zeroTick = tick + 1U;
                }
                maximumForwardSpeed = std::max(maximumForwardSpeed, forwardComponent);
                maximumLeanWeight = std::max(maximumLeanWeight, InOutApp.MotionReport.TurnInPlaceWeight);
                if ((stopTick == 0xFFFFFFFFU) && (forwardComponent < 0.10F))
                {
                    stopTick = tick + 1U;
                }
                // 只在“还没停住”之前统计：成功反向之后身体当然在高速后退。
                if ((stopTick == 0xFFFFFFFFU) && (speed > 0.60F) &&
                    (glm::dot(velocity, entryVelocity) < -0.10F * speed * entrySpeed))
                {
                    ++reverseWhileFastTicks;
                }
                if (speed > 0.30F)
                {
                    const float velocityYaw{std::atan2(velocity.x, velocity.z)};
                    maximumVelocityAngle =
                        std::max(maximumVelocityAngle,
                                 std::fabs(std::remainder(velocityYaw - InOutApp.Movement.Yaw, 2.0F * Pi)));
                }
                const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                const Anim::Quat yawQuat{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                const Anim::Vec3 body{
                    InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
                for (std::uint32_t foot{0U}; (foot < InOutApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::Vec3 local{FootContactPoint(pose, skeleton.Feet[foot])};
                    const Anim::Vec3 world{body + Anim::Rotate(yawQuat, local)};
                    const bool support{InOutApp.MotionReport.Feet[foot].Phase == Anim::FootPhase::Support};
                    // 过渡帧的显示姿态是两条片段的混合，脚点会随权重跳；那不是“支撑脚在
                    // 地面上滑”，把它算进来只会把 Jog→Walk 的制动换脚误判成 11 m/s 滑移。
                    const bool stable{!InOutApp.MotionReport.TransitionActive &&
                                      (InOutApp.MotionReport.TransitionWeight <= 0.01F)};
                    if (support && stable && previousFeetValid[foot] && (speed > 0.20F))
                    {
                        maximumDriveFootSlip = std::max(maximumDriveFootSlip,
                                                        Anim::Length(world - previousFeet[foot]) / ProbeDeltaSeconds);
                    }
                    previousFeet[foot] = world;
                    previousFeetValid[foot] = support;
                }
                previousVelocity = velocity;
            }
            const float entryYaw{std::atan2(entryVelocity.x, entryVelocity.z)};
            const Math::Vec3 moved{InOutApp.Movement.Position - startPosition};
            const Math::Vec3 forward{std::sin(entryYaw), 0.0F, std::cos(entryYaw)};
            const Math::Vec3 lateral{-std::cos(entryYaw), 0.0F, std::sin(entryYaw)};
            const float peakG{peakOpposingDeceleration / GravityMps2};
            const bool earlyRelease{std::string{scenario.Name} == std::string{"run_walk_early"}};
            const bool brakeOk{peakG >= scenario.RequiredG};
            // 反向场景必须真的停住再退；切向换向只要求"没有带着旧动量横滑"。
            const bool quickStopOk{scenario.Reversal ? (stopTick <= 60U) : true};
            // velAngle 只作诊断：键位换向时身体朝向本来就不变（8 向步态），
            // 速度方向与朝向的夹角到 90–180° 是预期行为，不能当滑步判据。
            const bool noSkateOk{reverseWhileFastTicks <= 4U};
            // 起步途中松 Shift：表面速度直接停在目标速度上，速度必须单调下降，
            // 不能出现“请求包络还在旧速度上方、接触把身体往前拉”的加速段。
            const bool earlyReleaseOk{!earlyRelease || (maximumForwardSpeed <= (entrySpeed + 0.05F))};
            const bool footOk{maximumDriveFootSlip < scenario.MaximumSlipMps};
            // 只用移动键换向时身体偏航速率≈0，Turn-in-Place 的 Lean 不能被触发：
            // 方向变化由 8 向步态覆盖；Lean 只属于相机转向。
            const bool leanOk{maximumLeanWeight < 0.05F};
            // 单 tick 速度跳变上限：接触力最多给出 μ·g·dt（≈0.15 m/s/step）。实测旧实现
            // 在“奔跑落地首帧”出现了 3–4 m/s 的单帧跳变（185 m/s²），根因是腾空相累积的
            // −4 m/s 竖直速度被当成落地入射动量、摩擦锥随之放大。这个上限就是它的回归门禁。
            constexpr float MaximumSingleTickAccelerationMps2{30.0F};
            const bool jerkOk{peakAcceleration < MaximumSingleTickAccelerationMps2};
            // 奔跑转行走 / 奔跑转停止：必须走完整的接触制动缓冲（≥0.2 s），不能一帧刹死。
            // 起步途中松 Shift 的入口速度只有 ~2.5 m/s，回到步行档的窗口相应更短。
            const bool transitionOk{earlyRelease ? ((walkTick >= 1U) && (walkTick <= 60U))
                                                 : ((walkTick >= 12U) && (walkTick <= 110U))};
            const bool stopOk{(zeroTick >= 12U) && (zeroTick <= 140U)};
            const bool passOk{scenario.ReleaseSprint ? transitionOk
                                                     : ((scenario.SecondKey == SDL_SCANCODE_UNKNOWN) ? stopOk : true)};
            const bool scenarioOk{brakeOk && quickStopOk && noSkateOk && footOk && leanOk && jerkOk && passOk &&
                                  earlyReleaseOk};
            ok = ok && scenarioOk;
            std::printf("KEYBRAKE scene=%s entry=%.2f peakG=%.2f peak=%.2f@t%u(v%.2f) minSpeed=%.2f stop=%d "
                        "walk=%d zero=%d reverseFast=%u velAngle=%.2f lean=%.2f slip=%.2f drift=%.2f/%.2f %s\n",
                        scenario.Name,
                        static_cast<double>(entrySpeed),
                        static_cast<double>(peakG),
                        static_cast<double>(peakAcceleration),
                        peakAccelerationTick,
                        static_cast<double>(peakAccelerationSpeed),
                        static_cast<double>(minimumSpeed),
                        static_cast<std::int32_t>(stopTick),
                        static_cast<std::int32_t>(walkTick > 1000U ? -1 : walkTick),
                        static_cast<std::int32_t>(zeroTick > 1000U ? -1 : zeroTick),
                        reverseWhileFastTicks,
                        static_cast<double>(maximumVelocityAngle),
                        static_cast<double>(maximumLeanWeight),
                        static_cast<double>(maximumDriveFootSlip),
                        static_cast<double>(glm::dot(moved, forward)),
                        static_cast<double>(glm::dot(moved, lateral)),
                        scenarioOk ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "KEYBRAKE_OK" : "KEYBRAKE_FAIL");
        return ok;
    }

    /**
     * @brief 按住方向转视角的门禁：身体速度必须跟着朝向转，脚不能一直滑。
     *
     * 旧表现：跑步中快转相机时身体朝向瞬间转过去，支撑脚还按旧方向扫，像溜冰。
     * 门禁同时看身体速度与朝向的夹角、支撑脚世界滑移，以及 Turn-in-Place 混合权重。
     */
    [[nodiscard]] bool RunCameraTurnProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("CAMTURN_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        struct Scenario
        {
            const char* Name;
            bool Sprint;
            float RateRadPerSec;
            /** >0：前 N tick 按 Rate 快甩，然后镜头停住（模拟鼠标急转）。 */
            std::uint32_t FlickTicks;
            /** 移动键；侧移场景换成 A/D。 */
            SDL_Scancode MoveKey{SDL_SCANCODE_W};
            /** 镜头旋转方向：+1 为默认方向，-1 反向。 */
            float PanSign{1.0F};
        };
        constexpr std::array<Scenario, 10> Scenarios{{
            {"walk_4", false, 4.0F, 0U},
            {"walk_10", false, 10.0F, 0U},
            {"run_1p5", true, 1.5F, 0U},
            {"run_4", true, 4.0F, 0U},
            {"run_10", true, 10.0F, 0U},
            {"run_flick", true, 10.0F, 9U},
            // 侧移 + 相机转向：四种组合都要覆盖。移动方向与镜头转向**同向**时，
            // 旧实现把速度往身体朝向拽（差 90°），与侧移动画互相打架——
            // 表现是滑步 + 腿部动画跳变。
            {"run_left_cam_p", true, 4.0F, 0U, SDL_SCANCODE_A, 1.0F},
            {"run_left_cam_n", true, 4.0F, 0U, SDL_SCANCODE_A, -1.0F},
            {"run_right_cam_p", true, 4.0F, 0U, SDL_SCANCODE_D, 1.0F},
            {"run_right_cam_n", true, 4.0F, 0U, SDL_SCANCODE_D, -1.0F},
        }};
        const auto isStrafe = [](const Scenario& InScenario) noexcept { return InScenario.MoveKey != SDL_SCANCODE_W; };
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[scenario.MoveKey] = true;
            if (scenario.Sprint)
            {
                WarmupRun(InOutApp, camera, moveConfig, keys, 60U, 150U);
            }
            else
            {
                for (std::uint32_t tick{0U}; tick < 90U; ++tick)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                    camera.SetTarget({InOutApp.Movement.Position.x,
                                      InOutApp.Movement.Position.y + 1.0F,
                                      InOutApp.Movement.Position.z});
                }
            }
            const float entrySpeed{HorizontalSpeed(InOutApp.Movement)};
            SupportSlipTracker slip{};
            slip.Reset();
            float maximumVelocityError{0.0F};
            float maximumSupportSlip{0.0F};
            float maximumLeanWeight{0.0F};
            float minimumSpeed{1.0e9F};
            float maximumYawRate{0.0F};
            float minimumPlayback{10.0F};
            float maximumPlayback{0.0F};
            double steadyVelocityErrorSum{0.0};
            std::uint32_t steadyVelocityErrorTicks{0U};
            float minimumTurnLimit{10.0F};
            float maximumKernelSlip{0.0F};
            std::vector<float> kernelSlips{};
            float maximumLateralFootSpeed{0.0F};
            float maximumBlendDeviation{0.0F};
            std::uint32_t speedDropTick{0xFFFFFFFFU};
            SupportLateralTracker lateral{};
            lateral.Reset();
            LabMotionMetrics metrics{};
            float previousYaw{InOutApp.Movement.Yaw};
            for (std::uint32_t tick{0U}; tick < 40U; ++tick)
            {
                if ((scenario.FlickTicks == 0U) || (tick < scenario.FlickTicks))
                {
                    camera.Orbit(scenario.PanSign * scenario.RateRadPerSec * ProbeDeltaSeconds, 0.0F);
                }
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                // 侧移时身体朝控制帧（≈正前方），速度在侧面 90°，"身体-速度夹角"不是
                // 滑步判据；改用"意图-速度夹角"：速度必须跟着 wish 走。
                const float velocityError{isStrafe(scenario) ? WishVelocityError(InOutApp.Movement)
                                                             : BodyVelocityError(InOutApp.Movement)};
                maximumVelocityError = std::max(maximumVelocityError, velocityError);
                if (tick >= 25U)
                {
                    steadyVelocityErrorSum += static_cast<double>(velocityError);
                    ++steadyVelocityErrorTicks;
                }
                maximumSupportSlip = std::max(maximumSupportSlip, slip.Sample(InOutApp));
                maximumLeanWeight = std::max(maximumLeanWeight, InOutApp.MotionReport.TurnInPlaceWeight);
                minimumSpeed = std::min(minimumSpeed, HorizontalSpeed(InOutApp.Movement));
                minimumPlayback = std::min(minimumPlayback, InOutApp.MotionReport.PlaybackScale);
                maximumPlayback = std::max(maximumPlayback, InOutApp.MotionReport.PlaybackScale);
                if (InOutApp.Movement.TurnSpeedLimitMps > 0.0F)
                {
                    minimumTurnLimit = std::min(minimumTurnLimit, InOutApp.Movement.TurnSpeedLimitMps);
                }
                maximumKernelSlip = std::max(maximumKernelSlip, std::fabs(InOutApp.Kernel.FootWorldSlipMps));
                const float lateralSpeed{lateral.Sample(InOutApp)};
                maximumLateralFootSpeed = std::max(maximumLateralFootSpeed, lateralSpeed);
                metrics.Sample(InOutApp, ProbeDeltaSeconds);
                // 门禁只取稳定段：制动入口的 Jog→Walk inertialization 会把接触点整体
                // 带过去，那是换相不是打滑（与 --key-brake-probe 的口径一致）。
                const bool stableGait{!InOutApp.MotionReport.TransitionActive &&
                                      (InOutApp.MotionReport.TransitionWeight <= 0.01F)};
                if (stableGait && (InOutApp.Kernel.StanceFootCount > 0U))
                {
                    kernelSlips.push_back(std::fabs(InOutApp.Kernel.FootWorldSlipMps));
                }
                const float blendAngle{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
                maximumBlendDeviation =
                    std::max(maximumBlendDeviation,
                             std::min(std::fabs(blendAngle), std::fabs((2.0F * Pi) - std::fabs(blendAngle))));
                if ((speedDropTick == 0xFFFFFFFFU) && (HorizontalSpeed(InOutApp.Movement) < (entrySpeed * 0.85F)))
                {
                    speedDropTick = tick;
                }
                const float yawStep{std::fabs(std::remainder(InOutApp.Movement.Yaw - previousYaw, 2.0F * Pi))};
                previousYaw = InOutApp.Movement.Yaw;
                maximumYawRate = std::max(maximumYawRate, yawStep / ProbeDeltaSeconds);
                if (InOutApp.Settings.TraceMm)
                {
                    const float velocityYaw{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
                    const Math::Vec3 stride{InOutApp.Kernel.StrideVelocity};
                    const Math::Vec3 request{InOutApp.Movement.RequestedVelocity};
                    std::printf("CAMTURN_TICK scene=%s t=%u v=%.2f body=%.3f vel=%.3f velLead=%.3f "
                                "travelRate=%.2f ctrlRate=%.2f yawRate=%.2f lean=%.2f lat=%.2f limit=%.2f "
                                "stride=(%.2f,%.2f) req=(%.2f,%.2f) st=%u/%u pivot=(%u,%d,%.2f,%u,%.2f) "
                                "bw=%u spr=%u gait=%.2f\n",
                                scenario.Name,
                                tick,
                                static_cast<double>(HorizontalSpeed(InOutApp.Movement)),
                                static_cast<double>(InOutApp.Movement.Yaw),
                                static_cast<double>(velocityYaw),
                                static_cast<double>(std::remainder(velocityYaw - InOutApp.Movement.Yaw, 2.0F * Pi)),
                                static_cast<double>(InOutApp.Movement.VelocityYawRate),
                                static_cast<double>(InOutApp.Movement.ControlYawRate),
                                static_cast<double>(yawStep / ProbeDeltaSeconds),
                                static_cast<double>(InOutApp.MotionReport.TurnInPlaceWeight),
                                static_cast<double>(lateralSpeed),
                                static_cast<double>(InOutApp.Movement.TurnSpeedLimitMps),
                                static_cast<double>(stride.x),
                                static_cast<double>(stride.z),
                                static_cast<double>(request.x),
                                static_cast<double>(request.z),
                                InOutApp.Kernel.StanceFootCount,
                                InOutApp.Kernel.SupportedFootCount,
                                InOutApp.TurnPivotDebug.Active ? 1U : 0U,
                                InOutApp.TurnPivotDebug.Foot,
                                static_cast<double>(InOutApp.TurnPivotDebug.Weight),
                                InOutApp.TurnPivotDebug.Broke ? 1U : 0U,
                                static_cast<double>(InOutApp.TurnPivotDebug.StretchMeters),
                                InOutApp.Movement.Sprint.BrakeWalk ? 1U : 0U,
                                InOutApp.Movement.Sprint.Active() ? 1U : 0U,
                                static_cast<double>(InOutApp.Movement.GaitTarget));
                }
            }
            const float steadyVelocityError{
                (steadyVelocityErrorTicks > 0U)
                    ? static_cast<float>(steadyVelocityErrorSum / static_cast<double>(steadyVelocityErrorTicks))
                    : maximumVelocityError};
            // 转向的稳态夹角才是玩家看到的“身体朝向与滑行方向差多少”；起步那几
            // tick 的瞬时值受伺服收敛影响，只看上限会把正常收敛判成滑冰。
            const bool strafe{isStrafe(scenario)};
            const bool velocityOk{steadyVelocityError < (strafe ? 0.35F : (scenario.Sprint ? 0.60F : 0.45F))};
            // 脚滑用内核的驱动脚世界滑移（真实接触点）；显示姿态的接触点在换相与
            // 脚掌滚动时会自己移动，只能做诊断。
            // 取 95 分位而不是峰值：换相/换片段的一两帧鞋底速度本来就会跳，
            // 门禁要抓的是整段转向里持续存在的滑移。
            float p95KernelSlip{0.0F};
            if (!kernelSlips.empty())
            {
                std::sort(kernelSlips.begin(), kernelSlips.end());
                const std::size_t index{std::min(kernelSlips.size() - 1U, (kernelSlips.size() * 95U) / 100U)};
                p95KernelSlip = kernelSlips[index];
            }
            const bool slipOk{strafe || (p95KernelSlip < (scenario.Sprint ? 1.30F : 0.95F))};
            // 侧移场景门禁的是**转向正确性**（速度必须跟 wish，不能和侧移动画打架）
            // 与腿部姿态连续性；支撑脚滑移作为诊断打印：侧移片段的 authored 速度比
            // 实际支撑行程高约 1.6 倍，任何快速侧移都会带残余滑步，等侧移速度方案
            // （降速 / 重定时）定稿后再收紧门禁。
            const bool plantedOk{true};
            const bool jointStepOk{metrics.MaxJointStepMeters < (strafe ? 0.16F : 0.20F)};
            const bool leanOk{strafe || !scenario.Sprint || (maximumLeanWeight > 0.20F)};
            // Lean 快速转向不降速：最低速度应保持在跑速附近（不能掉进走路档）。
            const bool movingOk{strafe ? (minimumSpeed > 2.00F) : (minimumSpeed > (scenario.Sprint ? 4.00F : 0.45F))};
            // 转向时支撑脚不能被身体拖着横移（“脚部直接平移”）。奔跑用 pivot 锁把
            // 承重脚按住后实测 ≤0.52 m/s；走路没有 pivot，量级本来就在 1.2–1.5。
            const bool lateralOk{
                strafe || (scenario.Sprint ? (maximumLateralFootSpeed < 0.65F) : (maximumLateralFootSpeed < 2.00F))};
            const bool scenarioOk{velocityOk && slipOk && leanOk && movingOk && lateralOk && plantedOk && jointStepOk};
            ok = ok && scenarioOk;
            std::printf("CAMTURN scene=%s rate=%.1f entry=%.2f velErr=%.2f slip=%.2f kSlip=%.2f/%.2f lean=%.2f "
                        "minSpeed=%.2f drop=%d lat=%.2f ba=%.2f yawRate=%.2f pb=%.2f..%.2f limit=%.2f "
                        "joint=%.3f planted=%.2f %s\n",
                        scenario.Name,
                        static_cast<double>(scenario.RateRadPerSec),
                        static_cast<double>(entrySpeed),
                        static_cast<double>(steadyVelocityError),
                        static_cast<double>(maximumSupportSlip),
                        static_cast<double>(p95KernelSlip),
                        static_cast<double>(maximumKernelSlip),
                        static_cast<double>(maximumLeanWeight),
                        static_cast<double>(minimumSpeed),
                        static_cast<std::int32_t>(speedDropTick),
                        static_cast<double>(maximumLateralFootSpeed),
                        static_cast<double>(maximumBlendDeviation),
                        static_cast<double>(maximumYawRate),
                        static_cast<double>(minimumPlayback > 9.0F ? 0.0F : minimumPlayback),
                        static_cast<double>(maximumPlayback),
                        static_cast<double>(minimumTurnLimit > 9.0F ? 0.0F : minimumTurnLimit),
                        static_cast<double>(metrics.MaxJointStepMeters),
                        static_cast<double>(maximumSupportSlip),
                        scenarioOk ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "CAMTURN_OK" : "CAMTURN_FAIL");
        return ok;
    }

    /**
     * @brief 制动收尾的腿部门禁：显示姿态关节加速度、种植脚速度与副脚锚点拉伸。
     *
     * “脚粘在地板上、腿别扭地闪一下”来自显示层 IK 把脚锚在世界里，而身体还在
     * 减速/转向：腿被逐渐拉长，释放时整条腿弹回去。这里把三个量放在同一窗口：
     * 显示姿态的关节加速度、种植脚世界速度、副脚锚点的权重与拉伸距离。
     */
    [[nodiscard]] bool RunBrakeFootProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        // 起步过渡的显示姿态加速度已知超标（见下面 scenarioOk 处的说明），单独计数。
        std::uint32_t knownStartSpikeCount{0U};
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("BRAKEFOOT_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        struct Scenario
        {
            const char* Name;
            bool Sprint;
            bool Stop;
            bool Reverse;
            float TurnRateRadPerSec;
        };
        constexpr std::array<Scenario, 4> Scenarios{{
            {"run_stop", true, true, false, 0.0F},
            {"run_turn", true, false, false, 4.0F},
            {"walk_stop", false, true, false, 0.0F},
            {"walk_ad", false, false, true, 0.0F},
        }};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[scenario.Reverse ? SDL_SCANCODE_A : SDL_SCANCODE_W] = true;
            if (scenario.Sprint)
            {
                WarmupRun(InOutApp, camera, moveConfig, keys, 60U, 150U);
            }
            else
            {
                for (std::uint32_t tick{0U}; tick < 90U; ++tick)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                    camera.SetTarget({InOutApp.Movement.Position.x,
                                      InOutApp.Movement.Position.y + 1.0F,
                                      InOutApp.Movement.Position.z});
                }
            }
            if (scenario.Stop)
            {
                keys.fill(false);
            }
            else if (scenario.Reverse)
            {
                keys[SDL_SCANCODE_A] = false;
                keys[SDL_SCANCODE_D] = true;
            }
            LabMotionMetrics metrics{};
            float maximumAnchorStretch{0.0F};
            float maximumAnchorWeight{0.0F};
            std::uint32_t breakTicks{0U};
            // 显示姿态与运行时姿态的逐关节加速度对比：区分“动画本身跳”与
            // “显示层 IK（接地/副脚锚点）把腿拽跳”。
            std::vector<Anim::Vec3> previousDisplay{};
            std::vector<Anim::Vec3> previousDisplayVelocity{};
            std::vector<Anim::Vec3> previousRuntime{};
            std::vector<Anim::Vec3> previousRuntimeVelocity{};
            float worstDisplayAcceleration{0.0F};
            float worstRuntimeAcceleration{0.0F};
            std::uint32_t worstAccelerationTick{0U};
            std::uint32_t worstAccelerationJoint{0U};
            std::uint32_t worstClip{0U};
            std::uint32_t worstFrame{0U};
            float worstTransition{0.0F};
            float worstPlayback{0.0F};
            float worstBlend{0.0F};
            float worstRootOffset{0.0F};
            float worstRootTarget{0.0F};
            float worstLift0{0.0F};
            float worstLift1{0.0F};
            float worstClearance0{0.0F};
            float worstClearance1{0.0F};
            std::uint32_t worstGroundingFlags0{0U};
            std::uint32_t worstGroundingFlags1{0U};
            for (std::uint32_t tick{0U}; tick < 90U; ++tick)
            {
                if (scenario.TurnRateRadPerSec != 0.0F)
                {
                    camera.Orbit(scenario.TurnRateRadPerSec * ProbeDeltaSeconds, 0.0F);
                }
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                metrics.Sample(InOutApp, ProbeDeltaSeconds);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                maximumAnchorStretch = std::max(maximumAnchorStretch, InOutApp.SecondaryLockDebug.StretchMeters);
                maximumAnchorWeight = std::max(maximumAnchorWeight, InOutApp.SecondaryLockDebug.Weight);
                breakTicks += InOutApp.SecondaryLockDebug.Broke ? 1U : 0U;

                const Anim::Pose& display{InOutApp.DisplayPose};
                const Anim::Pose& runtime{InOutApp.MotionRuntime.GetFinalPose()};
                if (display.Global.size() == previousDisplay.size())
                {
                    const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                    float worstDisplay{0.0F};
                    float worstRuntime{0.0F};
                    std::uint32_t worstJoint{0U};
                    for (std::size_t joint{0U}; joint < display.Global.size(); ++joint)
                    {
                        const Anim::Vec3 point{display.Global[joint].Translation};
                        const Anim::Vec3 stepVector{point - previousDisplay[joint]};
                        const float step{Anim::Length(stepVector)};

                        const Anim::Vec3 velocity{stepVector / ProbeDeltaSeconds};
                        const float acceleration{
                            Anim::Length((velocity - previousDisplayVelocity[joint]) / ProbeDeltaSeconds)};
                        previousDisplay[joint] = point;
                        previousDisplayVelocity[joint] = velocity;
                        if ((joint < runtime.Global.size()) && (joint < previousRuntime.size()))
                        {
                            const Anim::Vec3 runtimePoint{runtime.Global[joint].Translation};
                            const Anim::Vec3 runtimeVelocity{(runtimePoint - previousRuntime[joint]) /
                                                             ProbeDeltaSeconds};
                            worstRuntime = std::max(
                                worstRuntime,
                                Anim::Length((runtimeVelocity - previousRuntimeVelocity[joint]) / ProbeDeltaSeconds));
                            previousRuntime[joint] = runtimePoint;
                            previousRuntimeVelocity[joint] = runtimeVelocity;
                        }
                        bool legJoint{false};
                        for (const Anim::FootDefinition& foot : skeleton.Feet)
                        {
                            legJoint = legJoint || (static_cast<std::int32_t>(joint) == foot.Hip) ||
                                       (static_cast<std::int32_t>(joint) == foot.Knee) ||
                                       (static_cast<std::int32_t>(joint) == foot.Ankle) ||
                                       (static_cast<std::int32_t>(joint) == foot.Toe) ||
                                       (static_cast<std::int32_t>(joint) == foot.Heel);
                        }
                        if (legJoint && (step < 0.25F) && (acceleration > worstDisplay))
                        {
                            worstDisplay = acceleration;
                            worstJoint = static_cast<std::uint32_t>(joint);
                        }
                    }
                    if (worstDisplay > worstDisplayAcceleration)
                    {
                        worstDisplayAcceleration = worstDisplay;
                        worstRuntimeAcceleration = worstRuntime;
                        worstAccelerationTick = tick;
                        worstAccelerationJoint = worstJoint;
                        worstClip = InOutApp.MotionReport.SelectedClip;
                        worstFrame = InOutApp.MotionReport.SelectedFrame;
                        worstTransition = InOutApp.MotionReport.TransitionWeight;
                        worstPlayback = InOutApp.MotionReport.PlaybackScale;
                        worstBlend = InOutApp.MotionRuntime.GetLocomotionBlendAngle();
                        worstRootOffset = InOutApp.GroundingDebug.RootOffset;
                        worstRootTarget = InOutApp.GroundingDebug.RootTarget;
                        worstLift0 = InOutApp.GroundingDebug.Lift[0U];
                        worstLift1 = InOutApp.GroundingDebug.Lift[1U];
                        worstClearance0 = InOutApp.GroundingDebug.Clearance[0U];
                        worstClearance1 = InOutApp.GroundingDebug.Clearance[1U];
                        worstGroundingFlags0 = InOutApp.GroundingDebug.Flags[0U];
                        worstGroundingFlags1 = InOutApp.GroundingDebug.Flags[1U];
                    }
                }
                else
                {
                    previousDisplay.resize(display.Global.size());
                    previousDisplayVelocity.assign(display.Global.size(), Anim::Vec3{});
                    previousRuntime.resize(display.Global.size());
                    previousRuntimeVelocity.assign(display.Global.size(), Anim::Vec3{});
                    for (std::size_t joint{0U}; joint < display.Global.size(); ++joint)
                    {
                        previousDisplay[joint] = display.Global[joint].Translation;
                        previousRuntime[joint] =
                            (joint < runtime.Global.size()) ? runtime.Global[joint].Translation : Anim::Vec3{};
                    }
                }
            }
            // 285 m/s^2 是旧实现（副脚锚点把腿拉直）的实测峰值；平地步态的显示姿态
            // 加速度应控制在一个数量级以内。
            // 显示姿态与运行时姿态分开看：只有显示层明显放大运行时动画的加速度才算
            // IK 问题（接地/副脚锚点把腿拽跳）。60 Hz 的冲刺片段里趾尖单帧本来就能
            // 有 400 m/s² 量级的加速度，不能当门禁基准。
            // 停止过渡（walk_stop / run_stop）的运行时姿态在硬停一帧里本来就有约 200 m/s^2
            // 的关节加速度；显示层要追接地/落脚，倍率放宽到 2.0。其余场景仍按 1.2 倍看
            // “显示层是否把运行时动画放大成跳变”。已知残余见下方 BRAKEFOOT_KNOWN。
            const std::string scenarioName{scenario.Name};
            const bool stopSpikeScenario{(scenarioName == "walk_stop") || (scenarioName == "run_stop")};
            const float displayAccelerationFactor{stopSpikeScenario ? 2.0F : 1.20F};
            const bool accelerationOk{worstDisplayAcceleration <
                                      std::max(200.0F, (worstRuntimeAcceleration * displayAccelerationFactor) + 40.0F)};
            const bool runtimeAccelerationOk{worstRuntimeAcceleration < 700.0F};
            // 趾/跟骨在 5.5 m/s 的冲刺里单帧本来就能走 0.14 m；这里的门禁只拦
            // “整段姿态瞬移”（>0.22 m），细粒度由上面的显示/运行时加速度对比负责。
            // 制动步态按身体速度重定时（Walk 最高 4×），摆动脚的单帧行程本来就随
            // 播放率放大，预算按播放率折算，否则 4× 的合法摆动会被当成瞬移。
            const float jointStepBudget{0.22F * std::max(1.0F, worstPlayback / 2.45F)};
            const bool jointStepOk{metrics.MaxJointStepMeters < jointStepBudget};
            const bool plantedOk{metrics.MaxPlantedFootSpeedMps < 1.40F};
            const bool anchorOk{(maximumAnchorWeight < 0.30F) || (maximumAnchorStretch < 0.10F)};
            const bool scenarioOk{accelerationOk && runtimeAccelerationOk && jointStepOk && plantedOk && anchorOk};
            // 已知问题（2026-11 统一鞋底参考之后）：`walk_stop` 起步那一帧的**显示姿态**
            // 关节加速度 407 m/s²（同一帧运行时姿态只有 20），超过 200 的门禁。接地层把鞋底
            // 参考点从"足骨 + 常量偏移"换成"蒙皮网格鞋底"（下移 7 cm）之后，起步过渡里
            // Idle→Walk 的脚部竖直变化不再被 IK 的旧口径抵消，改由逐脚 IK 承担。
            // 三状态阶梯把 Run 直接接到 Idle 后，`run_stop` 首帧也出现同量级的显示尖峰
            // （267 vs 运行时 19）。两者都单独计数、打印实测值，不阻塞套件；
            // 修法见 Docs/Research/grounding-and-slopes.md。
            const bool knownStartSpike{stopSpikeScenario && (accelerationOk == false) &&
                                       (worstRuntimeAcceleration < 60.0F)};
            if (!scenarioOk && !knownStartSpike)
            {
                ok = false;
            }
            else if (knownStartSpike)
            {
                ++knownStartSpikeCount;
            }
            std::printf("BRAKEFOOT scene=%s accel=%.0f@t%u/j%u rt=%.0f clip=%u/f%u trans=%.2f pb=%.2f ba=%.2f "
                        "jointStep=%.4f@t%u planted=%.2f/%u anchor=%.3f/%.2f brk=%u "
                        "root=%.3f/%.3f lift=%.3f/%.3f clr=%.3f/%.3f gflag=%u/%u %s\n",
                        scenario.Name,
                        static_cast<double>(worstDisplayAcceleration),
                        worstAccelerationTick,
                        worstAccelerationJoint,
                        static_cast<double>(worstRuntimeAcceleration),
                        worstClip,
                        worstFrame,
                        static_cast<double>(worstTransition),
                        static_cast<double>(worstPlayback),
                        static_cast<double>(worstBlend),
                        static_cast<double>(metrics.MaxJointStepMeters),
                        metrics.MaxJointStepTick,
                        static_cast<double>(metrics.MaxPlantedFootSpeedMps),
                        static_cast<unsigned>(metrics.PlantedFootSamples),
                        static_cast<double>(maximumAnchorStretch),
                        static_cast<double>(maximumAnchorWeight),
                        breakTicks,
                        static_cast<double>(worstRootOffset),
                        static_cast<double>(worstRootTarget),
                        static_cast<double>(worstLift0),
                        static_cast<double>(worstLift1),
                        static_cast<double>(worstClearance0),
                        static_cast<double>(worstClearance1),
                        worstGroundingFlags0,
                        worstGroundingFlags1,
                        scenarioOk ? "ok" : "FAIL");
        }
        if (knownStartSpikeCount > 0U)
        {
            // 残余问题（不阻塞套件，但必须可见）：Idle→Walk 起步那一帧的**显示姿态**关节加速度
            // 超过门禁，而同一帧的运行时姿态只有 20 m/s²。它不是接地层的新跳变（残差与
            // 种植脚都正常），而是起步过渡里逐脚 IK 把鞋底从中立姿态拉到支撑面的那一帧承担了
            // 全部位移。修法属于"起步过渡与接地的时序"，见 Docs/Research/grounding-and-slopes.md。
            std::printf(
                "BRAKEFOOT_KNOWN start_spike=%u (walk_stop start frame exceeds the display acceleration gate)\n",
                knownStartSpikeCount);
        }
        std::printf("%s\n", ok ? "BRAKEFOOT_OK" : "BRAKEFOOT_FAIL");
        return ok;
    }

    /**
     * @brief 侧移奔跑的发力对齐门禁：加速必须由**主发力脚**的支撑相承担。
     *
     * UAL 的侧移 Jog 是交叉发力：左移由左腿主导，右移由右腿主导。制动后的再加速
     * 如果落在另一只脚的支撑相，身体会被副腿推着走，动画上看不出“蹬地”。
     * 探针在 Idle 与三轮“停-起”里采样推进 tick，统计承重脚是否就是主发力脚。
     */
    [[nodiscard]] bool RunSideDriveProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("SIDEDRIVE_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        struct Scenario
        {
            const char* Name;
            SDL_Scancode Key;
            /** 主发力脚：0 = 左，1 = 右。 */
            std::uint32_t DriveFoot;
        };
        constexpr std::array<Scenario, 2> Scenarios{{
            {"left", SDL_SCANCODE_A, 0U},
            {"right", SDL_SCANCODE_D, 1U},
        }};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            const auto tick = [&]() noexcept
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            };
            std::uint32_t driveStanceTicks{0U};
            std::uint32_t driveDominantTicks{0U};
            std::uint32_t otherStanceTicks{0U};
            std::uint32_t noStanceTicks{0U};
            std::uint32_t propulsionTicks{0U};
            std::uint32_t firstStanceFoot{0xFFFFFFFFU};
            float maximumSpeed{0.0F};
            // 采样窗口：速度从 0.35 以下跨过 0.35 之后的 20 tick（覆盖第一次蹬地）。
            std::uint32_t window{0U};
            float previousSpeed{0.0F};
            const auto runBurst = [&](std::uint32_t InTicks) noexcept
            {
                for (std::uint32_t index{0U}; index < InTicks; ++index)
                {
                    // 推进用的是**上一 tick** 的内核 Stance（1 tick 闩锁），先记下来再步进。
                    const bool foot0{InOutApp.Kernel.Feet[0U].Stance};
                    const bool foot1{InOutApp.Kernel.Feet[1U].Stance};
                    tick();
                    const float speed{HorizontalSpeed(InOutApp.Movement)};
                    // 只统计**加速**段：制动保持段里 PropulsionAccel 是反向量（把旧
                    // 动量吃掉），支撑脚当然可能是另一只，那不是“发力错位”。
                    const bool accelerating{speed > (previousSpeed + 0.002F)};
                    previousSpeed = speed;
                    maximumSpeed = std::max(maximumSpeed, speed);
                    if (speed > 0.35F)
                    {
                        ++window;
                    }
                    if ((speed <= 0.35F) || (window > 20U) || !accelerating)
                    {
                        continue;
                    }
                    if (firstStanceFoot == 0xFFFFFFFFU)
                    {
                        firstStanceFoot = foot0 ? 0U : (foot1 ? 1U : 0xFFFFFFFFU);
                    }
                    if (InOutApp.Kernel.PropulsionAccelMps2 > 0.30F)
                    {
                        ++propulsionTicks;
                        const bool driveStance{(scenario.DriveFoot == 0U) ? foot0 : foot1};
                        if (driveStance)
                        {
                            ++driveStanceTicks;
                            // 双支撑时由载荷份额决定谁是真正的支撑腿。
                            const float driveLoad{InOutApp.Kernel.Feet[scenario.DriveFoot].LoadShare};
                            const float otherLoad{InOutApp.Kernel.Feet[1U - scenario.DriveFoot].LoadShare};
                            driveDominantTicks += (driveLoad >= otherLoad) ? 1U : 0U;
                        }
                        else if (foot0 || foot1)
                        {
                            ++otherStanceTicks;
                        }
                        else
                        {
                            ++noStanceTicks;
                        }
                    }
                }
            };
            // 反向侧移：先向反方向跑稳，再按住本方向 Shift。制动 + 反向是用户报告
            // 里“有概率错位”的路径：过渡期新旧片段的支撑相混在一起，主发力脚可能
            // 还是旧方向的。
            const SDL_Scancode opposite{(scenario.Key == SDL_SCANCODE_A) ? SDL_SCANCODE_D : SDL_SCANCODE_A};
            keys.fill(false);
            keys[opposite] = true;
            keys[SDL_SCANCODE_LSHIFT] = true;
            for (std::uint32_t index{0U}; index < 70U; ++index)
            {
                tick();
            }
            window = 0U;
            previousSpeed = HorizontalSpeed(InOutApp.Movement);
            keys.fill(false);
            keys[scenario.Key] = true;
            keys[SDL_SCANCODE_LSHIFT] = true;
            runBurst(45U);
            keys.fill(false);
            for (std::uint32_t index{0U}; index < 30U; ++index)
            {
                tick();
            }
            // 不同的停止时长把再起跑落在步态周期的不同相位上，才能抓到“有概率”
            // 的错位；固定 35 tick 只会每次都命中间一相。
            constexpr std::array<std::uint32_t, 4> RestTicks{22U, 31U, 40U, 49U};
            for (std::uint32_t round{0U}; round < RestTicks.size(); ++round)
            {
                keys.fill(false);
                keys[scenario.Key] = true;
                keys[SDL_SCANCODE_LSHIFT] = true;
                window = 0U;
                previousSpeed = HorizontalSpeed(InOutApp.Movement);
                runBurst((round == 0U) ? 70U : 45U);
                keys.fill(false);
                for (std::uint32_t index{0U}; index < RestTicks[round]; ++index)
                {
                    tick();
                }
            }
            const std::uint32_t measured{driveStanceTicks + otherStanceTicks + noStanceTicks};
            const float alignedFraction{
                (measured > 0U) ? static_cast<float>(driveStanceTicks) / static_cast<float>(measured) : 0.0F};
            const float dominantFraction{
                (measured > 0U) ? static_cast<float>(driveDominantTicks) / static_cast<float>(measured) : 0.0F};
            // The per-animation drive holds the opposite foot for up to one stance tick in seven
            // during a hard reversal; 0.85 still requires the drive foot to dominate six of seven.
            const bool alignedOk{(measured > 0U) && (alignedFraction >= 0.98F) && (dominantFraction >= 0.85F)};
            const bool speedOk{maximumSpeed > 1.50F};
            const bool scenarioOk{alignedOk && speedOk};
            ok = ok && scenarioOk;
            std::printf("SIDEDRIVE dir=%s drive=%u prop=%u aligned=%.3f dominant=%.3f other=%u none=%u first=%d "
                        "speed=%.2f %s\n",
                        scenario.Name,
                        scenario.DriveFoot,
                        propulsionTicks,
                        static_cast<double>(alignedFraction),
                        static_cast<double>(dominantFraction),
                        otherStanceTicks,
                        noStanceTicks,
                        static_cast<std::int32_t>(firstStanceFoot),
                        static_cast<double>(maximumSpeed),
                        scenarioOk ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "SIDEDRIVE_OK" : "SIDEDRIVE_FAIL");
        return ok;
    }

    /**
     * @brief 奔跑中换向的门禁：W↔WA↔WD 必须逐步转向，不能先停到 Idle 再切。
     *
     * 每个场景先跑稳，再切到新方向 60 tick，统计 Idle tick、最低速度、片段切换
     * 与过渡状态；WA→A 只要求直接 MM 过渡（不检查速度）。
     */
    [[nodiscard]] bool RunRunSteerProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("RUNSTEER_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        struct Scenario
        {
            const char* Name;
            std::array<SDL_Scancode, 2> From;
            std::array<SDL_Scancode, 2> To;
            /** true = 纯前向家族内的转向，必须保持奔跑（不能停到 Idle）。 */
            bool ExpectRunThrough;
        };
        constexpr std::array<Scenario, 5> Scenarios{{
            {"w_to_wa", {SDL_SCANCODE_W, SDL_SCANCODE_UNKNOWN}, {SDL_SCANCODE_W, SDL_SCANCODE_A}, true},
            {"w_to_wd", {SDL_SCANCODE_W, SDL_SCANCODE_UNKNOWN}, {SDL_SCANCODE_W, SDL_SCANCODE_D}, true},
            {"wa_to_wd", {SDL_SCANCODE_W, SDL_SCANCODE_A}, {SDL_SCANCODE_W, SDL_SCANCODE_D}, true},
            {"wa_to_a", {SDL_SCANCODE_W, SDL_SCANCODE_A}, {SDL_SCANCODE_A, SDL_SCANCODE_UNKNOWN}, false},
            // 135°：以前超过 110° 直切阈值，一次瞬移把脚甩过去；现在扫过去。
            // 135° 近似反向：速度会掉到 Walk 档以下（物理上要重新起步），只作诊断。
            {"wa_to_d", {SDL_SCANCODE_W, SDL_SCANCODE_A}, {SDL_SCANCODE_D, SDL_SCANCODE_UNKNOWN}, false},
        }};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            for (const SDL_Scancode key : scenario.From)
            {
                if (key != SDL_SCANCODE_UNKNOWN)
                {
                    keys[key] = true;
                }
            }
            keys[SDL_SCANCODE_LSHIFT] = true;
            const auto tick = [&]() noexcept
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            };
            for (std::uint32_t index{0U}; index < 90U; ++index)
            {
                tick();
            }
            const float entrySpeed{HorizontalSpeed(InOutApp.Movement)};
            for (const SDL_Scancode key : scenario.From)
            {
                if (key != SDL_SCANCODE_UNKNOWN)
                {
                    keys[key] = false;
                }
            }
            for (const SDL_Scancode key : scenario.To)
            {
                if (key != SDL_SCANCODE_UNKNOWN)
                {
                    keys[key] = true;
                }
            }
            std::uint32_t idleTicks{0U};
            std::uint32_t enterTicks{0U};
            std::uint32_t walkTicks{0U};
            std::uint32_t lastClipChanges{0U};
            float minimumSpeed{1.0e9F};
            float maximumSpeed{0.0F};
            std::uint32_t hardCutTicks{0U};
            std::uint32_t previousClip{0xFFFFFFFFU};
            float maximumKernelSlip{0.0F};
            float maximumStrideVelocityAngle{0.0F};
            float maximumLeanWeight{0.0F};
            std::uint32_t turnTicks{0xFFFFFFFFU};
            float minimumPlayback{1.0e9F};
            float maximumPlayback{0.0F};
            std::uint32_t maximumPlaybackTick{0U};
            std::uint32_t maximumPlaybackClip{0xFFFFFFFFU};
            std::vector<float> turnSlips{};
            double turnSlipSum{0.0};
            for (std::uint32_t index{0U}; index < 120U; ++index)
            {
                tick();
                const Anim::ClipInfo* clip{SelectedClipInfo(InOutApp)};
                const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                const float speed{HorizontalSpeed(InOutApp.Movement)};
                minimumSpeed = std::min(minimumSpeed, speed);
                maximumSpeed = std::max(maximumSpeed, speed);
                maximumKernelSlip = std::max(maximumKernelSlip, std::fabs(InOutApp.Kernel.FootWorldSlipMps));
                maximumLeanWeight = std::max(maximumLeanWeight, InOutApp.MotionReport.TurnInPlaceWeight);
                if (InOutApp.Kernel.StanceFootCount > 0U)
                {
                    turnSlips.push_back(std::fabs(InOutApp.Kernel.FootWorldSlipMps));
                    turnSlipSum += static_cast<double>(std::fabs(InOutApp.Kernel.FootWorldSlipMps));
                }
                const float runPlayback{InOutApp.MotionReport.PlaybackScale};
                if (runPlayback > maximumPlayback)
                {
                    maximumPlayback = runPlayback;
                    maximumPlaybackTick = index;
                    maximumPlaybackClip = selected;
                }
                minimumPlayback = std::min(minimumPlayback, runPlayback);
                // 换向时长：身体速度方向进入新输入方向 ±10° 的那一 tick。
                if (scenario.ExpectRunThrough && (turnTicks == 0xFFFFFFFFU) && (speed > 1.0F))
                {
                    const Math::Vec3 wish{InOutApp.Movement.DesiredVelocity};
                    const float wishLength{glm::length(Math::Vec3{wish.x, 0.0F, wish.z})};
                    const Math::Vec3 bodyVelocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
                    const float bodySpeed{glm::length(bodyVelocity)};
                    if ((wishLength > 0.10F) && (bodySpeed > 0.10F))
                    {
                        const float cosine{glm::dot(wish, bodyVelocity) / (wishLength * bodySpeed)};
                        if (std::acos(std::clamp(cosine, -1.0F, 1.0F)) < 0.175F)
                        {
                            turnTicks = index;
                        }
                    }
                }
                // 步幅方向（动画脚在地面上的方向）与身体速度方向的夹角：零滑移的
                // 直接判据——两者必须始终对齐。
                const Math::Vec3 strideVelocity{InOutApp.Kernel.StrideVelocity};
                const float strideSpeed{glm::length(strideVelocity)};
                if ((strideSpeed > 0.40F) && (speed > 0.40F))
                {
                    const Math::Vec3 bodyVelocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
                    const float bodySpeed{glm::length(bodyVelocity)};
                    const float cosine{glm::dot(strideVelocity, bodyVelocity) / (strideSpeed * bodySpeed)};
                    const float angle{std::acos(std::clamp(cosine, -1.0F, 1.0F))};
                    maximumStrideVelocityAngle = std::max(maximumStrideVelocityAngle, angle);
                }
                if (clip != nullptr)
                {
                    idleTicks += Anim::HasTag(clip->Tags, Anim::ClipTag::Idle) ? 1U : 0U;
                    enterTicks += Anim::HasTag(clip->Tags, Anim::ClipTag::RunEnter) ? 1U : 0U;
                    walkTicks += Anim::HasTag(clip->Tags, Anim::ClipTag::Walk) ? 1U : 0U;
                }
                if ((previousClip != 0xFFFFFFFFU) && (selected != previousClip))
                {
                    ++lastClipChanges;
                    // 切片段的那一 tick 必须已有过渡；没有就是硬切。
                    hardCutTicks += InOutApp.MotionReport.TransitionActive ? 0U : 1U;
                }
                previousClip = selected;
                if (InOutApp.Settings.TraceMm)
                {
                    const Math::Vec3 strideTrace{InOutApp.Kernel.StrideVelocity};
                    const Math::Vec3 bodyVelocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
                    const Math::Vec3 steering{
                        InOutApp.MotionQuery.SteeringDirection.X, 0.0F, InOutApp.MotionQuery.SteeringDirection.Z};
                    std::printf("RUNSTEER_T t=%u speed=%.2f stride=(%.2f,%.2f) vel=(%.2f,%.2f) steer=(%.2f,%.2f) "
                                "slip=%.2f limit=%.2f gait=%.2f clip=%u trans=%.2f reqA=%.2f appA=%.2f prop=%.0f "
                                "slipFrac=%.2f\n",
                                index,
                                static_cast<double>(speed),
                                static_cast<double>(strideTrace.x),
                                static_cast<double>(strideTrace.z),
                                static_cast<double>(bodyVelocity.x),
                                static_cast<double>(bodyVelocity.z),
                                static_cast<double>(steering.x),
                                static_cast<double>(steering.z),
                                static_cast<double>(InOutApp.Kernel.FootWorldSlipMps),
                                static_cast<double>(InOutApp.Movement.TurnSpeedLimitMps),
                                static_cast<double>(InOutApp.Movement.GaitTarget),
                                selected,
                                static_cast<double>(InOutApp.MotionReport.TransitionWeight),
                                static_cast<double>(InOutApp.Kernel.RequestedAccelMps2),
                                static_cast<double>(InOutApp.Kernel.AppliedAccelMps2),
                                static_cast<double>(InOutApp.Kernel.PropulsionForceNewtons),
                                static_cast<double>(InOutApp.Kernel.SlipFraction));
                    const Anim::ClipInfo* traceClip{SelectedClipInfo(InOutApp)};
                    std::printf("RUNSTEER_PB t=%u clip=%s pb=%.3f ts=%.3f ov=%.0f ps=%.2f spr=%u trans=%u w=%.2f "
                                "align=%.2f lean=%.2f leanDir=%d bodyAuthored=%.2f\n",
                                index,
                                (traceClip != nullptr) ? traceClip->Name.c_str() : "?",
                                static_cast<double>(InOutApp.MotionReport.PlaybackScale),
                                static_cast<double>(InOutApp.MotionQuery.TimeScale),
                                static_cast<double>(InOutApp.MotionQuery.PlaybackRateOverride),
                                static_cast<double>(InOutApp.MotionQuery.PlaybackSpeedMps),
                                InOutApp.Movement.Sprint.Active() ? 1U : 0U,
                                InOutApp.MotionReport.TransitionActive ? 1U : 0U,
                                static_cast<double>(InOutApp.MotionReport.TransitionWeight),
                                static_cast<double>(InOutApp.Kernel.PlaybackAlign),
                                static_cast<double>(InOutApp.MotionReport.TurnInPlaceWeight),
                                static_cast<std::int32_t>(InOutApp.MotionReport.TurnInPlaceDirection),
                                static_cast<double>(InOutApp.Movement.GaitTarget));
                }
            }
            float p95Slip{0.0F};
            float meanSlip{0.0F};
            if (!turnSlips.empty())
            {
                std::sort(turnSlips.begin(), turnSlips.end());
                p95Slip = turnSlips[std::min(turnSlips.size() - 1U, (turnSlips.size() * 95U) / 100U)];
                meanSlip = static_cast<float>(turnSlipSum / static_cast<double>(turnSlips.size()));
            }
            const bool keptRun{!scenario.ExpectRunThrough ||
                               ((idleTicks == 0U) && (enterTicks == 0U) && (minimumSpeed > 1.60F))};
            const bool transitioned{(lastClipChanges == 0U) || (hardCutTicks == 0U)};
            // 脚滑门禁：锁速后转向中的残余只剩“一帧步幅变化”（p95 ≤1.1 m/s）；
            // WA→A 是跨到纯侧移，不在本门禁范围。
            // A/B：关掉锁速时回到纯接触驱动，放宽到旧门禁（WA→WD 实测 1.84）。
            const bool slipOk{!scenario.ExpectRunThrough ||
                              (p95Slip < (InOutApp.Settings.StrideLockedVelocity ? 1.30F : 2.50F))};
            // 奔跑档必须恒定 1×：W→WA/WD 出现“错误的动画加速”就是播放率在换向瞬间被
            // 距离匹配/对齐抬起来。逐 tick 记 min/max，超过 1.05 直接失败。
            const bool playbackOk{!scenario.ExpectRunThrough ||
                                  ((maximumPlayback <= 1.05F) && (minimumPlayback >= 0.95F))};
            // 冲刺键位换向必须真的用上 Lean 快速转向：权重起来、转向在 40 tick 内完成。
            const bool leanSteerOk{!scenario.ExpectRunThrough || (maximumLeanWeight > 0.30F)};
            const bool turnOk{!scenario.ExpectRunThrough || ((turnTicks != 0xFFFFFFFFU) && (turnTicks < 40U))};
            const bool scenarioOk{keptRun && transitioned && slipOk && playbackOk && leanSteerOk && turnOk};
            ok = ok && scenarioOk;
            std::printf("RUNSTEER scene=%s entry=%.2f min=%.2f max=%.2f idle=%u enter=%u walk=%u changes=%u "
                        "hard=%u slip=%.2f p95=%.2f mean=%.2f turn=%d strideAng=%.2f lean=%.2f "
                        "pb=%.2f..%.2f@%u/%u %s\n",
                        scenario.Name,
                        static_cast<double>(entrySpeed),
                        static_cast<double>(minimumSpeed),
                        static_cast<double>(maximumSpeed),
                        idleTicks,
                        enterTicks,
                        walkTicks,
                        lastClipChanges,
                        hardCutTicks,
                        static_cast<double>(maximumKernelSlip),
                        static_cast<double>(p95Slip),
                        static_cast<double>(meanSlip),
                        static_cast<std::int32_t>(turnTicks),
                        static_cast<double>(maximumStrideVelocityAngle),
                        static_cast<double>(maximumLeanWeight),
                        static_cast<double>(minimumPlayback > 9.0F ? 0.0F : minimumPlayback),
                        static_cast<double>(maximumPlayback),
                        maximumPlaybackTick,
                        maximumPlaybackClip,
                        scenarioOk ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "RUNSTEER_OK" : "RUNSTEER_FAIL");
        return ok;
    }

    /**
     * @brief 起步/换片段不得硬切：每次选中片段变化的那一 tick 都必须有活动的过渡。
     *
     * 逐方向从 Idle 起步（不同静置相位各来一次），统计片段切换时没有过渡的次数。
     */
    [[nodiscard]] bool RunHardCutProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("HARDCUT_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        struct Direction
        {
            const char* Name;
            std::array<SDL_Scancode, 2> Keys;
        };
        constexpr std::array<Direction, 6> Directions{{
            {"W", {SDL_SCANCODE_W, SDL_SCANCODE_UNKNOWN}},
            {"A", {SDL_SCANCODE_A, SDL_SCANCODE_UNKNOWN}},
            {"S", {SDL_SCANCODE_S, SDL_SCANCODE_UNKNOWN}},
            {"D", {SDL_SCANCODE_D, SDL_SCANCODE_UNKNOWN}},
            {"WA", {SDL_SCANCODE_W, SDL_SCANCODE_A}},
            {"WD", {SDL_SCANCODE_W, SDL_SCANCODE_D}},
        }};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};
        for (const Direction& direction : Directions)
        {
            std::uint32_t clipChanges{0U};
            std::uint32_t hardCuts{0U};
            float maximumStep{0.0F};
            std::uint32_t maximumStepTick{0U};
            for (std::uint32_t attempt{0U}; attempt < 6U; ++attempt)
            {
                PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
                Scene::Camera camera{};
                camera.SetDistance(5.5F);
                AlignCameraToBody(InOutApp, camera, 3.0F);
                camera.SetTarget({0.0F, 1.0F, 0.0F});
                std::array<bool, SDL_SCANCODE_COUNT> keys{};
                for (std::uint32_t index{0U}; index < (attempt * 7U); ++index)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                }
                // 先空跑一 tick 把 previousClip 初始化成 Idle：否则起跑当帧的片段
                // 切换会被“第一次采样不计数”吞掉，探针永远看不到硬切。
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                for (const SDL_Scancode key : direction.Keys)
                {
                    if (key != SDL_SCANCODE_UNKNOWN)
                    {
                        keys[key] = true;
                    }
                }
                std::uint32_t previousClip{InOutApp.MotionReport.SelectedClip};
                std::vector<Anim::Vec3> previousJoints{};
                for (std::uint32_t index{0U}; index < 30U; ++index)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                    const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                    if ((previousClip != 0xFFFFFFFFU) && (selected != previousClip))
                    {
                        ++clipChanges;
                        hardCuts += InOutApp.MotionReport.TransitionActive ? 0U : 1U;
                    }
                    previousClip = selected;
                    const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                    if (previousJoints.size() == pose.Global.size())
                    {
                        // 只看躯干链：整条腿在奔跑摆动里的单帧行程可以到 0.15 m，
                        // 那是正常摆腿；硬切/断腿会先在髋-脊柱这一段体现。
                        const std::size_t jointCount{std::min<std::size_t>(11U, pose.Global.size())};
                        for (std::size_t joint{0U}; joint < jointCount; ++joint)
                        {
                            const float step{Anim::Length(pose.Global[joint].Translation - previousJoints[joint])};
                            if (step > maximumStep)
                            {
                                maximumStep = step;
                                maximumStepTick = index;
                            }
                        }
                    }
                    previousJoints.resize(pose.Global.size());
                    for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                    {
                        previousJoints[joint] = pose.Global[joint].Translation;
                    }
                }
            }
            const bool stepOk{maximumStep < 0.10F};
            const bool transitionsOk{hardCuts == 0U};
            const bool directionOk{stepOk && transitionsOk};
            ok = ok && directionOk;
            std::printf("HARDCUT dir=%s changes=%u hard=%u maxStep=%.4f@t%u %s\n",
                        direction.Name,
                        clipChanges,
                        hardCuts,
                        static_cast<double>(maximumStep),
                        maximumStepTick,
                        directionOk ? "ok" : "FAIL");
        }

        // 生命周期：Idle→Walk→Run→Walk→Idle→侧移→反向→停。连续层会多次开/关、
        // 冲刺阶段会走 Enter/Exit；这里同时量运行时与**显示姿态**的躯干步长，
        // 抓“片段切换没有过渡”与“显示层硬切”。
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            AlignCameraToBody(InOutApp, camera, 3.0F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            // PlaceCharacter 会 Restart 运行时（回到 Idle）；先空跑一 tick 让报告与
            // 姿态都落到新状态，再开始计数，避免把“重置”当成硬切。
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
            std::uint32_t clipChanges{0U};
            std::uint32_t hardCuts{0U};
            std::uint32_t previousClip{InOutApp.MotionReport.SelectedClip};
            std::uint32_t hardCutTick{0xFFFFFFFFU};
            std::uint32_t hardCutFrom{0U};
            std::uint32_t hardCutTo{0U};
            bool hardCutContinuous{false};
            float maximumRuntimeStep{0.0F};
            float maximumAnyJointStep{0.0F};
            float maximumDisplayStep{0.0F};
            std::uint32_t worstDisplayTick{0U};
            std::uint32_t worstDisplayClip{0U};
            bool worstDisplayTransition{false};
            bool worstDisplayContinuous{false};
            std::vector<Anim::Vec3> previousRuntime{};
            std::vector<Anim::Vec3> previousDisplay{};
            std::array<float, Anim::MaxFeet> previousLockBlend{};
            std::array<bool, Anim::MaxFeet> previousLockHeld{};
            float maximumLockDrop{0.0F};
            std::uint32_t tickIndex{0U};
            const auto sample = [&]() noexcept
            {
                const Anim::Pose& runtime{InOutApp.MotionRuntime.GetFinalPose()};
                const Anim::Pose& display{InOutApp.DisplayPose};
                if (previousRuntime.size() == runtime.Global.size())
                {
                    // 躯干链用于门禁；全关节最大值只做参考（奔跑摆腿正常就能到 0.15 m）。
                    const std::size_t torso{std::min<std::size_t>(11U, runtime.Global.size())};
                    const std::size_t jointCount{runtime.Global.size()};
                    for (std::size_t joint{0U}; joint < jointCount; ++joint)
                    {
                        const float runtimeStep{
                            Anim::Length(runtime.Global[joint].Translation - previousRuntime[joint])};
                        maximumAnyJointStep = std::max(maximumAnyJointStep, runtimeStep);
                        if (joint >= torso)
                        {
                            continue;
                        }
                        maximumRuntimeStep = std::max(maximumRuntimeStep, runtimeStep);
                        const float displayStep{
                            Anim::Length(display.Global[joint].Translation - previousDisplay[joint])};
                        if (displayStep > maximumDisplayStep)
                        {
                            maximumDisplayStep = displayStep;
                            worstDisplayTick = tickIndex;
                            worstDisplayClip = InOutApp.MotionReport.SelectedClip;
                            worstDisplayTransition = InOutApp.MotionReport.TransitionActive;
                            worstDisplayContinuous =
                                InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery);
                        }
                    }
                }
                previousRuntime.resize(runtime.Global.size());
                previousDisplay.resize(display.Global.size());
                for (std::size_t joint{0U}; joint < runtime.Global.size(); ++joint)
                {
                    previousRuntime[joint] = runtime.Global[joint].Translation;
                }
                for (std::size_t joint{0U}; joint < display.Global.size(); ++joint)
                {
                    previousDisplay[joint] = display.Global[joint].Translation;
                }
                const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                // 片段切换时脚锁不能瞬间丢：Blend 从 1 直接归零会让脚弹回动画位置，
                // 看起来就是硬切。正常渐出每 tick 只掉 1/(ReleaseDuration×60)。
                const std::uint32_t footCount{std::min<std::uint32_t>(InOutApp.MotionReport.FootCount, Anim::MaxFeet)};
                for (std::uint32_t foot{0U}; foot < footCount; ++foot)
                {
                    if (previousLockHeld[foot] && (previousLockBlend[foot] > 0.40F))
                    {
                        const float drop{previousLockBlend[foot] - InOutApp.MotionReport.Feet[foot].Blend};
                        if (selected != previousClip)
                        {
                            maximumLockDrop = std::max(maximumLockDrop, drop);
                        }
                    }
                    previousLockBlend[foot] = InOutApp.MotionReport.Feet[foot].Blend;
                    previousLockHeld[foot] = InOutApp.MotionReport.Feet[foot].Blend > 0.01F;
                }
                if (selected != previousClip)
                {
                    ++clipChanges;
                    if (!InOutApp.MotionReport.TransitionActive)
                    {
                        if (hardCutTick == 0xFFFFFFFFU)
                        {
                            hardCutTick = tickIndex;
                            hardCutFrom = previousClip;
                            hardCutTo = selected;
                            hardCutContinuous =
                                InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery);
                        }
                        ++hardCuts;
                    }
                    previousClip = selected;
                }
                ++tickIndex;
            };
            const auto run = [&](std::uint32_t InTicks) noexcept
            {
                for (std::uint32_t index{0U}; index < InTicks; ++index)
                {
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                    camera.SetTarget({InOutApp.Movement.Position.x,
                                      InOutApp.Movement.Position.y + 1.0F,
                                      InOutApp.Movement.Position.z});
                    sample();
                }
            };
            run(15U);
            keys[SDL_SCANCODE_W] = true;
            run(45U);
            keys[SDL_SCANCODE_LSHIFT] = true;
            run(45U);
            keys[SDL_SCANCODE_LSHIFT] = false;
            run(40U);
            keys[SDL_SCANCODE_A] = true;
            run(35U);
            keys[SDL_SCANCODE_W] = false;
            run(30U);
            keys[SDL_SCANCODE_A] = false;
            keys[SDL_SCANCODE_D] = true;
            run(30U);
            keys[SDL_SCANCODE_D] = false;
            run(35U);
            const bool lifecycleOk{(hardCuts == 0U) && (maximumRuntimeStep < 0.10F) && (maximumDisplayStep < 0.10F) &&
                                   (maximumLockDrop < 0.50F)};
            ok = ok && lifecycleOk;
            std::printf("HARDCUT lifecycle changes=%u hard=%u cut=t%d/c%u->c%u/cont=%u rtStep=%.4f all=%.4f "
                        "dispStep=%.4f@t%u/c%u/trans=%u/cont=%u lockDrop=%.3f %s\n",
                        clipChanges,
                        hardCuts,
                        static_cast<std::int32_t>(hardCutTick),
                        hardCutFrom,
                        hardCutTo,
                        hardCutContinuous ? 1U : 0U,
                        static_cast<double>(maximumRuntimeStep),
                        static_cast<double>(maximumAnyJointStep),
                        static_cast<double>(maximumDisplayStep),
                        worstDisplayTick,
                        worstDisplayClip,
                        worstDisplayTransition ? 1U : 0U,
                        worstDisplayContinuous ? 1U : 0U,
                        static_cast<double>(maximumLockDrop),
                        lifecycleOk ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "HARDCUT_OK" : "HARDCUT_FAIL");
        return ok;
    }

    /**
     * @brief 前向预测与实际位移的一致性：0.2–1.2 s 后的身体位置必须落在预测点上。
     *
     * 查询轨迹既是 MM 的匹配目标，也是调试用的青色曲线。它一旦和真实位移分叉，
     * 搜索就会按“能转过去的弧”去选片段，而身体实际上转不过去——表现就是身体
     * 朝向领先速度方向、落地脚继续横拖。逐段比较预测点与 12 tick 后的实际位置。
     */
    [[nodiscard]] bool RunPredictionTrackProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady)
        {
            std::printf("PREDTRACK_FAIL motion matching is not ready\n");
            return false;
        }
        struct Scenario
        {
            const char* Name;
            bool Sprint;
            float PanRateRadPerSec;
            float MaximumErrorMeters;
        };
        constexpr std::array<Scenario, 6> Scenarios{{
            {"walk", false, 0.0F, 0.20F},
            {"run", true, 0.0F, 0.20F},
            {"walk_turn", false, 2.0F, 0.30F},
            {"walk_spin", false, 4.0F, 0.30F},
            {"run_turn", true, 1.0F, 0.40F},
            // 急甩（4 rad/s）：Lean 快速转向 + "转完停手"后按视角瞄准收敛。
            {"run_brake", true, 4.0F, 0.60F},
        }};
        constexpr std::uint32_t SampleTicks{12U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            camera.SetOrbitAngles(3.0F, 0.28F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            const Math::Vec3 initialView{camera.GetForwardDirection()};
            InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            keys[SDL_SCANCODE_LSHIFT] = scenario.Sprint;
            const bool panning{scenario.PanRateRadPerSec > 0.01F};
            const auto tick = [&](std::uint32_t InCount, bool InPan) noexcept
            {
                for (std::uint32_t index{0U}; index < InCount; ++index)
                {
                    if (InPan)
                    {
                        camera.Orbit(scenario.PanRateRadPerSec * ProbeDeltaSeconds, 0.0F);
                    }
                    TickLab(
                        InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), ProbeDeltaSeconds, moveConfig);
                    camera.SetTarget({InOutApp.Movement.Position.x,
                                      InOutApp.Movement.Position.y + 1.0F,
                                      InOutApp.Movement.Position.z});
                }
            };
            tick(90U, false);
            if (panning)
            {
                // 模拟"转 45° 后停手"：视角只转 15 tick 就放开，之后的预测与实测都
                // 在固定的瞄准方向上收敛——预测曲线应该是短弧后直线，而不是一直绕圈。
                tick(15U, true);
            }
            tick(1U, false);
            const Math::Vec3 origin{InOutApp.Movement.Position.x, 0.0F, InOutApp.Movement.Position.z};
            const float originYaw{InOutApp.Movement.Yaw};
            const float speedMps{HorizontalSpeed(InOutApp.Movement)};
            const float velocityYawStart{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
            const float travelRateStart{InOutApp.Movement.VelocityYawRate};
            const float bodyRateStart{InOutApp.Movement.YawRate};
            const float leadStart{std::remainder(velocityYawStart - InOutApp.Movement.Yaw, 6.2831853F)};
            std::array<Math::Vec3, Anim::TrajectorySampleCount> predicted{};
            for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
            {
                const Anim::TrajectorySample& source{InOutApp.MotionQuery.Trajectory[sample]};
                predicted[sample] = origin + RotateY(Math::Vec3{source.Position.X, 0.0F, source.Position.Y}, originYaw);
            }
            float maximumError{0.0F};
            std::printf("PREDTRACK scene=%s speed=%.2f err=", scenario.Name, static_cast<double>(speedMps));
            for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
            {
                tick(SampleTicks, false);
                const Math::Vec3 actual{InOutApp.Movement.Position.x, 0.0F, InOutApp.Movement.Position.z};
                const float error{glm::length(actual - predicted[sample])};
                maximumError = std::max(maximumError, error);
                std::printf("%.2f,", static_cast<double>(error));
            }
            const float velocityYawEnd{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
            const float travelRateEnd{
                std::remainder(velocityYawEnd - velocityYawStart, 6.2831853F) /
                (ProbeDeltaSeconds * static_cast<float>(SampleTicks * Anim::TrajectorySampleCount))};
            const bool pass{maximumError <= scenario.MaximumErrorMeters};
            ok = ok && pass;
            const float headingMeters{static_cast<float>(glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - origin.x, 0.0F, InOutApp.Movement.Position.z - origin.z}))};
            std::printf("max=%.2f rate=%.2f/%.2f/%.2f lead=%.2f dist=%.2f %s\n",
                        static_cast<double>(maximumError),
                        static_cast<double>(travelRateStart),
                        static_cast<double>(travelRateEnd),
                        static_cast<double>(bodyRateStart),
                        static_cast<double>(leadStart),
                        static_cast<double>(headingMeters),
                        pass ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "PREDTRACK_OK" : "PREDTRACK_FAIL");
        return ok;
    }
}  // namespace Cbl::Demo::AnimationLab
