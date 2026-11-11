// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabTick.cpp
 * @brief 动画 Lab 的配置构造、连续层装配与唯一 tick 入口。
 *
 * 这些逻辑只依赖 LabApp 与 LabMoveConfig；放在 Lab/ 下后，可视化主文件只负责
 * 窗口、输入与渲染，探针也不再通过可视化翻译单元链接仿真入口。
 */

#include <AnimationLab/Lab/LabInternal.h>

#include <SDL3/SDL.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        /** 八向片段名，顺序与 @c LabMoveConfig::WalkSpeeds / RunSpeeds 一致。 */
        constexpr std::array<const char*, 8> DirectionalWalkNames{"Walk_Fwd_Loop",
                                                                  "Walk_Fwd_L_Loop",
                                                                  "Walk_L_Loop",
                                                                  "Walk_Bwd_L_Loop",
                                                                  "Walk_Bwd_Loop",
                                                                  "Walk_Bwd_R_Loop",
                                                                  "Walk_R_Loop",
                                                                  "Walk_Fwd_R_Loop"};
        constexpr std::array<const char*, 8> DirectionalRunNames{"Jog_Fwd_Loop",
                                                                 "Jog_Fwd_L_Loop",
                                                                 "Jog_Left_Loop",
                                                                 "Jog_Bwd_L_Loop",
                                                                 "Jog_Bwd_Loop",
                                                                 "Jog_Bwd_R_Loop",
                                                                 "Jog_Right_Loop",
                                                                 "Jog_Fwd_R_Loop"};

        void FillDirectionalSpeeds(const LabApp& InApp, LabMoveConfig& InOutConfig) noexcept
        {
            if (!InApp.MotionMatchingReady)
            {
                return;
            }
            const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
            for (std::size_t index{0U}; index < DirectionalWalkNames.size(); ++index)
            {
                for (const Anim::ClipInfo& clip : database.Clips)
                {
                    if (clip.Name == DirectionalWalkNames[index])
                    {
                        InOutConfig.WalkSpeeds[index] = clip.AuthoredSpeedMps;
                        break;
                    }
                }
                for (const Anim::ClipInfo& clip : database.Clips)
                {
                    if (clip.Name == DirectionalRunNames[index])
                    {
                        InOutConfig.RunSpeeds[index] = clip.AuthoredSpeedMps;
                        break;
                    }
                }
            }
            // Jog 前向有腾空；authored 平均步幅把落地/支撑相平均掉，实际巡航
            // 应高于这个平均值。这里提高前向目标，由内核冲量加速，不做速度硬夹。
            if (InOutConfig.RunSpeeds[0] > 0.5F)
            {
                InOutConfig.RunSpeeds[0] = std::max(InOutConfig.RunSpeeds[0], 3.40F);
                InOutConfig.Sprint.LoopSpeedMps =
                    std::max(InOutConfig.Sprint.LoopSpeedMps, InOutConfig.RunSpeeds[0]);
            }
            // Jog 后退与前进同属腾空步态；后退片段的 authored 平均步幅偏小，
            // 直接当目标会明显比左右平移慢。目标统一到前向 Jog 速度，实际加速
            // 仍由内核冲量完成，不做速度硬夹。
            if ((InOutConfig.RunSpeeds[0] > 0.5F) && (InOutConfig.RunSpeeds[4] > 0.1F))
            {
                InOutConfig.RunSpeeds[4] = std::max(InOutConfig.RunSpeeds[4], InOutConfig.RunSpeeds[0]);
            }
            // 侧移 Jog 以主发力脚为准：左移左腿、右移右腿。两只脚交叉发力，
            // 主发力脚踩实时副腿本来就悬空，目标速度应是主脚的支撑速度，而不是
            // 平均步幅（平均步幅会对齐到较慢的拖后脚）。
            for (const std::size_t index : {2U, 6U})
            {
                const Anim::ClipData* sourceClip{nullptr};
                for (const Anim::ClipData& clip : InApp.MotionAssets.Clips)
                {
                    if (clip.Name == DirectionalRunNames[index])
                    {
                        sourceClip = &clip;
                        break;
                    }
                }
                if (sourceClip == nullptr)
                {
                    continue;
                }
                const Anim::Vec3 direction{sourceClip->InPlaceDirection};
                const float directionLength{glm::length(glm::vec3{direction.X, 0.0F, direction.Z})};
                if (directionLength < 0.5F)
                {
                    continue;
                }
                const char* footName{(direction.X > 0.0F) ? "left" : "right"};
                std::uint32_t footIndex{0U};
                for (std::uint32_t foot{0U}; foot < InApp.MotionAssets.Skeleton.Feet.size(); ++foot)
                {
                    if (InApp.MotionAssets.Skeleton.Feet[foot].Name.find(footName) != std::string::npos)
                    {
                        footIndex = foot;
                        break;
                    }
                }
                const Anim::ClipInfo* clipInfo{nullptr};
                for (const Anim::ClipInfo& clip : database.Clips)
                {
                    if (clip.Name == DirectionalRunNames[index])
                    {
                        clipInfo = &clip;
                        break;
                    }
                }
                if (clipInfo == nullptr)
                {
                    continue;
                }
                std::vector<float> speeds;
                const std::uint32_t first{clipInfo->FirstFrame};
                const std::uint32_t last{
                    std::min(first + clipInfo->FrameCount, static_cast<std::uint32_t>(database.Frames.size()))};
                for (std::uint32_t frameIndex{first}; frameIndex < last; ++frameIndex)
                {
                    const Anim::MotionFrame& frame{database.Frames[frameIndex]};
                    if ((footIndex < frame.FootCount) && (frame.Feet[footIndex].Phase == Anim::FootPhase::Support))
                    {
                        const Anim::Vec3 velocity{frame.Feet[footIndex].VelocityLocal};
                        const float projected{std::fabs((velocity.X * direction.X) + (velocity.Z * direction.Z)) /
                                              directionLength};
                        if (projected > 0.10F)
                        {
                            speeds.push_back(projected);
                        }
                    }
                }
                if (!speeds.empty())
                {
                    std::sort(speeds.begin(), speeds.end());
                    const float dominantSpeed{speeds[speeds.size() / 2U]};
                    InOutConfig.RunSpeeds[index] = dominantSpeed;
                }
            }
        }
    }  // namespace

    [[nodiscard]] LabMoveConfig MakeMoveConfig(const LabApp& InApp) noexcept
    {
        LabMoveConfig config{};
        // 融合档由内核接管位移，RM 根位移不再驱动位置；纯动画子集保留旧语义。
        config.RootMotionDriven = InApp.RootMotionDriven && !InApp.Settings.ContactLocomotion;
        // UAL1_RM / UAL2_RM 也包含 Run/Jog 片段，但其根速度与原地步幅不一致；
        // LoadLab 在 Initialize 前把步态帧速度改写为 2.8/0，步态位移由输入积分，
        // Walk/Turn 仍消费 RootDelta（见 PrepareSprintDatabaseForRootMotion）。
        config.Sprint = InApp.Sprint;
        config.FreezeControlWhileCameraSpins = InApp.Settings.CameraFreeze;
        config.FixedControlYaw = InApp.Settings.FixedControlYaw;
        config.FixedControlYawSet = InApp.Settings.FixedControlYawSet;
        // 速度直接向 wish 向量加减速：W→S 先减速到 0 再倒退，A/D 直接侧移；
        // 身体仍朝控制帧，动画按相对方向切 Walk_Fwd/L/R/Bwd。相机甩动由控制帧/
        // 检查冻结保护。
        config.EnableFootGrounding = InApp.Settings.FootGrounding;
        config.ReverseBrakeSeconds = InApp.Settings.ReverseBrake ? 0.10F : 0.0F;
        // --move-turn-rate / --fast-turn-rate：只覆盖速率，分档区间保持默认。
        if (InApp.Settings.MoveTurnRate > 0.0F)
        {
            config.MovingTurnRateRadPerSec = InApp.Settings.MoveTurnRate;
        }
        if (InApp.Settings.FastTurnRate > 0.0F)
        {
            config.FastMovingTurnRateRadPerSec = InApp.Settings.FastTurnRate;
        }
        if (config.FastMovingTurnRateRadPerSec < config.MovingTurnRateRadPerSec)
        {
            config.FastMovingTurnRateRadPerSec = config.MovingTurnRateRadPerSec;
        }
        // 冻结阈值跟着角色能力走：相机比角色还快时才切检查模式。
        config.ControlFreezeRateRadPerSec = std::max(3.0F, config.FastMovingTurnRateRadPerSec * 1.2F);
        FillDirectionalSpeeds(InApp, config);
        return config;
    }

    [[nodiscard]] Anim::RuntimeConfig MakeMotionConfig(const LabApp& InApp, bool InAllowDiagonal) noexcept
    {
        Anim::RuntimeConfig config{};
        config.EnableDiagonalClips = InAllowDiagonal;
        // 接触模式下仍提取 RM 根运动，作为 Coupling 的距离参考；位置是否由
        // RootDelta 驱动仍由 RootMotionDriven 决定，二者分离。
        config.EnableRootMotionExtraction = InApp.RootMotionDriven;
        // 10 Hz 搜索 + 350 ms 过渡。200 ms 时方向切换的偏移必须在 0.2 s 内把脚从
        // 旧相位拉到新相位，实测过渡期踝速度是稳态的 1.86×（crossfade 2.01×）。
        // 350 ms + inertialization + 直接 cardinal 切换（不再让速度按 2.5 rad/s 扫圆）
        // 把 W/A/D 方向切换的踝速度压到 1.12×；300 ms 时为 1.25×。
        config.SearchRateHz = 10.0F;
        config.Inertialization.HalfLifeSeconds = 0.18F;
        config.Inertialization.MaxDurationSeconds = 0.35F;
        config.Inertialization.IgnoreDeficit = true;
        config.Inertialization.UseFixedDuration = true;
        config.Inertialization.BlendDurationSeconds = 0.35F;
        // Turn 片段本身是 one-shot，root yaw 与片段时长绑定；过渡拉到 0.3 s 会让
        // 慢速 120° 转身在测试窗口内只完成 ~83°。转身保持 0.2 s。
        config.Inertialization.TurnBlendDurationSeconds = 0.20F;
        // 起步 Idle→Walk 用更短的过渡：300 ms 时身体已经加速而脚还在 Idle 相位，
        // 会看到明显的前移。0.18 s 让脚在新相位上的时间提前。
        config.Inertialization.StartBlendDurationSeconds = 0.18F;
        // A→D / W→S / WD→A 这类 >=90° 的键位换向不再按 6.5 rad/s 扫过整个 8 向周期，
        // 直接切到目标方向；姿态过渡拉长到 0.35 s，避免 0.18 s 内把腿平移/瞬移过去。
        // 45° 的相邻方向仍走连续混合。
        config.Inertialization.SnapBlendDurationSeconds = 0.35F;
        // 目标片段全速播放，切换瞬间的姿态差作为衰减偏移叠加；不再把两个片段同时
        // 推进后按权重混合（后者会让目标速度在过渡里从 0 拉到 1，看起来忽快忽慢）。
        config.UseInertialization = InApp.Settings.Inertialization;
        config.FootLock.MaxReachScale = 1.05F;
        config.FootLock.BreakDistance = 0.08F;
        config.FootLock.MaxRootDelta = 0.10F;
        config.Rebase.MaxIterations = 3U;
        config.Rebase.FloatTolerance = 0.04F;
        config.Rebase.MaxEmbed = 0.80F;
        config.EnableLongHorizon = false;
        config.EnableGroundRebase = false;
        // 融合档打开脚锁：支撑脚钉在世界锚点上，位移与动画步幅的残差由两骨 IK 吸收，
        // 这是“脚不滑”的直接手段。纯动画子集仍关闭——快速换向时脚锁会把
        // 膝盖横向拉出，那条路径先保证腿型；脚锁的单元测试与引擎路径保留。
        config.EnableFootLock = InApp.Settings.ContactLocomotion && InApp.Settings.FootLock;
        config.EnableRootLedger = false;
        config.Search.ExcludedTags = Anim::ToMask(Anim::ClipTag::Jump) | Anim::ToMask(Anim::ClipTag::Land) |
                                     Anim::ToMask(Anim::ClipTag::Roll) | Anim::ToMask(Anim::ClipTag::Swim) |
                                     Anim::ToMask(Anim::ClipTag::Crouch);
        config.Search.ImprovementThreshold = 0.82F;
        config.Search.IgnoreSurroundingFrames = 12U;
        // 冷却必须覆盖一次姿态过渡，否则 10 Hz 搜索会在 0.35 s 过渡内反复重开，
        // 每次重开都把速度打出一个折角，表现为 10 Hz 的一抖一抖。
        config.Search.CooldownTicks = 21U;
        config.Search.DirectionWeight = 10.0F;
        config.Search.FrameContinuityWeight = 0.05F;
        return config;
    }

    void ResetPivot(LabApp& InOutApp) noexcept
    {
        InOutApp.PivotActive = false;
        InOutApp.PivotFoot = -1;
        InOutApp.PivotAnchorWorld = Anim::Vec3{};
        InOutApp.PivotWeight = 0.0F;
        InOutApp.PivotPlantedSeconds = 0.0F;
        InOutApp.PivotPreviousActive = false;
        InOutApp.PivotPreviousFoot = -1;
        InOutApp.PivotPreviousAnchorWorld = Anim::Vec3{};
        InOutApp.PivotPreviousWeight = 0.0F;
    }

    [[nodiscard]] bool ConfigureContinuousLocomotion(LabApp& InOutApp, bool InEnabled, bool InVerbose)
    {
        if (!InOutApp.MotionMatchingReady)
        {
            return false;
        }
        if (!InEnabled)
        {
            InOutApp.MotionRuntime.SetLocomotionBlend(Anim::LocomotionBlendConfig{});
            InOutApp.MotionRuntime.SetRunLocomotionBlend(Anim::LocomotionBlendConfig{});
            return true;
        }
        constexpr std::array<const char*, 8> WalkNames{"Walk_Fwd_Loop",
                                                       "Walk_Fwd_L_Loop",
                                                       "Walk_L_Loop",
                                                       "Walk_Bwd_L_Loop",
                                                       "Walk_Bwd_Loop",
                                                       "Walk_Bwd_R_Loop",
                                                       "Walk_R_Loop",
                                                       "Walk_Fwd_R_Loop"};
        // UAL 的 Run 资产名是 Jog；这 8 条就是奔跑的 8 向循环。手动列出，
        // 不做前缀扫描；同名资产由构建期手动选择（见 UALAssetMap）。
        constexpr std::array<const char*, 8> RunNames{"Jog_Fwd_Loop",
                                                      "Jog_Fwd_L_Loop",
                                                      "Jog_Left_Loop",
                                                      "Jog_Bwd_L_Loop",
                                                      "Jog_Bwd_Loop",
                                                      "Jog_Bwd_R_Loop",
                                                      "Jog_Right_Loop",
                                                      "Jog_Fwd_R_Loop"};
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        constexpr float StepRadians{3.141592653589793F / 4.0F};
        const auto configure = [&database, &InOutApp](const std::array<const char*, 8>& InNames,
                                                      Anim::LocomotionBlendConfig& OutConfig,
                                                      const char* InLabel) noexcept -> bool
        {
            OutConfig = Anim::LocomotionBlendConfig{};
            OutConfig.Enabled = true;
            OutConfig.MinSpeedMps = 0.0F;
            // 键盘方向是 45° 离散量，速度方向本身已由加减速限速平滑；方向层
            // 再按 3 rad/s 慢跟会在每次换键后滞后 20–30°，脚和实际位移对不上。
            // 融合档的接触力会让速度方向更快地转过去，方向层跟随也要相应加快；
            // 大角度跳变按 gain 加速，避免 W→A 的 90° 侧移拖半秒。
            // 输入意图直接驱动方向层：起点不再等身体动量；速率仍受姿态连续性约束
            // （10 rad/s 的 90° 扫过会把单 tick 关节步长推到 0.19 m）。180° 反向由
            // 急停制动先刹停，不再整体扫过 8 向姿态。
            OutConfig.MaxDirectionRateRadPerSec = InOutApp.Settings.ContactLocomotion ? 6.5F : 4.5F;
            OutConfig.DirectionRateGain = InOutApp.Settings.ContactLocomotion ? 0.5F : 0.0F;
            OutConfig.MaxDirectionRateLimitRadPerSec = 10.0F;
            // >=90° 的键位换向直接切目标方向 + 一次短过渡；45° 相邻方向仍走连续混合。
            OutConfig.SnapAngleRadians = 1.5707964F;
            for (std::size_t index{0U}; index < InNames.size(); ++index)
            {
                std::uint32_t clipIndex{0U};
                bool found{false};
                for (std::size_t clip{0U}; clip < database.Clips.size(); ++clip)
                {
                    if (database.Clips[clip].Name == InNames[index])
                    {
                        clipIndex = static_cast<std::uint32_t>(clip);
                        found = true;
                        break;
                    }
                }
                if (!found)
                {
                    std::fprintf(stderr, "continuous locomotion: missing %s clip %s\n", InLabel, InNames[index]);
                    OutConfig.Enabled = false;
                    return false;
                }
                OutConfig.ClipIndices[index] = clipIndex;
                OutConfig.DirectionsRadians[index] = static_cast<float>(index) * StepRadians;
            }
            return true;
        };

        Anim::LocomotionBlendConfig walk{};
        Anim::LocomotionBlendConfig run{};
        const bool walkOk{configure(WalkNames, walk, "walk")};
        const bool runOk{configure(RunNames, run, "run")};
        InOutApp.MotionRuntime.SetLocomotionBlend(walkOk ? walk : Anim::LocomotionBlendConfig{});
        InOutApp.MotionRuntime.SetRunLocomotionBlend(runOk ? run : Anim::LocomotionBlendConfig{});
        if (InVerbose)
        {
            if (walkOk)
            {
                std::printf("continuous locomotion enabled: 8-way walk blend\n");
            }
            if (runOk)
            {
                std::printf("continuous locomotion enabled: 8-way run (Jog) blend\n");
            }
        }
        return walkOk || runOk;
    }

    void TickLab(LabApp& InOutApp,
                 const Scene::SceneCollision& InCollision,
                 const Scene::Camera& InCamera,
                 const bool* InKeys,
                 float InDeltaSeconds,
                 const LabMoveConfig& InConfig) noexcept
    {
        const bool hasMoveInput{InKeys[SDL_SCANCODE_W] || InKeys[SDL_SCANCODE_A] || InKeys[SDL_SCANCODE_D] ||
                                InKeys[SDL_SCANCODE_S]};
        // Blocked 边沿是单 tick 信号；StepMovement 或 RM 分支会按实际位移重写。
        InOutApp.Movement.BlockStarted = false;
        InOutApp.Movement.BlockReleased = false;
        const float speed{glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        UpdateControlYaw(
            InOutApp.Movement, InCamera, InDeltaSeconds, InConfig, (hasMoveInput != 0U) || (speed >= 0.20F));
        StepMovement(InOutApp, InCollision, InKeys, InDeltaSeconds, InConfig);
        if (InOutApp.MotionMatchingReady)
        {
            TickMotionMatching(InOutApp, InCollision, InCamera, InDeltaSeconds, InConfig);
        }
    }
}  // namespace Cbl::Demo::AnimationLab
