// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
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
#include <cctype>
#include <chrono>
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
            // 前跑是参考速度：侧移主脚的支撑速度可能高于前跑（实测右移 2.97 > 前跑 2.81），
            // 参考实现不允许侧移/斜向跑得比前跑快，统一钳到正向 authored 速度。
            const float forwardWalk{InOutConfig.WalkSpeeds[0U]};
            const float forwardRun{InOutConfig.RunSpeeds[0U]};
            for (std::size_t index{1U}; index < InOutConfig.WalkSpeeds.size(); ++index)
            {
                if (forwardWalk > 0.20F)
                {
                    InOutConfig.WalkSpeeds[index] = std::min(InOutConfig.WalkSpeeds[index], forwardWalk);
                }
                if (forwardRun > 0.20F)
                {
                    InOutConfig.RunSpeeds[index] = std::min(InOutConfig.RunSpeeds[index], forwardRun);
                }
            }
        }
    }  // namespace

    /**
     * @brief 把八向运动循环的落脚步相位对齐到片段起点（0）。
     *
     * UAL 的 Walk 八向片段同步（落脚步都在 0），但 Jog 的后退变体比前进晚 ~0.32
     * 周期。运行时按同一归一化相位采样 8 个方向，片段不同步时混合姿态里的脚落位置
     * 错开 1/3 周期——单帧关节步长可达 0.11 m，反向制动还会让步幅权威拿到错位脚速
     * （实测滑移 8.7 m/s）。在 DB 构建后对循环做一次**帧的循环旋转**，把片段本身
     * 的相位对齐；运行时的采样、主片段帧、根增量都随之自洽。
     *
     * 只处理原地循环（@c RootMotionPolicy::InPlace）：根位移片段旋转会在循环接缝
     * 处让根位置跳变。
     */
    void NormalizeLocomotionPhase(Anim::MotionDatabase& InOutDatabase) noexcept
    {
        std::size_t rotated{0U};
        for (Anim::ClipInfo& clip : InOutDatabase.Clips)
        {
            const bool locomotionLoop{Anim::HasTag(clip.Tags, Anim::ClipTag::Loop) &&
                                      (Anim::HasTag(clip.Tags, Anim::ClipTag::Walk) ||
                                       Anim::HasTag(clip.Tags, Anim::ClipTag::Jog) ||
                                       Anim::HasTag(clip.Tags, Anim::ClipTag::Run))};
            if (!locomotionLoop || (clip.RootPolicy != Anim::RootMotionPolicy::InPlace) || (clip.FrameCount < 4U) ||
                (clip.FrameCount > InOutDatabase.Frames.size()))
            {
                continue;
            }
            // 第一只脚的落脚步（Support 起点）就是该片段的步态相位 0。
            std::uint32_t footfall{0U};
            bool previousSupport{false};
            bool found{false};
            for (std::uint32_t local{0U}; local < clip.FrameCount; ++local)
            {
                const Anim::MotionFrame* frame{InOutDatabase.GetFrame(clip.FirstFrame + local)};
                if ((frame == nullptr) || (frame->FootCount == 0U))
                {
                    continue;
                }
                const bool support{frame->Feet[0U].Phase == Anim::FootPhase::Support};
                if (support && !previousSupport)
                {
                    footfall = local;
                    found = true;
                    break;
                }
                previousSupport = support;
            }
            if (!found || (footfall == 0U))
            {
                continue;
            }
            const auto begin{InOutDatabase.Frames.begin() + static_cast<std::ptrdiff_t>(clip.FirstFrame)};
            std::rotate(begin,
                        begin + static_cast<std::ptrdiff_t>(footfall),
                        begin + static_cast<std::ptrdiff_t>(clip.FrameCount));
            const float frameRate{std::max(InOutDatabase.FrameRate, 1.0F)};
            for (std::uint32_t local{0U}; local < clip.FrameCount; ++local)
            {
                Anim::MotionFrame& frame{InOutDatabase.Frames[clip.FirstFrame + local]};
                frame.FrameIndex = local;
                frame.Time = static_cast<float>(local) / frameRate;
            }
            ++rotated;
        }
        if (rotated > 0U)
        {
            std::printf("locomotion phase normalized: %zu clips rotated to footfall phase 0\n", rotated);
        }
    }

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
        config.RootFootDemand = InApp.Settings.FootBodyFollow;
        config.LimitControlTurnByLegs = InApp.Settings.ContactLocomotion;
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
        config.Search.ForcedClip = InApp.Settings.ClipShowcase ? InApp.Settings.ClipShowcaseIndex : 0xFFFFFFFFU;
        // 融合档打开脚锁：支撑脚钉在世界锚点上，位移与动画步幅的残差由两骨 IK 吸收，
        // 这是“脚不滑”的直接手段。纯动画子集仍关闭——快速换向时脚锁会把
        // 膝盖横向拉出，那条路径先保证腿型；脚锁的单元测试与引擎路径保留。
        // Enter 是一次性起跑：脚型从站立切到蹬地，foot-lock 会把支撑脚钉住、
        // 让脚看起来被锁死；起跑相位不启用脚锁。
        config.EnableFootLock = InApp.Settings.ContactLocomotion && InApp.Settings.FootLock &&
                                (InApp.Movement.Sprint.Phase != LabSprintPhase::Enter);
        config.EnableRootLedger = false;
        // Run/Sprint 的 Enter/Exit 是一次性蹬地/收跑片段，由冲刺状态机播放；
        // 放进 MM 候选会在普通行走里被选中，造成脚够不着/夹紧。
        config.Search.ExcludedTags = Anim::ToMask(Anim::ClipTag::Jump) | Anim::ToMask(Anim::ClipTag::Land) |
                                     Anim::ToMask(Anim::ClipTag::Roll) | Anim::ToMask(Anim::ClipTag::Swim) |
                                     Anim::ToMask(Anim::ClipTag::Crouch);
        // Lean 循环只服务 Turn-in-Place 混合，不能进入常规 8 向候选：一旦被搜索选中，
        // 跑步姿态会突然整体倾斜。
        config.Search.ExcludedTags |= Anim::ToMask(Anim::ClipTag::LeanLeft) | Anim::ToMask(Anim::ClipTag::LeanRight);
        // Enter/Exit 只在对应相位可被 MM 选中；否则一次性片段会污染循环。
        if (InApp.Movement.Sprint.Phase != LabSprintPhase::Enter)
        {
            config.Search.ExcludedTags |= Anim::ToMask(Anim::ClipTag::RunEnter);
        }
        if (InApp.Movement.Sprint.Phase != LabSprintPhase::Exit)
        {
            config.Search.ExcludedTags |= Anim::ToMask(Anim::ClipTag::RunExit);
        }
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
        InOutApp.PivotLock.Reset();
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
            // 90° 的移动键换向（W+A→W+D）走连续层扫过去（约 0.35 s），不再直切：
            // 直切会让身体朝向瞬间到位、速度还在旧方向。明显反向（>110°，如 A→D、
            // W→S）仍直切，避免扫过整个 8 向周期。
            OutConfig.SnapAngleRadians = 1.92F;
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
        // Turn-in-Place 的 Lean 循环：按名字显式取；缺失时保持 InvalidClipIndex，
        // 运行时不会尝试混合。它们在数据库里带 LeanLeft/LeanRight 标签，只服务
        // 这条混合路径。
        const auto findClip = [&database](const char* InName) noexcept -> std::uint32_t
        {
            for (std::size_t clip{0U}; clip < database.Clips.size(); ++clip)
            {
                if (database.Clips[clip].Name == InName)
                {
                    return static_cast<std::uint32_t>(clip);
                }
            }
            return Anim::InvalidClipIndex;
        };
        run.LeanClipIndices[0U] = findClip("Jog_Fwd_LeanL_Loop");
        run.LeanClipIndices[1U] = findClip("Jog_Fwd_LeanR_Loop");
        if (InVerbose)
        {
            if ((run.LeanClipIndices[0U] == Anim::InvalidClipIndex) ||
                (run.LeanClipIndices[1U] == Anim::InvalidClipIndex))
            {
                std::printf("continuous locomotion: lean clips missing, turn-in-place blend disabled\n");
            }
        }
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
        const bool profiling{InOutApp.Settings.TraceTiming || InOutApp.Settings.ProfileTick};
        const bool traceTiming{InOutApp.Settings.TraceTiming};
        InOutApp.TickTiming = LabTickTiming{};
        const std::chrono::steady_clock::time_point tickStart{std::chrono::steady_clock::now()};
        std::array<bool, SDL_SCANCODE_COUNT> showcaseKeys{};
        const bool* keys{InKeys};
        if (InOutApp.Settings.ClipShowcase && InOutApp.MotionMatchingReady)
        {
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t clip{
                std::min(InOutApp.Settings.ClipShowcaseIndex,
                         static_cast<std::uint32_t>(database.Clips.empty() ? 1U : database.Clips.size() - 1U))};
            InOutApp.MotionRuntime.SetForcedClip(clip);
            const std::string& rawName{database.Clips.empty() ? std::string{} : database.Clips[clip].Name};
            std::string name{rawName};
            std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return std::tolower(c); });
            const bool idle{name.find("idle") != std::string::npos};
            const bool turn{name.find("turn") != std::string::npos};
            const bool back{(name.find("bwd") != std::string::npos) || (name.find("back") != std::string::npos)};
            const bool left{(name.find("_l") != std::string::npos) || (name.find("left") != std::string::npos)};
            const bool right{(name.find("_r") != std::string::npos) || (name.find("right") != std::string::npos)};
            const bool run{(name.find("jog") != std::string::npos) || (name.find("run") != std::string::npos)};
            const bool forward{name.find("fwd") != std::string::npos};
            const bool pureSide{(left || right) && !forward && !back};
            if (!idle && !turn)
            {
                if (forward || (!back && !pureSide))
                {
                    showcaseKeys[SDL_SCANCODE_W] = true;
                }
                if (back)
                {
                    showcaseKeys[SDL_SCANCODE_S] = true;
                }
                if (left)
                {
                    showcaseKeys[SDL_SCANCODE_A] = true;
                }
                if (right)
                {
                    showcaseKeys[SDL_SCANCODE_D] = true;
                }
            }
            if (run)
            {
                showcaseKeys[SDL_SCANCODE_LSHIFT] = true;
            }
            keys = showcaseKeys.data();
        }
        UpdateControlYaw(
            InOutApp.Movement, InCamera, InDeltaSeconds, InConfig, (hasMoveInput != 0U) || (speed >= 0.20F));
        StepMovement(InOutApp, InCollision, keys, InDeltaSeconds, InConfig);
        if (profiling)
        {
            const double movementMicros{MicrosecondsSince(tickStart)};
            InOutApp.TickTiming.Movement += movementMicros;
            if (traceTiming)
            {
                InOutApp.Timing.Movement += movementMicros;
            }
        }
        if (InOutApp.MotionMatchingReady)
        {
            TickMotionMatching(InOutApp, InCollision, InCamera, InDeltaSeconds, InConfig);
        }
        const double totalMicros{profiling ? MicrosecondsSince(tickStart) : 0.0};
        if (profiling)
        {
            InOutApp.TickTiming.Total = totalMicros;
            InOutApp.TickTiming.Ticks = 1U;
        }
        if (!traceTiming)
        {
            return;
        }
        InOutApp.Timing.Total += totalMicros;
        ++InOutApp.Timing.Ticks;
        if (InOutApp.Timing.Ticks < 120U)
        {
            return;
        }
        const double inverse{1.0 / static_cast<double>(InOutApp.Timing.Ticks)};
        std::printf("TIMING ticks=%u move=%.1fus query=%.1fus runtime=%.1fus pose=%.1fus ground=%.1fus "
                    "contacts=%.1fus total=%.1fus\n",
                    InOutApp.Timing.Ticks,
                    InOutApp.Timing.Movement * inverse,
                    InOutApp.Timing.Query * inverse,
                    InOutApp.Timing.Runtime * inverse,
                    InOutApp.Timing.Pose * inverse,
                    InOutApp.Timing.Grounding * inverse,
                    InOutApp.Timing.Contacts * inverse,
                    InOutApp.Timing.Total * inverse);
        InOutApp.Timing = LabTickTiming{};
    }
}  // namespace Cbl::Demo::AnimationLab
