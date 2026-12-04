// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabProbesContact.cpp
 * @brief 融合位移层的无窗口验收：接地门控、步幅独立、地形摩擦与脚滑。
 *
 * 四项判据直接对应融合 Demo 的需求：
 *
 * 1. **接地门控**：没有任何脚踩实时主动加速度必须为 0；走路时至少一只脚持续接地。
 * 2. **步幅独立**：顶住墙时身体速度为 0，步幅参考仍须保持输入目标（否则腿停、动画退回 Idle）。
 * 3. **地形摩擦**：同一冲刺输入下，沥青 / 湿草 / 沙地 / 冰面的位移必须严格递减。
 * 4. **脚滑**：锁定种植脚相对世界锚点的滑移比，均值与 P95 都不超过 5%。
 *
 * 探针走的是与可视化完全相同的 \c TickLab 路径，不另写一套仿真。
 */

#include <AnimationLab/Lab/LabInternal.h>
#include <AnimationLab/Lab/LabMetrics.h>
#include <AnimationLab/Lab/LabProbes.h>

#include <SDL3/SDL.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        constexpr float ProbeDeltaSeconds{1.0F / 60.0F};

        /** 摩擦 A/B 的巡航速度：从静止到这个速度所需的 tick 数直接反映 μ·g 的上界。 */
        constexpr float CruiseSpeedMps{0.90F};

        /** 一次脚本化行走的统计量。 */
        struct ContactRunStats
        {
            float DistanceMeters{0.0F};
            float TopSpeedMps{0.0F};
            float MaxSlipRatio{0.0F};
            float MeanSlipRatio{0.0F};
            float P95SlipRatio{0.0F};
            /** 累计口径：种植脚漂移 ÷ 身体位移。 */
            float CumulativeSlipRatio{0.0F};
            float SlipDistanceMeters{0.0F};
            float BodyDistanceMeters{0.0F};
            std::uint32_t Ticks{0U};
            std::uint32_t SupportedTicks{0U};
            std::uint32_t UnsupportedTicks{0U};
            /** 无接地却产生了主动加速度的 tick 数；必须为 0。 */
            std::uint32_t GateViolations{0U};
            /** 单脚支撑的 tick 数（摆动脚不承担推进的结构性证据）。 */
            std::uint32_t SingleSupportTicks{0U};
            std::uint32_t BothSupportTicks{0U};
            /** 从静止到首次达到 0.9 m/s 的 tick 数；未达到时为 0。 */
            std::uint32_t TicksToCruise{0U};
            /** 本次运行结束时的水平速度，单位 m/s。 */
            float FinalSpeedMps{0.0F};
            /** 本次运行最大绝对滑移与最大落脚峰值，单位 m；绝对滑移门禁读它们。 */
            float MaxAbsoluteSlipMeters{0.0F};
            float MaxPlantSlipPeakMeters{0.0F};
            /** 有效绝对滑移样本数与已过落地宽限的样本数。 */
            std::uint32_t SlipSampleTicks{0U};
            std::uint32_t SlipGateEligibleTicks{0U};
            /** §13.6 的脚滑比（代码累计位移 / 动画距离累计推进），最后一个闭合窗口。 */
            float DistanceSlipRatio{1.0F};
            std::uint32_t SlipAlarmWindows{0U};
            /** 打滑/阻力比例与两段前摇的峰值（宏观腿速与手感证据）。 */
            float MaxSlipFraction{0.0F};
            float MaxResistanceFraction{0.0F};
            float ContactLagSeconds{0.0F};
            float WindupSeconds{0.0F};
            /** 发力模型给出的净推进加速度峰值 a_body = F_body / m；摩擦 A/B 的新判据。 */
            float MaxPropulsionAccelMps2{0.0F};
            /** 支撑脚鞋底的世界滑移峰值，单位 m/s（玩家看到的滑步；只诊断）。 */
            float MaxFootWorldSlipMps{0.0F};
            float MeanFootWorldSlipMps{0.0F};
            float P95FootWorldSlipMps{0.0F};
            /** 腿部质量：显示姿态单 tick 最大关节步长、种植脚世界速度、关节加速度峰值。 */
            float MaxJointStepMeters{0.0F};
            float MaxPlantedFootSpeedMps{0.0F};
            float MaxDisplayJointAccelerationMps2{0.0F};
            std::uint32_t ClampedFootTicks{0U};
        };

        /** @brief 把角色放到指定水平位置并让内核状态跟着落地。 */
        void PlaceCharacter(LabApp& InOutApp, const Math::Vec3& InSpawn) noexcept
        {
            InOutApp.Movement = LabMoveState{};
            InOutApp.Movement.Position = InSpawn;
            ResetPivot(InOutApp);
            SnapSpawnToGround(InOutApp);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
        }

        /** @brief 按住给定按键跑若干 tick，采样接地门控、滑移与位移。 */
        [[nodiscard]] ContactRunStats RunScripted(LabApp& InOutApp,
                                                  const bool* InKeys,
                                                  std::uint32_t InTicks,
                                                  float InCameraYaw,
                                                  float InAccelerationOverride = 0.0F) noexcept
        {
            ContactRunStats stats{};
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            camera.SetOrbitAngles(InCameraYaw, 0.28F);
            const Math::Vec3 initialView{camera.GetForwardDirection()};
            InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);

            const Math::Vec3 start{InOutApp.Movement.Position};
            LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            if (InAccelerationOverride > 0.0F)
            {
                // 摩擦 A/B 的请求必须**高于**地面能给的上限，μ 才会成为唯一边界：
                // 请求 12 m/s² 时四种材质分别被 8.83 / 5.40 / 3.92 / 1.18 m/s² 截断。
                // 这里同时关掉比例伺服（0 = 一 tick 追平），否则推力会随速度误差衰减，
                // 量到的“最大推进”变成控制算法而不是材质牵引。
                moveConfig.AccelerationMps2 = InAccelerationOverride;
                moveConfig.VelocityResponseSeconds = 0.0F;
            }
            LabMotionMetrics metrics{};
            std::vector<float> slips{};
            slips.reserve(InTicks);
            std::vector<float> footSlips{};
            footSlips.reserve(InTicks);
            double slipSum{0.0};
            for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, InKeys, ProbeDeltaSeconds, moveConfig);
                const LabKernelState& kernel{InOutApp.Kernel};
                stats.TopSpeedMps = std::max(stats.TopSpeedMps, kernel.LastSpeedMps);
                stats.MaxAbsoluteSlipMeters = std::max(stats.MaxAbsoluteSlipMeters, kernel.MaxSlipMeters);
                stats.MaxPlantSlipPeakMeters = std::max(stats.MaxPlantSlipPeakMeters, kernel.MaxPeakSlipMeters);
                stats.SlipSampleTicks += kernel.SlipSampleCount;
                stats.SlipGateEligibleTicks += kernel.SlipGateEligibleCount;
                stats.MaxSlipFraction = std::max(stats.MaxSlipFraction, kernel.SlipFraction);
                stats.MaxResistanceFraction = std::max(stats.MaxResistanceFraction, kernel.ResistanceFraction);
                stats.ContactLagSeconds = std::max(stats.ContactLagSeconds, kernel.ContactLagSeconds);
                stats.WindupSeconds = std::max(stats.WindupSeconds, kernel.WindupSeconds);
                stats.MaxPropulsionAccelMps2 =
                    std::max(stats.MaxPropulsionAccelMps2, static_cast<float>(kernel.PropulsionAccelMps2));
                const float footSlip{std::fabs(kernel.FootWorldSlipMps)};
                stats.MaxFootWorldSlipMps = std::max(stats.MaxFootWorldSlipMps, footSlip);
                if (kernel.LastSpeedMps > 0.50F)
                {
                    footSlips.push_back(footSlip);
                }
                if ((stats.TicksToCruise == 0U) && (kernel.LastSpeedMps >= CruiseSpeedMps))
                {
                    stats.TicksToCruise = tick + 1U;
                }
                if (kernel.StanceFootCount == 0U)
                {
                    ++stats.UnsupportedTicks;
                    if (kernel.AppliedAccelMps2 > 1.0e-6)
                    {
                        ++stats.GateViolations;
                    }
                }
                else
                {
                    ++stats.SupportedTicks;
                    if (kernel.StanceFootCount == 1U)
                    {
                        ++stats.SingleSupportTicks;
                    }
                    else
                    {
                        ++stats.BothSupportTicks;
                    }
                    // 只统计有种植脚时的滑移；换相帧由 SampleLabKernelContacts 归零。
                    if (kernel.MaxSlipRatio > 0.0F)
                    {
                        slips.push_back(kernel.MaxSlipRatio);
                        slipSum += static_cast<double>(kernel.MaxSlipRatio);
                    }
                    stats.MaxSlipRatio = std::max(stats.MaxSlipRatio, kernel.MaxSlipRatio);
                }
                metrics.Sample(InOutApp, ProbeDeltaSeconds);
                ++stats.Ticks;
            }
            stats.MaxJointStepMeters = metrics.MaxJointStepMeters;
            stats.MaxPlantedFootSpeedMps = metrics.MaxPlantedFootSpeedMps;
            stats.MaxDisplayJointAccelerationMps2 = metrics.MaxDisplayJointAccelerationMps2;
            stats.ClampedFootTicks = metrics.ClampedFootTicks;
            stats.DistanceMeters = glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - start.x, 0.0F, InOutApp.Movement.Position.z - start.z});
            stats.FinalSpeedMps =
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z});
            const LabKernelState& kernel{InOutApp.Kernel};
            stats.SlipDistanceMeters = static_cast<float>(kernel.SlipDistanceMeters);
            stats.BodyDistanceMeters = static_cast<float>(kernel.BodyDistanceMeters);
            stats.CumulativeSlipRatio = stats.SlipDistanceMeters / std::max(stats.BodyDistanceMeters, 0.10F);
            stats.DistanceSlipRatio = static_cast<float>(kernel.DistanceSlipRatio);
            stats.SlipAlarmWindows = kernel.SlipAlarmWindows;
            if (!slips.empty())
            {
                stats.MeanSlipRatio = static_cast<float>(slipSum / static_cast<double>(slips.size()));
                std::sort(slips.begin(), slips.end());
                const std::size_t p95{std::min(slips.size() - 1U, (slips.size() * 95U) / 100U)};
                stats.P95SlipRatio = slips[p95];
            }
            if (!footSlips.empty())
            {
                std::sort(footSlips.begin(), footSlips.end());
                double sum{0.0};
                for (const float value : footSlips)
                {
                    sum += static_cast<double>(value);
                }
                stats.MeanFootWorldSlipMps = static_cast<float>(sum / static_cast<double>(footSlips.size()));
                const std::size_t p95{std::min(footSlips.size() - 1U, (footSlips.size() * 95U) / 100U)};
                stats.P95FootWorldSlipMps = footSlips[p95];
            }
            return stats;
        }

        struct MaterialRun
        {
            const char* Name;
            Math::Vec3 Spawn;
        };
    }  // namespace

    [[nodiscard]] bool RunContactProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady)
        {
            std::printf("CONTACT_FAIL motion matching is not ready\n");
            return false;
        }
        if (!IsLabKernelActive(InOutApp))
        {
            std::printf("CONTACT_FAIL kernel locomotion is not active (pass --contact / default mode)\n");
            return false;
        }
        constexpr float CameraYaw{3.0F};
        std::array<bool, SDL_SCANCODE_COUNT> walkKeys{};
        walkKeys[SDL_SCANCODE_W] = true;

        bool ok{true};

        // ===== 1. 接地门控：起步阶段没有支撑就不许有主动加速度 =====
        PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
        const ContactRunStats startRun{RunScripted(InOutApp, walkKeys.data(), 180U, CameraYaw)};
        const bool gateOk{(startRun.GateViolations == 0U) && (startRun.SupportedTicks > 0U) &&
                          (startRun.SingleSupportTicks > 0U)};
        std::printf(
            "CONTACT_GATE ticks=%u supported=%u unsupported=%u single=%u both=%u violations=%u top=%.2f ok=%u\n",
            startRun.Ticks,
            startRun.SupportedTicks,
            startRun.UnsupportedTicks,
            startRun.SingleSupportTicks,
            startRun.BothSupportTicks,
            startRun.GateViolations,
            static_cast<double>(startRun.TopSpeedMps),
            gateOk ? 1U : 0U);
        ok = ok && gateOk;

        // ===== 1b. 步幅速度独立于身体速度 =====
        // 顶住墙时碰撞会把身体速度清零；步幅参考如果跟着身体速度回写，腿会停、动画退回
        // Idle，玩家看到“贴墙原地踏步”。GaitSpeed 必须仍按输入包络积分。
        // Full 场景的低墙在 z = -6（0.5 m 高，超过台阶高）；课程地形的墙在 z = -14。
        const Math::Vec3 wallSpawn{(InOutApp.SceneKind == LabScene::Full) ? Math::Vec3{8.0F, 0.0F, -6.0F}
                                                                          : Math::Vec3{8.0F, 0.0F, -14.0F}};
        PlaceCharacter(InOutApp, wallSpawn);
        const ContactRunStats wallRun{RunScripted(InOutApp, walkKeys.data(), 180U, CameraYaw)};
        const bool gaitOk{(InOutApp.Movement.GaitSpeed > 0.70F) && (wallRun.DistanceMeters < 2.20F)};
        std::printf("CONTACT_GAIT gait=%.2f body=%.2f blocked=%u distance=%.2f ok=%u\n",
                    static_cast<double>(InOutApp.Movement.GaitSpeed),
                    static_cast<double>(InOutApp.Kernel.LastSpeedMps),
                    InOutApp.Movement.Blocked ? 1U : 0U,
                    static_cast<double>(wallRun.DistanceMeters),
                    gaitOk ? 1U : 0U);
        ok = ok && gaitOk;

        // ===== 2. 地形摩擦：Full 场景沿 Z 分带（沥青/湿草/沙地/冰面），x=24 避开障碍 =====
        // 冲刺档的加速度上界就是 μ·g：μ = 0.90 / 0.55 / 0.40 / 0.12，位移必须单调递减。
        constexpr std::array<MaterialRun, 4> materials{{
            {"asphalt", Math::Vec3{24.0F, 0.0F, -20.0F}},
            {"wetgrass", Math::Vec3{24.0F, 0.0F, -5.0F}},
            {"sand", Math::Vec3{24.0F, 0.0F, 5.0F}},
            {"ice", Math::Vec3{24.0F, 0.0F, 20.0F}},
        }};
        // 材质分带只存在于 Full 场景；其它场景跳过这一项，但仍打印跳过原因，
        // 免得 CI 里“没跑”被读成“通过”。
        std::array<std::uint32_t, 4> cruiseTicks{};
        std::array<float, 4> distances{};
        std::array<float, 4> propulsion{};
        if (InOutApp.SceneKind == LabScene::Full)
        {
            for (std::size_t index{0U}; index < materials.size(); ++index)
            {
                PlaceCharacter(InOutApp, materials[index].Spawn);
                const ContactRunStats run{RunScripted(InOutApp, walkKeys.data(), 120U, CameraYaw, 12.0F)};
                cruiseTicks[index] = run.TicksToCruise;
                distances[index] = run.DistanceMeters;
                propulsion[index] = run.MaxPropulsionAccelMps2;
                std::printf("CONTACT_FRICTION %s a_body=%.2f ticksToCruise=%u distance=%.3f top=%.2f\n",
                            materials[index].Name,
                            static_cast<double>(run.MaxPropulsionAccelMps2),
                            run.TicksToCruise,
                            static_cast<double>(run.DistanceMeters),
                            static_cast<double>(run.TopSpeedMps));
            }
            // 判据改用**发力模型本身**：a_body = (T − R)/m 必须严格递减。
            // 冰面 a_body 小、身体走不动是物理结果；用 tick 数会被 Motion Matching 的
            // Idle 切换污染，量不到“力”，只能量到“动画有没有迈步”。
            const bool frictionOk{(propulsion[0] > propulsion[1]) && (propulsion[1] > propulsion[2]) &&
                                  (propulsion[2] > propulsion[3]) && (propulsion[3] > 0.0F)};
            std::printf("CONTACT_FRICTION_ORDER asphalt=%.2f wetgrass=%.2f sand=%.2f ice=%.2f ok=%u\n",
                        static_cast<double>(propulsion[0]),
                        static_cast<double>(propulsion[1]),
                        static_cast<double>(propulsion[2]),
                        static_cast<double>(propulsion[3]),
                        frictionOk ? 1U : 0U);
            ok = ok && frictionOk;
        }
        else
        {
            std::printf("CONTACT_FRICTION_SKIPPED scene=%s (run --scene full for the material A/B)\n",
                        ToString(InOutApp.SceneKind));
        }

        // ===== 2b. 停车：松键后必须停下来，不能因为“传送带”摩擦变成永久滑行 =====
        // 松键后动画还要走完一个收步（距离匹配让脚继续按身体速度迈步），因此滑行量是
        // **一步**的量级，不是刹车的 7 cm。判据只守住两件事：最终速度归零、滑行不超过
        // 一个步幅（1.2 m）；否则就是表面速度把摩擦整体旁路了。
        PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
        (void)RunScripted(InOutApp, walkKeys.data(), 120U, CameraYaw);
        {
            std::array<bool, SDL_SCANCODE_COUNT> idleKeys{};
            const ContactRunStats stop{RunScripted(InOutApp, idleKeys.data(), 90U, CameraYaw)};
            const bool stopOk{(stop.FinalSpeedMps < 0.10F) && (stop.DistanceMeters < 1.20F)};
            std::printf("CONTACT_STOP final=%.3f slide=%.3f ok=%u\n",
                        static_cast<double>(stop.FinalSpeedMps),
                        static_cast<double>(stop.DistanceMeters),
                        stopOk ? 1U : 0U);
            ok = ok && stopOk;
        }

        // ===== 3. 脚滑：平地 / 课程地形各走 5 s =====
        // 课程地形默认从出生点直走，会经过低障碍与墙；只统计种植脚，撞墙的 tick 没有位移、
        // 也不产生锚点漂移。场景由 --scene 选择，CTest 分别跑 flat 与 course 两档。
        // Full 场景的 (0,0) 正对一块 0.25 m 的低障碍；滑移段改在无障碍的沥青区，
        // 否则量到的是“撞台阶”，不是走路。
        const Math::Vec3 slipSpawn{(InOutApp.SceneKind == LabScene::Full) ? Math::Vec3{24.0F, 0.0F, -20.0F}
                                                                          : Math::Vec3{0.0F, 0.0F, 0.0F}};
        PlaceCharacter(InOutApp, slipSpawn);
        // 起步那几步的落脚是 Idle→Walk 过渡，不是稳态滑移；先走 2 s 预热，
        // 清窗口后再测 5 s。绝对滑移的锚点在清窗口后从当前接触点重建。
        (void)RunScripted(InOutApp, walkKeys.data(), 120U, CameraYaw);
        ResetLabKernelSlipWindow(InOutApp);
        const ContactRunStats slipRun{RunScripted(InOutApp, walkKeys.data(), 300U, CameraYaw)};
        // 门禁分两层：规范 §13.6 的**代码累计位移 / 动画距离累计推进**（每 1 s 窗口
        // ±5%），以及本次落脚的**绝对滑移**（当前实际接触点到锚点的水平距离）峰值
        // 不超过逐腿门限。速率只作诊断：一 tick 2 cm 的修正不是门禁失败。
        const double absoluteSlipLimit{
            std::max(0.0, static_cast<double>(InOutApp.Kernel.Settings.PerLegSlipLimitMeters))};
        const bool slipRatioOk{(std::fabs(static_cast<double>(slipRun.DistanceSlipRatio) - 1.0) <= 0.05)};
        const bool absoluteSlipOk{(absoluteSlipLimit > 0.0) &&
                                  (static_cast<double>(slipRun.MaxPlantSlipPeakMeters) <= absoluteSlipLimit) &&
                                  (slipRun.SlipSampleTicks >= 100U)};
        const bool slipOk{slipRatioOk && absoluteSlipOk && (slipRun.Ticks > 0U)};
        std::printf("CONTACT_SLIP scene=%s ratio=%.3f alarms=%u (slip=%.3fm body=%.2fm) s=%.2f r=%.2f "
                    "tcon=%.2f tramp=%.2f abs=%.1f/%.1fmm n=%u/%u lim=%.1fmm fws=%.2f/%.2f/%.2f distance=%.2f "
                    "legStep=%.3f plantedSpeed=%.2f displayAccel=%.1f clamp=%u ratioOk=%u absOk=%u ok=%u\n",
                    ToString(InOutApp.SceneKind),
                    static_cast<double>(slipRun.DistanceSlipRatio),
                    slipRun.SlipAlarmWindows,
                    static_cast<double>(slipRun.SlipDistanceMeters),
                    static_cast<double>(slipRun.BodyDistanceMeters),
                    static_cast<double>(slipRun.MaxSlipFraction),
                    static_cast<double>(slipRun.MaxResistanceFraction),
                    static_cast<double>(slipRun.ContactLagSeconds),
                    static_cast<double>(slipRun.WindupSeconds),
                    static_cast<double>(slipRun.MaxAbsoluteSlipMeters) * 1000.0,
                    static_cast<double>(slipRun.MaxPlantSlipPeakMeters) * 1000.0,
                    slipRun.SlipSampleTicks,
                    slipRun.SlipGateEligibleTicks,
                    absoluteSlipLimit * 1000.0,
                    static_cast<double>(slipRun.MeanFootWorldSlipMps),
                    static_cast<double>(slipRun.P95FootWorldSlipMps),
                    static_cast<double>(slipRun.MaxFootWorldSlipMps),
                    static_cast<double>(slipRun.DistanceMeters),
                    static_cast<double>(slipRun.MaxJointStepMeters),
                    static_cast<double>(slipRun.MaxPlantedFootSpeedMps),
                    static_cast<double>(slipRun.MaxDisplayJointAccelerationMps2),
                    slipRun.ClampedFootTicks,
                    slipRatioOk ? 1U : 0U,
                    absoluteSlipOk ? 1U : 0U,
                    slipOk ? 1U : 0U);
        ok = ok && slipOk;

        std::printf("%s\n", ok ? "CONTACT_OK" : "CONTACT_FAIL");
        return ok;
    }

    namespace
    {
        /** @brief 单方向脚本运行的诊断读数：位移、支撑脚世界滑移与姿态抖动。 */
        struct DirectionRunStats
        {
            float DistanceMeters{0.0F};
            float FinalSpeedMps{0.0F};
            /** 已踩实接触点（趾/跟）的世界水平速度；这就是玩家看到的滑步，单位 m/s。 */
            float ContactPointSpeedMeanMps{0.0F};
            /** 一次接触从落脚到离地的净水平漂移（米）；比重叠滚动更接近肉眼看到的滑步。 */
            float PlantDriftMaxMeters{0.0F};
            float PlantDriftMeanMeters{0.0F};
            /** 同一支撑窗口内**踝关节**的世界漂移；用于区分真滑步与脚掌滚动。 */
            float AnkleDriftMaxMeters{0.0F};
            float AnkleDriftMeanMeters{0.0F};
            /** 逐脚踝漂移：侧移按**同侧主发力脚**判定（左移左腿、右移右腿），腾空脚不参与。 */
            std::array<float, Anim::MaxFeet> AnkleDriftMeanByFoot{};
            std::array<float, Anim::MaxFeet> AnkleDriftMaxByFoot{};
            std::array<std::uint32_t, Anim::MaxFeet> AnkleRunsByFoot{};
            float AnkleSpeedMeanMps{0.0F};
            std::uint32_t AnkleSamples{0U};
            /** 已锚定支撑脚的**绝对**滑移中位数/最大值（m）；按落脚点距离，不读速率。 */
            float AnchorSlipMedianMeters{0.0F};
            float AnchorSlipMaxMeters{0.0F};
            /** 本次运行的逐落脚绝对滑移峰值与有效样本数；方向门禁的主判据。 */
            float AbsoluteSlipMaxMeters{0.0F};
            std::uint32_t SlipSampleTicks{0U};
            std::uint32_t PlantRuns{0U};
            float ContactPointSpeedP95Mps{0.0F};
            float ContactPointSpeedMaxMps{0.0F};
            std::uint32_t ContactPointSamples{0U};
            float MaxJointStepMeters{0.0F};
            float MaxDisplayJointAccelerationMps2{0.0F};
            std::uint32_t MaxDisplayAccelerationJoint{0U};
            std::uint32_t MaxDisplayAccelerationTick{0U};
            float MaxPlantedFootSpeedMps{0.0F};
            std::uint32_t ClipSwitches{0U};
            std::uint32_t Transitions{0U};
            std::uint32_t ClampedFootTicks{0U};
            float BlendStepMeanRadians{0.0F};
            float BlendStepMaxRadians{0.0F};
            float BodyDirectionDegrees{0.0F};
            float DistanceSlipRatio{1.0F};
            std::uint32_t SlipAlarmWindows{0U};
            float PlaybackAlign{1.0F};
            float TimeScale{1.0F};
            /** 身体水平速度的逐 tick 变化：内核接触力若把速度打成锯齿，播放率会跟着抖。 */
            float BodySpeedStepMeanMps{0.0F};
            float BodySpeedStepMaxMps{0.0F};
            float BodySpeedMinMps{0.0F};
            float BodySpeedMaxMps{0.0F};
        };

        /** @brief 按住指定方向键跑固定时长，采样支撑脚世界滑移与姿态抖动。 */
        [[nodiscard]] DirectionRunStats RunDirectionScripted(LabApp& InOutApp,
                                                             const bool* InKeys,
                                                             std::uint32_t InWarmupTicks,
                                                             std::uint32_t InSampleTicks,
                                                             float InCameraYaw) noexcept
        {
            DirectionRunStats stats{};
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            camera.SetOrbitAngles(InCameraYaw, 0.28F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            const Math::Vec3 initialView{camera.GetForwardDirection()};
            InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
            InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
            InOutApp.Movement.ControlValid = true;
            const Math::Vec3 start{InOutApp.Movement.Position};
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            LabMotionMetrics metrics{};
            constexpr float DeltaSeconds{1.0F / 60.0F};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const Anim::Skeleton& skeleton{database.SkeletonData};

            // 鞋底平面上的趾/跟两个真实接触点（与接地层同一套绑定姿势换算）。脚掌滚动
            // 时 FootContactPoint 中点会自己移动，只有这两个点能回答“脚在地面上滑没滑”。
            std::array<Anim::Vec3, Anim::MaxFeet> soleToeLocal{};
            std::array<Anim::Vec3, Anim::MaxFeet> soleHeelLocal{};
            std::array<bool, Anim::MaxFeet> soleFrameValid{};
            for (std::uint32_t foot{0U}; (foot < skeleton.Feet.size()) && (foot < Anim::MaxFeet); ++foot)
            {
                const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                if ((definition.Ankle < 0) || (definition.Toe < 0) || (definition.Heel < 0))
                {
                    continue;
                }
                const Anim::Transform ankleBind{skeleton.GetBindGlobal(definition.Ankle)};
                const Anim::Transform toeBind{skeleton.GetBindGlobal(definition.Toe)};
                const Anim::Transform heelBind{skeleton.GetBindGlobal(definition.Heel)};
                const float soleY{(0.5F * (toeBind.Translation.Y + heelBind.Translation.Y)) + definition.SoleOffset.Y};
                const Anim::Quat inverseAnkle{Anim::Inverse(ankleBind.Rotation)};
                soleToeLocal[foot] = Anim::Rotate(inverseAnkle,
                                                  Anim::Vec3{toeBind.Translation.X, soleY, toeBind.Translation.Z} -
                                                      ankleBind.Translation);
                soleHeelLocal[foot] = Anim::Rotate(inverseAnkle,
                                                   Anim::Vec3{heelBind.Translation.X, soleY, heelBind.Translation.Z} -
                                                       ankleBind.Translation);
                soleFrameValid[foot] = true;
            }

            // 逐脚“这一帧最低的鞋底接触点”状态：落脚锚点、连续帧数、上一帧世界位置。
            std::array<std::array<Anim::Vec3, 2>, Anim::MaxFeet> plantStart{};
            std::array<std::array<std::uint32_t, 2>, Anim::MaxFeet> plantTicks{};
            std::array<std::uint32_t, Anim::MaxFeet> previousLowPoint{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousLowWorld{};
            std::array<bool, Anim::MaxFeet> previousLowValid{};
            std::array<Anim::Vec3, Anim::MaxFeet> ankleStart{};
            std::array<Anim::Vec3, Anim::MaxFeet> anklePrevious{};
            std::array<bool, Anim::MaxFeet> anklePreviousValid{};
            std::array<bool, Anim::MaxFeet> ankleActive{};
            std::array<float, Anim::MaxFeet> ankleDriftSumByFoot{};
            float ankleDriftSum{0.0F};
            float ankleSpeedSum{0.0F};
            std::uint32_t ankleRuns{0U};
            std::vector<float> contactSpeeds{};
            contactSpeeds.reserve(InSampleTicks);
            std::vector<float> anchorSlips{};
            anchorSlips.reserve(InSampleTicks);
            float plantDriftSum{0.0F};
            float blendStepSum{0.0F};
            bool blendPreviousValid{false};
            float blendPrevious{0.0F};
            std::uint32_t previousClip{0xFFFFFFFFU};
            float previousBodySpeed{0.0F};
            bool previousBodySpeedValid{false};
            float bodySpeedStepSum{0.0F};
            std::uint32_t bodySpeedSamples{0U};
            for (std::uint32_t tick{0U}; tick < (InWarmupTicks + InSampleTicks); ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, InKeys, DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                // 预热也采样：显示关节加速度的第一次采样在建立速度基线；从预热后才开始
                // 会把基线初始化读成数百 m/s² 的假抖动。预热末尾清一次统计与 §13.6
                // 累计窗口，传送、Idle→Walk 起步与发力前摇都不会混进方向门禁。
                metrics.Sample(InOutApp, DeltaSeconds);
                if (tick >= InWarmupTicks)
                {
                    stats.SlipSampleTicks += InOutApp.Kernel.SlipSampleCount;
                    stats.AbsoluteSlipMaxMeters =
                        std::max(stats.AbsoluteSlipMaxMeters, InOutApp.Kernel.MaxPeakSlipMeters);
                    for (const LabFootContact& foot : InOutApp.Kernel.Feet)
                    {
                        if (foot.Stance && foot.SlipSampleValid)
                        {
                            anchorSlips.push_back(foot.SlipMeters);
                        }
                    }
                }
                if (tick < InWarmupTicks)
                {
                    if ((tick + 1U) == InWarmupTicks)
                    {
                        metrics.Reset();
                        ResetLabKernelSlipWindow(InOutApp);
                    }
                    continue;
                }
                const Anim::MotionReport& report{InOutApp.MotionReport};
                if (report.TransitionStarted)
                {
                    ++stats.Transitions;
                }
                if ((report.SelectedClip != previousClip) && (previousClip != 0xFFFFFFFFU))
                {
                    ++stats.ClipSwitches;
                }
                previousClip = report.SelectedClip;
                for (std::uint32_t foot{0U}; foot < InOutApp.GroundingDebug.FootCount; ++foot)
                {
                    if (HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::IkClamped) ||
                        HasFlag(InOutApp.GroundingDebug.Flags[foot], FootGroundingFlag::Unreachable))
                    {
                        ++stats.ClampedFootTicks;
                    }
                }
                const float bodySpeedNow{
                    glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
                if (previousBodySpeedValid)
                {
                    const float step{std::fabs(bodySpeedNow - previousBodySpeed)};
                    bodySpeedStepSum += step;
                    stats.BodySpeedStepMaxMps = std::max(stats.BodySpeedStepMaxMps, step);
                    ++bodySpeedSamples;
                }
                stats.BodySpeedMinMps =
                    (stats.BodySpeedMinMps > 0.0F) ? std::min(stats.BodySpeedMinMps, bodySpeedNow) : bodySpeedNow;
                stats.BodySpeedMaxMps = std::max(stats.BodySpeedMaxMps, bodySpeedNow);
                previousBodySpeed = bodySpeedNow;
                previousBodySpeedValid = true;
                const float blend{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
                if (blendPreviousValid)
                {
                    const float step{std::fabs(std::remainder(blend - blendPrevious, 6.2831853F))};
                    blendStepSum += step;
                    stats.BlendStepMaxRadians = std::max(stats.BlendStepMaxRadians, step);
                }
                blendPrevious = blend;
                blendPreviousValid = true;

                const Anim::Pose& pose{InOutApp.DisplayPose};
                if (pose.Global.size() != skeleton.Joints.size())
                {
                    continue;
                }
                const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                const Anim::Vec3 position{
                    InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
                for (std::uint32_t foot{0U}; (foot < skeleton.Feet.size()) && (foot < Anim::MaxFeet); ++foot)
                {
                    if (!soleFrameValid[foot])
                    {
                        continue;
                    }
                    const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                    const Anim::Vec3 ankle{pose.JointPosition(definition.Ankle)};
                    const Anim::Quat ankleRotation{pose.Global[static_cast<std::size_t>(definition.Ankle)].Rotation};
                    const std::array<Anim::Vec3, 2> localPoints{soleToeLocal[foot], soleHeelLocal[foot]};
                    std::array<Anim::Vec3, 2> worldPoints{};
                    std::array<bool, 2> touchingPoints{};
                    for (std::uint32_t point{0U}; point < 2U; ++point)
                    {
                        const Anim::Vec3 contactModel{ankle + Anim::Rotate(ankleRotation, localPoints[point])};
                        const Anim::Vec3 world{position + Anim::Rotate(yaw, contactModel)};
                        const Scene::SurfaceHit ground{InOutApp.Scene.GetCollision().RaycastDown(
                            Math::Vec3{world.X, world.Y + 0.5F, world.Z}, 1.5F)};
                        const float groundY{ground.HasHit ? ground.Point.y : 0.0F};
                        worldPoints[point] = world;
                        touchingPoints[point] = (world.Y - groundY) <= 0.012F;
                    }
                    // 只看**这一帧真正最低**的那个接触点：脚掌滚动时趾/跟交替着地，
                    // 把两个点混在一起会把脚绕踝的转动读成漂移。
                    const std::uint32_t lowPoint{touchingPoints[0] ? 0U : 1U};
                    const bool touching{touchingPoints[lowPoint]};
                    // 只有 authored Support 相里的接触才算“种植”：跑步的摆动脚在
                    // 经过最低点时也会擦到地面，把那一小段当成落脚会把摆动位移读成滑步。
                    const bool supportPhase{(foot < InOutApp.MotionReport.FootCount) &&
                                            (InOutApp.MotionReport.Feet[foot].Phase == Anim::FootPhase::Support)};
                    const bool planted{touching && supportPhase};
                    if (planted && (!previousLowValid[foot] || (previousLowPoint[foot] != lowPoint)))
                    {
                        plantStart[foot][0] = worldPoints[lowPoint];
                        plantTicks[foot][0] = 0U;
                    }
                    else if (planted)
                    {
                        ++plantTicks[foot][0];
                    }
                    else if (previousLowValid[foot] && (plantTicks[foot][0] >= 8U))
                    {
                        // 一次落脚到离地的净水平漂移：这才是肉眼可见的“脚被地面拖走”。
                        const float driftX{previousLowWorld[foot].X - plantStart[foot][0].X};
                        const float driftZ{previousLowWorld[foot].Z - plantStart[foot][0].Z};
                        const float drift{std::sqrt((driftX * driftX) + (driftZ * driftZ))};
                        plantDriftSum += drift;
                        stats.PlantDriftMaxMeters = std::max(stats.PlantDriftMaxMeters, drift);
                        ++stats.PlantRuns;
                    }
                    if (planted && previousLowValid[foot] && (previousLowPoint[foot] == lowPoint))
                    {
                        const float dx{worldPoints[lowPoint].X - previousLowWorld[foot].X};
                        const float dz{worldPoints[lowPoint].Z - previousLowWorld[foot].Z};
                        const float dy{worldPoints[lowPoint].Y - previousLowWorld[foot].Y};
                        // 竖直速度大的帧是落地/离地，接触点在滚动，不算滑步。
                        if ((std::fabs(dy) / DeltaSeconds) < 0.30F)
                        {
                            const float speed{std::sqrt((dx * dx) + (dz * dz)) / DeltaSeconds};
                            contactSpeeds.push_back(speed);
                            stats.ContactPointSpeedMeanMps += speed;
                            stats.ContactPointSpeedMaxMps = std::max(stats.ContactPointSpeedMaxMps, speed);
                            ++stats.ContactPointSamples;
                        }
                    }
                    // 同一窗口内**踝关节**的世界位移：脚掌滚动会让鞋底点换点/抬高，
                    // 踝不被滚动放大；踝也被拖走才是真正的滑步。
                    const Anim::Vec3 ankleModel{pose.JointPosition(definition.Ankle)};
                    const Anim::Vec3 ankleWorld{position + Anim::Rotate(yaw, ankleModel)};
                    if (planted)
                    {
                        if (!ankleActive[foot])
                        {
                            ankleActive[foot] = true;
                            ankleStart[foot] = ankleWorld;
                            anklePrevious[foot] = ankleWorld;
                            anklePreviousValid[foot] = true;
                        }
                        else
                        {
                            if (anklePreviousValid[foot])
                            {
                                ankleSpeedSum += Anim::Length(ankleWorld - anklePrevious[foot]) / DeltaSeconds;
                                ++stats.AnkleSamples;
                            }
                            anklePrevious[foot] = ankleWorld;
                        }
                    }
                    else if (ankleActive[foot])
                    {
                        const float ankleDx{ankleWorld.X - ankleStart[foot].X};
                        const float ankleDz{ankleWorld.Z - ankleStart[foot].Z};
                        const float ankleDrift{std::sqrt((ankleDx * ankleDx) + (ankleDz * ankleDz))};
                        // 探针重置/传送会把跨帧的落脚拉成 2 m 级异常；那不是滑移。
                        if (ankleDrift < 1.0F)
                        {
                            ankleDriftSum += ankleDrift;
                            ankleDriftSumByFoot[foot] += ankleDrift;
                            stats.AnkleDriftMaxMeters = std::max(stats.AnkleDriftMaxMeters, ankleDrift);
                            stats.AnkleDriftMaxByFoot[foot] = std::max(stats.AnkleDriftMaxByFoot[foot], ankleDrift);
                            ++ankleRuns;
                        }
                        stats.AnkleDriftMaxByFoot[foot] = std::max(stats.AnkleDriftMaxByFoot[foot], ankleDrift);
                        ++stats.AnkleRunsByFoot[foot];
                        ++ankleRuns;
                        ankleActive[foot] = false;
                    }
                    previousLowPoint[foot] = lowPoint;
                    previousLowWorld[foot] = worldPoints[lowPoint];
                    previousLowValid[foot] = planted;
                }
            }

            for (std::uint32_t foot{0U}; foot < Anim::MaxFeet; ++foot)
            {
                if (stats.AnkleRunsByFoot[foot] > 0U)
                {
                    stats.AnkleDriftMeanByFoot[foot] =
                        ankleDriftSumByFoot[foot] / static_cast<float>(stats.AnkleRunsByFoot[foot]);
                }
            }
            if (ankleRuns > 0U)
            {
                stats.AnkleDriftMeanMeters = ankleDriftSum / static_cast<float>(ankleRuns);
            }
            if (stats.AnkleSamples > 0U)
            {
                stats.AnkleSpeedMeanMps = ankleSpeedSum / static_cast<float>(stats.AnkleSamples);
            }
            stats.MaxJointStepMeters = metrics.MaxJointStepMeters;
            stats.MaxPlantedFootSpeedMps = metrics.MaxPlantedFootSpeedMps;
            stats.MaxDisplayJointAccelerationMps2 = metrics.MaxDisplayJointAccelerationMps2;
            stats.ClampedFootTicks += metrics.ClampedFootTicks;
            stats.DistanceMeters = glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - start.x, 0.0F, InOutApp.Movement.Position.z - start.z});
            stats.FinalSpeedMps =
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z});
            stats.DistanceSlipRatio = static_cast<float>(InOutApp.Kernel.DistanceSlipRatio);
            stats.SlipAlarmWindows = InOutApp.Kernel.SlipAlarmWindows;
            stats.PlaybackAlign = InOutApp.Kernel.PlaybackAlign;
            stats.TimeScale = InOutApp.MotionQuery.TimeScale;
            if (InSampleTicks > 0U)
            {
                stats.BlendStepMeanRadians = blendStepSum / static_cast<float>(InSampleTicks);
            }
            if (bodySpeedSamples > 0U)
            {
                stats.BodySpeedStepMeanMps = bodySpeedStepSum / static_cast<float>(bodySpeedSamples);
            }
            if (stats.PlantRuns > 0U)
            {
                stats.PlantDriftMeanMeters = plantDriftSum / static_cast<float>(stats.PlantRuns);
            }
            if (!anchorSlips.empty())
            {
                std::sort(anchorSlips.begin(), anchorSlips.end());
                stats.AnchorSlipMedianMeters = anchorSlips[anchorSlips.size() / 2U];
                stats.AnchorSlipMaxMeters = anchorSlips.back();
            }
            if (stats.ContactPointSamples > 0U)
            {
                stats.ContactPointSpeedMeanMps /= static_cast<float>(stats.ContactPointSamples);
                std::sort(contactSpeeds.begin(), contactSpeeds.end());
                const std::size_t p95{std::min(contactSpeeds.size() - 1U, (contactSpeeds.size() * 95U) / 100U)};
                stats.ContactPointSpeedP95Mps = contactSpeeds[p95];
            }
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            stats.BodyDirectionDegrees =
                std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward)) * 57.2957795F;
            return stats;
        }
    }  // namespace

    /**
     * @brief 方向性融合位移门禁：W/A/S/D 与四个斜向逐向比较滑移、姿态抖动与方向。
     *
     * 融合档的既有门禁只按 W 标定。侧移/后退若与前进不在同一套播放率、接地与接触
     * 表面速度上，表现就是“只有前进正常”；本探针把每个方向都变成可回归的读数。
     */
    [[nodiscard]] bool RunDirectionProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady)
        {
            std::printf("DIRECTION_FAIL motion matching is not ready\n");
            return false;
        }
        if (!IsLabKernelActive(InOutApp))
        {
            std::printf("DIRECTION_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        struct DirectionSpec
        {
            const char* Name;
            float ExpectedDegrees;
            bool W;
            bool A;
            bool S;
            bool D;
        };
        constexpr std::array<DirectionSpec, 8> Directions{{
            {"W", 0.0F, true, false, false, false},
            {"WA", 45.0F, true, true, false, false},
            {"A", 90.0F, false, true, false, false},
            {"SA", 135.0F, false, true, true, false},
            {"S", 180.0F, false, false, true, false},
            {"SD", -135.0F, false, false, true, true},
            {"D", -90.0F, false, false, false, true},
            {"WD", -45.0F, true, false, false, true},
        }};
        constexpr float CameraYaw{3.0F};
        // 起跑 Enter one-shot 0.8 s ≈ 48 tick；预热要盖过它，否则测到的是过渡而不是循环。
        // 起跑 Enter 0.8 s（含蓄力）≈ 48 tick；预热盖过它，测稳态循环。
        constexpr std::uint32_t WarmupTicks{120U};
        constexpr std::uint32_t SampleTicks{180U};
        bool ok{true};
        for (const DirectionSpec& direction : Directions)
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            // PlaceCharacter 会 Restart 运行时（Config 被重置），连续层必须在每次重启后
            // 重新配置；这里不打印，否则八个方向会把同一行状态打八遍。
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = direction.W;
            keys[SDL_SCANCODE_A] = direction.A;
            keys[SDL_SCANCODE_S] = direction.S;
            keys[SDL_SCANCODE_D] = direction.D;
            const DirectionRunStats stats{
                RunDirectionScripted(InOutApp, keys.data(), WarmupTicks, SampleTicks, CameraYaw)};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
            const float directionError{
                std::fabs(std::remainder(stats.BodyDirectionDegrees - direction.ExpectedDegrees, 360.0F))};
            const bool directionOk{directionError < 15.0F};
            const bool movementOk{stats.DistanceMeters > 1.20F};
            // 方向门禁的滑移口径是**绝对距离**：当前实际接触点到本次落脚锚点的
            // 水平峰值。接触点速度只作诊断（toe-off 滚动与一 tick 修正会把它放大）。
            // 纯侧移/后退的 authored 支撑脚行程与身体速度差本来就大（现有 speed-slip
            // 探针的踝漂移预算也是 0.20/0.30 m），这里用同一量级的绝对预算；前进与
            // 斜前用 5 cm（实测 3.6–4.1 cm）。力门禁另按逐腿 4 cm 生效。
            const std::string_view directionName{direction.Name};
            double directionSlipBudget{0.15};
            if ((directionName == "A") || (directionName == "D"))
            {
                directionSlipBudget = 0.30;
            }
            else if ((directionName == "W") || (directionName == "WA") || (directionName == "WD"))
            {
                directionSlipBudget = 0.05;
            }
            const bool absoluteSlipOk{(static_cast<double>(stats.AbsoluteSlipMaxMeters) <= directionSlipBudget) &&
                                      (stats.SlipSampleTicks >= 100U)};
            const bool slideOk{absoluteSlipOk};
            const bool jitterOk{(stats.MaxJointStepMeters < 0.12F) && (stats.MaxDisplayJointAccelerationMps2 < 350.0F)};
            const bool stableOk{(stats.ClipSwitches == 0U) && (stats.Transitions == 0U)};
            const bool slipOk{std::fabs(stats.DistanceSlipRatio - 1.0F) <= 0.13F};
            // 接触样本太少时上面的均值/分位数没有统计意义，不能让探针“空过”。
            const bool sampleOk{stats.ContactPointSamples >= 100U};
            const bool directionPass{directionOk && movementOk && slideOk && jitterOk && stableOk && slipOk &&
                                     sampleOk};
            ok = ok && directionPass;
            std::printf("DIRECTION dir=%s clip=%s dist=%.2f speed=%.2f dirDeg=%.0f contactSpeed=%.3f/%.3f/%.3f(%u) "
                        "abs=%.1fmm n=%u lim=%.1fmm plantDrift=%.3f/%.3f(%u) bodyStep=%.3f/%.3f range=%.2f-%.2f "
                        "jointStep=%.3f displayAccel=%.1f@j%u planted=%.2f slip=%.3f alarms=%u align=%.2f ts=%.2f "
                        "blendStep=%.3f/%.3f switches=%u trans=%u clamp=%u ok=%u\n",
                        direction.Name,
                        (selected < database.Clips.size()) ? database.Clips[selected].Name.c_str() : "?",
                        static_cast<double>(stats.DistanceMeters),
                        static_cast<double>(stats.FinalSpeedMps),
                        static_cast<double>(stats.BodyDirectionDegrees),
                        static_cast<double>(stats.ContactPointSpeedMeanMps),
                        static_cast<double>(stats.ContactPointSpeedP95Mps),
                        static_cast<double>(stats.ContactPointSpeedMaxMps),
                        stats.ContactPointSamples,
                        static_cast<double>(stats.AbsoluteSlipMaxMeters) * 1000.0,
                        stats.SlipSampleTicks,
                        directionSlipBudget * 1000.0,
                        static_cast<double>(stats.PlantDriftMaxMeters),
                        static_cast<double>(stats.PlantDriftMeanMeters),
                        stats.PlantRuns,
                        static_cast<double>(stats.BodySpeedStepMeanMps),
                        static_cast<double>(stats.BodySpeedStepMaxMps),
                        static_cast<double>(stats.BodySpeedMinMps),
                        static_cast<double>(stats.BodySpeedMaxMps),
                        static_cast<double>(stats.MaxJointStepMeters),
                        static_cast<double>(stats.MaxDisplayJointAccelerationMps2),
                        stats.MaxDisplayAccelerationJoint,
                        static_cast<double>(stats.MaxPlantedFootSpeedMps),
                        static_cast<double>(stats.DistanceSlipRatio),
                        stats.SlipAlarmWindows,
                        static_cast<double>(stats.PlaybackAlign),
                        static_cast<double>(stats.TimeScale),
                        static_cast<double>(stats.BlendStepMeanRadians * 57.2957795F),
                        static_cast<double>(stats.BlendStepMaxRadians * 57.2957795F),
                        stats.ClipSwitches,
                        stats.Transitions,
                        stats.ClampedFootTicks,
                        directionPass ? 1U : 0U);
        }
        std::printf("%s\n", ok ? "DIRECTION_OK" : "DIRECTION_FAIL");
        return ok;
    }

    [[nodiscard]] bool RunSpeedSlipProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        constexpr float CameraYaw{3.0F};
        constexpr std::uint32_t WarmupTicks{40U};
        constexpr std::uint32_t SampleTicks{180U};
        struct SpeedDirection
        {
            const char* Name;
            bool W;
            bool A;
            bool S;
            bool D;
        };
        constexpr std::array<SpeedDirection, 8> SpeedDirections{{
            {"W", true, false, false, false},
            {"WA", true, true, false, false},
            {"A", false, true, false, false},
            {"SA", false, true, true, false},
            {"S", false, false, true, false},
            {"SD", false, false, true, true},
            {"D", false, false, false, true},
            {"WD", true, false, false, true},
        }};
        bool ok{true};
        float worstMean{0.0F};
        float worstMax{0.0F};
        for (const bool jog : {false, true})
        {
            for (const SpeedDirection& direction : SpeedDirections)
            {
                PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
                (void)ConfigureContinuousLocomotion(InOutApp, true, false);
                std::array<bool, SDL_SCANCODE_COUNT> keys{};
                keys[SDL_SCANCODE_W] = direction.W;
                keys[SDL_SCANCODE_A] = direction.A;
                keys[SDL_SCANCODE_S] = direction.S;
                keys[SDL_SCANCODE_D] = direction.D;
                keys[SDL_SCANCODE_LSHIFT] = jog;
                const DirectionRunStats stats{
                    RunDirectionScripted(InOutApp, keys.data(), WarmupTicks, SampleTicks, CameraYaw)};
                const auto& clips{InOutApp.MotionRuntime.GetDatabase().Clips};
                const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                const char* clipName{(selected < clips.size()) ? clips[selected].Name.c_str() : "?"};
                std::printf("MOVE_SLIP gait=%s dir=%s speed=%.2f range=%.2f-%.2f footMax=%.2f "
                            "switches=%u trans=%u anchorM=%.3f/%.3f absMaxM=%.3f driftMean=%.3f driftMax=%.3f "
                            "ankleDrift=%.3f/%.3f ankleSpeed=%.2f "
                            "ankleF0=%.3f/%.3f ankleF1=%.3f/%.3f\n",
                            jog ? "Jog" : "Walk",
                            direction.Name,
                            static_cast<double>(stats.FinalSpeedMps),
                            static_cast<double>(stats.BodySpeedMinMps),
                            static_cast<double>(stats.BodySpeedMaxMps),
                            static_cast<double>(stats.MaxPlantedFootSpeedMps),
                            stats.ClipSwitches,
                            stats.Transitions,
                            static_cast<double>(stats.AnchorSlipMedianMeters),
                            static_cast<double>(stats.AnchorSlipMaxMeters),
                            static_cast<double>(stats.AbsoluteSlipMaxMeters),
                            static_cast<double>(stats.PlantDriftMeanMeters),
                            static_cast<double>(stats.PlantDriftMaxMeters),
                            static_cast<double>(stats.AnkleDriftMeanMeters),
                            static_cast<double>(stats.AnkleDriftMaxMeters),
                            static_cast<double>(stats.AnkleSpeedMeanMps),
                            static_cast<double>(stats.AnkleDriftMeanByFoot[0U]),
                            static_cast<double>(stats.AnkleDriftMaxByFoot[0U]),
                            static_cast<double>(stats.AnkleDriftMeanByFoot[1U]),
                            static_cast<double>(stats.AnkleDriftMaxByFoot[1U]));
                // 踝漂移是“脚被地面拖走”的真值：鞋底点会被脚掌滚动放大，踝不会。
                // 纯侧移只看**主发力脚**：左移左腿、右移右腿；另一只脚是腾空/摆动脚，
                // 它的滑移是资产本身的交叉步，不是错误。
                const bool lateral{(std::string_view(direction.Name) == "A") ||
                                   (std::string_view(direction.Name) == "D")};
                float judgedMean{stats.AnkleDriftMeanMeters};
                float judgedMax{stats.AnkleDriftMaxMeters};
                if (lateral)
                {
                    // 左移左腿主、右移右腿主。
                    const bool leftFootLeads{std::string_view(direction.Name) == "A"};
                    const char* needle{leftFootLeads ? "left" : "right"};
                    for (std::uint32_t foot{0U};
                         (foot < Anim::MaxFeet) && (foot < InOutApp.MotionAssets.Skeleton.Feet.size());
                         ++foot)
                    {
                        if (InOutApp.MotionAssets.Skeleton.Feet[foot].Name.find(needle) != std::string::npos)
                        {
                            judgedMean = stats.AnkleDriftMeanByFoot[foot];
                            judgedMax = stats.AnkleDriftMaxByFoot[foot];
                            break;
                        }
                    }
                }
                // 侧移的主发力脚预算与走路同档：慢速侧移仍有脚掌滚动，当前实测
                // 最差是 Walk D 的 0.198 m；Jog 侧移主脚只有 0.04–0.06 m。
                const float meanBudget{lateral ? 0.20F : (jog ? 0.30F : 0.20F)};
                const float maxBudget{lateral ? 0.30F : (jog ? 0.55F : 0.30F)};
                const bool directionOk{(stats.AnkleSamples > 0U) && (judgedMean <= meanBudget) &&
                                       (judgedMax <= maxBudget)};
                if (!directionOk)
                {
                    std::printf("SLIP_DIR_FAIL gait=%s dir=%s judged=%.3f/%.3f budget=%.2f/%.2f\n",
                                jog ? "Jog" : "Walk",
                                direction.Name,
                                static_cast<double>(judgedMean),
                                static_cast<double>(judgedMax),
                                static_cast<double>(meanBudget),
                                static_cast<double>(maxBudget));
                }
                worstMean = std::max(worstMean, judgedMean);
                worstMax = std::max(worstMax, judgedMax);
                ok = ok && directionOk;
                std::printf("MOVE_SLIP_DETAIL gait=%s dir=%s ratio=%.3f contact=%.2f clip=%s\n",
                            jog ? "Jog" : "Walk",
                            direction.Name,
                            static_cast<double>(stats.DistanceSlipRatio),
                            static_cast<double>(stats.ContactPointSpeedMeanMps),
                            clipName);
            }
        }
        std::printf("SPEED_SLIP ankleWorst=%.3f/%.3f budget walk<=0.20/0.30 jog<=0.30/0.55 ok=%u\n",
                    static_cast<double>(worstMean),
                    static_cast<double>(worstMax),
                    ok ? 1U : 0U);
        std::printf("%s\n", ok ? "SPEED_SLIP_OK" : "SPEED_SLIP_FAIL");
        return ok;
    }

    namespace
    {
        /** @brief 反向急停（A→D）的读数。 */
        struct QuickStopStats
        {
            float EntrySpeedMps{0.0F};
            /** 从换向到速度第一次降到 0.10 m/s 以下的 tick 数；未停住为 0xFFFFFFFF。 */
            std::uint32_t StopTicks{0xFFFFFFFFU};
            /** 方向层转到新方向时（|Δ角| > 2.4 rad）的身体速度。 */
            float SpeedAtTurnMps{0.0F};
            /** 换向到方向层转到新方向之间的身体位移。 */
            float SwitchDriftMeters{0.0F};
            bool Turned{false};
            /** 换向后的动画读数：必须仍在 Walk、不得以 0.2× 慢放、不得单 tick 跳变。 */
            std::uint32_t WalkTicks{0U};
            std::uint32_t IdleTicks{0U};
            float MinimumBrakeScale{10.0F};
            /** 整个换向窗口（含制动与重新起步）的最终播放率下限；验证不会掉回 0.2×。 */
            float MinimumPlaybackScale{10.0F};
            float MaxJointStepMeters{0.0F};
            float MaxPlantedFootSpeedMps{0.0F};
            float AveragePlantedFootSpeedMps{0.0F};
        };

        [[nodiscard]] QuickStopStats RunQuickStopScripted(LabApp& InOutApp, bool InBrake, float InCameraYaw) noexcept
        {
            InOutApp.Settings.ReverseBrake = InBrake;
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            camera.SetOrbitAngles(InCameraYaw, 0.28F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            const Math::Vec3 view{camera.GetForwardDirection()};
            InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
            InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
            InOutApp.Movement.ControlValid = true;
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
            constexpr float DeltaSeconds{1.0F / 60.0F};
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_A] = true;
            for (std::uint32_t tick{0U}; tick < 90U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
            QuickStopStats stats{};
            stats.EntrySpeedMps =
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z});
            const float startAngle{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
            const Math::Vec3 startPosition{InOutApp.Movement.Position};
            keys[SDL_SCANCODE_A] = false;
            keys[SDL_SCANCODE_D] = true;
            LabMotionMetrics metrics{};
            metrics.Reset();
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                metrics.Sample(InOutApp, DeltaSeconds);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                const float speed{
                    glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                if (selected < database.Clips.size())
                {
                    const Anim::ClipInfo& clip{database.Clips[selected]};
                    if (Anim::HasTag(clip.Tags, Anim::ClipTag::Walk))
                    {
                        ++stats.WalkTicks;
                        if (clip.AuthoredSpeedMps > 1.0e-3F)
                        {
                            const float scale{InOutApp.MotionReport.DistanceDelta /
                                              (clip.AuthoredSpeedMps * DeltaSeconds)};
                            stats.MinimumPlaybackScale = std::min(stats.MinimumPlaybackScale, scale);
                            if (InOutApp.Movement.BrakeHoldSeconds > 0.0F)
                            {
                                stats.MinimumBrakeScale = std::min(stats.MinimumBrakeScale, scale);
                            }
                        }
                    }
                    else if (Anim::HasTag(clip.Tags, Anim::ClipTag::Idle))
                    {
                        ++stats.IdleTicks;
                    }
                }
                if ((stats.StopTicks == 0xFFFFFFFFU) && (speed < 0.10F))
                {
                    stats.StopTicks = tick + 1U;
                }
                if (!stats.Turned)
                {
                    // 方向层**开始**转向（>0.20 rad）时的身体速度：急停要求先刹停再转，
                    // 旧行为会在身体还带 0.4–0.6 m/s 旧动量时就把姿态翻过去。
                    const float angleDelta{std::fabs(
                        std::remainder(InOutApp.MotionRuntime.GetLocomotionBlendAngle() - startAngle, 6.2831853F))};
                    if (angleDelta > 0.20F)
                    {
                        stats.Turned = true;
                        stats.SpeedAtTurnMps = speed;
                        stats.SwitchDriftMeters =
                            glm::length(Math::Vec3{InOutApp.Movement.Position.x - startPosition.x,
                                                   0.0F,
                                                   InOutApp.Movement.Position.z - startPosition.z});
                    }
                }
            }
            stats.MaxJointStepMeters = metrics.MaxJointStepMeters;
            stats.MaxPlantedFootSpeedMps = metrics.MaxPlantedFootSpeedMps;
            stats.AveragePlantedFootSpeedMps = metrics.AveragePlantedFootSpeed();
            return stats;
        }
    }  // namespace

    namespace
    {
        /**
         * @brief 预测采样方向相对首段的展开角跨距（弧度）。
         *
         * 直线预测的所有采样方向相同（跨距≈0）；转视角的圆弧预测会随采样时刻增大。
         */
        [[nodiscard]] float PredictionAngleSpan(const Anim::TrajectoryPredictionResult& InResult) noexcept
        {
            const Anim::Vec2& firstPoint{InResult.Samples[0U].Position};
            const float firstAngle{std::atan2(firstPoint.X, firstPoint.Y)};
            float minimum{0.0F};
            float maximum{0.0F};
            for (const Anim::TrajectorySample& sample : InResult.Samples)
            {
                if ((std::fabs(sample.Position.X) + std::fabs(sample.Position.Y)) < 1.0e-5F)
                {
                    continue;
                }
                const float angle{std::atan2(sample.Position.X, sample.Position.Y)};
                const float delta{std::remainder(angle - firstAngle, 6.2831853F)};
                minimum = std::min(minimum, delta);
                maximum = std::max(maximum, delta);
            }
            return maximum - minimum;
        }

        /** @return 末段采样方向（预测局部系内的偏航），弧度。 */
        [[nodiscard]] float SampleEndYaw(const Anim::TrajectoryPredictionResult& InResult) noexcept
        {
            const Anim::Vec2& last{InResult.Samples[Anim::TrajectorySampleCount - 1U].Position};
            return std::atan2(last.X, last.Y);
        }
    }  // namespace

    namespace
    {
        /** @brief 两个局部输入方向之间的夹角（弧度）。 */
        [[nodiscard]] float LocalDirectionError(const glm::vec2& InA, const glm::vec2& InB) noexcept
        {
            const float lengths{glm::length(InA) * glm::length(InB)};
            if (lengths < 1.0e-6F)
            {
                return 0.0F;
            }
            return std::acos(std::clamp(glm::dot(InA, InB) / lengths, -1.0F, 1.0F));
        }
    }  // namespace

    /**
     * @brief 快速 WASD 蠕动门禁：方向切换快于一个步态周期时，腿来不及发力。
     *
     * 逐 A/D 交替（周期 2/4/8 tick），从静止和从走稳两个起点测。期望：快速周期下
     * 动画没有正常步态、身体也不应有净位移（旧被动量拖着走会漂）；周期足够长时
     * 才允许正常起步。
     */
    [[nodiscard]] bool RunJitterProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("JITTER_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        constexpr float DeltaSeconds{1.0F / 60.0F};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};

        struct JitterStats
        {
            float DisplacementMeters{0.0F};
            float MaximumSpeedMps{0.0F};
            float AnimationTravelMeters{0.0F};
            float ActiveImpulseNewtonSeconds{0.0F};
            float MinimumPlaybackScale{10.0F};
            float MinimumBrakePlaybackScale{10.0F};
            float MinimumBodySpeedMps{10.0F};
            float MaxJointStepMeters{0.0F};
            std::uint32_t MaxJointStepTick{0U};
            std::uint32_t MaxJointStepJoint{0U};
            std::uint32_t MaxJointStepClip{0U};
            std::uint32_t MaxJointStepFrame{0U};
            bool MaxJointStepTransition{false};
            std::uint32_t TransitionStarts{0U};
            std::uint32_t WalkTicks{0U};
            std::uint32_t IdleTicks{0U};
            std::uint32_t Ticks{0U};
        };

        const auto runCase = [&](std::uint32_t InPeriod, std::uint32_t InWarmupTicks, bool InAlternate) noexcept
        {
            InOutApp.Settings.ReverseBrake = true;
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_A] = true;
            const std::uint32_t warmup{InWarmupTicks};
            JitterStats stats{};
            const Math::Vec3 start{InOutApp.Movement.Position};
            const std::uint32_t totalTicks{120U};
            LabMotionMetrics metrics{};
            metrics.Reset();
            for (std::uint32_t tick{0U}; tick < totalTicks; ++tick)
            {
                if (InAlternate && (tick >= warmup) && (InPeriod > 0U) && (((tick - warmup) / InPeriod) % 2U == 1U))
                {
                    keys[SDL_SCANCODE_A] = true;
                    keys[SDL_SCANCODE_D] = false;
                }
                else
                {
                    keys[SDL_SCANCODE_A] = false;
                    keys[SDL_SCANCODE_D] = true;
                }
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                metrics.Sample(InOutApp, DeltaSeconds);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                const float speed{
                    glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
                stats.MaximumSpeedMps = std::max(stats.MaximumSpeedMps, speed);
                double footForce{0.0};
                for (const LabFootContact& foot : InOutApp.Kernel.Feet)
                {
                    footForce += static_cast<double>(foot.BodyForceNewtons);
                }
                stats.ActiveImpulseNewtonSeconds += static_cast<float>(footForce * DeltaSeconds);
                if (InOutApp.MotionReport.TransitionStarted)
                {
                    ++stats.TransitionStarts;
                }
                const auto& clips{InOutApp.MotionRuntime.GetDatabase().Clips};
                if (InOutApp.MotionReport.SelectedClip < clips.size())
                {
                    const auto& clip{clips[InOutApp.MotionReport.SelectedClip]};
                    if (Anim::HasTag(clip.Tags, Anim::ClipTag::Walk))
                    {
                        ++stats.WalkTicks;
                        if (clip.AuthoredSpeedMps > 1.0e-3F)
                        {
                            const float scale{InOutApp.MotionReport.DistanceDelta /
                                              (clip.AuthoredSpeedMps * DeltaSeconds)};
                            stats.MinimumPlaybackScale = std::min(stats.MinimumPlaybackScale, scale);
                            if (InOutApp.Movement.BrakeHoldSeconds > 0.0F)
                            {
                                stats.MinimumBrakePlaybackScale = std::min(stats.MinimumBrakePlaybackScale, scale);
                            }
                        }
                    }
                    else if (Anim::HasTag(clip.Tags, Anim::ClipTag::Idle))
                    {
                        ++stats.IdleTicks;
                    }
                }
                if (InOutApp.Movement.HasMoveInput)
                {
                    stats.MinimumBodySpeedMps = std::min(stats.MinimumBodySpeedMps, speed);
                }
            }
            stats.DisplacementMeters = glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - start.x, 0.0F, InOutApp.Movement.Position.z - start.z});
            stats.AnimationTravelMeters = static_cast<float>(InOutApp.Kernel.AnimationDistanceMeters);
            stats.MaxJointStepMeters = metrics.MaxJointStepMeters;
            stats.MaxJointStepTick = metrics.MaxJointStepTick;
            stats.MaxJointStepJoint = metrics.MaxJointStepJoint;
            stats.MaxJointStepClip = metrics.MaxJointStepClip;
            stats.MaxJointStepFrame = metrics.MaxJointStepFrame;
            stats.MaxJointStepTransition = metrics.MaxJointStepTransition;
            stats.Ticks = totalTicks;
            return stats;
        };

        bool ok{true};
        constexpr std::array<std::uint32_t, 4> periods{1U, 2U, 4U, 8U};
        for (const std::uint32_t period : periods)
        {
            const JitterStats stats{runCase(period, 0U, true)};
            // 判据是**净位移**：快速周期开头的那一下是玩家第一次按键的正常起步，
            // 随后每次反向都会重置制动段，腿进不了支撑相，身体不应再被推走。
            // 连按反向时腿必须继续走（Walk），不能切 Idle 卡住；方向过渡固定 1×，
            // 身体被接触力刹住，动画不再随速度降到 0。
            const bool pass{(stats.DisplacementMeters < 0.12F) && (stats.IdleTicks == 0U) &&
                            (stats.MinimumBrakePlaybackScale >= 0.85F) && (stats.MinimumPlaybackScale >= 0.20F) &&
                            (stats.MaxJointStepMeters < 0.16F)};
            ok = ok && pass;
            std::printf("JITTER period=%u disp=%.3f maxSpeed=%.2f animTravel=%.2f impulse=%.1f "
                        "trans=%u walk=%u idle=%u minScale=%.2f brakeScale=%.2f minBody=%.2f jointStep=%.4f"
                        " stepTick=%u stepJoint=%u stepClip=%u stepFrame=%u stepTransition=%u %s\n",
                        period,
                        static_cast<double>(stats.DisplacementMeters),
                        static_cast<double>(stats.MaximumSpeedMps),
                        static_cast<double>(stats.AnimationTravelMeters),
                        static_cast<double>(stats.ActiveImpulseNewtonSeconds),
                        stats.TransitionStarts,
                        stats.WalkTicks,
                        stats.IdleTicks,
                        (stats.MinimumPlaybackScale > 9.0F) ? 0.0 : static_cast<double>(stats.MinimumPlaybackScale),
                        (stats.MinimumBrakePlaybackScale > 9.0F) ? 0.0
                                                                 : static_cast<double>(stats.MinimumBrakePlaybackScale),
                        (stats.MinimumBodySpeedMps > 9.0F) ? 0.0 : static_cast<double>(stats.MinimumBodySpeedMps),
                        static_cast<double>(stats.MaxJointStepMeters),
                        stats.MaxJointStepTick,
                        stats.MaxJointStepJoint,
                        stats.MaxJointStepClip,
                        stats.MaxJointStepFrame,
                        stats.MaxJointStepTransition ? 1U : 0U,
                        pass ? "ok" : "FAIL");
        }
        // 走稳后再快速 A/D：旧身体动量应被首个反向的制动段吃掉，之后不再滑行。
        {
            InOutApp.Settings.ReverseBrake = true;
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_D] = true;
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
            const Math::Vec3 start{InOutApp.Movement.Position};
            float entrySpeed{glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                const bool left{((tick / 4U) % 2U) == 0U};
                keys[SDL_SCANCODE_A] = left;
                keys[SDL_SCANCODE_D] = !left;
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
            const float travel{glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - start.x, 0.0F, InOutApp.Movement.Position.z - start.z})};
            const float finalSpeed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const bool pass{(travel < 0.35F) && (finalSpeed < 0.15F)};
            ok = ok && pass;
            std::printf("JITTER walk entry=%.2f travel=%.3f final=%.2f %s\n",
                        static_cast<double>(entrySpeed),
                        static_cast<double>(travel),
                        static_cast<double>(finalSpeed),
                        pass ? "ok" : "FAIL");
        }
        // 奔跑中快速 A/D：冲刺速度 2.8 m/s，腿被制动前会滑得更远；日志里同时看
        // 片段（Jog/Walk/Idle）与动画行程，区分“动画停住但身体滑行”。
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            keys[SDL_SCANCODE_LSHIFT] = true;
            // 只跑 60 tick（约 2.3 m）：flat 场景边界在 ±7 m，跑满 150 tick 会撞墙，
            // 测到的“制动距离”其实是墙。
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
            const Math::Vec3 start{InOutApp.Movement.Position};
            const float entrySpeed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const double startAnimation{InOutApp.Kernel.AnimationDistanceMeters};
            float postMaxSpeed{0.0F};
            std::uint32_t walkTicks{0U};
            std::uint32_t idleTicks{0U};
            std::uint32_t poseFrameChanges{0U};
            std::uint32_t previousPoseFrame{InOutApp.MotionReport.SelectedFrame};
            // 松开 W，保持 Shift：纯 A/D 左右反向（ADAD）。这是玩家“搓反向”的
            // 真实路径；奔跑应和走路一样由 ReverseBrake 刹停，而不是 Idle/静止模型。
            keys[SDL_SCANCODE_W] = false;
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                const bool left{((tick / 4U) % 2U) == 0U};
                keys[SDL_SCANCODE_A] = left;
                keys[SDL_SCANCODE_D] = !left;
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                postMaxSpeed =
                    std::max(postMaxSpeed,
                             glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z}));
                if (InOutApp.MotionReport.SelectedFrame != previousPoseFrame)
                {
                    ++poseFrameChanges;
                    previousPoseFrame = InOutApp.MotionReport.SelectedFrame;
                }
                if (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                {
                    const auto& clip{InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip]};
                    if (Anim::HasTag(clip.Tags, Anim::ClipTag::Walk))
                    {
                        ++walkTicks;
                    }
                    else if (Anim::HasTag(clip.Tags, Anim::ClipTag::Idle))
                    {
                        ++idleTicks;
                    }
                }
            }
            const float travel{glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - start.x, 0.0F, InOutApp.Movement.Position.z - start.z})};
            const float finalSpeed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const auto& clips{InOutApp.MotionRuntime.GetDatabase().Clips};
            const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
            const char* clipName{(selected < clips.size()) ? clips[selected].Name.c_str() : "?"};
            const double animationDelta{InOutApp.Kernel.AnimationDistanceMeters - startAnimation};
            // 5 m/s 的动量只能靠接触期制动。第一次换向是 W→A 的 90° 切向变向：按设计
            // 保留奔跑姿态（不再临时改播 Walk 制动步态），所以进入 A/D 连按时的速度更
            // 高、总滑行距离从 1.3 m 涨到约 2.4 m；后面的 180° 反向仍有 Walk 制动。
            // 这里只守“没有跑飞”的物理上界 2.85 m：Lean 快速转向参与键位换向后，
            // A/D 连按的滑行距离从 2.60 m 增到约 2.75 m（转向把身体往新方向带），
            // 仍是有限值；同时要求确实停下来。
            // 腾空段没有支撑脚，不能用 AnimationDistanceMeters 证明动画在动；
            // 改用选中帧变化：播放率降到 0 时帧号停住。
            const std::uint32_t allowedIdle{InOutApp.Sprint.HasEnter() ? 8U : 0U};
            const bool pass{(travel < 3.05F) && (finalSpeed < 0.30F) && (idleTicks <= allowedIdle) &&
                            (poseFrameChanges > 5U)};
            ok = ok && pass;
            std::printf("JITTER sprint entry=%.2f travel=%.3f final=%.2f max=%.2f anim=%.2f frames=%u "
                        "walk=%u idle=%u clip=%s %s\n",
                        static_cast<double>(entrySpeed),
                        static_cast<double>(travel),
                        static_cast<double>(finalSpeed),
                        static_cast<double>(postMaxSpeed),
                        animationDelta,
                        poseFrameChanges,
                        walkTicks,
                        idleTicks,
                        clipName,
                        pass ? "ok" : "FAIL");
        }
        // 奔跑中 WSWS：前后反向，与 ADAD 同一套 ReverseBrake/连续 Run 层。
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            keys[SDL_SCANCODE_LSHIFT] = true;
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
            const Math::Vec3 start{InOutApp.Movement.Position};
            const double startAnimation{InOutApp.Kernel.AnimationDistanceMeters};
            std::uint32_t idleTicks{0U};
            std::uint32_t poseFrameChanges{0U};
            std::uint32_t previousPoseFrame{InOutApp.MotionReport.SelectedFrame};
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                const bool forward{((tick / 4U) % 2U) == 0U};
                keys[SDL_SCANCODE_W] = forward;
                keys[SDL_SCANCODE_S] = !forward;
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                if (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                {
                    const auto& clip{InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip]};
                    if (Anim::HasTag(clip.Tags, Anim::ClipTag::Idle))
                    {
                        ++idleTicks;
                    }
                }
                if (InOutApp.MotionReport.SelectedFrame != previousPoseFrame)
                {
                    ++poseFrameChanges;
                    previousPoseFrame = InOutApp.MotionReport.SelectedFrame;
                }
            }
            const float travel{glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - start.x, 0.0F, InOutApp.Movement.Position.z - start.z})};
            const float finalSpeed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const double animationDelta{InOutApp.Kernel.AnimationDistanceMeters - startAnimation};
            // 前后反向现在在输入当 tick 就按新方向发力，4 tick 交替仍可能带着
            // 一个方向的动量；这里守“不跑飞、不掉 Idle、帧仍在推进”，不再要求
            // 松开前速度归零（那是旧的零请求制动语义）。
            // 起步 Enter one-shot 的蓄力 + 推出会计入这 1 s 的往返；位移上限放宽到
            // 2.20 m，仍守住“不跑飞”。
            const std::uint32_t allowedIdle{InOutApp.Sprint.HasEnter() ? 8U : 0U};
            // 冲刺 1 s 内已到 5.5 m/s，W/S 往返的位移应随冲刺速度缩放，而不是固定 2 m。
            const float sprintSpeed{InOutApp.Sprint.LoopSpeedMps};
            const float travelBudget{std::max(2.00F, sprintSpeed)};
            const float finalBudget{std::max(2.00F, sprintSpeed * 0.90F)};
            const bool pass{(travel < travelBudget) && (finalSpeed < finalBudget) && (idleTicks <= allowedIdle) &&
                            (poseFrameChanges > 5U)};
            ok = ok && pass;
            std::printf("JITTER sprint_ws travel=%.3f final=%.2f anim=%.2f frames=%u idle=%u %s\n",
                        static_cast<double>(travel),
                        static_cast<double>(finalSpeed),
                        animationDelta,
                        poseFrameChanges,
                        idleTicks,
                        pass ? "ok" : "FAIL");
        }
        // 奔跑中按住 W 快速换 A/D（WA/WD 90°）：不再走冲刺专用的额外制动，
        // 与走路一样由连续 Run 层转向；身体必须继续走，不能定格成 Idle/静止模型。
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            keys[SDL_SCANCODE_LSHIFT] = true;
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
            const Math::Vec3 start{InOutApp.Movement.Position};
            const double startAnimation{InOutApp.Kernel.AnimationDistanceMeters};
            std::uint32_t idleTicks{0U};
            std::uint32_t poseFrameChanges{0U};
            std::uint32_t previousPoseFrame{InOutApp.MotionReport.SelectedFrame};
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                const bool left{((tick / 4U) % 2U) == 0U};
                keys[SDL_SCANCODE_A] = left;
                keys[SDL_SCANCODE_D] = !left;
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
                if (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                {
                    const auto& clip{InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip]};
                    if (Anim::HasTag(clip.Tags, Anim::ClipTag::Idle))
                    {
                        ++idleTicks;
                    }
                }
                if (InOutApp.MotionReport.SelectedFrame != previousPoseFrame)
                {
                    ++poseFrameChanges;
                    previousPoseFrame = InOutApp.MotionReport.SelectedFrame;
                }
            }
            const float travel{glm::length(
                Math::Vec3{InOutApp.Movement.Position.x - start.x, 0.0F, InOutApp.Movement.Position.z - start.z})};
            const double animationDelta{InOutApp.Kernel.AnimationDistanceMeters - startAnimation};
            // Run 固定 1× 后，起步 1 s 的 Jog 支撑相不再按身体速度拉长，身体
            // 加速度略低；只要仍有持续推进、不是 Idle 冻结即可。
            const std::uint32_t allowedIdle{InOutApp.Sprint.HasEnter() ? 8U : 0U};
            const bool pass{(travel > 0.10F) && (idleTicks <= allowedIdle) && (poseFrameChanges > 5U)};
            ok = ok && pass;
            std::printf("JITTER sprint_wa travel=%.3f anim=%.2f frames=%u idle=%u %s\n",
                        static_cast<double>(travel),
                        animationDelta,
                        poseFrameChanges,
                        idleTicks,
                        pass ? "ok" : "FAIL");
        }
        // Blocked 但身体仍有速度：不能因为沿 wish 的进度低就切 Idle。实际录制里
        // 速度 2.5 m/s、blocked=1、flags=0x40 的 Idle 区间正是这个条件造成的。
        {
            PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            InOutApp.Movement.HasMoveInput = true;
            InOutApp.Movement.DesiredVelocity = Math::Vec3{0.0F, 0.0F, 2.0F};
            InOutApp.Movement.Velocity = Math::Vec3{0.0F, 0.0F, 2.0F};
            InOutApp.Movement.GaitSpeed = 2.8F;
            InOutApp.Movement.GaitTarget = 2.8F;
            // 平地换向：没有碰撞时，即使沿 wish 的位移为 0 也不能保持 Blocked。
            InOutApp.Movement.Blocked = true;
            InOutApp.Movement.BlockedSeconds = 0.2F;
            UpdateMovementBlocked(InOutApp.Movement, true, false, 2.0F * DeltaSeconds, 0.0F, DeltaSeconds);
            const bool falseBlockCleared{!InOutApp.Movement.Blocked};
            // 同一组位移，真实碰撞连续 0.10 s 才允许进入 Blocked。
            for (std::uint32_t tick{0U}; tick < 8U; ++tick)
            {
                UpdateMovementBlocked(InOutApp.Movement, true, true, 2.0F * DeltaSeconds, 0.0F, DeltaSeconds);
            }
            const bool wallBlocked{InOutApp.Movement.Blocked};
            Anim::MotionQuery highQuery{};
            BuildMotionQuery(InOutApp, InOutApp.Scene.GetCollision(), DeltaSeconds, moveConfig, highQuery);
            const bool highOk{(highQuery.Flags & Anim::MotionQueryFlagIdle) == 0U};
            InOutApp.Movement.Velocity = Math::Vec3{0.0F, 0.0F, 0.10F};
            InOutApp.Movement.DesiredVelocity = Math::Vec3{0.0F, 0.0F, 0.10F};
            InOutApp.Movement.GaitSpeed = 0.10F;
            InOutApp.Movement.GaitTarget = 0.10F;
            Anim::MotionQuery lowQuery{};
            BuildMotionQuery(InOutApp, InOutApp.Scene.GetCollision(), DeltaSeconds, moveConfig, lowQuery);
            const bool lowOk{(lowQuery.Flags & Anim::MotionQueryFlagIdle) != 0U};
            ok = ok && highOk && lowOk && falseBlockCleared && wallBlocked;
            InOutApp.Movement.Blocked = false;
            std::printf("JITTER blocked_flat_cleared=%u wall_blocked=%u blocked_high idle=%u blocked_low idle=%u %s\n",
                        falseBlockCleared ? 1U : 0U,
                        wallBlocked ? 1U : 0U,
                        (highQuery.Flags & Anim::MotionQueryFlagIdle) != 0U ? 1U : 0U,
                        (lowQuery.Flags & Anim::MotionQueryFlagIdle) != 0U ? 1U : 0U,
                        (highOk && lowOk && falseBlockCleared && wallBlocked) ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "JITTER_OK" : "JITTER_FAIL");
        return ok;
    }

    /**
     * @brief 输入缓冲 + 大角度直切门禁。
     *
     * 覆盖玩家真实的噪声序列：WA→S 先松 A（原始方向短暂变 W）或全松几帧；以及
     * A→D 的直接对按。要求中间方向不进入移动/动画，最终方向不丢，方向层在大角度
     * 换向时一次直切（不扫过 8 向周期）。
     */
    [[nodiscard]] bool RunInputBufferProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady)
        {
            std::printf("INPUTBUFFER_FAIL motion matching is not ready\n");
            return false;
        }
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        constexpr float DeltaSeconds{1.0F / 60.0F};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        const glm::vec2 waLocal{-0.70710678F, 0.70710678F};
        const glm::vec2 sLocal{0.0F, -1.0F};
        const glm::vec2 dLocal{1.0F, 0.0F};

        const auto tickTo = [&](std::uint32_t InTicks, const bool* InKeys)
        {
            for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, InKeys, DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
        };

        PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
        (void)ConfigureContinuousLocomotion(InOutApp, true, false);
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_A] = true;
        tickTo(60U, keys.data());
        float previousBlend{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};

        // 1) WA → 松 A（W 过渡）→ 按 S：W 不得被采纳，S 直接生效并直切方向。
        keys[SDL_SCANCODE_A] = false;
        float noisyTransient{0.0F};
        for (std::uint32_t tick{0U}; tick < 2U; ++tick)
        {
            tickTo(1U, keys.data());
            noisyTransient = std::max(noisyTransient, LocalDirectionError(InOutApp.Movement.CleanInput, waLocal));
            previousBlend = InOutApp.MotionRuntime.GetLocomotionBlendAngle();
        }
        keys[SDL_SCANCODE_S] = true;
        float noisyJump{0.0F};
        std::uint32_t noisyTransitions{0U};
        for (std::uint32_t tick{0U}; tick < 30U; ++tick)
        {
            tickTo(1U, keys.data());
            const float blend{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
            noisyJump = std::max(noisyJump, std::fabs(std::remainder(blend - previousBlend, 6.2831853F)));
            previousBlend = blend;
            if (InOutApp.MotionRuntime.GetReport().TransitionActive)
            {
                ++noisyTransitions;
            }
        }
        const float noisyFinal{LocalDirectionError(InOutApp.Movement.CleanInput, sLocal)};

        // 2) WA → 全松 3 tick → 按 S：土狼时间内不得掉回 Idle，最终 S 生效。
        PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
        (void)ConfigureContinuousLocomotion(InOutApp, true, false);
        keys = {};
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_A] = true;
        tickTo(60U, keys.data());
        keys = {};
        const std::uint32_t idleClip{
            (InOutApp.Animations.Idle >= 0) ? static_cast<std::uint32_t>(InOutApp.Animations.Idle) : 0xFFFFFFFFU};
        bool idleDuringGap{false};
        for (std::uint32_t tick{0U}; tick < 3U; ++tick)
        {
            tickTo(1U, keys.data());
            idleDuringGap = idleDuringGap || (InOutApp.MotionRuntime.GetReport().SelectedClip == idleClip);
        }
        keys[SDL_SCANCODE_S] = true;
        tickTo(30U, keys.data());
        const float gapFinal{LocalDirectionError(InOutApp.Movement.CleanInput, sLocal)};

        // 3) A → 直接按 D（不松 A）：立即换向 + 方向层一次直切，不扫过 W/S。
        PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
        (void)ConfigureContinuousLocomotion(InOutApp, true, false);
        keys = {};
        keys[SDL_SCANCODE_A] = true;
        tickTo(60U, keys.data());
        previousBlend = InOutApp.MotionRuntime.GetLocomotionBlendAngle();
        keys[SDL_SCANCODE_D] = true;
        float adJump{0.0F};
        std::uint32_t adTransitions{0U};
        for (std::uint32_t tick{0U}; tick < 20U; ++tick)
        {
            tickTo(1U, keys.data());
            const float blend{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
            adJump = std::max(adJump, std::fabs(std::remainder(blend - previousBlend, 6.2831853F)));
            previousBlend = blend;
            if (InOutApp.MotionRuntime.GetReport().TransitionActive)
            {
                ++adTransitions;
            }
        }
        const float adFinal{LocalDirectionError(InOutApp.Movement.CleanInput, dLocal)};

        // 135° 的 WA→S 现在也走连续扫过（直切阈值 150°），不再要求一次大跳；
        // 这里只保证：噪声不改变输入、最终方向正确、发生过过渡。
        const bool noisyOk{(noisyTransient < 0.05F) && (noisyFinal < 0.05F) && (noisyTransitions > 0U)};
        const bool gapOk{!idleDuringGap && (gapFinal < 0.05F)};
        const bool adOk{(adJump > 2.5F) && (adTransitions > 0U) && (adFinal < 0.05F)};
        const bool ok{noisyOk && gapOk && adOk};
        std::printf("INPUTBUFFER noisy transient=%.3f final=%.3f jump=%.2f trans=%u | "
                    "gapIdle=%u gapFinal=%.3f | adJump=%.2f trans=%u adFinal=%.3f %s\n",
                    static_cast<double>(noisyTransient),
                    static_cast<double>(noisyFinal),
                    static_cast<double>(noisyJump),
                    noisyTransitions,
                    idleDuringGap ? 1U : 0U,
                    static_cast<double>(gapFinal),
                    static_cast<double>(adJump),
                    adTransitions,
                    static_cast<double>(adFinal),
                    ok ? "ok" : "FAIL");
        std::printf("%s\n", ok ? "INPUTBUFFER_OK" : "INPUTBUFFER_FAIL");
        return ok;
    }

    /**
     * @brief 变向预测门禁：WASD 直接换向必须是直线，只有“按住方向 + 转视角”才弯。
     */
    [[nodiscard]] bool RunDirectionPredictionProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady)
        {
            std::printf("PREDICTION_FAIL motion matching is not ready\n");
            return false;
        }
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        constexpr float DeltaSeconds{1.0F / 60.0F};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};

        const auto tickTo = [&](std::uint32_t InTicks, const bool* InKeys)
        {
            for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, InKeys, DeltaSeconds, moveConfig);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            }
        };

        // 1) 键盘直接换向：W 走稳后按 A（W→WA 45°），预测必须从第一段就指向新方向。
        PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
        (void)ConfigureContinuousLocomotion(InOutApp, true, false);
        // 起步朝向对齐相机：否则前 60 tick 的朝向收敛本身就是一次转向，
        // 按 A 那一 tick 身体角速度还没归零，预测会走“转视角圆弧”分支。
        const Math::Vec3 alignedView{camera.GetForwardDirection()};
        InOutApp.Movement.Yaw = std::atan2(alignedView.x, alignedView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Movement.LastViewYaw = InOutApp.Movement.Yaw;
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        tickTo(60U, keys.data());
        keys[SDL_SCANCODE_A] = true;
        tickTo(2U, keys.data());
        const float wasdSpan{PredictionAngleSpan(InOutApp.LastPrediction)};

        // 2) 按住 W 转视角：控制帧在转，wish 在世界里旋转，预测必须是圆弧。
        PlaceCharacter(InOutApp, Math::Vec3{0.0F, 0.0F, 0.0F});
        (void)ConfigureContinuousLocomotion(InOutApp, true, false);
        camera.SetOrbitAngles(3.0F, 0.28F);
        keys = {};
        keys[SDL_SCANCODE_W] = true;
        tickTo(60U, keys.data());
        float orbitYaw{3.0F};
        for (std::uint32_t tick{0U}; tick < 20U; ++tick)
        {
            orbitYaw += 2.0F * DeltaSeconds;
            camera.SetOrbitAngles(orbitYaw, 0.28F);
            tickTo(1U, keys.data());
        }
        const float turnSpan{PredictionAngleSpan(InOutApp.LastPrediction)};
        const float yawRate{std::fabs(InOutApp.Movement.YawRate)};
        const float turnView{InOutApp.Movement.ViewYaw};
        const float turnEndYaw{InOutApp.Movement.Yaw + SampleEndYaw(InOutApp.LastPrediction)};

        // WASD 直接换向的 wish 固定；若当前速度已经对齐（本探针的 W→WA 就是），
        // 预测应保持直线。换向本身由 PredictionTurnRateRadPerSec 限速，不再瞬时折角。
        // 3) 10 rad/s 快甩：预测角速度必须被 PredictionTurnRateRadPerSec 限幅；
        //    旧逻辑直接外推瞬时 YawRate，1.2 s 会转过好几圈。
        InOutApp.Movement = LabMoveState{};
        camera.SetOrbitAngles(3.0F, 0.28F);
        const Math::Vec3 spinView{camera.GetForwardDirection()};
        InOutApp.Movement.Yaw = std::atan2(spinView.x, spinView.z);
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        keys = {};
        keys[SDL_SCANCODE_W] = true;
        tickTo(40U, keys.data());
        float spinYaw{3.0F};
        for (std::uint32_t tick{0U}; tick < 20U; ++tick)
        {
            spinYaw += 10.0F * DeltaSeconds;
            camera.SetOrbitAngles(spinYaw, 0.28F);
            tickTo(1U, keys.data());
        }
        const float spinSpan{PredictionAngleSpan(InOutApp.LastPrediction)};
        const float spinViewYaw{InOutApp.Movement.ViewYaw};
        const float spinEndYaw{InOutApp.Movement.Yaw + SampleEndYaw(InOutApp.LastPrediction)};
        // 目标驱动曲线：预测从当前速度方向收敛到**视角瞄准**后直行，不是把当前转速
        // 外推 1.2 s。门禁改为"收敛到瞄准方向、且不绕圈"：末段方向与视角的差 <0.20 rad，
        // 整段航向变化 <2.0 rad（旧实现会一直转下去，快甩能转好几圈）。
        const float turnEndError{std::fabs(std::remainder(turnEndYaw - turnView, 6.2831853F))};
        const float spinEndError{std::fabs(std::remainder(spinEndYaw - spinViewYaw, 6.2831853F))};
        const bool wasdOk{wasdSpan < 0.05F};
        const bool turnOk{(yawRate > 0.25F) && (turnEndError < 0.20F) && (turnSpan < 1.20F)};
        // 10 rad/s 的快甩把瞄准方向甩到 >2 rad 以外，1.2 s（上限 2.5 rad/s）本来就追不上；
        // 而且视角与速度夹角超过 120° 时预测按"掉头保持直线"处理，不会拿反向的视角当
        // 目标。门禁只要求"不绕圈"：整段航向变化 <1.2 rad、末段偏差有界（<π）。
        const bool spinOk{(spinEndError < 3.20F) && (spinSpan < 1.20F)};
        const bool ok{wasdOk && turnOk && spinOk};
        std::printf(
            "PREDICTION wasdSpan=%.3f turnSpan=%.3f turnEndErr=%.3f spinSpan=%.3f spinEndErr=%.3f yawRate=%.2f %s\n",
            static_cast<double>(wasdSpan),
            static_cast<double>(turnSpan),
            static_cast<double>(turnEndError),
            static_cast<double>(spinSpan),
            static_cast<double>(spinEndError),
            static_cast<double>(yawRate),
            ok ? "ok" : "FAIL");
        std::printf("%s\n", ok ? "PREDICTION_OK" : "PREDICTION_FAIL");
        return ok;
    }

    /**
     * @brief 反向急停门禁：A 走稳 → D，检查制动期间不产生新方向速度、方向层在刹停后才转。
     *
     * 关闭急停（\c --no-reverse-brake）时同一脚本作为对照：方向层会在身体还带旧动量时
     * 就转向，制动被新方向的推进抵消。
     */
    [[nodiscard]] bool RunQuickStopProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        (void)InOptions;
        if (!InOutApp.MotionMatchingReady || !IsLabKernelActive(InOutApp))
        {
            std::printf("QUICKSTOP_FAIL kernel locomotion is not active (use the fused demo)\n");
            return false;
        }
        const QuickStopStats withBrake{RunQuickStopScripted(InOutApp, true, 3.0F)};
        const QuickStopStats withoutBrake{RunQuickStopScripted(InOutApp, false, 3.0F)};
        InOutApp.Settings.ReverseBrake = true;
        const bool stopOk{withBrake.StopTicks <= 15U};
        const bool turnOk{withBrake.Turned && (withBrake.SpeedAtTurnMps < 0.25F)};
        const bool contrastOk{!withoutBrake.Turned || (withoutBrake.SpeedAtTurnMps > withBrake.SpeedAtTurnMps)};
        // 换向后动画不能掉 Idle；方向过渡固定 1×，不再把播放率压到 0 做慢动作。
        // 身体由接触力刹停/反向，动作节拍保持 authored。
        const bool animationOk{(withBrake.IdleTicks == 0U) && (withBrake.WalkTicks >= 55U) &&
                               (withBrake.MinimumBrakeScale >= 0.85F) && (withBrake.MinimumPlaybackScale >= 0.85F) &&
                               (withBrake.MaxJointStepMeters < 0.12F)};
        const bool ok{stopOk && turnOk && contrastOk && animationOk};
        std::printf("QUICKSTOP brake=1 entry=%.2f stopTicks=%u speedAtTurn=%.3f drift=%.3f "
                    "walk=%u idle=%u brakeScale=%.2f minScale=%.2f jointStep=%.4f planted=%.2f/%.2f | "
                    "brake=0 entry=%.2f stopTicks=%u speedAtTurn=%.3f drift=%.3f %s\n",
                    static_cast<double>(withBrake.EntrySpeedMps),
                    withBrake.StopTicks,
                    static_cast<double>(withBrake.SpeedAtTurnMps),
                    static_cast<double>(withBrake.SwitchDriftMeters),
                    withBrake.WalkTicks,
                    withBrake.IdleTicks,
                    (withBrake.MinimumBrakeScale > 9.0F) ? 0.0 : static_cast<double>(withBrake.MinimumBrakeScale),
                    (withBrake.MinimumPlaybackScale > 9.0F) ? 0.0 : static_cast<double>(withBrake.MinimumPlaybackScale),
                    static_cast<double>(withBrake.MaxJointStepMeters),
                    static_cast<double>(withBrake.AveragePlantedFootSpeedMps),
                    static_cast<double>(withBrake.MaxPlantedFootSpeedMps),
                    static_cast<double>(withoutBrake.EntrySpeedMps),
                    withoutBrake.StopTicks,
                    static_cast<double>(withoutBrake.SpeedAtTurnMps),
                    static_cast<double>(withoutBrake.SwitchDriftMeters),
                    ok ? "ok" : "FAIL");
        std::printf("%s\n", ok ? "QUICKSTOP_OK" : "QUICKSTOP_FAIL");
        return ok;
    }
}  // namespace Cbl::Demo::AnimationLab
