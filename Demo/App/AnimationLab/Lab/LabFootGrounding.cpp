// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabFootGrounding.cpp
 * @brief Demo 侧接地适配：场景查询 -> 动画层支撑探针；配置换算与调用转发。
 */

#include <AnimationLab/Lab/LabFootGrounding.h>

#include <AnimationLab/Lab/LabState.h>

#include <Demo/Kit/Scene/SceneCollision.h>

#include <algorithm>

namespace
{
    [[nodiscard]] Cbl::Anim::GroundProbeSample ProbeSceneGround(const Cbl::Anim::Vec3& InOrigin,
                                                                float InDistance,
                                                                const void* InUserData) noexcept
    {
        Cbl::Anim::GroundProbeSample sample{};
        const auto* collision{static_cast<const Cbl::Demo::Scene::SceneCollision*>(InUserData)};
        if (collision == nullptr)
        {
            return sample;
        }
        const Cbl::Demo::Scene::SurfaceHit hit{
            collision->RaycastDown(Cbl::Demo::Math::Vec3{InOrigin.X, InOrigin.Y, InOrigin.Z}, InDistance)};
        if (!hit.HasHit)
        {
            return sample;
        }
        sample.HasHit = true;
        sample.Point = Cbl::Anim::Vec3{hit.Point.x, hit.Point.y, hit.Point.z};
        sample.Normal = Cbl::Anim::Vec3{hit.Normal.x, hit.Normal.y, hit.Normal.z};
        return sample;
    }
}  // namespace

namespace Cbl::Demo::AnimationLab
{
    FootGroundingConfig MakeFootGroundingConfig(const LabMoveConfig& InMove, bool InBodyOwnsHeight, bool InRun) noexcept
    {
        FootGroundingConfig config{};
        config.Enabled = InMove.EnableFootGrounding;
        // 身体高度按脚部需求跟随（下台阶预判下探）。只用于**身体高度由位移层接管**的融合档：
        // 动画子集的身体高度来自中心射线 + StickToGround，那条路径的根本来就在追脚，再叠一层
        // 脚部需求会与它抢权威（实测楼梯单帧可见高度 6.1 cm vs 门限 6.0、边缘转身多穿模 8 mm）。
        config.RootFollowFootDemand = InMove.RootFootDemand && InBodyOwnsHeight;
        // 网格鞋底足迹只给"身体高度由位移层接管"的融合档（见 GroundingConfig::UseMeshSole）。
        config.UseMeshSole = InBodyOwnsHeight;
        // 落位窗口（@c SoftAttachMeters）的**距离**语义不能直接放大：实测 0.40 m 在平地步态下
        // 会把摆动前段的脚拽下去（run_stop 的 lift 0 → −0.122、显示姿态关节加速度 307 m/s²），
        // 地形 / 制动 / 侧移三个探针同时红。要让"全程贴地"成立，权重必须改由**下落进度**给，
        // 而不是离地间隙——见 Docs/Research/grounding-and-slopes.md「落位时机」一节。

        // 探针窗口覆盖一级台阶（见 GroundingConfig::ProbeUp），不能取满移动壳的
        // 台阶高：球部本身比脚底低 4.5 cm，取 0.30 m 会看到上两级的踏面。
        config.ProbeUp = std::min(config.ProbeUp, std::max(0.05F, InMove.StepHeightMeters));
        // 显示根的吸收上限 = 一级台阶：离散跳变就是"一级"，根必须能整级吸进去、再整级释放。
        config.MaxRootLower = std::max(config.MaxRootLower, InMove.StepHeightMeters);

        // 融合档：身体逐 tick 精确贴地，坡面上必须让显示根微蹲（追最低的脚）才够得着；平地与
        // 踏面不追（追脚会把连续曲线拽回锯齿）。动画子集的根本来就追脚，不受这个开关影响。

        if (InBodyOwnsHeight)
        {
            // 融合档只在**倾斜**支撑面上追最低的那只脚（坡面微蹲把靠后的腿放回可达范围），平地与
            // 踏面不追；参考点取**最低的腿部模型点**（鞋底中点），三点取 max 是"最高那个点"的要求，
            // 会让身体悬在下坡脚够不着的高度上。两条都要显式打开：新写的配置块漏掉它们时融合档会
            // 退回"所有地面都追 RestShift"，坡上那只伸出去的脚超出 6 cm 参与窗口后就一直浮在半空。
            config.RootFollowFeetOnSlopesOnly = true;
            config.RootReferenceLowestFoot = true;
            // 逐脚 IK 必须能补偿显示根的整段行程：根吸了 -0.18 m，支撑脚要能抬 0.18 m 才踩得回
            // 自己的支撑面；根吸了 +0.18 m（下楼），脚就要能落 0.18 m。少一截就是"脚悬空 /
            // 插进踏面"。融合档的根由**身体**驱动（与脚无关），这条不变量必须成立。
            config.MaxRootRise = std::max(config.MaxRootRise, InMove.StepHeightMeters);
            config.MaxFootLift = std::max(config.MaxFootLift, config.MaxRootLower + 0.06F);
            config.MaxFootLower = std::max(config.MaxFootLower, config.MaxRootRise + 0.06F);
            // 支撑脚世界锚定试过并测得**更差**：横移 2.4 → 3.5 cm、行走 2.4 → 4.2 cm、
            // 超过 2 cm 的帧数翻倍。原因是接触闩锁会闪断，锚点在闪断后重记到已漂移的位置，
            // 腿被反复拉扯。要重做必须先把闩锁做成单调的（支撑期不许中途释放），见
            // Docs/Research/grounding-and-slopes.md「脚滑」。
            config.StanceAnchorMeters = 0.0F;
            // 坡上**奔跑**摆动脚提前接地：首次进入接触窗口就锚定，支撑相不再等 authored
            // Support。行走已有 55–70% 支撑占空比，不需要这套锚定（会改变 Walk 的落脚）。
            config.EarlySlopeContact = InRun;
            config.SlopeEarlyAnchorMeters = 0.20F;
            // 支撑相的世界滑移上限：实测滑移脚 1.4 m/s、真踩住的脚 < 0.15 m/s，取 0.5 m/s。
            config.ContactSlipMps = 0.30F;
            // 坡面朝向要跟得上：12° 的一级变化在 6 rad/s 下要 2 帧，叠加门限切换就是"转一半"。
            config.MaxAlignRateRadPerSec = 20.0F;
            config.ContactRelatchCooldown = 0.12F;
            // 楼梯上鞋底插进踏面 2.3 cm（实测 stairsVis solePen=0.023）：补抬安全网的死区
            // 8 mm 太宽，鞋底厚度只有 2–3 cm，2 cm 的插入就是可见的"穿模"。收到 4 mm。
            config.PenetrationTolerance = 0.008F;
        }
        // 摆动脚跨台阶的净空上限跟着移动壳的台阶高走：0.30 m 的台阶要抬得比 @c MaxFootLift 高，
        // 否则摆动脚还没抬过立面就已经插进去了（"程序化抬脚没跟上台阶"）。
        config.SwingMaxLift = std::max(config.SwingMaxLift, InMove.StepHeightMeters + 0.06F);
        // 身体下探的预判窗口要比一级台阶大：前脚整段摆动都悬在下一级踏面上方一级台阶，
        // 窗口不足时它要等身体中心跨过踏面边缘才被拽下去（旧行为）。
        config.BodyDemandMeters = std::max(config.BodyDemandMeters, InMove.StepHeightMeters + 0.10F);
        if (!config.RootFollowFootDemand)
        {
            // 软吸附与身体需求是同一套时序的两个端点：不承接身体高度时不单独启用，
            // 动画子集保持旧口径（落位窗口 + 低通）。
            config.SoftAttachMeters = 0.0F;
        }
        return config;
    }

    void UpdateFootGrounding(FootGroundingState& InOutState,
                             const FootGroundingConfig& InConfig,
                             const FootGroundingInput& InInput,
                             const Anim::Skeleton& InSkeleton,
                             Anim::Pose& InOutPose,
                             FootGroundingDebug& OutDebug) noexcept
    {
        Anim::GroundingInput input{};
        input.Probe = ProbeSceneGround;
        input.ProbeUserData = InInput.Collision;
        input.Report = InInput.Report;
        input.Position = InInput.Position;
        input.Yaw = InInput.Yaw;
        input.Velocity = InInput.Velocity;
        input.HasMoveInput = InInput.HasMoveInput;
        input.DeltaSeconds = InInput.DeltaSeconds;
        input.SupportNormal = InInput.SupportNormal;
        input.HasSupportNormal = InInput.HasSupportNormal;
        Anim::UpdateGrounding(InOutState, InConfig, input, InSkeleton, InOutPose, OutDebug);
    }
}  // namespace Cbl::Demo::AnimationLab
