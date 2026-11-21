// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabKernel.h
 * @brief 动画 Lab 的 CBL 内核位移层：逐足接触、接地门控、地形摩擦与脚滑测量。
 *
 * 该层把动画 Lab 从“输入积分位移”切到**内核位移权威**（CBL 架构 §1 / §6）：
 *
 * 1. 几何：把 authored 场景装进内核参考世界（地面分区 + 盒体 + 三角面），材质编号
 *    索引同一张摩擦表；足部子碰撞盒由蒙皮网格逐骨拟合，每帧跟随最终显示姿态。
 * 2. 接地：内核的逐子体支撑表给出每只脚是否踩实、支撑点、法线与材质。查询里的
 *    @c Grounded 与支撑平面从这里来，不再由单独的射线判定。
 * 3. 推进：主动冲量只从**已接地**的接触预算里出。牵引预算 @c B_actual = Σ μ_k·N_k
 *    被地形材质直接决定：没有接地就没有 N_k，也就没有推进；摆动脚不产生冲量。
 * 4. 滑步：逐 tick 比较“显示鞋底的世界位置”与落脚时记录的世界锚点，给出真实的滑移
 *    速度与滑移比；滑移超阈值时按接地脚数降低目标速度（防滑调速器），把身体压在
 *    腿长与地面摩擦能维持的范围内。
 *
 * 只允许 Demo/App/AnimationLab 下的翻译单元包含。层内不写动画运行时状态：它读
 * c MotionReport / 最终姿态，写的是 c LabMoveState 的位置与速度。
 */

#pragma once

#include <Animation/Skeleton.h>
#include <Animation/Types.h>

#include <Cbl/Coupling/FootSlip.h>
#include <Demo/Reference/Host/Backend/DemoHostCharacter.h>
#include <Demo/Reference/Host/Backend/FootAnchorSlip.h>
#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <Demo/Kit/Math/Types.h>

#include <array>
#include <cstdint>

namespace Cbl::Demo::Scene
{
    class SceneCollision;
}  // namespace Cbl::Demo::Scene

namespace Cbl::Demo::AnimationLab
{
    namespace Anim = Cbl::Anim;
    namespace HostBackend = Cbl::Host::Backend;
    namespace HostGeometry = Cbl::Host::Geometry;

    struct LabApp;
    struct LabMoveConfig;

    /** 一次内核装配的输入：全部来自命令行与 \c LabMoveConfig，装配后只读。 */
    struct LabKernelSettings
    {
        /** 是否用内核接管位移；false 时动画 Lab 退回输入积分（纯动画子集）。 */
        bool Enabled{true};
        /** 只允许已接地的接触承担主动冲量（规范 §9 的接触驱动）。 */
        bool ContactGating{true};
        /** 材质摩擦表进入接触预算；关闭后统一按设计牵引 \c PatternFriction。 */
        bool MaterialFriction{true};
        /** 滑移超过阈值时降低目标速度（实验项，默认关闭）。 */
        bool SlipGovernor{false};
        /** 运行时脚锁是否参与滑移门禁（关闭时退回“已确认支撑”判据）。 */
        bool FootLock{false};
        /** 用预处理 ContactFrame 的踝线速度做逐腿冲量；无身体速度上限。 */
        bool ContactImpulseDrive{false};
        /** 角色质量，单位 kg。 */
        double MassKilograms{80.0};
        /** 角色高度，单位 m；与 \c LabMoveConfig::HeightMeters 同口径。 */
        double HeightMeters{1.70};
        /**
         * @brief 可抬升 / 可跨过的台阶高，单位 m；与 \c LabMoveConfig::StepHeightMeters 同口径。
         *
         * 三处必须同值，否则会出现"包含层跨得过去、地面吸附抬不起来"或相反：
         * 内核 @c SupportPolicy::MaxStepHeight（抬步与支撑表 @c StepMaxRaw）、地面吸附的上抬窗口、
         * 显示层接地探针的上方窗口。
         */
        double StepHeightMeters{0.30};
        /** 包含层胶囊半径，单位 m。 */
        double CapsuleRadiusMeters{0.30};
        /** 设计牵引系数 μ_pattern；\c MaterialFriction 关闭时作为唯一 μ。 */
        double PatternFriction{1.0};
        /** 主动通道的功率预算系数：P = m · a · v。 */
        double PowerPerKilogram{24.0};
        /** 全局调速器门限：平均**绝对**滑移超过它的两倍开始降低目标速度（实验项）。 */
        float SlipGovernorLimitMeters{0.045F};
        /**
         * @brief 逐腿绝对滑移参考门限，单位 m。
         *
         * 当前接触点到本次落脚锚点的水平距离超过它后，按线性形状衰减该腿推进力；
         * 落地后的前 \c SlipGraceTicks 帧只测量、不门控。速率（m/s）只作诊断，
         * 不参与门禁：一 tick 内 2 cm 的位移在 60 Hz 是 1.2 m/s，但绝对滑移很小。
         */
        float PerLegSlipLimitMeters{0.045F};
        /** 防滑调速器的回落速率（每秒恢复的比例）。 */
        float SlipGovernorRecoveryPerSecond{0.35F};
        /**
         * @brief 单脚相邻 tick 位移超过它视为传送/换点，重锚并计数，单位 m；0 = 不识别。
         *
         * 只重锚这一跳，不把传送位移算成滑移；不再按累计距离重锚（0.18 m 的累计
         * 重锚会藏掉真实的 18 cm 拖拽）。
         */
        float SlipTeleportMeters{0.30F};
        /**
         * @brief 建锚前显示鞋底点距支撑面的最大法向距离，单位 m。
         *
         * 支撑相可能从接触余量开始时脚还悬在前方；等显示鞋底落到这个窗口内再记录
         * 锚点，跳过落地/耦合修正帧（实测差 5 cm 量级）。建锚后整段支撑相继续测量。
         */
        float SlipAnchorContactMeters{0.012F};
        /** 落脚后的宽限 tick 数：距离照记，滑移门禁从下一帧起生效。 */
        std::uint32_t SlipGraceTicks{2U};
        /** 无内核接触时，鞋底盒底到这个余量以内仍算踩实（悬空判定的容差），单位 m。 */
        float ContactToleranceMeters{0.025F};
        /**
         * @brief 移动输入保持到主动冲量满值的蓄力时间，单位 s；0 = 立即。
         *
         * CBL §8.2 的 charge：方向输入归零或进入制动时清零。支撑相只负责“脚没
         * 踩实不发力”的门控；起步/反向蓄力期间第一帧 Support 只落脚。蓄力按输入
         * 保持时间计算，不在每个支撑相重新计时，否则跑步的短支撑帧永远到不了满力。
         */
        float ForceWindupSeconds{0.10F};
        /** 逐 tick 打印接触/牵引/滑移读数。 */
        bool TraceContact{false};
        /** 实验：逐探针把 -FootModelVelocity 写入表面速度（默认关闭）。 */
        bool PerFootSurfaceVelocity{true};
        /** 支撑脚制动系数 μ_b；无推进/减速请求时按 μ_b·N 施加反向冲量。 */
        float BrakeCoefficient{0.70F};
        /**
         * @brief 奔跑上坡时的动态支撑载荷**附加**倍率：实际倍率 = 本值 / 支撑占空比。
         *
         * 支撑相的平均法向力是 `m·g/duty`（duty = 支撑相占空比，Jog 实测 0.12–0.18），
         * 摩擦容量 `μ·N` 因此按 1/duty 放大：这是"跑步为什么能在 12–14% 的触地时间里
         * 托住身体"的物理来源，不是经验系数。本值 1 表示纯物理口径；>1 是刻意超配的
         * 调参档（会把坡上跑速顶到超过 authored 步幅）。只放大支撑载荷与摩擦锥，
         * 不补水平速度，功率预算 `P=m·a·v` 仍然生效。
         */
        double RunSlopeLoadScale{1.0};
        /**
         * @brief 身体高度的地面跟随（坡面 / 台阶）；默认开启。
         *
         * 关掉它退回"胶囊底部球面接触决定高度"的旧行为：坡上 5 cm 悬空 + 6–7 cm 高度极限环、
         * 台阶上被踢面棱挤住横向滑走。保留开关只为 A/B 与诊断（`--no-ground-follow`）。
         */
        bool GroundFollow{true};
        /**
         * @brief 接地时沿支撑面法线吸收法向速度（`--vertical-snap` 关，退回清 v_z）。
         *
         * 见 `DemoGroundFollowConfig::ProjectSupportNormal`：上坡 / 下坡 / 平地同一条法向
         * 约束，切向动量保留；驱动侧的坡度前馈与静摩擦锥封顶由 `LabKernel` 负责。
         */
        bool SupportImpulse{true};
    };

    /** 一只脚在某一帧的接地读数；由内核支撑表与接触预算合并而成。 */
    struct LabFootContact
    {
        /** 至少一个子碰撞盒（趾或跟）通过支撑确认。 */
        bool Supported{false};
        /**
         * @brief **步态支撑相**：内核接触确认 **且** 动画帧标注为 Support。
         *
         * 只靠内核接触不够：摆动脚在离地几毫米时也会被 8 mm 查询 skin 判成接触，把它算成
         * 接地会让“摆动脚也在推进”，滑移读数与推进门控同时失真。推进、表面速度与滑移
         * 统计都只认这个量。
         */
        bool Stance{false};
        /** 连续处于支撑相的帧数；滑移统计跳过落地/离地的前两帧。 */
        std::uint32_t StanceTicks{0U};
        /** 连续处于“已确认支撑”的帧数；用于第一段前摇 t_contact。 */
        std::uint32_t ContactTicks{0U};
        /** 从首次确认支撑到进入支撑相的时间，单位 s（第一段前摇）。 */
        float ContactLagSeconds{0.0F};
        /** 趾盒与跟盒的支撑点为真；用于报告哪一端刚落住。 */
        bool ToeSupported{false};
        bool HeelSupported{false};
        /** 该脚本帧是否真的与地面接触（内核接触或余量进入容差）。 */
        bool Touching{false};
        /** 本帧内核接触层是否报告了该探针（最可靠的“踩到了”信号）。 */
        bool KernelTouched{false};
        /** 该脚在接触预算里的法向载荷份额（Σ N_k / N_total）。 */
        float LoadShare{0.0F};
        /** 鞋底盒到支撑面的竖直余量，单位 m；负值表示穿透。取两端里更贴地的一端。 */
        float ClearanceMeters{0.0F};
        /** 本帧是否采到过支撑面余量（用于区分“没有面”和“余量恰为 0”）。 */
        bool HasClearanceSample{false};
        /** 当前接触点对应的余量，用于在趾/跟之间挑更贴地的一端。 */
        float ContactClearance{0.0F};
        /** 支撑点（世界、Demo 系 Y 上）。 */
        Anim::Vec3 ContactWorld{};
        /** 支撑法线（世界、Demo 系 Y 上）。 */
        Anim::Vec3 NormalWorld{0.0F, 1.0F, 0.0F};
        /** 材质编号（索引场景材质的 μ 表）。 */
        std::uint16_t Material{0U};
        /** 该脚接触面的摩擦系数。 */
        float Friction{0.9F};
        /** 本帧踝/腿根锚点：脚锁约束用它，避免把鞋底材料点的 ω×r 当成身体速度。 */
        bool HasAnkleAnchor{false};
        Anim::Vec3 AnkleAnchorWorld{};
        /** 本次落脚点到当前**实际最低鞋底接触点**的绝对水平距离，单位 m。
         *
         * 绝对滑移的权威读数。门禁读它；@ref SlipSpeedMps 只是诊断。
         */
        float SlipMeters{0.0F};
        /** 本次落脚至今的绝对滑移峰值，单位 m。 */
        float PeakSlipMeters{0.0F};
        /** 本 tick 该腿生效的绝对滑移门限，单位 m。 */
        float SlipLimitMeters{0.045F};
        /** 本次落脚已连续的支撑 tick 数。 */
        std::uint32_t SlipPlantTicks{0U};
        /** 本帧是否已过落地宽限、可参与推进力衰减。 */
        bool SlipGateEligible{false};
        /** 本帧是否因传送重锚；这一跳不计入滑移。 */
        bool SlipTeleported{false};
        /** 本帧是否因趾/跟滚动换点重锚；滚动不计入滑移。 */
        bool SlipRollSwitch{false};
        /** 该脚的累计传送重锚次数与滚动重锚次数。 */
        std::uint32_t SlipTeleportCount{0U};
        std::uint32_t SlipRollCount{0U};
        /** 本帧绝对滑移的径向变化率，单位 m/s；**仅诊断**，不参与门禁。 */
        float SlipSpeedMps{0.0F};
        /** 上述速率 ÷ 身体水平速度；**仅诊断**。 */
        float SlipRatio{0.0F};
        /** 本 tick 是否有有效滑移样本（支撑相内，含宽限帧）。 */
        bool SlipSampleValid{false};
        /** 本 tick 该腿请求的推进力（N），已含逐腿覆盖与前摇，尚未受摩擦锥封顶。 */
        float RequestedForceNewtons{0.0F};
        /** 本 tick 该腿实际净推进力（N），各腿之和就是身体推进力。 */
        float BodyForceNewtons{0.0F};
        /** 本 tick 该腿的蓄力系数 [0, 1]；逐腿前摇覆盖时用于诊断。 */
        float ForceCharge{1.0F};
    };

    /** 融合位移层的全部运行期状态；值语义，可整块快照。 */
    struct LabKernelState
    {
        bool Ready{false};
        /** 本帧是否由内核接管位移；由 \c LabKernelSettings::Enabled 派生。 */
        bool Active{false};

        HostBackend::DemoHostCharacter Character{};

        HostBackend::DemoHostCharacterConfig HostConfig{};

        HostBackend::DemoStepInput StepInput{};

        HostGeometry::ReferenceWorld World{};

        /** 逐子体的骨架关节下标（\c Anim::Skeleton 编号）；\c -1 表示根固定子体。 */
        std::array<std::int32_t, HostBackend::MaxDemoProbes> ProbeJoints{};

        /** 逐探针的足序号；\c 0xFF 表示该探针不属于任何一只脚。 */
        std::array<std::uint8_t, HostBackend::MaxDemoProbes> ProbeFoot{};

        /**
         * @brief 逐脚**鞋底参考点**在模型空间的上一帧位置、速度与有效位。
         *
         * 接触驱动的位移取自支撑脚的实际运动：鞋底在模型空间向后走多少，身体就向前走
         * 多少。用步幅平均值驱动只能保证整段平均对齐，单帧的足部速度差异会变成滑步。
         */
        std::array<Math::Vec3, Anim::MaxFeet> FootModelPosition{};
        std::array<Math::Vec3, Anim::MaxFeet> FootModelVelocity{};
        std::array<std::uint8_t, Anim::MaxFeet> FootValid{};
        /** 踝在模型空间的上一帧位置/速度；用于逐腿踝线速度接触目标。 */
        std::array<Math::Vec3, Anim::MaxFeet> AnkleModelPosition{};
        std::array<Math::Vec3, Anim::MaxFeet> AnkleModelVelocity{};
        std::array<std::uint8_t, Anim::MaxFeet> AnkleValid{};
        /** 趾骨（ball）在模型空间的上一帧位置、速度与有效位；只用于诊断与滑移判据。 */
        std::array<Math::Vec3, Anim::MaxFeet> ToeModelPosition{};
        std::array<Math::Vec3, Anim::MaxFeet> ToeModelVelocity{};
        std::array<std::uint8_t, Anim::MaxFeet> ToeValid{};

        /** 本 tick 由支撑脚踝解出的期望身体速度（Demo 系，水平），调试与门控用。 */
        Math::Vec3 StrideVelocity{};
        /** 零脚滑锁速的平滑目标（世界系，m/s）；只在 StrideLockedVelocity 开启时更新。 */
        Math::Vec3 StrideLockVelocity{};
        /** 参与解算的支撑脚数。 */
        std::uint32_t StrideFootCount{0U};

        /** 上一 tick 的探针模型空间中心，用来算脚相对身体的运动速度（传送带表面速度）。 */
        std::array<Math::Vec3, HostBackend::MaxDemoProbes> ProbeModelCenters{};
        std::array<std::uint8_t, HostBackend::MaxDemoProbes> ProbeModelValid{};

        /** 本次装配采用的设置；逐 tick 的接触刷新与调速器都读它。 */
        LabKernelSettings Settings{};

        /** 主动通道的功率预算，单位 W；每一步写进求解配置。 */
        double PowerBudgetWatts{0.0};

        /** 探针 → 足序号的绑定；趾/跟两个盒指向同一只脚。 */
        struct FootProbeBinding
        {
            std::uint32_t ProbeIndex{0U};
            std::uint32_t FootIndex{0U};
            bool Toe{false};
        };
        std::array<FootProbeBinding, 8> Bindings{};
        std::uint32_t BindingCount{0U};

        /** 逐脚鞋底点（踝局部空间）；装配时算一次。 */
        std::array<Anim::FootSoleFrame, Anim::MaxFeet> SoleFrames{};

        /** 逐脚接地读数（Demo 世界系）。 */
        std::array<LabFootContact, Anim::MaxFeet> Feet{};
        /**
         * @brief 逐脚“后摇”剩余时间，单位 s。
         *
         * 只在逐腿调参的 @c LabLegTuning::FollowThroughSeconds > 0 时累计：脚离开支撑相后仍保持
         * 几何接触的这段时间里，推进请求按剩余时间线性收敛到 0，而不是当帧断力。
         * 默认 0，行为和 authored 完全相同。
         */
        std::array<float, Anim::MaxFeet> FollowThroughRemaining{};
        std::uint32_t FootCount{0U};
        std::uint32_t SupportedFootCount{0U};
        /** 处于步态支撑相（接触 + Support 帧标注）的脚数；推进门控只认它。 */
        std::uint32_t StanceFootCount{0U};

        /** 连续滑移超门限的时间，用于调速器迟滞。 */
        float SlipExcessSeconds{0.0F};

        /** 状态位置（胶囊中心）与模型原点（脚底）的竖直差，单位 m。 */
        double ModelOriginOffsetMeters{-0.85};

        /** 全局表面表：逐材质的静摩擦 μ_s、动摩擦 μ_k 与阻力比 ρ（按场景材质编号）。 */
        std::array<float, HostGeometry::MaxMaterialEntries> MaterialFriction{};
        std::array<float, HostGeometry::MaxMaterialEntries> MaterialKinetic{};
        std::array<float, HostGeometry::MaxMaterialEntries> MaterialResistance{};

        // ===== 本步诊断（A-1/A-2 口径）=====
        std::uint32_t ContactCount{0U};
        std::uint32_t ShapeSweepCount{0U};
        /** 本步容纳扫掠标志位（@c Contacts::SlideFlag）；慢速爬台阶时用它看抬步/下扫是否发生。 */
        std::uint32_t SlideFlags{0U};
        /** 本步地面跟随读数（坡面 / 台阶吸附）。 */
        HostBackend::DemoGroundState Ground{};
        /** 接触预算里的可用牵引，单位 N。 */
        double AvailableTractionNewtons{0.0};
        /** 可用加速度上限 a_eff = B_eff / m，单位 m/s²。 */
        double AvailableAccelMps2{0.0};
        /** 本步请求的加速度，单位 m/s²。 */
        double RequestedAccelMps2{0.0};
        /** 本步实际写进冲量的加速度，单位 m/s²。 */
        double AppliedAccelMps2{0.0};

        // ===== 支撑面法向 / 切向分解（规范 §9.4.1；斜面与台阶）=====
        /** 本 tick 是否走切平面驱动（沿坡上 / 下；沿等高线横移保持水平伺服）。 */
        bool SlopeDrive{false};
        /** 支撑面法线的竖直分量 cosθ = n·up。 */
        double SlopeCosTheta{1.0};
        /** 沿坡方向的正弦 sinθ = |t·up|。 */
        double SlopeSinTheta{0.0};
        /** 重力沿切平面的前馈 g·t_z，单位 m/s²；上坡为正。 */
        double SlopeFeedForwardMps2{0.0};
        /** 静摩擦锥给出的切向加速度上限 0.98·μ_s·ΣN_k/m，单位 m/s²。 */
        double SlopeStaticLimitMps2{0.0};
        /** 身体速度在切平面上的分量，单位 m/s。 */
        double SlopeTangentSpeedMps{0.0};
        /** 切向伺服（不含重力前馈）的请求加速度，单位 m/s²。 */
        double SlopeServoAccelMps2{0.0};
        /** 接触预算里通过门控的参与者数（@c GateOpen）与全部点数（诊断：载荷转移的输入）。 */
        std::uint32_t BudgetParticipantCount{0U};
        std::uint32_t BudgetPointCount{0U};
        /** 全部接触点的法向载荷之和（N），用于载荷转移。 */
        double CarriedNormalNewtons{0.0};
        /** 发力门控后支撑点的法向载荷之和（N）。 */
        double SupportNormalNewtons{0.0};
        /** 载荷转移倍率；1 = 无转移。 */
        double LoadTransfer{1.0};
        /** 本 tick 只施加了坡度重力前馈（没有 authored 支撑相，靠几何接触托住）。 */
        bool SlopeFeedForwardOnly{false};

        // ===== 滑移与调速 =====
        /** 本帧有效绝对滑移样本数。 */
        std::uint32_t SlipSampleCount{0U};
        /** 本帧支撑脚的最大绝对滑移，单位 m。 */
        float MaxSlipMeters{0.0F};
        /** 本帧支撑脚的平均绝对滑移，单位 m。 */
        float MeanSlipMeters{0.0F};
        /** 本次运行逐落脚峰值的最大值，单位 m；探针的绝对滑移门禁读它。 */
        float MaxPeakSlipMeters{0.0F};
        /** 本帧最大滑移速率与速率/身体速度比（m/s、无量纲）；**仅诊断**。 */
        float MaxSlipSpeedMps{0.0F};
        float MaxSlipRatio{0.0F};
        float MeanSlipRatio{0.0F};
        /** 本帧逐腿绝对滑移门限平均，单位 m（面板用；全局调速器读 @c Settings.SlipGovernorLimitMeters）。 */
        float SlipLimitEffectiveMeters{0.045F};
        /** 本帧已过宽限、参与门禁的支撑脚数。 */
        std::uint32_t SlipGateEligibleCount{0U};
        /** 累计传送重锚与趾/跟滚动换点次数（诊断）。 */
        std::uint32_t SlipTeleportCount{0U};
        std::uint32_t SlipRollCount{0U};
        /** 逐脚绝对滑移状态机；落脚锚点与峰值按脚独立维护。 */
        std::array<HostBackend::FootAnchorSlip, Anim::MaxFeet> SlipTrackers{};
        /** 上一帧选中的实际接触点编号：0 = 趾，1 = 跟，0xFFFFFFFF = 无效。 */
        std::array<std::uint32_t, Anim::MaxFeet> SlipContactPoint{};
        /** 本帧生效的腿部制动系数（逐腿覆盖的载荷加权平均）。 */
        float BrakeCoefficientEffective{0.70F};
        /** 累计的种植脚绝对滑移增量与身体水平位移，单位 m（规范 §13.6 的累计比值口）。 */
        double SlipDistanceMeters{0.0};
        double BodyDistanceMeters{0.0};
        /** 上一 tick 的身体位置，用于累计身体位移。 */
        Anim::Vec3 PreviousBodyPosition{};
        /** 防滑调速器的速度系数，[0, 1]；乘在目标速度上。 */
        float SpeedScale{1.0F};

        // ===== 发力/阻力/打滑（规范 §9.4 的推进形态）=====
        /** 本 tick 请求的推进力 F_req = m·a_req，单位 N。 */
        double RequestedForceNewtons{0.0};
        /** 各接触点粘着承载之和 T = Σ T_k，单位 N。 */
        double AdhesionForceNewtons{0.0};
        /** 地面阻力 R = Σ ρ_k·N_k，单位 N。 */
        double ResistanceForceNewtons{0.0};
        /** 打滑损失 F_slip = Σ (F_req,k − T_k)，单位 N。 */
        double SlipForceNewtons{0.0};
        /** 净推进 F_body = Σ max(0, T_k − R_k)，单位 N。 */
        double PropulsionForceNewtons{0.0};
        /** 净推进能给出的加速度 a_body = F_body / m，单位 m/s²。 */
        double PropulsionAccelMps2{0.0};
        /** 打滑比例 s = F_slip / F_req，[0, 1]。 */
        float SlipFraction{0.0F};
        /** 阻力比例 r = R / (μ_s·N)，[0, 1]。 */
        float ResistanceFraction{0.0F};
        /** 5.4b 逐通道主动力矩的偏航分量（内核 Z 轴），N·m。 */
        double ActiveTorqueZ{0.0};
        /** 第一段前摇：从首次确认支撑到能发力，单位 s。 */
        float ContactLagSeconds{0.0F};
        /** 第二段前摇：从静止到速度常量所需时间估计，单位 s。 */
        float WindupSeconds{0.0F};
        /** 本步主动冲量的蓄力系数 [0, 1]；按移动输入保持时间计算。 */
        float ForceCharge{1.0F};
        /** 奔跑支撑占空比的低通估计 [0,1]：陡坡按 `g·sinθ/duty` 做前馈。 */
        float StanceDuty{0.30F};
        /** 计算 ForceCharge 时的主导支撑脚与它的支撑相 tick 数（诊断）。 */
        std::uint32_t ForceWindupTicks{0U};
        std::uint32_t ForceWindupFoot{0xFFFFFFFFU};
        /** §13.6 的脚滑比：代码累计位移 / 动画距离累计推进，每秒窗口。 */
        double DistanceSlipRatio{1.0};
        double CodeDistanceMeters{0.0};
        double AnimationDistanceMeters{0.0};
        Cbl::Kernel::Coupling::FootSlipAccumulator SlipAccumulator{};
        Cbl::Kernel::Coupling::FootSlipSample SlipSample{};
        /** 已经闭合、且比值跑出 ±5% 的 §13.6 窗口数。 */
        std::uint32_t SlipAlarmWindows{0U};
        /** 驱动脚鞋底在世界里的速度沿行进方向的分量，单位 m/s；这就是玩家看到的滑步。 */
        float FootWorldSlipMps{0.0F};
        /** 上述滑步 ÷ 身体速度。 */
        float FootSlipRatio{0.0F};
        /** 播放率对齐系数：用支撑脚的世界滑移慢速校正播放率，高牵引时生效。 */
        float PlaybackAlign{1.0F};

        /** 上一次由内核同步回来的水平速度，单位 m/s（诊断用）。 */
        float LastSpeedMps{0.0F};
        /** 上一次内核步耗时，单位 µs（A-1 诊断）。 */
        double LastStepMicroseconds{0.0};
        /** 上一次内核位移层调用的总耗时（含力拆分与同步），单位 µs；性能面板用。 */
        double LastMovementMicroseconds{0.0};
    };

    /**
     * @brief 装配内核位移层：参考世界、足部探针、接触配置与初始状态。
     *
     * 调用时机：资产、场景与动画运行时都已就绪之后。装配只读 authored 场景与绑定姿势，
     * 不推进仿真。
     *
     * @return 探针与参考世界都装配成功时为 true；缺足骨或探针拟合失败时返回 false，
     *         调用方应退回输入积分（\c LabKernelState::Ready 保持 false）。
     */
    [[nodiscard]] bool InitializeLabKernel(LabApp& InOutApp, const LabKernelSettings& InSettings) noexcept;

    /** 把当前 \c LabMoveState 位置写成内核状态（传送、重置、出生点落地之后调用）。 */
    void SyncLabKernelFromMovement(LabApp& InOutApp) noexcept;

    /**
     * @brief 清空 §13.6 的累计位移/滑移窗口，保留当前物理状态。
     *
     * 只用于探针在预热结束时建立新的测量窗口；正常运行时滑移窗口跨 tick 累计，
     * 不能在起步/过渡边界清零。
     */
    void ResetLabKernelSlipWindow(LabApp& InOutApp) noexcept;

    /**
     * @brief 一个固定物理步：接触门控的主动冲量 → 内核求解 → 位移/速度同步。
     *
     * 探针偏移取上一 tick 的最终显示姿态（规范 FramePipeline 的 1 tick 闩锁）；接地读数
     * 在本步末尾更新，供下一 tick 的推进与动画查询使用。
     *
     * 请求速度从 @c Movement.RequestedVelocity 读取；调用方不再直接传速度。
     */
    void StepLabKernelMovement(LabApp& InOutApp,
                               const Scene::SceneCollision& InCollision,
                               float InDeltaSeconds,
                               const LabMoveConfig& InConfig) noexcept;

    /**
     * @brief 动画求值之后更新逐脚接触与滑移读数。
     *
     * 只在有最终姿态时有效：鞋底**实际最低接触点**的世界位置来自显示姿态；锚点按
     * “支撑首帧”记录，距离从锚点累计。相邻 tick 位移超过
     * \c LabKernelSettings::SlipTeleportMeters 时视为传送，只重锚并计数；脚掌
     * 趾/跟滚动换点时同样重锚，不把滚动算成滑移。绝对距离是门禁口径，速率只作诊断。
     */
    void SampleLabKernelContacts(LabApp& InOutApp, float InDeltaSeconds) noexcept;

    /** @return 本轮查询可用的接地支撑平面（模型空间，供 \c MotionQuery 使用）。 */
    void BuildLabKernelSupportPlanes(const LabApp& InApp, Anim::MotionQuery& OutQuery) noexcept;

    /** @return 本 tick 是否应由内核接管位移。 */
    [[nodiscard]] bool IsLabKernelActive(const LabApp& InApp) noexcept;
}  // namespace Cbl::Demo::AnimationLab
