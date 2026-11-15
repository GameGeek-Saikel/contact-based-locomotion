// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootGrounding.h
 * @brief 动画层接地：逐点支撑探针、接触闩锁、显示根重基与逐脚竖直 IK。
 *
 * 引擎无关：支撑面由 @ref GroundProbe 回调提供；运行时与任何宿主共用同一套先埋后抬。
 *
 * 这一层只改最终显示姿态，不写查询、搜索、@c MotionReport 或运行时脚锁状态。它按
 * “先埋后抬”的顺序工作：
 *
 * 1. 每只脚用**球部 / 跟部 / 脚底中点**三个点各自向下探针，探针起点在脚底上方
 *    @c ProbeUp 米：只接受脚能踩得到的表面（一级台阶以内），不会命中脚上方的更高
 *    踏面或悬空平台。脚是刚体，静止位移取三个点里**最大**的那个（踩在最高支撑面上）。
 * 2. 接触状态由几何判据加迟滞维护（运行时的足相位在连续混合与惯性化过渡里与显示
 *    姿态不一致）；接触期间冻结支撑平面，脚随身体在踏面上滑动也不会把根拽下去。
 *    平面锚在**鞋底探针实际命中的支撑点**上，不以脚参考点 @c FootSolePoint 为锚：
 *    脚掌俯仰时参考点能高出鞋底 7–8 cm，锚错会把整只脚抬到半空。
 * 3. 显示根取**接触脚里最低的那只**向下重基，让最低的脚够得着自己的支撑面；抬高的
 *    脚由逐脚 IK 抬起，而不是把根顶在高处让两只脚一起悬空。
 * 4. 逐脚把整只脚送到支撑面 + @c Skin；抬脚/落脚共用限速，胶囊跨级的瞬移在同一帧
 *    抵消。摆动脚只做穿透与前方台阶净空，不向下拉。
 *
 * 平地、坡面与台阶使用同一条路径；平地靠死区保持 authored 姿态不变。
 */

#pragma once

#include <Animation/Math.h>
#include <Animation/Pose.h>
#include <Animation/Skeleton.h>
#include <Animation/Types.h>

#include <array>
#include <cstdint>

namespace Cbl::Anim
{
    /** 一次支撑探针的结果（世界空间）。 */
    struct GroundProbeSample
    {
        bool HasHit{false};
        Vec3 Point{};
        Vec3 Normal{0.0F, 1.0F, 0.0F};
    };

    /**
     * @brief 竖直支撑探针（宿主提供）：从 @p InOrigin 向下投射 @p InDistance。
     *
     * 动画层不认识场景表示；宿主把场景查询接进来，接地算法对任何引擎一致。
     */
    using GroundProbe = GroundProbeSample (*)(const Vec3& InOrigin, float InDistance, const void* InUserData);

    enum class GroundingPhase : std::uint8_t
    {
        Air = 0U,
        Stance = 1U,
        Swing = 2U,
    };

    enum class GroundingFlag : std::uint32_t
    {
        None = 0U,
        /** 至少一个探针点命中支撑面。 */
        HasSurface = 1U << 0U,
        /** 该脚做了水平旋转、竖直抬脚或根重基。 */
        Adjusted = 1U << 1U,
        /** 摆动脚按前方台阶做了净空抬脚。 */
        StepClearance = 1U << 2U,
        /** 两骨 IK 目标被夹紧。 */
        IkClamped = 1U << 3U,
        /** 腿长不足以到达目标；该脚保留部分悬空/穿透。 */
        Unreachable = 1U << 4U,
        /** 该脚参与了显示根重基。 */
        RootRebased = 1U << 5U,
    };

    [[nodiscard]] constexpr std::uint32_t ToMask(GroundingFlag InFlag) noexcept
    {
        return static_cast<std::uint32_t>(InFlag);
    }

    [[nodiscard]] constexpr bool HasFlag(std::uint32_t InMask, GroundingFlag InFlag) noexcept
    {
        return (InMask & ToMask(InFlag)) != 0U;
    }

    struct GroundingConfig
    {
        bool Enabled{true};
        /** 脚底与支撑面的目标间隙。 */
        float Skin{0.006F};
        /**
         * @brief 支撑探针的上方窗口：脚底上方这个距离内的表面算“脚踩得到的踏面”。
         *
         * 从脚底上方 \c ProbeUp 起向下投射，命中的最高表面就是该点的支撑面。窗口必须
         * 覆盖一级台阶（0.18–0.25 m）又看不到再上一级：取 0.24 m 时，球部比脚底低
         * 4.5 cm 也只会看到邻级踏面；取满移动壳的 0.30 m 会把上两级踏面也当成支撑面。
         */
        float ProbeUp{0.24F};
        /** 支撑探针的向下深度：脚底下方这个距离内找支撑面。 */
        float ProbeDown{0.60F};
        /** 支撑脚竖直误差死区：悬空小于它不动，避免平地脚掌滚动来回抖。 */
        float ContactTolerance{0.015F};
        /** 穿透超过它才抬脚。 */
        float PenetrationTolerance{0.008F};
        /**
         * @brief 单脚正向抬脚上限：一级台阶 + 余量；再高交给腿长夹紧。
         *
         * 它同时是"显示根吸收跨级跳变后把脚抬回支撑面"的上限：根最多抬 0.30 m，脚就得能抬
         * 回去，否则脚会一直插在踏面里。
         */
        float MaxFootLift{0.24F};
        /**
         * @brief 摆动脚"跨上台阶"净空抬脚的上限，独立于 @ref MaxFootLift。
         *
         * @c MaxFootLift 同时约束支撑脚的贴地修正（那是"把脚从踏面里拔出来"，抬多了会弹），
         * 而摆动脚的台阶净空是**有意的抬腿**：一级 0.30 m 的台阶要抬 0.30 + @ref SwingClearance。
         * 取 0.36 覆盖 0.30 m 台阶 + 3 cm 净空；再高会撞腿长夹紧（@c MaxReachScale）。
         */
        float SwingMaxLift{0.36F};
        /**
         * @brief 单脚向下沉的上限（米）。
         *
         * 显示根吸收下坡/下台阶的跳变时会把整具姿态抬起来，脚要靠这个量**落回**自己的支撑面；
         * 0.04 只够修几厘米的悬空，下坡时前脚会一路"浮空走"到身体追上来才落地。
         */
        float MaxFootLower{0.12F};
        /** 抬脚速度上限，约 0.05 m/tick（穿透/台阶要快）。 */
        float MaxLiftRateMps{3.0F};
        /** 抬脚量低通半衰期。 */
        float LiftHalfLife{0.04F};
        /** 显示根向下吸收上限；一级台阶 0.18–0.25 m。 */
        float MaxRootLower{0.30F};
        /**
         * @brief 显示根向上吸收上限（米）。
         *
         * 身体从台阶掉下来时，姿态要**保持**原来的高度、再平滑落下去（否则就是"先被压下去
         * 再弹出来"）。根因此必须能取正值；上限与 @ref MaxRootLower 同量级。
         */
        float MaxRootRise{0.30F};
        /**
         * @brief 身体单 tick 竖向位移超过它就当作一次"跳变"并整段吸收（米）。
         *
         * 0.05 m：高于坡面在冲刺下的逐 tick 落差（32° 时 0.057 m 量级仍会触发，但坡面上的
         * 吸收只是几厘米、且立刻释放），低于一级台阶（0.15–0.30 m）。
         */
        float RootJumpThreshold{0.05F};
        /**
         * @brief 行走时是否让显示根去追"最低的那只脚"。
         *
         * 身体高度**连续跟随地形**时（融合档的内核地面跟随：坡面直接贴、踏面按低通摊开）不用追：
         * 脚与支撑面的差本来就只剩几厘米，追它会把连续曲线拽回锯齿（实测坡面可见阶跃从 6 mm
         * 涨到 27 mm）。身体高度来自**中心射线**时（动画子集）必须追：射线只给出中心处的高度，
         * 两只脚各自的支撑面差要由根补偿，否则坡上 foot contact 判定整体失效。
         */
        bool RootFollowFeet{true};

        /**
         * @brief 连续行走时参与根重基的最大悬空量（分层地面用）。
         *
         * 分层地面（坡面 / 台阶）上两脚支撑面本来就不同，悬空的那只多半是腿长够不着，应当参与；
         * 但接触闩锁有 0.08 s 保持，刚离地的摆动脚也带"接触"标记，窗口太大会让它每步把根拽下去。
         * 6 cm 是两者之间的折中。
         */
        float RootContactWindow{0.06F};
        /**
         * @brief 显示根释放跳变的低通半衰期（秒）与每 tick 变化限速。
         *
         * 0.06 s 让 0.18 m 的跨级在约 0.18 s 内走完（一次支撑相 0.33 s 的一半），骨盆是坡道式
         * 跟随；0.02 s（旧值）等效于瞬移，可见高度就是一帧一级的台阶。
         */
        float RootHalfLife{0.02F};
        float RootRiseRateMps{1.6F};
        /** 显示根重基的竖直加速度上限，m/s²；换脚时根目标的阶跃被摊成连续过渡。 */
        float RootAccelerationMps2{20.0F};
        /** 根重基死区：小于它的重基不写姿态。 */
        float RootTolerance{0.005F};
        /**
         * @brief 接触判定窗口：脚的静止位移落在这个范围内就算踩在支撑面上。
         *
         * 运行时 @c MotionReport 的足相位来自所选帧，连续 8 向混合与惯性化过渡时
         * 与**显示姿态**的脚并不一致（实测摆动脚被标成支撑相）。这里用几何判据加
         * 迟滞自己维护接触状态，相位只作为调试显示。
         */
        float ContactWindow{0.04F};
        /** 接触中允许脚抬离的高度；超过它就认为已经离地。 */
        float ContactLoseWindow{0.25F};

        /**
         * @brief 允许出现“插进踏面”的深度；超过它就不再算支撑脚。
         *
         * 平地 Walk 的摆动脚会从胶囊平面下方经过，台阶上就是插进下一级立面。那种脚
         * 不是支撑脚：既不能拿它去压低根，也不该在单帧里把整只脚弹出来——按正常抬脚
         * 限速把它抬回踏面就好。
         */
        float EmbedTolerance{0.05F};
        /** 离地后最多保持“接触”的时间：覆盖胶囊上一级台阶的瞬移与短暂的抬脚。 */
        float ContactHoldSeconds{0.08F};
        /** 低于该水平速度且没有移动输入时按“站立跨级”处理：脚可以离支撑面一整个台阶。 */
        float SlowSpeedMps{0.50F};
        /** “整具姿态偏移”兜底要求两脚在模型空间都基本不动（低于该速度）。 */
        float StaticRiseLimitMps{0.20F};

        /** 胶囊单 tick 位移超过它就当作传送：脚部状态整层复位。 */
        float TeleportDistanceMeters{0.50F};
        /**
         * @brief 脚相对模型上升超过它就不再算支撑。
         *
         * 胶囊跨上台阶时整只脚会随根一起被抬高，但**模型空间**里没动；真正抬脚
         * （摆动/离地）在模型空间里是向上运动的。用模型空间速度区分这两种“脚离地”
         * 才能让根只在跨级时下沉，而不是每一步都跟着摆动脚往下掉。
         */
        float ContactRiseLimitMps{0.30F};
        /** 坡面脚掌朝向的接近距离。 */
        float PitchContactRange{0.12F};
        /**
         * @brief 坡面脚掌朝向：脚掌与支撑面同一朝向且接近时按法线旋转。
         *
         * 静止支撑脚要**完全**贴合坡面：抬脚 IK 只会竖直平移，脚掌不转到坡面上时
         * 只能让趾尖或脚跟其中一端点着坡。摆动脚只做部分朝向，保留 authored 的脚踝。
         */
        bool AlignFeet{true};
        float StanceAlignWeight{1.0F};
        float SwingAlignWeight{0.35F};
        float MaxAlignRadians{0.65F};
        /** 朝向权重的低通半衰期；支撑相只有约 0.5 s，太慢会让半个支撑相都压在趾尖上。 */
        float AlignHalfLife{0.05F};
        /** 摆动脚前方台阶的竖直净空；只抬脚，不改水平轨迹。 */
        bool EnableSwingClearance{true};
        /**
         * @brief 摆动脚台阶净空的前视距离（米）。
         *
         * 0.30 m 让脚在跨过立面之前大约 0.15 s 就开始抬（3 m/s 抬脚限速能把 0.21 m 抬完），
         * 又不会让整段摆动都折着膝盖（0.40 m 时台阶用例的腿伸直比从 0.67 掉到 0.59）。
         * 0.22 m 只够提前 0.1 s，脚会先插进立面。
         */
        float SwingLookahead{0.30F};
        float SwingMinRise{0.03F};
        float SwingClearance{0.03F};
    };

    struct GroundingFootState
    {
        GroundingPhase Phase{GroundingPhase::Air};
        /** 平滑后的竖直修正；正值抬脚，负值把悬空支撑脚压向地面。 */
        float Lift{0.0F};
        /** 平滑后的坡面 pitch 权重。 */
        float PitchWeight{0.0F};
        /** 几何接触闩锁；根重基与摆动净空都读它，而不是读运行时足相位。 */
        bool Contact{false};
        /** 脚离开接触窗口后累计的时间。 */
        float ContactSeconds{0.0F};
        /** 本 tick 之前是否在接触；用来识别“刚落地”的一帧。 */
        bool PreviousContact{false};
        /** 脚底在模型空间的高度与上升速度（不含胶囊/显示根位移）。 */
        float SoleModelY{0.0F};
        float SoleModelRiseMps{0.0F};
        bool HasSoleSample{false};
        /**
         * @brief 接触期间冻结的支撑平面（世界空间）。
         *
         * 没有水平脚锁时，支撑脚会随身体在踏面上滑动；滑过踏步边缘后新测的支撑面
         * 会突然低一级，根跟着它掉 0.18 m，整个人每级台阶都要沉一下。接触期间把支撑
         * 平面钉在落脚时的那一面，脚的支撑高度就只可能因为滑进更高立面而升高。
         * 偏移量由“决定静止位移的探针点实际命中的支撑点”给出，不能用脚参考点；
         * 后者在脚掌俯仰时高于鞋底，会把平面锚在半空。
         */
        bool HasPlane{false};
        Vec3 PlaneNormal{0.0F, 1.0F, 0.0F};
        float PlaneOffset{0.0F};
    };

    struct GroundingState
    {
        std::array<GroundingFootState, MaxFeet> Feet{};
        /** 显示根竖直偏移；由接触脚里最低的那只驱动，向下直接生效、向上慢回升。 */
        float RootOffset{0.0F};
        /**
         * @brief 显示根重基的竖直速度（m/s），用于加速度限幅。
         *
         * 根目标是多只接触脚里**最低**的那个需求；换脚/接触闩锁切换时目标会阶跃，
         * 只限速度会让根在两帧间 ±1.6 m/s 来回翻（显示姿态 209 m/s²，关节 0）。
         * 给速度再加一条加速度上限，根的换脚过渡变成连续的加减速。
         */
        float RootVelocity{0.0F};
        /** 上一 tick 的胶囊位置；用来识别移动壳的跨级瞬移与传送。 */
        Vec3 PreviousPosition{};
        bool HasPositionSample{false};
    };

    struct GroundingDebug
    {
        std::uint32_t FootCount{0U};
        /** 脚底参考点（趾/跟中点 + 鞋底偏移）与它的 IK 目标。 */
        std::array<Vec3, MaxFeet> SoleWorld{};
        std::array<Vec3, MaxFeet> TargetWorld{};
        /** 脚底参考点下方的支撑面。 */
        std::array<Vec3, MaxFeet> SurfacePoint{};
        std::array<Vec3, MaxFeet> SurfaceNormal{};
        std::array<float, MaxFeet> SurfaceHeight{};
        std::array<GroundingPhase, MaxFeet> Phase{};
        std::array<std::uint32_t, MaxFeet> Flags{};
        std::array<float, MaxFeet> Lift{};
        std::array<float, MaxFeet> PitchWeight{};
        /** 脚底参考点是否命中支撑面。 */
        std::array<bool, MaxFeet> HasSole{};
        /** 脚底参考点的穿透量（支撑面 − 脚底）；负值表示悬空。 */
        std::array<float, MaxFeet> SolePenetration{};
        /** 脚相对自己的支撑面的残差净空；正值悬空，负值穿透（IK 被夹紧时不为 0）。 */
        std::array<float, MaxFeet> Clearance{};
        /** 逐脚静止位移（本 tick 的修正目标之前）与实际写回姿态的位移。 */
        std::array<float, MaxFeet> RestShift{};
        std::array<float, MaxFeet> Applied{};
        /** 当前显示根偏移与本 tick 的重基目标。 */
        float RootOffset{0.0F};
        float RootTarget{0.0F};
    };

    struct GroundingInput
    {
        /** 支撑探针；为空时整层不动作。 */
        GroundProbe Probe{nullptr};

        const void* ProbeUserData{nullptr};
        const MotionReport* Report{nullptr};
        Vec3 Position{};
        float Yaw{0.0F};
        Vec3 Velocity{};
        bool HasMoveInput{false};
        float DeltaSeconds{0.0F};
    };

    /**
     * @brief 对显示姿态做支撑面探测、显示根重基与逐脚竖直 IK。
     *
     * 只写显示姿态的根局部平移、踝旋转与腿局部旋转；不移动角色位置、不改水平脚位。
     */
    void UpdateGrounding(GroundingState& InOutState,
                         const GroundingConfig& InConfig,
                         const GroundingInput& InInput,
                         const Skeleton& InSkeleton,
                         Pose& InOutPose,
                         GroundingDebug& OutDebug) noexcept;
}  // namespace Cbl::Anim
