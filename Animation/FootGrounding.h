// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootGrounding.h
 * @brief 动画层接地：逐点支撑探针、接触闩锁、显示根重基与逐脚竖直 IK。
 *
 * 引擎无关：支撑面由 @ref GroundProbe 回调提供；运行时与任何宿主共用同一套先埋后抬。
 *
 * 这一层只改最终显示姿态，不写查询、搜索、@c MotionReport 或运行时脚锁状态。
 *
 * 几何真值只有**一套**：宿主从蒙皮网格拟合的鞋底足迹（@c FootDefinition::SoleLocal，
 * 折算成前缘中点 / 后缘中点 / 质心三点）。探针、逐脚 IK 的度量点、悬空量、安全网与调试
 * 输出全部读这一套；@c FootSolePoint（趾/跟骨中点 + 世界竖直偏移）只作为**两骨 IK 的
 * 驱动点**出现——它随脚掌俯仰会和可见鞋底分家，不能用来判贴地。
 *
 * 每 tick 的顺序：
 *
 * 1. **显示根写入之前**逐脚测量：三点支撑探针（向上 @c ProbeUp、向下 @c ProbeDown）、
 *    可见鞋底正下方的落位探针（短窗口）、坡面脚掌朝向、接触闩锁与冻结平面、软落位权重。
 * 2. **显示根**按地形、身体跳变与脚部需求求目标，经半衰期 / 限速 / 加速度限幅后写进
 *    姿势根。它只负责"离散跳变"，不追每一步的脚。
 * 3. **逐脚竖直 IK**：把第 1 步测到的全部需求换算成相对抬脚量（减去根偏移），支撑脚给
 *    完整落位、摆动脚只给穿透修正与**一条连续**的软落位下降，再用两骨 IK 把可见鞋底
 *    送到支撑面 + @c Skin。
 *
 * 平地、坡面与台阶使用同一条路径；平地上的脚掌滚动靠死区与低通保持 authored 姿态。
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

    /**
     * @brief 本 tick 的竖直修正目标由哪一条通道写入（调试用）。
     *
     * 有一条以上的通道会写同一个目标，出问题时"哪个分支赢的"比数值本身更重要：同一条腿在相邻
     * 两帧由不同通道接管时，目标会按两套口径各给一次（实测坡面屋脊上 0.04 m/tick 的脚跳）。
     */
    enum class GroundingLiftSource : std::uint8_t
    {
        None = 0U,
        /** 坡面单点落位（@c GroundingConfig::FootPlacement）。 */
        Placement = 1U,
        /** 旧口径的穿透补抬（三点残差超过 @c PenetrationTolerance）。 */
        Penetration = 2U,
        /** 旧口径的贴地压脚（三点残差落在接触窗口内）。 */
        Contact = 3U,
        /** 落地前的软吸附（@c SoftAttachMeters）。 */
        SoftAttach = 4U,
        /** 坡面三点的补抬安全网（@c FootPlacementSafetyMeters）。 */
        Safety = 5U,
        /** 穿透优先于落位（@c RestShift 高于落位目标）。 */
        RestFirst = 6U,
        /**
         * @brief 摆动脚的地形跟随基线：把**作者高度**换算到脚自己脚下的地面。
         *
         * 姿势是身体相对的：身体在坡 / 屋脊上时，摆到下坡一侧的脚相对自己脚下的地面会凭空
         * 高出"地形落差"。实测 22° 屋脊横穿，摆动脚在落地前约 0.5 s 里高出自己的支撑面
         * 13–18 cm——玩家看到的就是"先悬空、后落下"。
         */
        TerrainFollow = 7U,
    };

    enum class GroundingFlag : std::uint32_t
    {
        None = 0U,
        /** 至少一个探针点命中支撑面。 */
        HasSurface = 1U << 0U,
        /** 该脚做了水平旋转、竖直抬脚或根重基。 */
        Adjusted = 1U << 1U,
        /** 预留（旧口径的摆动台阶净空；当前未实现，见 GroundingConfig::AlignFeet 一节）。 */
        Reserved = 1U << 2U,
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
        /**
         * @brief 是否用宿主从**蒙皮网格**拟合的鞋底足迹做主参考（默认开）。
         *
         * 网格鞋底比足骨低 5–8 cm，参考点因此会整体下移。只有**身体高度由位移层接管**的
         * 路径能承受这个改变（融合档：胶囊贴地、脚由逐脚 IK 各自落位）。动画子集的身体高度
         * 来自中心射线，参考点下移会直接变成整只脚穿透地面（实测台阶 contact 直接掉、
         * 楼梯转身穿透 8.7 cm），所以那边保持旧口径。
         */
        bool UseMeshSole{true};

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
         * @brief 摆动脚"跨上台阶"净空抬脚的上限（米），独立于 @ref MaxFootLift。
         *
         * 取 0.36 覆盖 0.30 m 台阶 + 3 cm 净空；再高会撞腿长夹紧（@c MaxReachScale）。
         *
         * @note 这一层**没有**独立的摆动脚净空通道：过台阶的抬脚来自 authored 动画弧 + 落位 /
         *       软落位 + 安全网。前视抬脚（0.22–0.40 m）试过并回退——短的会先插进立面，长的
         *       把整段摆动折着膝盖（腿伸直比 0.67 → 0.59）。保留字段供宿主做显式落脚规划。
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
        /**
         * @brief 摆动脚"落地前就开始贴地"的距离（米）；0 关闭软吸附。
         *
         * 旧口径只在鞋底进入接触窗口（@ref ContactWindow，4 cm）之后才把脚下放，而且那一下
         * 还挂在 40 ms 低通上：玩家看到的是"脚先悬着、接触那一帧被拽下去"。这里把落位目标
         * 提前到离地 @c SoftAttachMeters 就开始按 smoothstep 权重生效——权重从 0 连续涨到 1，
         * 脚在落地前就已经按曲线**持续下探**，落点位置与速度都连续，没有最后一帧的吸附。
         *
         * 只在"脚不在上升"（模型空间竖直速度低于 @ref SoftAttachRiseLimitMps）且鞋底高于
         * 支撑面时生效：抬脚相不会被往下拽，穿透仍然立即修正。
         */
        float SoftAttachMeters{0.12F};
        /** 软吸附权重的时间常数（半衰期，秒）：权重本身也要连续，不能随探针噪声翻。 */
        float SoftAttachHalfLife{0.05F};
        /** 软吸附权重每 tick 的变化率上限（1/s）：0.12 m 的窗口按 4/s 走完约 0.2 s。 */
        float SoftAttachRatePerSec{4.0F};
        /** 允许软吸附的模型空间竖直速度上限（m/s）；脚在往上抬时不吸附。 */
        float SoftAttachRiseLimitMps{0.20F};
        /**
         * @brief 离地后至少等这么久才允许软吸附（秒）。
         *
         * 蹬离相的头几十毫秒脚在模型空间里几乎不动（速度约 0），只看速度会让"脚趾还粘在
         * 地上"——实测把蹬离脚按回去 0.09 m。接触闩锁丢掉接触之后才开始计时，摆动相正常
         * 落地（离地 0.2–0.35 s）远在这个窗口之外。
         */
        float SoftAttachDelaySeconds{0.08F};
        /**
         * @brief 摆动脚"开始把身体往下拉"的距离（米）：比 @ref SoftAttachMeters 大一级台阶。
         *
         * 下楼梯时前脚整段摆动都在下一级踏面上方 0.18 m 左右：脚自己够不着（腿长夹紧），
         * 只有身体先下去一截它才落得到。所以身体的预判窗口要比脚的落位窗口大一整级台阶——
         * 0.30 m 覆盖课程地形的一级台阶（0.18–0.20 m）。
         */
        float BodyDemandMeters{0.30F};
        /**
         * @brief 脚部需求写进显示根/身体的比例（0–1）。
         *
         * 1 = 脚要多少身体就给多少（腿只付剩余量）；0.5 = 身体与腿各付一半。小于 1 时身体
         * 的动作更保守、腿的修正更多，抬脚量因此更容易撞腿长夹紧。
         */
        float BodyDemandGain{1.0F};
        /** 显示根向下吸收上限；一级台阶 0.18–0.25 m。 */
        float MaxRootLower{0.30F};
        /**
         * @brief 显示根向上吸收上限（米）。
         *
         * 身体从台阶上**掉下一级**时，姿态保持原来的高度、再平滑落下去（否则就是"先被压下去
         * 再弹出来"）。根因此必须能取正值；上限与 @ref MaxRootLower 同量级，并且
         * @ref MaxFootLower 必须覆盖它，否则脚够不到下层的支撑面、会悬空。
         */
        float MaxRootRise{0.30F};
        /**
         * @brief 身体竖向位移**超出"沿支撑面应该抬的量"**超过它就当作一次跳变并整段吸收（米）。
         *
         * 判据是几何的：`jump = Δbody_y − (−n_xz·Δp_xz / n_y)`。坡面上第二项正好等于身体的抬升，
         * jump ≈ 0；踏面上法线竖直、第二项为 0，jump 就是一整级（±0.15–0.30 m）。因此阈值只
         * 需要比探针与量化噪声大一点：0.03 m。
         *
         * @note 旧口径是"|Δbody_y| > 0.05 就算跳变"，那在冲刺上 32° 坡时**每 tick 都成立**
         *       （5.7 cm/tick），显示根被一路吸到下限再弹回——坡上看到的上下抖动有一半来自它。
         */
        float RootJumpThreshold{0.03F};
        /**
         * @brief 行走时是否让显示根去追"最低的那只脚"。
         *
         * 身体高度由内核**逐 tick 精确吸附**到支撑面时（融合档）不用追：脚与支撑面的差本来就只剩
         * 几厘米，追它会把曲线拽回锯齿（实测坡面可见阶跃从 6 mm 涨到 27 mm），离散的踏面已经由
         * "跳变吸收"处理。身体高度来自**中心射线**时（动画子集）必须追：射线只给出中心处的高度，
         * 两只脚各自的支撑面差要由根补偿，否则坡上 foot contact 判定整体失效。
         *
         * 关闭它同时打开"按支撑面预测剩余量"的跳变吸收（见 @ref RootJumpThreshold）。
         */
        bool RootFollowFeet{true};

        /**
         * @brief 只在**倾斜**支撑面上追脚（融合档）。
         *
         * 坡面上身体逐 tick 精确贴地，前后脚各自的支撑面差 = 跨距 × tanθ（32°、跨距 0.2 m 时
         * 12 cm），而姿态是直立的：靠后的那条腿会够不到地，逐脚 IK 被腿长夹紧（实测残余 6–7 cm）。
         * 让显示根按"最低的那只脚"下沉几厘米（等于在坡上微蹲）就把腿放回可达范围。
         * 平地与踏面（法线竖直）不追——那里身体已经精确贴地，追脚只会把曲线拽回锯齿。
         */
        bool RootFollowFeetOnSlopesOnly{false};
        /**
         * @brief 显示根的参考点是否取**最低的腿部模型点**（鞋底中点）而不是三点取 max（默认关）。
         *
         * 融合档（胶囊身体）必须开：三点 max 是"最高的那只脚/最高的那个点"的要求，拿它当身体
         * 参考会让身体悬在下坡脚够不着的高度上（坡上实测 6–8 cm）。
         * 动画子集（身体高度来自中心射线）保持旧口径：它的根已经在追脚，换参考点会让楼梯
         * 转身用例的支撑脚多插 3 cm。
         */
        bool RootReferenceLowestFoot{false};
        /**
         * @brief 坡面上显示根的**静态微蹲量**（米，按"半站距"给）：`crouch = 本值 × tanθ`。
         *
         * 坡上两脚各自的支撑面差 = 站距 × tanθ，直立姿态里靠后的那条腿差这一截。只按每帧
         * 脚的残差去追（`min over feet`）会形成**根 ↔ 脚 的反馈**：闩锁一翻，根目标就跳
         * 5 cm，脚跟着根跳——实测支撑脚单 tick 位移 80 mm。
         * 改成由支撑面倾角直接算出的静态量（对连续坡面天然平滑），反馈回路就断了。
         * 0.12 m ≈ 站立时的半站距。
         */
        float SlopeCrouchMeters{0.12F};

        /**
         * @brief 是否按"**可见鞋底**正下方的真实地面"落位（默认开）。
         *
         * 这是修"脚悬在坡面上方、再一跳一跳"的正解：目标取自**单点 + 短窗口**，地形连续则目标
         * 连续，因此可以直接到位、不需要低通（低通正是浮空的来源，限速正是跳变的来源）。
         */
        bool FootPlacement{true};
        /** 落位探针的向上窗口（米）；故意小，避免把脚上方的更高踏面当成脚下的地面。 */
        float PlacementProbeUp{0.06F};
        /** 落位探针的向下窗口（米）；要覆盖"脚悬在坡面上方"的那几厘米。 */
        float PlacementProbeDown{0.25F};
        /** 趾/跟穿透超过它才补抬（米）：让同一平面内的毫米级差异不会来回切换。 */
        float FootPlacementSafetyMeters{0.03F};
        /**
         * @brief 坡面落位每 tick 的姿态修正上限（米）。目标本身连续，这个上限只压"病态跳"：
         *        补抬安全网触发、或支撑面在棱上换层时，目标会一步跳 8–9 cm。
         */
        float FootPlacementStepMeters{0.03F};
        /**
         * @brief 摆动脚在落地前这个距离内就主动往地面放（米）。
         *
         * 只对**正在下降**的摆动脚生效：它让脚以上下 0 的高度进入接触闩锁，避免"先悬 2–3 cm
         * 再被落位拽下来"的每步一次的小跳。
         */
        float PlacementApproachMeters{0.06F};
        /** 是否用三个探针点的最小二乘俯仰补正脚掌姿态（默认开）。 */
        bool PointFitPitch{true};
        /** 是否用侧向探针量出来的侧倾（默认开；关掉则退回"侧倾只由支撑法线给出"）。 */
        bool LateralFitRoll{true};
        /**
         * @brief 曲率修正的权重（0–1）。残差沿**当前支撑平面**量，平面地形上恒为 0，
         *        只有屋脊 / 凹角这类曲率处才起作用。
         */
        float PointFitWeight{0.50F};
        /** 三点支撑高度的高差上限（米）：超过它按踏步处理，不做拟合。 */
        float PointFitMaxSpanMeters{0.15F};
        /**
         * @brief 平地 / 共面支撑面上是否也把竖直目标**直接**给到位（默认开）。
         *
         * 平地的目标仍是三点口径（`RestShift` = 三个连续探针位移的 max = 真实接触点的要求），
         * 只是去掉 40 ms 低通。**实测否掉**：三点 max 在接触点切换处只有 C0 连续，
         * 直接给到位会让根关节出现 400 m/s² 的加速度（方向探针门限 350）、急停探针的
         * 关节单 tick 位移涨到 0.218 m。平地继续走低通。
         */
        bool FootPlacementFlat{false};

        /**
         * @brief 兜底"整具姿态相对代理偏高"的修正（两脚都悬空 >2 cm 时按最低的脚把根压下去）。
         *
         * 它服务的是身体高度只来自**中心射线**的动画子集：射线只回答脚下那一层，两脚各自的
         * 支撑面差要根来补。融合档的身体逐 tick 精确贴地、脚由 IK 各自落位，这条兜底只会
         * 在冲刺腾空帧把根拽一下（实测把冲刺上楼的可见阶跃从 0.065 顶到 0.09）。
         */
        bool EnableHoverFallback{true};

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
        /**
         * @brief 释放速率随**水平速度**放大，1/s：`rate = max(RootRiseRateMps, speed × 本值)`。
         *
         * 一级台阶的释放必须在**下一次落阶**之前走完，否则欠量累积到吸收上限、可见高度就在上限
         * 处跳一整级。台阶间距是固定的（一级 0.35 m），所以步频与水平速度成正比：走路 1.07 m/s
         * 时一级 0.18 m 隔 0.33 s，冲刺 5.5 m/s 时只隔 0.064 s（竖向 2.8 m/s）。固定 1.6 m/s
         * 的释放速率在冲刺上台阶时每级只能放掉约 0.10 m，三级之后根就贴到吸收上限。
         *
         * 取 0.70：冲刺时 3.85 m/s（每 tick 0.064 m，一级 3 个 tick 放完），走路时 0.75 m/s，
         * 低于基础速率，因此**不影响**正常步频下的可见平滑度。
         */
        float RootRiseRatePerSpeed{0.70F};
        /**
         * @brief 显示根**快贴到吸收上限**时的释放加速：触发比例（占 @ref MaxRootLower）与倍率。
         *
         * 正常步频下根最多吸收一级（0.18 m），靠 @ref RootRiseRateMps 与
         * @ref RootRiseRatePerSpeed 就放得完。冲刺上楼梯（一级只隔 3–4 个 tick，竖向 2.8 m/s）
         * 放不完时欠量会累积到上限；上限一撞，可见高度就在那儿跳一整级。这一档只在"快撞上限"
         * 时介入，因此不影响正常步频下的可见平滑度。
         */
        float RootRiseRateLimitFraction{0.70F};
        float RootRiseRateBoost{2.00F};

        /**
         * @brief 显示根是否按**脚部需求**连续跟随（默认开）。
         *
         * 胶囊的地面跟随是"身体中心下方的支撑面"的**精确分段函数**：坡面连续，踏面一级一
         * 整步。它本身没有错（物理代理就该贴地），但它**不知道脚在哪儿**——跨上一级台阶的
         * 那一帧，脚早在十几个 tick 之前就已经被 IK 抬到上面一层了。旧口径只在跨级那一帧
         * 把整整一级同帧吸进显示根（@c RootJumpThreshold），于是"身体先不动、脚先被拉上去 /
         * 身体先掉、脚再被拽回来"。
         *
         * 打开后显示根的目标改成"让脚的竖直修正回到 0"（@c GroundingFootState::Lift 的加权
         * 平均）：脚一开始被 IK 抬起/放下，显示根就跟着走，跨级那一帧只补剩余量。楼梯因此
         * 是**身体跟着脚下探/上抬**，而不是脚跟着身体被吸。
         */
        bool RootFollowFootDemand{true};
        /**
         * @brief 按脚部需求跟随的限速（m/s）：显示根的追赶速度，与 @ref RootRiseRateMps 取大者。
         *
         * 跨一级 0.18 m 的台阶：1.5 m/s 时 0.12 s（一次支撑相的三分之一），2.5 m/s 时 0.07 s。
         * 太慢会让脚再次被腿长夹紧（"浮空"的来源），太快就是可见的一帧一级。
         */
        float RootFootDemandRateMps{1.20F};
        /**
         * @brief 只在**离散踏面**（非连续坡面）上按脚部需求跟随（默认开）。
         *
         * 连续坡面上身体本来就逐 tick 精确贴地，脚部需求只是几厘米的走路起伏；跟着它走会把
         * 已经调好的坡面曲线拽出每步一次的上下（旧实现的"坡面小抖动"）。踏面（楼梯、路缘、
         * 高台）才是需要提前量子的地方。
         */
        bool RootFootDemandOnStepsOnly{true};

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
         * @brief 接触释放的**几何**阈值（米）：整只脚都在支撑面上方这么多时立即退出接触。
         *
         * 速度判据（@ref ContactRiseLimitMps）要过 30 Hz 低通，坡上蹬离后要 4–8 tick 才越线，
         * 这几帧脚已经离地 4–7 cm 却还挂着"支撑相"（实测 22° 坡支撑相悬空峰值 6.4 cm），
         * 玩家看到的就是"脚浮在半空"。几何判据没有延迟：三点里要求最低的那个都低于这个
         * 阈值，说明脚真的离开了地面。取 4 cm——坡面支撑相的正常波动到 3 cm 为止。
         */
        float ContactReleaseMeters{0.04F};

        /**
         * @brief 支撑脚**世界锚定**的最大修正距离（米，0 = 关闭）。
         *
         * 融合档的显示姿态没有把支撑脚钉在世界里：脚位 = 身体位移 + 姿态里的脚位，横移片段
         * 的步幅与身体横移速度对不上时，支撑脚就跟着身体走——实测 12° 坡侧向横移单帧滑移
         * 2.4 cm（1.4 m/s），三维统计每 166 帧里有 19 帧超过 2 cm。竖直量只有毫米，所以
         * 只看竖直的指标一直显示"干净"。
         * 这里在接触期间把脚的**XZ** 拉回进入接触时记录的世界锚点，差值交给两骨 IK（只解
         * 膝/踝），蹬离时释放。上限防止把腿拽长。
         */
        float StanceAnchorMeters{0.0F};

        /**
         * @brief 支撑相允许的**世界**滑移速度（米/秒，0 = 不检查）。
         *
         * 支撑的定义是"脚在世界里不动"。融合档的接触闩锁只看竖直位移，脚可以被判成支撑相
         * 却以 1.4 m/s 在世界里横移（实测 12° 坡侧向横移 2.4 cm/帧）——接地层于是把它按在
         * 地面上，玩家看到的是"脚在滑 / 被拽"。超过这个速度就不再算支撑，脚正常摆出去。
         */
        float ContactSlipMps{0.0F};

        /** 滑移 / 离地释放后，至少保持摆动的时长（秒）。 */
        float ContactRelatchCooldown{0.12F};

        /**
         * @brief 坡上允许**摆动脚提前接地**：首次鞋底进入接触窗口就锚定并进入接触。
         *
         * 上坡时大跨步的摆动脚会被升高的坡面提前接住；如果只认 authored Support，
         * 这段接触会被丢掉，跑步只能靠加大 GRF 硬顶。打开后首次接触即锚定 XZ，
         * 但仍受 @ref SlopeEarlyAnchorMeters 与离地/抬脚释放约束。
         */
        bool EarlySlopeContact{false};
        /** 提前接地脚的最大世界锚定修正（米）。 */
        float SlopeEarlyAnchorMeters{0.20F};
        /** 提前接地脚的锚定速率上限（米/秒）；要跟得上跑步触地时的脚速。 */
        float SlopeEarlyAnchorRateMps{20.0F};

        /** 相邻 tick 的鞋底世界位移超过它，就当作传送（换片段 / 重建），不计入速度。 */
        float SoleTeleportMeters{0.30F};
        /** 锚点修正的速率上限（米/秒）。 */
        float StanceAnchorRateMps{1.5F};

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
        float SwingAlignWeight{1.0F};
        float MaxAlignRadians{0.80F};
        /** 朝向权重的低通半衰期；支撑相只有约 0.5 s，太慢会让半个支撑相都压在趾尖上。 */
        float AlignHalfLife{0.05F};
        /**
         * @brief 脚掌转到支撑法线的**角速度上限**（rad/s）。
         *
         * 脚掌绕踝转 32° 时，鞋底前端要挪 0.2 m × sin32° ≈ 10 cm。权重按"接触就乘 6 倍"
         * 直接跟上时，这一下就是单帧 8–10 cm 的位移——玩家看到的"浮空跳变"有一半来自这里
         * （实测支撑脚单 tick 世界位移 86 mm）。6 rad/s 把一级台阶的俯仰摊到 5–6 帧。
         */
        float MaxAlignRateRadPerSec{20.0F};

        /**
         * @brief 探针**失效**时允许沿用上一 tick 支撑面的时长（秒，0 = 关闭记忆）。
         *
         * 竖直探针只从鞋底上方 @ref ProbeUp 起投：冲刺上 32° 坡时摆动脚的作者位置比它自己
         * 脚下的坡面低 20–30 cm（片段是按平地编的），探针起点因此落在坡面**以下**，整帧
         * 打空。旧口径把"打空"当成"测得 0"：三点残差 = 0，扣掉显示根偏移后正好超过穿透容差，
         * 于是落位目标从 0.31 m 塌到 0.06 m，脚在 4 个 tick 里掉 16 cm，探针重新命中后再被
         * 安全网抬回来——玩家看到的就是坡上"腿一抖"、脚掌"闪一下"。
         *
         * 记忆的作用是把"没有信息"和"测得零"分开：窗口内沿用上一 tick 的支撑平面继续给目标
         * （连续），窗口外才真正放开（走出台沿 / 腾空）。
         */
        float SupportMemorySeconds{0.20F};
        /** 沿用法线时脚步与记忆平面的最大竖直距离（米）：超过它说明已经离开那一层。 */
        float SupportMemoryRangeMeters{0.50F};

        /**
         * @brief 逐脚竖直修正的**加速度上限**（m/s²，0 = 关闭）。
         *
         * 抬脚量的速度上限（@ref MaxLiftRateMps）只保证单帧位移有界，不保证速度连续：目标在
         * 相邻两帧反向时（通道接管、坡面换层），脚会以 +3 m/s 抬、下一帧以 -3 m/s 落，玩家
         * 看到的是"腿在抽"。这一项把**速度变化率**封顶，换向因此至少跨两个 tick。
         *
         * 取 200 m/s²（每 tick 3.3 m/s）：正常步态与坡面落位的单帧变化都低于它，只有病理帧
         * （探针失而复得、目标整段反向）才会被削。压到 90 会让 32° 冲刺的行程从 5.68 m 掉到
         * 5.15 m——那时它限制的已经不是抖动，而是必需的落位。
         *
         * 只作用于**抬脚量本身**：显示根同帧搬走的位移是姿态空间换算（脚在世界里没动），
         * 必须在同一 tick 精确补掉，不能被限速。
         */
        float LiftAccelerationMps2{200.0F};
    };

    struct GroundingFootState
    {
        GroundingPhase Phase{GroundingPhase::Air};
        /** 平滑后的竖直修正；正值抬脚，负值把悬空支撑脚压向地面。 */
        float Lift{0.0F};
        /** 平滑后的坡面 pitch 权重。 */
        float PitchWeight{0.0F};

        /** 上一次使用的支撑法线：用来识别坡度**突变**（屋脊 / 坡脚），突变时权重直接到位。 */
        Vec3 PreviousAlignNormal{0.0F, 1.0F, 0.0F};
        bool HasPreviousAlignNormal{false};
        /**
         * @brief 软落位权重（0–1）：摆动脚落地前这个权重涨起来，脚因此**连续**下探到落点。
         *
         * 它是"摆动脚下降"的**唯一**驱动（目标 = 离地量 × 权重），权重在接地时等于 1，
         * 因此没有"某条门限通道在最后几厘米接管"的跳变。权重取两个连续量的较大者：
         * 下落进度（从摆动最高点算）与落位窗口接近度（离地 ≤ @ref PlacementApproachMeters）。
         * 它同时是"这只脚的身体高度需求有多少话语权"。
         */
        float SoftAttach{0.0F};
        /**
         * @brief 本次摆动里鞋底中点的**最高世界高度**（米）。
         *
         * 落位权重按"下落进度"给：\f$progress = drop / (drop + gap)\f$，\c drop 是从这个峰值
         * 已经下落了多少。没有下落时权重为 0（摆动前期不会被按回地面），接近落地时趋近 1
         * （落点就是落位目标本身，而不是播完再吸）。
         */
        float SwingPeakSoleY{0.0F};

        /** 支撑脚的世界锚点（进入接触那一帧的脚底中点世界位置）。 */
        Vec3 AnchorWorld{};
        bool HasAnchor{false};

        /** 上一 tick 的鞋底中点世界位置与其**世界速度**（米/秒）。 */
        Vec3 PreviousSoleWorld{};
        bool HasPreviousSoleWorld{false};
        float SoleWorldSpeedMps{0.0F};
        /**
         * @brief 释放之后的**再闩锁冷却**（秒）。
         *
         * 滑移释放如果下一帧就被重新闩上，接触状态会每帧翻一次（实测 32° 横移 63/200 帧、
         * 且滑移帧占 59/93），接地层于是每帧都把脚按回地面——看到的还是滑。释放后至少
         * 保持摆动一段时间，一个步态周期一次支撑。
         */
        float SwingLockoutSeconds{0.0F};
        /**
         * @brief 这只脚"够不着地"的量（米，负值 = 鞋底悬在它自己的支撑面上方）。
         *
         * 逐脚修正按**本 tick 的最终姿态**量出来，供下一 tick 的身体高度需求加权使用：
         * 腿长不够的悬空量只能由身体下探解决，逐脚 IK 把它夹在原地就是玩家看到的浮空。
         */
        float BodyDemand{0.0F};
        /** 这只脚在身体高度需求里的权重（支撑相 1、落地前的摆动脚按软吸附曲线、抬起 0）。 */
        float BodyDemandWeight{0.0F};
        /** 几何接触闩锁；根重基与摆动净空都读它，而不是读运行时足相位。 */
        bool Contact{false};
        /** 脚离开接触窗口后累计的时间（只在"曾经接触过"之后计时，用于接触闩锁的保持窗口）。 */
        float ContactSeconds{0.0F};
        /**
         * @brief 脚离开支撑面（或开局至今）累计的时间，与是否接触过无关。
         *
         * 软吸附与身体高度需求用它做"蹬离冷却"：离地后头几十毫秒里脚在模型空间几乎不动
         * （速度约 0），只看速度会把正在蹬离的脚按回地面（实测 0.09 m）。@c ContactSeconds
         * 只从"接触过之后"开始计，摆动脚第一次落地前恒为 0，不能直接用。
         */
        float DetachedSeconds{0.0F};
        /** 本 tick 之前是否在接触；用来识别“刚落地”的一帧。 */
        bool PreviousContact{false};
        /** 本次接触是否由坡上摆动脚提前落地建立。 */
        bool EarlySlopeContact{false};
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

        /**
         * @brief 最近一次**真实测到**的支撑平面（摆动脚探针失效的帧用它代替"零"）。
         *
         * 与 @ref PlaneNormal / @ref PlaneOffset（接触期冻结）分开：冻结平面只在接触期存在，
         * 而"失效帧"大多发生在摆动相——那正是脚被抬到坡面以上、探针起点埋在坡面里的时段。
         * 平面每 tick 有测量就刷新；没有测量就按 @c GroundingConfig::SupportMemorySeconds
         * 老化，超时或步离平面超过 @c SupportMemoryRangeMeters 即丢弃。
         */
        bool HasLandingPlane{false};
        Vec3 LandingNormal{0.0F, 1.0F, 0.0F};
        float LandingOffset{0.0F};
        /** 上一次真实测量到现在的时长（秒）。 */
        float LandingAgeSeconds{0.0F};

        /**
         * @brief 两骨 IK 的极点载体（模型空间）：上一 tick 解出来的**髋→膝偏移**。
         *
         * 旧口径每 tick 拿**运行时姿态**的膝方向当极点。Jog 的摆动段腿接近伸直（膝到髋→踝轴
         * 的垂距只有 0.07 m，占大腿长 18%），方向被毫米级噪声主导：相邻两帧的极点可以在
         * 髋→踝轴两侧翻转，膝盖随之单帧跳 0.56 m（32° 冲刺实测）——玩家看到的就是"腿抽"。
         * 全库 42% 的 IK 解算落在这一档。
         *
         * 用上一 tick **解出来的**髋→膝偏移当极点后，腿伸直时垂距连续趋零、模型前向平滑接管，
         * 弯曲平面在 tick 之间保持不变，膝盖不会翻面。
         */
        Vec3 KneePoleModel{0.0F, 0.0F, 0.0F};
        bool HasKneePole{false};

        /**
         * @brief 抬脚量的速度（m/s），配合 @c GroundingConfig::LiftAccelerationMps2 做加速度限幅。
         *
         * 它记的是**姿态空间**的修正量速度（脚相对身体），显示根同帧搬走的位移不在其中。
         */
        float LiftVelocity{0.0F};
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

        /**
         * @brief 身体上一 tick 的支撑法线：跨级判定用它和当前法线做平均。
         *
         * 坡面突变（屋脊上坡接下坡、坡脚）时两条坡的法线差很多，"沿坡应走的竖直量"若只用
         * 当前法线，就会把一段本来就在折点上的位移判成跳变。
         */
        Vec3 PreviousSupportNormal{0.0F, 1.0F, 0.0F};
        bool HasPreviousSupportNormal{false};
    };

    struct GroundingDebug
    {
        std::uint32_t FootCount{0U};
        /** 脚底参考点（趾/跟中点 + 鞋底偏移）与它的 IK 目标。 */
        std::array<Vec3, MaxFeet> SoleWorld{};
        /** IK **之前**的鞋底中点世界位置（与 @ref SoleWorld 对比可分离"姿态滑"与"IK 抬"）。 */
        std::array<Vec3, MaxFeet> SoleBeforeWorld{};
        /** 鞋底中点的世界水平速度（米/秒）。 */
        std::array<float, MaxFeet> SoleSpeedMps{};
        /** 跨级判定的中间量：本帧的 bodyJump 与是否判成跳变（调试用）。 */
        float DebugBodyJump{0.0F};
        std::uint32_t DebugRootJump{0U};
        /**
         * @brief 落地间隙（米）：**最低那个接触点**离它自己的支撑面多远（负值 = 已贴住）。
         *
         * 不能拿鞋底中点量：下楼梯是脚趾先着地，中点（脚跟一侧）天然高出十几厘米。旧指标
         * 用它，于是把一次正常的趾先着地报成 76 mm 的"悬空"（实测 rest 在接触帧只有 +4 mm）。
         */
        std::array<float, MaxFeet> TouchdownGapMeters{};
        std::array<Vec3, MaxFeet> TargetWorld{};
        /** 脚底参考点下方的支撑面。 */
        std::array<Vec3, MaxFeet> SurfacePoint{};
        std::array<Vec3, MaxFeet> SurfaceNormal{};
        std::array<float, MaxFeet> SurfaceHeight{};
        std::array<GroundingPhase, MaxFeet> Phase{};
        std::array<std::uint32_t, MaxFeet> Flags{};
        std::array<float, MaxFeet> Lift{};
        std::array<float, MaxFeet> PitchWeight{};
        /**
         * @brief 本 tick 用来转脚掌的支撑面法线（世界空间、单位向量）；零向量 = 本 tick 没有。
         *
         * 它与 @ref PlaneNormal 分开记：@c AlignNormal 是**经过 @c PointFitPitch 混合、真正写进
         * 姿态**的那一条，@c PlaneNormal 是探针点量出来的那一条。坡面 / 屋脊上的脚掌跳变只有在
         * 两者不一致时才发生，光看法线竖直分量（@ref SoleNormalY）看不出来。
         */
        std::array<Vec3, MaxFeet> AlignNormal{};
        /** 探针点量出的支撑平面法线（世界空间、单位向量）；零向量 = 本 tick 量不出。 */
        std::array<Vec3, MaxFeet> PlaneNormal{};
        /** 落位探针（鞋底参考点正下方、短窗口）的命中与目标需求（米，负值 = 要下落）。 */
        std::array<bool, MaxFeet> PlacementHit{};
        std::array<float, MaxFeet> PlacementNeed{};
        /** 本 tick 竖直修正目标的来源通道（见 @ref GroundingLiftSource）。 */
        std::array<GroundingLiftSource, MaxFeet> LiftSource{};
        /** 鞋底中点在**模型空间**的竖直速度（米/秒，30 Hz 低通）：抬脚相为正。 */
        std::array<float, MaxFeet> SoleRiseMps{};
        /** 本 tick 是否判定在倾斜支撑面上（坡面单点落位的总门控）。 */
        std::uint32_t DebugFootSlope{0U};
        /** 三点口径的静止位移（冻结平面合并**之前**）与质心点的需求。 */
        std::array<float, MaxFeet> RawRestShift{};
        std::array<float, MaxFeet> CentreShift{};
        /** 落位探针命中的支撑高度与 IK 之前的鞋底参考点高度（世界）。 */
        std::array<float, MaxFeet> PlacementSurfaceY{};
        std::array<float, MaxFeet> SoleReferenceY{};
        /** 冻结平面给出的需求（无平面时为 0）与是否持有冻结平面。 */
        std::array<float, MaxFeet> FrozenLift{};
        std::array<bool, MaxFeet> HasFrozenPlane{};
        /**
         * @brief 本 tick 的竖直修正目标（米，正抬负落）**在平滑与限速之前**的值。
         *
         * @ref Lift 是平滑后的实际写入量；两者差一个限速，跨级帧与坡面换层时会连续好几帧
         * 追不上——"脚被硬吸附"看的就是这个差。
         */
        std::array<float, MaxFeet> TargetLift{};
        /** 脚底参考点是否命中支撑面。 */
        std::array<bool, MaxFeet> HasSole{};
        /** 脚底参考点（仰角修正之后）的支撑面法线竖直分量：用来验证俯仰是否真的转过去了。 */
        std::array<float, MaxFeet> SoleNormalY{1.0F};
        /** 脚底参考点的穿透量（支撑面 − 脚底）；负值表示悬空。 */
        std::array<float, MaxFeet> SolePenetration{};
        /**
         * @brief 鞋底**最低那个点**相对它自己的支撑面的竖直间隙（米）：正 = 整只脚都悬着，
         *        负 = 有端点插进支撑面。这才是玩家看到的"脚是否贴地"。
         *
         * `Clearance` 用的是三点取 max（最高那个点的要求），单点落位之后它不再是悬空量。
         */
        std::array<float, MaxFeet> SoleGapMin{};
        /** 脚相对自己的支撑面的残差净空；正值悬空，负值穿透（IK 被夹紧时不为 0）。 */
        std::array<float, MaxFeet> Clearance{};
        /** 逐脚静止位移（本 tick 的修正目标之前）与实际写回姿态的位移。 */
        std::array<float, MaxFeet> RestShift{};
        std::array<float, MaxFeet> Applied{};
        /**
         * @brief 本 tick 是否用了**支撑记忆**（探针失效、沿用上一 tick 的支撑面）。
         *
         * 给探针读数用：坡上连续出现这个标记说明探针窗口与地形不匹配（脚陷进坡面 /
         * 抬得太高），而不是接地层在乱动。
         */
        std::array<bool, MaxFeet> UsedSupportMemory{};
        /** 本 tick 的竖直修正速度（m/s），调试与回放用。 */
        std::array<float, MaxFeet> LiftVelocity{};

        /** 当前显示根偏移与本 tick 的重基目标。 */
        float RootOffset{0.0F};
        float RootTarget{0.0F};
        /** 软吸附权重（摆动脚=落地前的贴地进度；支撑脚恒 1）。 */
        std::array<float, MaxFeet> SoftAttach{};
        /** 逐脚的身体高度需求（米，正值要把身体抬起来）；由鞋底支撑面与脚部修正量给出。 */
        std::array<float, MaxFeet> FootDemand{};
        /** 逐脚的鞋底需求（米）：鞋底中点到它自己那层支撑面的距离，负值 = 悬空。 */
        std::array<float, MaxFeet> SoleNeed{};
        /**
         * @brief 本 tick 的**身体高度需求**（米，正值抬身体）：脚部修正量的加权平均。
         *
         * 显示根按它连续跟随；物理胶囊（@c HeightRequest）也按它走——两者是同一个量，区别只在
         * 谁先付这笔位移。0 表示没有可用的脚（空中 / 没有支撑面）。
         */
        float BodyDemand{0.0F};
        /** 参与本次身体高度需求的权重和；0 表示本 tick 没有脚参与。 */
        float BodyDemandWeight{0.0F};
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

        /**
         * @brief **身体**脚下支撑面的法线（世界空间、单位向量）；c HasSupportNormal 为 false 时
         *        回落到逐脚探针法线的平均。
         *
         * 显示根要把"身体竖向位移"分解成"沿支撑面应该走的量"与"离散跳变"（见
         * @ref GroundingConfig::RootJumpThreshold）。这个分解必须在**身体**的支撑面上做：
         * 逐脚探针在屋脊 / 台阶接缝上各看一面（两脚一上一下），平均出来的法线接近竖直，
         * 冲刺下 32° 坡时会被判成"每 tick 掉 5.4 cm 的跳变"，根一路吸到上限、整个人浮在坡上。
         */
        Vec3 SupportNormal{0.0F, 1.0F, 0.0F};
        bool HasSupportNormal{false};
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
