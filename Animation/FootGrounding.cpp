// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootGrounding.cpp
 * @brief 动画层接地的实现：逐点支撑探针 -> 接触闩锁 -> 显示根重基 -> 逐脚竖直 IK。
 */

#include <Animation/FootGrounding.h>

#include <Animation/FootLock.h>

#include <algorithm>
#include <cstdio>
#include <array>
#include <cmath>
#include <limits>

namespace
{
    using namespace Cbl::Anim;

    constexpr float Ln2{0.6931472F};

    [[nodiscard]] Vec3 ToWorld(const Vec3& InModel, const Vec3& InPosition, float InYaw) noexcept
    {
        return InPosition + Rotate(FromAxisAngle(UpAxis, InYaw), InModel);
    }

    /** @return 世界 -> 模型（@ref ToWorld 的逆）。 */
    [[nodiscard]] Vec3 ToLocal(const Vec3& InWorld, const Vec3& InPosition, float InYaw) noexcept
    {
        return Rotate(FromAxisAngle(UpAxis, -InYaw), InWorld - InPosition);
    }

    /** @return 低通系数：半衰期 @p InHalfLife 下本 tick 追上的比例。 */
    [[nodiscard]] float SmoothAlpha(float InDeltaSeconds, float InHalfLife) noexcept
    {
        return 1.0F - std::exp(-Ln2 * std::max(0.0F, InDeltaSeconds) / std::max(0.001F, InHalfLife));
    }

    /**
     * @brief 三次平滑阶跃：0 -> 0、1 -> 1，两端导数为 0。
     *
     * 软吸附的权重用它而不是线性：线性权重在窗口两端有速度突变，脚落地前的那几帧会同时
     * 看到"位置在走、速度突然变"——那正是低通看起来很"软"却仍然一跳的原因。
     */
    [[nodiscard]] float SmoothStep01(float InValue) noexcept
    {
        const float t{std::clamp(InValue, 0.0F, 1.0F)};
        return t * t * (3.0F - (2.0F * t));
    }

    /** @brief 一个探针点的支撑查询结果。 */
    struct SupportProbe
    {
        bool HasHit{false};
        float SurfaceY{0.0F};
        Vec3 Normal{0.0F, 1.0F, 0.0F};
    };

    /**
     * @brief 从脚部点向上偏移 @p InProbeUp 后向下投射，取该点能踩到的支撑面。
     *
     * 起点只比脚底高一个台阶高，而不是高出脚几米：脚上方的更高级踏面/平台不在窗口内，
     * 不会被当成“脚下的地面”把脚吸上去；窗口内的最高表面才是这一脚能踩到的踏面。
     */
    [[nodiscard]] SupportProbe ProbeSupport(
        GroundProbe InProbe, const void* InUserData, const Vec3& InWorld, float InProbeUp, float InProbeDown) noexcept
    {
        SupportProbe probe{};
        if (InProbe == nullptr)
        {
            return probe;
        }
        const float up{std::max(0.0F, InProbeUp)};
        const float down{std::max(0.01F, InProbeDown)};
        const GroundProbeSample hit{InProbe(Vec3{InWorld.X, InWorld.Y + up, InWorld.Z}, up + down, InUserData)};
        if (!hit.HasHit)
        {
            return probe;
        }
        probe.HasHit = true;
        probe.SurfaceY = hit.Point.Y;
        probe.Normal = hit.Normal;
        return probe;
    }

    /** @brief 一个脚部探针点（球部 / 跟部 / 脚底中点）的命中与支撑误差。 */
    struct FootPoint
    {
        bool HasHit{false};
        /** 探针点的世界位置。 */
        Vec3 World{};
        /** 竖直探针实际命中的支撑点（世界空间）。 */
        Vec3 Support{};
        float WorldY{0.0F};
        float SurfaceY{0.0F};
        /** 该点落到“支撑面 + skin”所需的竖直位移；正值为抬脚、负值为落脚。 */
        float Shift{0.0F};
        Vec3 Normal{0.0F, 1.0F, 0.0F};
    };

    /** @brief 一只脚的三个探针点与派生量。 */
    struct FootMeasure
    {
        /**
         * @brief 鞋底**接触点**的探针结果：有鞋底盒时是盒底四角，否则退化为趾/跟两点。
         *
         * 它们全部参与静止位移、穿透判定与平面拟合——"脚是刚体"这条约束因此作用在真实
         * 鞋底的四角上，而不是三个共线点取 max。
         */
        std::array<FootPoint, 4U> Points{};
        std::uint32_t PointCount{0U};
        /** 接触点质心处的探针（坡面脚掌朝向、调试绘制与"鞋底中点"口径读它）。 */
        FootPoint Centre{};
        /**
         * @brief 鞋底足迹四角的竖直需求（米）：跨层判定用。
         *
         * 三点 max 在踏步棱上会被"身后的上一级"占住；四角能直接量出前低后高的压差，
         * 从而让下台阶时的落位以**最低那个角**为准。
         */
        /** 鞋底四角的世界位置（跨层判定与按平面投影的穿透补抬用）。 */
        std::array<Vec3, 4U> CornerWorld{};
        std::array<float, 4U> CornerShifts{};
        float LowestCornerShift{0.0F};
        float CornerSpread{0.0F};
        /** 四角个数（前两个是趾侧、后两个是跟侧，见 @c FootSoleFrame::Corners 的排序）。 */
        std::uint32_t CornerCount{0U};
        bool HasCorners{false};
        /** 任一点命中（含四角；只用于调试与平面诊断）。 */
        bool HasSurface{false};
        /**
         * @brief **接触点**（趾/跟/中点）里有真实命中：@c RestShift 是一个测量值。
         *
         * 与 @c HasSurface 分开：四角命中点只为跨层诊断服务，四角命中而接触点全空时
         * @c RestShift 会退化成 @c Centre.Shift 的 0。把这种 0 当成测量值，扣掉显示根偏移
         * 后就是"穿透 6 cm"，落位目标随即塌掉（坡上腿抖的直接原因）。
         */
        bool HasContactPoint{false};
        /**
         * @brief 本 tick 的测量**足以驱动连续通道**（落位 / 软落位 / 身体需求）。
         *
         * 判据是"鞋底中心命中，或所有接触点都命中"。屋脊横穿时脚掌横跨两个面，中线正好
         * 压在脊线上：中心射线会从两个三角形的接缝漏过去，而趾/跟各自命中一侧——三点 max
         * 于是在 +0.24 与 −0.01 之间逐 tick 翻（实测 32° 横跨 0.36 m 的目标跳变）。
         * 这种"打空"必须走支撑记忆，而不是把半组命中当成完整测量。
         */
        bool HasRest{false};
        /**
         * @brief 整只脚静止时需要的竖直位移：三个点里**最大**的那个。
         *
         * 脚是刚体：落到最低的那个“要求”上就会有个点插进更高的面。取最大值等价于
         * 让脚踩在它能踩到的最高支撑面上——趾尖悬在下一级踏面之外时，脚仍然由脚跟
         * 所在的平台支撑，根不会为了够趾尖而整脚下沉。
         */
        float RestShift{0.0F};
        /** 侧向两个探针的支撑高度（left/right）：用于量支撑面的**侧倾**。 */
        std::array<float, 2U> Lateral{};
        bool HasLateral{false};
        /** 脚底中点的支撑面与法线；坡面脚掌朝向与调试绘制用。 */
        float SoleY{0.0F};
        float SoleSurfaceY{0.0F};
        Vec3 SoleNormal{0.0F, 1.0F, 0.0F};
        /** 探针点是否落在同一平面（同一级踏面）上。 */
        bool SamePlane{false};
        /**
         * @brief 立足点跨越两个不同坡面时的脚掌朝向（坡脚、坡与平地的接缝）。
         *
         * 三点法线不一致时不能按任一面转脚掌，但脚仍然要踩在“趾-跟连线”上：这条线
         * 由两个探针点的支撑高度决定，过它就是脚掌的真实朝向。没有这个朝向时，脚会
         * 按**最高**的那个支撑点整脚抬上去，另一端悬空（坡脚处最常见）。
         */
        Vec3 PlaneNormal{0.0F, 1.0F, 0.0F};
        bool HasPlaneNormal{false};
        /** 冻结支撑平面的锚点：决定静止位移的那个探针点实际踩到的支撑面。 */
        Vec3 SupportAnchor{};
        Vec3 SupportNormal{0.0F, 1.0F, 0.0F};
        bool HasSupport{false};
        /**
         * @brief 鞋底中点贴到"它自己脚下那层支撑面"所需的竖直位移（米）；正值抬脚、负值落脚。
         *
         * 接触中按冻结平面量，否则按鞋底中点的探针量。软吸附与身体高度需求都读它——它是
         * 那条**连续**的"脚离地多远"信号（三点取 max 是"最高那个点的要求"，会在落地/蹬离
         * 时跳）。
         */
        float SoleNeed{0.0F};
        bool HasSoleNeed{false};
        /**
         * @brief 落位探针（**可见鞋底**正下方、短窗口）的命中、支撑高度、鞋底高度与需求（米）。
         *
         * 必须与 @c RestShift / @c SoleNeed 一样在**显示根写入之前**测：显示根的竖直偏移
         * 最多一级台阶（0.30 m），写进姿势以后鞋底可能已经沉到"短窗口看不到自己那层地面"的
         * 深度，探针会穿过坡面打到世界地面，把脚继续往下"落位"（实测 32° 下坡脚埋 6–7 cm）。
         * 消费方按 @c PlacementNeed - 根偏移 换算成 IK 的**相对**抬脚量。
         */
        bool HasPlacement{false};
        float PlacementSurfaceY{0.0F};
        float PlacementSoleY{0.0F};
        float PlacementNeed{0.0F};
    };

    /**
     * @brief 脚底两个接触点在踝局部空间的偏移：直接复用 @c Skeleton 的鞋底帧。
     *
     * 接地层早期在这里复制过一份同样的计算；两套实现一旦分叉，接地与蒙皮网格的鞋底
     * 就不是同一个平面（坡上系统性浮空 1.7–2.5 cm 的一个来源）。现在只有一份。
     */
    using SoleFrame = FootSoleFrame;

    [[nodiscard]] FootMeasure MeasureFoot(GroundProbe InProbe,
                                          const void* InUserData,
                                          const Pose& InPose,
                                          const FootDefinition& InFoot,
                                          const SoleFrame& InFrame,
                                          const Vec3& InPosition,
                                          float InYaw,
                                          float InSkin,
                                          float InProbeUp,
                                          float InProbeDown) noexcept
    {
        FootMeasure measure{};
        const auto probe = [&](const Vec3& InModelPoint, FootPoint& OutPoint) noexcept
        {
            const Vec3 world{ToWorld(InModelPoint, InPosition, InYaw)};
            OutPoint.World = world;
            OutPoint.WorldY = world.Y;
            const SupportProbe support{ProbeSupport(InProbe, InUserData, world, InProbeUp, InProbeDown)};
            if (!support.HasHit)
            {
                return;
            }
            OutPoint.HasHit = true;
            // 探针是竖直的：命中点的水平位置就是探针点的水平位置，只有高度来自支撑面。
            OutPoint.Support = Vec3{world.X, support.SurfaceY, world.Z};
            OutPoint.SurfaceY = support.SurfaceY;
            OutPoint.Normal = support.Normal;
            OutPoint.Shift = support.SurfaceY + InSkin - world.Y;
            measure.HasSurface = true;
        };

        // ===== 鞋底接触点：盒底四角（无盒时退化为趾/跟两点）=====
        // 它们是**唯一**的几何真值：静止位移、穿透、平面拟合、落位目标全部由这一组点给出。
        // 三个共线点的旧口径在踏步棱上会虚报"已贴地"（趾尖在下一级、脚跟还在上一级时取 max），
        // 逐脚 IK 因此不动作、鞋底一直悬着再由下一次支撑拽下去。
        if (InFrame.Valid && (InFrame.PointCount >= 2U) && (InFoot.Ankle >= 0) &&
            (static_cast<std::size_t>(InFoot.Ankle) < InPose.Global.size()))
        {
            // 鞋底帧里的点是**踝局部空间**：先随踝旋转回模型空间再探针（少这一步整只脚会
            // 探到模型原点附近，所有读数归零——实测 soleGap=0、flags=0）。
            const Vec3 ankleModel{InPose.JointPosition(InFoot.Ankle)};
            const Quat ankleRotation{InPose.Global[static_cast<std::size_t>(InFoot.Ankle)].Rotation};
            measure.PointCount =
                std::min<std::uint32_t>(InFrame.PointCount, static_cast<std::uint32_t>(measure.Points.size()));
            Vec3 centreModel{0.0F, 0.0F, 0.0F};
            for (std::uint32_t index{0U}; index < measure.PointCount; ++index)
            {
                const Vec3 pointModel{ankleModel + Rotate(ankleRotation, InFrame.Points[index])};
                probe(pointModel, measure.Points[index]);
                centreModel = centreModel + pointModel;
            }
            centreModel = centreModel * (1.0F / static_cast<float>(measure.PointCount));
            probe(centreModel, measure.Centre);

            // 四角：只用于跨层判定（量前低后高的压差）。
            if (InFrame.CornerCount >= 3U)
            {
                float lowestSurface{1.0e9F};
                float highestSurface{-1.0e9F};
                float lowestShift{1.0e9F};
                std::uint32_t hits{0U};
                for (std::uint32_t index{0U}; index < InFrame.CornerCount; ++index)
                {
                    FootPoint corner{};
                    probe(ankleModel + Rotate(ankleRotation, InFrame.Corners[index]), corner);
                    if (!corner.HasHit)
                    {
                        measure.CornerShifts[index] = 0.0F;
                        continue;
                    }
                    ++hits;
                    measure.CornerShifts[index] = corner.Shift;
                    measure.CornerWorld[index] = corner.World;
                    lowestShift = std::min(lowestShift, corner.Shift);
                    lowestSurface = std::min(lowestSurface, corner.SurfaceY);
                    highestSurface = std::max(highestSurface, corner.SurfaceY);
                }
                measure.CornerCount = hits;
                {
                    measure.HasCorners = true;
                    measure.LowestCornerShift = lowestShift;
                    measure.CornerSpread = highestSurface - lowestSurface;
                }
            }
        }
        else
        {
            const Vec3 soleModel{FootSolePoint(InPose, InFoot)};
            measure.PointCount = 1U;
            probe(soleModel, measure.Points[0U]);
            measure.Centre = measure.Points[0U];
        }
        measure.SoleY = measure.Centre.WorldY;
        measure.SoleSurfaceY = measure.Centre.SurfaceY;
        measure.SoleNormal = measure.Centre.Normal;
        bool allPointsHit{measure.PointCount > 0U};
        for (std::uint32_t index{0U}; index < measure.PointCount; ++index)
        {
            measure.HasContactPoint = measure.HasContactPoint || measure.Points[index].HasHit;
            allPointsHit = allPointsHit && measure.Points[index].HasHit;
        }
        measure.HasContactPoint = measure.HasContactPoint || measure.Centre.HasHit;
        measure.HasRest = measure.Centre.HasHit || allPointsHit;
        // 只有四角命中（接触点全空）时 @c RestShift 没有测量值可用：按"没有信息"返回，
        // 让接地层走支撑记忆 / 保持，而不是把一个 0 当成"鞋底正好在支撑面上"。
        if (!measure.HasContactPoint)
        {
            return measure;
        }

        // ===== 静默位移：所有接触点里**最大**的那个 =====
        measure.RestShift = std::numeric_limits<float>::lowest();
        bool samePlane{true};
        const FootPoint* supportPoint{nullptr};
        for (std::uint32_t index{0U}; index < measure.PointCount; ++index)
        {
            const FootPoint& point{measure.Points[index]};
            if (point.HasHit && (point.Shift > measure.RestShift))
            {
                measure.RestShift = point.Shift;
                supportPoint = &point;
            }
            if (point.HasHit && (Dot(point.Normal, measure.SoleNormal) < 0.98F))
            {
                samePlane = false;
            }
        }
        // 质心也参与：踏步棱上"两端在低处、中间骑在棱上"时，质心才是要求最高的那个点
        // （旧口径的三点 max 里就含中点；漏掉它会让楼梯边缘转身的穿透从 2 mm 变 19 mm）。
        if (measure.Centre.HasHit && (measure.Centre.Shift > measure.RestShift))
        {
            measure.RestShift = measure.Centre.Shift;
            if (supportPoint == nullptr)
            {
                supportPoint = &measure.Centre;
            }
        }
        if (measure.RestShift == std::numeric_limits<float>::lowest())
        {
            measure.RestShift = measure.Centre.Shift;
        }
        if ((supportPoint == nullptr) && measure.Centre.HasHit)
        {
            supportPoint = &measure.Centre;
        }
        if (supportPoint != nullptr)
        {
            // 冻结平面锚在"决定静止位移"的那只探针真正踩到的支撑面上，而不是脚参考点
            // FootSolePoint 上：后者在脚掌俯仰时可能高出鞋底 7–8 cm。
            measure.SupportAnchor = supportPoint->Support;
            measure.SupportNormal = Normalize(supportPoint->Normal, UpAxis);
            measure.HasSupport = true;
        }

        // 鞋底法线一律取**质心探针实际命中**的法线。
        //
        // 试过用接触点做最小二乘平面：点共面时两者等价，不共面时（踏步棱、坡脚）拟合会被
        // 悬在空中的那个点带偏，楼梯边缘转身的穿透从 2 mm 变 19 mm。跨面情形的脚掌朝向由
        // 下面的 @c PlaneNormal（趾-跟连线）负责，不靠这里。
        measure.SoleNormal = measure.Centre.Normal;
        // ===== 侧倾探针（只在**骨点回退**路径上做）=====
        //
        // 三个共线点张不出平面，侧倾必须另量——否则脚掌无法滚转贴坡。网格鞋底路径不需要它：
        // 那种情形下脚掌朝向由 @c PlaneNormal 与支撑法线给出，额外加侧向探针反而把 22° 坡
        // 横移的穿透从 3 cm 推到 9 cm（实测）。
        if ((InFoot.SoleHalfWidth > 1.0e-3F) && (measure.PointCount == 2U) && (InFoot.Ankle >= 0) &&
            (static_cast<std::size_t>(InFoot.Ankle) < InPose.Global.size()))
        {
            const Vec3 forwardModel{measure.Points[1U].World - measure.Points[0U].World};
            const float forwardLength{std::sqrt((forwardModel.X * forwardModel.X) + (forwardModel.Z * forwardModel.Z))};
            if (forwardLength > 1.0e-3F)
            {
                const Vec3 forward{forwardModel * (1.0F / forwardLength)};
                const Vec3 side{Normalize(Vec3{(forward.Y * UpAxis.Z) - (forward.Z * UpAxis.Y),
                                               (forward.Z * UpAxis.X) - (forward.X * UpAxis.Z),
                                               (forward.X * UpAxis.Y) - (forward.Y * UpAxis.X)},
                                          Vec3{1.0F, 0.0F, 0.0F})};
                for (std::uint32_t index{0U}; index < 2U; ++index)
                {
                    const float sign{(index == 0U) ? 1.0F : -1.0F};
                    FootPoint lateralPoint{};
                    probe(measure.Centre.World + (side * (sign * InFoot.SoleHalfWidth)), lateralPoint);
                    if (lateralPoint.HasHit)
                    {
                        measure.Lateral[index] = lateralPoint.SurfaceY;
                        measure.HasLateral = true;
                    }
                }
            }
        }

        // ===== 通用支撑平面：四点最小二乘（俯仰 + 侧倾一次解出）=====
        //
        // 鞋底足迹的四个角就是接触集（与方向、坡向、台阶无关）。四个共面点直接拟合平面，
        // 得到唯一的法线：俯仰与滚转同时正确。旧的"趾-跟梯度 + 侧向探针"启发式需要在
        // 两者之间做取舍，横坡与踏步棱上都只能近似。
        constexpr float CoplanarSpanMeters{0.05F};
        if (measure.HasSurface && (measure.PointCount >= 4U) && (measure.SoleNormal.Y < 0.995F) &&
            measure.Centre.HasHit)
        {
            float minSurface{1.0e9F};
            float maxSurface{-1.0e9F};
            bool allHit{true};
            for (std::uint32_t index{0U}; index < measure.PointCount; ++index)
            {
                if (!measure.Points[index].HasHit)
                {
                    allHit = false;
                    break;
                }
                minSurface = std::min(minSurface, measure.Points[index].SurfaceY);
                maxSurface = std::max(maxSurface, measure.Points[index].SurfaceY);
            }
            // 只在**共面**时用（跨度小）：跨踏步棱时四点不同面，交给下面的折线判据。
            if (allHit && ((maxSurface - minSurface) <= CoplanarSpanMeters))
            {
                double sxx{0.0};
                double szz{0.0};
                double sxz{0.0};
                double sx{0.0};
                double sz{0.0};
                double sy{0.0};
                double sxy{0.0};
                double szy{0.0};
                for (std::uint32_t index{0U}; index < measure.PointCount; ++index)
                {
                    const double x{static_cast<double>(measure.Points[index].World.X)};
                    const double z{static_cast<double>(measure.Points[index].World.Z)};
                    const double y{static_cast<double>(measure.Points[index].SurfaceY)};
                    sxx += x * x;
                    szz += z * z;
                    sxz += x * z;
                    sx += x;
                    sz += z;
                    sy += y;
                    sxy += x * y;
                    szy += z * y;
                }
                const double count{static_cast<double>(measure.PointCount)};
                const double m00{sxx};
                const double m01{sxz};
                const double m02{sx};
                const double m11{szz};
                const double m12{sz};
                const double m22{count};
                const double det{(m00 * ((m11 * m22) - (m12 * m12))) - (m01 * ((m01 * m22) - (m12 * m02))) +
                                 (m02 * ((m01 * m12) - (m11 * m02)))};
                if (std::fabs(det) > 1.0e-9)
                {
                    const double detA{(sxy * ((m11 * m22) - (m12 * m12))) - (m01 * ((szy * m22) - (m12 * sy))) +
                                      (m02 * ((szy * m12) - (m11 * sy)))};
                    const double detB{(m00 * ((szy * m22) - (m12 * sy))) - (sxy * ((m01 * m22) - (m12 * m02))) +
                                      (m02 * ((m01 * sy) - (szy * m02)))};
                    const Vec3 normal{static_cast<float>(-detA / det), 1.0F, static_cast<float>(-detB / det)};
                    if (Length(normal) > 1.0e-4F)
                    {
                        const Vec3 unit{Normalize(normal, UpAxis)};
                        if (unit.Y > 0.30F)
                        {
                            measure.SoleNormal = unit;
                            measure.PlaneNormal = unit;
                            measure.HasPlaneNormal = true;
                            measure.SamePlane = true;
                        }
                    }
                }
            }
        }

        measure.SamePlane = samePlane;
        if (measure.SamePlane)
        {
            measure.PlaneNormal = measure.SoleNormal;
            measure.HasPlaneNormal = true;
        }
        else if (measure.PointCount >= 2U)
        {
            // 跨坡面：用"最前与最后两个接触点各自的支撑点"连成的线定脚掌朝向。高度差超过
            // 一级台阶时（踏步棱）不这么做：那是台阶，不是坡面接缝。
            const FootPoint* lowest{nullptr};
            const FootPoint* highest{nullptr};
            for (std::uint32_t index{0U}; index < measure.PointCount; ++index)
            {
                const FootPoint& point{measure.Points[index]};
                if (!point.HasHit)
                {
                    continue;
                }
                if ((lowest == nullptr) || (point.SurfaceY < lowest->SurfaceY))
                {
                    lowest = &point;
                }
                if ((highest == nullptr) || (point.SurfaceY > highest->SurfaceY))
                {
                    highest = &point;
                }
            }
            if ((lowest != nullptr) && (highest != nullptr) && (lowest != highest))
            {
                const Vec3 toeSupport{lowest->Support};
                const Vec3 heelSupport{highest->Support};
                const Vec3 line{toeSupport - heelSupport};
                const float span{std::sqrt((line.X * line.X) + (line.Z * line.Z))};
                if ((span > 0.05F) && (std::fabs(line.Y) < 0.30F))
                {
                    const Vec3 forward{line * (1.0F / std::max(Length(line), 1.0e-4F))};
                    const Vec3 normal{Normalize(UpAxis - (forward * Dot(forward, UpAxis)), UpAxis)};
                    if (normal.Y > 0.30F)
                    {
                        measure.PlaneNormal = normal;
                        measure.HasPlaneNormal = true;
                    }
                }
            }
        }
        // 注：鞋底中点两侧的侧向探针（旧口径、以及"用盒底四角代替三点"的过渡方案）都试过，
        // 实测都比三点口径更差：22° 坡正对上坡的穿透 0.037 → 0.073/0.092。侧倾交给
        // @c GroundingConfig::LateralFitRoll 的支撑法线分量，不额外增加探针。
        return measure;
    }

    /**
     * @brief 用绑定姿势的脚局部 up 对齐支撑法线。
     *
     * UAL 的脚局部 Y 在绑定姿势下映射世界 +Y；运行时用同一局部轴对法线做最短弧旋转。
     */
    void AlignFootToNormal(Pose& InOutPose,
                           const Skeleton& InSkeleton,
                           const FootDefinition& InFoot,
                           const Vec3& InNormalModel,
                           float InWeight,
                           float InMaxRadians) noexcept
    {
        if ((InFoot.Ankle < 0) || !(InWeight > 0.0F))
        {
            return;
        }
        const Transform bind{InSkeleton.GetBindGlobal(InFoot.Ankle)};
        const Vec3 localUp{Rotate(Inverse(bind.Rotation), UpAxis)};
        const std::size_t ankleIndex{static_cast<std::size_t>(InFoot.Ankle)};
        const Quat ankleGlobal{InOutPose.Global[ankleIndex].Rotation};
        const Vec3 currentUp{Normalize(Rotate(ankleGlobal, localUp), UpAxis)};
        const float dot{std::clamp(Dot(currentUp, InNormalModel), -1.0F, 1.0F)};
        if (dot > 0.9995F)
        {
            return;
        }
        const Quat full{FromToRotation(currentUp, InNormalModel)};
        float weight{std::clamp(InWeight, 0.0F, 1.0F)};
        const float angle{2.0F * std::acos(std::clamp(std::fabs(full.W), 0.0F, 1.0F))};
        if (angle > InMaxRadians)
        {
            weight *= (InMaxRadians / angle);
        }
        const Quat delta{Slerp(Quat{}, full, weight)};
        const std::int32_t parent{InSkeleton.Joints[ankleIndex].Parent};
        const Quat parentGlobal{(parent >= 0) ? InOutPose.Global[static_cast<std::size_t>(parent)].Rotation : Quat{}};
        InOutPose.Local[ankleIndex].Rotation = Normalize(Inverse(parentGlobal) * (delta * ankleGlobal));
    }
}  // namespace

namespace Cbl::Anim
{
    void UpdateGrounding(GroundingState& InOutState,
                         const GroundingConfig& InConfig,
                         const GroundingInput& InInput,
                         const Skeleton& InSkeleton,
                         Pose& InOutPose,
                         GroundingDebug& OutDebug) noexcept
    {
        OutDebug = GroundingDebug{};
        const std::uint32_t footCount{
            std::min<std::uint32_t>({static_cast<std::uint32_t>(InSkeleton.Feet.size()),
                                     MaxFeet,
                                     (InInput.Report != nullptr) ? InInput.Report->FootCount : 0U})};
        OutDebug.FootCount = footCount;
        if (!InConfig.Enabled || (InInput.Probe == nullptr) || (InInput.Report == nullptr) || (footCount == 0U) ||
            (InSkeleton.RootJoint < 0) || !InOutPose.IsValid(InSkeleton.Joints.size()))
        {
            return;
        }

        const float delta{std::max(0.0F, InInput.DeltaSeconds)};
        const float previousRoot{InOutState.RootOffset};
        // 胶囊在本 tick 的竖向瞬移（跨上/跨下一步台阶）。显示根与逐脚修正都要在**同一
        // 帧**里抵消它，否则脚会被拖着插进踏面或悬空好几帧。
        const Vec3 positionDelta{InInput.Position.X - InOutState.PreviousPosition.X,
                                 InInput.Position.Y - InOutState.PreviousPosition.Y,
                                 InInput.Position.Z - InOutState.PreviousPosition.Z};
        const bool hadPositionSample{InOutState.HasPositionSample};
        const float capsuleDelta{hadPositionSample ? positionDelta.Y : 0.0F};
        // 传送（换分区、出生点、回放跳帧）：胶囊一步走了一米以上，脚部状态里的冻结平面、
        // 接触闩锁、抬脚量以及“模型空间上升速度”全部属于旧位置，必须整层复位。否则旧
        // 平面会给出“支撑面在脚上方 1 m”的假误差，脚被按住二十几帧抬不起来。
        const bool teleported{InOutState.HasPositionSample &&
                              ((std::fabs(positionDelta.X) > InConfig.TeleportDistanceMeters) ||
                               (std::fabs(positionDelta.Y) > InConfig.TeleportDistanceMeters) ||
                               (std::fabs(positionDelta.Z) > InConfig.TeleportDistanceMeters))};
        InOutState.PreviousPosition = InInput.Position;
        InOutState.HasPositionSample = true;
        if (teleported)
        {
            InOutState.RootOffset = 0.0F;
            InOutState.RootVelocity = 0.0F;
            for (GroundingFootState& state : InOutState.Feet)
            {
                state = GroundingFootState{};
            }
        }
        const float skin{std::max(0.0F, InConfig.Skin)};
        const float probeUp{std::max(0.0F, InConfig.ProbeUp)};
        const float probeDown{std::max(0.05F, InConfig.ProbeDown)};
        const float contactWindow{std::max(0.0F, InConfig.ContactWindow)};
        const float speed{
            std::sqrt((InInput.Velocity.X * InInput.Velocity.X) + (InInput.Velocity.Z * InInput.Velocity.Z))};
        // 静止时的“跨级 Idle”也参与根重基：站在那里而一只脚在低一级踏面上时，
        // 它离支撑面可能有 0.18 m，超过接触窗口，但它显然不是摆动脚。判定还要加上
        // “脚在模型空间基本不动”，否则松键那一刻最后一步的摆动脚也会被当成支撑脚。
        const bool slowFooting{!InInput.HasMoveInput && (speed < InConfig.SlowSpeedMps)};

        std::array<SoleFrame, MaxFeet> soleFrames{};
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            if (InSkeleton.IsFootValid(InSkeleton.Feet[footIndex]))
            {
                soleFrames[footIndex] =
                    ComputeFootSoleFrame(InSkeleton, InSkeleton.Feet[footIndex], InConfig.UseMeshSole);
            }
        }
        const auto measureFoot = [&](const Pose& InPose, std::uint32_t InFoot) noexcept
        {
            return MeasureFoot(InInput.Probe,
                               InInput.ProbeUserData,
                               InPose,
                               InSkeleton.Feet[InFoot],
                               soleFrames[InFoot],
                               InInput.Position,
                               InInput.Yaw,
                               skin,
                               probeUp,
                               probeDown);
        };
        /**
         * @brief 落位探针：**可见鞋底**正下方、短窗口的地面（显示根写入之前测）。
         *
         * 从鞋底中点而不是 @c FootSolePoint 出发：后者是"趾/跟骨中点 + 世界竖直偏移"，
         * 脚掌一俯仰就和蒙皮鞋底分家（32° 坡上差 6 cm），那 6 cm 正好能把向上的探针窗口
         * 吃光，于是探针穿过自己的坡面、打到世界地面，把脚继续往下落。
         */
        const auto measurePlacement = [&](const Pose& InPose, std::uint32_t InFoot, FootMeasure& InOutMeasure) noexcept
        {
            if (!InConfig.FootPlacement)
            {
                return;
            }
            const Vec3 mid{FootSoleMid(InPose, InSkeleton.Feet[InFoot], soleFrames[InFoot])};
            const Vec3 world{ToWorld(mid, InInput.Position, InInput.Yaw)};
            const SupportProbe under{ProbeSupport(
                InInput.Probe, InInput.ProbeUserData, world, InConfig.PlacementProbeUp, InConfig.PlacementProbeDown)};
            if (!under.HasHit)
            {
                return;
            }
            InOutMeasure.HasPlacement = true;
            InOutMeasure.PlacementSurfaceY = under.SurfaceY;
            InOutMeasure.PlacementSoleY = world.Y;
            InOutMeasure.PlacementNeed = (under.SurfaceY + skin) - world.Y;
        };
        /**
         * @brief 把脚送到冻结支撑平面所需的竖直位移。
         *
         * 用**当前的鞋底探针点**量到平面的距离，而不是用脚参考点 FootSolePoint：
         * 脚掌俯仰时参考中点可能高出鞋底 7–8 cm，拿它算平面距离会把整只脚抬起来。
         */
        const auto frozenLift = [&](const GroundingFootState& InState, const FootMeasure& InMeasure) noexcept
        {
            if (!InState.HasPlane || !InMeasure.HasSurface)
            {
                return std::numeric_limits<float>::lowest();
            }
            const float normalY{std::max(0.25F, InState.PlaneNormal.Y)};
            float lift{std::numeric_limits<float>::lowest()};
            for (std::uint32_t index{0U}; index < InMeasure.PointCount; ++index)
            {
                const FootPoint& point{InMeasure.Points[index]};
                if (point.HasHit)
                {
                    const float distance{Dot(InState.PlaneNormal, point.World) - InState.PlaneOffset};
                    lift = std::max(lift, (skin - distance) / normalY);
                }
            }
            return lift;
        };

        /** @brief 单个探针点到冻结支撑平面的竖直位移（正值抬脚）；与 @ref frozenLift 同一口径。 */
        const auto frozenPointLift = [&](const GroundingFootState& InState, const FootPoint& InPoint) noexcept
        {
            const float normalY{std::max(0.25F, InState.PlaneNormal.Y)};
            const float distance{Dot(InState.PlaneNormal, InPoint.World) - InState.PlaneOffset};
            return (skin - distance) / normalY;
        };

        // ===== 1. 逐脚探测；坡面先把脚掌转到支撑法线，再重测 =====
        std::array<FootMeasure, MaxFeet> measures{};
        std::array<std::uint32_t, MaxFeet> flags{};
        // 本 tick 真正用来转脚掌的法线（经过 PointFitPitch 混合）与探针量出来的平面法线：
        // 两者分开进调试输出，脚掌在屋脊上的跳变才可定位（见 GroundingDebug::AlignNormal）。
        std::array<Vec3, MaxFeet> alignNormals{};
        std::array<Vec3, MaxFeet> planeNormals{};
        std::array<bool, MaxFeet> hasAlignNormals{};
        const float alignAlpha{SmoothAlpha(delta, InConfig.AlignHalfLife)};
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            const FootDefinition& foot{InSkeleton.Feet[footIndex]};
            if (!InSkeleton.IsFootValid(foot))
            {
                continue;
            }
            GroundingFootState& footState{InOutState.Feet[footIndex]};
            footState.PreviousContact = footState.Contact;
            FootMeasure measure{measureFoot(InOutPose, footIndex)};

            /**
             * @brief 用一次真实测量刷新**支撑记忆**（平面法线 + 偏移）。
             *
             * 接触期优先用冻结平面：脚沿踏面滑动时新测的面会低一级，而脚实际还站在原来那层。
             * 摆动相用实测支撑面（重锚）。
             */
            const auto rememberSupport = [&footState](const FootMeasure& InMeasure) noexcept
            {
                if (!InMeasure.HasRest || !InMeasure.HasSupport)
                {
                    return;
                }
                if (footState.Contact && footState.HasPlane)
                {
                    footState.LandingNormal = footState.PlaneNormal;
                    footState.LandingOffset = footState.PlaneOffset;
                }
                else
                {
                    footState.LandingNormal = InMeasure.SupportNormal;
                    footState.LandingOffset = Dot(InMeasure.SupportNormal, InMeasure.SupportAnchor);
                }
                footState.HasLandingPlane = true;
                footState.LandingAgeSeconds = 0.0F;
            };
            /**
             * @brief 本 tick 能否用记忆平面代替测量。
             *
             * 除了时间窗口，还要卡**距离**：走出台沿 / 传送后脚会迅速远离记忆平面，那时继续
             * 沿用旧平面等于把角色钉在已经不存在的台阶上。
             */
            const auto supportRemembered = [&footState, &InConfig](const FootMeasure& InMeasure) noexcept
            {
                if (InMeasure.HasRest || !footState.HasLandingPlane)
                {
                    return false;
                }
                const float normalY{std::max(0.25F, footState.LandingNormal.Y)};
                const float height{(Dot(footState.LandingNormal, InMeasure.Centre.World) - footState.LandingOffset) /
                                   normalY};
                return std::fabs(height) <= std::max(0.0F, InConfig.SupportMemoryRangeMeters);
            };
            // 记忆按 tick 老化一次；有测量时刷新（见 rememberSupport）。
            footState.LandingAgeSeconds += delta;
            if (footState.HasLandingPlane &&
                (footState.LandingAgeSeconds > std::max(0.0F, InConfig.SupportMemorySeconds)))
            {
                footState.HasLandingPlane = false;
            }
            rememberSupport(measure);
            measurePlacement(InOutPose, footIndex, measure);
            if (measure.HasContactPoint)
            {
                flags[footIndex] |= ToMask(GroundingFlag::HasSurface);
            }

            // 脚在**模型空间**的上升速度：胶囊跨级时整只脚跟着抬，但模型里不动；真正
            // 抬脚（摆动/离地）才在模型里向上走。用它区分“跨级”和“抬脚”。速度用脚底
            // 中点在模型空间的位移量，和脚掌朝向无关。
            const float soleModelY{measure.SoleY - InInput.Position.Y};
            if (footState.HasSoleSample && (delta > 1.0e-5F))
            {
                const float raw{(soleModelY - footState.SoleModelY) / delta};
                footState.SoleModelRiseMps += (raw - footState.SoleModelRiseMps) * std::min(1.0F, delta * 30.0F);
            }
            footState.SoleModelY = soleModelY;
            footState.HasSoleSample = true;

            // 鞋底中点的**世界**速度：支撑的定义是"脚在世界里不动"，这个量才是判据。
            if (measure.Centre.HasHit)
            {
                if (footState.HasPreviousSoleWorld && (delta > 1.0e-5F))
                {
                    const Vec3 step{measure.Centre.World - footState.PreviousSoleWorld};
                    const float distance{Length(Vec3{step.X, 0.0F, step.Z})};
                    if (distance > InConfig.SoleTeleportMeters)
                    {
                        // 帧间位移超过一个身位：姿态被整体搬走（换片段 / 传送），不是速度。
                        footState.SoleWorldSpeedMps = 0.0F;
                    }
                    else
                    {
                        const float raw{distance / delta};
                        footState.SoleWorldSpeedMps +=
                            (raw - footState.SoleWorldSpeedMps) * std::min(1.0F, delta * 30.0F);
                    }
                }
                footState.PreviousSoleWorld = measure.Centre.World;
                footState.HasPreviousSoleWorld = true;
            }

            // ===== 坡面脚掌朝向（必须在接触判定之前）=====
            // 静止位移是**按当前脚掌姿态**测的。坡面上脚掌不转，趾/跟到坡面的距离一正一负，
            // 32° 坡能虚报 ±8 cm；接触闩锁和根重基都会被这个假误差带偏。所以顺序是：
            // 先按支撑法线把脚掌转过去，再重测，最后才判接触。

            const bool bearing{footState.PreviousContact || slowFooting};
            // 探针失效但记忆平面还在：脚掌朝向沿用上一 tick 的地形法线。旧口径这时
            // @c alignNormal 退回竖直、@c desiredPitch 掉到 0，脚掌在 3–4 帧里放下再抬起，
            // 就是玩家看到的"脚掌闪一下"。
            const bool alignFromMemory{supportRemembered(measure)};
            Vec3 alignNormal{measure.PlaneNormal};
            bool hasAlignNormal{measure.HasPlaneNormal};
            float supportHeight{0.0F};
            bool hasSupportHeight{false};
            if (measure.HasContactPoint)
            {
                supportHeight = -measure.RestShift;
                hasSupportHeight = true;
            }
            if (alignFromMemory && !hasAlignNormal)
            {
                alignNormal = footState.LandingNormal;
                hasAlignNormal = true;
                const float normalY{std::max(0.25F, footState.LandingNormal.Y)};
                supportHeight =
                    (Dot(footState.LandingNormal, measure.Centre.World) - footState.LandingOffset) / normalY;
                hasSupportHeight = true;
            }
            // ===== 曲率修正：用**相对当前支撑平面**的残差补一个俯仰 / 侧倾 =====
            //
            // 只在**曲率**处起作用（屋脊 / 凹角）：平面地形上，两个探针点都落在当前平面里，
            // 残差恒为 0，修正量因此也是 0。
            //
            // 旧实现拿两个点的**竖直探针高度差**直接构造法线（n = up − grad·forward）。那是
            // 绝对量：坡面上两个点本来就一高一低，于是"已经转好的坡度"被再算一遍——横移时
            // 坡向恰好落在两点连线上，脚掌多转半个坡角（12° 坡实测应用 18°），上坡侧边缘插进
            // 地面、下坡侧边缘悬空。改成残差后平面项自动为 0，只留曲率项。
            if (InConfig.PointFitPitch && measure.HasRest && (measure.PointCount >= 3U) &&
                (measure.SoleNormal.Y < 0.995F) && measure.Centre.HasHit)
            {
                const FootPoint& ahead{measure.Points[0U]};
                const FootPoint& behind{measure.Points[1U]};
                if (ahead.HasHit && behind.HasHit)
                {
                    const Vec3 centreWorld{measure.Centre.World};
                    // 沿当前法线的**有符号残差**（正值 = 这个点比平面低，需要多抬）。
                    const float aheadResidual{-Dot(alignNormal, ahead.World - centreWorld)};
                    const float behindResidual{-Dot(alignNormal, behind.World - centreWorld)};
                    const float span{std::fabs(aheadResidual) + std::fabs(behindResidual)};
                    Vec3 forward{ahead.World.X - behind.World.X, 0.0F, ahead.World.Z - behind.World.Z};
                    const float forwardLength{Length(forward)};
                    if ((span <= InConfig.PointFitMaxSpanMeters) && (forwardLength > 1.0e-3F))
                    {
                        forward = forward / forwardLength;
                        const Vec3 side{Normalize(Cross(UpAxis, forward), UpAxis)};
                        const float gradient{(aheadResidual - behindResidual) / forwardLength};
                        if (std::fabs(gradient) < 1.5F)
                        {
                            const Vec3 candidate{Rotate(FromAxisAngle(side, -std::atan(gradient)), alignNormal)};
                            if ((candidate.Y > 0.2F) && (Length(candidate) > 1.0e-4F))
                            {
                                const float weight{std::clamp(InConfig.PointFitWeight, 0.0F, 1.0F)};
                                const Vec3 blended{Normalize(Lerp(alignNormal, candidate, weight), UpAxis)};
                                if (blended.Y > 0.2F)
                                {
                                    alignNormal = blended;
                                    hasAlignNormal = true;
                                }
                            }
                        }
                    }
                }
            }
            float desiredPitch{0.0F};
            if (InConfig.AlignFeet && (measure.HasRest || alignFromMemory) && hasAlignNormal &&
                (alignNormal.Y < 0.995F))
            {
                // 脚掌朝向是**地形属性**：只要脚下有这个面、且离它一个台阶以内，就该跟着它转。
                // 旧门限只有 @c PitchContactRange（0.12 m），坡上摆动相大半时间不满足，权重只能
                // 在 0/1 之间闪，实测坡面平均权重只有 0.43–0.49（部分档 0.00）——脚掌只转一半，
                // 鞋头切进坡面（视频里看到的就是这个）。
                //
                // 离地高度在失面帧由记忆平面给出（@c supportHeight）：把"没有信息"当成"脚很高"
                // 会让权重在失面那一帧掉到 0，脚掌就是一次可见的"放下再抬起"。
                const bool near{bearing ||
                                (hasSupportHeight && (supportHeight >= -std::max(InConfig.PitchContactRange, 0.35F)))};
                if (near)
                {
                    desiredPitch = bearing ? InConfig.StanceAlignWeight : InConfig.SwingAlignWeight;
                }
            }
            const float pitchAlpha{bearing ? std::min(1.0F, alignAlpha * 6.0F) : alignAlpha};
            // 角速度上限：脚掌绕踝转 32° 时鞋底前端要挪 0.2 × sin32° ≈ 10 cm。权重一步到位
            // （实测 0.13 → 1.00 一帧）就是玩家看到的"脚突然翻下去"。6 rad/s 把一级台阶的
            // 俯仰摊到 5–6 帧，期间鞋底的竖直位移每帧 ≤ 2 cm。
            // 限速用的"要转多少"必须在**本 tick 没有支撑面**时也拿得到：步态里经常出现
            // 单帧探针失效（脚正好在落位窗口外），那一帧没有平面法线，旧实现把
            // @c maxWeightStep 留在默认的 1.0（= 不限速），再叠上下面被误判的 normalFlip，
            // 脚掌就从 32° **一帧翻回 0°**——玩家看到的就是"闪一下"。这里退回上一 tick 的
            // 法线取转角，失面帧同样受限速约束。
            float maxWeightStep{1.0F};
            const bool hasAttitude{measure.HasPlaneNormal || alignFromMemory || footState.HasPreviousAlignNormal};
            if (hasAttitude)
            {
                const Vec3 attitudeNormal{(measure.HasPlaneNormal || alignFromMemory) ? alignNormal
                                                                                      : footState.PreviousAlignNormal};
                const float attitude{std::acos(std::clamp(attitudeNormal.Y, -1.0F, 1.0F))};
                if (attitude > 1.0e-4F)
                {
                    maxWeightStep = (std::max(0.0F, InConfig.MaxAlignRateRadPerSec) * delta) / attitude;
                }
            }
            // ===== 坡度突变：权重直接到位 =====
            //
            // 脚掌朝向按角速度限速是"坡度连续"的假设。屋脊上坡接下坡时，支撑法线在一帧内
            // 翻 2×坡角（32° 坡是 64°），限速要十几帧才转过去——这十几帧里脚掌按**上一条坡**
            // 的姿态、却站在**下一条坡**上，落位与补抬全部按错的平面算。
            // 识别到法线突变（夹角 > 25°）就跳过限速，直接取目标权重。
            // **只在本 tick 真的有法线时**判突变：没有支撑面时 @c alignNormal 会退回 up，
            // 与坡面法线点乘 0.845 < 0.90，于是"探针失效一帧"被当成"屋脊翻面"，权重
            // 直接归零——那正是脚掌闪一下的另一半原因。
            // "坡度突变"只适用于**两面都陡**的几何（屋脊、坡脚）：那时按上一条坡的姿态站
            // 在下一条坡上，落位与补抬会全按错的平面算，必须当帧到位。坡→平地（跑出坡顶、
            // 踏面接坡面）也是 25°+ 的法线变化，但它不是突变，而是脚**离开**了斜面——
            // 一帧把 32° 的俯仰放平就是玩家看到的"闪一下"。判据因此加上"两面都陡"。
            const bool prevSteep{footState.HasPreviousAlignNormal && (footState.PreviousAlignNormal.Y < 0.96F)};
            const bool nowSteep{measure.HasPlaneNormal && (alignNormal.Y < 0.96F)};
            const bool normalFlip{prevSteep && nowSteep && (Dot(footState.PreviousAlignNormal, alignNormal) < 0.90F)};
            const float weightStep{(desiredPitch - footState.PitchWeight) * pitchAlpha};
            if (normalFlip)
            {
                footState.PitchWeight = desiredPitch;
            }
            else
            {
                footState.PitchWeight = std::clamp(footState.PitchWeight + weightStep,
                                                   footState.PitchWeight - std::max(0.0F, maxWeightStep),
                                                   footState.PitchWeight + std::max(0.0F, maxWeightStep));
            }
            if (hasAlignNormal)
            {
                if (footState.HasPreviousAlignNormal && normalFlip)
                {
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
                footState.PreviousAlignNormal = alignNormal;
                footState.HasPreviousAlignNormal = true;
            }
            if (hasAlignNormal)
            {
                alignNormals[footIndex] = alignNormal;
                hasAlignNormals[footIndex] = true;
            }
            if (measure.HasPlaneNormal)
            {
                planeNormals[footIndex] = measure.PlaneNormal;
            }
            if ((desiredPitch <= 0.0F) && (footState.PitchWeight < 0.005F))
            {
                footState.PitchWeight = 0.0F;
            }
            if (footState.PitchWeight > 0.005F)
            {
                const Vec3 normalModel{Rotate(FromAxisAngle(UpAxis, -InInput.Yaw), alignNormal)};
                AlignFootToNormal(InOutPose,
                                  InSkeleton,
                                  foot,
                                  Normalize(normalModel, UpAxis),
                                  footState.PitchWeight,
                                  std::max(0.0F, InConfig.MaxAlignRadians));
                InOutPose.ComputeGlobals(InSkeleton);
                measure = measureFoot(InOutPose, footIndex);
                // 脚掌转完再测一次落位：鞋底中点是**随踝旋转**的，转角不进测量就等于
                // 用旧姿态求新目标（坡面 / 屋脊上差几厘米）。
                measurePlacement(InOutPose, footIndex, measure);
                flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                // 脚掌转完后的测量更准（鞋底点随踝旋转），重记一次记忆。
                rememberSupport(measure);
            }

            // 摆动峰值：落位权重按"从最高点下落了多少"给（见下面的软吸附权重）。接触时
            // 峰值就是当前高度，摆动中取最大值。
            // 用**模型空间**高度（已扣掉身体位置）：胶囊上/下一级台阶时整只脚跟着跳，世界高度
            // 会凭空多出 0.18 m，按它记峰值会让下落进度归零、落位整段失效（实测楼梯接触帧
            // 悬空从 1.4 cm 变 14.4 cm）。
            if (footState.Contact)
            {
                footState.SwingPeakSoleY = soleModelY;
            }
            else
            {
                footState.SwingPeakSoleY = std::max(footState.SwingPeakSoleY, soleModelY);
            }

            // 注：四角压差（含"前低后高"方向判据）试过，能让下高台从 13.6 cm 降到 1.2 cm，
            // 但楼梯上行会从 soleGap 0.072 / 穿透 0.035 退化到 0.144 / 0.137——摆动脚的落位
            // 被"前方下一级"提前拉低，脚悬在踏面上方。上下台阶必须与逐点 IK 一起换（见
            // Docs/Research/grounding-and-slopes.md「落位时机」）。
            // 接触闩锁（用脚掌转好之后的测量）：贴到支撑面就立即进入接触；离地要同时
            // 超过高度与保持时间才退出。台阶上胶囊中心一跳抬 0.18 m 时两只脚都在“悬空”，
            // 只靠几何会同时丢接触，根就不会跟着脚重基；迟滞让这几帧仍然按接触处理。
            // 静止跨级由 SlowSpeed 单独放行，不依赖闩锁。
            const bool lifting{footState.SoleModelRiseMps > std::max(0.0F, InConfig.ContactRiseLimitMps)};
            // 世界滑移超限：脚正在世界里移动，就不是支撑（见 GroundingConfig::ContactSlipMps）。
            // **必须在闩锁之前算、在闩锁之后强制释放**：闩锁是 "if (resting) 支撑; else if 释放"，
            // 几何判据每帧成立时释放分支根本不执行，滑移判据永远不生效（实测 70/167 帧
            // 判成支撑却在世界里以 2.7 m/s 移动，改了四下代码输出一模一样——就是这个原因）。
            const bool slippingNow{(InConfig.ContactSlipMps > 0.0F) && footState.PreviousContact &&
                                   !footState.EarlySlopeContact &&
                                   (footState.SoleWorldSpeedMps > InConfig.ContactSlipMps) && !lifting};
            // 支撑判据要**同时**满足两点：
            //   - 三点里要求最高的那个（RestShift）在窗口内；
            //   - 鞋底中点自己也在窗口内。
            // 只看 RestShift 时，下台阶（趾尖还搭在上一级、鞋底已经越过棱）会提前判成支撑：
            // 实测接触帧鞋底还在下一级上方 14–16 cm，随后被拽下去——"浮空后接地"。
            // 两条新判据都只在**网格鞋底**路径上生效（融合档）：动画子集的身体高度来自中心
            // 射线，鞋底参考与它不同口径，套用会把楼梯转身的穿透从 2 mm 推到 13 mm。
            const bool soleRests{!InConfig.UseMeshSole || !measure.HasSoleNeed ||
                                 (measure.SoleNeed >= -std::max(0.04F, contactWindow))};
            const bool slopeSurface{measure.HasContactPoint && (measure.SupportNormal.Y < 0.96F)};
            footState.SwingLockoutSeconds = std::max(0.0F, footState.SwingLockoutSeconds - delta);
            // 支撑的定义是"脚在世界里不动"：**支撑判据本身**就要看世界速度，不能等闩上再释放。
            // 陡坡上（32°）有大量"从地面掠过"的摆动脚满足几何窗口，被闩成支撑后又被按回地面，
            // 支撑帧只剩 73/200（12° 是 163/200），玩家看到的就是拖拽与跳变。
            const bool slowEnough{(InConfig.ContactSlipMps <= 0.0F) ||
                                  (footState.SoleWorldSpeedMps <= InConfig.ContactSlipMps)};
            const bool geometricResting{measure.HasContactPoint && (footState.SwingLockoutSeconds <= 0.0F) &&
                                        (measure.RestShift >= -contactWindow) && soleRests &&
                                        (measure.RestShift <= std::max(0.0F, InConfig.EmbedTolerance))};
            const bool earlySlopeContact{InConfig.EarlySlopeContact && slopeSurface && !footState.Contact &&
                                         !footState.PreviousContact && geometricResting};
            const bool resting{geometricResting && slowEnough};
            if ((resting && !slippingNow) || (earlySlopeContact && !slippingNow))
            {
                const bool anchorNeeded{earlySlopeContact || (InConfig.StanceAnchorMeters > 0.0F)};
                if (!footState.PreviousContact && anchorNeeded && measure.Centre.HasHit)
                {
                    // 进入支撑的那一帧把脚底中点的**世界位置**记成锚点：支撑期内脚的 XZ
                    // 不许跟着身体走（见 GroundingConfig::StanceAnchorMeters）。
                    footState.AnchorWorld = measure.Centre.World;
                    footState.HasAnchor = true;
                }
                footState.Contact = true;
                footState.EarlySlopeContact = footState.EarlySlopeContact || earlySlopeContact;
                footState.ContactSeconds = 0.0F;
            }
            else if (footState.Contact)
            {
                footState.ContactSeconds += delta;
                // 埋进支撑面超过 @c EmbedTolerance 时**立即**退出接触，不等保持时间：坡上摆动脚
                // 的 authored 弧会一路插进坡面（实测 +0.10 m），延迟的 5 个 tick 里它一直被当成
                // 支撑脚、被落位按在地面上拖着走——可见的是"站着的脚在坡上滑"。
                // 几何释放：三点里要求最低的那个都在支撑面上方 @c ContactReleaseMeters 之上，
                // 说明脚真的离地了。速度判据（@c lifting）要过 30 Hz 低通，坡上蹬离后 4–8 tick
                // 才越线，那几帧脚已经离地 4–7 cm 却还挂着"支撑相"（悬浮峰值实测 6.4 cm）。
                const bool leftGround{InConfig.UseMeshSole && measure.HasContactPoint &&
                                      (measure.RestShift < -std::max(0.0F, InConfig.ContactReleaseMeters))};
                // 世界滑移超限：脚正在世界里移动，就不是支撑（见 GroundingConfig::ContactSlipMps）。
                // 落地那一帧脚本就在快速下落，只看速度会把它误判成滑移；要求已经连续支撑
                // 至少一帧（@ref GroundingFootState::PreviousContact）。
                const bool slipping{(InConfig.ContactSlipMps > 0.0F) && footState.PreviousContact &&
                                    !footState.EarlySlopeContact &&
                                    (footState.SoleWorldSpeedMps > InConfig.ContactSlipMps) && !lifting};
                // 探针失效但支撑记忆还在时**不**释放：那几帧脚仍站在同一层上，按旧口径
                // （失面即放）会在坡上每几步丢一次支撑，根跟着沉一下——正是"吸附不连续"。
                if ((!measure.HasContactPoint && !supportRemembered(measure)) || lifting || leftGround || slipping ||
                    (measure.RestShift < -std::max(0.0F, InConfig.ContactLoseWindow)) ||
                    (measure.RestShift > std::max(0.0F, InConfig.EmbedTolerance)) ||
                    (footState.ContactSeconds > std::max(0.0F, InConfig.ContactHoldSeconds)))
                {
                    footState.Contact = false;
                    footState.EarlySlopeContact = false;
                }
            }

            if (slippingNow && footState.Contact)
            {
                footState.Contact = false;
                footState.EarlySlopeContact = false;
                footState.HasAnchor = false;
                footState.SwingLockoutSeconds = std::max(0.0F, InConfig.ContactRelatchCooldown);
            }

            // 接触时冻结支撑平面；摆动时每 tick 重测（落地前要看到下一级踏面）。重锚只
            // 看“支撑面本身变了”：法线换了方向（屋脊/坡脚）或新测的支撑面更高（滑进
            // 立面、踩上更高一级）。脚沿坡面滑动不算变化——那正是冻结要盖住的情形，
            // 按距离重锚会让坡上的支撑平面每 4 tick 被刷成脚下更低的面，根跟着往下掉。
            if (footState.Contact && measure.HasSupport)
            {
                bool reanchor{!footState.HasPlane};
                if (!reanchor)
                {
                    const float frozenShift{frozenLift(footState, measure)};
                    reanchor = (Dot(footState.PlaneNormal, measure.SupportNormal) < 0.98F) ||
                               (measure.RestShift > (frozenShift + 0.02F));
                }
                if (reanchor)
                {
                    // 锚在**决定静止位移的那只探针真正踩到的支撑面**上，而不是脚参考
                    // 点 FootSolePoint 上：脚掌俯仰时参考中点会比鞋底高出一截（平地
                    // 摆动的落脚相就有 7–8 cm），拿它当锚点会把冻结平面悬在半空，随后
                    // 整只脚被抬上去“浮空”。
                    footState.PlaneNormal = measure.SupportNormal;
                    footState.PlaneOffset = Dot(footState.PlaneNormal, measure.SupportAnchor);
                    footState.HasPlane = true;
                }
            }
            else if (!footState.Contact)
            {
                footState.HasPlane = false;
            }
            OutDebug.RawRestShift[footIndex] = measure.RestShift;
            OutDebug.CentreShift[footIndex] = measure.Centre.Shift;
            OutDebug.HasFrozenPlane[footIndex] = footState.HasPlane;
            if (measure.HasContactPoint && footState.HasPlane)
            {
                // 冻结平面给出的支撑误差；新测的更高表面（滑进立面）仍然生效。
                const float frozen{frozenLift(footState, measure)};
                OutDebug.FrozenLift[footIndex] = frozen;
                measure.RestShift = std::max(measure.RestShift, frozen);
            }

            // ===== 探针失效：沿用支撑记忆，而不是把"没有信息"当成"测得零" =====
            //
            // 竖直探针从鞋底上方 @c ProbeUp 起投。冲刺上 32° 坡时摆动脚的作者位置比它自己
            // 脚下的坡面低 20–30 cm（片段按平地编），探针起点整个落在坡面以下，整帧打空；
            // 落到下一级踢面里、探针穿过薄壳也是同一类。旧口径此时：
            //   * @c RestShift 退化成 0，扣掉显示根偏移后变成"穿透 6–7 cm"（@c RestFirst 接管）；
            //   * @c HasPlacement 为假 ⇒ 坡面落位整段失效，目标塌到 0；
            //   * @c AlignNormal 退回竖直 ⇒ 脚掌在 3–4 帧内放平再抬起。
            // 三项叠在一起就是玩家看到的"腿抖 + 脚掌闪"。这里用上一 tick 的平面把这些量补上，
            // 让目标和姿态在失面帧上**连续**；平面本身按 @c SupportMemorySeconds 老化，走出
            // 台沿后会自然失效。
            const bool memoryUsed{!measure.HasRest && supportRemembered(measure)};
            float memoryNeed{0.0F};
            if (memoryUsed)
            {
                const Vec3 soleMid{FootSoleMid(InOutPose, foot, soleFrames[footIndex])};
                const Vec3 world{ToWorld(soleMid, InInput.Position, InInput.Yaw)};
                const float normalY{std::max(0.25F, footState.LandingNormal.Y)};
                const float distance{Dot(footState.LandingNormal, world) - footState.LandingOffset};
                memoryNeed = (skin - distance) / normalY;
                if (!measure.HasPlacement)
                {
                    measure.HasPlacement = true;
                    measure.PlacementSoleY = world.Y;
                    measure.PlacementSurfaceY = world.Y - (distance / normalY);
                    measure.PlacementNeed = memoryNeed;
                }
                if (!measure.HasPlaneNormal)
                {
                    measure.PlaneNormal = footState.LandingNormal;
                    measure.HasPlaneNormal = true;
                }
            }
            OutDebug.UsedSupportMemory[footIndex] = memoryUsed;

            // ===== 软吸附与身体高度需求：以**鞋底中点**为准的连续支撑信号 =====
            //
            // 三点取 max 是"最高的那个点的要求"：楼梯上前脚刚落到踏面、趾尖还搭在下一级立面里
            // 时，它会把整只脚顶起来（实测脚跟悬空 3–8 cm）。软吸附与身体高度需求要的是"鞋底
            // 中点离它脚下那层支撑面多远"，那是**连续**的——目标连续，脚才可能持续下探。
            // 接触中按冻结平面量（脚沿踏面滑动时读下一级会让身体每步沉一次）。
            {
                const FootPoint& solePoint{measure.Centre};
                // 冻结平面只需要点的**位置**，不需要它自己探到面：坡沿 / 棱上单点竖直探针
                // 必然打空，而冻结平面仍然给出"脚应该落在哪"。要求 HasHit 会让整条落位链
                // 在坡沿失去输入（实测脚悬空 43 cm、身体需求顶到下限、角色走不动）。
                if (footState.HasPlane)
                {
                    measure.SoleNeed = frozenPointLift(footState, solePoint);
                    measure.HasSoleNeed = true;
                }
                else if (solePoint.HasHit)
                {
                    measure.SoleNeed = solePoint.Shift;
                    measure.HasSoleNeed = true;
                }
                else if (memoryUsed)
                {
                    // 鞋底中心没有可用测量（整帧打空、或屋脊上中线压在接缝里）：走记忆平面。
                    // 连续量才可能连续下探，软吸附与身体高度需求都读它。
                    measure.SoleNeed = memoryNeed;
                    measure.HasSoleNeed = true;
                }
                else if (measure.HasContactPoint)
                {
                    // 鞋底中点正下方**探不到面**（站在坡沿 / 台阶棱外侧）：不能因此让落位失去
                    // 目标——那样身体需求会被顶到下限、脚悬在半空、角色走不动（实测悬空 43 cm、
                    // 角色卡死）。回退到"脚自己的接触点离支撑面多远"，脚仍然有落点。
                    measure.SoleNeed = measure.RestShift;
                    measure.HasSoleNeed = true;
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
            }
            // 软吸附权重：脚悬在支撑面上方、且**不在往上抬**时才长起来。抬脚相（摆动前期）里
            // 模型空间竖直速度为正，权重因此是 0，不会被按回地面；穿透（SoleNeed > 0）走补抬
            // 安全网，也不经过这条通道。
            const float attachWindow{std::max(0.0F, InConfig.SoftAttachMeters)};
            const float approachRange{std::max(0.0F, InConfig.PlacementApproachMeters)};
            float attachTarget{0.0F};
            if (footState.Contact)
            {
                attachTarget = 1.0F;
            }
            else if ((attachWindow > 0.0F) && measure.HasSoleNeed && (measure.SoleNeed <= 0.0F) &&
                     (footState.SoleModelRiseMps < std::max(0.0F, InConfig.SoftAttachRiseLimitMps)) &&
                     (footState.DetachedSeconds > std::max(0.0F, InConfig.SoftAttachDelaySeconds)))
            {
                const float gap{-measure.SoleNeed};
                // 两个**连续**的权重取大，落地时都收敛到 1：
                //
                //   1. 下落进度：这次摆动从最高点已经下落了多少，占"已下落 + 还差多少"的比例。
                //      刚到最高点 drop = 0 → 0（摆动前期完全按动画原曲线走），接近落地 → 1。
                //      只按间隙加权时，窗口一大就会把还在上抬的脚按距离往下拽（实测 run_stop
                //      的 lift 0 → −0.122、显示姿态关节加速度 307 m/s²）。
                //   2. 落位窗口接近度：离地 ≤ @c PlacementApproachMeters 时由 0 连续升到 1。
                //      **落地那一帧目标必须正好是落位目标**，否则"最后几厘米"就要由另一条
                //      通道在某个门限处接管；那条门限正是屋脊上单帧 4–5 cm 脚跳的来源
                //      （见 @c GroundingConfig::PlacementApproachMeters）。
                float progressWeight{0.0F};
                if ((gap < attachWindow) && measure.Centre.HasHit)
                {
                    const float drop{std::max(0.0F, footState.SwingPeakSoleY - soleModelY)};
                    progressWeight = SmoothStep01(drop / std::max(drop + gap, 1.0e-4F));
                }
                float approachWeight{0.0F};
                if (approachRange > 1.0e-4F)
                {
                    approachWeight = SmoothStep01(1.0F - std::clamp(gap / approachRange, 0.0F, 1.0F));
                }
                attachTarget = std::max(progressWeight, approachWeight);
            }
            {
                const float attachAlpha{SmoothAlpha(delta, InConfig.SoftAttachHalfLife)};
                const float attachStep{std::max(0.0F, InConfig.SoftAttachRatePerSec) * delta};
                float nextAttach{footState.SoftAttach + ((attachTarget - footState.SoftAttach) * attachAlpha)};
                nextAttach =
                    std::clamp(nextAttach, footState.SoftAttach - attachStep, footState.SoftAttach + attachStep);
                footState.SoftAttach = std::clamp(nextAttach, 0.0F, 1.0F);
            }

            footState.DetachedSeconds = footState.Contact ? 0.0F : (footState.DetachedSeconds + delta);
            footState.Phase = footState.Contact ? GroundingPhase::Stance : GroundingPhase::Swing;
            // 求解结果要在**所有重测之后**写入：俯仰对齐会整体替换 measure，早写会被清掉。
            measures[footIndex] = measure;
        }

        /** 身体支撑面法线的竖直分量（宿主没给时保持 1 = 平地）。 */
        float supportNormalY{1.0F};

        // 双脚自己的鞋底法线是否也倾斜：坡面适配必须**两处一致**——包含层探针在踏步棱上也会
        // 报出倾斜法线，那只是棱，不是坡；按棱去追脚会把楼梯的可见高度拽出 9 cm 的抖动。
        bool footSlope{false};
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            const GroundingFootState& footState{InOutState.Feet[footIndex]};
            const bool measuredSlope{measures[footIndex].Centre.HasHit &&
                                     (measures[footIndex].Centre.Normal.Y < 0.99F)};
            // 失面帧沿用记忆法线：否则一只脚的单帧打空会把整层从"坡面模式"翻成"平地模式"
            // （坡面落位、静态微蹲、按脚部需求跟随同时失效），根与脚的目标在一个 tick 里
            // 换一整套口径——那是一次可见的高度跳变。
            const bool rememberedSlope{!measures[footIndex].HasRest && footState.HasLandingPlane &&
                                       (footState.LandingNormal.Y < 0.99F)};
            if (measuredSlope || rememberedSlope)
            {
                footSlope = true;
                break;
            }
        }
        OutDebug.DebugFootSlope = footSlope ? 1U : 0U;

        // ===== 1b. 脚部需求（消费上一 tick 的结果）=====
        //
        // 下楼梯 / 下台阶时前脚整段摆动都悬在下一级踏面上方约一级台阶（0.18 m）：腿长不够，
        // 逐脚 IK 只能把它夹在原地——玩家看到的就是"脚先浮空"。旧口径要等**身体中心**越过
        // 踏面边缘才整帧掉一级，再由显示根慢慢放回去，脚才被拽到地面（"先浮空、再被吸"）。
        //
        // 这里把身体的高度需求交给脚：任一只参与脚**够不着地**（鞋底悬在它自己的支撑面上方）
        // 时，身体按悬空量往下落。需求在逐脚修正里按**本 tick 的最终姿态**量（那里才有脚真正
        // 的位置），因此这里读到的是上一 tick 的量——1 tick 的延迟由限速与低通吃掉。
        //
        // 只有"往下"这一侧：脚在支撑面上方的情况只能靠身体下探解决；而"脚被抬得比身体高"
        // （上楼梯时前脚先踩到上一级）由逐脚 IK 屈膝吸收即可，上台阶继续走胶囊的地面跟随。
        float bodyDemand{0.0F};
        float bodyDemandWeight{0.0F};
        {
            for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
            {
                const GroundingFootState& footState{InOutState.Feet[footIndex]};
                if ((footState.BodyDemandWeight <= 0.0F) || !(footState.BodyDemand < 0.0F))
                {
                    continue;
                }
                // 取**最低**的那层：两只脚同时看到不同的下一层时，以更低的那个为准（一次只下探
                // 一层，@c MaxRootLower 兜底）。权重取最大值，不用平均——平均会把两只脚的
                // 相反需求抵消，身体就停在两级之间。
                bodyDemand = std::min(bodyDemand, footState.BodyDemand);
                bodyDemandWeight = std::max(bodyDemandWeight, footState.BodyDemandWeight);
                OutDebug.FootDemand[footIndex] = footState.BodyDemand;
            }
        }
        OutDebug.BodyDemand = bodyDemand;
        OutDebug.BodyDemandWeight = bodyDemandWeight;

        // ===== 2. 显示根：只吸收**身体**的竖向跳变 =====

        //

        // 这一层的分工是固定的，别再让根去追脚：
        //   * **身体**（胶囊）按地形走：坡面是连续的坡升 / 坡降，跨级是一次 0.18–0.30 m 的离散跳变。
        //   * **显示根**只把那次离散跳变摊成坡道式上升：跳变帧整段吸进根（同帧生效），随后按
        //     @c RootHalfLife 低通释放；向上、向下对称（下山时同样是身体先掉、姿态后落）。
        //   * **逐脚 IK** 负责每只脚与它自己支撑面的差。脚的修正上限 @c MaxFootLower /
        //     @c MaxFootLift 必须覆盖根的偏移量，否则脚够不着支撑面。
        //
        // 为什么根**不**跟"最低的那只接触脚"（旧实现）：坡面 / 台阶上两只脚的支撑面每步都在换
        // （差 4–18 cm），跟着最低脚走等于每换一次脚让骨盆上下摆一次——坡上"一直有小抖动"、
        // 台阶上"先陷进去再弹出来"，都出在这条规则上。脚与支撑面的差本来就该由逐脚 IK 吸收，
        // 而不是拿整具姿态去追。
        // 胶囊整级瞬移（跨级 / 抬步）：这一帧两只脚都可能离支撑面一整级，参与窗口要放开。
        const bool capsuleSnap{std::fabs(capsuleDelta) > 0.05F};
        const float rootJumpThreshold{std::max(0.0F, InConfig.RootJumpThreshold)};
        const float maxRootLower{std::max(0.0F, InConfig.MaxRootLower)};
        const float maxRootRise{std::max(0.0F, InConfig.MaxRootRise)};
        /**
         * @brief 沿支撑面走这一步**应该**抬多少：把水平位移投影到支撑平面。
         *
         * 坡面上身体逐 tick 的抬升就是这一项（`-n_xz·Δp_xz / n_y`，32° 坡 5.5 m/s 时 5.7 cm）；
         * 踏面上法线竖直，它是 0。用**几何**而不是固定阈值区分"连续"与"离散"：固定阈值
         * 0.05 m 在冲刺上 32° 坡时每 tick 都触发，根会被一路吸到下限再弹回，那本身就是抖动。
         */
        float expectedRise{0.0F};
        bool hasSupportNormal{false};
        if (InOutState.HasPositionSample && !teleported)
        {
            bool normalReady{InInput.HasSupportNormal && (InInput.SupportNormal.Y > 0.2F)};
            Vec3 normal{InInput.SupportNormal};
            if (!normalReady)
            {
                // 宿主没给身体支撑面（动画子集）：回落到逐脚探针法线的平均。
                Vec3 normalSum{0.0F, 0.0F, 0.0F};
                std::uint32_t normalSamples{0U};
                for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
                {
                    const FootMeasure& measure{measures[footIndex]};
                    if (measure.Centre.HasHit && (measure.Centre.Normal.Y > 0.2F))
                    {
                        normalSum = normalSum + measure.Centre.Normal;
                        ++normalSamples;
                    }
                }
                if (normalSamples > 0U)
                {
                    normal = Normalize(normalSum, UpAxis);
                    normalReady = true;
                }
            }
            if (normalReady)
            {
                // "沿坡应走的竖直量"要用**这一段位移经历的法线**。坡面突变（屋脊 / 坡脚）时
                // 上一条坡和下一条坡差得很多，只用当前法线会凭空造出一个跳变（上坡→下坡
                // 那条位移本来就在折点上）。取前后两条法线的平均，连续坡上退化为原式。
                const float normalY{std::max(0.25F, normal.Y)};
                float riseNow{-((normal.X * positionDelta.X) + (normal.Z * positionDelta.Z)) / normalY};
                const float previousSupportNormalY{std::max(0.25F, InOutState.PreviousSupportNormal.Y)};
                if (InOutState.HasPreviousSupportNormal)
                {
                    const float riseBefore{-((InOutState.PreviousSupportNormal.X * positionDelta.X) +
                                             (InOutState.PreviousSupportNormal.Z * positionDelta.Z)) /
                                           previousSupportNormalY};
                    riseNow = 0.5F * (riseNow + riseBefore);
                }
                expectedRise = riseNow;
                hasSupportNormal = true;
                supportNormalY = normal.Y;
                InOutState.PreviousSupportNormal = normal;
                InOutState.HasPreviousSupportNormal = true;
            }
        }
        // 跳变 = 身体这一帧的竖向位移 − 沿支撑面应该走的那一段。坡面 / 平地恒为 0，
        // 跨级 / 抬步是一整级（±0.18–0.30 m），上/下台沿也在这里。
        const float bodyJump{capsuleDelta - expectedRise};
        const bool rootJump{hadPositionSample && !teleported && hasSupportNormal &&
                            (std::fabs(bodyJump) > rootJumpThreshold)};
        OutDebug.DebugBodyJump = bodyJump;
        OutDebug.DebugRootJump = rootJump ? 1U : 0U;

        // 两脚的支撑面是否在同一层（平地）：同一层时抬起来的那只只是换重心，不能拿它压根。
        float lowestSurface{std::numeric_limits<float>::max()};
        float highestSurface{std::numeric_limits<float>::lowest()};
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            // 失面帧用记忆平面给出的高度参与分层判定：只看测量值会让"一层"与"两层"在
            // 单帧打空时翻面，@c demandDriven 随之开关，根目标跳一次。
            if (measures[footIndex].HasPlacement && OutDebug.UsedSupportMemory[footIndex])
            {
                lowestSurface = std::min(lowestSurface, measures[footIndex].PlacementSurfaceY);
                highestSurface = std::max(highestSurface, measures[footIndex].PlacementSurfaceY);
            }
            else if (measures[footIndex].Centre.HasHit)
            {
                lowestSurface = std::min(lowestSurface, measures[footIndex].SoleSurfaceY);
                highestSurface = std::max(highestSurface, measures[footIndex].SoleSurfaceY);
            }
        }
        const bool sameGroundLevel{(footCount >= 2U) && ((highestSurface - lowestSurface) <= 0.03F)};

        /**
         * @brief 脚部需求驱动显示根：脚已经在动，根就跟着走（含跨级前的预判）。
         *
         * 只在**离散踏面**上生效：连续坡面上身体本来就逐 tick 精确贴地，跟着走只会把已经调好
         * 的坡面曲线拽出每步一次的上下；同一层地面（平地）两只脚的需求差不到毫米，交给下面
         * 的旧口径。跨级帧由这里接管——它比"检测到胶囊跳变再同帧吸收"早十几个 tick。
         */
        // 权重必须真的过半：这是"有一只脚确实在落向下一层"的判据，不是幅度。权重只当幅度用
        // 会让 0.02 的边角帧也把根拉到底——P 控制对固定目标是**收敛**的，一帧 2% 也会走完。
        const bool demandDriven{InConfig.RootFollowFootDemand && !teleported && !rootJump &&
                                (bodyDemandWeight >= 0.35F) && (bodyDemand < -std::max(0.0F, InConfig.RootTolerance)) &&
                                (!InConfig.RootFootDemandOnStepsOnly || (!footSlope && !sameGroundLevel))};
        float rootTarget{0.0F};
        bool rootRebased{false};
        if (rootJump)
        {
            // 离散的一整级同帧吸进根（延迟一帧就是先跳起来再落回去），随后按 @c RootHalfLife 与
            // @c RootRiseRateMps 释放。向上、向下对称：下楼时身体先掉一级，姿态慢半拍落下去。
            rootTarget = std::clamp(InOutState.RootOffset - bodyJump, -maxRootLower, std::max(0.0F, maxRootRise));
            rootRebased = true;
        }
        if (demandDriven)
        {
            // 目标偏移 = 下一层支撑面比胶囊脚底平面低多少。按权重从当前偏移量向它收敛：
            // 目标本身是绝对的，胶囊一旦落下去它就回到 0，前端不会累积出"越下越深"。
            const float gain{std::clamp(InConfig.BodyDemandGain, 0.0F, 1.0F)};
            const float desiredRoot{std::clamp(bodyDemand, -maxRootLower, 0.0F)};
            rootTarget = std::clamp(
                InOutState.RootOffset + (gain * (desiredRoot - InOutState.RootOffset)), -maxRootLower, maxRootRise);
            rootRebased = (std::fabs(rootTarget - InOutState.RootOffset) > std::max(0.0F, InConfig.RootTolerance));
        }
        // 同一层地面上的参与窗口：接触闩锁有 0.08 s 保持，刚离地的脚仍带"接触"标记，
        // 沿用 @c RootContactWindow（6 cm）会让每步起步都把根拽下去。1.5 cm 只覆盖真正的贴地。
        constexpr float SameLevelRootWindow{0.015F};

        // 根跟**最低的那只参与脚**：让最低脚够得着支撑面，高脚由逐脚 IK 抬起来。
        // 身体自己已经连续跟随地形（见 DemoHostCharacter 的带内直贴 / 带外低通），这里跟的
        // 只是"两只脚相对身体的残差"，量级是几厘米，不会再把骨盆拽出可见的抖动。
        // 跨级吸收的那一 tick 由"同帧吸收"独占根：这一帧脚相对身体必然差一整级，让
        // "最低腿部点"再压一次会把吸收抵掉（实测冲刺下楼可见阶跃 0.16 m）。
        for (std::uint32_t footIndex{0U}; !rootJump && !demandDriven && (footIndex < footCount); ++footIndex)
        {
            const FootMeasure& measure{measures[footIndex]};
            GroundingFootState& footState{InOutState.Feet[footIndex]};
            const bool stillFoot{slowFooting};
            // 身体高度已经连续跟随地形时（@c RootFollowFeet = false）不拿脚去拽根；
            // 站立（含静止跨级）仍然要让根去够最低的那只脚。
            // 另外两条门控：刚跨过一级（冷却期内）与根正在向下吸收（真实位移为正）时不追脚——
            // 那两种情形由"同帧吸收 + 释放"接管，追脚会把它拽回去，可见高度反而一帧掉一整级。
            // 身体高度已经连续跟随地形时（@c RootFollowFeet = false）不拿脚去拽根；
            // 站立（含静止跨级）仍然要让根去够最低的那只脚。
            // 融合档只在**倾斜**支撑面上追脚（坡上微蹲，让靠后的腿够得着）；平地与踏面不追。
            const bool followFeet{InConfig.RootFollowFeet &&
                                  (!InConfig.RootFollowFeetOnSlopesOnly || (supportNormalY < 0.99F))};
            if ((!stillFoot && !followFeet) || !measure.Centre.HasHit || !(footState.Contact || stillFoot))
            {
                continue;
            }
            // **以最低的腿部模型点为参考**：用鞋底中点（Points[2]）自己的竖直位移，而不是
            // 三点取 max——max 是"最高的那只脚/最高的那个点"的要求，拿它当身体参考会让身体
            // 悬在下坡脚够不着的高度上（坡上实测 6–8 cm）。鞋底中点在地形连续时连续，
            // 取所有支撑脚里的**最小**（= 最低的那只）就是身体的正确参考。
            const float soleShift{InConfig.RootReferenceLowestFoot ? measure.Centre.Shift : measure.RestShift};
            // 同一层地面上的悬空脚不参与：它只是抬起来了，跟着它会把另一只支撑脚压进地面。
            if (!footState.Contact && sameGroundLevel && (soleShift < -0.02F))
            {
                continue;
            }
            // 分层地面的窗口放到整级台阶：下面取的是**平均**，一整级的差被两只脚平分，不会
            // 出现"追最低脚"那种把高脚膝盖压折的结果。
            const float window{
                (capsuleSnap || stillFoot)
                    ? std::max(0.0F, InConfig.MaxRootLower)
                    : (sameGroundLevel ? SameLevelRootWindow : std::max(0.0F, InConfig.RootContactWindow))};
            if (soleShift < -window)
            {
                continue;
            }
            const float need{std::clamp(soleShift, -maxRootLower, maxRootRise)};
            // 分层地面（坡面 / 台阶）取**平均**而不是最低：取最低会把一整级的差全部压到高脚
            // 的膝盖上（实测抬脚 0.24 m、腿折到 0.48），取平均则两只脚各分担一半，膝盖自然。
            // 同一层地面仍取最低：那里"高"的那只只是抬起来了，压平均会把支撑脚埋进地面。
            rootTarget = std::min(rootTarget, need);
            rootRebased = rootRebased || (need < -InConfig.RootTolerance);
        }
        // 连续坡面上的**静态微蹲**：-半站距 × tanθ，由支撑法线直接算，与脚的闩锁无关。
        // 半站距用固定的 0.12 m（≈ 站立半跨距）。**实测跨距**（第 14 轮试过）会让步幅大时
        // 蹲得更深，32° 上根压到 -0.21 m、鞋底穿透 13.5 cm、支撑相掉到 196/300——已回退。
        if (InConfig.RootFollowFeetOnSlopesOnly && footSlope && (supportNormalY < 0.995F) && (supportNormalY > 0.3F))
        {
            const float tanSlope{std::sqrt(std::max(0.0F, 1.0F - (supportNormalY * supportNormalY))) / supportNormalY};
            rootTarget = std::min(rootTarget, -std::max(0.0F, InConfig.SlopeCrouchMeters) * tanSlope);
        }

        // 兜底：**两只脚都**明确悬在支撑面上方（>2 cm）且没有任何接触脚时，整具姿态
        // 相对代理高度偏了（惯性化/脚锁会留下几厘米，实测 7.8 cm）。这时 0.04 m 的接触
        // 窗口一对也判不上，根没有可跟的脚，角色会整体悬在地面上方“走空气”。按**悬得
        // 最少**的那只脚下沉，最接近地面的一只先落地，其余由逐脚 IK 处理。
        // 只要求“全部悬空”是为了避开台阶：跨级那一帧总有一只脚插在踏面里，不能触发；
        // 另外两脚必须**在模型空间静止**，否则会把跑步的腾空帧当作姿态偏移，整个人被
        // 拽向地面。
        // 只在"根基本回中"时做这件事：正在吸收一次跨级跳变时两脚本来就都悬着，兜底会把
        // 刚抬起来的姿态再压下去。
        if (InConfig.EnableHoverFallback && !rootJump && !rootRebased && (footCount >= 2U))
        {
            float highestRest{std::numeric_limits<float>::lowest()};
            std::uint32_t supportedFeet{0U};
            bool allHovering{true};
            for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
            {
                const FootMeasure& measure{measures[footIndex]};
                if (!measure.HasContactPoint || !(std::fabs(InOutState.Feet[footIndex].SoleModelRiseMps) <
                                                  std::max(0.0F, InConfig.StaticRiseLimitMps)))
                {
                    allHovering = false;
                    break;
                }
                ++supportedFeet;
                highestRest = std::max(highestRest, measure.RestShift);
                if (measure.RestShift > -0.02F)
                {
                    allHovering = false;
                }
            }
            if (allHovering && (supportedFeet >= 2U))
            {
                rootTarget = std::clamp(highestRest, -maxRootLower, 0.0F);
                rootRebased = true;
                for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
                {
                    flags[footIndex] |= ToMask(GroundingFlag::RootRebased);
                }
            }
        }
        if (std::fabs(rootTarget) < std::max(0.0F, InConfig.RootTolerance))
        {
            rootTarget = 0.0F;
        }
        // 跳变帧**同帧**吸收（延迟一帧就是先弹起来再落回去）；其余情形一律低通 + 限速，
        // 上下对称：吸收完的那一截按 @c RootHalfLife 平滑回到 0，于是骨盆是坡道式跟随，
        // 而不是一帧 0.18 m 的台阶。
        float nextRoot{rootTarget};
        const bool instantRoot{rootJump};
        const float riseScale{std::max(0.0F, InConfig.RootRiseRatePerSpeed)};
        // 释放速率：
        //   * 基础值 @c RootRiseRateMps —— 平地换脚、落地残留；
        //   * 随水平速度放大 —— 台阶间距固定，步频因此与速度成正比；冲刺上楼梯一级只隔 3–4 个
        //     tick，固定速率放不完的量会累积到吸收上限，可见高度就在上限处跳一整级；
        //   * 快贴到吸收上限时再加速 —— 兜底：说明已经在掉队，先把欠量吐出来。
        float releaseRate{std::max(std::max(0.0F, InConfig.RootRiseRateMps), speed * riseScale)};
        if (demandDriven)
        {
            // 脚部需求是**连续**的目标（不是跨级跳变），根要追得上脚的落位：慢一帧，脚就被
            // 腿长夹紧一帧。跨一级 0.18 m：2.5 m/s 时 0.07 s，走路一步是 0.33 s。
            releaseRate = std::max(releaseRate, std::max(0.0F, InConfig.RootFootDemandRateMps));
        }
        if ((std::fabs(InOutState.RootOffset) > (std::max(0.0F, InConfig.RootRiseRateLimitFraction) * maxRootLower)) &&
            (maxRootLower > 0.0F))
        {
            releaseRate = std::max(
                releaseRate, std::max(0.0F, InConfig.RootRiseRateMps) * std::max(1.0F, InConfig.RootRiseRateBoost));
        }
        if (!instantRoot)
        {
            const float rootAlpha{SmoothAlpha(delta, InConfig.RootHalfLife)};
            nextRoot = InOutState.RootOffset + ((rootTarget - InOutState.RootOffset) * rootAlpha);
            const float rateStep{releaseRate * delta};
            nextRoot = std::clamp(nextRoot, InOutState.RootOffset - rateStep, InOutState.RootOffset + rateStep);
        }
        nextRoot = std::clamp(nextRoot, -maxRootLower, maxRootRise);
        // 加速度限幅：换脚/接触闩锁切换时根目标是阶跃，只限速度会让根逐帧在 ±1.6 m/s
        // 之间翻（显示根两帧速度反号，加速度约 2×1.6/dt）。给速度本身加上限，根
        // 的换脚过渡变成连续加减速；胶囊跳级的瞬移路径不受限（那是同帧补偿）。
        {
            const float previousVelocity{InOutState.RootVelocity};
            const float desiredVelocity{(delta > 1.0e-5F) ? ((nextRoot - InOutState.RootOffset) / delta) : 0.0F};
            const float maxDeltaV{std::max(std::max(0.0F, InConfig.RootAccelerationMps2), releaseRate * 20.0F) * delta};
            const float clampedVelocity{
                instantRoot ? desiredVelocity
                            : std::clamp(desiredVelocity, previousVelocity - maxDeltaV, previousVelocity + maxDeltaV)};
            nextRoot = InOutState.RootOffset + (clampedVelocity * delta);
            nextRoot = std::clamp(nextRoot, -maxRootLower, maxRootRise);
            // 同帧吸收是**位移**，不是速度：不能把 (nextRoot − RootOffset)/dt 写进 RootVelocity
            // （跨一级 0.18 m 的等效速度是 10.8 m/s，加速度限幅会顺着它继续往下推，根越过 0
            // 冲向下一个限幅，可见高度反而比身体先掉一整级）。但也不能清零：释放是从**上一帧的
            // 释放速度**继续建上去的，清零会让每一级都从 0 重新加速，连续下台阶永远追不上。
            if (!instantRoot)
            {
                InOutState.RootVelocity = (delta > 1.0e-5F) ? ((nextRoot - InOutState.RootOffset) / delta) : 0.0F;
            }
        }
        if ((rootTarget == 0.0F) && (std::fabs(nextRoot) < 0.0005F))
        {
            nextRoot = 0.0F;
        }
        InOutState.RootOffset = nextRoot;
        if (std::fabs(nextRoot) > 1.0e-5F)
        {
            const std::size_t rootIndex{static_cast<std::size_t>(InSkeleton.RootJoint)};
            InOutPose.Local[rootIndex].Translation =
                InOutPose.Local[rootIndex].Translation + Vec3{0.0F, nextRoot, 0.0F};
            InOutPose.ComputeGlobals(InSkeleton);
        }
        OutDebug.RootOffset = nextRoot;
        OutDebug.RootTarget = rootTarget;

        // 摆动脚的前方台阶净空方向：有速度用速度方向，静止用朝向。
        Vec3 moveDirection{std::sin(InInput.Yaw), 0.0F, std::cos(InInput.Yaw)};
        if (speed > 0.05F)
        {
            moveDirection = Normalize(Vec3{InInput.Velocity.X, 0.0F, InInput.Velocity.Z});
        }

        // 身体当前支撑层：接触脚鞋底所在的那一层（取最高的一层——身体是从上面下来的）。
        // 没有接触脚时回落到全部脚的鞋底支撑面。
        float bodyLevel{std::numeric_limits<float>::lowest()};
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            const FootMeasure& measure{measures[footIndex]};
            if (measure.Centre.HasHit && (InOutState.Feet[footIndex].Contact || (footCount == 1U)))
            {
                bodyLevel = std::max(bodyLevel, measure.SoleSurfaceY);
            }
        }
        if (bodyLevel == std::numeric_limits<float>::lowest())
        {
            for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
            {
                if (measures[footIndex].Centre.HasHit)
                {
                    bodyLevel = std::max(bodyLevel, measures[footIndex].SoleSurfaceY);
                }
            }
        }

        // ===== 3. 逐脚竖直修正 =====
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            const FootDefinition& foot{InSkeleton.Feet[footIndex]};
            if (!InSkeleton.IsFootValid(foot))
            {
                continue;
            }
            GroundingFootState& footState{InOutState.Feet[footIndex]};
            const FootMeasure& measure{measures[footIndex]};
            const bool stance{footState.Contact};
            // 本 tick 是否靠**支撑记忆**顶替了失效的探针（见第 1 步）：失效帧的所有通道都
            // 要读同一份平面，不能在"有测量"和"没测量"两套口径之间来回切。
            const bool memoryUsed{OutDebug.UsedSupportMemory[footIndex]};
            // 失效帧的落位量在第 1 步由记忆平面合成：只在 @c memoryUsed 时参与下面的通道。
            const float memoryNeed{measure.HasPlacement ? measure.PlacementNeed : 0.0F};
            footState.BodyDemand = 0.0F;
            footState.BodyDemandWeight = 0.0F;

            // 根重基之后脚的世界高度整体加上 nextRoot，支撑面不动：**所有**在根写入之前测出来的
            // 需求（三点残差、落位量、安全网）都要减掉这段偏移，才是 IK 的相对抬脚量。
            // 曾经只有三点残差做了这一步、单点落位用的是根写入之后的探针——两套口径在坡上
            // 打架：落位把脚压到地平面以下，三点残差又认为"没穿透"，谁都不修（32° 下坡埋 6 cm）。
            const float contactError{measure.RestShift - nextRoot};

            // ===== 竖直目标：**可见鞋底**正下方的真实地面（单点） =====
            //
            // 三个探针点取 max 是不连续的：坡上趾/跟/中点的高差可达 10 cm，argmax 在三点之间
            // 切换时目标就跳 ±10 cm；这个 max 还会把整只脚顶高（实测鞋底离网格 4–14 cm）。
            // 鞋底中心 + 短窗口是连续的：地形连续 ⇒ 目标连续 ⇒ 不需要低通，也就没有"攒够了
            // 再跳一下"。窗口向下的余量覆盖"脚悬在坡面上方"的情形（0.25 m），向上的余量故意
            // 小（0.06 m），这样脚上方的更高踏面永远不会被当成脚下的地面。
            //
            // **探针必须从可见鞋底出发，不能从 @c FootSolePoint 出发**：后者是"趾/跟骨中点 +
            // 世界竖直常量偏移"，脚掌一俯仰就和蒙皮鞋底分家（32° 坡上差 6 cm）。实测那个差值
            // 会把这 6 cm 的向上窗口吃光：探针穿过自己的坡面、打到 0.15 m 下的世界地面，
            //   need = -0.073 → 脚被"落位"到地平面以下 6 cm，而三点残差（按可见鞋底量）报
            //   0 mm 穿透，没有任何通道会去修它——玩家看到的就是脚陷进坡面。
            // 逐脚 IK 的平移量对**任意**刚体点都相同，所以探针换成鞋底中点后，
            //   "可见鞋底 + lift" 与 IK 的驱动点（@c FootSolePoint + lift）是一致的。
            const Vec3 soleMidModel{FootSoleMid(InOutPose, foot, soleFrames[footIndex])};
            // 落位量在**第 1 步（显示根写入之前）**已经测好：见 FootMeasure::PlacementNeed。
            // 这里的姿势已经被显示根整体搬过 nextRoot，所以 IK 的**相对**抬脚量要减掉它。
            //
            // 单点落位只在**倾斜支撑面**（连续坡面）上启用（@c GroundingConfig::FootPlacement）：
            // 平地的脚掌滚动已经调好，单点落位会在落脚/蹬离帧把脚钉住（方向 / 急停 / 侧移 /
            // 转身四个探针的加速度门限一起超限）；踏面上一脚跨两级是合法的，单点看不到
            // 20 cm 以上的踏面（楼梯 soleGap 0.084 → 0.170、穿透 0.124）。正解是"鞋底盒逐点
            // 落位 + 落脚规划"，不是换探针。
            const bool slopePlacement{InConfig.FootPlacement && footSlope};
            const bool usePlacement{slopePlacement && measure.HasPlacement};
            // 所有"要求"都在显示根写入之前测：换成 IK 的相对量时要统一减掉根偏移。
            const float placementNeed{usePlacement ? (measure.PlacementNeed - nextRoot) : 0.0F};
            float targetLift{0.0F};
            GroundingLiftSource liftSource{GroundingLiftSource::None};
            OutDebug.PlacementHit[footIndex] = measure.HasPlacement;
            OutDebug.PlacementNeed[footIndex] = measure.HasPlacement ? measure.PlacementNeed : 0.0F;
            OutDebug.PlacementSurfaceY[footIndex] = measure.HasPlacement ? measure.PlacementSurfaceY : 0.0F;
            OutDebug.SoleReferenceY[footIndex] = measure.HasPlacement ? measure.PlacementSoleY : 0.0F;
            // ===== 竖直目标：**一条**通道负责下降，一条负责穿透，一条兜底 =====
            //
            // 旧口径里"摆动脚往下走"被三条互不相关的规则各写一次：单点落位的 approaching
            // 门（离地 ≤ @c PlacementApproachMeters 时**整量**给到位）、旧口径的接触窗口
            // （三点残差 ≥ -@c ContactWindow 时整量）、以及软吸附（按权重只给一部分）。
            // 三者口径不同，在门限处互相打架：屋脊上摆动的脚先按权重只下 1.7 cm，下一 tick
            // 跨进 6 cm 门限、或模型空间升速降回 0.2 以下，目标一步变成 5.8 cm —— 玩家看到
            // 的就是"脚被猛吸到地上"（实测单帧 4.8 cm，见
            // Docs/Research/grounding-and-slopes.md「落位时机」）。
            //
            // 现在下降只由**一条连续**的律负责（下面的软落位）：目标 = 离地量 × 权重，权重在
            // 接地时严格等于 1。落点因此不是"另一条通道在某个门限接管"，而是同一条曲线自己
            // 收敛到落位目标；门限消失，单帧跳变也就不存在。
            if (usePlacement)
            {
                // 支撑脚：上下都要贴；摆动脚：这里只做**穿透**修正（把脚从地里抬出来）。
                if (stance || (placementNeed > 0.0F))
                {
                    targetLift = std::clamp(
                        placementNeed, -std::max(0.0F, InConfig.MaxFootLower), std::max(0.0F, InConfig.MaxFootLift));
                    liftSource = GroundingLiftSource::Placement;
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
            }
            else if (measure.HasRest)
            {
                // 旧口径（@c FootPlacement 关闭、或单点探针在踏面上不可用的帧）：三点残差。
                if (contactError > std::max(0.0F, InConfig.PenetrationTolerance))
                {
                    targetLift = std::min(contactError, std::max(0.0F, InConfig.MaxFootLift));
                    liftSource = GroundingLiftSource::Penetration;
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
                else if ((stance || slowFooting) && (-contactError > std::max(0.0F, InConfig.ContactTolerance)))
                {
                    targetLift = std::max(contactError, -std::max(0.0F, InConfig.MaxFootLower));
                    liftSource = GroundingLiftSource::Contact;
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
            }
            else
            {
                // **没有信息**：保持上一 tick 的修正量。旧口径在这里隐含 target = 0，脚会在
                // 几个 tick 里自己掉下去（坡上实测 3 tick 掉 16 cm），探针重新命中后再被
                // 安全网抬回来——一次完整的"抖"。保持不动才是无信息时的正确答案；记忆平面
                // 存在时上面的落位通道已经接管，走不到这里。
                targetLift = footState.Lift;
            }
            // ===== 没有软落位的路径：进入接触窗口就整量贴地 =====
            //
            // @c SoftAttachMeters = 0 表示"根跟着脚走"的子集（动画子集）：它的根高度本来就是
            // 由脚的需求驱动的，没有"根把脚带离地面"的问题，落地的最后几厘米沿用旧口径——
            // 三点残差进入 @c ContactWindow 就整量给到位。融合档（有软落位）不走这里，那条路径
            // 的目标由下面的连续权重收敛（见上）。
            if (!stance && measure.HasRest && (footState.SoftAttach <= 0.0F) && (contactError >= -contactWindow) &&
                (-contactError > std::max(0.0F, InConfig.ContactTolerance)))
            {
                targetLift = std::max(contactError, -std::max(0.0F, InConfig.MaxFootLower));
                liftSource = GroundingLiftSource::Contact;
                flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
            }
            // ===== 摆动脚的地形跟随基线 =====
            //
            // 姿势里的脚是**身体相对**的：身体在坡 / 屋脊上时，摆到下坡一侧的脚相对它**自己**
            // 脚下的地面会凭空高出"地形落差"。实测 22° 屋脊横穿：摆动脚在落地前约 0.5 s 里
            // 高出自己的支撑面 13–18 cm（12° 时 12–14 cm），落地前才补下来——玩家看到的就是
            // "先悬空、后落下"。这不是落位精度问题，是脚的**高度参考系**错了。
            //
            // 基线把脚的作者高度（相对身体脚下地面）原样搬到它自己脚下：
            //   lift = (脚下方支撑面 − 身体脚下地面) − 根偏移
            // 平地该式为 0（完全不起作用）；坡面 / 屋脊的落差被直接补掉；Jog 的高摆腿弧原样
            // 保留（它相对地形仍是同一条弧）。落地的最后几厘米由 @c SoftAttach 权重接管：
            // w → 1 时目标就是完整落位，接地那一帧仍然精确落在支撑面 + @c Skin 上。
            // 只**往下**：抬脚、上台阶与穿透修正仍由落位 / 安全网负责。
            if (!stance && usePlacement)
            {
                const float terrainFollow{std::min(0.0F, (measure.PlacementSurfaceY - InInput.Position.Y) - nextRoot)};
                const float weight{std::clamp(footState.SoftAttach, 0.0F, 1.0F)};
                const float baseline{(1.0F - weight) * terrainFollow + weight * placementNeed};
                const float clampedBaseline{std::max(baseline, -std::max(0.0F, InConfig.MaxFootLower))};
                if (clampedBaseline < targetLift)
                {
                    targetLift = clampedBaseline;
                    liftSource = GroundingLiftSource::TerrainFollow;
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
            }
            // ===== 软落位：摆动脚落地前按曲线**持续下探** =====
            //
            // 权重（第 1 步算的 @c SoftAttach）落地时等于 1，因此接地的最后几厘米也由它负责：
            // 目标从"悬空量的一部分"连续收敛到"完整落位"，没有门限、没有第二条通道。
            // 只**往下**叠加：穿透修正仍然由上面两条通道优先。
            if (!stance && (measure.HasRest || usePlacement) && (footState.SoftAttach > 0.0F))
            {
                const float descentNeed{usePlacement ? placementNeed : contactError};
                if (descentNeed < 0.0F)
                {
                    const float weighted{
                        std::max(descentNeed * footState.SoftAttach, -std::max(0.0F, InConfig.MaxFootLower))};
                    if (weighted < targetLift)
                    {
                        targetLift = weighted;
                        liftSource = GroundingLiftSource::SoftAttach;
                        flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                    }
                }
            }

            // 安全网：脚是刚体，坡面 / 踏步棱上只按鞋底中心落位会让趾或跟插进更高的面。
            // 只有**穿透超过 3 cm** 才补抬——阈值让同一平面内的毫米级差异不会来回切换。
            if (slopePlacement && (measure.HasRest || memoryUsed))
            {
                // **按支撑平面量三个点**，不是各自竖直探针。坡上趾尖正下方的面比脚底高
                // 0.1 m × tanθ（32° 时 6 cm）：脚掌已经贴在坡面上时，三个点的竖直 `Shift`
                // 仍会凭空报出 +6 cm 的"穿透"，补抬把整只脚顶起来——这就是悬空的主因。
                // 平面上的距离才是真实的穿透量。
                //
                // 失面帧用记忆平面：脚陷在坡面以下时探针打空，安全网如果不跑，脚会在几个
                // tick 里继续往下掉（这一条是"脚插进坡面"的直接闸门）。
                const Vec3 planeNormal{measure.HasRest ? measure.Centre.Normal : footState.LandingNormal};
                const float planeOffset{measure.HasRest ? Dot(planeNormal, measure.Centre.Support)
                                                        : footState.LandingOffset};
                const float normalY{std::max(0.25F, planeNormal.Y)};
                const auto pointNeed = [&](std::uint32_t InIndex) noexcept
                {
                    const float distance{Dot(planeNormal, measure.Points[InIndex].World) - planeOffset};
                    return (skin - distance) / normalY;
                };
                float deepest{0.0F};
                for (std::uint32_t pointIndex{0U}; pointIndex < measure.PointCount; ++pointIndex)
                {
                    deepest = std::max(deepest, pointNeed(pointIndex));
                }
                // 门限必须卡在**显示根写入之前**的穿透量上：0.075 m 的坡面微蹲会让"根写入
                // 之后"的每个点都凭空多出 7.5 cm 的"穿透"，安全网于是每 tick 把脚整体抬起
                // 7.5 cm，支撑相稳定悬空 3.8 cm（实测 32° 坡）。写成
                //   if (deepest > 阈值) targetLift = max(targetLift, deepest - 根偏移)
                //   才同时满足"真穿透立即补抬"与"根偏移只是相对量换算"。
                if (deepest > std::max(0.0F, InConfig.FootPlacementSafetyMeters))
                {
                    // 抬脚上限与落位通道一致：安全网是"别插进更高的面"，不是"把腿拉直"。
                    targetLift =
                        std::max(targetLift, std::min(deepest - nextRoot, std::max(0.0F, InConfig.MaxFootLift)));
                    liftSource = GroundingLiftSource::Safety;
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
            }

            // 注：鞋底四角的穿透补抬试过（按支撑平面投影），上/下楼各改善 1–2 cm，但 32° 坡
            // 直行的支撑悬浮从 0.007 涨到 0.124——足迹两端的先天高差在坡面上仍被当成穿透。
            // 要按"角点与**该角点自己**的支撑面"配对才成立，见 Docs/Research/grounding-and-slopes.md。
            // 注：鞋底四角的穿透补抬（含"只有某一个角明显更差才补抬"的判据）试过——楼梯
            // 上踏面 2.3 → 0.6 cm，但平地的滑移/方向/急停三个探针同时红（三点的先天高差与
            // 摆动脚的足迹位置都会触发）。正解是把"角点"与**该角点自己的支撑面**配对，
            // 见 Docs/Research/grounding-and-slopes.md「脚滑」。
            // ===== 穿透优先于落位 =====
            //
            // 单点落位在坡面上会按"鞋底中点下方的面"给目标；下坡那只脚的探针会沿坡多走一截、
            // 看到更低的面，于是把脚下**压**进去（实测下坡支撑脚一帧扎进坡面 7 cm，随后三帧
            // 被拉出来——玩家看到的就是竖直跳变）。穿透修正必须压过落位：三点里最高的要求
            // 已经说明脚在里面，就不许再往下走。
            if (measure.HasRest && (contactError > std::max(0.0F, InConfig.PenetrationTolerance)) &&
                (targetLift < contactError))
            {
                // 与落位通道共用一个抬脚上限：需求可能因为显示根整级下沉而变大（根偏移 + 真实
                // 穿透），但腿能给的量有上限，超出部分交给腿长夹紧与身体需求，而不是把腿拉直。
                targetLift = std::min(contactError, std::max(0.0F, InConfig.MaxFootLift));
                liftSource = GroundingLiftSource::RestFirst;
                flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
            }

            // 抬脚/落脚共用一个限速 + 低通：台阶修正不能瞬移，也不能慢慢沉下去。
            // 例外是胶囊与显示根本 tick 的瞬移：它们把整只脚一起搬走，脚要原地不动就
            // 必须同帧反向补偿，否则会先插进踏面/悬空，再由限速慢慢追回来。
            const float liftAlpha{SmoothAlpha(delta, InConfig.LiftHalfLife)};
            const float rateStep{std::max(0.0F, InConfig.MaxLiftRateMps) * delta};
            float nextLift{0.0F};
            // 单点落位（坡面）与"支撑点落位"（平地 / 共面）都是**连续目标**：三点取 max 也是
            // 连续函数（它是三个连续函数的 max），所以可以直接到位，不需要低通。之前平地不能
            // 直接到位，是因为把**鞋底中心**当目标——落脚/蹬离时中心本来就在踝的投影外，直接
            // 追它会把脚钉住。现在平地沿用三点口径（max = 真实接触点），只把"低通"换成"直接"。
            const bool directLift{slopePlacement || (InConfig.FootPlacement && InConfig.FootPlacementFlat &&
                                                     (measure.SamePlane || footSlope))};
            if (!hadPositionSample)
            {
                // 首帧（出生 / 重建接地状态）：直接取目标。鞋底参考点与姿态之间可能就差着一个
                // 常量（网格鞋底比足骨低几厘米），按限速爬上去会让显示姿态在头几帧里产生
                // 400 m/s² 量级的关节加速度（实测 walk_stop 起步）。
                nextLift = targetLift;
            }
            else if (directLift)
            {
                // 只剩一条**病态上限**：补抬安全网在趾/跟刚插进坡面、或支撑面在棱上换层时，
                // 目标会一步跳 8–9 cm（实测 0.089 m/tick = 5.3 m/s）——玩家看到的"脚弹一下"。
                const float placementStep{std::max(rateStep, std::max(0.0F, InConfig.FootPlacementStepMeters))};
                nextLift = std::clamp(targetLift, footState.Lift - placementStep, footState.Lift + placementStep);
            }
            else
            {
                // 身体这一帧是不是整块搬走了（胶囊跨级 / 根同帧吸收）。
                const float bodyStep{std::fabs(capsuleDelta) + std::fabs(nextRoot - previousRoot)};
                // 只有**不承接身体高度**的旧路径才允许"同帧追上目标"（动画子集的身体高度来自
                // 中心射线 + StickToGround，跨级那一帧脚必须跟上，否则接触闩锁当帧丢失）。
                // 融合档里身体由脚部需求驱动、不再整块搬走，这条路径不该触发：它会变成
                // 玩家看到的"脚一帧走完一整级"（实测世界脚位单帧 0.192 m）。
                if (!InConfig.RootFollowFootDemand && (bodyStep > 0.02F) &&
                    (std::fabs(targetLift - footState.Lift) > 0.02F))
                {
                    const float stepLimit{rateStep + bodyStep};
                    nextLift = std::clamp(targetLift, footState.Lift - stepLimit, footState.Lift + stepLimit);
                }
                else
                {
                    // 其余帧按半衰期 + 限速平滑。显示根本帧搬走的量要**精确**补掉（那只是姿态
                    // 空间的换算，脚在世界里没动），胶囊的位移则不补——补它就是硬吸附。
                    const float smoothed{footState.Lift + ((targetLift - footState.Lift) * liftAlpha)};
                    const float stepLimit{rateStep + std::fabs(nextRoot - previousRoot)};
                    nextLift = std::clamp(smoothed, footState.Lift - stepLimit, footState.Lift + stepLimit);
                }
            }
            // ===== 抬脚量的**加速度**上限：速度本身也要连续 =====
            //
            // 上面的限速只保证"单帧位移有界"，不保证速度连续：目标在相邻两帧反向时
            // （通道接管、坡面换层、探针失而复得），脚会以 +3.8 m/s 抬、下一帧以 −3 m/s 落
            // （实测 −0.064 → +0.050 m/tick），玩家看到的就是"腿在抽"。这里对抬脚量本身做
            // 加速度限幅，把换向摊到至少两个 tick。
            if (!hadPositionSample || !(delta > 1.0e-5F) || !(InConfig.LiftAccelerationMps2 > 0.0F))
            {
                footState.LiftVelocity = 0.0F;
            }
            else
            {
                // 只限**抬脚量本身**的加速度。显示根的竖直偏移是与它相加的另一个量
                // （根搬的是整具姿态、脚在世界里不动），把它折进来会正好抵消跨级补偿：
                // 楼梯上根一帧落 0.18 m，脚就会在一帧里跟着掉 0.18 m（实测 0.152 m/tick）。
                const float desiredVelocity{(nextLift - footState.Lift) / delta};
                const float maxDeltaVelocity{std::max(0.0F, InConfig.LiftAccelerationMps2) * delta};
                const float limitedVelocity{std::clamp(desiredVelocity,
                                                       footState.LiftVelocity - maxDeltaVelocity,
                                                       footState.LiftVelocity + maxDeltaVelocity)};
                nextLift = footState.Lift + (limitedVelocity * delta);
                footState.LiftVelocity = limitedVelocity;
            }
            if ((targetLift == 0.0F) && (std::fabs(nextLift) < 0.001F))
            {
                nextLift = 0.0F;
                footState.LiftVelocity = 0.0F;
            }
            footState.Lift = nextLift;

            // 度量点用**可见鞋底中点**（与探针、rest 口径一致），IK 的驱动点仍是
            // @c FootSolePoint：两骨 IK 的接口就是"把 FootReference 送到目标"。两者只差一个
            // 刚体平移，因此给驱动点加 lift 等于给鞋底中点加同一个 lift。
            const float soleBeforeIk{soleMidModel.Y};
            const Vec3 solePointModel{FootSolePoint(InOutPose, foot)};
            Vec3 targetModel{solePointModel};
            // ===== 支撑脚世界锚定：XZ 拉回锚点，差值交给两骨 IK =====
            //
            // 只动 XZ、只解膝/踝（不动骨盆），并且限速 + 限幅：腿够不着时 IK 自己夹紧，
            // 不会把腿拽长。
            const float anchorMeters{footState.EarlySlopeContact ? InConfig.SlopeEarlyAnchorMeters
                                                                 : InConfig.StanceAnchorMeters};
            if ((anchorMeters > 0.0F) && footState.Contact && footState.HasAnchor)
            {
                const Vec3 anchorModel{ToLocal(footState.AnchorWorld, InInput.Position, InInput.Yaw)};
                const Vec3 soleModel{FootSoleMid(InOutPose, foot, soleFrames[footIndex])};
                Vec3 offset{anchorModel.X - soleModel.X, 0.0F, anchorModel.Z - soleModel.Z};
                const float length{Length(offset)};
                if (length > 1.0e-5F)
                {
                    const float anchorRate{footState.EarlySlopeContact ? InConfig.SlopeEarlyAnchorRateMps
                                                                       : InConfig.StanceAnchorRateMps};
                    const float budget{std::max(0.0F, anchorRate) * delta};
                    const float limit{std::min(std::max(0.0F, anchorMeters), budget)};
                    if (length > limit)
                    {
                        offset = offset * (limit / length);
                    }
                    targetModel.X += offset.X;
                    targetModel.Z += offset.Z;
                    if (length > 0.002F)
                    {
                        flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                    }
                }
            }
            if (std::fabs(nextLift) > 0.001F)
            {
                // 软腿长上限：腿接近伸直时（后向步态的支撑相）IK 目标会撞上
                // MaxReachScale 的硬夹紧，目标在两帧间从“夹紧点”跳回“原位”，
                // 表现为 ~100 m/s² 的踝/膝抽动。按剩余腿长余量把抬脚量平滑缩到 0，
                // 夹紧点前后连续，IK 不再触底。
                const float l1{Length(InOutPose.JointPosition(foot.Knee) - InOutPose.JointPosition(foot.Hip))};
                const float l2{Length(InOutPose.JointPosition(foot.Ankle) - InOutPose.JointPosition(foot.Knee))};
                if ((l1 > 1.0e-4F) && (l2 > 1.0e-4F))
                {
                    const Vec3 ankleModel{InOutPose.JointPosition(foot.Ankle)};
                    const Vec3 hipModel{InOutPose.JointPosition(foot.Hip)};
                    const float reachNow{Length(ankleModel - hipModel)};
                    const float reachTarget{Length(ankleModel + Vec3{0.0F, nextLift, 0.0F} - hipModel)};
                    const float reachLimit{(l1 + l2) * 0.995F};
                    // 抬脚的**上界**：踝不能被抬到髋部以上。超过它已经不是"把脚放回地面"，
                    // 而是把整条腿折起来；腿一折，两骨 IK 的膝盖解就在髋→踝轴两侧之间变成
                    // 双稳，逐 tick 可能在两个解之间翻面——实测 32° 冲刺 calf（膝）单帧
                    // 0.55 m（60 Hz 下 33 m/s），玩家看到的就是"腿部抽动"。
                    {
                        const float allowed{std::max(0.0F, (hipModel.Y - 0.05F) - ankleModel.Y)};
                        if (nextLift > allowed)
                        {
                            nextLift = allowed;
                            footState.Lift = nextLift;
                            flags[footIndex] |= ToMask(GroundingFlag::IkClamped);
                        }
                    }
                    if ((reachTarget > reachLimit) && (reachTarget > (reachNow + 1.0e-5F)))
                    {
                        const float headroom{
                            std::clamp((reachLimit - reachNow) / (reachTarget - reachNow), 0.0F, 1.0F)};
                        nextLift *= headroom;
                        footState.Lift = nextLift;
                        if (headroom < 0.999F)
                        {
                            flags[footIndex] |= ToMask(GroundingFlag::IkClamped);
                        }
                    }
                }
                targetModel.Y += nextLift;
                FootLockConfig ikConfig{};
                ikConfig.MaxReachScale = 0.995F;
                bool clamped{false};
                // 极点：运行时姿态的膝方向只有在**腿明显弯曲**时才可信。摆动段腿接近伸直时
                // 膝到髋→踝轴的垂距只有 0.07 m（大腿长的 18%），方向被毫米级噪声主导，逐
                // tick 重采会让膝盖在髋→踝轴两侧翻面（全库 42% 的解算落在这一档，32° 冲刺
                // 实测单帧 0.56 m）。这一档改用**上一 tick 解出来的**髋→膝偏移作极点：弯曲
                // 平面在 tick 之间保持，膝盖不会翻面；腿明显弯曲时仍用运行时方向（平地步态
                // 的膝弯曲平面因此完全不变）。
                const Vec3 hipBefore{InOutPose.JointPosition(foot.Hip)};
                const Vec3 kneeBefore{InOutPose.JointPosition(foot.Knee)};
                const Vec3 ankleBefore{InOutPose.JointPosition(foot.Ankle)};
                const float thighLength{Length(kneeBefore - hipBefore)};
                const Vec3 ankleTarget{targetModel + (ankleBefore - FootSolePoint(InOutPose, foot))};
                Vec3 axis{ankleTarget - hipBefore};
                const float axisLength{Length(axis)};
                float poleLength{0.0F};
                if ((axisLength > 1.0e-4F) && (thighLength > 1.0e-4F))
                {
                    Vec3 kneeOffset{kneeBefore - hipBefore};
                    kneeOffset = kneeOffset - (axis * (Dot(kneeOffset, axis) / (axisLength * axisLength)));
                    poleLength = Length(kneeOffset);
                }
                // 只在"腿接近伸直 **且** 这一 tick 有大幅抬脚"时用记忆极点：平地步态的抬脚量
                // 只有几厘米，那种帧的膝弯曲平面必须完全按动画（换极点会让侧移的两骨解在
                // 平面内外跳，方向探针的显示加速度从 55 涨到 387 m/s²）。坡上冲刺的抬脚是
                // 0.25–0.32 m，正是膝盖会翻面的那段。
                const bool degeneratePole{(poleLength < (0.35F * thighLength)) && (std::fabs(nextLift) > 0.15F)};
                const Vec3* pole{(degeneratePole && footState.HasKneePole) ? &footState.KneePoleModel : nullptr};
                if (!SolveTwoBoneIk(InOutPose, InSkeleton, foot, targetModel, ikConfig, &clamped, pole))
                {
                    flags[footIndex] |= ToMask(GroundingFlag::Unreachable);
                }
                else if (clamped)
                {
                    flags[footIndex] |= ToMask(GroundingFlag::IkClamped);
                }
                InOutPose.ComputeGlobals(InSkeleton);
                flags[footIndex] |= ToMask(GroundingFlag::Adjusted);

                // 二次重测：IK 被腿长夹紧时脚没到目标，仍可能插在台阶里，补一次抬升
                //（先埋后抬的第二次修正）。IK 已经命中的情况不再叠加，避免单帧两段抬升。
                const bool clampedFirst{HasFlag(flags[footIndex], GroundingFlag::IkClamped) ||
                                        HasFlag(flags[footIndex], GroundingFlag::Unreachable)};
                const FootMeasure post{measureFoot(InOutPose, footIndex)};
                if (clampedFirst && post.HasContactPoint && (post.RestShift > skin + InConfig.PenetrationTolerance))
                {
                    // 第二次抬升只按胶囊的真实跨级放大，**不**按显示根自己的平滑移动：
                    // 根每帧 <=2.7 cm 的低通会让这里每帧补 2.7 cm，IK 被腿长夹紧时
                    // 后向步态的踝就一帧一跳（~110 m/s²）。
                    const float extra{std::min(std::min(post.RestShift, std::max(rateStep, std::fabs(capsuleDelta))),
                                               std::max(0.0F, InConfig.MaxFootLift - footState.Lift))};
                    if (extra > 0.001F)
                    {
                        footState.Lift += extra;
                        targetModel.Y += extra;
                        FootLockConfig extraConfig{};
                        extraConfig.MaxReachScale = 0.995F;
                        bool extraClamped{false};
                        if (!SolveTwoBoneIk(InOutPose, InSkeleton, foot, targetModel, extraConfig, &extraClamped, pole))
                        {
                            flags[footIndex] |= ToMask(GroundingFlag::Unreachable);
                        }
                        else if (extraClamped)
                        {
                            flags[footIndex] |= ToMask(GroundingFlag::IkClamped);
                        }
                        InOutPose.ComputeGlobals(InSkeleton);
                    }
                }
            }
            if (rootRebased && (std::fabs(nextRoot) > 1.0e-5F))
            {
                flags[footIndex] |= ToMask(GroundingFlag::RootRebased);
            }

            // 记录本 tick **解出来**的髋→膝偏移，作为下一 tick 的 IK 极点。
            // 不归一化：腿伸直时它到髋→踝轴的垂距自然趋零，@c SolveTwoBoneIk 里的
            // 模型前向接管是连续的（归一化会永远给出单位长度，接管分支就永远不生效）。
            {
                const Vec3 hipNow{InOutPose.JointPosition(foot.Hip)};
                const Vec3 kneeNow{InOutPose.JointPosition(foot.Knee)};
                const Vec3 poleOffset{kneeNow - hipNow};
                if (Length(poleOffset) > 1.0e-4F)
                {
                    footState.KneePoleModel = poleOffset;
                    footState.HasKneePole = true;
                }
            }

            // 调试与门禁统一到**可见鞋底中点**：@c SoleWorld 与 @c SoleBeforeWorld 必须是同一个
            // 刚体点，否则两者之差里混着一个随俯仰变化的参考点偏移，读数无法归因。
            const Vec3 finalSole{FootSoleMid(InOutPose, foot, soleFrames[footIndex])};
            OutDebug.SoleWorld[footIndex] = ToWorld(finalSole, InInput.Position, InInput.Yaw);
            // IK **之前**的鞋底中点与平滑后的世界水平速度：用来分离"姿态滑"与"IK 抬"。
            OutDebug.SoleBeforeWorld[footIndex] = measure.Centre.World;
            OutDebug.SoleSpeedMps[footIndex] = measures[footIndex].HasContactPoint ? footState.SoleWorldSpeedMps : 0.0F;
            // 落地间隙按**最低接触点**给：RestShift 是"最高的要求"，负号即最低点离面的量。
            OutDebug.TouchdownGapMeters[footIndex] =
                measures[footIndex].HasContactPoint ? (-measures[footIndex].RestShift) : 0.0F;
            // 目标是**可见鞋底**要去的位置（驱动点目标 + 同一平移），这样 SoleWorld /
            // SoleBeforeWorld / TargetWorld 是同一个刚体点，差值可以逐项归因。
            OutDebug.TargetWorld[footIndex] = ToWorld(
                soleMidModel + Vec3{0.0F, targetModel.Y - solePointModel.Y, 0.0F}, InInput.Position, InInput.Yaw);
            if (measure.Centre.HasHit)
            {
                OutDebug.SurfacePoint[footIndex] =
                    Vec3{OutDebug.SoleWorld[footIndex].X, measure.SoleSurfaceY, OutDebug.SoleWorld[footIndex].Z};
                OutDebug.SurfaceNormal[footIndex] = measure.SoleNormal;
                OutDebug.SurfaceHeight[footIndex] = measure.SoleSurfaceY;
            }
            OutDebug.Phase[footIndex] = footState.Phase;
            OutDebug.Flags[footIndex] = flags[footIndex];
            OutDebug.Lift[footIndex] = footState.Lift;
            OutDebug.PitchWeight[footIndex] = footState.PitchWeight;
            OutDebug.AlignNormal[footIndex] = hasAlignNormals[footIndex] ? alignNormals[footIndex] : Vec3{};
            OutDebug.PlaneNormal[footIndex] = planeNormals[footIndex];
            OutDebug.TargetLift[footIndex] = targetLift;
            OutDebug.LiftSource[footIndex] = liftSource;
            OutDebug.SoleRiseMps[footIndex] = footState.SoleModelRiseMps;
            OutDebug.SoleNeed[footIndex] = measure.HasSoleNeed ? measure.SoleNeed : 0.0F;
            OutDebug.SoftAttach[footIndex] = footState.SoftAttach;
            OutDebug.SoleNormalY[footIndex] = measures[footIndex].SoleNormal.Y;
            OutDebug.HasSole[footIndex] = measure.Centre.HasHit;
            OutDebug.SolePenetration[footIndex] =
                measure.Centre.HasHit ? (measure.SoleSurfaceY - OutDebug.SoleWorld[footIndex].Y) : 0.0F;
            // 残差净空：0 = 正好落在支撑面 + skin；负 = 仍穿透（IK 被夹紧），正 = 悬空。
            const float applied{finalSole.Y - soleBeforeIk};
            {
                float gapMin{std::numeric_limits<float>::max()};
                for (std::uint32_t pointIndex{0U}; pointIndex < measure.PointCount; ++pointIndex)
                {
                    const FootPoint& point{measure.Points[pointIndex]};
                    if (point.HasHit)
                    {
                        gapMin = std::min(gapMin, (point.World.Y + applied) - point.SurfaceY);
                    }
                }
                OutDebug.SoleGapMin[footIndex] = (gapMin == std::numeric_limits<float>::max()) ? 0.0F : gapMin;
            }
            // 残差净空（正 = 悬空，负 = 仍穿透）：有测量时按三点残差，失面帧按记忆平面的
            // 单点需求——身体高度需求读这个量，失面帧不能突然变成 0（那会让根放松一下）。
            OutDebug.Clearance[footIndex] = measure.HasRest ? (applied + nextRoot - measure.RestShift)
                                                            : (memoryUsed ? (applied + nextRoot - memoryNeed) : 0.0F);
            OutDebug.RestShift[footIndex] = measure.RestShift;
            OutDebug.Applied[footIndex] = applied;
            OutDebug.LiftVelocity[footIndex] = footState.LiftVelocity;
            // ===== 身体高度需求：脚**已经放到极限**仍然悬空的那一截 =====
            //
            // 判据是逐脚 IK 之后的**实际残差**，不是"探针看到下一层"：
            //   * 自限：需求永远等于"脚还差多少才落地"，腿能付的部分不重复要；
            //   * 抗噪：摆动脚在台沿外探到 0.4 m 下的地面时，残差本身就超过一级台阶，
            //     窗口之外直接排除；旧判据在这种情况下会让身体一路沉到 -0.30 限幅。
            // 只认**比胶囊脚底平面更低**的那一层：上楼梯时前脚悬在更高一级上，残差同样为正，
            // 但那是"脚高了"，要由逐脚 IK 屈膝吸收，不是身体下沉。
            const float bodyGap{OutDebug.Clearance[footIndex]};
            const float bodyWindow{std::max(0.10F, InConfig.BodyDemandMeters)};
            // 只认**身体前方**的那只脚：楼梯上两个方向都有"脚在某层下面"的时刻——蹬离的那只
            // 脚在身后、下一级在它下面。身体要跟的是**要踩上去**的那只脚（前脚），蹬离脚的那一截
            // 由逐脚 IK 与抬脚净空负责。
            const float ahead{Dot(measure.Centre.World - InInput.Position, moveDirection)};
            const float supportSurfaceY{measure.Centre.HasHit
                                            ? measure.SoleSurfaceY
                                            : (measure.HasPlacement ? measure.PlacementSurfaceY : InInput.Position.Y)};
            if ((measure.HasRest || memoryUsed) && (bodyGap > 0.02F) && (bodyGap < bodyWindow) && (ahead > 0.05F) &&
                (supportSurfaceY < (InInput.Position.Y - 0.05F)))
            {
                const float bodyWeight{stance ? 1.0F : SmoothStep01(1.0F - (bodyGap / bodyWindow))};
                footState.BodyDemand = -std::min(bodyGap, std::max(0.0F, InConfig.MaxRootLower));
                footState.BodyDemandWeight = bodyWeight;
            }
        }
    }
}  // namespace Cbl::Anim
