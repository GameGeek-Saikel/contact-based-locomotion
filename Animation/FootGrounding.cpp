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

    /** @return 低通系数：半衰期 @p InHalfLife 下本 tick 追上的比例。 */
    [[nodiscard]] float SmoothAlpha(float InDeltaSeconds, float InHalfLife) noexcept
    {
        return 1.0F - std::exp(-Ln2 * std::max(0.0F, InDeltaSeconds) / std::max(0.001F, InHalfLife));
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
        /** 0 = 球部，1 = 跟部，2 = 脚底中点。 */
        std::array<FootPoint, 3> Points{};
        std::uint32_t PointCount{0U};
        bool HasSurface{false};
        /**
         * @brief 整只脚静止时需要的竖直位移：三个点里**最大**的那个。
         *
         * 脚是刚体：落到最低的那个“要求”上就会有个点插进更高的面。取最大值等价于
         * 让脚踩在它能踩到的最高支撑面上——趾尖悬在下一级踏面之外时，脚仍然由脚跟
         * 所在的平台支撑，根不会为了够趾尖而整脚下沉。
         */
        float RestShift{0.0F};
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
    };

    /**
     * @brief 脚底两个接触点在踝局部空间的偏移：球部与跟部各一个。
     *
     * @c FootDefinition 只有踝与球两根骨；宿主的 @c Heel 回退成踝，而 @c SoleOffset
     * 是按“趾/跟中点”标定的世界竖直偏移。把同一个偏移直接加到球/踝关节上会得到一高一低
     * 两个错误的点（实测各偏 4.4 cm），台阶上就会把整只脚抬起来。这里在绑定姿势（脚掌
     * 水平）里把两个点投到同一个鞋底平面，再转到踝局部空间；运行时随踝旋转，脚掌俯仰时
     * 接触点也跟着转。
     */
    struct SoleFrame
    {
        bool Valid{false};
        Vec3 ToeLocal{};
        Vec3 HeelLocal{};
    };

    [[nodiscard]] SoleFrame ComputeSoleFrame(const Skeleton& InSkeleton, const FootDefinition& InFoot) noexcept
    {
        SoleFrame frame{};
        if ((InFoot.Ankle < 0) || (InFoot.Toe < 0))
        {
            return frame;
        }
        const Transform ankleBind{InSkeleton.GetBindGlobal(InFoot.Ankle)};
        const Transform toeBind{InSkeleton.GetBindGlobal(InFoot.Toe)};
        const Transform heelBind{InSkeleton.GetBindGlobal(InFoot.Heel)};
        // 与 FootSolePoint 同一口径：绑定姿势里“趾/跟中点 + 鞋底偏移”就是鞋底平面。
        const float soleY{(0.5F * (toeBind.Translation.Y + heelBind.Translation.Y)) + InFoot.SoleOffset.Y};
        const Quat inverseAnkle{Inverse(ankleBind.Rotation)};
        frame.ToeLocal =
            Rotate(inverseAnkle, Vec3{toeBind.Translation.X, soleY, toeBind.Translation.Z} - ankleBind.Translation);
        frame.HeelLocal =
            Rotate(inverseAnkle, Vec3{heelBind.Translation.X, soleY, heelBind.Translation.Z} - ankleBind.Translation);
        frame.Valid = true;
        return frame;
    }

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

        Vec3 toeModel{FootSolePoint(InPose, InFoot)};
        Vec3 heelModel{toeModel};
        if (InFrame.Valid && (InFoot.Ankle >= 0) && (static_cast<std::size_t>(InFoot.Ankle) < InPose.Global.size()))
        {
            const Vec3 ankle{InPose.JointPosition(InFoot.Ankle)};
            const Quat ankleRotation{InPose.Global[static_cast<std::size_t>(InFoot.Ankle)].Rotation};
            toeModel = ankle + Rotate(ankleRotation, InFrame.ToeLocal);
            heelModel = ankle + Rotate(ankleRotation, InFrame.HeelLocal);
        }
        probe(toeModel, measure.Points[0U]);
        probe(heelModel, measure.Points[1U]);
        probe((toeModel + heelModel) * 0.5F, measure.Points[2U]);
        measure.PointCount = 3U;
        measure.SoleY = measure.Points[2U].WorldY;
        measure.SoleSurfaceY = measure.Points[2U].SurfaceY;
        measure.SoleNormal = measure.Points[2U].Normal;
        if (!measure.HasSurface)
        {
            return measure;
        }

        measure.RestShift = std::numeric_limits<float>::lowest();
        bool samePlane{true};
        const FootPoint* supportPoint{nullptr};
        for (std::uint32_t index{0U}; index < measure.PointCount; ++index)
        {
            const FootPoint& point{measure.Points[index]};
            if (!point.HasHit)
            {
                continue;
            }
            if (point.Shift > measure.RestShift)
            {
                measure.RestShift = point.Shift;
                supportPoint = &point;
            }
            if (Dot(point.Normal, measure.SoleNormal) < 0.98F)
            {
                samePlane = false;
            }
        }
        if (supportPoint != nullptr)
        {
            // 冻结平面锚在“决定静止位移”的那只探针真正踩到的支撑面上，而不是脚
            // 参考点 FootSolePoint 上：后者在脚掌俯仰时可能高出鞋底 7–8 cm。
            measure.SupportAnchor = supportPoint->Support;
            measure.SupportNormal = Normalize(supportPoint->Normal, UpAxis);
            measure.HasSupport = true;
        }
        else
        {
            measure.RestShift = measure.Points[2U].Shift;
        }
        // 同一平面只看**法线**：坡面上趾/跟的命中高度本来就差几厘米（12° 坡约 4 cm），
        // 把高度差也当判据会让脚掌永远不跟着坡面转，脚只能用趾尖点着坡。
        measure.SamePlane = samePlane;
        if (measure.SamePlane)
        {
            measure.PlaneNormal = measure.SoleNormal;
            measure.HasPlaneNormal = true;
        }
        else if (measure.Points[0U].HasHit && measure.Points[1U].HasHit)
        {
            // 跨坡面：用“趾与跟各自的支撑点”连成的线定脚掌朝向。两点高度差超过一级
            // 台阶时（踏步棱）不这么做：那是台阶，不是坡面接缝。
            const Vec3 toeWorld{ToWorld(toeModel, InPosition, InYaw)};
            const Vec3 heelWorld{ToWorld(heelModel, InPosition, InYaw)};
            const Vec3 toeSupport{toeWorld.X, measure.Points[0U].SurfaceY, toeWorld.Z};
            const Vec3 heelSupport{heelWorld.X, measure.Points[1U].SurfaceY, heelWorld.Z};
            const Vec3 line{toeSupport - heelSupport};
            const float span{std::sqrt((line.X * line.X) + (line.Z * line.Z))};
            if ((span > 0.05F) && (std::fabs(line.Y) < 0.30F))
            {
                const Vec3 forward{line *
                                   (1.0F / std::sqrt((line.X * line.X) + (line.Y * line.Y) + (line.Z * line.Z)))};
                const Vec3 normal{Normalize(UpAxis - (forward * Dot(forward, UpAxis)), UpAxis)};
                if (normal.Y > 0.30F)
                {
                    measure.PlaneNormal = normal;
                    measure.HasPlaneNormal = true;
                }
            }
        }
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
        const float capsuleDelta{InOutState.HasPositionSample ? positionDelta.Y : 0.0F};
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
                soleFrames[footIndex] = ComputeSoleFrame(InSkeleton, InSkeleton.Feet[footIndex]);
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

        // ===== 1. 逐脚探测；坡面先把脚掌转到支撑法线，再重测 =====
        std::array<FootMeasure, MaxFeet> measures{};
        std::array<std::uint32_t, MaxFeet> flags{};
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
            if (measure.HasSurface)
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

            // ===== 坡面脚掌朝向（必须在接触判定之前）=====
            // 静止位移是**按当前脚掌姿态**测的。坡面上脚掌不转，趾/跟到坡面的距离一正一负，
            // 32° 坡能虚报 ±8 cm；接触闩锁和根重基都会被这个假误差带偏。所以顺序是：
            // 先按支撑法线把脚掌转过去，再重测，最后才判接触。

            const bool bearing{footState.PreviousContact || slowFooting};
            float desiredPitch{0.0F};
            if (InConfig.AlignFeet && measure.HasSurface && measure.Points[2U].HasHit && measure.HasPlaneNormal &&
                (measure.PlaneNormal.Y < 0.995F))
            {
                const bool near{bearing || (measure.RestShift >= -InConfig.PitchContactRange)};
                if (near)
                {
                    desiredPitch = bearing ? InConfig.StanceAlignWeight : InConfig.SwingAlignWeight;
                }
            }
            const float pitchAlpha{bearing ? std::min(1.0F, alignAlpha * 6.0F) : alignAlpha};
            footState.PitchWeight += (desiredPitch - footState.PitchWeight) * pitchAlpha;
            if ((desiredPitch <= 0.0F) && (footState.PitchWeight < 0.005F))
            {
                footState.PitchWeight = 0.0F;
            }
            if (footState.PitchWeight > 0.005F)
            {
                const Vec3 normalModel{Rotate(FromAxisAngle(UpAxis, -InInput.Yaw), measure.PlaneNormal)};
                AlignFootToNormal(InOutPose,
                                  InSkeleton,
                                  foot,
                                  Normalize(normalModel, UpAxis),
                                  footState.PitchWeight,
                                  std::max(0.0F, InConfig.MaxAlignRadians));
                InOutPose.ComputeGlobals(InSkeleton);
                measure = measureFoot(InOutPose, footIndex);
                flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
            }

            // 接触闩锁（用脚掌转好之后的测量）：贴到支撑面就立即进入接触；离地要同时
            // 超过高度与保持时间才退出。台阶上胶囊中心一跳抬 0.18 m 时两只脚都在“悬空”，
            // 只靠几何会同时丢接触，根就不会跟着脚重基；迟滞让这几帧仍然按接触处理。
            // 静止跨级由 SlowSpeed 单独放行，不依赖闩锁。
            const bool lifting{footState.SoleModelRiseMps > std::max(0.0F, InConfig.ContactRiseLimitMps)};
            const bool resting{measure.HasSurface && (measure.RestShift >= -contactWindow) &&
                               (measure.RestShift <= std::max(0.0F, InConfig.EmbedTolerance))};
            if (resting)
            {
                footState.Contact = true;
                footState.ContactSeconds = 0.0F;
            }
            else if (footState.Contact)
            {
                footState.ContactSeconds += delta;
                if (!measure.HasSurface || lifting ||
                    (measure.RestShift < -std::max(0.0F, InConfig.ContactLoseWindow)) ||
                    (footState.ContactSeconds > std::max(0.0F, InConfig.ContactHoldSeconds)))
                {
                    footState.Contact = false;
                }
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
            if (measure.HasSurface && footState.HasPlane)
            {
                // 冻结平面给出的支撑误差；新测的更高表面（滑进立面）仍然生效。
                measure.RestShift = std::max(measure.RestShift, frozenLift(footState, measure));
            }

            footState.Phase = footState.Contact ? GroundingPhase::Stance : GroundingPhase::Swing;
            measures[footIndex] = measure;
        }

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
        const bool rootJump{InOutState.HasPositionSample && (capsuleDelta > rootJumpThreshold)};
        const float maxRootLower{std::max(0.0F, InConfig.MaxRootLower)};
        const float maxRootRise{std::max(0.0F, InConfig.MaxRootRise)};
        float rootTarget{0.0F};
        bool rootRebased{false};
        if (rootJump)
        {
            // 身体一帧**升**了一级（跨级 / 抬步）：这一跳整段吸进根，随后按 @c RootHalfLife 释放。
            // 向下的落差不需要吸收——身体已经按带外低通摊开了（见 DemoHostCharacter 的吸附）。
            rootTarget = std::clamp(InOutState.RootOffset - capsuleDelta, -maxRootLower, 0.0F);
            rootRebased = true;
        }
        // 两脚的支撑面是否在同一层（平地）：同一层时抬起来的那只只是换重心，不能拿它压根。
        float lowestSurface{std::numeric_limits<float>::max()};
        float highestSurface{std::numeric_limits<float>::lowest()};
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            if (measures[footIndex].HasSurface)
            {
                lowestSurface = std::min(lowestSurface, measures[footIndex].SoleSurfaceY);
                highestSurface = std::max(highestSurface, measures[footIndex].SoleSurfaceY);
            }
        }
        const bool sameGroundLevel{(footCount >= 2U) && ((highestSurface - lowestSurface) <= 0.03F)};
        // 同一层地面上的参与窗口：接触闩锁有 0.08 s 保持，刚离地的脚仍带"接触"标记，
        // 沿用 @c RootContactWindow（6 cm）会让每步起步都把根拽下去。1.5 cm 只覆盖真正的贴地。
        constexpr float SameLevelRootWindow{0.015F};

        // 根跟**最低的那只参与脚**：让最低脚够得着支撑面，高脚由逐脚 IK 抬起来。
        // 身体自己已经连续跟随地形（见 DemoHostCharacter 的带内直贴 / 带外低通），这里跟的
        // 只是"两只脚相对身体的残差"，量级是几厘米，不会再把骨盆拽出可见的抖动。
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            const FootMeasure& measure{measures[footIndex]};
            GroundingFootState& footState{InOutState.Feet[footIndex]};
            const bool stillFoot{slowFooting};
            // 身体高度已经连续跟随地形时（@c RootFollowFeet = false）不拿脚去拽根；
            // 站立（含静止跨级）仍然要让根去够最低的那只脚。
            if ((!stillFoot && !InConfig.RootFollowFeet) || !measure.HasSurface || !(footState.Contact || stillFoot))
            {
                continue;
            }
            // 同一层地面上的悬空脚不参与：它只是抬起来了，跟着它会把另一只支撑脚压进地面。
            if (!footState.Contact && sameGroundLevel && (measure.RestShift < -0.02F))
            {
                continue;
            }
            // 分层地面的窗口放到整级台阶：下面取的是**平均**，一整级的差被两只脚平分，不会
            // 出现"追最低脚"那种把高脚膝盖压折的结果。
            const float window{
                (capsuleSnap || stillFoot)
                    ? std::max(0.0F, InConfig.MaxRootLower)
                    : (sameGroundLevel ? SameLevelRootWindow : std::max(0.0F, InConfig.RootContactWindow))};
            if (measure.RestShift < -window)
            {
                continue;
            }
            const float need{std::clamp(measure.RestShift, -maxRootLower, maxRootRise)};
            // 分层地面（坡面 / 台阶）取**平均**而不是最低：取最低会把一整级的差全部压到高脚
            // 的膝盖上（实测抬脚 0.24 m、腿折到 0.48），取平均则两只脚各分担一半，膝盖自然。
            // 同一层地面仍取最低：那里"高"的那只只是抬起来了，压平均会把支撑脚埋进地面。
            rootTarget = std::min(rootTarget, need);
            rootRebased = rootRebased || (need < -InConfig.RootTolerance);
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
        if (!rootJump && !rootRebased && (footCount >= 2U))
        {
            float highestRest{std::numeric_limits<float>::lowest()};
            std::uint32_t supportedFeet{0U};
            bool allHovering{true};
            for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
            {
                const FootMeasure& measure{measures[footIndex]};
                if (!measure.HasSurface || !(std::fabs(InOutState.Feet[footIndex].SoleModelRiseMps) <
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
        if (!instantRoot)
        {
            const float rootAlpha{SmoothAlpha(delta, InConfig.RootHalfLife)};
            nextRoot = InOutState.RootOffset + ((rootTarget - InOutState.RootOffset) * rootAlpha);
            const float rateStep{std::max(0.0F, InConfig.RootRiseRateMps) * delta};
            nextRoot = std::clamp(nextRoot, InOutState.RootOffset - rateStep, InOutState.RootOffset + rateStep);
        }
        nextRoot = std::clamp(nextRoot, -maxRootLower, 0.0F);
        // 加速度限幅：换脚/接触闩锁切换时根目标是阶跃，只限速度会让根逐帧在 ±1.6 m/s
        // 之间翻（显示根两帧速度反号，加速度约 2×1.6/dt）。给速度本身加上限，根
        // 的换脚过渡变成连续加减速；胶囊跳级的瞬移路径不受限（那是同帧补偿）。
        {
            const float previousVelocity{InOutState.RootVelocity};
            const float desiredVelocity{(delta > 1.0e-5F) ? ((nextRoot - InOutState.RootOffset) / delta) : 0.0F};
            const float maxDeltaV{std::max(0.0F, InConfig.RootAccelerationMps2) * delta};
            const float clampedVelocity{
                instantRoot ? desiredVelocity
                            : std::clamp(desiredVelocity, previousVelocity - maxDeltaV, previousVelocity + maxDeltaV)};
            nextRoot = InOutState.RootOffset + (clampedVelocity * delta);
            nextRoot = std::clamp(nextRoot, -maxRootLower, 0.0F);
            // 同帧瞬移补偿是**位移**，不是速度：把它写进 RootVelocity 会让加速度限幅在随后几帧里
            // 继续按 -10 m/s 往下推（跨一级 0.18 m 台阶的等效速度），根直接撞到 -MaxRootLower，
            // 可见高度反而比身体先掉 0.12 m——这就是"先陷进楼梯再被弹出去"的另一半来源。
            InOutState.RootVelocity =
                instantRoot ? 0.0F : ((delta > 1.0e-5F) ? ((nextRoot - InOutState.RootOffset) / delta) : 0.0F);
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

        // ===== 3. 逐脚竖直修正 =====
        const float liftAlpha{SmoothAlpha(delta, InConfig.LiftHalfLife)};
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

            // 根重基之后脚的世界高度整体加上 nextRoot，支撑面不动。
            const float contactError{measure.RestShift - nextRoot};

            float targetLift{0.0F};
            if (measure.HasSurface)
            {
                // 贴地修正：整只脚落到自己的静止高度。抬脚没有死区（穿透就是穿模），
                // 落脚保留死区（几毫米悬空看不见，但逐帧追 UAL 的脚掌滚动会让膝盖一直抖）。
                if (contactError > std::max(0.0F, InConfig.PenetrationTolerance))
                {
                    targetLift = std::min(contactError, std::max(0.0F, InConfig.MaxFootLift));
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
                else if ((stance || slowFooting || (contactError >= -contactWindow)) &&
                         (-contactError > std::max(0.0F, InConfig.ContactTolerance)))
                {
                    targetLift = std::max(contactError, -std::max(0.0F, InConfig.MaxFootLower));
                    flags[footIndex] |= ToMask(GroundingFlag::Adjusted);
                }
            }

            // 摆动脚前方有台阶时提前抬脚：在脚跨过立面之前就抬到踏面，避免到支撑相
            // 才突然“抬腿上去”或一直插在台阶里。站立跨级（slowFooting）不走这条：
            // 静止的脚应当踩在踏面上，而不是按摆动净空悬空 3 cm。
            if (!stance && !slowFooting && InConfig.EnableSwingClearance)
            {
                const Vec3 soleWorld{ToWorld(FootSolePoint(InOutPose, foot), InInput.Position, InInput.Yaw)};
                const Vec3 aheadWorld{soleWorld.X + (moveDirection.X * InConfig.SwingLookahead),
                                      soleWorld.Y,
                                      soleWorld.Z + (moveDirection.Z * InConfig.SwingLookahead)};
                const SupportProbe ahead{
                    ProbeSupport(InInput.Probe, InInput.ProbeUserData, aheadWorld, probeUp, probeDown)};
                // 用脚**自己的支撑平面**预测前方高度：坡面上预测值就是坡面本身，
                // 不会因为“前方永远更高”而给摆动脚白加一截净空；只有真正的台阶才触发。
                float predictedY{soleWorld.Y};
                if (measure.Points[2U].HasHit && (measure.SoleNormal.Y > 0.3F))
                {
                    const float offset{Dot(measure.SoleNormal, soleWorld)};
                    predictedY =
                        (offset - (measure.SoleNormal.X * aheadWorld.X) - (measure.SoleNormal.Z * aheadWorld.Z)) /
                        measure.SoleNormal.Y;
                }
                const float rise{ahead.SurfaceY - predictedY};
                if (ahead.HasHit && (rise > InConfig.SwingMinRise))
                {
                    const float clearanceLift{std::min(ahead.SurfaceY + InConfig.SwingClearance - soleWorld.Y,
                                                       std::max(0.0F, InConfig.SwingMaxLift))};
                    if (clearanceLift > targetLift)
                    {
                        targetLift = clearanceLift;
                        flags[footIndex] |= ToMask(GroundingFlag::StepClearance);
                    }
                }
            }

            // 抬脚/落脚共用一个限速 + 低通：台阶修正不能瞬移，也不能慢慢沉下去。
            // 例外是胶囊与显示根本 tick 的瞬移：它们把整只脚一起搬走，脚要原地不动就
            // 必须同帧反向补偿，否则会先插进踏面/悬空，再由限速慢慢追回来。
            const float rateStep{std::max(0.0F, InConfig.MaxLiftRateMps) * delta};
            const float bodyDelta{capsuleDelta + (nextRoot - previousRoot)};
            float nextLift{0.0F};
            // 三种情形必须**同帧**反补，不能走限速：
            //   * 胶囊 / 显示根本 tick 把身体抬了一大段（跨级）——脚要原地不动；
            //   * 根吸收了跨级跳变——同样的道理，此时 bodyDelta 恰好抵消成 0，只看它会漏；
            //   * 支撑脚已经埋进踏面 >10 cm——那是玩家直接看到的穿模，限速 0.05 m/tick 要 3–4 帧
            //     才追回来，中途就是一个整脚插在踏步里（实测 -0.13 m）。
            // 支撑脚已经偏出 10 cm 以上（下坡时脚够不到支撑面、冲刺下坡时反过来插进踏面）：
            // 限速 3 m/s 要 3–4 帧才追回来，中途是可见的浮空 / 穿模（实测浮空 86 mm、
            // 冲刺穿模 155 mm）。这一档直接同帧对齐。
            const bool deepOff{stance && (std::fabs(targetLift) > 0.10F)};
            if (deepOff || (((bodyDelta > 0.02F) || rootJump) && (stance || rootJump || (targetLift <= 0.10F))))
            {
                nextLift = targetLift;
            }
            else
            {
                nextLift = footState.Lift + ((targetLift - footState.Lift) * liftAlpha);
                nextLift = std::clamp(nextLift, footState.Lift - rateStep, footState.Lift + rateStep);
            }
            if ((targetLift == 0.0F) && (std::fabs(nextLift) < 0.001F))
            {
                nextLift = 0.0F;
            }
            footState.Lift = nextLift;

            const float soleBeforeIk{FootSolePoint(InOutPose, foot).Y};
            Vec3 targetModel{FootSolePoint(InOutPose, foot)};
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
                if (!SolveTwoBoneIk(InOutPose, InSkeleton, foot, targetModel, ikConfig, &clamped))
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
                if (clampedFirst && post.HasSurface && (post.RestShift > skin + InConfig.PenetrationTolerance))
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
                        if (!SolveTwoBoneIk(InOutPose, InSkeleton, foot, targetModel, extraConfig, &extraClamped))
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

            const Vec3 finalSole{FootSolePoint(InOutPose, foot)};
            OutDebug.SoleWorld[footIndex] = ToWorld(finalSole, InInput.Position, InInput.Yaw);
            OutDebug.TargetWorld[footIndex] = ToWorld(targetModel, InInput.Position, InInput.Yaw);
            if (measure.HasSurface)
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
            OutDebug.HasSole[footIndex] = measure.Points[2U].HasHit;
            OutDebug.SolePenetration[footIndex] =
                measure.Points[2U].HasHit ? (measure.SoleSurfaceY - OutDebug.SoleWorld[footIndex].Y) : 0.0F;
            // 残差净空：0 = 正好落在支撑面 + skin；负 = 仍穿透（IK 被夹紧），正 = 悬空。
            const float applied{finalSole.Y - soleBeforeIk};
            OutDebug.Clearance[footIndex] = measure.HasSurface ? (applied + nextRoot - measure.RestShift) : 0.0F;
            OutDebug.RestShift[footIndex] = measure.RestShift;
            OutDebug.Applied[footIndex] = applied;
        }
    }
}  // namespace Cbl::Anim
