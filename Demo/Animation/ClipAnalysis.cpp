// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ClipAnalysis.cpp
 * @brief Studio contact analysis: clip sampling, contact windows, and ground velocity.
 *
 * The pipeline mirrors the CBL Parameter Studio analyzer step for step: it calibrates the sole
 * probes on the bind pose, samples the clip on local pose buffers, turns the probe heights into
 * stable contact runs on the authored source frame grid, and resolves one ground velocity from
 * the per-contact pins. Everything runs in the Studio frame (+X forward, +Y right, +Z up); the
 * glTF asset is evaluated in its own space and every point is mapped with the Studio rotation
 * S(g) = (g.z, g.x, g.y).
 */

#include <Demo/Animation/ClipAnalysis.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{
    namespace Asset = Cbl::Demo::Asset;
    namespace Math = Cbl::Demo::Math;

    // ===== Studio constants ===== //

    /** Maximum sole sample points per foot; kept equal to the Studio MAX_SOLE_POINTS. */
    constexpr std::uint32_t MaxSolePoints{8U};
    /** Vertices within this vertical band above the bind-pose sole belong to the sole surface. */
    constexpr double SoleBandM{0.015};
    /** Horizontal reach from the foot-to-toe segment a probe vertex may sit at. */
    constexpr double SoleReachM{0.16};
    /** Skin weight above which a vertex counts as driven by a bone. */
    constexpr double InfluenceThreshold{1.0e-4};
    /** Toe-tip slab depth behind the front-most sole point, metres. */
    constexpr double ToeTipBandM{0.02};
    /** The bridge only applies while the decision probe stays within this height above the floor. */
    constexpr double ContactHoverHeightM{0.01};
    /** Height band of a stable ground contact, metres. */
    constexpr double StableContactHeightM{0.02};
    /** Vertical motion between adjacent source frames that still counts as planted, metres. */
    constexpr double StableContactJitterM{0.004};
    /** Stable runs separated by at most this many source frames are one stance. */
    constexpr std::int32_t StableContactBridgeFrames{2};
    /** Deep penetration below this is swing geometry, not a support candidate, metres. */
    constexpr double StablePenetrationFloorM{-0.04};
    /** A rise above this after a below-ground frame starts the lift boundary, metres. */
    constexpr double StableLiftHeightM{0.002};
    /** A sharp drop that enters a loop-boundary stance, metres per source frame. */
    constexpr double StableTailDropM{-0.006};
    /** A below-floor frame descending by more than this is still the swing foot, metres. */
    constexpr double StableSwingDescentM{-0.001};
    /** Rise after a deep penetration that identifies a swing spike rather than a plant, metres. */
    constexpr double StableSwingReboundM{0.005};
    /** Depth below which a penetration may be a swing spike, metres. */
    constexpr double StableSwingDepthM{-0.008};
    /** Fast contact whose leading sole speed is below this share of its run is still landing. */
    constexpr double StableLandingSkidShare{0.5};
    /** Only contacts whose median sole speed reaches this are checked for a landing skid, m/s. */
    constexpr double StableFastContactMps{3.0};
    /** Largest time gap across the loop boundary that still counts as one wrapped stance, s. */
    constexpr double LoopBoundaryGapS{0.1};
    /** Slip distance above which a contact counts as sliding, metres (Studio default). */
    constexpr double SlipThresholdM{0.08};
    /** Points within this height band of the lowest point are grounded, metres. */
    constexpr double GroundBandM{0.012};
    /** Below this yaw rate the patch has no usable rotation estimate, rad/s. */
    constexpr double MinimumYawRate{1.0e-4};
    /** Frame velocity above this is a probe discontinuity, not a pin, m/s. */
    constexpr double MaximumPointSpeedMps{30.0};

    // ===== Double-precision pose math ===== //

    /** Studio-frame point or direction, metres. */
    struct Vec3d
    {
        double X{0.0};

        double Y{0.0};

        double Z{0.0};
    };

    /** Rotation with glTF component order (x, y, z, w). */
    struct Quatd
    {
        double X{0.0};

        double Y{0.0};

        double Z{0.0};

        double W{1.0};
    };

    /** Column-major 4x4 matrix, the same element order glTF and three.js use. */
    struct Mat4d
    {
        double M[16]{};
    };

    /** @return The identity transform. */
    [[nodiscard]] Mat4d IdentityMatrix() noexcept
    {
        Mat4d result{};
        result.M[0] = 1.0;
        result.M[5] = 1.0;
        result.M[10] = 1.0;
        result.M[15] = 1.0;
        return result;
    }

    /** @return The product @p InLeft * @p InRight. */
    [[nodiscard]] Mat4d Multiply(const Mat4d& InLeft, const Mat4d& InRight) noexcept
    {
        Mat4d result{};
        for (std::size_t column{0}; column < 4U; ++column)
        {
            for (std::size_t row{0}; row < 4U; ++row)
            {
                double sum{0.0};
                for (std::size_t k{0}; k < 4U; ++k)
                {
                    sum += InLeft.M[(k * 4U) + row] * InRight.M[(column * 4U) + k];
                }
                result.M[(column * 4U) + row] = sum;
            }
        }
        return result;
    }

    /** @return @p InPoint transformed as a position by @p InMatrix. */
    [[nodiscard]] Vec3d TransformPoint(const Mat4d& InMatrix, const Vec3d& InPoint) noexcept
    {
        return Vec3d{
            (InMatrix.M[0] * InPoint.X) + (InMatrix.M[4] * InPoint.Y) + (InMatrix.M[8] * InPoint.Z) + InMatrix.M[12],
            (InMatrix.M[1] * InPoint.X) + (InMatrix.M[5] * InPoint.Y) + (InMatrix.M[9] * InPoint.Z) + InMatrix.M[13],
            (InMatrix.M[2] * InPoint.X) + (InMatrix.M[6] * InPoint.Y) + (InMatrix.M[10] * InPoint.Z) + InMatrix.M[14]};
    }

    /** @return The translation of @p InMatrix. */
    [[nodiscard]] Vec3d TranslationOf(const Mat4d& InMatrix) noexcept
    {
        return Vec3d{InMatrix.M[12], InMatrix.M[13], InMatrix.M[14]};
    }

    /**
     * @brief Compose a translation, rotation, and scale matrix.
     *
     * The rotation is used as stored, exactly like three.js Matrix4.compose: a slightly non-unit
     * glTF quaternion therefore produces the same matrix in both implementations.
     */
    [[nodiscard]] Mat4d ComposeTrs(const Vec3d& InTranslation, const Quatd& InRotation, const Vec3d& InScale) noexcept
    {
        const double x{InRotation.X};
        const double y{InRotation.Y};
        const double z{InRotation.Z};
        const double w{InRotation.W};
        const double x2{x + x};
        const double y2{y + y};
        const double z2{z + z};
        const double xx{x * x2};
        const double xy{x * y2};
        const double xz{x * z2};
        const double yy{y * y2};
        const double yz{y * z2};
        const double zz{z * z2};
        const double wx{w * x2};
        const double wy{w * y2};
        const double wz{w * z2};

        Mat4d result{};
        result.M[0] = (1.0 - (yy + zz)) * InScale.X;
        result.M[1] = (xy + wz) * InScale.X;
        result.M[2] = (xz - wy) * InScale.X;
        result.M[4] = (xy - wz) * InScale.Y;
        result.M[5] = (1.0 - (xx + zz)) * InScale.Y;
        result.M[6] = (yz + wx) * InScale.Y;
        result.M[8] = (xz + wy) * InScale.Z;
        result.M[9] = (yz - wx) * InScale.Z;
        result.M[10] = (1.0 - (xx + yy)) * InScale.Z;
        result.M[12] = InTranslation.X;
        result.M[13] = InTranslation.Y;
        result.M[14] = InTranslation.Z;
        result.M[15] = 1.0;
        return result;
    }

    /**
     * @brief Spherical interpolation between two glTF quaternions.
     *
     * Mirrors three.js Quaternion.slerpFlat: the short arc is used, a small angle falls back to a
     * normalized lerp, and no extra normalization is applied to the slerp branch.
     */
    [[nodiscard]] Quatd Slerp(const Quatd& InFrom, const Quatd& InTo, double InAlpha) noexcept
    {
        Quatd from{InFrom};
        Quatd to{InTo};
        if ((from.X == to.X) && (from.Y == to.Y) && (from.Z == to.Z) && (from.W == to.W))
        {
            return from;
        }
        double dot{(from.X * to.X) + (from.Y * to.Y) + (from.Z * to.Z) + (from.W * to.W)};
        if (dot < 0.0)
        {
            to = Quatd{-to.X, -to.Y, -to.Z, -to.W};
            dot = -dot;
        }
        double start{1.0 - InAlpha};
        double end{InAlpha};
        if (dot < 0.9995)
        {
            const double theta{std::acos(dot)};
            const double sine{std::sin(theta)};
            start = std::sin(start * theta) / sine;
            end = std::sin(end * theta) / sine;
        }
        Quatd result{(from.X * start) + (to.X * end),
                     (from.Y * start) + (to.Y * end),
                     (from.Z * start) + (to.Z * end),
                     (from.W * start) + (to.W * end)};
        if (dot >= 0.9995)
        {
            const double length{std::sqrt((result.X * result.X) + (result.Y * result.Y) + (result.Z * result.Z) +
                                          (result.W * result.W))};
            if (length > 0.0)
            {
                result = Quatd{result.X / length, result.Y / length, result.Z / length, result.W / length};
            }
        }
        return result;
    }

    /**
     * @brief Invert an affine matrix.
     *
     * @param InMatrix Source matrix; its bottom row must be (0, 0, 0, 1).
     * @param OutInverse The inverse.
     * @return false when the linear part is singular; @p OutInverse is then left untouched.
     */
    [[nodiscard]] bool TryInvertAffine(const Mat4d& InMatrix, Mat4d& OutInverse) noexcept
    {
        const double a00{InMatrix.M[0]};
        const double a01{InMatrix.M[4]};
        const double a02{InMatrix.M[8]};
        const double a10{InMatrix.M[1]};
        const double a11{InMatrix.M[5]};
        const double a12{InMatrix.M[9]};
        const double a20{InMatrix.M[2]};
        const double a21{InMatrix.M[6]};
        const double a22{InMatrix.M[10]};
        const double determinant{(a00 * ((a11 * a22) - (a12 * a21))) - (a01 * ((a10 * a22) - (a12 * a20))) +
                                 (a02 * ((a10 * a21) - (a11 * a20)))};
        if (std::abs(determinant) < 1.0e-12)
        {
            return false;
        }
        const double inverseDeterminant{1.0 / determinant};
        const double b00{((a11 * a22) - (a12 * a21)) * inverseDeterminant};
        const double b01{((a02 * a21) - (a01 * a22)) * inverseDeterminant};
        const double b02{((a01 * a12) - (a02 * a11)) * inverseDeterminant};
        const double b10{((a12 * a20) - (a10 * a22)) * inverseDeterminant};
        const double b11{((a00 * a22) - (a02 * a20)) * inverseDeterminant};
        const double b12{((a02 * a10) - (a00 * a12)) * inverseDeterminant};
        const double b20{((a10 * a21) - (a11 * a20)) * inverseDeterminant};
        const double b21{((a01 * a20) - (a00 * a21)) * inverseDeterminant};
        const double b22{((a00 * a11) - (a01 * a10)) * inverseDeterminant};
        const double tx{InMatrix.M[12]};
        const double ty{InMatrix.M[13]};
        const double tz{InMatrix.M[14]};

        Mat4d result{};
        result.M[0] = b00;
        result.M[1] = b10;
        result.M[2] = b20;
        result.M[4] = b01;
        result.M[5] = b11;
        result.M[6] = b21;
        result.M[8] = b02;
        result.M[9] = b12;
        result.M[10] = b22;
        result.M[12] = -((b00 * tx) + (b01 * ty) + (b02 * tz));
        result.M[13] = -((b10 * tx) + (b11 * ty) + (b12 * tz));
        result.M[14] = -((b20 * tx) + (b21 * ty) + (b22 * tz));
        result.M[15] = 1.0;
        OutInverse = result;
        return true;
    }

    /** @return The Studio-frame point of a glTF point: S(g) = (g.z, g.x, g.y). */
    [[nodiscard]] Vec3d StudioPoint(const Vec3d& InGltf) noexcept
    {
        return Vec3d{InGltf.Z, InGltf.X, InGltf.Y};
    }

    // ===== Statistics ===== //

    /** @return The median of the finite values, or @p InFallback when none are finite. */
    [[nodiscard]] double Median(std::vector<double> InValues, double InFallback) noexcept
    {
        InValues.erase(
            std::remove_if(InValues.begin(), InValues.end(), [](double InValue) { return !std::isfinite(InValue); }),
            InValues.end());
        if (InValues.empty())
        {
            return InFallback;
        }
        std::sort(InValues.begin(), InValues.end());
        const std::size_t middle{InValues.size() / 2U};
        if ((InValues.size() % 2U) == 0U)
        {
            return (InValues[middle - 1U] + InValues[middle]) * 0.5;
        }
        return InValues[middle];
    }

    /** @return The percentile with linear interpolation; @p InFallback for an empty input. */
    [[nodiscard]] double Percentile(std::vector<double> InValues, double InQuantile, double InFallback) noexcept
    {
        InValues.erase(
            std::remove_if(InValues.begin(), InValues.end(), [](double InValue) { return !std::isfinite(InValue); }),
            InValues.end());
        if (InValues.empty() || !std::isfinite(InQuantile))
        {
            return InFallback;
        }
        const double clamped{std::min(100.0, std::max(0.0, InQuantile))};
        std::sort(InValues.begin(), InValues.end());
        if (InValues.size() == 1U)
        {
            return InValues[0];
        }
        const double position{(clamped / 100.0) * static_cast<double>(InValues.size() - 1U)};
        const std::size_t lower{static_cast<std::size_t>(std::floor(position))};
        const std::size_t upper{std::min(InValues.size() - 1U, lower + 1U)};
        const double fraction{position - std::floor(position)};
        return InValues[lower] + ((InValues[upper] - InValues[lower]) * fraction);
    }

    /** @return The median of the finite values, or @p InFallback when none are finite. */
    [[nodiscard]] double MedianOf(const std::vector<double>& InValues, double InFallback) noexcept
    {
        return Median(InValues, InFallback);
    }

    /** @return The arithmetic mean of the finite values, or @p InFallback when none are finite. */
    [[nodiscard]] double Mean(const std::vector<double>& InValues, double InFallback) noexcept
    {
        double sum{0.0};
        std::size_t count{0U};
        for (const double value : InValues)
        {
            if (!std::isfinite(value))
            {
                continue;
            }
            sum += value;
            ++count;
        }
        return (count > 0U) ? (sum / static_cast<double>(count)) : InFallback;
    }

    /** @return The Euclidean distance of the two horizontal components. */
    [[nodiscard]] double HorizontalDistance(double InX, double InY) noexcept
    {
        return std::hypot(InX, InY);
    }

    // ===== Clip evaluation ===== //

    /** Local pose buffers reused by every sample of one clip. */
    struct PoseState
    {
        std::vector<Asset::NodeTrs> Nodes{};

        std::vector<Mat4d> Globals{};

        std::vector<std::uint8_t> Resolved{};
    };

    /** One key interval of an animation channel. */
    struct KeyframeSpan
    {
        std::size_t Lower{0U};

        std::size_t Upper{0U};

        double Alpha{0.0};
    };

    /** @return The key interval of @p InTime; the first or the last key outside the range. */
    [[nodiscard]] KeyframeSpan FindKeyframe(const std::vector<float>& InTimes, double InTime) noexcept
    {
        KeyframeSpan span{};
        if (InTimes.empty())
        {
            return span;
        }
        if (InTime <= static_cast<double>(InTimes.front()))
        {
            return span;
        }
        if (InTime >= static_cast<double>(InTimes.back()))
        {
            span.Lower = InTimes.size() - 1U;
            span.Upper = span.Lower;
            return span;
        }
        std::size_t low{0U};
        std::size_t high{InTimes.size() - 1U};
        while ((high - low) > 1U)
        {
            const std::size_t middle{(low + high) / 2U};
            if (static_cast<double>(InTimes[middle]) <= InTime)
            {
                low = middle;
            }
            else
            {
                high = middle;
            }
        }
        span.Lower = low;
        span.Upper = high;
        const double duration{static_cast<double>(InTimes[high]) - static_cast<double>(InTimes[low])};
        span.Alpha = (duration > 0.0) ? ((InTime - static_cast<double>(InTimes[low])) / duration) : 0.0;
        return span;
    }

    /** @return Component @p InComponent of key @p InKey. */
    [[nodiscard]] double ComponentAt(const Asset::AnimationChannel& InChannel,
                                     std::size_t InKey,
                                     std::size_t InComponent) noexcept
    {
        return static_cast<double>(
            InChannel.Values[(InKey * static_cast<std::size_t>(InChannel.ComponentCount)) + InComponent]);
    }

    /** Apply one channel of the clip at @p InTime to @p OutTrs. */
    void ApplyChannel(const Asset::AnimationChannel& InChannel, double InTime, Asset::NodeTrs& OutTrs) noexcept
    {
        if ((InChannel.ComponentCount <= 0) || InChannel.Times.empty())
        {
            return;
        }
        const KeyframeSpan span{FindKeyframe(InChannel.Times, InTime)};
        switch (InChannel.Path)
        {
            case Asset::AnimationPath::Translation:
            case Asset::AnimationPath::Scale:
            {
                const double x{
                    ComponentAt(InChannel, span.Lower, 0U) +
                    ((ComponentAt(InChannel, span.Upper, 0U) - ComponentAt(InChannel, span.Lower, 0U)) * span.Alpha)};
                const double y{
                    ComponentAt(InChannel, span.Lower, 1U) +
                    ((ComponentAt(InChannel, span.Upper, 1U) - ComponentAt(InChannel, span.Lower, 1U)) * span.Alpha)};
                const double z{
                    ComponentAt(InChannel, span.Lower, 2U) +
                    ((ComponentAt(InChannel, span.Upper, 2U) - ComponentAt(InChannel, span.Lower, 2U)) * span.Alpha)};
                const Math::Vec3 value{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
                if (InChannel.Path == Asset::AnimationPath::Translation)
                {
                    OutTrs.Translation = value;
                }
                else
                {
                    OutTrs.Scale = value;
                }
                break;
            }
            case Asset::AnimationPath::Rotation:
            {
                const Quatd from{ComponentAt(InChannel, span.Lower, 0U),
                                 ComponentAt(InChannel, span.Lower, 1U),
                                 ComponentAt(InChannel, span.Lower, 2U),
                                 ComponentAt(InChannel, span.Lower, 3U)};
                const Quatd to{ComponentAt(InChannel, span.Upper, 0U),
                               ComponentAt(InChannel, span.Upper, 1U),
                               ComponentAt(InChannel, span.Upper, 2U),
                               ComponentAt(InChannel, span.Upper, 3U)};
                const Quatd value{Slerp(from, to, span.Alpha)};
                OutTrs.Rotation = Math::Quat{static_cast<float>(value.W),
                                             static_cast<float>(value.X),
                                             static_cast<float>(value.Y),
                                             static_cast<float>(value.Z)};
                break;
            }
        }
    }

    /** @return The global transform of @p InNode, resolving parents first. */
    [[nodiscard]] Mat4d ResolveGlobal(PoseState& InOutState,
                                      const Asset::GltfAsset& InAsset,
                                      std::int32_t InNode) noexcept
    {
        if ((InNode < 0) || (static_cast<std::size_t>(InNode) >= InOutState.Globals.size()))
        {
            return IdentityMatrix();
        }
        const std::size_t node{static_cast<std::size_t>(InNode)};
        if (InOutState.Resolved[node] != 0U)
        {
            return InOutState.Globals[node];
        }
        InOutState.Resolved[node] = 1U;
        const Asset::NodeTrs& local{InOutState.Nodes[node]};
        const Mat4d matrix{ComposeTrs(Vec3d{local.Translation.x, local.Translation.y, local.Translation.z},
                                      Quatd{local.Rotation.x, local.Rotation.y, local.Rotation.z, local.Rotation.w},
                                      Vec3d{local.Scale.x, local.Scale.y, local.Scale.z})};
        const std::size_t parentIndex{static_cast<std::size_t>(InAsset.NodeParents[node])};
        const Mat4d result{
            (InAsset.NodeParents[node] >= 0)
                ? Multiply(ResolveGlobal(InOutState, InAsset, static_cast<std::int32_t>(parentIndex)), matrix)
                : matrix};
        InOutState.Globals[node] = result;
        return result;
    }

    /** Evaluate the clip at @p InTime into the local and global pose buffers. */
    void EvaluatePose(const Asset::GltfAsset& InAsset,
                      const Asset::AnimationClip& InClip,
                      double InTime,
                      PoseState& InOutState) noexcept
    {
        InOutState.Nodes = InAsset.NodeTransforms;
        for (const Asset::AnimationChannel& channel : InClip.Channels)
        {
            if ((channel.TargetNode < 0) || (static_cast<std::size_t>(channel.TargetNode) >= InOutState.Nodes.size()))
            {
                continue;
            }
            ApplyChannel(channel, InTime, InOutState.Nodes[static_cast<std::size_t>(channel.TargetNode)]);
        }
        std::fill(InOutState.Resolved.begin(), InOutState.Resolved.end(), 0U);
        for (std::size_t node{0U}; node < InOutState.Nodes.size(); ++node)
        {
            (void)ResolveGlobal(InOutState, InAsset, static_cast<std::int32_t>(node));
        }
    }

    // ===== Bone resolution ===== //

    /** @return True for a character the Studio bone-name normalization removes. */
    [[nodiscard]] bool IsNameSeparator(char InChar) noexcept
    {
        switch (InChar)
        {
            case ' ':
            case '\t':
            case '\n':
            case '\r':
            case '\v':
            case '\f':
            case '_':
            case '.':
            case ':':
            case '|':
            case '/':
            case '-':
                return true;
            default:
                return false;
        }
    }

    /** Remove a leading prefix and, optionally, the separators behind it. */
    void StripBonePrefix(std::string& InOutName, const char* InPrefix, bool InStripSeparators) noexcept
    {
        const std::string prefix{InPrefix};
        if (InOutName.compare(0U, prefix.size(), prefix) != 0)
        {
            return;
        }
        InOutName.erase(0U, prefix.size());
        if (!InStripSeparators)
        {
            return;
        }
        while (!InOutName.empty() && IsNameSeparator(InOutName.front()))
        {
            InOutName.erase(0U, 1U);
        }
    }

    /**
     * @brief Normalize a bone name the way the Studio auto-map does.
     *
     * Lower case, without the common rig prefixes and without separators, so `mixamorig:LeftFoot`,
     * `LeftFoot`, and `left_foot` all normalize the same way.
     */
    [[nodiscard]] std::string NormalizeBoneName(std::string_view InName) noexcept
    {
        std::string text{};
        text.reserve(InName.size());
        for (const char character : InName)
        {
            text.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(character))));
        }
        StripBonePrefix(text, "mixamorig", true);
        if (text.rfind("bip01", 0U) == 0U)
        {
            StripBonePrefix(text, "bip01", true);
        }
        else
        {
            StripBonePrefix(text, "bip1", true);
        }
        if ((text.rfind("armature", 0U) == 0U) && (text.size() > 8U) && ((text[8U] == '|') || (text[8U] == '/')))
        {
            text.erase(0U, 9U);
        }
        std::string result{};
        result.reserve(text.size());
        for (const char character : text)
        {
            if (!IsNameSeparator(character))
            {
                result.push_back(character);
            }
        }
        return result;
    }

    /** Root bone aliases, in Studio match priority order. */
    constexpr std::array<const char*, 6> RootAliases{"root", "rootbone", "rootnode", "reference", "armature", "origin"};
    /** Left foot aliases, in Studio match priority order. */
    constexpr std::array<const char*, 9> LeftFootAliases{
        "leftfoot", "footleft", "footl", "lfoot", "leftankle", "ankleleft", "anklel", "lankle", "leftfootbone"};
    /** Right foot aliases, in Studio match priority order. */
    constexpr std::array<const char*, 9> RightFootAliases{
        "rightfoot", "footright", "footr", "rfoot", "rightankle", "ankleright", "ankler", "rankle", "rightfootbone"};
    /** Left toe aliases, in Studio match priority order. */
    constexpr std::array<const char*, 11> LeftToeAliases{"lefttoebase",
                                                         "toebaseleft",
                                                         "lefttoe",
                                                         "toeleft",
                                                         "toel",
                                                         "ltoe",
                                                         "leftball",
                                                         "ballleft",
                                                         "balll",
                                                         "lball",
                                                         "lefttoetip"};
    /** Right toe aliases, in Studio match priority order. */
    constexpr std::array<const char*, 11> RightToeAliases{"righttoebase",
                                                          "toebaseright",
                                                          "righttoe",
                                                          "toeright",
                                                          "toer",
                                                          "rtoe",
                                                          "rightball",
                                                          "ballright",
                                                          "ballr",
                                                          "rball",
                                                          "righttoetip"};

    /** @return The node whose normalized name equals an alias, in alias priority order. */
    [[nodiscard]] std::int32_t FindAliasedNode(const Asset::GltfAsset& InAsset,
                                               const char* const* InAliases,
                                               std::size_t InAliasCount) noexcept
    {
        for (std::size_t alias{0U}; alias < InAliasCount; ++alias)
        {
            for (std::size_t node{0U}; node < InAsset.NodeNames.size(); ++node)
            {
                if (NormalizeBoneName(InAsset.NodeNames[node]) == InAliases[alias])
                {
                    return static_cast<std::int32_t>(node);
                }
            }
        }
        return -1;
    }

    /** @return The skeleton slot of @p InNode, or -1 when the node is not a joint. */
    [[nodiscard]] std::int32_t FindJointSlot(const Asset::GltfAsset& InAsset, std::int32_t InNode) noexcept
    {
        for (std::size_t slot{0U}; slot < InAsset.Skin.JointNodes.size(); ++slot)
        {
            if (InAsset.Skin.JointNodes[slot] == InNode)
            {
                return static_cast<std::int32_t>(slot);
            }
        }
        return -1;
    }

    /** @return The inverse bind matrix of a joint slot; identity when the slot is unknown. */
    [[nodiscard]] Mat4d InverseBindOf(const Asset::GltfAsset& InAsset, std::int32_t InSlot) noexcept
    {
        if ((InSlot < 0) || (static_cast<std::size_t>(InSlot) >= InAsset.Skin.InverseBindMatrices.size()))
        {
            return IdentityMatrix();
        }
        const Math::Mat4& matrix{InAsset.Skin.InverseBindMatrices[static_cast<std::size_t>(InSlot)]};
        Mat4d result{};
        for (std::size_t column{0U}; column < 4U; ++column)
        {
            for (std::size_t row{0U}; row < 4U; ++row)
            {
                result.M[(column * 4U) + row] =
                    static_cast<double>(matrix[static_cast<glm::length_t>(column)][static_cast<glm::length_t>(row)]);
            }
        }
        return result;
    }

    // ===== Bind-pose sole selection ===== //

    /** One nonzero skin influence of a selected sole vertex. */
    struct SkinSlotWeight
    {
        std::uint32_t Slot{0U};

        float Weight{0.0F};
    };

    /** One sampled sole vertex: its bind position and its skin influences. */
    struct SoleEntry
    {
        Vec3d Local{};

        std::array<SkinSlotWeight, 4> Slots{};

        std::uint32_t SlotCount{0U};
    };

    /** A calibrated probe: a local point on one bone. */
    struct ProbeAnchor
    {
        std::int32_t Node{-1};

        Vec3d Local{};

        bool Valid{false};
    };

    /** The sole points and probes of one foot. */
    struct SoleSelection
    {
        std::vector<SoleEntry> Entries{};

        ProbeAnchor Heel{};

        ProbeAnchor Toe{};

        ProbeAnchor ToeTip{};

        std::uint32_t PointCount{0U};

        /** False when the bone-offset fallback backs the foot. */
        bool Skinned{false};

        std::int32_t FallbackReferenceNode{-1};

        std::int32_t FallbackToeNode{-1};
    };

    /** One candidate sole vertex collected in the bind pose. */
    struct SoleCandidate
    {
        std::uint32_t VertexIndex{0U};

        Vec3d Local{};

        double WorldX{0.0};

        double WorldY{0.0};

        double Height{0.0};

        double Forward{0.0};

        std::array<SkinSlotWeight, 4> Slots{};

        std::uint32_t SlotCount{0U};
    };

    /** @return True when a weight above the influence threshold drives the vertex by a target joint. */
    [[nodiscard]] bool IsInfluencedBy(const Asset::SkinnedVertex& InVertex,
                                      const std::vector<std::uint32_t>& InJoints) noexcept
    {
        for (std::size_t slot{0U}; slot < 4U; ++slot)
        {
            const float weight{InVertex.JointWeights[slot]};
            if (!(static_cast<double>(weight) > InfluenceThreshold))
            {
                continue;
            }
            const long joint{std::lround(InVertex.JointIndices[slot])};
            if (joint < 0L)
            {
                continue;
            }
            if (std::find(InJoints.begin(), InJoints.end(), static_cast<std::uint32_t>(joint)) != InJoints.end())
            {
                return true;
            }
        }
        return false;
    }

    /** Collect every nonzero skin influence of a vertex for the per-sample skinning. */
    void CollectSkinnedSlots(const Asset::SkinnedVertex& InVertex,
                             std::array<SkinSlotWeight, 4>& OutSlots,
                             std::uint32_t& OutCount) noexcept
    {
        OutCount = 0U;
        for (std::size_t slot{0U}; slot < 4U; ++slot)
        {
            const float weight{InVertex.JointWeights[slot]};
            if (weight == 0.0F)
            {
                continue;
            }
            const long joint{std::lround(InVertex.JointIndices[slot])};
            if (joint < 0L)
            {
                continue;
            }
            OutSlots[OutCount] = SkinSlotWeight{static_cast<std::uint32_t>(joint), weight};
            ++OutCount;
        }
    }

    /** @return A stable height order: lowest first, then lowest vertex index. */
    [[nodiscard]] bool CandidateLessByHeight(const SoleCandidate& InLeft, const SoleCandidate& InRight) noexcept
    {
        if (InLeft.Height != InRight.Height)
        {
            return InLeft.Height < InRight.Height;
        }
        return InLeft.VertexIndex < InRight.VertexIndex;
    }

    /** @return The bone-offset fallback selection of a foot without skinned sole vertices. */
    [[nodiscard]] SoleSelection MakeFallbackSelection(std::int32_t InFootNode, std::int32_t InToeNode) noexcept
    {
        SoleSelection selection{};
        selection.Heel = ProbeAnchor{InFootNode, Vec3d{}, false};
        selection.Toe = ProbeAnchor{InFootNode, Vec3d{}, false};
        selection.ToeTip = ProbeAnchor{InFootNode, Vec3d{}, false};
        selection.PointCount = 2U;
        selection.Skinned = false;
        selection.FallbackReferenceNode = InFootNode;
        selection.FallbackToeNode = (InToeNode >= 0) ? InToeNode : InFootNode;
        return selection;
    }

    /**
     * @brief Select the heel and toe probes and the supporting sole points of one foot.
     *
     * The bind pose recovers every joint world from its inverse bind matrix, so a skinned vertex
     * at the bind pose is simply its stored position. Vertices driven by the opposite foot or toe
     * are never candidates; vertices within reach of the foot-to-toe segment join the candidate set
     * even without a foot influence so the calibrated probes reach the visible sole.
     *
     * @param InAsset Source asset.
     * @param InFootNode Foot bone node.
     * @param InToeNode Toe bone node, or -1 when the rig has none.
     * @param InOtherFootNode Opposite foot bone node, or -1.
     * @param InOtherToeNode Opposite toe bone node, or -1.
     * @param InFootSlot Skeleton slot of the foot bone.
     * @param InToeSlot Skeleton slot of the toe bone, or -1.
     * @return The sole selection of the foot.
     */
    [[nodiscard]] SoleSelection SelectSkinnedSole(const Asset::GltfAsset& InAsset,
                                                  std::int32_t InFootNode,
                                                  std::int32_t InToeNode,
                                                  std::int32_t InOtherFootNode,
                                                  std::int32_t InOtherToeNode,
                                                  std::int32_t InFootSlot,
                                                  std::int32_t InToeSlot) noexcept
    {
        const std::int32_t otherFootSlot{FindJointSlot(InAsset, InOtherFootNode)};
        const std::int32_t otherToeSlot{FindJointSlot(InAsset, InOtherToeNode)};
        std::vector<std::uint32_t> targetJoints{};
        std::vector<std::uint32_t> otherJoints{};
        if (InFootSlot >= 0)
        {
            targetJoints.push_back(static_cast<std::uint32_t>(InFootSlot));
        }
        if ((InToeSlot >= 0) && (InToeSlot != InFootSlot))
        {
            targetJoints.push_back(static_cast<std::uint32_t>(InToeSlot));
        }
        for (const std::int32_t slot : {otherFootSlot, otherToeSlot})
        {
            if ((slot < 0) || (std::find(targetJoints.begin(), targetJoints.end(), static_cast<std::uint32_t>(slot)) !=
                               targetJoints.end()))
            {
                continue;
            }
            if (std::find(otherJoints.begin(), otherJoints.end(), static_cast<std::uint32_t>(slot)) ==
                otherJoints.end())
            {
                otherJoints.push_back(static_cast<std::uint32_t>(slot));
            }
        }
        if (targetJoints.empty() || (InFootSlot < 0))
        {
            return MakeFallbackSelection(InFootNode, InToeNode);
        }

        Mat4d footBind{IdentityMatrix()};
        (void)TryInvertAffine(InverseBindOf(InAsset, InFootSlot), footBind);
        Mat4d toeBind{IdentityMatrix()};
        if (InToeSlot >= 0)
        {
            (void)TryInvertAffine(InverseBindOf(InAsset, InToeSlot), toeBind);
        }
        const Vec3d footPosition{StudioPoint(TranslationOf(footBind))};
        const Vec3d toePosition{StudioPoint(TranslationOf(toeBind))};
        const double segmentDx{toePosition.X - footPosition.X};
        const double segmentDy{toePosition.Y - footPosition.Y};
        const double segmentLengthSq{(segmentDx * segmentDx) + (segmentDy * segmentDy)};

        std::vector<SoleCandidate> candidates{};
        candidates.reserve(InAsset.Vertices.size());
        for (std::size_t vertex{0U}; vertex < InAsset.Vertices.size(); ++vertex)
        {
            const Asset::SkinnedVertex& source{InAsset.Vertices[vertex]};
            if (!otherJoints.empty() && IsInfluencedBy(source, otherJoints))
            {
                continue;
            }
            const bool influenced{IsInfluencedBy(source, targetJoints)};
            const Vec3d local{static_cast<double>(source.Position.x),
                              static_cast<double>(source.Position.y),
                              static_cast<double>(source.Position.z)};
            const Vec3d world{StudioPoint(local)};
            if (!influenced)
            {
                double t{0.0};
                if (segmentLengthSq > 1.0e-12)
                {
                    t = ((world.X - footPosition.X) * segmentDx) + ((world.Y - footPosition.Y) * segmentDy);
                    t /= segmentLengthSq;
                    t = std::min(1.0, std::max(0.0, t));
                }
                const double closestX{footPosition.X + (t * segmentDx)};
                const double closestY{footPosition.Y + (t * segmentDy)};
                if (std::hypot(world.X - closestX, world.Y - closestY) > SoleReachM)
                {
                    continue;
                }
            }
            SoleCandidate candidate{};
            candidate.VertexIndex = static_cast<std::uint32_t>(vertex);
            candidate.Local = local;
            candidate.WorldX = world.X;
            candidate.WorldY = world.Y;
            candidate.Height = world.Z;
            CollectSkinnedSlots(source, candidate.Slots, candidate.SlotCount);
            candidates.push_back(candidate);
        }
        if (candidates.empty())
        {
            return MakeFallbackSelection(InFootNode, InToeNode);
        }
        double lowestBind{std::numeric_limits<double>::infinity()};
        for (const SoleCandidate& candidate : candidates)
        {
            lowestBind = std::min(lowestBind, candidate.Height);
        }
        std::vector<std::size_t> soleIndices{};
        soleIndices.reserve(candidates.size());
        for (std::size_t index{0U}; index < candidates.size(); ++index)
        {
            if (candidates[index].Height <= (lowestBind + SoleBandM))
            {
                soleIndices.push_back(index);
            }
        }
        if (soleIndices.empty())
        {
            return MakeFallbackSelection(InFootNode, InToeNode);
        }

        Vec3d forward{};
        if (InToeNode >= 0)
        {
            forward = Vec3d{toePosition.X - footPosition.X, toePosition.Y - footPosition.Y, 0.0};
        }
        if (((forward.X * forward.X) + (forward.Y * forward.Y)) < 1.0e-8)
        {
            double minX{std::numeric_limits<double>::infinity()};
            double maxX{-std::numeric_limits<double>::infinity()};
            double minY{std::numeric_limits<double>::infinity()};
            double maxY{-std::numeric_limits<double>::infinity()};
            for (const std::size_t index : soleIndices)
            {
                const SoleCandidate& candidate{candidates[index]};
                minX = std::min(minX, candidate.WorldX);
                maxX = std::max(maxX, candidate.WorldX);
                minY = std::min(minY, candidate.WorldY);
                maxY = std::max(maxY, candidate.WorldY);
            }
            const bool useX{(maxX - minX) >= (maxY - minY)};
            forward = Vec3d{useX ? 1.0 : 0.0, useX ? 0.0 : 1.0, 0.0};
        }
        const double forwardLength{std::sqrt((forward.X * forward.X) + (forward.Y * forward.Y))};
        if (!(forwardLength > 0.0))
        {
            forward = Vec3d{1.0, 0.0, 0.0};
        }
        else
        {
            forward.X /= forwardLength;
            forward.Y /= forwardLength;
        }

        double split{0.0};
        if (InToeNode >= 0)
        {
            split =
                (((toePosition.X - footPosition.X) * forward.X) + ((toePosition.Y - footPosition.Y) * forward.Y)) / 2.0;
        }
        else
        {
            double minForward{std::numeric_limits<double>::infinity()};
            double maxForward{-std::numeric_limits<double>::infinity()};
            for (const std::size_t index : soleIndices)
            {
                SoleCandidate& candidate{candidates[index]};
                candidate.Forward = ((candidate.WorldX - footPosition.X) * forward.X) +
                                    ((candidate.WorldY - footPosition.Y) * forward.Y);
                minForward = std::min(minForward, candidate.Forward);
                maxForward = std::max(maxForward, candidate.Forward);
            }
            split = (minForward + maxForward) / 2.0;
        }
        for (const std::size_t index : soleIndices)
        {
            SoleCandidate& candidate{candidates[index]};
            candidate.Forward =
                ((candidate.WorldX - footPosition.X) * forward.X) + ((candidate.WorldY - footPosition.Y) * forward.Y);
        }

        std::vector<std::size_t> rear{};
        std::vector<std::size_t> front{};
        for (const std::size_t index : soleIndices)
        {
            if (candidates[index].Forward <= split)
            {
                rear.push_back(index);
            }
            else
            {
                front.push_back(index);
            }
        }
        const auto lessByHeight = [&candidates](std::size_t InLeft, std::size_t InRight)
        { return CandidateLessByHeight(candidates[InLeft], candidates[InRight]); };
        std::sort(rear.begin(), rear.end(), lessByHeight);
        std::sort(front.begin(), front.end(), lessByHeight);

        const std::size_t maxPoints{std::max<std::size_t>(1U, MaxSolePoints)};
        SoleSelection selection{};
        selection.Entries.reserve(maxPoints);
        std::vector<std::uint32_t> seen{};
        const auto addEntry = [&](std::size_t InIndex)
        {
            if (selection.Entries.size() >= maxPoints)
            {
                return;
            }
            const SoleCandidate& candidate{candidates[InIndex]};
            if (std::find(seen.begin(), seen.end(), candidate.VertexIndex) != seen.end())
            {
                return;
            }
            seen.push_back(candidate.VertexIndex);
            selection.Entries.push_back(SoleEntry{candidate.Local, candidate.Slots, candidate.SlotCount});
        };
        if (!rear.empty())
        {
            addEntry(rear.front());
        }
        else if (!front.empty())
        {
            addEntry(front.front());
        }
        if (!front.empty())
        {
            addEntry(front.front());
        }
        else if (!rear.empty())
        {
            addEntry(rear.front());
        }
        std::vector<std::size_t> byHeight{soleIndices};
        std::sort(byHeight.begin(), byHeight.end(), lessByHeight);
        for (const std::size_t index : byHeight)
        {
            addEntry(index);
        }

        const std::size_t heelIndex{!rear.empty() ? rear.front() : soleIndices.front()};
        const std::size_t toeIndex{!front.empty() ? front.front() : soleIndices.front()};
        double maxForward{-std::numeric_limits<double>::infinity()};
        for (const std::size_t index : soleIndices)
        {
            maxForward = std::max(maxForward, candidates[index].Forward);
        }
        std::vector<std::size_t> tipBand{};
        for (const std::size_t index : soleIndices)
        {
            if (candidates[index].Forward >= (maxForward - ToeTipBandM))
            {
                tipBand.push_back(index);
            }
        }
        std::sort(tipBand.begin(), tipBand.end(), lessByHeight);
        const std::size_t tipIndex{!tipBand.empty() ? tipBand.front() : toeIndex};

        const Mat4d footInverseBind{InverseBindOf(InAsset, InFootSlot)};
        const std::int32_t toeAnchorSlot{(InToeSlot >= 0) ? InToeSlot : InFootSlot};
        const std::int32_t toeAnchorNode{(InToeNode >= 0) ? InToeNode : InFootNode};
        const Mat4d toeInverseBind{InverseBindOf(InAsset, toeAnchorSlot)};
        selection.Heel = ProbeAnchor{InFootNode, TransformPoint(footInverseBind, candidates[heelIndex].Local), true};
        selection.Toe = ProbeAnchor{toeAnchorNode, TransformPoint(toeInverseBind, candidates[toeIndex].Local), true};
        selection.ToeTip = ProbeAnchor{toeAnchorNode, TransformPoint(toeInverseBind, candidates[tipIndex].Local), true};
        selection.PointCount = static_cast<std::uint32_t>(selection.Entries.size());
        selection.Skinned = !selection.Entries.empty();
        selection.FallbackReferenceNode = InFootNode;
        selection.FallbackToeNode = (InToeNode >= 0) ? InToeNode : InFootNode;
        return selection;
    }

    // ===== Clip sampling ===== //

    /** One foot's per-sample series, packed like the Studio RawFootSamples. */
    struct FootSamples
    {
        /** Studio-frame sole points, sampleCount * pointCount * 3. */
        std::vector<float> SolePoints{};

        /** Sole points stored per sample; at least one. */
        std::uint32_t PointCount{0U};

        /** Studio-frame heel probe per sample, 3 floats each. */
        std::vector<float> HeelProbe{};

        /** Studio-frame forefoot probe per sample, 3 floats each. */
        std::vector<float> ToeProbe{};

        /** Studio-frame toe-tip probe per sample, 3 floats each. */
        std::vector<float> ToeTipProbe{};
    };

    /** Everything the sampler measured for one clip. */
    struct RawClip
    {
        std::vector<float> Times{};

        std::int32_t SampleCount{0};

        /** Studio-frame root position per sample, 3 floats each; the vertical part is zero. */
        std::vector<float> RootPosition{};

        FootSamples Feet[2]{};

        std::vector<float> KeyTimes{};

        double DurationS{0.0};

        double EffectiveRateHz{0.0};
    };

    /** @return The probe position of one anchor at one sample, in the Studio frame. */
    [[nodiscard]] Vec3d ProbePoint(const PoseState& InPose, const ProbeAnchor& InAnchor) noexcept
    {
        if ((InAnchor.Node < 0) || (static_cast<std::size_t>(InAnchor.Node) >= InPose.Globals.size()))
        {
            return Vec3d{};
        }
        return StudioPoint(TransformPoint(InPose.Globals[static_cast<std::size_t>(InAnchor.Node)], InAnchor.Local));
    }

    /** @return The Studio-frame world position of a node. */
    [[nodiscard]] Vec3d NodePosition(const PoseState& InPose, std::int32_t InNode) noexcept
    {
        if ((InNode < 0) || (static_cast<std::size_t>(InNode) >= InPose.Globals.size()))
        {
            return Vec3d{};
        }
        return StudioPoint(TranslationOf(InPose.Globals[static_cast<std::size_t>(InNode)]));
    }

    /**
     * @brief Sample the clip between zero and its duration.
     *
     * @param InAsset Source asset.
     * @param InClip Clip to sample.
     * @param InSelections Sole selections per foot.
     * @param InRootNode Root bone node.
     * @param InTimes Uniform sample times.
     * @param OutRaw Sampled series.
     */
    void SampleClip(const Asset::GltfAsset& InAsset,
                    const Asset::AnimationClip& InClip,
                    const SoleSelection InSelections[2],
                    std::int32_t InRootNode,
                    const std::vector<float>& InTimes,
                    RawClip& OutRaw) noexcept
    {
        const std::size_t sampleCount{InTimes.size()};
        const std::size_t jointCount{InAsset.Skin.JointNodes.size()};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            FootSamples& samples{OutRaw.Feet[foot]};
            const SoleSelection& selection{InSelections[foot]};
            samples.PointCount = std::max<std::uint32_t>(1U, selection.PointCount);
            const std::size_t pointCount{static_cast<std::size_t>(samples.PointCount)};
            samples.SolePoints.assign(sampleCount * pointCount * 3U, 0.0F);
            samples.HeelProbe.assign(sampleCount * 3U, 0.0F);
            samples.ToeProbe.assign(sampleCount * 3U, 0.0F);
            samples.ToeTipProbe.assign(sampleCount * 3U, 0.0F);
        }

        PoseState pose{};
        pose.Nodes.assign(InAsset.NodeTransforms.size(), Asset::NodeTrs{});
        pose.Globals.assign(InAsset.NodeTransforms.size(), Mat4d{});
        pose.Resolved.assign(InAsset.NodeTransforms.size(), 0U);
        std::vector<Mat4d> skinMatrices(jointCount);

        for (std::size_t sample{0U}; sample < sampleCount; ++sample)
        {
            EvaluatePose(InAsset, InClip, static_cast<double>(InTimes[sample]), pose);
            for (std::size_t slot{0U}; slot < jointCount; ++slot)
            {
                const std::int32_t jointNode{InAsset.Skin.JointNodes[slot]};
                const Mat4d global{((jointNode >= 0) && (static_cast<std::size_t>(jointNode) < pose.Globals.size()))
                                       ? pose.Globals[static_cast<std::size_t>(jointNode)]
                                       : IdentityMatrix()};
                skinMatrices[slot] = Multiply(global, InverseBindOf(InAsset, static_cast<std::int32_t>(slot)));
            }
            const Vec3d rootPosition{NodePosition(pose, InRootNode)};
            OutRaw.RootPosition[(sample * 3U) + 0U] = static_cast<float>(rootPosition.X);
            OutRaw.RootPosition[(sample * 3U) + 1U] = static_cast<float>(rootPosition.Y);
            OutRaw.RootPosition[(sample * 3U) + 2U] = 0.0F;

            for (std::uint32_t foot{0U}; foot < 2U; ++foot)
            {
                FootSamples& samples{OutRaw.Feet[foot]};
                const SoleSelection& selection{InSelections[foot]};
                const std::size_t pointCount{static_cast<std::size_t>(samples.PointCount)};
                if (selection.Skinned)
                {
                    for (std::size_t point{0U}; point < selection.Entries.size(); ++point)
                    {
                        const SoleEntry& entry{selection.Entries[point]};
                        Vec3d accumulated{};
                        for (std::uint32_t influence{0U}; influence < entry.SlotCount; ++influence)
                        {
                            const SkinSlotWeight& slotWeight{entry.Slots[influence]};
                            if (slotWeight.Slot >= skinMatrices.size())
                            {
                                continue;
                            }
                            const Vec3d transformed{TransformPoint(skinMatrices[slotWeight.Slot], entry.Local)};
                            const double weight{static_cast<double>(slotWeight.Weight)};
                            accumulated.X += transformed.X * weight;
                            accumulated.Y += transformed.Y * weight;
                            accumulated.Z += transformed.Z * weight;
                        }
                        const Vec3d world{StudioPoint(accumulated)};
                        const std::size_t base{((sample * pointCount) + point) * 3U};
                        samples.SolePoints[base + 0U] = static_cast<float>(world.X);
                        samples.SolePoints[base + 1U] = static_cast<float>(world.Y);
                        samples.SolePoints[base + 2U] = static_cast<float>(world.Z);
                    }
                }
                else
                {
                    const Vec3d reference{NodePosition(pose, selection.FallbackReferenceNode)};
                    const Vec3d toe{NodePosition(pose, selection.FallbackToeNode)};
                    const std::size_t base{sample * pointCount * 3U};
                    samples.SolePoints[base + 0U] = static_cast<float>(reference.X);
                    samples.SolePoints[base + 1U] = static_cast<float>(reference.Y);
                    samples.SolePoints[base + 2U] = static_cast<float>(reference.Z);
                    if (pointCount > 1U)
                    {
                        samples.SolePoints[base + 3U] = static_cast<float>(toe.X);
                        samples.SolePoints[base + 4U] = static_cast<float>(toe.Y);
                        samples.SolePoints[base + 5U] = static_cast<float>(toe.Z);
                    }
                }

                const Vec3d heel{ProbePoint(pose, selection.Heel)};
                const Vec3d toe{ProbePoint(pose, selection.Toe)};
                const Vec3d tip{ProbePoint(pose, selection.ToeTip)};
                const std::size_t probeBase{sample * 3U};
                samples.HeelProbe[probeBase + 0U] = static_cast<float>(heel.X);
                samples.HeelProbe[probeBase + 1U] = static_cast<float>(heel.Y);
                samples.HeelProbe[probeBase + 2U] = static_cast<float>(heel.Z);
                samples.ToeProbe[probeBase + 0U] = static_cast<float>(toe.X);
                samples.ToeProbe[probeBase + 1U] = static_cast<float>(toe.Y);
                samples.ToeProbe[probeBase + 2U] = static_cast<float>(toe.Z);
                samples.ToeTipProbe[probeBase + 0U] = static_cast<float>(tip.X);
                samples.ToeTipProbe[probeBase + 1U] = static_cast<float>(tip.Y);
                samples.ToeTipProbe[probeBase + 2U] = static_cast<float>(tip.Z);
            }
        }
    }

    // ===== Probe and contact series ===== //

    /** Heel and toe probe heights plus the lower probe's horizontal position. */
    struct ProbePair
    {
        double HeelY{0.0};

        double ToeY{0.0};

        double TipY{0.0};

        double MinY{0.0};

        double SkinMinY{0.0};

        double X{0.0};

        double Y{0.0};
    };

    /** @return The probe heights and the lower probe position of one sample. */
    [[nodiscard]] ProbePair ReadProbePair(const FootSamples& InFoot, std::int32_t InIndex) noexcept
    {
        const std::size_t base{static_cast<std::size_t>(InIndex) * 3U};
        const double heelY{static_cast<double>(InFoot.HeelProbe[base + 2U])};
        const double toeY{static_cast<double>(InFoot.ToeProbe[base + 2U])};
        const double tipY{static_cast<double>(InFoot.ToeTipProbe[base + 2U])};
        const double finiteHeel{std::isfinite(heelY) ? heelY : 0.0};
        const double finiteToe{std::isfinite(toeY) ? toeY : 0.0};
        const double finiteTip{std::isfinite(tipY) ? tipY : finiteToe};
        const double minAll{std::min(finiteHeel, std::min(finiteToe, finiteTip))};
        const bool useHeel{finiteHeel <= std::min(finiteToe, finiteTip)};
        const std::vector<float>& source{useHeel ? InFoot.HeelProbe : InFoot.ToeProbe};
        const std::size_t pointCount{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InFoot.PointCount))};
        double skinMinY{std::numeric_limits<double>::infinity()};
        for (std::size_t point{0U}; point < pointCount; ++point)
        {
            const double height{static_cast<double>(
                InFoot.SolePoints[(((static_cast<std::size_t>(InIndex) * pointCount) + point) * 3U) + 2U])};
            if (height < skinMinY)
            {
                skinMinY = height;
            }
        }
        ProbePair pair{};
        pair.HeelY = finiteHeel;
        pair.ToeY = finiteToe;
        pair.TipY = finiteTip;
        pair.MinY = minAll;
        pair.SkinMinY = std::isfinite(skinMinY) ? skinMinY : minAll;
        pair.X = static_cast<double>(source[base + 0U]);
        pair.Y = static_cast<double>(source[base + 1U]);
        return pair;
    }

    /** @return The sample index of a source frame, clamped into the sampled range. */
    [[nodiscard]] std::int32_t FrameToIndex(double InPosition, std::int32_t InSampleCount) noexcept
    {
        const double rounded{std::floor(InPosition + 0.5)};
        if (!(rounded > 0.0))
        {
            return 0;
        }
        if (rounded > static_cast<double>(InSampleCount - 1))
        {
            return InSampleCount - 1;
        }
        return static_cast<std::int32_t>(rounded);
    }

    /** @return The source frame interval of the clip, in seconds; false when the keys are sparse. */
    [[nodiscard]] bool InferSourceFrameSeconds(const std::vector<float>& InKeyTimes,
                                               double InSampleRateHz,
                                               double& OutFrameSeconds) noexcept
    {
        if (InKeyTimes.size() < 4U)
        {
            return false;
        }
        std::vector<double> buckets{};
        std::vector<std::vector<double>> samples{};
        std::size_t differences{0U};
        for (std::size_t index{1U}; index < InKeyTimes.size(); ++index)
        {
            const double delta{static_cast<double>(InKeyTimes[index]) - static_cast<double>(InKeyTimes[index - 1U])};
            if (!(delta > 1.0e-4) || (delta > 0.2))
            {
                continue;
            }
            const double bucket{std::round(delta * 1000.0) / 1000.0};
            const auto found{std::find(buckets.begin(), buckets.end(), bucket)};
            if (found == buckets.end())
            {
                buckets.push_back(bucket);
                samples.push_back(std::vector<double>{delta});
            }
            else
            {
                samples[static_cast<std::size_t>(found - buckets.begin())].push_back(delta);
            }
            ++differences;
        }
        std::size_t best{0U};
        double bestBucket{0.0};
        for (std::size_t index{0U}; index < samples.size(); ++index)
        {
            if (samples[index].size() > best)
            {
                best = samples[index].size();
                bestBucket = buckets[index];
            }
        }
        const double required{std::max(3.0, static_cast<double>(differences) * 0.4)};
        if (static_cast<double>(best) < required)
        {
            return false;
        }
        double frameSeconds{0.0};
        for (std::size_t index{0U}; index < buckets.size(); ++index)
        {
            if (buckets[index] == bestBucket)
            {
                frameSeconds = Median(samples[index], 0.0);
                break;
            }
        }
        const double minimum{1.0 / std::max(1.0, InSampleRateHz * 2.0)};
        if ((frameSeconds < minimum) || (frameSeconds > 0.1))
        {
            return false;
        }
        OutFrameSeconds = frameSeconds;
        return true;
    }

    /** @return The nearest authored source key time, or the quantized frame grid. */
    [[nodiscard]] double NearestSourceFrameTime(double InTime,
                                                const std::vector<float>& InKeyTimes,
                                                bool InHasFrameSeconds,
                                                double InFrameSeconds) noexcept
    {
        if (!InKeyTimes.empty())
        {
            double best{static_cast<double>(InKeyTimes.front())};
            double bestDistance{std::abs(best - InTime)};
            for (std::size_t index{1U}; index < InKeyTimes.size(); ++index)
            {
                const double value{static_cast<double>(InKeyTimes[index])};
                const double distance{std::abs(value - InTime)};
                if (distance < bestDistance)
                {
                    best = value;
                    bestDistance = distance;
                }
            }
            return best;
        }
        return InHasFrameSeconds ? (std::round(InTime / InFrameSeconds) * InFrameSeconds) : InTime;
    }

    /** One contact range in sample indices. */
    struct FootRange
    {
        std::uint8_t Foot{0U};

        std::int32_t StartIndex{0};

        std::int32_t EndIndex{0};
    };

    /** Inputs of the stable contact detector. */
    struct StableContactInput
    {
        const FootSamples* Feet{nullptr};

        const std::vector<float>* Heights[2]{nullptr, nullptr};

        const std::vector<float>* Times{nullptr};

        std::int32_t SampleCount{0};

        double DurationS{0.0};

        double EffectiveRateHz{0.0};

        bool HasFrameSeconds{false};

        double FrameSeconds{0.0};

        double Dt{0.0};

        double EnterHeights[2]{0.0, 0.0};

        bool BothMode{false};

        bool ClipLoop{false};
    };

    /**
     * @brief Trim swing penetration and lift rebound frames from one contact range.
     *
     * A fast foot can cross the floor before it plants; the plant starts on the rebound. The same
     * geometry appears at lift-off as a small rebound below the contact median.
     *
     * @param InHeights Contact decision height per source frame.
     * @param InStartFrame First stable frame.
     * @param InEndFrame Last stable frame.
     * @return The refined first and last frame.
     */
    [[nodiscard]] std::pair<std::int32_t, std::int32_t> RefineStableContactRange(const std::vector<double>& InHeights,
                                                                                 std::int32_t InStartFrame,
                                                                                 std::int32_t InEndFrame) noexcept
    {
        std::int32_t start{InStartFrame};
        std::int32_t end{InEndFrame};
        while (
            (start < end) && (InHeights[static_cast<std::size_t>(start)] < StableSwingDescentM) &&
            (InHeights[static_cast<std::size_t>(start) + 1U] < (InHeights[static_cast<std::size_t>(start)] - 0.0005)))
        {
            ++start;
        }
        while ((start < end) && (InHeights[static_cast<std::size_t>(start)] < StableSwingDepthM) &&
               ((InHeights[static_cast<std::size_t>(start) + 1U] - InHeights[static_cast<std::size_t>(start)]) >
                StableSwingReboundM))
        {
            ++start;
        }
        if (end > start)
        {
            std::vector<double> window{};
            window.assign(InHeights.begin() + start, InHeights.begin() + end + 1);
            const double contactMedian{Median(window, 0.0)};
            if ((InHeights[static_cast<std::size_t>(end)] > -StableLiftHeightM) &&
                (InHeights[static_cast<std::size_t>(end)] > (InHeights[static_cast<std::size_t>(end) - 1U] + 0.0005)) &&
                (InHeights[static_cast<std::size_t>(end)] < contactMedian))
            {
                --end;
            }
        }
        return std::pair<std::int32_t, std::int32_t>{start, end};
    }

    /**
     * @brief Trim a landing skid frame from the start of a fast contact.
     *
     * Height cannot tell a landing frame from a plant, but horizontal sole speed can: a planted
     * frame moves with the run's median travel while a landing frame lags behind it.
     *
     * @param InSpeeds Slowest sole-point travel per source frame, m/s.
     * @param InStartFrame First frame of the range.
     * @param InEndFrame Last frame of the range.
     * @return The trimmed first frame.
     */
    [[nodiscard]] std::int32_t TrimLandingSkid(const std::vector<double>& InSpeeds,
                                               std::int32_t InStartFrame,
                                               std::int32_t InEndFrame) noexcept
    {
        if ((InStartFrame <= 0) || ((InEndFrame - InStartFrame + 1) < 3))
        {
            return InStartFrame;
        }
        std::vector<double> speedsInRun{};
        for (std::int32_t frame{InStartFrame}; frame <= InEndFrame; ++frame)
        {
            speedsInRun.push_back(InSpeeds[static_cast<std::size_t>(frame)]);
        }
        const double medianSpeed{Median(speedsInRun, 0.0)};
        if (medianSpeed < StableFastContactMps)
        {
            return InStartFrame;
        }
        std::int32_t start{InStartFrame};
        while ((start + 1 < InEndFrame) &&
               (InSpeeds[static_cast<std::size_t>(start)] < (medianSpeed * StableLandingSkidShare)) &&
               (InSpeeds[static_cast<std::size_t>(start) + 1U] > InSpeeds[static_cast<std::size_t>(start)]))
        {
            ++start;
        }
        return start;
    }

    /**
     * @brief Detect support from the sole height at source frames.
     *
     * A planted foot has a small height change between adjacent keys; deep penetration is a swing
     * artifact, not a lower contact. The boundary moves to the frame nearest the stable run.
     *
     * @param InInput Detector inputs.
     * @return Contact ranges sorted by start index.
     */
    [[nodiscard]] std::vector<FootRange> DetectStableContacts(const StableContactInput& InInput) noexcept
    {
        std::vector<FootRange> ranges{};
        if (!(InInput.Dt > 0.0))
        {
            return ranges;
        }
        const double frameStep{InInput.HasFrameSeconds ? InInput.FrameSeconds : (1.0 / InInput.EffectiveRateHz)};
        const std::int32_t lastFrame{static_cast<std::int32_t>(std::floor((InInput.DurationS / frameStep) + 1.0e-6))};
        if (lastFrame < 1)
        {
            return ranges;
        }
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            const FootSamples& samples{InInput.Feet[foot]};
            const std::vector<float>& heights{*InInput.Heights[foot]};
            const std::int32_t pointCount{static_cast<std::int32_t>(std::max<std::uint32_t>(1U, samples.PointCount))};
            std::vector<double> frames{};
            std::vector<double> speeds{};
            frames.reserve(static_cast<std::size_t>(lastFrame) + 1U);
            speeds.reserve(static_cast<std::size_t>(lastFrame) + 1U);
            for (std::int32_t frame{0}; frame <= lastFrame; ++frame)
            {
                const double currentTime{static_cast<double>(frame) * frameStep};
                const double nextTime{static_cast<double>(frame + 1) * frameStep};
                const std::int32_t index{FrameToIndex(currentTime / InInput.Dt, InInput.SampleCount)};
                const std::int32_t next{FrameToIndex(nextTime / InInput.Dt, InInput.SampleCount)};
                frames.push_back(static_cast<double>(heights[static_cast<std::size_t>(index)]));
                const double seconds{static_cast<double>((*InInput.Times)[static_cast<std::size_t>(next)]) -
                                     static_cast<double>((*InInput.Times)[static_cast<std::size_t>(index)])};
                double smallest{std::numeric_limits<double>::infinity()};
                if ((frame < lastFrame) && (seconds > 1.0e-9))
                {
                    for (std::int32_t point{0}; point < pointCount; ++point)
                    {
                        const std::size_t base{(static_cast<std::size_t>(index) * static_cast<std::size_t>(pointCount) +
                                                static_cast<std::size_t>(point)) *
                                               3U};
                        const std::size_t after{(static_cast<std::size_t>(next) * static_cast<std::size_t>(pointCount) +
                                                 static_cast<std::size_t>(point)) *
                                                3U};
                        const double dx{static_cast<double>(samples.SolePoints[after]) -
                                        static_cast<double>(samples.SolePoints[base])};
                        const double dy{static_cast<double>(samples.SolePoints[after + 1U]) -
                                        static_cast<double>(samples.SolePoints[base + 1U])};
                        smallest = std::min(smallest, std::hypot(dx, dy));
                    }
                }
                speeds.push_back(std::isfinite(smallest) ? (smallest / seconds)
                                                         : std::numeric_limits<double>::infinity());
            }
            const double heightBand{InInput.BothMode ? InInput.EnterHeights[foot]
                                                     : std::max(InInput.EnterHeights[foot], StableContactHeightM)};
            std::vector<std::uint8_t> stable(frames.size(), 0U);
            for (std::size_t frame{0U}; frame < frames.size(); ++frame)
            {
                const double value{frames[frame]};
                const double previous{(frame == 0U) ? value : frames[frame - 1U]};
                const bool planted{(value <= heightBand) && (value >= StablePenetrationFloorM) &&
                                   ((frame == 0U) || (std::abs(value - previous) <= StableContactJitterM))};
                stable[frame] = planted ? 1U : 0U;
            }
            std::vector<std::pair<std::int32_t, std::int32_t>> runs{};
            std::int32_t runStart{-1};
            for (std::int32_t frame{0}; frame <= lastFrame; ++frame)
            {
                const bool planted{stable[static_cast<std::size_t>(frame)] == 1U};
                if (planted && (runStart < 0))
                {
                    runStart = frame;
                }
                if ((!planted || (frame == lastFrame)) && (runStart >= 0))
                {
                    runs.emplace_back(runStart, planted ? frame : (frame - 1));
                    runStart = -1;
                }
            }
            std::vector<std::pair<std::int32_t, std::int32_t>> merged{};
            for (const std::pair<std::int32_t, std::int32_t>& run : runs)
            {
                if (!merged.empty() && ((run.first - merged.back().second - 1) <= StableContactBridgeFrames))
                {
                    merged.back().second = run.second;
                }
                else
                {
                    merged.push_back(run);
                }
            }
            std::vector<std::pair<std::int32_t, std::int32_t>> kept{};
            for (const std::pair<std::int32_t, std::int32_t>& run : merged)
            {
                if ((run.second - run.first + 1) >= 2)
                {
                    kept.push_back(run);
                }
            }
            for (std::pair<std::int32_t, std::int32_t>& run : kept)
            {
                if ((run.first > 0) && (frames[static_cast<std::size_t>(run.first) - 1U] <= 0.0))
                {
                    --run.first;
                }
                while ((run.second + 1 < lastFrame + 1) && (frames[static_cast<std::size_t>(run.second) + 1U] <= 0.0) &&
                       (frames[static_cast<std::size_t>(run.second) + 1U] >= StablePenetrationFloorM))
                {
                    ++run.second;
                }
                if ((run.second > 0) && (frames[static_cast<std::size_t>(run.second)] > StableLiftHeightM) &&
                    (frames[static_cast<std::size_t>(run.second) - 1U] <= 0.001))
                {
                    --run.second;
                }
            }
            if (InInput.ClipLoop && !frames.empty())
            {
                const std::int32_t last{lastFrame};
                std::int32_t tailStart{-1};
                const std::int32_t lowest{std::max(1, last - 4)};
                for (std::int32_t frame{last}; frame >= lowest; --frame)
                {
                    if ((frames[static_cast<std::size_t>(frame)] <= heightBand) &&
                        ((frames[static_cast<std::size_t>(frame)] - frames[static_cast<std::size_t>(frame) - 1U]) <
                         StableTailDropM))
                    {
                        tailStart = frame;
                        break;
                    }
                }
                bool covered{false};
                for (const std::pair<std::int32_t, std::int32_t>& run : kept)
                {
                    if (run.second == last)
                    {
                        covered = true;
                        break;
                    }
                }
                double minimum{std::numeric_limits<double>::infinity()};
                if (tailStart >= 0)
                {
                    for (std::int32_t frame{tailStart}; frame <= last; ++frame)
                    {
                        minimum = std::min(minimum, frames[static_cast<std::size_t>(frame)]);
                    }
                }
                if ((tailStart >= 0) && ((last - tailStart + 1) >= 2) && !covered &&
                    (frames[static_cast<std::size_t>(last)] <= heightBand) && (minimum < 0.0))
                {
                    kept.emplace_back(tailStart, last);
                }
            }
            std::sort(kept.begin(),
                      kept.end(),
                      [](const std::pair<std::int32_t, std::int32_t>& InLeft,
                         const std::pair<std::int32_t, std::int32_t>& InRight)
                      { return InLeft.first < InRight.first; });
            std::vector<std::pair<std::int32_t, std::int32_t>> mergedKept{};
            for (const std::pair<std::int32_t, std::int32_t>& run : kept)
            {
                if (!mergedKept.empty() && (run.first <= (mergedKept.back().second + 1)))
                {
                    mergedKept.back().second = std::max(mergedKept.back().second, run.second);
                }
                else
                {
                    mergedKept.push_back(run);
                }
            }
            for (const std::pair<std::int32_t, std::int32_t>& run : mergedKept)
            {
                const std::pair<std::int32_t, std::int32_t> refined{
                    RefineStableContactRange(frames, run.first, run.second)};
                const std::int32_t startFrame{TrimLandingSkid(speeds, refined.first, refined.second)};
                const std::int32_t startIndex{
                    FrameToIndex((static_cast<double>(startFrame) * frameStep) / InInput.Dt, InInput.SampleCount)};
                const std::int32_t endIndex{
                    FrameToIndex((static_cast<double>(refined.second) * frameStep) / InInput.Dt, InInput.SampleCount)};
                if (endIndex >= startIndex)
                {
                    ranges.push_back(FootRange{static_cast<std::uint8_t>(foot), startIndex, endIndex});
                }
            }
        }
        std::stable_sort(ranges.begin(),
                         ranges.end(),
                         [](const FootRange& InLeft, const FootRange& InRight)
                         { return InLeft.StartIndex < InRight.StartIndex; });
        return ranges;
    }

    // ===== Rotation-aware foot motion ===== //

    /** Translation witness and yaw rate of one foot at one sample. */
    struct FootFrameMotion
    {
        double PivotX{0.0};

        double PivotY{0.0};

        double YawRate{0.0};

        bool Valid{false};
    };

    /**
     * @brief Motion of a packed sole point set at one sample.
     *
     * The per-point velocities are central differences over the sample grid; the translation and
     * yaw are the least-squares rigid velocity field over the points. A patch whose points span more
     * than the ground band in height is rolling: its lowest point is the contact and supplies the
     * pivot. A flatter patch is in contact everywhere and supplies its centroid translation.
     */
    [[nodiscard]] FootFrameMotion MeasurePackedPointMotion(const std::vector<float>& InPositions,
                                                           std::uint32_t InPointCount,
                                                           std::int32_t InIndex,
                                                           std::int32_t InSampleCount,
                                                           double InDt) noexcept
    {
        FootFrameMotion motion{};
        const std::size_t count{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InPointCount))};
        if ((InSampleCount < 2) || !(InDt > 0.0) || (InIndex < 0) || (InIndex >= InSampleCount))
        {
            return motion;
        }
        const std::int32_t beforeIndex{std::max(0, InIndex - 1)};
        const std::int32_t afterIndex{std::min(InSampleCount - 1, InIndex + 1)};
        const double span{static_cast<double>(afterIndex - beforeIndex) * InDt};
        if (!(span > 0.0))
        {
            return motion;
        }
        const std::size_t current{static_cast<std::size_t>(InIndex) * count * 3U};
        const std::size_t before{static_cast<std::size_t>(beforeIndex) * count * 3U};
        const std::size_t after{static_cast<std::size_t>(afterIndex) * count * 3U};
        double centerX{0.0};
        double centerY{0.0};
        double lowest{std::numeric_limits<double>::infinity()};
        std::size_t valid{0U};
        for (std::size_t point{0U}; point < count; ++point)
        {
            const std::size_t base{current + (point * 3U)};
            const double x{static_cast<double>(InPositions[base])};
            const double y{static_cast<double>(InPositions[base + 1U])};
            const double z{static_cast<double>(InPositions[base + 2U])};
            if (!std::isfinite(x) || !std::isfinite(y))
            {
                continue;
            }
            centerX += x;
            centerY += y;
            if (std::isfinite(z))
            {
                lowest = std::min(lowest, z);
            }
            ++valid;
        }
        if (valid == 0U)
        {
            return motion;
        }
        centerX /= static_cast<double>(valid);
        centerY /= static_cast<double>(valid);
        double highest{-std::numeric_limits<double>::infinity()};
        double translationX{0.0};
        double translationY{0.0};
        double cross{0.0};
        double variance{0.0};
        double lowestZ{std::numeric_limits<double>::infinity()};
        bool lowestFound{false};
        double lowestVx{0.0};
        double lowestVy{0.0};
        for (std::size_t point{0U}; point < count; ++point)
        {
            const std::size_t base{current + (point * 3U)};
            const std::size_t beforeBase{before + (point * 3U)};
            const std::size_t afterBase{after + (point * 3U)};
            const double x{static_cast<double>(InPositions[base])};
            const double y{static_cast<double>(InPositions[base + 1U])};
            const double z{static_cast<double>(InPositions[base + 2U])};
            const double x0{static_cast<double>(InPositions[beforeBase])};
            const double y0{static_cast<double>(InPositions[beforeBase + 1U])};
            const double x1{static_cast<double>(InPositions[afterBase])};
            const double y1{static_cast<double>(InPositions[afterBase + 1U])};
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(x0) || !std::isfinite(y0) ||
                !std::isfinite(x1) || !std::isfinite(y1))
            {
                continue;
            }
            const double vx{(x1 - x0) / span};
            const double vy{(y1 - y0) / span};
            const double rx{x - centerX};
            const double ry{y - centerY};
            translationX += vx;
            translationY += vy;
            cross += (rx * vy) - (ry * vx);
            variance += (rx * rx) + (ry * ry);
            if (std::isfinite(z))
            {
                highest = std::max(highest, z);
                if (z < lowestZ)
                {
                    lowestZ = z;
                    lowestVx = vx;
                    lowestVy = vy;
                    lowestFound = true;
                }
            }
        }
        const double fallbackX{translationX / static_cast<double>(std::max<std::uint32_t>(1U, InPointCount))};
        const double fallbackY{translationY / static_cast<double>(std::max<std::uint32_t>(1U, InPointCount))};
        motion.Valid = true;
        if (!std::isfinite(variance) || (variance <= 1.0e-12))
        {
            motion.PivotX = fallbackX;
            motion.PivotY = fallbackY;
            motion.YawRate = 0.0;
            return motion;
        }
        const double translationOutX{translationX / static_cast<double>(valid)};
        const double translationOutY{translationY / static_cast<double>(valid)};
        const double rawYawRate{(std::abs(cross / variance) > 1.0e-9) ? (cross / variance) : 0.0};
        const bool flat{std::isfinite(highest) && std::isfinite(lowest) && ((highest - lowest) <= GroundBandM)};
        motion.PivotX = (!flat && lowestFound) ? lowestVx : translationOutX;
        motion.PivotY = (!flat && lowestFound) ? lowestVy : translationOutY;
        motion.YawRate = (std::abs(rawYawRate) > MinimumYawRate) ? rawYawRate : 0.0;
        return motion;
    }

    /** Per-sample pivot velocity and yaw rate of one foot. */
    struct FootMotionSeries
    {
        /** Studio-frame pivot velocity, 2 floats per sample. */
        std::vector<float> PivotVelocity{};

        /** Yaw rate, 1 float per sample. */
        std::vector<float> YawRate{};

        bool Valid{false};
    };

    /** @return The per-sample rotation-aware motion series of one foot. */
    [[nodiscard]] FootMotionSeries MeasureSoleMotionSeries(const FootSamples& InFoot,
                                                           std::int32_t InSampleCount,
                                                           double InDt) noexcept
    {
        FootMotionSeries series{};
        series.PivotVelocity.assign(static_cast<std::size_t>(std::max(0, InSampleCount)) * 2U, 0.0F);
        series.YawRate.assign(static_cast<std::size_t>(std::max(0, InSampleCount)), 0.0F);
        if ((InSampleCount < 2) || !(InDt > 0.0))
        {
            return series;
        }
        std::uint32_t measured{0U};
        for (std::int32_t index{0}; index < InSampleCount; ++index)
        {
            const FootFrameMotion motion{
                MeasurePackedPointMotion(InFoot.SolePoints, InFoot.PointCount, index, InSampleCount, InDt)};
            if (!motion.Valid)
            {
                continue;
            }
            series.PivotVelocity[(static_cast<std::size_t>(index) * 2U) + 0U] = static_cast<float>(motion.PivotX);
            series.PivotVelocity[(static_cast<std::size_t>(index) * 2U) + 1U] = static_cast<float>(motion.PivotY);
            series.YawRate[static_cast<std::size_t>(index)] = static_cast<float>(motion.YawRate);
            ++measured;
        }
        series.Valid = measured > 0U;
        return series;
    }

    /** Robust constant velocity of one pivot series over a contact. */
    struct PivotFit
    {
        bool HasVelocity{false};

        double X{0.0};

        double Y{0.0};

        double Residual{0.0};
    };

    /**
     * @brief Fit one constant velocity to the pivot series over a contact range.
     *
     * Least median of squares: the candidate whose median residual is smallest is the dominant
     * phase; the median of its inliers is the ground velocity that keeps the planted point still.
     */
    [[nodiscard]] PivotFit FitPivotSeries(const FootMotionSeries& InSeries,
                                          const std::vector<std::int32_t>& InIndices,
                                          double InDt) noexcept
    {
        PivotFit fit{};
        if ((InIndices.size() < 2U) || !(InDt > 0.0))
        {
            return fit;
        }
        std::vector<std::pair<double, double>> velocities{};
        velocities.reserve(InIndices.size());
        for (const std::int32_t index : InIndices)
        {
            if (index < 0)
            {
                continue;
            }
            const std::size_t base{static_cast<std::size_t>(index) * 2U};
            if ((base + 1U) >= InSeries.PivotVelocity.size())
            {
                continue;
            }
            const double vx{static_cast<double>(InSeries.PivotVelocity[base])};
            const double vy{static_cast<double>(InSeries.PivotVelocity[base + 1U])};
            if (!std::isfinite(vx) || !std::isfinite(vy))
            {
                continue;
            }
            velocities.emplace_back(vx, vy);
        }
        if (velocities.size() < 2U)
        {
            return fit;
        }
        double bestX{velocities.front().first};
        double bestY{velocities.front().second};
        double bestMedian{std::numeric_limits<double>::infinity()};
        for (const std::pair<double, double>& candidate : velocities)
        {
            std::vector<double> residuals{};
            residuals.reserve(velocities.size());
            for (const std::pair<double, double>& velocity : velocities)
            {
                residuals.push_back(std::hypot(velocity.first - candidate.first, velocity.second - candidate.second));
            }
            const double score{Median(residuals, 0.0)};
            if (score < bestMedian)
            {
                bestMedian = score;
                bestX = candidate.first;
                bestY = candidate.second;
            }
        }
        const double band{std::max(0.05, bestMedian * 2.5)};
        std::vector<std::pair<double, double>> inliers{};
        for (const std::pair<double, double>& velocity : velocities)
        {
            if (std::hypot(velocity.first - bestX, velocity.second - bestY) <= band)
            {
                inliers.push_back(velocity);
            }
        }
        if (inliers.size() < 2U)
        {
            inliers = velocities;
        }
        std::vector<double> xs{};
        std::vector<double> ys{};
        xs.reserve(inliers.size());
        ys.reserve(inliers.size());
        for (const std::pair<double, double>& velocity : inliers)
        {
            xs.push_back(velocity.first);
            ys.push_back(velocity.second);
        }
        fit.X = Median(xs, 0.0);
        fit.Y = Median(ys, 0.0);
        std::vector<double> residuals{};
        for (const std::pair<double, double>& velocity : inliers)
        {
            residuals.push_back(std::hypot(velocity.first - fit.X, velocity.second - fit.Y));
        }
        fit.Residual = Median(residuals, bestMedian);
        fit.HasVelocity = true;
        return fit;
    }

    /** Robust constant velocity of one contact point over a contact interval. */
    struct PinnedEstimate
    {
        bool HasVelocity{false};

        double X{0.0};

        double Y{0.0};

        double Residual{0.0};
    };

    /** @return The robust constant velocity of per-frame point velocities. */
    [[nodiscard]] PinnedEstimate FitPinnedVelocities(
        const std::vector<std::pair<double, double>>& InVelocities) noexcept
    {
        PinnedEstimate estimate{};
        constexpr std::size_t minimumFrames{3U};
        if (InVelocities.size() < minimumFrames)
        {
            return estimate;
        }
        double bestX{InVelocities.front().first};
        double bestY{InVelocities.front().second};
        double bestMedian{std::numeric_limits<double>::infinity()};
        for (const std::pair<double, double>& candidate : InVelocities)
        {
            std::vector<double> residuals{};
            residuals.reserve(InVelocities.size());
            for (const std::pair<double, double>& velocity : InVelocities)
            {
                residuals.push_back(std::hypot(velocity.first - candidate.first, velocity.second - candidate.second));
            }
            const double score{Median(residuals, 0.0)};
            if (score < bestMedian)
            {
                bestMedian = score;
                bestX = candidate.first;
                bestY = candidate.second;
            }
        }
        if (!std::isfinite(bestMedian))
        {
            return estimate;
        }
        const double band{std::max(0.08 * 0.6, bestMedian * 2.0)};
        std::vector<std::pair<double, double>> inliers{};
        for (const std::pair<double, double>& velocity : InVelocities)
        {
            if (std::hypot(velocity.first - bestX, velocity.second - bestY) <= band)
            {
                inliers.push_back(velocity);
            }
        }
        if (inliers.size() < minimumFrames)
        {
            inliers = InVelocities;
        }
        std::vector<double> xs{};
        std::vector<double> ys{};
        for (const std::pair<double, double>& velocity : inliers)
        {
            xs.push_back(velocity.first);
            ys.push_back(velocity.second);
        }
        estimate.X = Median(xs, bestX);
        estimate.Y = Median(ys, bestY);
        std::vector<double> residuals{};
        for (const std::pair<double, double>& velocity : inliers)
        {
            residuals.push_back(std::hypot(velocity.first - estimate.X, velocity.second - estimate.Y));
        }
        estimate.Residual = Median(residuals, bestMedian);
        const double speed{std::hypot(estimate.X, estimate.Y)};
        if (!(speed > 1.0e-6))
        {
            return estimate;
        }
        const double limit{std::max(0.08, speed * 0.45)};
        if (estimate.Residual > limit)
        {
            return estimate;
        }
        estimate.HasVelocity = true;
        return estimate;
    }

    /** @return The pin of a probe position series over a contact. */
    [[nodiscard]] PinnedEstimate EstimatePinnedPointVelocity(const std::vector<float>& InPositions,
                                                             const std::vector<std::int32_t>& InIndices,
                                                             double InDt) noexcept
    {
        PinnedEstimate estimate{};
        if (!(InDt > 0.0) || (InIndices.size() < 2U))
        {
            return estimate;
        }
        std::vector<std::pair<double, double>> velocities{};
        for (std::size_t offset{1U}; offset < InIndices.size(); ++offset)
        {
            const std::int32_t current{InIndices[offset]};
            const std::int32_t previous{InIndices[offset - 1U]};
            if (current != (previous + 1))
            {
                continue;
            }
            const std::size_t base{static_cast<std::size_t>(current) * 3U};
            const std::size_t previousBase{static_cast<std::size_t>(previous) * 3U};
            if (((base + 1U) >= InPositions.size()) || ((previousBase + 1U) >= InPositions.size()))
            {
                continue;
            }
            const double dx{static_cast<double>(InPositions[base]) - static_cast<double>(InPositions[previousBase])};
            const double dy{static_cast<double>(InPositions[base + 1U]) -
                            static_cast<double>(InPositions[previousBase + 1U])};
            const double vx{dx / InDt};
            const double vy{dy / InDt};
            if (!std::isfinite(vx) || !std::isfinite(vy) || (std::hypot(vx, vy) > MaximumPointSpeedMps))
            {
                continue;
            }
            velocities.emplace_back(vx, vy);
        }
        return FitPinnedVelocities(velocities);
    }

    /** Per-sample motion of the grounded sole point over one contact. */
    struct SolePointMotion
    {
        PinnedEstimate Pin{};
    };

    /** @return The lowest sole point index of one sample; ties keep the first point. */
    [[nodiscard]] std::uint32_t LowestSolePoint(const FootSamples& InFoot, std::int32_t InIndex) noexcept
    {
        const std::size_t pointCount{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InFoot.PointCount))};
        const std::size_t base{static_cast<std::size_t>(InIndex) * pointCount * 3U};
        std::uint32_t lowest{0U};
        double lowestZ{std::numeric_limits<double>::infinity()};
        for (std::size_t point{0U}; point < pointCount; ++point)
        {
            const double z{static_cast<double>(InFoot.SolePoints[base + (point * 3U) + 2U])};
            if (std::isfinite(z) && (z < lowestZ))
            {
                lowestZ = z;
                lowest = static_cast<std::uint32_t>(point);
            }
        }
        return lowest;
    }

    /**
     * @brief Measure the grounded sole point's motion over one contact.
     *
     * The lowest skinned sole point is the material point touching the floor, so differencing that
     * same point inside each contiguous fragment gives the ground motion without a probe hand-off.
     */
    [[nodiscard]] SolePointMotion EstimateSolePointMotion(const FootSamples& InFoot,
                                                          const std::vector<std::int32_t>& InIndices,
                                                          double InDt) noexcept
    {
        SolePointMotion motion{};
        if (!(InDt > 0.0) || (InIndices.size() < 2U))
        {
            return motion;
        }
        const std::size_t pointCount{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InFoot.PointCount))};
        std::vector<std::pair<double, double>> usable{};
        std::size_t start{0U};
        while (start < InIndices.size())
        {
            std::size_t end{start};
            while (((end + 1U) < InIndices.size()) && (InIndices[end + 1U] == (InIndices[end] + 1)))
            {
                ++end;
            }
            for (std::size_t offset{start}; offset <= end; ++offset)
            {
                const std::int32_t index{InIndices[offset]};
                const std::size_t beforeOffset{(offset > start) ? (offset - 1U) : start};
                const std::int32_t before{InIndices[beforeOffset]};
                const std::int32_t after{InIndices[std::min(end, offset + 1U)]};
                const double span{static_cast<double>(after - before) * InDt};
                if (!(span > 0.0))
                {
                    continue;
                }
                const std::uint32_t point{LowestSolePoint(InFoot, index)};
                const std::size_t beforeBase{((static_cast<std::size_t>(before) * pointCount) + point) * 3U};
                const std::size_t afterBase{((static_cast<std::size_t>(after) * pointCount) + point) * 3U};
                const double vx{(static_cast<double>(InFoot.SolePoints[afterBase]) -
                                 static_cast<double>(InFoot.SolePoints[beforeBase])) /
                                span};
                const double vy{(static_cast<double>(InFoot.SolePoints[afterBase + 1U]) -
                                 static_cast<double>(InFoot.SolePoints[beforeBase + 1U])) /
                                span};
                if (!std::isfinite(vx) || !std::isfinite(vy) || (std::hypot(vx, vy) > MaximumPointSpeedMps))
                {
                    continue;
                }
                usable.emplace_back(vx, vy);
            }
            start = end + 1U;
        }
        motion.Pin = FitPinnedVelocities(usable);
        return motion;
    }

    /** @return The centroid velocity of one contact patch. */
    [[nodiscard]] PinnedEstimate EstimateContactPatchVelocity(const FootSamples& InFoot,
                                                              const FootRange& InRange,
                                                              double InDt) noexcept
    {
        PinnedEstimate estimate{};
        const std::size_t points{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InFoot.PointCount))};
        const std::int32_t start{std::max(0, InRange.StartIndex)};
        const std::int32_t end{std::max(start, InRange.EndIndex)};
        const double dt{(std::isfinite(InDt) && (InDt > 0.0)) ? InDt : 0.0};
        std::vector<double> times{};
        std::vector<double> xs{};
        std::vector<double> ys{};
        for (std::int32_t index{start}; index <= end; ++index)
        {
            const std::size_t base{static_cast<std::size_t>(index) * points * 3U};
            double sumX{0.0};
            double sumY{0.0};
            std::size_t count{0U};
            for (std::size_t point{0U}; point < points; ++point)
            {
                const double x{static_cast<double>(InFoot.SolePoints[base + (point * 3U)])};
                const double y{static_cast<double>(InFoot.SolePoints[base + (point * 3U) + 1U])};
                if (!std::isfinite(x) || !std::isfinite(y))
                {
                    continue;
                }
                sumX += x;
                sumY += y;
                ++count;
            }
            if (count == 0U)
            {
                continue;
            }
            times.push_back(static_cast<double>(index - start) * dt);
            xs.push_back(sumX / static_cast<double>(count));
            ys.push_back(sumY / static_cast<double>(count));
        }
        constexpr std::size_t patchMinimumFrames{3U};
        if ((xs.size() < patchMinimumFrames) || !(dt > 0.0))
        {
            return estimate;
        }
        const double meanT{Mean(times, 0.0)};
        const double meanX{Mean(xs, 0.0)};
        const double meanY{Mean(ys, 0.0)};
        double covarianceX{0.0};
        double covarianceY{0.0};
        double varianceT{0.0};
        for (std::size_t index{0U}; index < times.size(); ++index)
        {
            const double delta{times[index] - meanT};
            covarianceX += delta * (xs[index] - meanX);
            covarianceY += delta * (ys[index] - meanY);
            varianceT += delta * delta;
        }
        if (!(varianceT > 1.0e-12))
        {
            return estimate;
        }
        const double slopeX{covarianceX / varianceT};
        const double slopeY{covarianceY / varianceT};
        const double speed{std::hypot(slopeX, slopeY)};
        if (!(speed > 1.0e-6))
        {
            estimate.Residual = 0.0;
            return estimate;
        }
        std::vector<double> frameResiduals{};
        for (std::size_t index{1U}; index < times.size(); ++index)
        {
            const double frameX{(xs[index] - xs[index - 1U]) / dt};
            const double frameY{(ys[index] - ys[index - 1U]) / dt};
            frameResiduals.push_back(std::hypot(frameX - slopeX, frameY - slopeY));
        }
        estimate.Residual = Median(frameResiduals, 0.0);
        const double limit{std::max(0.12, speed * 0.5)};
        if (estimate.Residual > limit)
        {
            return estimate;
        }
        estimate.X = slopeX;
        estimate.Y = slopeY;
        estimate.HasVelocity = true;
        return estimate;
    }

    /** Slip measured for one contact range. */
    struct SlipResult
    {
        double DistanceM{0.0};

        double MaxSpeedMps{0.0};
    };

    /**
     * @brief Measure slip for one contact range from the sole sample points.
     *
     * A foot is slipping only when none of its sole points stays planted, so each frame contributes
     * the smallest residual travel over the points.
     *
     * @param InFoot Foot samples.
     * @param InRange Contact range.
     * @param InDt Sample interval, seconds.
     * @param InHasConstantGround True for a constant ground vector.
     * @param InGroundX Constant ground velocity X, m/s.
     * @param InGroundY Constant ground velocity Y, m/s.
     * @param InMovingGround Per-sample ground velocity, or null for a static ground.
     * @return The slip distance and the largest frame slip speed.
     */
    [[nodiscard]] SlipResult MeasureRangeSlip(const FootSamples& InFoot,
                                              const FootRange& InRange,
                                              double InDt,
                                              bool InHasConstantGround,
                                              double InGroundX,
                                              double InGroundY,
                                              const std::vector<float>* InMovingGround) noexcept
    {
        SlipResult result{};
        const std::size_t points{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InFoot.PointCount))};
        const std::int32_t length{std::max(0, InRange.EndIndex - InRange.StartIndex + 1)};
        const double step{(std::isfinite(InDt) && (InDt > 0.0)) ? InDt : 0.0};
        const double constantX{InHasConstantGround ? InGroundX : 0.0};
        const double constantY{InHasConstantGround ? InGroundY : 0.0};
        double distance{0.0};
        double maxSpeed{0.0};
        for (std::int32_t offset{1}; offset < length; ++offset)
        {
            const std::int32_t index{InRange.StartIndex + offset};
            const std::int32_t previous{index - 1};
            const double stepX{(InMovingGround != nullptr)
                                   ? static_cast<double>((*InMovingGround)[(static_cast<std::size_t>(index) * 2U)])
                                   : constantX};
            const double stepY{(InMovingGround != nullptr)
                                   ? static_cast<double>((*InMovingGround)[(static_cast<std::size_t>(index) * 2U) + 1U])
                                   : constantY};
            double smallest{std::numeric_limits<double>::infinity()};
            for (std::size_t point{0U}; point < points; ++point)
            {
                const std::size_t base{((static_cast<std::size_t>(index) * points) + point) * 3U};
                const std::size_t previousBase{((static_cast<std::size_t>(previous) * points) + point) * 3U};
                const double deltaX{(static_cast<double>(InFoot.SolePoints[base]) -
                                     static_cast<double>(InFoot.SolePoints[previousBase])) -
                                    (stepX * step)};
                const double deltaY{(static_cast<double>(InFoot.SolePoints[base + 1U]) -
                                     static_cast<double>(InFoot.SolePoints[previousBase + 1U])) -
                                    (stepY * step)};
                smallest = std::min(smallest, std::hypot(deltaX, deltaY));
            }
            if (!std::isfinite(smallest))
            {
                smallest = 0.0;
            }
            distance += smallest;
            const double speed{(step == 0.0) ? 0.0 : (smallest / step)};
            maxSpeed = std::max(maxSpeed, speed);
        }
        result.DistanceM = distance;
        result.MaxSpeedMps = maxSpeed;
        return result;
    }

    /** Studio-frame horizontal velocity per sample from a packed position series. */
    [[nodiscard]] std::vector<float> HorizontalVelocitySeries(const std::vector<float>& InPositions,
                                                              std::int32_t InSampleCount,
                                                              double InDt) noexcept
    {
        std::vector<float> velocity(static_cast<std::size_t>(std::max(0, InSampleCount)) * 3U, 0.0F);
        const double step{(std::isfinite(InDt) && (InDt > 0.0)) ? InDt : 0.0};
        for (std::int32_t index{0}; index < InSampleCount; ++index)
        {
            const std::int32_t before{std::max(0, index - 1)};
            const std::int32_t after{std::min(InSampleCount - 1, index + 1)};
            const double span{static_cast<double>(after - before) * step};
            if (!(span > 0.0))
            {
                continue;
            }
            const std::size_t beforeBase{static_cast<std::size_t>(before) * 3U};
            const std::size_t afterBase{static_cast<std::size_t>(after) * 3U};
            const std::size_t base{static_cast<std::size_t>(index) * 3U};
            velocity[base] = static_cast<float>(
                (static_cast<double>(InPositions[afterBase]) - static_cast<double>(InPositions[beforeBase])) / span);
            velocity[base + 1U] = static_cast<float>(
                (static_cast<double>(InPositions[afterBase + 1U]) - static_cast<double>(InPositions[beforeBase + 1U])) /
                span);
        }
        return velocity;
    }

    // ===== Virtual ground ===== //

    /** A ground velocity estimate with its candidate count and residual. */
    struct GroundEstimate
    {
        bool HasVelocity{false};

        double X{0.0};

        double Y{0.0};

        double Residual{0.0};

        std::uint32_t CandidateFrames{0U};
    };

    /**
     * @brief Estimate the world velocity of the virtual ground from the lower sole probe.
     *
     * The lower foot of each frame is the support candidate; the lowest 40% of those frames are
     * used, and the component-wise median is the ground velocity.
     */
    [[nodiscard]] GroundEstimate EstimateGroundVelocity(const std::vector<float> InPositions[2],
                                                        const std::vector<float> InHeights[2],
                                                        const std::vector<float> InVelocities[2],
                                                        std::int32_t InSampleCount,
                                                        double InSampleRateHz,
                                                        double InSupportHeightLimitM) noexcept
    {
        GroundEstimate estimate{};
        const std::size_t sampleCount{static_cast<std::size_t>(std::max(0, InSampleCount))};
        const std::size_t count{std::min({sampleCount,
                                          InPositions[0].size() / 3U,
                                          InPositions[1].size() / 3U,
                                          InHeights[0].size(),
                                          InHeights[1].size(),
                                          InVelocities[0].size() / 3U,
                                          InVelocities[1].size() / 3U})};
        if (count == 0U)
        {
            return estimate;
        }
        std::vector<double> candidateHeights{};
        std::vector<double> candidateX{};
        std::vector<double> candidateY{};
        for (std::size_t index{0U}; index < count; ++index)
        {
            const double leftHeight{static_cast<double>(InHeights[0][index])};
            const double rightHeight{static_cast<double>(InHeights[1][index])};
            if (!std::isfinite(leftHeight) || !std::isfinite(rightHeight))
            {
                continue;
            }
            const bool useLeft{leftHeight <= rightHeight};
            const double height{useLeft ? leftHeight : rightHeight};
            const std::vector<float>& velocity{useLeft ? InVelocities[0] : InVelocities[1]};
            const std::size_t base{index * 3U};
            const double vx{static_cast<double>(velocity[base])};
            const double vy{static_cast<double>(velocity[base + 1U])};
            if (!std::isfinite(vx) || !std::isfinite(vy))
            {
                continue;
            }
            candidateHeights.push_back(height);
            candidateX.push_back(vx);
            candidateY.push_back(vy);
        }
        if (candidateHeights.empty())
        {
            return estimate;
        }
        const double percentileLimit{Percentile(candidateHeights, 40.0, 0.0)};
        const double heightLimit{std::min(percentileLimit, InSupportHeightLimitM)};
        std::vector<double> supportX{};
        std::vector<double> supportY{};
        for (std::size_t index{0U}; index < candidateHeights.size(); ++index)
        {
            if (candidateHeights[index] > heightLimit)
            {
                continue;
            }
            supportX.push_back(candidateX[index]);
            supportY.push_back(candidateY[index]);
        }
        const double minimumCandidates{std::max(3.0, std::ceil(InSampleRateHz * 0.1))};
        if (static_cast<double>(supportX.size()) < minimumCandidates)
        {
            estimate.CandidateFrames = static_cast<std::uint32_t>(supportX.size());
            return estimate;
        }
        estimate.X = Median(supportX, 0.0);
        estimate.Y = Median(supportY, 0.0);
        std::vector<double> residuals{};
        residuals.reserve(supportX.size());
        for (std::size_t index{0U}; index < supportX.size(); ++index)
        {
            residuals.push_back(std::hypot(supportX[index] - estimate.X, supportY[index] - estimate.Y));
        }
        estimate.Residual = Median(residuals, 0.0);
        estimate.CandidateFrames = static_cast<std::uint32_t>(supportX.size());
        if (estimate.Residual > 0.35)
        {
            return estimate;
        }
        estimate.HasVelocity = true;
        return estimate;
    }

    /**
     * @brief Refine the virtual ground from every sole point inside a confirmed contact.
     *
     * A trimmed component-wise median over all contact-point velocities recovers the shared ground;
     * a residual above the speed-relative gate rejects the estimate.
     */
    [[nodiscard]] GroundEstimate RefineGroundVelocityWithSolePoints(const std::vector<float> InPointVelocities[2],
                                                                    const std::vector<std::uint8_t> InFlags[2],
                                                                    const std::uint32_t InPointCounts[2],
                                                                    std::int32_t InSampleCount) noexcept
    {
        GroundEstimate estimate{};
        constexpr std::uint32_t refineIterations{3U};
        constexpr std::size_t refineMinimumSamples{8U};
        const std::size_t count{static_cast<std::size_t>(std::max(0, InSampleCount))};
        if (count == 0U)
        {
            return estimate;
        }
        std::vector<double> allX{};
        std::vector<double> allY{};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            const std::vector<float>& velocity{InPointVelocities[foot]};
            const std::vector<std::uint8_t>& flags{InFlags[foot]};
            const std::size_t points{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InPointCounts[foot]))};
            const std::size_t frames{std::min({count, velocity.size() / 3U / points, flags.size()})};
            for (std::size_t index{0U}; index < frames; ++index)
            {
                if (flags[index] != 1U)
                {
                    continue;
                }
                for (std::size_t point{0U}; point < points; ++point)
                {
                    const std::size_t base{((index * points) + point) * 3U};
                    const double x{static_cast<double>(velocity[base])};
                    const double y{static_cast<double>(velocity[base + 1U])};
                    if (!std::isfinite(x) || !std::isfinite(y))
                    {
                        continue;
                    }
                    allX.push_back(x);
                    allY.push_back(y);
                }
            }
        }
        if (allX.size() < refineMinimumSamples)
        {
            return estimate;
        }
        double groundX{0.0};
        double groundY{0.0};
        std::vector<double> keptX{allX};
        std::vector<double> keptY{allY};
        for (std::uint32_t iteration{0U}; iteration < refineIterations; ++iteration)
        {
            groundX = Median(keptX, 0.0);
            groundY = Median(keptY, 0.0);
            const double band{std::max(0.25, std::hypot(groundX, groundY) * 0.25)};
            std::vector<double> nextX{};
            std::vector<double> nextY{};
            for (std::size_t index{0U}; index < allX.size(); ++index)
            {
                if (std::hypot(allX[index] - groundX, allY[index] - groundY) <= band)
                {
                    nextX.push_back(allX[index]);
                    nextY.push_back(allY[index]);
                }
            }
            if (nextX.size() < refineMinimumSamples)
            {
                break;
            }
            const double moved{std::hypot(Median(nextX, groundX) - groundX, Median(nextY, groundY) - groundY)};
            keptX = nextX;
            keptY = nextY;
            if (moved < 1.0e-4)
            {
                break;
            }
        }
        std::vector<double> residuals{};
        for (std::size_t index{0U}; index < keptX.size(); ++index)
        {
            residuals.push_back(std::hypot(keptX[index] - groundX, keptY[index] - groundY));
        }
        estimate.Residual = Median(residuals, 0.0);
        const double speed{std::hypot(groundX, groundY)};
        const double limit{std::max(0.6, speed * 0.15)};
        estimate.CandidateFrames = static_cast<std::uint32_t>(keptX.size());
        if (estimate.Residual > limit)
        {
            return estimate;
        }
        estimate.X = groundX;
        estimate.Y = groundY;
        estimate.HasVelocity = true;
        return estimate;
    }

    /** One contact pin offered to the shared-ground solve. */
    struct GroundPin
    {
        double X{0.0};

        double Y{0.0};

        double DurationS{0.0};

        double PathM{0.0};

        double ResidualMps{0.0};

        bool Stable{false};
    };

    /** Shared ground and the contacts that define it. */
    struct SharedGround
    {
        bool HasVelocity{false};

        double X{0.0};

        double Y{0.0};
    };

    /** @return The weighted mean velocity of the primary pin cluster. */
    [[nodiscard]] SharedGround SolveSharedGround(const std::vector<GroundPin>& InPins) noexcept
    {
        SharedGround solution{};
        const std::size_t count{InPins.size()};
        if (count == 0U)
        {
            return solution;
        }
        std::vector<std::size_t> parent(count, 0U);
        for (std::size_t index{0U}; index < count; ++index)
        {
            parent[index] = index;
        }
        const auto findRoot = [&parent](std::size_t InIndex)
        {
            std::size_t root{InIndex};
            while (parent[root] != root)
            {
                root = parent[root];
            }
            std::size_t index{InIndex};
            while (parent[index] != root)
            {
                const std::size_t next{parent[index]};
                parent[index] = root;
                index = next;
            }
            return root;
        };
        const auto unite = [&parent, &findRoot](std::size_t InLeft, std::size_t InRight)
        {
            const std::size_t left{findRoot(InLeft)};
            const std::size_t right{findRoot(InRight)};
            if (left != right)
            {
                parent[right] = left;
            }
        };
        std::vector<std::size_t> usable{};
        for (std::size_t index{0U}; index < count; ++index)
        {
            if (!std::isfinite(InPins[index].X) || !std::isfinite(InPins[index].Y))
            {
                continue;
            }
            usable.push_back(index);
        }
        if (usable.empty())
        {
            return solution;
        }
        for (std::size_t i{0U}; i < usable.size(); ++i)
        {
            for (std::size_t j{i + 1U}; j < usable.size(); ++j)
            {
                const GroundPin& left{InPins[usable[i]]};
                const GroundPin& right{InPins[usable[j]]};
                const double duration{std::max(1.0e-3, std::min(left.DurationS, right.DurationS))};
                const double separation{std::hypot(left.X - right.X, left.Y - right.Y)};
                if ((separation * duration) <= std::max(1.0e-6, 0.02))
                {
                    unite(usable[i], usable[j]);
                }
            }
        }
        std::vector<std::size_t> roots{};
        std::vector<std::vector<std::size_t>> clusters{};
        for (const std::size_t index : usable)
        {
            const std::size_t root{findRoot(index)};
            const auto found{std::find(roots.begin(), roots.end(), root)};
            if (found == roots.end())
            {
                roots.push_back(root);
                clusters.push_back(std::vector<std::size_t>{index});
            }
            else
            {
                clusters[static_cast<std::size_t>(found - roots.begin())].push_back(index);
            }
        }
        std::vector<std::size_t> best{};
        double bestScore{-std::numeric_limits<double>::infinity()};
        for (const std::vector<std::size_t>& members : clusters)
        {
            double score{0.0};
            for (const std::size_t index : members)
            {
                const GroundPin& pin{InPins[index]};
                const double speed{std::hypot(pin.X, pin.Y)};
                const double cleanliness{1.0 / (std::max(0.0, pin.ResidualMps) + (0.08 * 0.25))};
                const double reach{std::max(pin.PathM, speed * std::max(0.0, pin.DurationS) * 0.25)};
                score += reach * cleanliness * (pin.Stable ? 1.05 : 1.0);
            }
            if (score > bestScore)
            {
                bestScore = score;
                best = members;
            }
        }
        double sumX{0.0};
        double sumY{0.0};
        double weight{0.0};
        for (const std::size_t index : best)
        {
            const GroundPin& pin{InPins[index]};
            const double pinWeight{std::max(1.0e-6, pin.DurationS) * (pin.Stable ? 1.2 : 0.8)};
            sumX += pin.X * pinWeight;
            sumY += pin.Y * pinWeight;
            weight += pinWeight;
        }
        if (!(weight > 0.0))
        {
            return solution;
        }
        solution.X = sumX / weight;
        solution.Y = sumY / weight;
        solution.HasVelocity = true;
        return solution;
    }

    /**
     * @brief Per-sample ground velocity of a one-shot in-place clip.
     *
     * A one-shot is a sequence of plants, so each loaded foot contributes the velocity that would
     * keep its pivot still; both feet are averaged in double support and flight holds the speed the
     * body left with.
     */
    [[nodiscard]] bool BuildOneShotGround(const FootMotionSeries InMotion[2],
                                          const std::vector<std::uint8_t> InFlags[2],
                                          std::int32_t InSampleCount,
                                          std::vector<float>& OutGround) noexcept
    {
        const std::size_t sampleCount{static_cast<std::size_t>(std::max(0, InSampleCount))};
        OutGround.assign(sampleCount * 2U, 0.0F);
        std::vector<std::uint8_t> known(sampleCount, 0U);
        std::uint32_t measured{0U};
        std::int32_t firstKnown{-1};
        for (std::size_t index{0U}; index < sampleCount; ++index)
        {
            double sumX{0.0};
            double sumY{0.0};
            std::uint32_t loaded{0U};
            for (std::uint32_t foot{0U}; foot < 2U; ++foot)
            {
                if (InFlags[foot].size() <= index || InFlags[foot][index] != 1U)
                {
                    continue;
                }
                if (!InMotion[foot].Valid || (InMotion[foot].PivotVelocity.size() <= (index * 2U + 1U)))
                {
                    continue;
                }
                const double vx{static_cast<double>(InMotion[foot].PivotVelocity[index * 2U])};
                const double vy{static_cast<double>(InMotion[foot].PivotVelocity[(index * 2U) + 1U])};
                if (!std::isfinite(vx) || !std::isfinite(vy))
                {
                    continue;
                }
                sumX += vx;
                sumY += vy;
                ++loaded;
            }
            if (loaded == 0U)
            {
                continue;
            }
            OutGround[index * 2U] = static_cast<float>(sumX / static_cast<double>(loaded));
            OutGround[(index * 2U) + 1U] = static_cast<float>(sumY / static_cast<double>(loaded));
            known[index] = 1U;
            ++measured;
            if (firstKnown < 0)
            {
                firstKnown = static_cast<std::int32_t>(index);
            }
        }
        if (measured == 0U)
        {
            return false;
        }
        std::int32_t last{-1};
        for (std::size_t index{0U}; index < sampleCount; ++index)
        {
            if (known[index] == 1U)
            {
                last = static_cast<std::int32_t>(index);
                continue;
            }
            const std::size_t source{static_cast<std::size_t>((last >= 0) ? last : firstKnown)};
            OutGround[index * 2U] = OutGround[source * 2U];
            OutGround[(index * 2U) + 1U] = OutGround[(source * 2U) + 1U];
        }
        return true;
    }

    /** One contact range with its pin, in clip time and sample indices. */
    struct ContactRecord
    {
        std::uint8_t Foot{0U};

        double StartTime{0.0};

        double EndTime{0.0};

        double DurationS{0.0};

        std::int32_t StartIndex{0};

        std::int32_t EndIndex{0};

        bool HasPin{false};

        double PinX{0.0};

        double PinY{0.0};

        double PinResidual{0.0};

        bool Stable{true};

        bool WrapGroup{false};

        bool WrapContinuation{false};
    };

    /** One logical stance: a normal contact, or the two fragments a loop seam splits. */
    struct LogicalStance
    {
        /** Fragment that carries the real touchdown and the contact row. */
        const ContactRecord* Anchor{nullptr};

        /** All fragments, anchor first. */
        std::vector<const ContactRecord*> Fragments{};
    };

    /**
     * @brief Group the raw contacts into logical stances.
     *
     * The analysis marks one wrap head and one wrap tail per foot; the studio pairs them into one
     * stance whose anchor is the tail, so a wrapped stance supplies one pin and one duration.
     */
    [[nodiscard]] std::vector<LogicalStance> BuildLogicalStances(const std::vector<ContactRecord>& InContacts)
    {
        std::vector<LogicalStance> result{};
        result.reserve(InContacts.size());
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            const ContactRecord* head{nullptr};
            const ContactRecord* tail{nullptr};
            for (const ContactRecord& contact : InContacts)
            {
                if (contact.Foot != foot)
                {
                    continue;
                }
                if (!contact.WrapGroup)
                {
                    LogicalStance stance{};
                    stance.Anchor = &contact;
                    stance.Fragments.push_back(&contact);
                    result.push_back(std::move(stance));
                    continue;
                }
                if (contact.WrapContinuation)
                {
                    head = &contact;
                }
                else
                {
                    tail = &contact;
                }
            }
            if ((head != nullptr) && (tail != nullptr))
            {
                LogicalStance stance{};
                stance.Anchor = tail;
                stance.Fragments.push_back(tail);
                stance.Fragments.push_back(head);
                result.push_back(std::move(stance));
            }
            else if (head != nullptr)
            {
                LogicalStance stance{};
                stance.Anchor = head;
                stance.Fragments.push_back(head);
                result.push_back(std::move(stance));
            }
            else if (tail != nullptr)
            {
                LogicalStance stance{};
                stance.Anchor = tail;
                stance.Fragments.push_back(tail);
                result.push_back(std::move(stance));
            }
        }
        return result;
    }

    /** @return The three-sample median with clamped ends. */
    [[nodiscard]] double MedianThree(double InA, double InB, double InC) noexcept
    {
        return std::max(std::min(InA, InB), std::min(std::max(InA, InB), InC));
    }

    /** @return The middle of five values; non-finite values count as zero. */
    [[nodiscard]] double MedianFive(double InA, double InB, double InC, double InD, double InE)
    {
        std::array<double, 5> values{InA, InB, InC, InD, InE};
        for (double& value : values)
        {
            if (!std::isfinite(value))
            {
                value = 0.0;
            }
        }
        std::sort(values.begin(), values.end());
        return values[2];
    }

    /**
     * @brief Body speed the grounded soles imply over one loop cycle.
     *
     * A lateral walk or jog does not hold one constant body speed: the trailing foot can retreat
     * slower or faster than the leading one, and a jog can brake on one stance while the other
     * drives. The lowest sole point is the material point on the floor, so its per-sample motion
     * is the body speed that keeps it planted. Landing and lift-off frames are trimmed, the flight
     * between stances interpolates around the seam, and a circular five-sample median removes the
     * probe noise. This is the Studio measureLoopSpeedProfile, ported step for step.
     *
     * @return true when at least one sample supplied a finite speed.
     */
    [[nodiscard]] bool MeasureLoopSpeedProfile(const FootMotionSeries InMotion[2],
                                               const std::vector<LogicalStance>& InStances,
                                               std::int32_t InSampleCount,
                                               double InDirectionX,
                                               double InDirectionY,
                                               std::vector<double>& OutProfile)
    {
        using Limits = std::numeric_limits<double>;
        const std::size_t count{static_cast<std::size_t>(std::max(0, InSampleCount))};
        OutProfile.assign(count, Limits::quiet_NaN());
        std::uint32_t measured{0U};
        for (const LogicalStance& stance : InStances)
        {
            const std::vector<float>& pivot{InMotion[stance.Anchor->Foot].PivotVelocity};
            for (const ContactRecord* fragment : stance.Fragments)
            {
                const std::int32_t length{fragment->EndIndex - fragment->StartIndex + 1};
                if (length < 3)
                {
                    continue;
                }
                const std::int32_t trim{std::min(4, std::max(1, length / 4))};
                for (std::int32_t index{fragment->StartIndex + trim}; index <= fragment->EndIndex - trim; ++index)
                {
                    const std::size_t base{static_cast<std::size_t>(index) * 2U};
                    if ((base + 1U) >= pivot.size())
                    {
                        continue;
                    }
                    const double speed{-(static_cast<double>(pivot[base]) * InDirectionX +
                                         static_cast<double>(pivot[base + 1U]) * InDirectionY)};
                    if (!std::isfinite(speed))
                    {
                        continue;
                    }
                    double& cell{OutProfile[static_cast<std::size_t>(index)]};
                    cell = std::isfinite(cell) ? ((cell + speed) * 0.5) : speed;
                    ++measured;
                }
            }
        }
        if (measured == 0U)
        {
            return false;
        }
        std::vector<std::size_t> known{};
        known.reserve(count);
        for (std::size_t index{0U}; index < count; ++index)
        {
            if (std::isfinite(OutProfile[index]))
            {
                known.push_back(index);
            }
        }
        for (std::size_t position{0U}; position < known.size(); ++position)
        {
            const std::size_t from{known[position]};
            const std::size_t to{known[(position + 1U) % known.size()]};
            const std::size_t span{((to + count) - from) % count};
            if (span <= 1U)
            {
                continue;
            }
            const double fromValue{OutProfile[from]};
            const double toValue{OutProfile[to]};
            for (std::size_t step{1U}; step < span; ++step)
            {
                OutProfile[(from + step) % count] =
                    fromValue + ((toValue - fromValue) * (static_cast<double>(step) / static_cast<double>(span)));
            }
        }
        std::vector<double> filtered(count, 0.0);
        for (std::size_t index{0U}; index < count; ++index)
        {
            const std::size_t before{(index + count - 2U) % count};
            const std::size_t previous{(index + count - 1U) % count};
            const std::size_t next{(index + 1U) % count};
            const std::size_t after{(index + 2U) % count};
            filtered[index] = MedianFive(
                OutProfile[before], OutProfile[previous], OutProfile[index], OutProfile[next], OutProfile[after]);
        }
        OutProfile = std::move(filtered);
        return true;
    }

    /** @return True when the profile's two stances demand materially different body speeds. */
    [[nodiscard]] bool IsRoleLoop(const std::vector<double>& InMeans) noexcept
    {
        if (InMeans.size() < 2U)
        {
            return false;
        }
        const double strongest{*std::max_element(InMeans.begin(), InMeans.end())};
        const double weakest{*std::min_element(InMeans.begin(), InMeans.end())};
        return (strongest > (weakest * 1.15)) && ((strongest - weakest) > 0.05);
    }

    /**
     * @brief Blend the measured profile with each stance's held speed.
     *
     * A drive/support loop brakes after touchdown and cannot re-accelerate in flight, so the
     * reachable reference is the mean of the measured profile and the last stance speed held
     * through the gap. Mirrors the Studio blendRoleProfile.
     */
    [[nodiscard]] std::vector<double> BlendRoleProfile(const std::vector<double>& InProfile,
                                                       const std::vector<LogicalStance>& InStances)
    {
        const std::size_t count{InProfile.size()};
        std::vector<double> plateau(count, 0.0);
        std::vector<std::uint8_t> active(count, 0U);
        for (const LogicalStance& stance : InStances)
        {
            std::vector<double> values{};
            for (const ContactRecord* fragment : stance.Fragments)
            {
                for (std::int32_t index{fragment->StartIndex}; index <= fragment->EndIndex; ++index)
                {
                    const double value{InProfile[static_cast<std::size_t>(index)]};
                    if (std::isfinite(value))
                    {
                        values.push_back(value);
                    }
                }
            }
            if (values.empty())
            {
                continue;
            }
            std::sort(values.begin(), values.end());
            const double stanceSpeed{values[values.size() / 2U]};
            for (const ContactRecord* fragment : stance.Fragments)
            {
                for (std::int32_t index{fragment->StartIndex}; index <= fragment->EndIndex; ++index)
                {
                    const std::size_t cell{static_cast<std::size_t>(index)};
                    plateau[cell] = stanceSpeed;
                    active[cell] = 1U;
                }
            }
        }
        double held{0.0};
        for (std::size_t index{count}; index > 0U; --index)
        {
            if (active[index - 1U] != 0U)
            {
                held = plateau[index - 1U];
                break;
            }
        }
        std::vector<double> blended(count, 0.0);
        for (std::size_t index{0U}; index < count; ++index)
        {
            if (active[index] != 0U)
            {
                held = plateau[index];
            }
            const double measured{std::isfinite(InProfile[index]) ? InProfile[index] : 0.0};
            blended[index] = (measured + held) * 0.5;
        }
        return blended;
    }

    /**
     * @brief Seed velocity of a loop's reference body track, Studio frame.
     *
     * Mirrors buildContactBodyTrack: choose the measured profile (or its role blend, or the
     * constant treadmill), smooth it with a three-sample median, integrate the cycle, and divide
     * the displacement by the clip duration. The result is the same closed-orbit seed the Studio
     * preview uses.
     *
     * @return true when the track carries a usable speed; false leaves the caller on the shared
     * ground fallback.
     */
    [[nodiscard]] bool BuildLoopReferenceSeed(const FootMotionSeries InMotion[2],
                                              const std::vector<ContactRecord>& InContacts,
                                              std::int32_t InSampleCount,
                                              const std::vector<float>& InTimes,
                                              bool InRootMotion,
                                              bool InHasGround,
                                              double InGroundX,
                                              double InGroundY,
                                              double& OutX,
                                              double& OutY)
    {
        if (InRootMotion || (InSampleCount < 2))
        {
            return false;
        }
        constexpr double MinimumGroundSpeedMps{1.0e-6};
        constexpr double MinimumContactSpeedMps{0.05};
        double directionX{InHasGround ? -InGroundX : 1.0};
        double directionY{InHasGround ? -InGroundY : 0.0};
        const double directionLength{std::hypot(directionX, directionY)};
        if (directionLength > 1.0e-9)
        {
            directionX /= directionLength;
            directionY /= directionLength;
        }
        else
        {
            directionX = 1.0;
            directionY = 0.0;
        }
        const double groundSpeed{std::hypot(InGroundX, InGroundY)};
        const double groundedSpeed{-(InGroundX * directionX + InGroundY * directionY)};
        const bool constantTreadmill{(groundSpeed > MinimumGroundSpeedMps) && (groundedSpeed > MinimumGroundSpeedMps)};
        const std::vector<LogicalStance> stances{BuildLogicalStances(InContacts)};
        std::vector<double> profile{};
        const bool hasProfile{
            MeasureLoopSpeedProfile(InMotion, stances, InSampleCount, directionX, directionY, profile)};
        std::vector<double> stanceMeans{};
        if (hasProfile)
        {
            for (const LogicalStance& stance : stances)
            {
                double total{0.0};
                std::uint32_t count{0U};
                for (const ContactRecord* fragment : stance.Fragments)
                {
                    for (std::int32_t index{fragment->StartIndex}; index <= fragment->EndIndex; ++index)
                    {
                        const double speed{profile[static_cast<std::size_t>(index)]};
                        if (!std::isfinite(speed))
                        {
                            continue;
                        }
                        total += speed;
                        ++count;
                    }
                }
                if (count > 0U)
                {
                    stanceMeans.push_back(total / static_cast<double>(count));
                }
            }
        }
        std::vector<double> stablePins{};
        std::vector<double> unstablePins{};
        for (const LogicalStance& stance : stances)
        {
            const ContactRecord& anchor{*stance.Anchor};
            if (!anchor.HasPin)
            {
                continue;
            }
            const double speed{-(anchor.PinX * directionX + anchor.PinY * directionY)};
            if (!std::isfinite(speed) || !(speed > MinimumContactSpeedMps))
            {
                continue;
            }
            if (anchor.Stable)
            {
                stablePins.push_back(speed);
            }
            else
            {
                unstablePins.push_back(speed);
            }
        }
        const bool roleLoop{hasProfile && IsRoleLoop(stanceMeans)};
        const bool unstableSupport{(stablePins.size() == 1U) && !unstablePins.empty() &&
                                   (*std::max_element(stablePins.begin(), stablePins.end()) >
                                    (*std::max_element(unstablePins.begin(), unstablePins.end()) * 1.5))};
        std::vector<double> roleReference{};
        if (roleLoop)
        {
            roleReference = unstableSupport ? BlendRoleProfile(profile, stances) : profile;
        }
        std::vector<double> raw(profile.size(), 0.0);
        for (std::size_t index{0U}; index < raw.size(); ++index)
        {
            if (!roleReference.empty())
            {
                raw[index] = roleReference[index];
            }
            else if (hasProfile)
            {
                raw[index] = profile[index];
            }
            else if (constantTreadmill)
            {
                raw[index] = groundedSpeed;
            }
            else
            {
                return false;
            }
        }
        std::vector<double> filtered(raw.size(), 0.0);
        for (std::size_t index{0U}; index < raw.size(); ++index)
        {
            const double before{raw[index > 0U ? index - 1U : 0U]};
            const double current{raw[index]};
            const double after{raw[index + 1U < raw.size() ? index + 1U : raw.size() - 1U]};
            filtered[index] = MedianThree(before, current, after);
        }
        double x{0.0};
        double y{0.0};
        double previousX{0.0};
        double previousY{0.0};
        double peak{0.0};
        for (std::size_t index{0U}; index < filtered.size(); ++index)
        {
            const double speed{std::isfinite(filtered[index]) ? filtered[index] : 0.0};
            const double velocityX{directionX * speed};
            const double velocityY{directionY * speed};
            peak = std::max(peak, std::abs(speed));
            if (index > 0U)
            {
                const double step{static_cast<double>(InTimes[index]) - static_cast<double>(InTimes[index - 1U])};
                x += (previousX + velocityX) * 0.5 * step;
                y += (previousY + velocityY) * 0.5 * step;
            }
            previousX = velocityX;
            previousY = velocityY;
        }
        const double duration{static_cast<double>(InTimes.back())};
        if (!(peak >= MinimumContactSpeedMps) || !(duration > 0.0))
        {
            return false;
        }
        OutX = x / duration;
        OutY = y / duration;
        return std::isfinite(OutX) && std::isfinite(OutY);
    }

    /**
     * @brief Recover the cycle ground from the mean probe speed of every contact.
     *
     * A duration-weighted mean of the frame-to-frame probe speeds is the average body speed that
     * keeps the probe where it landed. A speed outside the acceptance band is rejected.
     */
    [[nodiscard]] bool RefineGroundVelocityFromContactMean(const std::vector<float> InPositions[2],
                                                           const std::vector<ContactRecord>& InContacts,
                                                           double InGroundX,
                                                           double InGroundY,
                                                           const std::vector<float>& InTimes,
                                                           double& OutX,
                                                           double& OutY) noexcept
    {
        if (InContacts.empty())
        {
            return false;
        }
        const double speed{std::hypot(InGroundX, InGroundY)};
        if (!(speed > 0.05) || (speed > 2.0))
        {
            return false;
        }
        const double directionX{InGroundX / speed};
        const double directionY{InGroundY / speed};
        double sumSpeed{0.0};
        double totalDuration{0.0};
        for (const ContactRecord& contact : InContacts)
        {
            const std::vector<float>& positions{InPositions[contact.Foot]};
            const std::int32_t startIndex{std::max(0, contact.StartIndex)};
            const std::int32_t endIndex{std::max(startIndex + 1, contact.EndIndex)};
            if ((static_cast<std::size_t>(startIndex) + 1U) >= InTimes.size())
            {
                continue;
            }
            const double dt{static_cast<double>(InTimes[static_cast<std::size_t>(startIndex) + 1U]) -
                            static_cast<double>(InTimes[static_cast<std::size_t>(startIndex)])};
            if (!(dt > 0.0))
            {
                continue;
            }
            std::vector<double> speeds{};
            for (std::int32_t index{startIndex}; index <= endIndex; ++index)
            {
                const std::int32_t before{std::max(startIndex, index - 1)};
                const std::int32_t after{std::min(endIndex, index + 1)};
                const double span{static_cast<double>(after - before) * dt};
                if (!(span > 0.0))
                {
                    continue;
                }
                const std::size_t beforeBase{static_cast<std::size_t>(before) * 3U};
                const std::size_t afterBase{static_cast<std::size_t>(after) * 3U};
                if (((afterBase + 1U) >= positions.size()) || ((beforeBase + 1U) >= positions.size()))
                {
                    continue;
                }
                const double vx{
                    (static_cast<double>(positions[afterBase]) - static_cast<double>(positions[beforeBase])) / span};
                const double vy{
                    (static_cast<double>(positions[afterBase + 1U]) - static_cast<double>(positions[beforeBase + 1U])) /
                    span};
                speeds.push_back((vx * directionX) + (vy * directionY));
            }
            if (speeds.empty())
            {
                continue;
            }
            std::vector<double> cleaned{};
            cleaned.reserve(speeds.size());
            for (std::size_t index{0U}; index < speeds.size(); ++index)
            {
                const std::size_t first{(index >= 2U) ? (index - 2U) : 0U};
                const std::size_t last{std::min(speeds.size(), index + 3U)};
                std::vector<double> window(speeds.begin() + static_cast<std::ptrdiff_t>(first),
                                           speeds.begin() + static_cast<std::ptrdiff_t>(last));
                std::sort(window.begin(), window.end());
                cleaned.push_back(window[window.size() / 2U]);
            }
            const double mean{Mean(cleaned, 0.0)};
            const double duration{static_cast<double>(InTimes[static_cast<std::size_t>(endIndex)]) -
                                  static_cast<double>(InTimes[static_cast<std::size_t>(startIndex)])};
            if (!(duration > 1.0e-6))
            {
                continue;
            }
            sumSpeed += mean * duration;
            totalDuration += duration;
        }
        if (!(totalDuration > 1.0e-6))
        {
            return false;
        }
        const double meanSpeed{sumSpeed / totalDuration};
        const double meanX{directionX * meanSpeed};
        const double meanY{directionY * meanSpeed};
        const double resultSpeed{std::hypot(meanX, meanY)};
        if (!(resultSpeed > 0.05))
        {
            return false;
        }
        const double share{resultSpeed / speed};
        if ((share < 0.62) || (share > 1.2))
        {
            return false;
        }
        const double dot{((meanX * InGroundX) + (meanY * InGroundY)) / (resultSpeed * speed)};
        if (dot < 0.9)
        {
            return false;
        }
        OutX = meanX;
        OutY = meanY;
        return true;
    }

    /**
     * @brief Join the two fragments of a stance that crosses the clip boundary.
     *
     * The fragment at the end carries the touchdown; the fragment at the start is its continuation.
     */
    void MarkLoopWrappedContacts(std::vector<ContactRecord>& InOutContacts,
                                 std::int32_t InSampleCount,
                                 const std::vector<float>& InTimes,
                                 double InDt) noexcept
    {
        if (InSampleCount < 2)
        {
            return;
        }
        const double gapLimit{std::max(LoopBoundaryGapS, InDt * 3.0)};
        const double lastTime{static_cast<double>(InTimes[static_cast<std::size_t>(InSampleCount - 1)])};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            std::vector<std::size_t> ordered{};
            for (std::size_t index{0U}; index < InOutContacts.size(); ++index)
            {
                if (InOutContacts[index].Foot == foot)
                {
                    ordered.push_back(index);
                }
            }
            if (ordered.size() < 2U)
            {
                continue;
            }
            std::stable_sort(ordered.begin(),
                             ordered.end(),
                             [&InOutContacts](std::size_t InLeft, std::size_t InRight)
                             { return InOutContacts[InLeft].StartTime < InOutContacts[InRight].StartTime; });
            std::size_t head{InOutContacts.size()};
            std::size_t tail{InOutContacts.size()};
            for (const std::size_t index : ordered)
            {
                if ((head == InOutContacts.size()) && (InOutContacts[index].StartIndex == 0))
                {
                    head = index;
                }
                if ((tail == InOutContacts.size()) && (InOutContacts[index].EndIndex == (InSampleCount - 1)))
                {
                    tail = index;
                }
            }
            if ((head >= InOutContacts.size()) || (tail >= InOutContacts.size()) || (head == tail))
            {
                continue;
            }
            const double gap{lastTime - InOutContacts[tail].EndTime + InOutContacts[head].StartTime};
            if (gap > gapLimit)
            {
                continue;
            }
            InOutContacts[head].WrapGroup = true;
            InOutContacts[head].WrapContinuation = true;
            InOutContacts[tail].WrapGroup = true;
        }
    }

    /** @return The sorted unique key times of the clip, rounded to one microsecond. */
    [[nodiscard]] std::vector<float> BuildKeyTimes(const Asset::AnimationClip& InClip, double InDurationS) noexcept
    {
        std::vector<double> values{};
        for (const Asset::AnimationChannel& channel : InClip.Channels)
        {
            for (const float time : channel.Times)
            {
                const double value{static_cast<double>(time)};
                if (!std::isfinite(value) || (value < 0.0) || (value > (InDurationS + 1.0e-6)))
                {
                    continue;
                }
                values.push_back(std::round(value * 1.0e6) / 1.0e6);
            }
        }
        std::sort(values.begin(), values.end());
        values.erase(std::unique(values.begin(), values.end()), values.end());
        std::vector<float> result{};
        result.reserve(values.size());
        for (const double value : values)
        {
            result.push_back(static_cast<float>(value));
        }
        return result;
    }

    using Cbl::Demo::Animation::ClipAnalysisDiagnostics;
    using Cbl::Demo::Animation::ClipAnalysisResult;
    using Cbl::Demo::Animation::ClipAnalysisSettings;
    using Cbl::Demo::Animation::ClipContactWindow;
    using Cbl::Demo::Animation::ClipPlantWeightSamples;
    using Cbl::Demo::Animation::ClipSoleProbe;

    /** Studio-frame horizontal velocity of every sole point, packed like the sole points. */
    [[nodiscard]] std::vector<float> PointVelocitySeries(const FootSamples& InFoot,
                                                         std::int32_t InSampleCount,
                                                         double InDt) noexcept
    {
        const std::size_t points{static_cast<std::size_t>(std::max<std::uint32_t>(1U, InFoot.PointCount))};
        std::vector<float> velocities(static_cast<std::size_t>(std::max(0, InSampleCount)) * points * 3U, 0.0F);
        const double step{(std::isfinite(InDt) && (InDt > 0.0)) ? InDt : 0.0};
        for (std::int32_t index{0}; index < InSampleCount; ++index)
        {
            const std::int32_t before{std::max(0, index - 1)};
            const std::int32_t after{std::min(InSampleCount - 1, index + 1)};
            const double span{static_cast<double>(after - before) * step};
            if (!(span > 0.0))
            {
                continue;
            }
            for (std::size_t point{0U}; point < points; ++point)
            {
                const std::size_t base{((static_cast<std::size_t>(index) * points) + point) * 3U};
                const std::size_t beforeBase{((static_cast<std::size_t>(before) * points) + point) * 3U};
                const std::size_t afterBase{((static_cast<std::size_t>(after) * points) + point) * 3U};
                velocities[base] = static_cast<float>((static_cast<double>(InFoot.SolePoints[afterBase]) -
                                                       static_cast<double>(InFoot.SolePoints[beforeBase])) /
                                                      span);
                velocities[base + 1U] = static_cast<float>((static_cast<double>(InFoot.SolePoints[afterBase + 1U]) -
                                                            static_cast<double>(InFoot.SolePoints[beforeBase + 1U])) /
                                                           span);
            }
        }
        return velocities;
    }

    /** @brief Copy one probe anchor into the public diagnostics form. */
    void WriteProbe(const ProbeAnchor& InAnchor, ClipSoleProbe& OutProbe) noexcept
    {
        OutProbe.Node = InAnchor.Node;
        OutProbe.Local[0] = static_cast<float>(InAnchor.Local.X);
        OutProbe.Local[1] = static_cast<float>(InAnchor.Local.Y);
        OutProbe.Local[2] = static_cast<float>(InAnchor.Local.Z);
        OutProbe.Valid = InAnchor.Valid;
    }

    /**
     * @brief Bake one foot's plantedness curve from the sampled sole heights.
     *
     * The curve multiplies a height gate with the detected contact windows, resamples the product
     * to one value per phase sample, and smooths it with a 3-tap `[0.25, 0.5, 0.25]` kernel. A loop
     * clip resamples on a circular series whose period excludes the duplicated last sample and
     * smooths with wrapped neighbours, so the curve is continuous across the seam; a one-shot
     * clamps at both ends.
     *
     * @param InHeights Signed lowest-sole height above the clip ground per sample, metres.
     * @param InFlags Per-sample contact flags: non-zero inside a detected contact range.
     * @param InSampleCount Number of analysis samples.
     * @param InLoop True when the clip is a steady loop.
     * @param InEntryHeightM Contact decision height of the foot, metres: EnterHeightM plus the
     *        foot's contact offset.
     * @param InFootLiftM Measured swing-foot clearance of the foot, metres.
     * @param OutCurve Baked curve, one value per phase sample.
     */
    void BakePlantWeightCurve(const std::vector<float>& InHeights,
                              const std::vector<std::uint8_t>& InFlags,
                              std::int32_t InSampleCount,
                              bool InLoop,
                              double InEntryHeightM,
                              double InFootLiftM,
                              float (&OutCurve)[ClipPlantWeightSamples]) noexcept
    {
        for (float& value : OutCurve)
        {
            value = 0.0F;
        }
        if (InSampleCount < 2)
        {
            return;
        }
        // A low sole outside every detected range is still swing: the window gate wins.
        const double entryHeight{InEntryHeightM};
        const double exitHeight{entryHeight + std::max(0.02, 0.40 * InFootLiftM)};
        const double heightSpan{exitHeight - entryHeight};
        std::vector<float> source{};
        source.reserve(static_cast<std::size_t>(InSampleCount));
        for (std::int32_t sample{0}; sample < InSampleCount; ++sample)
        {
            const std::size_t index{static_cast<std::size_t>(sample)};
            const double height{static_cast<double>(InHeights[index])};
            const double gate{std::clamp((exitHeight - height) / heightSpan, 0.0, 1.0)};
            source.push_back((InFlags[index] != 0U) ? static_cast<float>(gate) : 0.0F);
        }
        // Resample at phase k / samples. The source runs over the clip in equal steps, so phase p
        // maps to the source position p * (sampleCount - 1). A loop's last sample repeats the
        // first phase, so its circular period is sampleCount - 1.
        const double lastSource{static_cast<double>(InSampleCount - 1)};
        const std::int32_t period{InSampleCount - 1};
        std::vector<float> resampled(ClipPlantWeightSamples, 0.0F);
        for (std::uint32_t sample{0U}; sample < ClipPlantWeightSamples; ++sample)
        {
            const double phase{static_cast<double>(sample) / static_cast<double>(ClipPlantWeightSamples)};
            const double position{phase * lastSource};
            const std::int32_t before{static_cast<std::int32_t>(std::floor(position))};
            const std::int32_t after{InLoop ? ((before + 1) % period) : std::min(before + 1, period)};
            const double fraction{position - static_cast<double>(before)};
            const double low{static_cast<double>(source[static_cast<std::size_t>(before)])};
            const double high{static_cast<double>(source[static_cast<std::size_t>(after)])};
            resampled[sample] = static_cast<float>(low + ((high - low) * fraction));
        }
        for (std::uint32_t sample{0U}; sample < ClipPlantWeightSamples; ++sample)
        {
            const std::uint32_t previous{InLoop ? ((sample + ClipPlantWeightSamples - 1U) % ClipPlantWeightSamples)
                                                : ((sample > 0U) ? (sample - 1U) : 0U)};
            const std::uint32_t next{InLoop ? ((sample + 1U) % ClipPlantWeightSamples)
                                            : std::min(sample + 1U, ClipPlantWeightSamples - 1U)};
            const double value{(0.25 * static_cast<double>(resampled[previous])) +
                               (0.5 * static_cast<double>(resampled[sample])) +
                               (0.25 * static_cast<double>(resampled[next]))};
            OutCurve[sample] = static_cast<float>(std::clamp(value, 0.0, 1.0));
        }
    }

    /** @brief Run the Studio contact analysis pipeline for one clip. */
    [[nodiscard]] bool AnalyzeClipImpl(const Asset::GltfAsset& InAsset,
                                       std::int32_t InClip,
                                       const ClipAnalysisSettings& InSettings,
                                       ClipAnalysisResult& OutResult,
                                       ClipAnalysisDiagnostics* OutDiagnostics) noexcept
    {
        OutResult = ClipAnalysisResult{};
        if (OutDiagnostics != nullptr)
        {
            *OutDiagnostics = ClipAnalysisDiagnostics{};
        }
        if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= InAsset.Animations.size()))
        {
            return false;
        }
        if (InAsset.Vertices.empty() || InAsset.Skin.JointNodes.empty() ||
            (InAsset.NodeTransforms.size() != InAsset.NodeParents.size()))
        {
            return false;
        }
        const Asset::AnimationClip& clip{InAsset.Animations[static_cast<std::size_t>(InClip)]};
        const double duration{static_cast<double>(clip.Duration)};
        if (!(duration > 0.0))
        {
            return false;
        }
        const std::int32_t rootNode{FindAliasedNode(InAsset, RootAliases.data(), RootAliases.size())};
        const std::int32_t leftFootNode{FindAliasedNode(InAsset, LeftFootAliases.data(), LeftFootAliases.size())};
        const std::int32_t rightFootNode{FindAliasedNode(InAsset, RightFootAliases.data(), RightFootAliases.size())};
        const std::int32_t leftToeNode{FindAliasedNode(InAsset, LeftToeAliases.data(), LeftToeAliases.size())};
        const std::int32_t rightToeNode{FindAliasedNode(InAsset, RightToeAliases.data(), RightToeAliases.size())};
        if ((rootNode < 0) || (leftFootNode < 0) || (rightFootNode < 0))
        {
            return false;
        }
        const std::int32_t leftFootSlot{FindJointSlot(InAsset, leftFootNode)};
        const std::int32_t rightFootSlot{FindJointSlot(InAsset, rightFootNode)};
        if ((leftFootSlot < 0) || (rightFootSlot < 0))
        {
            return false;
        }
        // A toe that is not a skin joint cannot supply a bind transform; the foot then backs the
        // forefoot and toe-tip probes, exactly like the Studio fallback for an unmapped toe.
        const std::int32_t leftToeSlot{(leftToeNode >= 0) ? FindJointSlot(InAsset, leftToeNode) : -1};
        const std::int32_t rightToeSlot{(rightToeNode >= 0) ? FindJointSlot(InAsset, rightToeNode) : -1};
        const std::int32_t leftToe{(leftToeSlot >= 0) ? leftToeNode : -1};
        const std::int32_t rightToe{(rightToeSlot >= 0) ? rightToeNode : -1};

        SoleSelection selections[2]{
            SelectSkinnedSole(InAsset, leftFootNode, leftToe, rightFootNode, rightToe, leftFootSlot, leftToeSlot),
            SelectSkinnedSole(InAsset, rightFootNode, rightToe, leftFootNode, leftToe, rightFootSlot, rightToeSlot)};

        const std::uint32_t rate{(InSettings.SampleRateHz > 0U) ? InSettings.SampleRateHz : 120U};
        const std::int32_t sampleCount{
            std::max(2, static_cast<std::int32_t>(std::floor((duration * static_cast<double>(rate)) + 0.5)) + 1)};
        const double effectiveRate{static_cast<double>(sampleCount - 1) / duration};
        const double dt{duration / static_cast<double>(sampleCount - 1)};

        RawClip raw{};
        raw.SampleCount = sampleCount;
        raw.DurationS = duration;
        raw.EffectiveRateHz = effectiveRate;
        raw.Times.resize(static_cast<std::size_t>(sampleCount));
        for (std::int32_t index{0}; index < sampleCount; ++index)
        {
            raw.Times[static_cast<std::size_t>(index)] = static_cast<float>(static_cast<double>(index) / effectiveRate);
        }
        raw.KeyTimes = BuildKeyTimes(clip, duration);
        raw.RootPosition.assign(static_cast<std::size_t>(sampleCount) * 3U, 0.0F);
        SampleClip(InAsset, clip, selections, rootNode, raw.Times, raw);

        std::vector<float> footPosition[2];
        std::vector<float> footHeight[2];
        std::vector<float> decisionHeight[2];
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            footPosition[foot].assign(static_cast<std::size_t>(sampleCount) * 3U, 0.0F);
            footHeight[foot].assign(static_cast<std::size_t>(sampleCount), 0.0F);
            decisionHeight[foot].assign(static_cast<std::size_t>(sampleCount), 0.0F);
        }
        const bool bothMode{InSettings.BothFeet};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            for (std::int32_t index{0}; index < sampleCount; ++index)
            {
                const ProbePair pair{ReadProbePair(raw.Feet[foot], index)};
                const bool hover{(pair.MinY > 0.0) && (pair.MinY <= ContactHoverHeightM) &&
                                 (pair.SkinMinY >= -ContactHoverHeightM) && (pair.SkinMinY < pair.MinY)};
                const double hoverMin{hover ? pair.SkinMinY : pair.MinY};
                const std::size_t base{static_cast<std::size_t>(index) * 3U};
                footPosition[foot][base + 0U] = static_cast<float>(pair.X);
                footPosition[foot][base + 1U] = static_cast<float>(pair.Y);
                footPosition[foot][base + 2U] = static_cast<float>(hoverMin);
                footHeight[foot][static_cast<std::size_t>(index)] =
                    static_cast<float>(std::min(hoverMin, pair.SkinMinY));
                decisionHeight[foot][static_cast<std::size_t>(index)] =
                    static_cast<float>(bothMode ? std::max(pair.HeelY, pair.ToeY) : hoverMin);
            }
        }

        // The animation's foot clearance is the peak of the lowest sole point over the cycle.
        // The host compares it with a step riser: a step taller than this cannot be cleared.
        float maxFootLift[2]{0.0F, 0.0F};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            for (const float height : footHeight[foot])
            {
                maxFootLift[foot] = std::max(maxFootLift[foot], height);
            }
        }

        double rootDisplacement{0.0};
        if (sampleCount >= 2)
        {
            const std::size_t lastIndex{static_cast<std::size_t>(sampleCount - 1) * 3U};
            rootDisplacement = std::hypot(
                static_cast<double>(raw.RootPosition[lastIndex]) - static_cast<double>(raw.RootPosition[0]),
                static_cast<double>(raw.RootPosition[lastIndex + 1U]) - static_cast<double>(raw.RootPosition[1U]));
        }
        const bool rootMotion{rootDisplacement > 0.05};

        double frameSeconds{0.0};
        const bool hasFrameSeconds{InferSourceFrameSeconds(raw.KeyTimes, effectiveRate, frameSeconds)};
        const std::vector<float>* stableHeights[2]{bothMode ? &decisionHeight[0] : &footHeight[0],
                                                   bothMode ? &decisionHeight[1] : &footHeight[1]};
        StableContactInput stableInput{};
        stableInput.Feet = raw.Feet;
        stableInput.Heights[0] = stableHeights[0];
        stableInput.Heights[1] = stableHeights[1];
        stableInput.Times = &raw.Times;
        stableInput.SampleCount = sampleCount;
        stableInput.DurationS = duration;
        stableInput.EffectiveRateHz = effectiveRate;
        stableInput.HasFrameSeconds = hasFrameSeconds;
        stableInput.FrameSeconds = frameSeconds;
        stableInput.Dt = dt;
        stableInput.EnterHeights[0] =
            static_cast<double>(InSettings.EnterHeightM) + static_cast<double>(InSettings.ContactOffsetM[0]);
        stableInput.EnterHeights[1] =
            static_cast<double>(InSettings.EnterHeightM) + static_cast<double>(InSettings.ContactOffsetM[1]);
        stableInput.BothMode = bothMode;
        stableInput.ClipLoop = InSettings.Loop;
        std::vector<FootRange> ranges{DetectStableContacts(stableInput)};
        std::stable_sort(ranges.begin(),
                         ranges.end(),
                         [](const FootRange& InLeft, const FootRange& InRight)
                         {
                             if (InLeft.StartIndex != InRight.StartIndex)
                             {
                                 return InLeft.StartIndex < InRight.StartIndex;
                             }
                             return InLeft.Foot < InRight.Foot;
                         });

        std::vector<std::uint8_t> flags[2];
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            flags[foot].assign(static_cast<std::size_t>(sampleCount), 0U);
        }
        for (const FootRange& range : ranges)
        {
            for (std::int32_t index{range.StartIndex}; index <= range.EndIndex; ++index)
            {
                flags[range.Foot][static_cast<std::size_t>(index)] = 1U;
            }
        }

        std::vector<float> worldVelocity[2];
        std::vector<float> pointVelocities[2];
        FootMotionSeries footMotion[2];
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            worldVelocity[foot] = HorizontalVelocitySeries(footPosition[foot], sampleCount, dt);
            pointVelocities[foot] = PointVelocitySeries(raw.Feet[foot], sampleCount, dt);
            footMotion[foot] = MeasureSoleMotionSeries(raw.Feet[foot], sampleCount, dt);
        }

        std::optional<std::pair<double, double>> ground{};
        bool slipAvailable{true};
        if (!rootMotion)
        {
            const double maximumOffset{std::max(0.0,
                                                std::max(static_cast<double>(InSettings.ContactOffsetM[0]),
                                                         static_cast<double>(InSettings.ContactOffsetM[1])))};
            const double supportLimit{
                std::max(0.02, (static_cast<double>(InSettings.EnterHeightM) + maximumOffset) * 2.0)};
            const GroundEstimate estimate{EstimateGroundVelocity(
                footPosition, footHeight, worldVelocity, sampleCount, effectiveRate, supportLimit)};
            if (estimate.HasVelocity)
            {
                ground = std::pair<double, double>{estimate.X, estimate.Y};
            }
            else
            {
                const std::uint32_t pointCounts[2]{raw.Feet[0].PointCount, raw.Feet[1].PointCount};
                const GroundEstimate refined{
                    RefineGroundVelocityWithSolePoints(pointVelocities, flags, pointCounts, sampleCount)};
                if (refined.HasVelocity)
                {
                    ground = std::pair<double, double>{refined.X, refined.Y};
                }
            }
            slipAvailable = ground.has_value();
        }

        std::vector<ContactRecord> contacts{};
        for (const FootRange& range : ranges)
        {
            std::vector<std::int32_t> indices{};
            indices.reserve(static_cast<std::size_t>(range.EndIndex - range.StartIndex + 1));
            for (std::int32_t index{range.StartIndex}; index <= range.EndIndex; ++index)
            {
                indices.push_back(index);
            }
            ContactRecord contact{};
            contact.Foot = range.Foot;
            contact.StartIndex = range.StartIndex;
            contact.EndIndex = range.EndIndex;
            const PivotFit pivotFit{FitPivotSeries(footMotion[range.Foot], indices, dt)};
            const PinnedEstimate patch{EstimateContactPatchVelocity(raw.Feet[range.Foot], range, dt)};
            const SolePointMotion soleMotion{EstimateSolePointMotion(raw.Feet[range.Foot], indices, dt)};
            const PinnedEstimate pointPin{EstimatePinnedPointVelocity(footPosition[range.Foot], indices, dt)};
            if (pivotFit.HasVelocity)
            {
                contact.HasPin = true;
                contact.PinX = pivotFit.X;
                contact.PinY = pivotFit.Y;
                contact.PinResidual = pivotFit.Residual;
            }
            else if (patch.HasVelocity)
            {
                contact.HasPin = true;
                contact.PinX = patch.X;
                contact.PinY = patch.Y;
                contact.PinResidual = patch.Residual;
            }
            else if (soleMotion.Pin.HasVelocity)
            {
                contact.HasPin = true;
                contact.PinX = soleMotion.Pin.X;
                contact.PinY = soleMotion.Pin.Y;
                contact.PinResidual = soleMotion.Pin.Residual;
            }
            else if (pointPin.HasVelocity)
            {
                contact.HasPin = true;
                contact.PinX = pointPin.X;
                contact.PinY = pointPin.Y;
                contact.PinResidual = pointPin.Residual;
            }
            else
            {
                contact.PinResidual = pointPin.Residual;
            }
            const double rawStartTime{static_cast<double>(raw.Times[static_cast<std::size_t>(range.StartIndex)])};
            const double rawEndTime{static_cast<double>(raw.Times[static_cast<std::size_t>(range.EndIndex)])};
            contact.StartTime = NearestSourceFrameTime(rawStartTime, raw.KeyTimes, hasFrameSeconds, frameSeconds);
            contact.EndTime = NearestSourceFrameTime(rawEndTime, raw.KeyTimes, hasFrameSeconds, frameSeconds);
            contact.DurationS = contact.EndTime - contact.StartTime;
            contacts.push_back(contact);
        }

        if (InSettings.Loop)
        {
            MarkLoopWrappedContacts(contacts, sampleCount, raw.Times, dt);
        }
        if (hasFrameSeconds)
        {
            const double minimumContinuation{frameSeconds * 2.0};
            for (std::size_t index{contacts.size()}; index > 0U; --index)
            {
                const ContactRecord& contact{contacts[index - 1U]};
                if (!contact.WrapContinuation || (contact.DurationS >= minimumContinuation))
                {
                    continue;
                }
                for (std::int32_t sample{contact.StartIndex}; sample <= contact.EndIndex; ++sample)
                {
                    flags[contact.Foot][static_cast<std::size_t>(sample)] = 0U;
                }
                contacts.erase(contacts.begin() + static_cast<std::ptrdiff_t>(index - 1U));
            }
        }

        // Bake the per-foot plantedness curve from the trimmed flags. The flags mark exactly the
        // samples of the windows the result reports, so the curve and the windows agree.
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            BakePlantWeightCurve(footHeight[foot],
                                 flags[foot],
                                 sampleCount,
                                 InSettings.Loop,
                                 stableInput.EnterHeights[foot],
                                 static_cast<double>(maxFootLift[foot]),
                                 OutResult.PlantWeight[foot]);
        }

        if (!rootMotion && !contacts.empty())
        {
            std::vector<GroundPin> pins{};
            pins.reserve(contacts.size());
            for (const ContactRecord& contact : contacts)
            {
                if (!contact.HasPin)
                {
                    continue;
                }
                const double speed{std::hypot(contact.PinX, contact.PinY)};
                GroundPin pin{};
                pin.X = contact.PinX;
                pin.Y = contact.PinY;
                pin.DurationS = contact.DurationS;
                pin.PathM = speed * std::max(0.0, contact.DurationS);
                pin.ResidualMps = contact.PinResidual;
                pin.Stable = contact.Stable;
                pins.push_back(pin);
            }
            const SharedGround shared{SolveSharedGround(pins)};
            if (shared.HasVelocity)
            {
                ground = std::pair<double, double>{shared.X, shared.Y};
                slipAvailable = true;
            }
        }

        std::vector<float> oneShotGround{};
        bool hasOneShot{false};
        if (!rootMotion && !InSettings.Loop && (contacts.size() > 1U))
        {
            hasOneShot = BuildOneShotGround(footMotion, flags, sampleCount, oneShotGround);
        }
        for (ContactRecord& contact : contacts)
        {
            if (!slipAvailable)
            {
                contact.Stable = true;
                continue;
            }
            const FootRange range{contact.Foot, contact.StartIndex, contact.EndIndex};
            const SlipResult slip{MeasureRangeSlip(raw.Feet[contact.Foot],
                                                   range,
                                                   dt,
                                                   ground.has_value(),
                                                   ground.has_value() ? ground->first : 0.0,
                                                   ground.has_value() ? ground->second : 0.0,
                                                   hasOneShot ? &oneShotGround : nullptr)};
            contact.Stable = slip.DistanceM <= SlipThresholdM;
        }

        if (slipAvailable && !hasOneShot && ground.has_value() && (contacts.size() > 1U))
        {
            bool allUnstable{true};
            for (const ContactRecord& contact : contacts)
            {
                if (contact.Stable)
                {
                    allUnstable = false;
                    break;
                }
            }
            if (allUnstable)
            {
                double refinedX{0.0};
                double refinedY{0.0};
                if (RefineGroundVelocityFromContactMean(
                        footPosition, contacts, ground->first, ground->second, raw.Times, refinedX, refinedY))
                {
                    ground = std::pair<double, double>{refinedX, refinedY};
                }
            }
        }

        double velocityX{0.0};
        double velocityY{0.0};
        if (!rootMotion && ground.has_value())
        {
            velocityX = ground->first;
            velocityY = ground->second;
        }
        double referenceX{0.0};
        double referenceY{0.0};
        bool referenceValid{false};
        if (!rootMotion && InSettings.Loop)
        {
            referenceValid = BuildLoopReferenceSeed(footMotion,
                                                    contacts,
                                                    sampleCount,
                                                    raw.Times,
                                                    rootMotion,
                                                    ground.has_value(),
                                                    ground.has_value() ? ground->first : 0.0,
                                                    ground.has_value() ? ground->second : 0.0,
                                                    referenceX,
                                                    referenceY);
        }
        else if (!rootMotion && !InSettings.Loop && hasOneShot && (oneShotGround.size() >= 2U))
        {
            // A one-shot's reference body is the loaded plant's retreat speed; the stored ground
            // series is the pivot velocity, so the body is its negation.
            referenceX = -static_cast<double>(oneShotGround[0]);
            referenceY = -static_cast<double>(oneShotGround[1]);
            referenceValid = true;
        }
        OutResult.Contacts.reserve(contacts.size());
        for (const ContactRecord& contact : contacts)
        {
            OutResult.Contacts.push_back(ClipContactWindow{
                contact.Foot, static_cast<float>(contact.StartTime), static_cast<float>(contact.EndTime)});
        }
        OutResult.GroundVelocityX = static_cast<float>(velocityX);
        OutResult.GroundVelocityY = static_cast<float>(velocityY);
        OutResult.SpeedMps = static_cast<float>(std::hypot(velocityX, velocityY));
        OutResult.ReferenceVelocityX = static_cast<float>(referenceX);
        OutResult.ReferenceVelocityY = static_cast<float>(referenceY);
        OutResult.ReferenceValid = referenceValid;
        OutResult.MaxFootLiftM[0] = maxFootLift[0];
        OutResult.MaxFootLiftM[1] = maxFootLift[1];
        OutResult.Valid = true;

        if (OutDiagnostics != nullptr)
        {
            for (std::uint32_t foot{0U}; foot < 2U; ++foot)
            {
                WriteProbe(selections[foot].Heel, OutDiagnostics->Heel[foot]);
                WriteProbe(selections[foot].Toe, OutDiagnostics->Toe[foot]);
                WriteProbe(selections[foot].ToeTip, OutDiagnostics->ToeTip[foot]);
            }
            OutDiagnostics->SampleCount = static_cast<std::uint32_t>(sampleCount);
            OutDiagnostics->ContactCount = static_cast<std::uint32_t>(OutResult.Contacts.size());
            OutDiagnostics->Contacts = OutResult.Contacts;
        }
        return true;
    }
}  // namespace

namespace Cbl::Demo::Animation
{
    bool AnalyzeClip(const Asset::GltfAsset& InAsset,
                     std::int32_t InClip,
                     const ClipAnalysisSettings& InSettings,
                     ClipAnalysisResult& OutResult)
    {
        return AnalyzeClipImpl(InAsset, InClip, InSettings, OutResult, nullptr);
    }

    bool AnalyzeClip(const Asset::GltfAsset& InAsset,
                     std::int32_t InClip,
                     const ClipAnalysisSettings& InSettings,
                     ClipAnalysisResult& OutResult,
                     ClipAnalysisDiagnostics* OutDiagnostics)
    {
        return AnalyzeClipImpl(InAsset, InClip, InSettings, OutResult, OutDiagnostics);
    }
}  // namespace Cbl::Demo::Animation
