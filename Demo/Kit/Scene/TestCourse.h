// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestCourse.h
 * @brief 动画 Lab 测试地形：墙、低障碍、楼梯、坡、高台与窄梁。
 *
 * 几何构建与探针共用同一份布局参数：探针按这里的锚点进入每个分区，并按这里的高度与坡度
 * 断言实际位移。两边各写一份数值会在调地形时悄悄失配——探针仍按旧高度断言，地形已经改了。
 */

#pragma once

#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/Mesh.h>
#include <Demo/Kit/Scene/SceneCollision.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace Cbl::Demo::Scene
{
    /** 测试场分区；枚举值同时是 @ref CourseLayout::Anchors 的下标。 */
    enum class CourseZone : std::uint8_t
    {
        Wall = 0,
        StepOver = 1,
        Stairs = 2,
        SlopeGentle = 3,
        SlopeMedium = 4,
        SlopeSteep = 5,
        SlopeUnwalkable = 6,
        Platform = 7,
        Beam = 8,
    };

    /** 分区数量。 */
    inline constexpr std::size_t CourseZoneCount{9U};

    /** 分区入口：角色进入该分区时的脚底位置与朝向。 */
    struct CourseAnchor
    {
        /** ASCII 名称，用于探针日志。 */
        const char* Name{""};

        /** 脚底位置，y 为分区入口处的地面高度。 */
        Math::Vec3 Entry{};

        /** 朝向（弧度）：+X 为 π/2，+Z 为 0。 */
        float Yaw{0.0F};
    };

    /**
     * @brief 一条测试坡。
     *
     * 坡由两段等长斜面组成：从 @c SlopeStartX 上升到峰顶，再下降回地面。坡顶是屋脊而不是
     * 平台——平台盒体会在爬坡途中把角色挡住（盒体顶面高于脚底加台阶高时按墙处理）。
     */
    struct CourseSlope
    {
        CourseZone Zone{CourseZone::SlopeGentle};
        const char* Name{"slope"};

        /** 坡在 Z 上的中心。 */
        float CenterZ{0.0F};

        /** 坡度（度）。大于角色可行走上限时只用于验证阻挡。 */
        float AngleDegrees{0.0F};

        /** 上升段、下降段各自的水平长度（米）。 */
        float HalfLength{3.0F};

        /** 坡宽的一半（米）。 */
        float HalfWidth{1.0F};
    };

    /**
     * @brief 测试场几何参数。
     *
     * 全部长度单位为米。分区都沿 +X 方向布置，起点在 @c SlopeStartX / @c StairStartX 等字段；
     * 分区之间在 Z 上留出间隔，互不重叠。
     */
    struct CourseLayout
    {
        /** 地面半边长；地面以原点为中心。 */
        float GroundHalfSize{32.0F};

        /** 墙：横跨 Z 区间、面向 -X 的阻挡面。 */
        float WallMinX{10.0F};
        float WallMaxX{10.4F};
        float WallMinZ{-20.0F};
        float WallMaxZ{-8.0F};
        float WallHeight{2.4F};

        /** 低障碍：三个不同高度的盒体，0.15 / 0.25 可上，0.45 超过台阶高、按墙处理。 */
        float StepCenterZ{-6.0F};
        float StepDepth{0.6F};
        float StepHalfWidth{1.5F};
        std::array<float, 3> StepCenterX{8.0F, 11.0F, 14.0F};
        std::array<float, 3> StepHeight{0.15F, 0.25F, 0.45F};

        /** 楼梯：上行 @c StairCount 级 → 平台 → 下行同数量级。 */
        float StairStartX{8.0F};
        float StairCenterZ{0.0F};
        float StairHalfWidth{1.2F};
        float StairRise{0.18F};
        float StairTread{0.35F};
        int32_t StairCount{6};
        float StairLanding{1.5F};

        /** 坡区：三条可行走坡 + 一条不可行走对照坡。 */
        float SlopeStartX{6.0F};
        std::array<CourseSlope, 4> Slopes{
            CourseSlope{CourseZone::SlopeGentle, "slope12", 4.5F, 12.0F, 3.0F, 1.1F},
            CourseSlope{CourseZone::SlopeMedium, "slope22", 6.7F, 22.0F, 3.0F, 1.1F},
            CourseSlope{CourseZone::SlopeSteep, "slope32", 8.9F, 32.0F, 3.0F, 1.1F},
            CourseSlope{CourseZone::SlopeUnwalkable, "slope50", 11.7F, 50.0F, 2.0F, 1.1F}};

        /** 高台：经台阶上台，从远边走出即是一次 1.2 m 落差。 */
        float PlatformMinX{8.0F};
        float PlatformMaxX{14.0F};
        float PlatformMinZ{15.0F};
        float PlatformMaxZ{18.0F};
        float PlatformHeight{1.2F};
        float PlatformStairStartX{5.6F};
        float PlatformStairCenterZ{16.5F};
        float PlatformStairHalfWidth{1.2F};
        float PlatformStairRise{0.2F};
        float PlatformStairTread{0.4F};
        int32_t PlatformStairCount{6};

        /** 窄梁：0.34 m 宽、0.25 m 高的长条，脚中心离开梁面就会掉回地面。 */
        float BeamStartX{8.0F};
        float BeamEndX{16.0F};
        float BeamCenterZ{20.0F};
        float BeamHalfWidth{0.17F};
        float BeamHeight{0.25F};

        /** 角色出生点。 */
        Math::Vec3 Spawn{0.0F, 0.0F, 0.0F};

        /** 分区锚点；下标为 @ref CourseZone。 */
        std::array<CourseAnchor, CourseZoneCount> Anchors{};

        /** @return 分区锚点；越界时返回第一个锚点。 */
        [[nodiscard]] const CourseAnchor& AnchorOf(CourseZone InZone) const noexcept;
    };

    /** @return 测试场参数（首次调用时构造的只读实例）。 */
    [[nodiscard]] const CourseLayout& GetCourseLayout() noexcept;

    /** @return 屋脊高度：@c HalfLength * tan(AngleDegrees)。 */
    [[nodiscard]] float GetSlopePeakHeight(const CourseSlope& InSlope) noexcept;

    /**
     * @brief 把测试场几何、碰撞表示与网格线写入给定容器。
     *
     * 渲染几何与碰撞表示由同一组参数生成，因此脚部射线命中的就是看到的表面。
     */
    void BuildCourseGeometry(Render::MeshData& InOutSolid,
                             Render::MeshData& InOutLines,
                             SceneCollision& InOutCollision);
}  // namespace Cbl::Demo::Scene
