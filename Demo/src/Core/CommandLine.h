// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CommandLine.h
 * @brief 测试场景 Demo 的命令行参数。
 */

#pragma once

#include <Debug/CharacterDebugView.h>
#include <Scene/Camera.h>

#include <cstdint>

namespace Cbl::Demo::Core
{
    // 未指定 --anim 时使用的默认动画。
    inline constexpr const char* DefaultAnimationName = "Walk_Loop";

    /** 命令行参数。 */
    struct CommandLine
    {
        int32_t Width{1280};
        int32_t Height{720};

        // 大于 0 时渲染指定帧数后退出，用于无人值守冒烟验证。
        int32_t FrameLimit{0};

        // 以隐藏窗口运行。
        bool bHidden{false};

        // 关闭垂直同步。
        bool bNoVSync{false};

        // 非空时在退出前把最后一帧写成 PNG。
        const char* ScreenshotPath{nullptr};

        // 请求的 OpenGL 主/次版本；主版本为 0 表示按候选表自动回退。
        int32_t GlMajor{3};
        int32_t GlMinor{3};

        // 模型路径；为空时使用资产目录下的默认模型。
        const char* ModelPath{nullptr};

        // 初始动画名；为空表示绑定姿势。
        const char* AnimationName{DefaultAnimationName};

        // 动画播放倍速。
        float AnimationSpeed{1.0F};

        // 仅列出模型内的动画后退出。
        bool bListAnimations{false};

        // 观察距离；<= 0 表示用默认值。
        float CameraDistance{-1.0F};

        // 旋转灵敏度，单位度/像素。
        float LookSensitivityDegrees{0.35F};

        // 平移灵敏度倍率。
        float PanSensitivity{1.0F};

        // 是否反转垂直方向。
        bool bInvertY{false};

        // 初始相机模式。
        Scene::ECameraMode CameraMode{Scene::ECameraMode::Orbit};

        // 是否绘制调试可视化。
        bool bDebugEnabled{true};

        // 调试可视化的显示项。
        Debug::DebugViewOptions DebugOptions{};

        // 调试图元是否参与深度测试；默认关闭，使骨架与探针始终可见。
        bool bDebugDepthTest{false};
    };

    /**
     * 解析命令行；遇到 --help 或非法参数返回 false。
     *
     * @param InArgc          参数个数。
     * @param InArgv          参数数组。
     * @param OutCommandLine  解析结果。
     * @return 可以继续运行返回 true；显示帮助或参数非法返回 false。
     */
    [[nodiscard]] bool ParseCommandLine(int InArgc, char** InArgv, CommandLine& OutCommandLine);
}  // namespace Cbl::Demo::Core
