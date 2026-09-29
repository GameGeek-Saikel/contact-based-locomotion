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
    // 步骤 1 只有原地站立：默认播放 Idle，位移完全由内核的重力与接触决定。
    inline constexpr const char* DefaultAnimationName = "Idle_Loop";

    struct CommandLine
    {
        int32_t Width{1280};
        int32_t Height{720};

        // 大于 0 时渲染指定帧数后退出，用于无人值守冒烟验证。
        int32_t FrameLimit{0};

        bool Hidden{false};

        bool NoVSync{false};

        // 退出前把最后一帧写成 PNG。
        const char* ScreenshotPath{nullptr};

        // 主版本为 0 表示按候选表自动回退。
        int32_t GlMajor{3};
        int32_t GlMinor{3};

        // 为空时使用资产目录下的默认模型。
        const char* ModelPath{nullptr};

        // 为空表示绑定姿势。
        const char* AnimationName{DefaultAnimationName};

        float AnimationSpeed{1.0F};

        // 仅列出模型内的动画后退出。
        bool ListAnimationsRequested{false};

        // 观察距离；<= 0 表示用默认值。
        float CameraDistance{-1.0F};

        // 旋转灵敏度，单位度/像素。
        float LookSensitivityDegrees{0.35F};

        // 平移灵敏度倍率。
        float PanSensitivity{1.0F};

        bool InvertY{false};

        Scene::CameraMode CameraMode{Scene::CameraMode::Orbit};

        bool DebugEnabled{true};

        Debug::DebugViewOptions DebugOptions{};

        // 默认关闭，使骨架与探针始终可见。
        bool DebugDepthTest{false};

        // 无人值守验收用：前 n 帧注入"持续向前 + 冲刺"的合成输入，n 帧之后回到无输入。
        // 没有它就无法在隐藏窗口下验证"角色真的被内核驱动前进"。
        int32_t AutoWalkFrames{0};
    };

    /** 解析命令行；显示帮助或参数非法时返回 false。 */
    [[nodiscard]] bool ParseCommandLine(int InArgc, char** InArgv, CommandLine& OutCommandLine);
}  // namespace Cbl::Demo::Core
