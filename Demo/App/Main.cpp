// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Main.cpp
 * @brief Single entry point: selects the fused, physics, or animation showcase layer.
 *
 * The launcher exposes only \c fused, \c physics, and \c animation. The borrowed
 * reference labs and the PCMF-only animation subset remain internal test entry
 * points (\c internal-reference, \c internal-reference-animation,
 * \c internal-capsule, \c pcmf).
 *
 * 拆分产品曾经带来三个可执行文件、三套参数解析与三份 CMake 配方，代价是每个产品都
 * 要单独构建、单独记录启动路径。模式开关把"跑什么"从构建期移到运行期：一个二进制、
 * 一套依赖，用 \c --mode 选择。
 *
 * 模式开关由本文件消费：从 argv 摘掉 \c --mode <值> 之后，把剩余参数原样交给对应
 * 主循环，因此各模式的参数解析保持不变。
 */

#include <Demo/Kit/Log/DemoLog.h>

#include <Modes.h>

#include <cstdio>
#include <cstring>
#include <string>

namespace
{
    enum class RunMode
    {
        /** Demo body: kernel + PCMF. */
        Fused,
        /** Pure animation: the complete Motion Matching / Pose Matching / strafe layer. */
        Animation,
        /** Pure physics: one PCMF primitive driven by the kernel. */
        Physics,
        /** Internal: PCMF-only animation layers used by the layer tests. */
        PcmfAnimation,
        /** Internal test aliases for the borrowed reference labs; not exposed by the launcher. */
        Reference,
        ReferenceAnimation,
        Capsule,
    };

    [[nodiscard]] bool ConsumeMode(int& InOutArgc, char** InOutArgv, RunMode& OutMode) noexcept
    {
        int write{1};
        for (int read{1}; read < InOutArgc; ++read)
        {
            if (std::strcmp(InOutArgv[read], "--mode") == 0)
            {
                if ((read + 1) >= InOutArgc)
                {
                    std::fprintf(stderr,
                                 "--mode requires a value: fused | physics | animation | reference | "
                                 "reference-animation | capsule\n");
                    return false;
                }
                const char* value{InOutArgv[++read]};
                if (std::strcmp(value, "fused") == 0)
                {
                    OutMode = RunMode::Fused;
                }
                else if (std::strcmp(value, "animation") == 0)
                {
                    OutMode = RunMode::Animation;
                }
                else if (std::strcmp(value, "physics") == 0)
                {
                    OutMode = RunMode::Physics;
                }
                else if (std::strcmp(value, "pcmf") == 0)
                {
                    // Internal PCMF-only animation layer, retained for its focused tests.
                    OutMode = RunMode::PcmfAnimation;
                }
                else if (std::strcmp(value, "internal-reference") == 0)
                {
                    // Internal test entry point; not a demo mode.
                    OutMode = RunMode::Reference;
                }
                else if (std::strcmp(value, "internal-reference-animation") == 0)
                {
                    // Internal test entry point for the Motion Matching runtime.
                    OutMode = RunMode::ReferenceAnimation;
                }
                else if (std::strcmp(value, "internal-capsule") == 0)
                {
                    // Internal test entry point for the capsule lab.
                    OutMode = RunMode::Capsule;
                }
                else
                {
                    std::fprintf(stderr, "unknown --mode value: %s\n", value);
                    return false;
                }
                continue;
            }
            InOutArgv[write] = InOutArgv[read];
            ++write;
        }
        InOutArgv[write] = nullptr;
        InOutArgc = write;
        return true;
    }

    /** @return The launcher command line with the public animation mode restored. */
    [[nodiscard]] std::string AnimationArguments(int argc, char** argv)
    {
        std::string arguments{"--mode animation"};
        for (int index{1}; index < argc; ++index)
        {
            arguments += ' ';
            arguments += (argv[index] != nullptr) ? argv[index] : "";
        }
        return arguments;
    }

    /**
     * @brief 从 argv 中摘掉一个无值开关；返回它是否出现过。
     *
     * 纯物理模式用 \c --headless 在"可视化 / CLI"之间选择，而 \c --headless 本身不是
     * PhysicsLab 的参数解析器认识的选项，因此必须由分发层消费掉再交出去。动画模式同样
     * 使用 \c --headless（表示不建窗口），但那是它自己的参数，不能在分发层删除。
     */
    [[nodiscard]] bool RemoveFlag(int& InOutArgc, char** InOutArgv, const char* InFlag) noexcept
    {
        bool found{false};
        int write{1};
        for (int read{1}; read < InOutArgc; ++read)
        {
            if (std::strcmp(InOutArgv[read], InFlag) == 0)
            {
                found = true;
                continue;
            }
            InOutArgv[write] = InOutArgv[read];
            ++write;
        }
        InOutArgv[write] = nullptr;
        InOutArgc = write;
        return found;
    }
}  // namespace

int main(int argc, char** argv)
{
    // 默认 = 融合 Demo：动画 Lab 的呈现与 Motion Matching + CBL 内核位移权威。
    // 动画与物理两种 Lab 是 Demo 的子集，用 --mode 选择。
    RunMode mode{RunMode::Fused};
    if (!ConsumeMode(argc, argv, mode))
    {
        return 1;
    }

    switch (mode)
    {
        case RunMode::Animation:
        {
            // Layer 3 is the complete Motion Matching / Pose Matching / strafe animation
            // layer; the PCMF-only variant remains available as the internal pcmf alias.
            // The lab keeps its own recorder/HUD; this session covers startup/exit so every
            // public demo run still lands in the automatic log tree.
            namespace Log = Cbl::Demo::Log;
            Log::Session session{};
            Log::SessionOptions options{};
            options.Mode = "animation-mm";
            options.Layer = "CBL Pure Animation Showcase";
            options.Arguments = AnimationArguments(argc, argv);
            options.ExecutablePath = (argc > 0 && argv[0] != nullptr) ? argv[0] : "";
            options.Enabled = true;
            options.CaptureInput = false;
            const bool logging{session.Begin(options)};
            if (logging)
            {
                session.Info("session", "start mode=animation-mm");
            }
            const int result{Cbl::Demo::RunAnimationLab(argc, argv, true)};
            Log::Summary summary{};
            summary.Result = (result == 0) ? "PASS" : "FAIL";
            summary.Note = (result == 0) ? "animation lab completed" : "animation lab failed";
            if (logging)
            {
                session.Finalize(summary);
                std::printf("DEMO_LOG directory=%s result=%s frames=0 ticks=0\n",
                            session.GetDirectory().c_str(),
                            summary.Result);
            }
            return result;
        }
        case RunMode::PcmfAnimation:
            return Cbl::Demo::RunPcmfLab(argc, argv, Cbl::Demo::ShowcaseLayer::Animation);
        case RunMode::Physics:
            return Cbl::Demo::RunPcmfLab(argc, argv, Cbl::Demo::ShowcaseLayer::Physics);
        case RunMode::Reference:
            return Cbl::Demo::RunAnimationLab(argc, argv, false);
        case RunMode::ReferenceAnimation:
            return Cbl::Demo::RunAnimationLab(argc, argv, true);
        case RunMode::Capsule:
            return RemoveFlag(argc, argv, "--headless") ? Cbl::Demo::RunPhysicsHeadless(argc, argv)
                                                        : Cbl::Demo::RunPhysicsVisual(argc, argv);
        case RunMode::Fused:
        default:
            return Cbl::Demo::RunPcmfLab(argc, argv, Cbl::Demo::ShowcaseLayer::Fused);
    }
}
