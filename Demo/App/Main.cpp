// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Main.cpp
 * @brief 单一可执行入口：按 \c --mode 选择融合 / 纯动画 / PCMF 预览 / 纯物理主循环。
 *
 * 拆分产品曾经带来三个可执行文件、三套参数解析与三份 CMake 配方，代价是每个产品都
 * 要单独构建、单独记录启动路径。模式开关把"跑什么"从构建期移到运行期：一个二进制、
 * 一套依赖，用 \c --mode 选择。
 *
 * 模式开关由本文件消费：从 argv 摘掉 \c --mode <值> 之后，把剩余参数原样交给对应
 * 主循环，因此各模式的参数解析保持不变（\c --headless 仍由纯物理模式消费）。
 */

#include <Modes.h>

#include <cstdio>
#include <cstring>

namespace
{
    enum class RunMode
    {
        /** 融合 Demo（默认）：动画 Lab + CBL 内核位移层。 */
        Fused,
        /** 纯动画子集：动画 Lab 不驱动内核角色。 */
        Animation,
        /** PCMF 纯动画预览：最小 PCML 回环。 */
        Pcmf,
        Physics,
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
                    std::fprintf(stderr, "--mode requires a value: fused | animation | pcmf | physics\n");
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
                else if (std::strcmp(value, "pcmf") == 0)
                {
                    OutMode = RunMode::Pcmf;
                }
                else if (std::strcmp(value, "physics") == 0)
                {
                    OutMode = RunMode::Physics;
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
            return Cbl::Demo::RunAnimationLab(argc, argv, true);
        case RunMode::Pcmf:
            return Cbl::Demo::RunPcmfLab(argc, argv);
        case RunMode::Physics:
            return RemoveFlag(argc, argv, "--headless") ? Cbl::Demo::RunPhysicsHeadless(argc, argv)
                                                        : Cbl::Demo::RunPhysicsVisual(argc, argv);
        case RunMode::Fused:
        default:
            return Cbl::Demo::RunAnimationLab(argc, argv, false);
    }
}
