// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Main.cpp
 * @brief Single entry point: selects the fused, physics, or animation showcase layer.
 *
 * The launcher exposes only \c fused, \c physics, and \c animation (the PCMF
 * motion-field layer).
 *
 * 拆分产品曾经带来三个可执行文件、三套参数解析与三份 CMake 配方，代价是每个产品都
 * 要单独构建、单独记录启动路径。模式开关把"跑什么"从构建期移到运行期：一个二进制、
 * 一套依赖，用 \c --mode 选择。
 *
 * 模式开关由本文件消费：从 argv 摘掉 \c --mode <值> 之后，把剩余参数原样交给对应
 * 主循环，因此各模式的参数解析保持不变。
 */

#include <Modes.h>

#include <cstdio>
#include <cstring>

namespace
{
    enum class RunMode
    {
        /** Demo body: kernel + PCMF. */
        Fused,
        /** Pure animation: the PCMF motion-field layer with pose matching and strafe. */
        Animation,
        /** Pure physics: one PCMF primitive driven by the kernel. */
        Physics,
        /** Internal: PCMF-only animation layers used by the layer tests. */
        PcmfAnimation,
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
                    std::fprintf(stderr, "--mode requires a value: fused | physics | animation\n");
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

}  // namespace

int main(int argc, char** argv)
{
    // 默认 = 纯物理：目前只有纯物理层能完整交互，融合与纯动画层用 --mode 选择。
    RunMode mode{RunMode::Physics};
    if (!ConsumeMode(argc, argv, mode))
    {
        return 1;
    }

    switch (mode)
    {
        case RunMode::Animation:
        case RunMode::PcmfAnimation:
            // Layer 3 is the PCMF motion-field animation layer: manual 8-way
            // movement/strafe, pose matching, field blending and transitions.
            return Cbl::Demo::RunPcmfLab(argc, argv, Cbl::Demo::ShowcaseLayer::Animation);
        case RunMode::Physics:
            return Cbl::Demo::RunPcmfLab(argc, argv, Cbl::Demo::ShowcaseLayer::Physics);
        case RunMode::Fused:
        default:
            return Cbl::Demo::RunPcmfLab(argc, argv, Cbl::Demo::ShowcaseLayer::Fused);
    }
}
