// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PhysicsLabVisualMain.cpp
 * @brief 物理 Lab 的可视化宿主：只画胶囊、探针、接触和参考世界，不加载 Anim。
 */

#include <PhysicsLab/Core/PhysicsLab.h>

#include <Demo/Kit/Core/Screenshot.h>
#include <Demo/Kit/Core/Window.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Scene/Camera.h>

#include <SDL3/SDL.h>
#include <glad/glad.h>

#include <glm/glm.hpp>

#include <imgui.h>
#include <backends/imgui_impl_opengl3.h>
#include <backends/imgui_impl_sdl3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{
    namespace Core = Cbl::Demo::Core;
    namespace Debug = Cbl::Demo::Debug;
    namespace Geometry = Cbl::Host::Geometry;
    namespace Host = Cbl::Host::Backend;
    namespace Kernel = Cbl::Kernel;
    namespace Lab = Cbl::Demo::PhysicsLab;
    namespace Math = Cbl::Demo::Math;
    namespace Scene = Cbl::Demo::Scene;

    constexpr float FixedDeltaSeconds{1.0F / 60.0F};
    constexpr int32_t PanelWidth{500};

    [[nodiscard]] Math::Vec3 ToDemo(const Geometry::KernelRaw3& InKernel) noexcept
    {
        // HostGeometry 的 KernelRaw3 是 1/2^24 m 的**原始整数**；不能直接喂给
        // Kernel::Math::DequantizePosition（后者吃 Q12 的 PositionScalar）。
        constexpr double rawToMeters{1.0 / 16777216.0};
        return Math::Vec3{static_cast<float>(static_cast<double>(InKernel.X) * rawToMeters),
                          static_cast<float>(static_cast<double>(InKernel.Y) * rawToMeters),
                          static_cast<float>(static_cast<double>(InKernel.Z) * rawToMeters)};
    }

    [[nodiscard]] Math::Vec3 ToDemo(const Kernel::Physics::CanonicalState& InState) noexcept
    {
        return Math::Vec3{static_cast<float>(Kernel::Math::DequantizePosition(InState.PositionX)),
                          static_cast<float>(Kernel::Math::DequantizePosition(InState.PositionY)),
                          static_cast<float>(Kernel::Math::DequantizePosition(InState.PositionZ))};
    }

    void DrawWireBox(Debug::DebugDraw& InOutDraw,
                     const Math::Vec3& InMin,
                     const Math::Vec3& InMax,
                     const Math::Vec3& InColor) noexcept
    {
        const Math::Vec3 corners[8]{{InMin.x, InMin.y, InMin.z},
                                    {InMax.x, InMin.y, InMin.z},
                                    {InMax.x, InMin.y, InMax.z},
                                    {InMin.x, InMin.y, InMax.z},
                                    {InMin.x, InMax.y, InMin.z},
                                    {InMax.x, InMax.y, InMin.z},
                                    {InMax.x, InMax.y, InMax.z},
                                    {InMin.x, InMax.y, InMax.z}};
        constexpr int32_t edges[12][2]{
            {0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
        for (const auto& edge : edges)
        {
            InOutDraw.AddLine(corners[edge[0]], corners[edge[1]], InColor);
        }
    }

    void DrawWireSphere(Debug::DebugDraw& InOutDraw,
                        const Math::Vec3& InCenter,
                        float InRadius,
                        const Math::Vec3& InColor) noexcept
    {
        constexpr int32_t segments{24};
        for (int32_t axis{0}; axis < 3; ++axis)
        {
            for (int32_t index{0}; index < segments; ++index)
            {
                const float a0{static_cast<float>(index) * 6.2831853F / static_cast<float>(segments)};
                const float a1{static_cast<float>(index + 1) * 6.2831853F / static_cast<float>(segments)};
                Math::Vec3 p0{};
                Math::Vec3 p1{};
                if (axis == 0)
                {
                    p0 = {InCenter.x, InCenter.y + (std::cos(a0) * InRadius), InCenter.z + (std::sin(a0) * InRadius)};
                    p1 = {InCenter.x, InCenter.y + (std::cos(a1) * InRadius), InCenter.z + (std::sin(a1) * InRadius)};
                }
                else if (axis == 1)
                {
                    p0 = {InCenter.x + (std::cos(a0) * InRadius), InCenter.y, InCenter.z + (std::sin(a0) * InRadius)};
                    p1 = {InCenter.x + (std::cos(a1) * InRadius), InCenter.y, InCenter.z + (std::sin(a1) * InRadius)};
                }
                else
                {
                    p0 = {InCenter.x + (std::cos(a0) * InRadius), InCenter.y + (std::sin(a0) * InRadius), InCenter.z};
                    p1 = {InCenter.x + (std::cos(a1) * InRadius), InCenter.y + (std::sin(a1) * InRadius), InCenter.z};
                }
                InOutDraw.AddLine(p0, p1, InColor);
            }
        }
    }

    void DrawGrid(Debug::DebugDraw& InOutDraw) noexcept
    {
        constexpr int32_t halfExtent{24};
        constexpr Math::Vec3 gridColor{0.20F, 0.23F, 0.27F};
        constexpr Math::Vec3 axisColor{0.35F, 0.55F, 0.45F};
        for (int32_t index{-halfExtent}; index <= halfExtent; ++index)
        {
            const float offset{static_cast<float>(index)};
            InOutDraw.AddLine({-static_cast<float>(halfExtent), offset, 0.0F},
                              {static_cast<float>(halfExtent), offset, 0.0F},
                              (index == 0) ? axisColor : gridColor);
            InOutDraw.AddLine({offset, -static_cast<float>(halfExtent), 0.0F},
                              {offset, static_cast<float>(halfExtent), 0.0F},
                              (index == 0) ? axisColor : gridColor);
        }
    }

    void DrawWorld(Debug::DebugDraw& InOutDraw, const Lab::PhysicsLabSession& InSession) noexcept
    {
        const Geometry::ReferenceWorld& world{InSession.World()};

        constexpr Math::Vec3 boxColor{0.50F, 0.47F, 0.40F};
        for (std::uint32_t index{0U}; index < world.BoxCount; ++index)
        {
            const Geometry::RefBox& box{world.Boxes[index]};
            const Math::Vec3 min{ToDemo(box.Min)};
            const Math::Vec3 max{ToDemo(box.Max)};
            // 地面盒（primitive 1）很大，用网格代替，避免画出覆盖整个视野的线框。
            if (box.Header.PrimitiveId == 1U)
            {
                continue;
            }
            DrawWireBox(InOutDraw, min, max, boxColor);
        }

        constexpr Math::Vec3 meshColor{0.70F, 0.55F, 0.35F};
        for (std::uint32_t index{0U}; index < world.TriangleCount; ++index)
        {
            const Geometry::RefTriangle& triangle{world.Triangles[index]};
            const Math::Vec3 a{ToDemo(triangle.A)};
            const Math::Vec3 b{ToDemo(triangle.B)};
            const Math::Vec3 c{ToDemo(triangle.C)};
            InOutDraw.AddLine(a, b, meshColor);
            InOutDraw.AddLine(b, c, meshColor);
            InOutDraw.AddLine(c, a, meshColor);
        }
    }

    void DrawCharacter(Debug::DebugDraw& InOutDraw, const Lab::PhysicsLabSession& InSession, bool InDrawProbes) noexcept
    {
        const Host::DemoHostCharacter& character{InSession.Character()};
        const Math::Vec3 statePosition{ToDemo(character.State)};
        constexpr Math::Vec3 bodyColor{0.35F, 0.75F, 1.0F};
        constexpr Math::Vec3 probeColor{0.90F, 0.65F, 0.25F};
        constexpr Math::Vec3 forwardColor{0.95F, 0.85F, 0.30F};
        constexpr Math::Vec3 velocityColor{0.30F, 0.95F, 0.55F};

        // 状态位置 + 身体胶囊的近似线框。
        InOutDraw.AddCross(statePosition, 0.12F, bodyColor);
        InOutDraw.AddLine({statePosition.x, statePosition.y, statePosition.z - 0.9F},
                          {statePosition.x, statePosition.y, statePosition.z + 0.9F},
                          bodyColor);
        for (int32_t ring{0}; ring < 3; ++ring)
        {
            const float height{statePosition.z - 0.9F + (static_cast<float>(ring) * 0.9F)};
            DrawWireSphere(InOutDraw, {statePosition.x, statePosition.y, height}, 0.3F, bodyColor);
        }

        if (InDrawProbes)
        {
            const Host::DemoHostCharacterConfig& config{InSession.HostConfig()};
            for (std::uint32_t index{0U}; index < config.ProbeCount; ++index)
            {
                const Host::DemoContactProbe& probe{config.Probes[index]};
                const Math::Vec3 center{statePosition + ToDemo(probe.Offset)};
                if (probe.Shape == Kernel::Contacts::ShapeKind::Sphere)
                {
                    DrawWireSphere(InOutDraw,
                                   center,
                                   static_cast<float>(Kernel::Math::DequantizePosition(probe.RadiusRaw)),
                                   probeColor);
                }
                else if (probe.Shape == Kernel::Contacts::ShapeKind::Capsule)
                {
                    const float radius{static_cast<float>(Kernel::Math::DequantizePosition(probe.RadiusRaw))};
                    const float halfHeight{
                        static_cast<float>(Kernel::Math::DequantizePosition(probe.CapsuleHalfHeightRaw))};
                    DrawWireSphere(InOutDraw, {center.x, center.y, center.z - halfHeight}, radius, probeColor);
                    DrawWireSphere(InOutDraw, {center.x, center.y, center.z + halfHeight}, radius, probeColor);
                    InOutDraw.AddLine({center.x, center.y, center.z - halfHeight},
                                      {center.x, center.y, center.z + halfHeight},
                                      probeColor);
                }
            }
        }

        constexpr Math::Vec3 supportColor{0.35F, 1.0F, 0.55F};
        const Host::DemoSubBodySupportTable& support{character.SubBodySupport};
        for (std::uint32_t index{0U}; index < support.Count; ++index)
        {
            const Host::DemoSubBodySupport& entry{support.Entries[index]};
            if (entry.HasSupport == 0U)
            {
                continue;
            }
            const Math::Vec3 origin{ToDemo(entry.Origin)};
            const Math::Vec3 point{ToDemo(entry.Point)};
            InOutDraw.AddLine(origin, point, supportColor);
            InOutDraw.AddCross(point, 0.08F, supportColor);
        }

        const Math::Vec3 forward{1.0F, 0.0F, 0.0F};
        InOutDraw.AddArrow({statePosition.x, statePosition.y, 0.08F},
                           {statePosition.x + forward.x, statePosition.y, 0.08F},
                           forwardColor,
                           0.12F);
        const Kernel::Physics::VelocityVector velocity{Kernel::Physics::GetVelocity(character.State)};
        const Math::Vec3 velocityDemo{static_cast<float>(velocity.X), static_cast<float>(velocity.Y), 0.0F};
        if (glm::length(velocityDemo) > 0.05F)
        {
            InOutDraw.AddArrow({statePosition.x, statePosition.y, 0.12F},
                               {statePosition.x + velocityDemo.x, statePosition.y + velocityDemo.y, 0.12F},
                               velocityColor,
                               0.10F);
        }
    }

    struct VisualOptions
    {
        Lab::PhysicsScenario Scenario{Lab::PhysicsScenario::WalkForward};
        Lab::PhysicsWorldKind World{Lab::PhysicsWorldKind::Flat};
        bool WorldExplicit{false};
        int32_t FrameLimit{0};
        bool Hidden{false};
        const char* ScreenshotPath{nullptr};
    };

    [[nodiscard]] bool ParseWorld(const char* InText, Lab::PhysicsWorldKind& OutWorld) noexcept
    {
        if (std::strcmp(InText, "flat") == 0)
        {
            OutWorld = Lab::PhysicsWorldKind::Flat;
            return true;
        }
        if (std::strcmp(InText, "slope") == 0)
        {
            OutWorld = Lab::PhysicsWorldKind::Slope;
            return true;
        }
        if (std::strcmp(InText, "stairs") == 0)
        {
            OutWorld = Lab::PhysicsWorldKind::Stairs;
            return true;
        }
        return false;
    }

    [[nodiscard]] bool ParseOptions(int argc, char** argv, VisualOptions& OutOptions) noexcept
    {
        for (int index{1}; index < argc; ++index)
        {
            const char* argument{argv[index]};
            if ((std::strcmp(argument, "--scenario") == 0) && ((index + 1) < argc))
            {
                if (!Lab::ParsePhysicsScenario(argv[++index], OutOptions.Scenario))
                {
                    return false;
                }
                continue;
            }
            if ((std::strcmp(argument, "--world") == 0) && ((index + 1) < argc))
            {
                if (!ParseWorld(argv[++index], OutOptions.World))
                {
                    return false;
                }
                OutOptions.WorldExplicit = true;
                continue;
            }
            if ((std::strcmp(argument, "--frames") == 0) && ((index + 1) < argc))
            {
                OutOptions.FrameLimit = std::max(0, std::atoi(argv[++index]));
                continue;
            }
            if (std::strcmp(argument, "--hidden") == 0)
            {
                OutOptions.Hidden = true;
                continue;
            }
            if ((std::strcmp(argument, "--screenshot") == 0) && ((index + 1) < argc))
            {
                OutOptions.ScreenshotPath = argv[++index];
                continue;
            }
            std::fprintf(stderr, "unknown argument: %s\n", argument);
            return false;
        }
        if (!OutOptions.WorldExplicit)
        {
            if (OutOptions.Scenario == Lab::PhysicsScenario::Slope)
            {
                OutOptions.World = Lab::PhysicsWorldKind::Slope;
            }
            else if (OutOptions.Scenario == Lab::PhysicsScenario::Stairs)
            {
                OutOptions.World = Lab::PhysicsWorldKind::Stairs;
            }
        }
        return true;
    }

    [[nodiscard]] bool IsManualInput(const bool* InKeys) noexcept
    {
        return InKeys[SDL_SCANCODE_W] || InKeys[SDL_SCANCODE_A] || InKeys[SDL_SCANCODE_S] || InKeys[SDL_SCANCODE_D];
    }

    [[nodiscard]] Lab::PhysicsLabInput ReadManualInput(const bool* InKeys) noexcept
    {
        Lab::PhysicsLabInput input{};
        input.ForwardAxis = (InKeys[SDL_SCANCODE_W] ? 1.0 : 0.0) - (InKeys[SDL_SCANCODE_S] ? 1.0 : 0.0);
        input.RightAxis = (InKeys[SDL_SCANCODE_D] ? 1.0 : 0.0) - (InKeys[SDL_SCANCODE_A] ? 1.0 : 0.0);
        input.Sprint = InKeys[SDL_SCANCODE_LSHIFT] || InKeys[SDL_SCANCODE_RSHIFT];
        return input;
    }

    void ResetWithScenario(Lab::PhysicsLabSession& InOutSession,
                           Lab::PhysicsScenario InScenario,
                           Lab::PhysicsWorldKind& InOutWorld,
                           std::uint64_t& OutTick) noexcept
    {
        Lab::PhysicsWorldKind world{Lab::PhysicsWorldKind::Flat};
        if (InScenario == Lab::PhysicsScenario::Slope)
        {
            world = Lab::PhysicsWorldKind::Slope;
        }
        else if (InScenario == Lab::PhysicsScenario::Stairs)
        {
            world = Lab::PhysicsWorldKind::Stairs;
        }
        if (world != InOutWorld)
        {
            Lab::PhysicsLabConfig config{};
            config.World = world;
            (void)InOutSession.Initialize(config);
            InOutWorld = world;
        }
        else
        {
            InOutSession.Reset();
        }
        OutTick = 0U;
    }
}  // namespace

namespace Cbl::Demo
{
    int RunPhysicsVisual(int argc, char** argv)
    {
        VisualOptions options{};
        if (!ParseOptions(argc, argv, options))
        {
            std::fprintf(stderr,
                         "usage: CBLPhysicsLabVisual [--scenario "
                         "idle|walk|strafe_left|strafe_right|turn|stop|slope|stairs] [--world flat|slope|stairs]\n");
            return 2;
        }

        Lab::PhysicsLabConfig config{};
        config.World = options.World;
        Lab::PhysicsLabSession session{};
        if (!session.Initialize(config))
        {
            std::fprintf(stderr, "physics lab initialization failed\n");
            return 1;
        }

        Core::WindowConfig windowConfig{};
        windowConfig.Title = "CBL Physics Lab - Physics Only";
        windowConfig.Width = 1280;
        windowConfig.Height = 720;
        windowConfig.Hidden = options.Hidden;
        windowConfig.VSync = true;
        Core::Window window{windowConfig};
        if (!window.IsValid())
        {
            std::fprintf(stderr, "window/OpenGL initialization failed\n");
            return 1;
        }

        Debug::DebugDraw draw{};
        if (!draw.Initialize())
        {
            std::fprintf(stderr, "debug draw initialization failed\n");
            return 1;
        }

        IMGUI_CHECKVERSION();
        if (ImGui::CreateContext() == nullptr)
        {
            std::fprintf(stderr, "ImGui context creation failed\n");
            return 1;
        }
        ImGui::GetIO().IniFilename = nullptr;
        ImGui::StyleColorsDark();
        if (!ImGui_ImplSDL3_InitForOpenGL(window.GetHandle(), SDL_GL_GetCurrentContext()))
        {
            std::fprintf(stderr, "ImGui SDL3 backend initialization failed\n");
            ImGui::DestroyContext();
            return 1;
        }
        if (!ImGui_ImplOpenGL3_Init())
        {
            std::fprintf(stderr, "ImGui OpenGL3 backend initialization failed\n");
            ImGui_ImplSDL3_Shutdown();
            ImGui::DestroyContext();
            return 1;
        }

        Scene::Camera camera{};
        camera.SetDistance(8.0F);
        camera.SetFrame(Scene::CameraFrame::ZUp);
        // 角色前进方向是 +X；相机放在 -X 后方，才能看到前方的台阶 / 斜坡。
        camera.SetOrbitAngles(3.14159265F, 0.28F);
        camera.SetTarget({0.0F, 0.0F, 1.0F});

        Lab::PhysicsScenario scenario{options.Scenario};
        Lab::PhysicsWorldKind world{options.World};
        std::uint64_t tick{0U};
        bool paused{false};
        bool drawProbes{true};
        bool showHud{true};
        bool running{true};
        int32_t renderedFrames{0};
        float accumulator{0.0F};
        std::uint64_t previousCounter{SDL_GetPerformanceCounter()};

        while (running)
        {
            SDL_Event event{};
            while (SDL_PollEvent(&event))
            {
                (void)ImGui_ImplSDL3_ProcessEvent(&event);
                if (event.type == SDL_EVENT_QUIT)
                {
                    running = false;
                }
                else if ((event.type == SDL_EVENT_KEY_DOWN) && (event.key.repeat == 0))
                {
                    if (event.key.key == SDLK_ESCAPE)
                    {
                        running = false;
                    }
                    else if (event.key.key == SDLK_SPACE)
                    {
                        paused = !paused;
                    }
                    else if (event.key.key == SDLK_PERIOD)
                    {
                        paused = true;
                    }
                    else if (event.key.key == SDLK_R)
                    {
                        ResetWithScenario(session, scenario, world, tick);
                    }
                    else if (event.key.key == SDLK_F1)
                    {
                        showHud = !showHud;
                    }
                    else if (event.key.key == SDLK_F2)
                    {
                        drawProbes = !drawProbes;
                    }
                    else if ((event.key.key >= SDLK_1) && (event.key.key <= SDLK_8))
                    {
                        const auto index{static_cast<std::uint8_t>(event.key.key - SDLK_1)};
                        scenario = static_cast<Lab::PhysicsScenario>(index);
                        ResetWithScenario(session, scenario, world, tick);
                    }
                }
                else if (event.type == SDL_EVENT_MOUSE_MOTION && !ImGui::GetIO().WantCaptureMouse &&
                         (SDL_GetMouseState(nullptr, nullptr) & SDL_BUTTON_LMASK) != 0U)
                {
                    camera.Orbit(static_cast<float>(event.motion.xrel) * 0.006F,
                                 static_cast<float>(event.motion.yrel) * 0.006F);
                }
                else if (event.type == SDL_EVENT_MOUSE_WHEEL && !ImGui::GetIO().WantCaptureMouse)
                {
                    camera.Zoom(1.0F + (event.wheel.y * 0.10F));
                }
            }

            const std::uint64_t now{SDL_GetPerformanceCounter()};
            const float deltaSeconds{static_cast<float>(now - previousCounter) /
                                     static_cast<float>(SDL_GetPerformanceFrequency())};
            previousCounter = now;
            accumulator += std::clamp(deltaSeconds, 0.0F, 0.1F);

            const bool* keys{SDL_GetKeyboardState(nullptr)};
            const bool manual{IsManualInput(keys)};
            std::uint32_t steps{0U};
            while ((accumulator >= FixedDeltaSeconds) && (steps < 8U))
            {
                accumulator -= FixedDeltaSeconds;
                if (!paused)
                {
                    Lab::PhysicsLabInput input{manual
                                                   ? ReadManualInput(keys)
                                                   : Lab::SampleScenario(scenario, static_cast<std::uint32_t>(tick))};
                    session.Step(input);
                    ++tick;
                }
                ++steps;
            }

            const Math::Vec3 characterDemo{ToDemo(session.Character().State)};
            camera.SetTarget({characterDemo.x, characterDemo.y, characterDemo.z});

            int width{0};
            int height{0};
            SDL_GetWindowSizeInPixels(window.GetHandle(), &width, &height);
            glViewport(0, 0, std::max(width, 1), std::max(height, 1));
            glClearColor(0.055F, 0.065F, 0.085F, 1.0F);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glEnable(GL_DEPTH_TEST);

            const Math::Mat4 viewProjection{camera.GetProjectionMatrix(static_cast<float>(std::max(width, 1)) /
                                                                       static_cast<float>(std::max(height, 1))) *
                                            camera.GetViewMatrix()};
            draw.BeginFrame();
            draw.SetDepthTestEnabled(true);
            DrawGrid(draw);
            DrawWorld(draw, session);
            DrawCharacter(draw, session, drawProbes);
            draw.Submit(viewProjection);

            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplSDL3_NewFrame();
            ImGui::NewFrame();
            if (showHud)
            {
                ImGui::SetNextWindowPos(ImVec2(12.0F, 12.0F), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowSize(ImVec2(static_cast<float>(PanelWidth), 0.0F), ImGuiCond_FirstUseEver);
                ImGui::Begin("CBL Physics Lab");
                const Lab::PhysicsLabReport& report{session.Report()};
                ImGui::Text(
                    "Scenario: %s   World: %s", Lab::PhysicsScenarioName(scenario), Lab::PhysicsWorldName(world));
                ImGui::Text("Tick: %llu   %s", static_cast<unsigned long long>(tick), paused ? "PAUSED" : "running");
                ImGui::Separator();
                ImGui::Text("Position: %.3f, %.3f, %.3f", report.PositionX, report.PositionY, report.PositionZ);
                ImGui::Text("Speed: %.3f m/s   Grounded: %s", report.SpeedMps, report.Grounded ? "yes" : "no");
                ImGui::Text("Contacts: %u   Shape sweeps: %u", report.ContactCount, report.ShapeSweepCount);
                ImGui::Text("World boxes: %u   triangles: %u", session.World().BoxCount, session.World().TriangleCount);
                ImGui::Text("StateHash: %016llX", static_cast<unsigned long long>(report.StateHash));
                ImGui::Separator();
                if (ImGui::Button("Walk"))
                {
                    scenario = Lab::PhysicsScenario::WalkForward;
                    ResetWithScenario(session, scenario, world, tick);
                }
                ImGui::SameLine();
                if (ImGui::Button("Strafe L"))
                {
                    scenario = Lab::PhysicsScenario::StrafeLeft;
                    ResetWithScenario(session, scenario, world, tick);
                }
                ImGui::SameLine();
                if (ImGui::Button("Strafe R"))
                {
                    scenario = Lab::PhysicsScenario::StrafeRight;
                    ResetWithScenario(session, scenario, world, tick);
                }
                if (ImGui::Button("Stop"))
                {
                    scenario = Lab::PhysicsScenario::Stop;
                    ResetWithScenario(session, scenario, world, tick);
                }
                ImGui::SameLine();
                if (ImGui::Button("Slope"))
                {
                    scenario = Lab::PhysicsScenario::Slope;
                    ResetWithScenario(session, scenario, world, tick);
                }
                ImGui::SameLine();
                if (ImGui::Button("Stairs"))
                {
                    scenario = Lab::PhysicsScenario::Stairs;
                    ResetWithScenario(session, scenario, world, tick);
                }
                ImGui::Separator();
                ImGui::TextWrapped("WASD move  Shift sprint  Space pause  . step  R reset");
                ImGui::TextWrapped("1..8 scenario  F1 HUD  F2 probes  mouse drag orbit  wheel zoom");
                ImGui::End();
            }
            ImGui::Render();
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            ++renderedFrames;
            const bool finish{(options.FrameLimit > 0) && (renderedFrames >= options.FrameLimit)};
            if ((options.ScreenshotPath != nullptr) && finish)
            {
                if (!Core::CaptureScreenshot(options.ScreenshotPath, width, height))
                {
                    std::fprintf(stderr, "screenshot failed: %s\n", options.ScreenshotPath);
                    running = false;
                    continue;
                }
            }
            window.SwapBuffers();
            if (finish)
            {
                running = false;
            }
        }

        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        return 0;
    }
}  // namespace Cbl::Demo
