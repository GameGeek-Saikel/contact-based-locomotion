# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Demo/CMakeLists.txt
# @brief 3D 测试场景 Demo：SDL3 + OpenGL + cgltf。

include(FetchContent)

# ===== SDL3 =====
set(SDL_SHARED OFF CACHE BOOL "" FORCE)
set(SDL_STATIC ON CACHE BOOL "" FORCE)
set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
set(SDL_TESTS OFF CACHE BOOL "" FORCE)
set(SDL_EXAMPLES OFF CACHE BOOL "" FORCE)
set(SDL_INSTALL OFF CACHE BOOL "" FORCE)

FetchContent_Declare(SDL3
    GIT_REPOSITORY ${CBL_SDL3_REPOSITORY}
    GIT_TAG        ${CBL_SDL3_TAG}
    GIT_SHALLOW    TRUE
)

# ===== cgltf（单头文件 glTF 2.0 解析器）=====
FetchContent_Declare(cgltf
    GIT_REPOSITORY ${CBL_CGLTF_REPOSITORY}
    GIT_TAG        ${CBL_CGLTF_TAG}
    GIT_SHALLOW    TRUE
)

# ===== stb（单头文件工具库，此处只用 stb_image_write）=====
FetchContent_Declare(stb
    GIT_REPOSITORY ${CBL_STB_REPOSITORY}
    GIT_TAG        ${CBL_STB_TAG}
    GIT_SHALLOW    FALSE
)

# ===== glm（数学，header-only）=====
set(GLM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLM_BUILD_LIBRARY OFF CACHE BOOL "" FORCE)
set(GLM_BUILD_INSTALL OFF CACHE BOOL "" FORCE)

FetchContent_Declare(glm
    GIT_REPOSITORY ${CBL_GLM_REPOSITORY}
    GIT_TAG        ${CBL_GLM_TAG}
    GIT_SHALLOW    TRUE
)

# ===== Dear ImGui（调试 HUD）=====
FetchContent_Declare(imgui
    GIT_REPOSITORY ${CBL_IMGUI_REPOSITORY}
    GIT_TAG        ${CBL_IMGUI_TAG}
    GIT_SHALLOW    TRUE
)

# ===== glad（OpenGL 加载器；配置期由上游生成器产出，仓库不保存生成产物）=====
# glad 0.1.36 是纯 Python 且无第三方依赖，直接以上游源码树运行即可，不需要 pip 或虚拟环境。
# SOURCE_SUBDIR 指向包内数据目录：那里没有 CMakeLists.txt，上游工程因此不会被加进构建。
FetchContent_Declare(glad
    GIT_REPOSITORY ${CBL_GLAD_REPOSITORY}
    GIT_TAG        ${CBL_GLAD_TAG}
    GIT_SHALLOW    TRUE
    SOURCE_SUBDIR  glad/files
)

FetchContent_MakeAvailable(SDL3 cgltf glm stb imgui glad)

# ===== glad（OpenGL 加载器；配置期生成，仓库不保存生成产物）=====
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(CBL_GLAD_OUT "${CMAKE_CURRENT_BINARY_DIR}/glad")
set(CBL_GLAD_C "${CBL_GLAD_OUT}/src/glad.c")
set(CBL_GLAD_H "${CBL_GLAD_OUT}/include/glad/glad.h")
set(CBL_GLAD_KHR "${CBL_GLAD_OUT}/include/KHR/khrplatform.h")
# PYTHONUTF8=1 不是保险措施，而是必需项：glad 0.1.36 以文本模式、且不指定编码打开自带的 gl.xml，
# 而该文件带 UTF-8 BOM。在 ANSI 代码页不是 UTF-8 的 Windows（例如 CI runner 的 cp1252）上，BOM 会被
# 解码成「ï»¿」，expat 随即在第 1 行第 1 列报 not well-formed。强制 UTF-8 模式后与本地结果逐字节一致。
add_custom_command(
    OUTPUT "${CBL_GLAD_C}" "${CBL_GLAD_H}" "${CBL_GLAD_KHR}"
    COMMAND ${CMAKE_COMMAND} -E env "PYTHONPATH=${glad_SOURCE_DIR}" PYTHONUTF8=1
            "${Python3_EXECUTABLE}" -m glad
            --api gl=3.3 --profile core --reproducible
            --out-path "${CBL_GLAD_OUT}" --generator c
    COMMENT "生成 OpenGL 3.3 core 加载器（glad ${CBL_GLAD_TAG}）"
    VERBATIM
)
add_custom_target(CBLGladGenerate DEPENDS "${CBL_GLAD_C}" "${CBL_GLAD_H}" "${CBL_GLAD_KHR}")
add_library(CBLGlad STATIC "${CBL_GLAD_C}")
add_dependencies(CBLGlad CBLGladGenerate)
# SYSTEM：生成的 glad / KHR 头是第三方产物（KHR/khrplatform.h 在 MSVC 分支下使用
# __int32 / __int64 扩展），不得套用本项目的 -Wpedantic / -Werror 警告门禁。
# 与其它 FetchContent 依赖（cnl / xxhash）同口径，它们在 MSVC 下经 /external:I 隔离。
target_include_directories(CBLGlad SYSTEM PUBLIC "${CBL_GLAD_OUT}/include")

# ImGui 为第三方源码，不套用本项目的警告门禁。
add_library(CBLImGui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)

target_include_directories(CBLImGui SYSTEM
    PUBLIC ${imgui_SOURCE_DIR}
    PUBLIC ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(CBLImGui PUBLIC SDL3::SDL3)

# ===== 宿主支撑库 =====
#
# 窗口、OpenGL 封装、渲染器、场景与调试绘制由三个可执行文件共用
# （CBLDemo / CBLAnimationLab / CBLPhysicsLabVisual）。放在一个静态库里而不是把
# 同一批源文件在三个目标里各写一遍：新增一个渲染文件只改一处，且每个源文件只编译一次。
#
# 该库**不得**依赖内核、动画或协同层：CBLAnimationLab 与 CBLPhysicsLabVisual 的
# 链接闭包断言禁止 Kernel / Animation / MotionCoupling，公共支撑库一旦牵连其中，
# 那条断言就会在下游目标上失败。
add_library(CBLDemoKitSettings INTERFACE)

# 使用标准 C 运行库接口（std::fopen 等）而非 MSVC 专有安全版本。
# glm 默认构造不初始化；手册 3.13.2 要求对象始终初始化。
target_compile_definitions(CBLDemoKitSettings INTERFACE
    _CRT_SECURE_NO_WARNINGS
    GLM_FORCE_CTOR_INIT
    GLM_ENABLE_EXPERIMENTAL
)

# 共享头以仓库根为包含根：<Demo/Kit/...>、<Demo/Animation/...>、<Demo/Asset/...>。
target_include_directories(CBLDemoKitSettings INTERFACE
    ${CMAKE_SOURCE_DIR}
)

# cgltf / stb 是第三方单头库：它们在 MSVC 分支下使用 __int64 / _ftelli64 等扩展，
# 不得套用本项目的 -Wpedantic / -Werror 门禁，因此单独以 SYSTEM 包含。
target_include_directories(CBLDemoKitSettings SYSTEM INTERFACE
    ${cgltf_SOURCE_DIR}
    ${stb_SOURCE_DIR}
)

target_link_libraries(CBLDemoKitSettings INTERFACE
    SDL3::SDL3
    glm::glm
    CBLGlad
    CBLImGui
)

add_library(CBLDemoKit STATIC
    Kit/Core/Screenshot.cpp
    Kit/Core/Window.cpp
    Kit/Debug/DebugDraw.cpp
    Kit/Log/DemoLog.cpp
    Kit/Render/ImageWriter.cpp
    Kit/Render/Mesh.cpp
    Kit/Render/MeshBuilder.cpp
    Kit/Render/SceneRenderer.cpp
    Kit/Render/Shader.cpp
    Kit/Render/SkinnedModel.cpp
    Kit/Scene/Camera.cpp
    Kit/Scene/SceneCollision.cpp
    Kit/Scene/TestCourse.cpp
    Kit/Scene/TestScene.cpp
)
target_link_libraries(CBLDemoKit PUBLIC CBLDemoKitSettings)
cbl_apply_host_settings(CBLDemoKit)

# CBLDemo 的包含目录与编译定义收敛到一个接口目标，供可执行文件与检查目标共用。
# 只在 Demo 本体需要的依赖（资产目录、内核、动画、协同桥）留在这里，不下沉到 CBLDemoKit。
add_library(CBLDemoSettings INTERFACE)

target_compile_definitions(CBLDemoSettings INTERFACE
    CBL_DEMO_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/Assets"
)
target_link_libraries(CBLDemoSettings INTERFACE CBLDemoKit)

# 可执行文件内部头用短路径（<AnimationLab/Lab/LabState.h>、<PhysicsLab/Core/PhysicsLab.h>），
# 由 Demo/App 这一个私有根提供；头文件自包含探针共用本接口目标。
target_include_directories(CBLDemoSettings INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/App
)

# 宿主参考几何适配器（Demo/Reference/Host/Geometry）依赖内核接触契约：Demo 的包含根与头文件自包含探针
# 都必须能看到 <Cbl/...>，因此把适配器目标（它 PUBLIC 传播 CBL::Kernel 与自身包含根）
# 挂到公共设置上。这会顺带把内核链进 CBLDemo——正是端到端示例需要的。
if(TARGET CBL::HostGeometry)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::HostGeometry)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL_BUILD_KERNEL=ON：Demo/Reference/Host/Geometry 参考适配器依赖内核。")
endif()

# 无引擎宿主后端（Demo/Reference/Host/Backend）：把内核驱动角色的闭环接进场景。
if(TARGET CBL::HostBackend)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::HostBackend)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL::HostBackend（CBL_BUILD_KERNEL=ON）。")
endif()

# 动画运行时 + 协同桥：Demo 是参考宿主，运行时本体在 Animation/；协同桥（Bridge/）把
# 动画查询/报告与内核契约互转，融合档每 tick 走一次对账（--trace-coupling 可观测）。
if(TARGET CBL::MotionCoupling)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::MotionCoupling CBL::Coupling)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL::MotionCoupling（CBL_BUILD_ANIMATION 与 CBL_BUILD_KERNEL）。")
endif()

# ===== 唯一的 Demo 可执行文件 =====
# 一个二进制、三个重写的展示层（fused / physics / animation），外加借用参考模式。
# 三个产品曾经各自成目标（CBLDemo / CBLAnimationLab / CBLPhysicsLabVisual），代价是三份
# 源清单、三套参数解析和三个启动路径；模式移到运行期后只有一个目标。
if(NOT TARGET CBL::Pcml)
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL_BUILD_PCMF=ON：--mode pcmf 与最小 PCML 回环由 Demo 链接。")
endif()

add_executable(CBLDemo
    App/Main.cpp
    App/AnimationLab/Visual/AnimationLabMain.cpp
    App/AnimationLab/Visual/LabDebugUi.cpp
    App/AnimationLab/Lab/LabAnimation.cpp
    App/AnimationLab/Lab/LabDebugControls.cpp
    App/AnimationLab/Lab/LabFootGrounding.cpp
    App/AnimationLab/Lab/LabKernel.cpp
    App/AnimationLab/Lab/LabMovement.cpp
    App/AnimationLab/Lab/LabProbesContact.cpp
    App/AnimationLab/Lab/LabProbesFused.cpp
    App/AnimationLab/Lab/LabProbesLocomotion.cpp
    App/AnimationLab/Lab/LabProbesTerrain.cpp
    App/AnimationLab/Lab/LabQuery.cpp
    App/AnimationLab/Lab/LabRecording.cpp
    App/AnimationLab/Lab/LabSprint.cpp
    App/AnimationLab/Lab/LabTick.cpp
    App/AnimationLab/Lab/LabTuning.cpp
    App/PhysicsLab/Visual/PhysicsLabVisualMain.cpp
    App/PhysicsLab/Core/PhysicsLabMain.cpp
    App/PcmfLab/UalPreview.cpp
    App/PcmfLab/Visual/PcmfLabMain.cpp
    Animation/AnimationPlayer.cpp
    Animation/ClipAnalysis.cpp
    Animation/FootProbeFit.cpp
    Animation/MotionAdapter.cpp
    Asset/GltfLoader.cpp
)

cbl_apply_host_settings(CBLDemo)
target_link_libraries(CBLDemo PRIVATE CBLDemoSettings CBL::PhysicsLabCore CBL::Pcml CBL::ReferenceImpulse)

if(WIN32)
    target_link_libraries(CBLDemo PRIVATE opengl32)
endif()

# 各模式的冒烟与探针用例：统一经 CBLDemo 以 --mode 运行。
    if(CBL_BUILD_TESTS)
        # 逐片段逐腿发力调参的纯宿主侧回归：不加载资产、不开窗口，验证默认值/重置与连接性过滤。
        add_executable(CBLDemoLabTuningTests
            ${CMAKE_SOURCE_DIR}/Test/Demo/LabTuningTest.cpp
            App/AnimationLab/Lab/LabTuning.cpp
        )
        cbl_apply_host_settings(CBLDemoLabTuningTests)
        target_link_libraries(CBLDemoLabTuningTests PRIVATE CBLDemoSettings)
        cbl_link_googletest(CBLDemoLabTuningTests "demo")

        add_test(NAME CBLPcmfPreviewHeadlessSmoke
            COMMAND CBLDemo --mode pcmf --headless --frames 10)
        set_tests_properties(CBLPcmfPreviewHeadlessSmoke PROPERTIES LABELS "pcmf;demo")

        add_test(NAME CBLPcmfFusedHeadlessSmoke
            COMMAND CBLDemo --mode fused --headless --frames 90 --terrain course)
        set_tests_properties(CBLPcmfFusedHeadlessSmoke PROPERTIES LABELS "pcmf;demo;fused")

        add_test(NAME CBLUalPhysicsHeadlessSmoke
            COMMAND CBLDemo --mode physics --headless --frames 90 --terrain stairs)
        set_tests_properties(CBLUalPhysicsHeadlessSmoke PROPERTIES LABELS "ual;demo;physics")

        # The pure-physics layer opens on endless flat ground with Walk_Fwd_Loop: a bare
        # --mode physics run must report that terrain, animation, and source clip.
        add_test(NAME CBLUalPhysicsDefaultShowcase
            COMMAND CBLDemo --mode physics --headless --frames 90)
        set_tests_properties(CBLUalPhysicsDefaultShowcase PROPERTIES LABELS "ual;demo;physics;terrain"
            PASS_REGULAR_EXPRESSION "terrain=flat primitive=1 anim=Walk_Fwd_Loop clip=Walk_Fwd_Loop")

        # Pure-physics per-animation showcase: every preset must advance indefinitely
        # along its authored direction on the endless slope and flat ground.
        add_test(NAME CBLUalPhysicsInfiniteSlope
            COMMAND CBLDemo --mode physics --headless --frames 120 --terrain slope --primitive 1)
        set_tests_properties(CBLUalPhysicsInfiniteSlope PROPERTIES LABELS "ual;demo;physics;terrain")

        add_test(NAME CBLUalPhysicsWalkBack
            COMMAND CBLDemo --mode physics --headless --frames 60 --terrain flat --primitive 2)
        set_tests_properties(CBLUalPhysicsWalkBack PROPERTIES LABELS "ual;demo;physics")

        # A one-shot Enter clip must play from its first frame when selected, reach its last
        # frame exactly at the authored duration, and hold that frame with the body at rest.
        # Jog_Fwd_Enter is 0.9 s (54 ticks); the phase must go 0 -> 1 and the hold must be
        # inert instead of coasting on the previous velocity.
        add_test(NAME CBLUalPhysicsEnterPlays
            COMMAND CBLDemo --mode physics --headless --frames 90 --primitive 23)
        set_tests_properties(CBLUalPhysicsEnterPlays PROPERTIES LABELS "ual;demo;physics"
            PASS_REGULAR_EXPRESSION "pcml-clip primitive=23 clip=Jog_Fwd_Enter .*first_phase=0\.0000 .*last_phase=1\.0000 hold_tick=54 speed=0\.000")

        # Layer 3 is the PCMF motion-field layer with pose matching and strafe.
        add_test(NAME CBLDemoAnimationField
            COMMAND CBLDemo --mode animation --headless --frames 180 --terrain flat)
        set_tests_properties(CBLDemoAnimationField PROPERTIES LABELS "demo;animation"
            PASS_REGULAR_EXPRESSION "pcml-headless")

        # Layer 2 streams its infinite stairs window around the advancing body.
        add_test(NAME CBLPcmfInfiniteStairs
            COMMAND CBLDemo --mode physics --headless --frames 120 --terrain stairs)
        set_tests_properties(CBLPcmfInfiniteStairs PROPERTIES LABELS "demo;physics;terrain"
            PASS_REGULAR_EXPRESSION "pcml-headless")

        # Pure-animation blending presets: the blended field must run without a kernel.
        add_test(NAME CBLUalAnimationBlendPreset
            COMMAND CBLDemo --mode pcmf --headless --frames 180 --terrain flat --preset 1)
        set_tests_properties(CBLUalAnimationBlendPreset PROPERTIES LABELS "ual;demo;animation")

        add_test(NAME CBLUalAnimationDirectionSweep
            COMMAND CBLDemo --mode pcmf --headless --frames 180 --terrain course --preset 2)
        set_tests_properties(CBLUalAnimationDirectionSweep PROPERTIES LABELS "ual;demo;animation")

        # Retarget gate: the rendered UAL skin and the PCMF FK must describe the same pose.
        add_test(NAME CBLUalRetargetAlign
            COMMAND CBLDemo --mode pcmf --headless --frames 120 --align-limit 0.05)
        set_tests_properties(CBLUalRetargetAlign PROPERTIES LABELS "ual;demo;animation")

        # Run log self-test: demo.log/input.log/ticks.csv must be complete and error-free.
        add_test(NAME CBLDemoLogSelfTest
            COMMAND CBLDemo --mode physics --headless --frames 60 --terrain flat
                    --log-dir "${CMAKE_CURRENT_BINARY_DIR}/logs-test" --log-selftest)
        set_tests_properties(CBLDemoLogSelfTest PROPERTIES LABELS "demo;log"
            PASS_REGULAR_EXPRESSION "DEMO_LOG_SELFTEST PASS")

        # Drive assets: the locomotion profile, binding, and project tuning must load and
        # reach the kernel drive path in the pure-physics showcase.
        add_test(NAME CBLDemoForceConfig
            COMMAND CBLDemo --mode physics --headless --frames 30 --terrain flat
                    --drive-assets "${CMAKE_SOURCE_DIR}/Demo/Assets/Config")
        set_tests_properties(CBLDemoForceConfig PROPERTIES LABELS "demo;force"
            PASS_REGULAR_EXPRESSION "profile: .*rows=.*media=.*mass=")

        add_test(NAME CBLPcmfAnimationHeadlessSmoke
            COMMAND CBLDemo --mode pcmf --headless --frames 90 --terrain course)
        set_tests_properties(CBLPcmfAnimationHeadlessSmoke PROPERTIES LABELS "pcmf;demo;animation")

        add_test(NAME CBLAnimationLabHeadlessSmoke
            COMMAND CBLDemo --mode internal-reference-animation --headless --frames 10)
        set_tests_properties(CBLAnimationLabHeadlessSmoke PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabHeadlessFullScene
            COMMAND CBLDemo --mode internal-reference-animation --headless --frames 60 --scene full)
        set_tests_properties(CBLAnimationLabHeadlessFullScene PROPERTIES LABELS "animation;demo")

        # 动画 Lab 测试地形：墙、低障碍、楼梯、坡、高台、窄梁；先确认场景能加载并推进。
        add_test(NAME CBLAnimationLabHeadlessCourse
            COMMAND CBLDemo --mode internal-reference-animation --headless --frames 60 --scene course)
        set_tests_properties(CBLAnimationLabHeadlessCourse PROPERTIES LABELS "animation;demo")

        # 融合位移：接地门控 + 地形摩擦 + 脚滑上限（默认融合档，不是纯动画子集）。
        add_test(NAME CBLDemoContactProbe
            COMMAND CBLDemo --mode internal-reference --contact-probe --scene full)
        set_tests_properties(CBLDemoContactProbe PROPERTIES LABELS "demo;contact")

        # 课程地形上同一组门禁：坡、台阶与障碍不能把脚滑带回 5% 以上。
        add_test(NAME CBLDemoContactProbeCourse
            COMMAND CBLDemo --mode internal-reference --contact-probe --scene course)
        set_tests_properties(CBLDemoContactProbeCourse PROPERTIES LABELS "demo;contact")

        # 地形探针：逐分区驱动真实 TickLab，按 CourseLayout 断言位移、支撑面与坡度门限。
        add_test(NAME CBLAnimationLabTerrainProbe
            COMMAND CBLDemo --mode internal-reference-animation --terrain-probe --scene course)
        set_tests_properties(CBLAnimationLabTerrainProbe PROPERTIES LABELS "animation;demo")

        # 融合档地形门禁（位移层口径）：坡面高度跟随（单 tick 抬升 = 理想坡升，没有高度极限环）、
        # 0.18 m 楼梯与 0.20 m 高台台阶能上、50° 对照坡仍被挡在坡脚。
        add_test(NAME CBLDemoFusedTerrainProbe
            COMMAND CBLDemo --mode internal-reference --fused-terrain-probe --scene course)
        set_tests_properties(CBLDemoFusedTerrainProbe PROPERTIES LABELS "demo;contact;animation")

        # 预测探针：1.2 s 前向可视距离、墙面截断（不穿墙）、贴墙滑动与 0.45 m 台阶阻挡。
        add_test(NAME CBLAnimationLabPredictionProbe
            COMMAND CBLDemo --mode internal-reference-animation --prediction-probe --scene course)
        set_tests_properties(CBLAnimationLabPredictionProbe PROPERTIES LABELS "animation;demo")

        # 旧 monkey/spin 门禁是 4-cardinal 基线；原生 8 向由 --native-8-probe /
        # --continuous-probe 覆盖，diagonal body yaw 的膝横向不在旧门禁内。
        add_test(NAME CBLAnimationLabMonkey
            COMMAND CBLDemo --mode internal-reference-animation --monkey --seed 1 --no-diagonal)
        set_tests_properties(CBLAnimationLabMonkey PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabMonkeyRootMotion
            COMMAND CBLDemo --mode internal-reference-animation --monkey --seed 1 --rm)
        set_tests_properties(CBLAnimationLabMonkeyRootMotion PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabMonkeyCustomModel
            COMMAND CBLDemo --mode internal-reference-animation --model "${CMAKE_CURRENT_SOURCE_DIR}/Assets/UniversalAnimationLibrary/UAL1.glb"
                    --monkey --seed 1 --no-diagonal)
        set_tests_properties(CBLAnimationLabMonkeyCustomModel PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabSteady
            COMMAND CBLDemo --mode internal-reference-animation --steady)
        set_tests_properties(CBLAnimationLabSteady PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabSteadyRootMotion
            COMMAND CBLDemo --mode internal-reference-animation --steady --rm)
        set_tests_properties(CBLAnimationLabSteadyRootMotion PROPERTIES LABELS "animation;demo")

        # 停步：Walk→Idle 必须及时，不能以 0.2× 播放率慢放留在屏幕上。
        add_test(NAME CBLAnimationLabStopProbe
            COMMAND CBLDemo --mode internal-reference-animation --stop-probe)
        set_tests_properties(CBLAnimationLabStopProbe PROPERTIES LABELS "animation;demo")

        # 起步：Idle 期间的过渡不能挡住 Walk 搜索；Walk 选中前身体位移必须接近 0。
        add_test(NAME CBLAnimationLabStartProbe
            COMMAND CBLDemo --mode internal-reference-animation --start-probe)
        set_tests_properties(CBLAnimationLabStartProbe PROPERTIES LABELS "animation;demo")

        # 过渡：方向切换时踝速度不得比稳态行走明显加快（inertialization + 300 ms）。
        add_test(NAME CBLAnimationLabTransitionProbe
            COMMAND CBLDemo --mode internal-reference-animation --transition-probe)
        set_tests_properties(CBLAnimationLabTransitionProbe PROPERTIES LABELS "animation;demo")

        # 冲刺：直接进 Loop，松 Shift 回 Walk，重新冲刺后全停直接减速到 Idle。
        add_test(NAME CBLAnimationLabSprintProbe
            COMMAND CBLDemo --mode internal-reference-animation --sprint-probe)
        set_tests_properties(CBLAnimationLabSprintProbe PROPERTIES LABELS "animation;demo")

        # 融合档的同一条冲刺路径：接触门控/表面速度必须让身体真正跑到 2.8 m/s；
        # 这是“跑步卡死”的回归用例（动画子集不经过内核，覆盖不到）。
        # 逐方向跑步脚滑门禁：踝漂移预算（Walk 0.20/0.30、Jog 0.30/0.55 m）。
        add_test(NAME CBLDemoFusedSpeedSlipProbe
            COMMAND CBLDemo --mode internal-reference --speed-slip-probe --scene flat)
        set_tests_properties(CBLDemoFusedSpeedSlipProbe PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLDemoFusedSprintProbe
            COMMAND CBLDemo --mode internal-reference --sprint-probe)
        set_tests_properties(CBLDemoFusedSprintProbe PROPERTIES LABELS "demo;contact;animation")


        # RM 资产：Walk/Turn 继续消费 RootDelta，冲刺改回输入积分（UAL RM 根速度与步幅不符）。
        add_test(NAME CBLAnimationLabSprintProbeRootMotion
            COMMAND CBLDemo --mode internal-reference-animation --sprint-probe --rm)
        set_tests_properties(CBLAnimationLabSprintProbeRootMotion PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabTurnProbe
            COMMAND CBLDemo --mode internal-reference-animation --turn-probe)
        set_tests_properties(CBLAnimationLabTurnProbe PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabMovingTurnProbe
            COMMAND CBLDemo --mode internal-reference-animation --turn-move-probe)
        set_tests_properties(CBLAnimationLabMovingTurnProbe PROPERTIES LABELS "animation;demo")

        # 移动中把相机甩到角色正面（含侧移/斜移）：查询必须按可达速度预测，不得选反向 Walk。
        add_test(NAME CBLAnimationLabReverseProbe
            COMMAND CBLDemo --mode internal-reference-animation --reverse-probe)
        set_tests_properties(CBLAnimationLabReverseProbe PROPERTIES LABELS "animation;demo")

        # W + 持续快转视角：角色不能一直走 2.5 rad/s 小圆（检查冻结），松手后再转向。
        add_test(NAME CBLAnimationLabCameraSpinProbe
            COMMAND CBLDemo --mode internal-reference-animation --camera-spin-probe)
        set_tests_properties(CBLAnimationLabCameraSpinProbe PROPERTIES LABELS "animation;demo")

        # W→S / W→A：步行直接切 Bwd/L，身体不转圈，S 段沿原方向减速倒退。
        add_test(NAME CBLAnimationLabForeAftProbe
            COMMAND CBLDemo --mode internal-reference-animation --fore-aft-probe)
        set_tests_properties(CBLAnimationLabForeAftProbe PROPERTIES LABELS "animation;demo")

        # 模拟手柄 15° 扫 360°：8 段 Walk 连续混合，速度方向跟随、无 45° 边界尖峰。
        add_test(NAME CBLAnimationLabContinuousProbe
            COMMAND CBLDemo --mode internal-reference-animation --continuous-probe)
        set_tests_properties(CBLAnimationLabContinuousProbe PROPERTIES LABELS "animation;demo")

        # 融合档的连续方向层：接触力让速度更快转向，方向权重必须跟上，且关节步长不尖峰。
        add_test(NAME CBLDemoFusedContinuousProbe
            COMMAND CBLDemo --mode internal-reference --continuous-probe)
        set_tests_properties(CBLDemoFusedContinuousProbe PROPERTIES LABELS "demo;contact;animation")

        # 方向性融合位移：W/A/S/D 与四个斜向逐向检查滑移、姿态抖动、播放率对齐与方向。
        # 既有门禁只按 W 标定，非前进方向曾出现“只有前进正常”的滑步与膝跳。
        add_test(NAME CBLDemoFusedDirectionProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --direction-probe)
        set_tests_properties(CBLDemoFusedDirectionProbe PROPERTIES LABELS "demo;contact;animation")

        # 反向急停：A 走稳 → D，制动期间不得出现新方向速度；关闭急停的对照必须在
        # 身体还带旧动量时就转向（证明旧的“后摇被发力反冲”确实存在）。
        add_test(NAME CBLDemoFusedQuickStopProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --quick-stop-probe)
        set_tests_properties(CBLDemoFusedQuickStopProbe PROPERTIES LABELS "demo;contact;animation")

        # 变向预测：WASD 直接换向为直线；按住方向 + 转视角才按角速度弯成圆弧。
        add_test(NAME CBLDemoDirectionPredictionProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --direction-prediction-probe)
        set_tests_properties(CBLDemoDirectionPredictionProbe PROPERTIES LABELS "demo;contact;animation")

        # 预测轨迹一致性：青色曲线必须等于角色接下来 0.2–1.2 s 真正走的路。
        add_test(NAME CBLDemoPredictionTrackProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --prediction-track-probe)
        set_tests_properties(CBLDemoPredictionTrackProbe PROPERTIES LABELS "demo;contact;animation")

        # 输入缓冲：WA→S 的松键过渡不许进入移动/动画，全松 3 帧不掉 Idle，
        # A→D 直接对按要一次直切并起过渡。
        add_test(NAME CBLDemoInputBufferProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --input-buffer-probe)
        set_tests_properties(CBLDemoInputBufferProbe PROPERTIES LABELS "demo;contact;animation")

        # 快速 A/D 蠕动：方向切换快于步态周期时腿来不及发力，身体不得有净位移；
        # 反向保持段必须保持 Walk、播放率不低于 0.60×，且姿态不得单 tick 跳变。
        add_test(NAME CBLDemoJitterProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --jitter-probe)
        set_tests_properties(CBLDemoJitterProbe PROPERTIES LABELS "demo;contact;animation")

        # Idle 起步：Enter 蓄力期间身体不得移动，片段必须从首 tick 推进，
        # Enter→Loop 不得在末帧停帧，交接不得有躯干跳变。
        add_test(NAME CBLDemoFusedEnterProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --enter-probe)
        # 无 authored Jog/Run Enter 片段的资产（默认 UAL1 只有 Sprint_Enter）没有可测的
        # 起跑蓄力；探针在该前提缺失时以 77 退出，CTest 记为 skip 而不是失败。
        set_tests_properties(CBLDemoFusedEnterProbe PROPERTIES LABELS "demo;contact;animation"
            SKIP_RETURN_CODE 77)

        # 只用移动键换向：W↔S 与 A↔D 必须在急停窗口内刹停（腿部 μ_b + 反向发力），
        # 且不得带着旧动量先转向。
        add_test(NAME CBLDemoFusedKeyBrakeProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --key-brake-probe)
        set_tests_properties(CBLDemoFusedKeyBrakeProbe PROPERTIES LABELS "demo;contact;animation")

        # 按住方向转视角：身体速度跟随朝向、支撑脚不持续滑移、Turn-in-Place 的
        # Lean 混合必须生效。
        add_test(NAME CBLDemoFusedCameraTurnProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --camera-turn-probe)
        set_tests_properties(CBLDemoFusedCameraTurnProbe PROPERTIES LABELS "demo;contact;animation")

        # 制动收尾：显示层 IK（接地/副脚锚点）不得把运行时动画的关节加速度放大，
        # 也不得出现单帧 >0.22 m 的姿态瞬移。
        add_test(NAME CBLDemoFusedBrakeFootProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --brake-foot-probe)
        set_tests_properties(CBLDemoFusedBrakeFootProbe PROPERTIES LABELS "demo;contact;animation")

        # 侧移奔跑的发力对齐：制动后的再加速必须落在主发力脚（左移左腿、右移右腿）
        # 的支撑相，而不是被副腿推着走。
        add_test(NAME CBLDemoFusedSideDriveProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --side-drive-probe)
        set_tests_properties(CBLDemoFusedSideDriveProbe PROPERTIES LABELS "demo;contact;animation")

        # 奔跑中换向：W↔WA↔WD 必须带着速度逐步转过去，不能先停到 Idle 再切。
        add_test(NAME CBLDemoFusedRunSteerProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --run-steer-probe)
        set_tests_properties(CBLDemoFusedRunSteerProbe PROPERTIES LABELS "demo;contact;animation")

        # 片段切换不能硬切：切换那一 tick 必须有活动过渡（含连续方向层开/关）。
        add_test(NAME CBLDemoFusedHardCutProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --hardcut-probe)
        set_tests_properties(CBLDemoFusedHardCutProbe PROPERTIES LABELS "demo;contact;animation")

        # 融合档的起步：内核速度伺服 + 接触发力下，Walk 仍要在按下当帧选中，
        # 起步种植脚速度不得超过 1.2 m/s（纯动画子集的同一条门禁见上）。
        add_test(NAME CBLDemoFusedStartProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --start-probe)
        set_tests_properties(CBLDemoFusedStartProbe PROPERTIES LABELS "demo;contact;animation")

        # 融合档的键盘对按/快速反向：接触门控下也不得切 Idle/重开片段/瞬间跳变。
        add_test(NAME CBLDemoFusedOppositeProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --opposite-probe)
        set_tests_properties(CBLDemoFusedOppositeProbe PROPERTIES LABELS "demo;contact;animation")

        # 融合档的停步：接触摩擦减速时 Walk→Idle 仍要及时，播放率不落到 0.2×，
        # 过渡不得产生单 tick 关节跳变。
        add_test(NAME CBLDemoFusedStopProbe
            COMMAND CBLDemo --mode internal-reference --scene flat --stop-probe)
        set_tests_properties(CBLDemoFusedStopProbe PROPERTIES LABELS "demo;contact;animation")

        # 原生 8 向基线：不加连续层时，8 个方向必须分别选中 8 个 authored Walk 片段。
        add_test(NAME CBLAnimationLabNative8Probe
            COMMAND CBLDemo --mode internal-reference-animation --native-8-probe)
        set_tests_properties(CBLAnimationLabNative8Probe PROPERTIES LABELS "animation;demo")

        # 键盘对按/快速反向：WD 按住 D 再按 A 必须立即变 WA；W/S、A/D 来回不得掉 Walk。
        add_test(NAME CBLAnimationLabOppositeProbe
            COMMAND CBLDemo --mode internal-reference-animation --opposite-probe)
        set_tests_properties(CBLAnimationLabOppositeProbe PROPERTIES LABELS "animation;demo")

        # 键盘 8 向换键：W→WA→W→WD 必须无缝；方向层紧跟速度、无过渡重开。
        add_test(NAME CBLAnimationLabKeyboard8WayProbe
            COMMAND CBLDemo --mode internal-reference-animation --keyboard-8way-probe)
        set_tests_properties(CBLAnimationLabKeyboard8WayProbe PROPERTIES LABELS "animation;demo")

        # 融合档左右换键：动画方向与速度方向的夹角必须收敛（侧移动画不拖在后面）。
        add_test(NAME CBLDemoFusedKeyboard8WayProbe
            COMMAND CBLDemo --mode internal-reference --keyboard-8way-probe)
        set_tests_properties(CBLDemoFusedKeyboard8WayProbe PROPERTIES LABELS "demo;contact;animation")

        # 相机竖直跟随：台阶 0.18 m / 平台落差 1.2 m 不得单帧带跳注视点。
        add_test(NAME CBLAnimationLabCameraFollowProbe
            COMMAND CBLDemo --mode internal-reference-animation --camera-follow-probe)
        set_tests_properties(CBLAnimationLabCameraFollowProbe PROPERTIES LABELS "animation;demo")

        # 输入录制/回放自检：落盘 CSV 后重新解析并逐 tick 重放，要求片段逐帧一致。
        add_test(NAME CBLAnimationLabRecordReplay
            COMMAND CBLDemo --mode internal-reference-animation --record-selftest)
        set_tests_properties(CBLAnimationLabRecordReplay PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabSpin
            COMMAND CBLDemo --mode internal-reference-animation --spin --no-diagonal)
        set_tests_properties(CBLAnimationLabSpin PROPERTIES LABELS "animation;demo")
    endif()

# 手册 2.2.1：头文件必须能单独包含并通过编译。
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLDemoHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLDemoSettings Demo)
endif()
