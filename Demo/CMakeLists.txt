# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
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

add_executable(CBLDemo
    src/main.cpp
    src/Animation/AnimationPlayer.cpp
    src/Animation/MotionAdapter.cpp
    src/Asset/GltfLoader.cpp
    src/Core/CommandLine.cpp
    src/Core/DemoRunner.cpp
    src/Core/FrameInput.cpp
    src/Core/Screenshot.cpp
    src/Core/Window.cpp
    src/Debug/CharacterDebugView.cpp
    src/Debug/DebugDraw.cpp
    src/Debug/DebugOverlay.cpp
    src/Render/ImageWriter.cpp
    src/Render/Mesh.cpp
    src/Render/MeshBuilder.cpp
    src/Render/SceneRenderer.cpp
    src/Render/Shader.cpp
    src/Render/SkinnedModel.cpp
    src/Scene/Camera.cpp
    src/Scene/SceneCollision.cpp
    src/Scene/TestScene.cpp
)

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

# Demo 的包含目录与编译定义收敛到一个接口目标，供可执行文件与检查目标共用。
add_library(CBLDemoSettings INTERFACE)

# 使用标准 C 运行库接口（std::fopen 等）而非 MSVC 专有安全版本。
# 资产目录由构建系统注入，避免依赖进程工作目录。
# glm 默认构造不初始化；手册 3.13.2 要求对象始终初始化。
target_compile_definitions(CBLDemoSettings INTERFACE
    _CRT_SECURE_NO_WARNINGS
    CBL_DEMO_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/Assets"
    GLM_FORCE_CTOR_INIT
    GLM_ENABLE_EXPERIMENTAL
)

target_include_directories(CBLDemoSettings INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# cgltf / stb 是第三方单头库：它们在 MSVC 分支下使用 __int64 / _ftelli64 等扩展，
# 不得套用本项目的 -Wpedantic / -Werror 门禁，因此单独以 SYSTEM 包含。
target_include_directories(CBLDemoSettings SYSTEM INTERFACE
    ${cgltf_SOURCE_DIR}
    ${stb_SOURCE_DIR}
)

target_link_libraries(CBLDemoSettings INTERFACE
    SDL3::SDL3
    glm::glm
    CBLGlad
    CBLImGui
)

# 宿主参考几何适配器（Demo/Host/Geometry）依赖内核接触契约：Demo 的包含根与头文件自包含探针
# 都必须能看到 <Cbl/...>，因此把适配器目标（它 PUBLIC 传播 CBL::Kernel 与自身包含根）
# 挂到公共设置上。这会顺带把内核链进 CBLDemo——正是端到端示例需要的。
if(TARGET CBL::HostGeometry)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::HostGeometry)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL_BUILD_KERNEL=ON：Demo/Host/Geometry 参考适配器依赖内核。")
endif()

# 无引擎宿主后端（Demo/Host/Backend）：把内核驱动角色的闭环接进场景。
if(TARGET CBL::HostBackend)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::HostBackend)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL::HostBackend（CBL_BUILD_KERNEL=ON）。")
endif()

# 动画运行时与协同桥：Demo 只是参考宿主，运行时本体在 Anim/，桥在 Bridge/。
if(TARGET CBL::Animation AND TARGET CBL::MotionCoupling)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::Animation CBL::MotionCoupling)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL::Animation 与 CBL::MotionCoupling（CBL_BUILD_ANIMATION=ON 且 CBL_BUILD_KERNEL=ON）。")
endif()

cbl_apply_host_settings(CBLDemo)
target_link_libraries(CBLDemo PRIVATE CBLDemoSettings)

if(WIN32)
    target_link_libraries(CBLDemo PRIVATE opengl32)
endif()

# 物理 Lab 的可视化宿主：复用现有 Window / Camera / DebugDraw / ImGui，
# 不链接 Anim 或 MotionCoupling。它只画胶囊、探针、接触和参考世界。
if(CBL_BUILD_PHYSICS_LAB_VISUAL AND TARGET CBL::PhysicsLabCore)
    add_executable(CBLPhysicsLabVisual
        PhysicsLab/Visual/PhysicsLabVisualMain.cpp
        src/Core/Screenshot.cpp
        src/Core/Window.cpp
        src/Debug/DebugDraw.cpp
        src/Render/ImageWriter.cpp
        src/Render/Shader.cpp
        src/Scene/Camera.cpp
    )

    target_compile_definitions(CBLPhysicsLabVisual PRIVATE
        _CRT_SECURE_NO_WARNINGS
        GLM_FORCE_CTOR_INIT
        GLM_ENABLE_EXPERIMENTAL
    )
    target_include_directories(CBLPhysicsLabVisual PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
    )
    target_include_directories(CBLPhysicsLabVisual SYSTEM PRIVATE
        ${stb_SOURCE_DIR}
    )
    target_link_libraries(CBLPhysicsLabVisual PRIVATE
        CBL::PhysicsLabCore
        SDL3::SDL3
        glm::glm
        CBLGlad
        CBLImGui
    )
    cbl_apply_host_settings(CBLPhysicsLabVisual)

    if(WIN32)
        target_link_libraries(CBLPhysicsLabVisual PRIVATE opengl32)
    endif()

    cbl_assert_link_closure_excludes(CBLPhysicsLabVisual
        CBL::Animation CBL::MotionCoupling CBLDemo)
endif()

# 动画 Lab：UAL1 角色 + UAL2 片段 + Motion Matching；不链接 Kernel/MotionCoupling。
if(CBL_BUILD_ANIMATION_LAB_VISUAL)
    add_executable(CBLAnimationLab
        AnimationLab/Visual/AnimationLabMain.cpp
        src/Animation/AnimationPlayer.cpp
        src/Animation/MotionAdapter.cpp
        src/Asset/GltfLoader.cpp
        src/Core/Screenshot.cpp
        src/Core/Window.cpp
        src/Debug/DebugDraw.cpp
        src/Render/ImageWriter.cpp
        src/Render/Mesh.cpp
        src/Render/MeshBuilder.cpp
        src/Render/SceneRenderer.cpp
        src/Render/Shader.cpp
        src/Render/SkinnedModel.cpp
        src/Scene/Camera.cpp
        src/Scene/SceneCollision.cpp
        src/Scene/TestScene.cpp
    )

    target_compile_definitions(CBLAnimationLab PRIVATE
        _CRT_SECURE_NO_WARNINGS
        CBL_DEMO_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/Assets"
        GLM_FORCE_CTOR_INIT
        GLM_ENABLE_EXPERIMENTAL
    )
    target_include_directories(CBLAnimationLab PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
    )
    target_include_directories(CBLAnimationLab SYSTEM PRIVATE
        ${cgltf_SOURCE_DIR}
        ${stb_SOURCE_DIR}
    )
    target_link_libraries(CBLAnimationLab PRIVATE
        CBL::Animation
        SDL3::SDL3
        glm::glm
        CBLGlad
    )
    cbl_apply_host_settings(CBLAnimationLab)

    if(WIN32)
        target_link_libraries(CBLAnimationLab PRIVATE opengl32)
    endif()

    cbl_assert_link_closure_excludes(CBLAnimationLab
        CBL::Kernel CBL::HostBackend CBL::MotionCoupling CBLDemo CBLDemoCommon)

    if(CBL_BUILD_TESTS)
        add_test(NAME CBLAnimationLabHeadlessSmoke
            COMMAND CBLAnimationLab --headless --frames 10)
        set_tests_properties(CBLAnimationLabHeadlessSmoke PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabHeadlessStateMachine
            COMMAND CBLAnimationLab --headless --frames 10 --no-mm)
        set_tests_properties(CBLAnimationLabHeadlessStateMachine PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabHeadlessFullScene
            COMMAND CBLAnimationLab --headless --frames 60 --scene full)
        set_tests_properties(CBLAnimationLabHeadlessFullScene PROPERTIES LABELS "animation;demo")

        # 旧 monkey/spin 门禁是 4-cardinal 基线；原生 8 向由 --native-8-probe /
        # --continuous-probe 覆盖，diagonal body yaw 的膝横向不在旧门禁内。
        add_test(NAME CBLAnimationLabMonkey
            COMMAND CBLAnimationLab --monkey --seed 1 --mm --no-diagonal)
        set_tests_properties(CBLAnimationLabMonkey PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabMonkeyRootMotion
            COMMAND CBLAnimationLab --monkey --seed 1 --mm --rm)
        set_tests_properties(CBLAnimationLabMonkeyRootMotion PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabMonkeyCustomModel
            COMMAND CBLAnimationLab --model "${CMAKE_CURRENT_SOURCE_DIR}/Assets/UniversalAnimationLibrary/UAL1.glb"
                    --monkey --seed 1 --mm --no-diagonal)
        set_tests_properties(CBLAnimationLabMonkeyCustomModel PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabMonkeyStateMachine
            COMMAND CBLAnimationLab --monkey --seed 1 --no-mm)
        set_tests_properties(CBLAnimationLabMonkeyStateMachine PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabSteady
            COMMAND CBLAnimationLab --steady --mm)
        set_tests_properties(CBLAnimationLabSteady PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabSteadyRootMotion
            COMMAND CBLAnimationLab --steady --mm --rm)
        set_tests_properties(CBLAnimationLabSteadyRootMotion PROPERTIES LABELS "animation;demo")

        # 停步：Walk→Idle 必须及时，不能以 0.2× 播放率慢放留在屏幕上。
        add_test(NAME CBLAnimationLabStopProbe
            COMMAND CBLAnimationLab --stop-probe)
        set_tests_properties(CBLAnimationLabStopProbe PROPERTIES LABELS "animation;demo")

        # 起步：Idle 期间的过渡不能挡住 Walk 搜索；Walk 选中前身体位移必须接近 0。
        add_test(NAME CBLAnimationLabStartProbe
            COMMAND CBLAnimationLab --start-probe)
        set_tests_properties(CBLAnimationLabStartProbe PROPERTIES LABELS "animation;demo")

        # 过渡：方向切换时踝速度不得比稳态行走明显加快（inertialization + 300 ms）。
        add_test(NAME CBLAnimationLabTransitionProbe
            COMMAND CBLAnimationLab --transition-probe)
        set_tests_properties(CBLAnimationLabTransitionProbe PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabTurnProbe
            COMMAND CBLAnimationLab --turn-probe)
        set_tests_properties(CBLAnimationLabTurnProbe PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabMovingTurnProbe
            COMMAND CBLAnimationLab --turn-move-probe)
        set_tests_properties(CBLAnimationLabMovingTurnProbe PROPERTIES LABELS "animation;demo")

        # 移动中把相机甩到角色正面（含侧移/斜移）：查询必须按可达速度预测，不得选反向 Walk。
        add_test(NAME CBLAnimationLabReverseProbe
            COMMAND CBLAnimationLab --reverse-probe)
        set_tests_properties(CBLAnimationLabReverseProbe PROPERTIES LABELS "animation;demo")

        # W + 持续快转视角：角色不能一直走 2.5 rad/s 小圆（检查冻结），松手后再转向。
        add_test(NAME CBLAnimationLabCameraSpinProbe
            COMMAND CBLAnimationLab --camera-spin-probe)
        set_tests_properties(CBLAnimationLabCameraSpinProbe PROPERTIES LABELS "animation;demo")

        # W→S / W→A：步行直接切 Bwd/L，身体不转圈，S 段沿原方向减速倒退。
        add_test(NAME CBLAnimationLabForeAftProbe
            COMMAND CBLAnimationLab --fore-aft-probe)
        set_tests_properties(CBLAnimationLabForeAftProbe PROPERTIES LABELS "animation;demo")

        # 模拟手柄 15° 扫 360°：8 段 Walk 连续混合，速度方向跟随、无 45° 边界尖峰。
        add_test(NAME CBLAnimationLabContinuousProbe
            COMMAND CBLAnimationLab --continuous-probe)
        set_tests_properties(CBLAnimationLabContinuousProbe PROPERTIES LABELS "animation;demo")

        # 原生 8 向基线：不加连续层时，8 个方向必须分别选中 8 个 authored Walk 片段。
        add_test(NAME CBLAnimationLabNative8Probe
            COMMAND CBLAnimationLab --native-8-probe)
        set_tests_properties(CBLAnimationLabNative8Probe PROPERTIES LABELS "animation;demo")

        # 键盘对按/快速反向：WD 按住 D 再按 A 必须立即变 WA；W/S、A/D 来回不得掉 Walk。
        add_test(NAME CBLAnimationLabOppositeProbe
            COMMAND CBLAnimationLab --opposite-probe)
        set_tests_properties(CBLAnimationLabOppositeProbe PROPERTIES LABELS "animation;demo")

        # 输入录制/回放自检：落盘 CSV 后重新解析并逐 tick 重放，要求片段逐帧一致。
        add_test(NAME CBLAnimationLabRecordReplay
            COMMAND CBLAnimationLab --record-selftest)
        set_tests_properties(CBLAnimationLabRecordReplay PROPERTIES LABELS "animation;demo")

        add_test(NAME CBLAnimationLabSpin
            COMMAND CBLAnimationLab --spin --no-diagonal)
        set_tests_properties(CBLAnimationLabSpin PROPERTIES LABELS "animation;demo")
    endif()
endif()

# 手册 2.2.1：头文件必须能单独包含并通过编译。
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLDemoHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}/src" CBLDemoSettings)
endif()
