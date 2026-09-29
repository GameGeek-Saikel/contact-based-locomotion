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
target_include_directories(CBLGlad PUBLIC "${CBL_GLAD_OUT}/include")

# ImGui 为第三方源码，不套用本项目的警告门禁。
add_library(CBLImGui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)

target_include_directories(CBLImGui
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

cbl_apply_host_settings(CBLDemo)
target_link_libraries(CBLDemo PRIVATE CBLDemoSettings)

if(WIN32)
    target_link_libraries(CBLDemo PRIVATE opengl32)
endif()

# 手册 2.2.1：头文件必须能单独包含并通过编译。
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLDemoHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}/src" CBLDemoSettings)
endif()
