# CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file demo/CMakeLists.txt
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

FetchContent_MakeAvailable(SDL3 cgltf glm stb imgui)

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

# ===== glad（OpenGL 加载器；生成产物已纳入版本控制，构建无需 Python）=====
add_library(CBLGlad STATIC third_party/glad/src/glad.c)
target_include_directories(CBLGlad PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/third_party/glad/include)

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
    CBL_DEMO_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets"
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

# 参考几何适配器（demo/src/Geometry）依赖内核接触契约：Demo 的包含根与头文件自包含探针
# 都必须能看到 <cbl/...>，因此把适配器目标（它 PUBLIC 传播 CBL::Kernel 与 demo/src 包含根）
# 挂到公共设置上。这会顺带把内核链进 CBLDemo——正是端到端示例需要的。
if(TARGET CBLReferenceGeometry)
    target_link_libraries(CBLDemoSettings INTERFACE CBLReferenceGeometry)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON 需要 CBL_BUILD_KERNEL=ON：demo/src/Geometry 参考适配器依赖内核。")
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
