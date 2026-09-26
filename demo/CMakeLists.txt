# Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
#
# @file demo/CMakeLists.txt
# @brief 3D 测试场景 Demo：SDL3 + OpenGL 3.3 core + cgltf。
#
# 依赖规则（规范 §16.3）：Demo 位于宿主侧，只消费底层公开能力，不反向污染库目标。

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

FetchContent_MakeAvailable(SDL3 cgltf)

add_executable(CBLDemo
    src/main.cpp
    src/Core/Window.cpp
    src/Gl/GlApi.cpp
)

cbl_apply_base_settings(CBLDemo)

target_include_directories(CBLDemo
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${cgltf_SOURCE_DIR}
)

target_link_libraries(CBLDemo
    PRIVATE
        SDL3::SDL3
)

if(WIN32)
    target_link_libraries(CBLDemo PRIVATE opengl32)
endif()
