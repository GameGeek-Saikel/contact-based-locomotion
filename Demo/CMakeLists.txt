# CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
# SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
# SPDX-License-Identifier: MIT
#
# @file Demo/CMakeLists.txt
# @brief 3D test scene: SDL3 + OpenGL + cgltf, one executable for the three showcase layers.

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

# ===== cgltf: single-header glTF 2.0 parser =====
FetchContent_Declare(cgltf
    GIT_REPOSITORY ${CBL_CGLTF_REPOSITORY}
    GIT_TAG        ${CBL_CGLTF_TAG}
    GIT_SHALLOW    TRUE
)

# ===== stb: single-header utilities; only stb_image_write is used =====
FetchContent_Declare(stb
    GIT_REPOSITORY ${CBL_STB_REPOSITORY}
    GIT_TAG        ${CBL_STB_TAG}
    GIT_SHALLOW    FALSE
)

# ===== glm: header-only math =====
set(GLM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLM_BUILD_LIBRARY OFF CACHE BOOL "" FORCE)
set(GLM_BUILD_INSTALL OFF CACHE BOOL "" FORCE)

FetchContent_Declare(glm
    GIT_REPOSITORY ${CBL_GLM_REPOSITORY}
    GIT_TAG        ${CBL_GLM_TAG}
    GIT_SHALLOW    TRUE
)

# ===== Dear ImGui: debug HUD =====
FetchContent_Declare(imgui
    GIT_REPOSITORY ${CBL_IMGUI_REPOSITORY}
    GIT_TAG        ${CBL_IMGUI_TAG}
    GIT_SHALLOW    TRUE
)

# ===== glad: the loader is generated at configure time and never committed =====
FetchContent_Declare(glad
    GIT_REPOSITORY ${CBL_GLAD_REPOSITORY}
    GIT_TAG        ${CBL_GLAD_TAG}
    GIT_SHALLOW    TRUE
    SOURCE_SUBDIR  glad/files
)

FetchContent_MakeAvailable(SDL3 cgltf glm stb imgui glad)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(CBL_GLAD_OUT "${CMAKE_CURRENT_BINARY_DIR}/glad")
set(CBL_GLAD_C "${CBL_GLAD_OUT}/src/glad.c")
set(CBL_GLAD_H "${CBL_GLAD_OUT}/include/glad/glad.h")
set(CBL_GLAD_KHR "${CBL_GLAD_OUT}/include/KHR/khrplatform.h")
# PYTHONUTF8 is required: glad 0.1.36 opens gl.xml without an explicit encoding, and the file
# carries a UTF-8 BOM. An ANSI code page decodes the BOM into mojibake and expat fails at line 1.
add_custom_command(
    OUTPUT "${CBL_GLAD_C}" "${CBL_GLAD_H}" "${CBL_GLAD_KHR}"
    COMMAND ${CMAKE_COMMAND} -E env "PYTHONPATH=${glad_SOURCE_DIR}" PYTHONUTF8=1
            "${Python3_EXECUTABLE}" -m glad
            --api gl=3.3 --profile core --reproducible
            --out-path "${CBL_GLAD_OUT}" --generator c
    COMMENT "Generate the OpenGL 3.3 core loader (glad ${CBL_GLAD_TAG})"
    VERBATIM
)
add_custom_target(CBLGladGenerate DEPENDS "${CBL_GLAD_C}" "${CBL_GLAD_H}" "${CBL_GLAD_KHR}")
add_library(CBLGlad STATIC "${CBL_GLAD_C}")
add_dependencies(CBLGlad CBLGladGenerate)
target_include_directories(CBLGlad SYSTEM PUBLIC "${CBL_GLAD_OUT}/include")

# ImGui stays a third-party target; project warning gates do not apply to it.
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

# ===== Host support library =====
# Window, OpenGL wrapper, renderer, scene, and debug drawing. This library does not link the
# kernel, the PCMF, or the coupling layer.
add_library(CBLDemoKitSettings INTERFACE)
target_compile_definitions(CBLDemoKitSettings INTERFACE
    _CRT_SECURE_NO_WARNINGS
    GLM_FORCE_CTOR_INIT
    GLM_ENABLE_EXPERIMENTAL
)
target_include_directories(CBLDemoKitSettings INTERFACE
    ${CMAKE_SOURCE_DIR}
)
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

# ===== Demo target =====
# One binary, three showcase layers: fused, physics, and animation. The pure-physics layer is
# the supported product; the other two share the same binary and are selected at run time.
add_library(CBLDemoSettings INTERFACE)
target_compile_definitions(CBLDemoSettings INTERFACE
    CBL_DEMO_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/Assets"
)
target_link_libraries(CBLDemoSettings INTERFACE CBLDemoKit)
target_include_directories(CBLDemoSettings INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/App
)

if(TARGET CBL::HostGeometry)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::HostGeometry)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON needs CBL_BUILD_KERNEL=ON: the host geometry adapter links the kernel.")
endif()
if(TARGET CBL::HostBackend)
    target_link_libraries(CBLDemoSettings INTERFACE CBL::HostBackend)
else()
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON needs CBL::HostBackend (CBL_BUILD_KERNEL=ON).")
endif()
if(NOT TARGET CBL::Pcml)
    message(FATAL_ERROR "CBL_BUILD_DEMO=ON needs CBL_BUILD_PCMF=ON: the demo links the PCML host loop.")
endif()

add_executable(CBLDemo
    App/Main.cpp
    App/PcmfLab/UalPreview.cpp
    App/PcmfLab/Visual/PcmfLabMain.cpp
    Animation/AnimationPlayer.cpp
    Animation/ClipAnalysis.cpp
    Asset/GltfLoader.cpp
)
cbl_apply_host_settings(CBLDemo)
target_link_libraries(CBLDemo PRIVATE CBLDemoSettings CBL::Pcml CBL::ReferenceImpulse)
if(WIN32)
    target_link_libraries(CBLDemo PRIVATE opengl32)
endif()

# ===== Runtime probes =====
# One CTest entry per product behaviour. Smoke entries check that a layer starts; the gate
# entries read one machine-readable line. The thirteen ad-hoc contact audits were collapsed
# to the four canonical terrains.
if(CBL_BUILD_TESTS)
    function(cbl_demo_probe InName InLabels)
        add_test(NAME ${InName} COMMAND CBLDemo ${ARGN})
        set_tests_properties(${InName} PROPERTIES LABELS "${InLabels}")
    endfunction()

    cbl_demo_probe(CBLDemoFusedSmoke "demo;fused" --mode fused --headless --frames 60 --terrain course)
    cbl_demo_probe(CBLDemoAnimationSmoke "demo;animation" --mode animation --headless --frames 90 --terrain flat)
    cbl_demo_probe(CBLDemoPcmfSmoke "demo;pcmf" --mode pcmf --headless --frames 10)

    cbl_demo_probe(CBLDemoPhysicsSmoke "demo;physics" --mode physics --headless --frames 90 --terrain stairs)
    cbl_demo_probe(CBLDemoPhysicsDefault "demo;physics" --mode physics --headless --frames 90)
    set_tests_properties(CBLDemoPhysicsDefault PROPERTIES PASS_REGULAR_EXPRESSION
        "terrain=flat primitive=1 anim=Walk_Fwd_Loop clip=Walk_Fwd_Loop")

    cbl_demo_probe(CBLDemoPhysicsFlatHeight "demo;physics;terrain" --mode physics --headless --frames 180 --terrain flat)
    set_tests_properties(CBLDemoPhysicsFlatHeight PROPERTIES PASS_REGULAR_EXPRESSION
        "body=\\([-0-9.]+, [-0-9.]+, 0\\.9[0-2][0-9]\\)")

    cbl_demo_probe(CBLDemoPhysicsSlopeWalk "demo;physics;terrain"
        --mode physics --headless --frames 300 --terrain slope --primitive 1)
    cbl_demo_probe(CBLDemoPhysicsStairsWalk "demo;physics;terrain"
        --mode physics --headless --frames 240 --terrain stairs --primitive 1)
    set_tests_properties(CBLDemoPhysicsStairsWalk PROPERTIES PASS_REGULAR_EXPRESSION
        "terrain=stairs primitive=1 .*speed=0[.][4-9][0-9]")
    cbl_demo_probe(CBLDemoPhysicsStairsBack "demo;physics;terrain"
        --mode physics --headless --frames 240 --terrain stairs --primitive 6)
    cbl_demo_probe(CBLDemoPhysicsEnter "demo;physics"
        --mode physics --headless --frames 90 --primitive 23)
    set_tests_properties(CBLDemoPhysicsEnter PROPERTIES PASS_REGULAR_EXPRESSION
        "first_phase=0\\.0000 .*last_phase=1\\.0000 hold_tick=54 speed=0\\.000")
    cbl_demo_probe(CBLDemoPhysicsCourseEdge "demo;physics;terrain"
        --mode physics --headless --frames 700 --terrain course --primitive 9)
    set_tests_properties(CBLDemoPhysicsCourseEdge PROPERTIES PASS_REGULAR_EXPRESSION
        "pcml-headless .*body=\\([0-9.]+, [-0-9.]+, -[0-9]+[.][0-9]+\\)")

    cbl_demo_probe(CBLDemoPhysicsSlopeJogFwd "demo;physics;terrain"
        --mode physics --headless --frames 300 --terrain slope --primitive 9)
    cbl_demo_probe(CBLDemoPhysicsSlopeJogBack "demo;physics;terrain"
        --mode physics --headless --frames 300 --terrain slope --primitive 14)
    cbl_demo_probe(CBLDemoPhysicsFlatJog "demo;physics"
        --mode physics --headless --frames 300 --terrain flat --primitive 9)
    cbl_demo_probe(CBLDemoPhysicsFlatStrafe "demo;physics"
        --mode physics --headless --frames 300 --terrain flat --primitive 4)

    foreach(contact_case
            "CBLDemoContactAuditFlat|flat|1"
            "CBLDemoContactAuditSlope|slope|1"
            "CBLDemoContactAuditStairs|stairs|1"
            "CBLDemoContactAuditStairsJog|stairs|9")
        string(REPLACE "|" ";" contact_parts "${contact_case}")
        list(GET contact_parts 0 contact_name)
        list(GET contact_parts 1 contact_terrain)
        list(GET contact_parts 2 contact_primitive)
        cbl_demo_probe(${contact_name} "demo;physics;terrain"
            --mode physics --headless --frames 300 --terrain ${contact_terrain} --primitive ${contact_primitive})
        set_tests_properties(${contact_name} PROPERTIES PASS_REGULAR_EXPRESSION "contact-audit .*verdict=pass")
    endforeach()

    # A pure lateral stance keeps the old discrete foothold path. Keep it covered after the
    # diagonal rule, so the axis classifier cannot silently swallow the lateral case.
    cbl_demo_probe(CBLDemoContactAuditStairsLateral "demo;physics;terrain"
        --mode physics --headless --frames 3000 --terrain stairs --primitive 4)
    set_tests_properties(CBLDemoContactAuditStairsLateral PROPERTIES PASS_REGULAR_EXPRESSION
        "contact-audit .*kneeabove=0 .*verdict=pass")

    cbl_demo_probe(CBLDemoClipSwitch "demo;physics;terrain"
        --mode physics --headless --frames 200 --terrain flat --primitive 1
        --switch-frame 120 --switch-primitive 9)
    set_tests_properties(CBLDemoClipSwitch PROPERTIES PASS_REGULAR_EXPRESSION "contact-audit .*verdict=pass")

    # Primitive 7 is the backward-left walk that exposed a 0.25 m lateral knee snap on a
    # staircase. The probe gates the knee-plane continuity budget; the full contact verdict
    # covers other metrics that this clip does not claim.
    cbl_demo_probe(CBLDemoKneeContinuityStairsBackLeft "demo;physics;terrain"
        --mode physics --headless --frames 600 --terrain stairs --primitive 7)
    set_tests_properties(CBLDemoKneeContinuityStairsBackLeft PROPERTIES PASS_REGULAR_EXPRESSION
        "contact-audit terrain=stairs primitive=7 .*kneestep=0[.][0-1][0-9][0-9] .*kneeswaps=0")

    cbl_demo_probe(CBLDemoLogSelfTest "demo;log"
        --mode physics --headless --frames 60 --terrain flat
        --log-dir "${CMAKE_CURRENT_BINARY_DIR}/logs-test" --log-selftest)
    set_tests_properties(CBLDemoLogSelfTest PROPERTIES PASS_REGULAR_EXPRESSION "DEMO_LOG_SELFTEST PASS")

    cbl_demo_probe(CBLDemoForceConfig "demo;force"
        --mode physics --headless --frames 30 --terrain flat
        --drive-assets "${CMAKE_SOURCE_DIR}/Demo/Assets/Config")
    set_tests_properties(CBLDemoForceConfig PROPERTIES PASS_REGULAR_EXPRESSION "profile: .*rows=.*media=.*mass=")
endif()

# Header self-containment: every demo header must compile alone.
if(CBL_CHECK_HEADER_SELF_CONTAINMENT)
    cbl_add_header_self_containment_check(
        CBLDemoHeaderProbes "${CMAKE_CURRENT_SOURCE_DIR}" CBLDemoSettings Demo)
endif()
