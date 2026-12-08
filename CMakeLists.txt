cmake_minimum_required(VERSION 3.16)
project(LocoLab LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---------------------------------------------------------------------------------------------
# Monster Engine is consumed as a library: this project never builds inside the engine tree.
# ---------------------------------------------------------------------------------------------
# The engine's `dev` branch (OpenGL renderer, OpenAL sound), checked out as a worktree.
set(MONSTER_ENGINE_DIR "C:/dev/jogos/Monster-Engine-dev" CACHE PATH "Path to the Monster Engine checkout (branch dev)")
if (NOT EXISTS "${MONSTER_ENGINE_DIR}/engine/CMakeLists.txt")
    message(FATAL_ERROR "Monster Engine not found at '${MONSTER_ENGINE_DIR}'. Pass -DMONSTER_ENGINE_DIR=<path>.")
endif ()

cmake_policy(SET CMP0079 NEW)
set(CMAKE_POLICY_DEFAULT_CMP0079 NEW)

# The engine expects its binary dir to be <build>/engine (generated assimp headers live there).
add_subdirectory("${MONSTER_ENGINE_DIR}/libs/mmath" "${CMAKE_BINARY_DIR}/mmath" EXCLUDE_FROM_ALL)
add_subdirectory("${MONSTER_ENGINE_DIR}/engine" "${CMAKE_BINARY_DIR}/engine" EXCLUDE_FROM_ALL)

set(LOCO_RUN_DIR "${CMAKE_BINARY_DIR}/run")
set(LOCO_ASSETS_DIR "${CMAKE_SOURCE_DIR}/assets")

function(loco_common target)
    target_include_directories(${target} PUBLIC "${CMAKE_SOURCE_DIR}/src")
    target_compile_definitions(${target} PUBLIC
            LOCO_ASSETS_DIR="${LOCO_ASSETS_DIR}"
            LOCO_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
            LOCO_DEV_TOOLS=1
            NOMINMAX _CRT_SECURE_NO_WARNINGS)
    if (MSVC)
        target_compile_options(${target} PRIVATE /utf-8 /W3 /MP)
    endif ()
    set_property(TARGET ${target} PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
endfunction()

# ---------------------------------------------------------------------------------------------
# loco_core: animation, physics, character, camera and test scenarios. No rendering, no window:
# everything here runs headless, which is what the e2e tests use.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE LOCO_CORE_SOURCES CONFIGURE_DEPENDS
        "${CMAKE_SOURCE_DIR}/src/core/*.cpp" "${CMAKE_SOURCE_DIR}/src/core/*.h"
        "${CMAKE_SOURCE_DIR}/src/anim/*.cpp" "${CMAKE_SOURCE_DIR}/src/anim/*.h"
        "${CMAKE_SOURCE_DIR}/src/physics/*.cpp" "${CMAKE_SOURCE_DIR}/src/physics/*.h"
        "${CMAKE_SOURCE_DIR}/src/character/*.cpp" "${CMAKE_SOURCE_DIR}/src/character/*.h"
        "${CMAKE_SOURCE_DIR}/src/camera/*.cpp" "${CMAKE_SOURCE_DIR}/src/camera/*.h"
        "${CMAKE_SOURCE_DIR}/src/world/*.cpp" "${CMAKE_SOURCE_DIR}/src/world/*.h"
        "${CMAKE_SOURCE_DIR}/src/vehicle/*.cpp" "${CMAKE_SOURCE_DIR}/src/vehicle/*.h"
        "${CMAKE_SOURCE_DIR}/src/sim/*.cpp" "${CMAKE_SOURCE_DIR}/src/sim/*.h"
)
add_library(loco_core STATIC ${LOCO_CORE_SOURCES})
loco_common(loco_core)
target_link_libraries(loco_core PUBLIC simple_engine)
# The source of the animation import, hashed into a header: the disk cache of imported clips
# (src/anim/AnimSetCache.cpp) is keyed with it, so clips baked by older code are never read.
set(LOCO_ANIM_CODE
        anim/AnimSet.cpp anim/AnimSet.h anim/AnimSetCache.cpp anim/Clip.cpp anim/Clip.h anim/ClipImporter.cpp anim/ClipImporter.h
        anim/HingeClean.cpp anim/HingeClean.h anim/IK.cpp anim/IK.h anim/PoseOps.cpp anim/PoseOps.h anim/Skeleton.cpp anim/Skeleton.h
        core/Json.h core/Math.h)
list(TRANSFORM LOCO_ANIM_CODE PREPEND "${CMAKE_SOURCE_DIR}/src/")
string(JOIN "," LOCO_ANIM_CODE_LIST ${LOCO_ANIM_CODE})
set(LOCO_ANIM_CODE_HASH "${CMAKE_BINARY_DIR}/generated/anim/AnimCodeHash.h")
add_custom_command(OUTPUT "${LOCO_ANIM_CODE_HASH}"
        COMMAND ${CMAKE_COMMAND} "-DOUT=${LOCO_ANIM_CODE_HASH}" "-DFILES=${LOCO_ANIM_CODE_LIST}" -P "${CMAKE_SOURCE_DIR}/cmake/anim_code_hash.cmake"
        DEPENDS ${LOCO_ANIM_CODE} "${CMAKE_SOURCE_DIR}/cmake/anim_code_hash.cmake"
        COMMENT "Hashing the animation import's source"
        VERBATIM)
target_sources(loco_core PRIVATE "${LOCO_ANIM_CODE_HASH}")
target_include_directories(loco_core PRIVATE "${CMAKE_BINARY_DIR}/generated")

# The lightmap bake on the graphics card (src/world/BakeVulkan.cpp): its compute shader compiled to
# SPIR-V and built in, where the Vulkan SDK is here. Without it the bake runs on the processor.
set(LOCO_BAKE_DIR "${CMAKE_SOURCE_DIR}/src/world/gpu")
find_program(LOCO_GLSLC glslc HINTS "$ENV{VULKAN_SDK}/Bin")
if (LOCO_GLSLC AND EXISTS "$ENV{VULKAN_SDK}/Include/vulkan/vulkan.h")
    set(LOCO_BAKE_SPIRV "${CMAKE_BINARY_DIR}/generated/bake_comp.spv.h")
    add_custom_command(OUTPUT "${LOCO_BAKE_SPIRV}"
            COMMAND "${LOCO_GLSLC}" --target-env=vulkan1.2 -O -mfmt=c -I "${LOCO_BAKE_DIR}" -o "${LOCO_BAKE_SPIRV}" "${LOCO_BAKE_DIR}/bake.comp"
            DEPENDS "${LOCO_BAKE_DIR}/bake.comp" "${LOCO_BAKE_DIR}/bake_common.h" "${LOCO_BAKE_DIR}/bake_types.h"
            COMMENT "Compiling the lightmap bake's compute shader")
    target_sources(loco_core PRIVATE "${LOCO_BAKE_SPIRV}")
    target_include_directories(loco_core PRIVATE "$ENV{VULKAN_SDK}/Include")
    target_compile_definitions(loco_core PRIVATE LOCO_BAKE_VULKAN=1)
else ()
    message(STATUS "No Vulkan SDK: the lightmap bake runs on the processor")
endif ()
# The same bake through OptiX (src/world/BakeOptix.cpp), where the OptiX headers and NVRTC are on
# this computer (neither goes into the repository: NVIDIA's licences): its programs compiled to PTX
# by tools/ptx_embed and built in. The game then needs only the driver.
set(LOCO_OPTIX_INCLUDE "C:/dev/_tools/optix-dev/include" CACHE PATH "OptiX SDK headers (optix.h)")
set(LOCO_NVRTC_DIR "C:/dev/_tools/nvrtc" CACHE PATH "NVRTC: nvrtc64_*.dll and nvrtc-builtins64_*.dll")
file(GLOB LOCO_NVRTC_DLL "${LOCO_NVRTC_DIR}/nvrtc64_*.dll")
file(GLOB LOCO_NVRTC_BUILTINS "${LOCO_NVRTC_DIR}/nvrtc-builtins64_*.dll")
if (EXISTS "${LOCO_OPTIX_INCLUDE}/optix.h" AND LOCO_NVRTC_DLL AND LOCO_NVRTC_BUILTINS)
    list(GET LOCO_NVRTC_DLL 0 LOCO_NVRTC_DLL)
    list(GET LOCO_NVRTC_BUILTINS 0 LOCO_NVRTC_BUILTINS)
    add_executable(ptx_embed "${CMAKE_SOURCE_DIR}/tools/ptx_embed/main.cpp")
    set(LOCO_BAKE_PTX "${CMAKE_BINARY_DIR}/generated/bake_optix_ptx.h")
    add_custom_command(OUTPUT "${LOCO_BAKE_PTX}"
            COMMAND ptx_embed "${LOCO_NVRTC_DLL}" "${LOCO_NVRTC_BUILTINS}" "${LOCO_BAKE_DIR}/bake_optix.cu" "${LOCO_BAKE_PTX}" kBakePtx
                    -I "${LOCO_OPTIX_INCLUDE}" -I "${LOCO_BAKE_DIR}"
            DEPENDS ptx_embed "${LOCO_BAKE_DIR}/bake_optix.cu" "${LOCO_BAKE_DIR}/bake_common.h" "${LOCO_BAKE_DIR}/bake_types.h"
            COMMENT "Compiling the lightmap bake's OptiX programs")
    target_sources(loco_core PRIVATE "${LOCO_BAKE_PTX}")
    target_include_directories(loco_core PRIVATE "${LOCO_OPTIX_INCLUDE}")
    target_compile_definitions(loco_core PRIVATE LOCO_BAKE_OPTIX=1)
else ()
    message(STATUS "No OptiX headers or NVRTC: the lightmap bake has no OptiX")
endif ()

# ---------------------------------------------------------------------------------------------
# loco_lab: the playable app (Monster Engine renderer + Dear ImGui debug panels).
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE LOCO_APP_SOURCES CONFIGURE_DEPENDS
        "${CMAKE_SOURCE_DIR}/src/app/*.cpp" "${CMAKE_SOURCE_DIR}/src/app/*.h"
)
add_executable(loco_lab ${LOCO_APP_SOURCES})
loco_common(loco_lab)
target_link_libraries(loco_lab PRIVATE loco_core)
if (WIN32)
    target_link_libraries(loco_lab PRIVATE ws2_32)
endif ()
# (The loudspeaker, app/Audio.cpp, plays through the engine's OpenAL: its DLL goes beside the exe.)
se_copy_audio_runtime(loco_lab)
set_property(TARGET loco_lab PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "${LOCO_RUN_DIR}")
set_property(DIRECTORY ${CMAKE_SOURCE_DIR} PROPERTY VS_STARTUP_PROJECT loco_lab)

# ---------------------------------------------------------------------------------------------
# loco_tests: headless e2e + unit tests. Prints numeric metrics; never opens a window.
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE LOCO_TEST_SOURCES CONFIGURE_DEPENDS
        "${CMAKE_SOURCE_DIR}/tests/*.cpp" "${CMAKE_SOURCE_DIR}/tests/*.h"
)
# (meshoptimizer comes with the engine: car_bake decimates car meshes with it, `loco_tests
# mannequin` the generated body, and the engine's MeshLod builds the levels of detail.)
add_executable(loco_tests ${LOCO_TEST_SOURCES} "${CMAKE_SOURCE_DIR}/src/app/Audio.cpp"  # (the loudspeaker, for sound_device_*)
        "${CMAKE_SOURCE_DIR}/src/app/BagFitEditor.cpp"  # (its picking, for bag_*)
        "${CMAKE_SOURCE_DIR}/src/app/DevServer.cpp"     # (embedded HTTP server, for scene_live_edit_http)
        "${CMAKE_SOURCE_DIR}/src/app/MapLiveEdit.cpp"
        "${CMAKE_SOURCE_DIR}/src/app/SoundCloud.cpp")    # (the sound cloud's puffs, for acoustics_cloud)
loco_common(loco_tests)
target_link_libraries(loco_tests PRIVATE loco_core)
if (WIN32)
    target_link_libraries(loco_tests PRIVATE ws2_32)
endif ()
se_copy_audio_runtime(loco_tests)  # (the sound_device tests mix into memory through it)

# ---------------------------------------------------------------------------------------------
# car_bake: offline tool that turns a car model file into assets/vehicles/<name> (see README).
# ---------------------------------------------------------------------------------------------
add_executable(car_bake "${CMAKE_SOURCE_DIR}/tools/car_bake/main.cpp")
loco_common(car_bake)
target_link_libraries(car_bake PRIVATE loco_core)

# ---------------------------------------------------------------------------------------------
# Engine assets (shaders, fonts, IBL) are looked up as ./assets relative to the working dir.
# ---------------------------------------------------------------------------------------------
add_custom_target(loco_engine_assets ALL
        COMMAND ${CMAKE_COMMAND} -E make_directory "${LOCO_RUN_DIR}/assets"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${MONSTER_ENGINE_DIR}/assets/shaders" "${LOCO_RUN_DIR}/assets/shaders"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${MONSTER_ENGINE_DIR}/assets/fonts" "${LOCO_RUN_DIR}/assets/fonts"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${MONSTER_ENGINE_DIR}/assets/textures/ibl" "${LOCO_RUN_DIR}/assets/textures/ibl"
        COMMENT "Copying Monster Engine shaders, fonts and IBL maps to ${LOCO_RUN_DIR}/assets"
        VERBATIM
)
add_dependencies(loco_lab loco_engine_assets)

enable_testing()
add_test(NAME loco_e2e COMMAND loco_tests WORKING_DIRECTORY "${LOCO_RUN_DIR}")
