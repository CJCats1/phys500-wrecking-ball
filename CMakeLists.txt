cmake_minimum_required(VERSION 3.24)
project(WreckingBall LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
set(OPENGL_VERSION "4.3" CACHE STRING "Required compute-shader OpenGL version" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(WRECKING_RAYLIB_SOURCE_DIR "" CACHE PATH "Optional local raylib 5.5 checkout")
set(WRECKING_IMGUI_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/imgui" CACHE PATH "Optional local Dear ImGui checkout")
set(WRECKING_RLIMGUI_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/rlImGui" CACHE PATH "Optional local rlImGui checkout")

if(WRECKING_RAYLIB_SOURCE_DIR)
  add_subdirectory("${WRECKING_RAYLIB_SOURCE_DIR}" raylib EXCLUDE_FROM_ALL)
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/raylib/CMakeLists.txt")
  add_subdirectory(external/raylib raylib EXCLUDE_FROM_ALL)
else()
  FetchContent_Declare(raylib GIT_REPOSITORY https://github.com/raysan5/raylib.git GIT_TAG 5.5 GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(raylib)
endif()

if(NOT EXISTS "${WRECKING_IMGUI_SOURCE_DIR}/imgui.cpp")
  FetchContent_Declare(imgui GIT_REPOSITORY https://github.com/ocornut/imgui.git GIT_TAG dac07199cfd761113d966eb8ad739254e10df2fe)
  FetchContent_MakeAvailable(imgui)
  set(WRECKING_IMGUI_SOURCE_DIR "${imgui_SOURCE_DIR}")
endif()
if(NOT EXISTS "${WRECKING_RLIMGUI_SOURCE_DIR}/rlImGui.cpp")
  FetchContent_Declare(rlimgui GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git GIT_TAG 118221c8a532501a3c2c236b62950877cbefc2b4)
  FetchContent_MakeAvailable(rlimgui)
  set(WRECKING_RLIMGUI_SOURCE_DIR "${rlimgui_SOURCE_DIR}")
endif()

find_package(OpenGL REQUIRED)
add_library(project_ui
  "${WRECKING_IMGUI_SOURCE_DIR}/imgui.cpp"
  "${WRECKING_IMGUI_SOURCE_DIR}/imgui_draw.cpp"
  "${WRECKING_IMGUI_SOURCE_DIR}/imgui_tables.cpp"
  "${WRECKING_IMGUI_SOURCE_DIR}/imgui_widgets.cpp"
  "${WRECKING_RLIMGUI_SOURCE_DIR}/rlImGui.cpp")
target_include_directories(project_ui PUBLIC "${WRECKING_IMGUI_SOURCE_DIR}" "${WRECKING_RLIMGUI_SOURCE_DIR}")
target_link_libraries(project_ui PUBLIC raylib)
add_executable(gpu_full_crane src/gpu/full_scene.cpp)
target_compile_definitions(gpu_full_crane PRIVATE
  GPU_FULL_SHADER_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/gpu/full_scene.glsl"
  GPU_SOFT_SHADER_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/gpu/elastic.glsl")
target_link_libraries(gpu_full_crane PRIVATE project_ui OpenGL::GL)

option(WRECKING_GPU_TESTS "Register graphical GPU checks (requires an OpenGL 4.3 display)" OFF)
if(WRECKING_GPU_TESTS)
  enable_testing()
  foreach(check IN ITEMS smoke soft-spring-check demo-check rest-check friction-check soft-check)
    add_test(NAME gpu_${check} COMMAND gpu_full_crane --${check})
    set_tests_properties(gpu_${check} PROPERTIES LABELS "gpu;display" RUN_SERIAL TRUE TIMEOUT 180)
  endforeach()
  add_test(NAME gpu_double_demo COMMAND gpu_full_crane --double-pendulum --demo-check)
  set_tests_properties(gpu_double_demo PROPERTIES LABELS "gpu;display" RUN_SERIAL TRUE TIMEOUT 180)
endif()
