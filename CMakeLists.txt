# 3.20 is what `ctest --test-dir` needs - the invocation the README and CI both
# document. Declaring 3.14 while using a 3.20 feature meant an older CMake failed
# at test time with a confusing error instead of at configure time.
cmake_minimum_required(VERSION 3.20)
# VERSION is the single source of truth for the reported version: it is passed
# to pool-trainer (and to its end-to-end test) as PV_VERSION, so `version`, the
# "version" field in every JSON report and a release tag cannot disagree.
project(pool_vision_trainer VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # -Werror: warnings used to accumulate silently (three sign-compare warnings
  # in physics.cpp and an unused variable in test_stick.cpp were sitting in the
  # build output of every CI run). Everything that can be compiled here is
  # warning-clean; the Win32 overlay opts out below because it only builds on
  # Windows, where this repository's Linux CI cannot verify it.
  add_compile_options(-O2 -Wall -Wextra -Wno-unused-parameter -Werror)
endif()

# Dependency-free core: geometry + solver + physics (used by tests too).
add_library(poolcore
  src/geom.cpp
  src/solver.cpp
  src/physics.cpp
  src/advice.cpp
  src/accuracy.cpp
)
target_include_directories(poolcore PUBLIC include)

# Vision layer: stb image I/O, detection, rendering, synth, JSON.
add_library(poolvision
  src/vision.cpp
  src/render.cpp
  src/synth.cpp
  src/jsonw.cpp
  src/stb_impl.cpp
)
target_include_directories(poolvision PUBLIC include third_party third_party/stb)
target_link_libraries(poolvision PUBLIC poolcore)

add_executable(pool-trainer src/main.cpp)
# `overlay` is on the include path for menu_ui.hpp, the platform-free settings /
# pool-overlay.ini half of the Windows overlay that `tune --save` writes.
target_include_directories(pool-trainer PRIVATE overlay)
target_link_libraries(pool-trainer PRIVATE poolvision)
target_compile_definitions(pool-trainer PRIVATE
  "PV_VERSION=\"${PROJECT_VERSION}\"")

add_executable(pool_tests tests/test_solver.cpp)
target_link_libraries(pool_tests PRIVATE poolcore)

add_executable(pool_tests_physics tests/test_physics.cpp)
target_link_libraries(pool_tests_physics PRIVATE poolcore)

add_executable(pool_tests_accuracy tests/test_accuracy.cpp)
target_link_libraries(pool_tests_accuracy PRIVATE poolcore)

add_executable(pool_tests_advice tests/test_advice.cpp)
target_link_libraries(pool_tests_advice PRIVATE poolcore)

# Windows-only live aim overlay (Win32 + GDI; reuses poolvision).
if(WIN32)
  add_executable(pool-overlay WIN32 overlay/pool_overlay.cpp)
  target_include_directories(pool-overlay PRIVATE include overlay)
  target_link_libraries(pool-overlay PRIVATE poolvision user32 gdi32 shell32)
  target_compile_definitions(pool-overlay PRIVATE
    UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # Windows-only translation unit: -Werror stays off here so a new MinGW
    # warning cannot break the build unnoticed. Its platform-free half
    # (overlay/menu_ui.hpp) IS compiled and tested on Linux by pool_tests_menu.
    target_compile_options(pool-overlay PRIVATE -Wno-error)
  endif()
endif()

# Windows/MinGW: link statically so the exe runs without MinGW runtime DLLs
# (libstdc++-6.dll, libgcc_s_seh-1.dll, libwinpthread-1.dll).
if(WIN32 AND CMAKE_CXX_COMPILER_ID MATCHES "GNU")
  target_link_options(pool-trainer PRIVATE
    -static -static-libgcc -static-libstdc++)
  target_link_options(pool_tests PRIVATE
    -static -static-libgcc -static-libstdc++)
  target_link_options(pool_tests_physics PRIVATE
    -static -static-libgcc -static-libstdc++)
  if(TARGET pool-overlay)
    target_link_options(pool-overlay PRIVATE
      -static -static-libgcc -static-libstdc++)
  endif()
endif()

enable_testing()
add_test(NAME solver_tests COMMAND pool_tests)
add_test(NAME physics_tests COMMAND pool_tests_physics)
add_test(NAME accuracy_tests COMMAND pool_tests_accuracy)
add_test(NAME advice_tests COMMAND pool_tests_advice)

add_executable(pool_tests_menu tests/test_menu.cpp)
target_include_directories(pool_tests_menu PRIVATE overlay)
add_test(NAME menu_tests COMMAND pool_tests_menu)

add_executable(pool_tests_vision tests/test_vision.cpp)
target_link_libraries(pool_tests_vision PRIVATE poolvision)
add_test(NAME vision_tests COMMAND pool_tests_vision)

add_executable(pool_tests_stab tests/test_stabilize.cpp)
target_link_libraries(pool_tests_stab PRIVATE poolvision)
add_test(NAME stabilize_tests COMMAND pool_tests_stab)

add_executable(pool_tests_stick tests/test_stick.cpp)
target_link_libraries(pool_tests_stick PRIVATE poolvision)
add_test(NAME stick_tests COMMAND pool_tests_stick)

add_executable(pool_tests_jsonw tests/test_jsonw.cpp)
target_link_libraries(pool_tests_jsonw PRIVATE poolvision)
add_test(NAME jsonw_tests COMMAND pool_tests_jsonw)

add_executable(pool_tests_render tests/test_render.cpp)
target_link_libraries(pool_tests_render PRIVATE poolvision)
add_test(NAME render_tests COMMAND pool_tests_render)

add_executable(pool_tests_synth tests/test_synth.cpp)
target_link_libraries(pool_tests_synth PRIVATE poolvision)
add_test(NAME synth_tests COMMAND pool_tests_synth)

# Detection regression fixtures: the committed PNGs in tests/fixtures/ plus the
# manifest that records what the detector returns for each. ctest runs from the
# build directory, so the fixtures are located by an absolute path baked in here.
add_executable(pool_tests_fixtures tests/test_fixtures.cpp)
target_link_libraries(pool_tests_fixtures PRIVATE poolvision)
target_compile_definitions(pool_tests_fixtures PRIVATE
  "PV_FIXTURE_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures\"")
add_test(NAME fixture_tests COMMAND pool_tests_fixtures)

# CLI end-to-end. src/main.cpp is linked into the test itself (PV_NO_MAIN hands
# main() over to the test) so demo / analyze / tune --save / simulate can be
# driven in-process and their OUTPUT FILES inspected: the version field in the
# JSON, the HUD line that used to throw std::out_of_range, and the
# pool-overlay.ini that must still parse with the overlay's own reader.
add_executable(pool_tests_main tests/test_main.cpp src/main.cpp)
target_include_directories(pool_tests_main PRIVATE overlay)
target_link_libraries(pool_tests_main PRIVATE poolvision)
target_compile_definitions(pool_tests_main PRIVATE PV_NO_MAIN
  "PV_VERSION=\"${PROJECT_VERSION}\"")
add_test(NAME main_tests COMMAND pool_tests_main)
