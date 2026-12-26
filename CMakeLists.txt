cmake_minimum_required(VERSION 3.25)
project(srf_twin VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_twin_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_twin_tests_default ${SRF_BUILD_TESTS})
endif()

# srf_engine::srf_engine comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()  # not next to this repo: fetch it once on the first configure
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

# srf_simulator::render the same way (its first build compiles MuJoCo; the render library needs Qt 6 Gui).
if(NOT TARGET srf_simulator::srf_simulator)
  set(SRF_SIMULATOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-simulator" CACHE PATH "srf-simulator checkout (fetched from GitHub when missing)")
  set(SRF_SIMULATOR_GIT_TAG "main" CACHE STRING "srf-simulator branch or tag to fetch when there is no checkout")
  set(SRF_SIMULATOR_BUILD_DEMO OFF)
  if(EXISTS "${SRF_SIMULATOR_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_SIMULATOR_DIR} srf_simulator_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_simulator GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-simulator.git GIT_TAG ${SRF_SIMULATOR_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_simulator)
  endif()
endif()
# srf_tf · srf_map · srf_point_cloud_reconstruction · srf_cartographer (the robot's frames; map folders it can load; its clouds become a surface; the twin's own SLAM) the same way.
foreach(_lib srf-tf srf-map srf-point-cloud-reconstruction srf-cartographer)
  string(REPLACE "-" "_" _name ${_lib})
  string(TOUPPER ${_name} _dir)
  if(NOT TARGET ${_name}::${_name})
    set(${_dir}_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../${_lib}" CACHE PATH "${_lib} checkout (fetched from GitHub when missing)")
    if(EXISTS "${${_dir}_DIR}/CMakeLists.txt")
      add_subdirectory(${${_dir}_DIR} ${_name}_build)
    else()
      include(FetchContent)
      FetchContent_Declare(${_name} GIT_REPOSITORY https://github.com/dooboostore-robotics/${_lib}.git GIT_TAG main GIT_SHALLOW TRUE)
      FetchContent_MakeAvailable(${_name})
    endif()
  endif()
endforeach()
find_package(Qt6 6.4 REQUIRED COMPONENTS Gui)  # srf_simulator::render links it, and imported targets are visible only where they are found

option(SRF_TWIN_BUILD_TESTS "Build srf_twin tests" ${_srf_twin_tests_default})

# The real robot and its world in the simulator: real (attach to the running robot, delays, the guide for its operator), world (what it sees, a sensed map becomes the world), calibration (find the physical values), mirror (follow the real robot live), twin (the guide and what is kept).
add_library(srf_twin STATIC
  src/calibration/calibrate.cpp
  src/calibration/depth_sight.cpp
  src/calibration/fit.cpp
  src/calibration/least_squares.cpp
  src/calibration/meter.cpp
  src/calibration/scan_match.cpp
  src/calibration/score.cpp
  src/calibration/sheet_sight.cpp
  src/calibration/tilt.cpp
  src/mirror/live.cpp
  src/real/guidance.cpp
  src/real/guide.cpp
  src/real/link_delay.cpp
  src/real/mover.cpp
  src/real/real_robot.cpp
  src/track.cpp
  src/twin.cpp
  src/world/clearance.cpp
  src/world/live_world.cpp
  src/world/map_world.cpp
)
add_library(srf_twin::srf_twin ALIAS srf_twin)
target_include_directories(srf_twin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_twin PUBLIC srf_engine::srf_engine srf_simulator::srf_simulator srf_simulator::render srf_tf::srf_tf srf_map::srf_map srf_point_cloud_reconstruction::srf_point_cloud_reconstruction srf_cartographer::srf_cartographer)
srf_engine_translations(srf_twin)  # artifacts/lang
target_compile_options(srf_twin PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_TWIN_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_twin_tests
    tests/test_fit.cpp
    tests/test_meter.cpp
    tests/test_real.cpp
    tests/test_score.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_twin_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_twin_tests PRIVATE srf_twin::srf_twin)
  target_compile_options(srf_twin_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_twin_tests COMMAND srf_twin_tests)
endif()

install(TARGETS srf_twin ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
