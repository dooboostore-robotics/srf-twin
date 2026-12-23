cmake_minimum_required(VERSION 3.25)
project(srf_twin VERSION 0.0.1 LANGUAGES CXX)

# Structure only: no sources yet (docs/plan.md). Becomes STATIC, with the srf-engine lookup of the other srf libraries, when the first source moves in.
add_library(srf_twin INTERFACE)
add_library(srf_twin::srf_twin ALIAS srf_twin)
target_include_directories(srf_twin INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
