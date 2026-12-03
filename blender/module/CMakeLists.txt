# drippy_core_py: the engine and the host layer as a Python module for
# Blender (docs/hosts/blender.md). Built once per Python Blender bundles:
# 3.11 for Blender 4.2 to 5.0, 3.13 for 5.1 and later (blender/build_module.ps1).
cmake_minimum_required(VERSION 3.20)
project(drippy_core_py CXX)

# A static C++ runtime for the whole module: Blender loads its own older
# msvcp140.dll before any addon, Windows binds a module's import to it by
# name, and a module on the dynamic runtime crashed Blender 4.5.10 on its
# first call (Edgy, blender/CLAUDE.md, "The static-CRT fix").
if(MSVC)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The engine plans the same water only under precise floating point
# (cpp/CLAUDE.md): its libraries set that themselves; said for the module's
# own file too.
if(MSVC)
  add_compile_options(/W4 /fp:precise /bigobj)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
else()
  add_compile_options(-Wall -Wextra -ffp-contract=off)
endif()

get_filename_component(DRIPPY_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)

find_package(Python 3.11 REQUIRED COMPONENTS Interpreter Development.Module)

include(FetchContent)
# The same nanobind Edgy pins; blender/build_module.ps1 hands in Edgy's
# fetched copy when it is there, so a build needs no network.
FetchContent_Declare(nanobind
  GIT_REPOSITORY https://github.com/wjakob/nanobind.git
  GIT_TAG v2.14.0)
FetchContent_MakeAvailable(nanobind)

# The engine and the host layer as the engine's own build makes them: one
# static library each, compiled with their own flags (cpp/source and
# cpp/host, each a CMakeLists.txt of its own; the audit of 2026-11-24, F164).
add_subdirectory("${DRIPPY_ROOT}/cpp/source" drippy_core)
add_subdirectory("${DRIPPY_ROOT}/cpp/host" drippy_host)

nanobind_add_module(drippy_core_py NB_STATIC
  "${CMAKE_CURRENT_LIST_DIR}/drippy_core_py.cpp")
target_link_libraries(drippy_core_py PRIVATE drippy_host)
if(DEFINED DRIPPY_VERSION)
  target_compile_definitions(drippy_core_py PRIVATE DRIPPY_MODULE_VERSION="${DRIPPY_VERSION}")
endif()
