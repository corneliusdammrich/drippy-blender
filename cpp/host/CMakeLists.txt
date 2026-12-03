# The host layer as one static library, drippy_host, on the engine's
# (cpp/CLAUDE.md, "The host layer"): what every host of the engine shares.
# Built with no host SDK in reach, which is the proof that it needs none;
# Blender's module and Houdini's DSO take it in with add_subdirectory, after
# the engine's (cpp/source/CMakeLists.txt), and Cinema 4D's build copies its
# files into its SDK's tree (the audit of 2026-11-24, F164).
add_library(drippy_host STATIC
  drippy_host_input.cpp
  drippy_host_hooks.cpp
  drippy_host_bake.cpp
  drippy_host_cache.cpp
  drippy_host_session.cpp
  drippy_host_texbake.cpp
  drippy_host_controls.cpp
  drippy_host_water.cpp
  drippy_host_polygons.cpp
)
target_include_directories(drippy_host PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(drippy_host PUBLIC drippy_core)
set_target_properties(drippy_host PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF
                                             POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  target_compile_options(drippy_host PRIVATE /W4 /fp:precise /w45246 /w45219 /w45264)
  # The harness dump writes with fopen and reads DRIPPY_DUMP with getenv,
  # as the Cinema 4D SDK's build lets it.
  target_compile_definitions(drippy_host PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
  target_compile_options(drippy_host PRIVATE -Wall -Wextra -ffp-contract=off)
endif()
