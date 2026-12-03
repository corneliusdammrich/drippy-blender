# The engine as one static library, drippy_core: built so by the engine's
# own build (cpp/CMakeLists.txt) and by Blender's module and Houdini's DSO,
# which take it in with add_subdirectory, so it is compiled one way with one
# list of files and one set of floating point flags (the audit of
# 2026-11-24, F164). Cinema 4D's build copies these files into its SDK's tree
# instead, as that SDK asks (c4d/build.ps1).
add_library(drippy_core STATIC
  drippy_mesh.cpp
  drippy_core.cpp
  drippy_shape.cpp
  drippy_settings.cpp
  drippy_controls.cpp
  drippy_wet.cpp
  drippy_texbake.cpp
  drippy_splash.cpp
  drippy_planfile.cpp
  drippy_frame.cpp
  drippy_join.cpp
  drippy_tiles.cpp
  drippy_tilesplash.cpp
)
target_include_directories(drippy_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
set_target_properties(drippy_core PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF
                                             POSITION_INDEPENDENT_CODE ON)
# The engine plans the same water only under precise floating point
# (cpp/CLAUDE.md): MSVC under /fp:precise fuses no multiply-add, and clang
# fuses none with -ffp-contract=off, so Windows and a Mac do the same
# arithmetic.
if(MSVC)
  # The Cinema 4D SDK builds the engine with these three on, above /W4: an
  # std::array filled without its inner braces, an int or size_t turned into
  # a float or double without a cast, and a const variable nothing uses. On
  # here too, so this build fails the way the plugin's does rather than after
  # it (the last found on 2026-10-02, a constant the pools left behind).
  target_compile_options(drippy_core PRIVATE /W4 /fp:precise /w45246 /w45219 /w45264)
else()
  target_compile_options(drippy_core PRIVATE -Wall -Wextra -ffp-contract=off)
endif()
