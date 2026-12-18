cmake_minimum_required(VERSION 3.20)
project(STL2STEP LANGUAGES NONE)
find_package(Python3 3.13 REQUIRED COMPONENTS Interpreter)
# Delegate to the same toolchain, compiler flags and dependency closure as the release build.
add_custom_target(release_exe ALL
  COMMAND ${Python3_EXECUTABLE} build.py --pack
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  SOURCES src/helix.cpp src/repair.cpp src/rounded.cpp src/integrate.cpp src/atlas.cpp src/atlas.hpp src/chart.cpp src/chart.hpp src/consolidate.cpp src/consolidate.hpp src/constraints.cpp src/countersinks.cpp src/core.hpp src/diagnostics.hpp src/domains.cpp src/domains.hpp src/launcher.cpp src/industrial.cpp src/industrial.hpp src/loft.cpp src/main.cpp src/measure.cpp src/roundtrip.hpp src/mesh.cpp src/preview.inc src/snapshot.hpp src/quality.cpp src/quality.hpp src/rebuild.cpp src/quick.inc src/rotation.cpp src/rotation.hpp src/smooth.cpp src/stitch.cpp src/stock.cpp src/ui.cpp)
add_custom_target(regression COMMAND ${Python3_EXECUTABLE} tests/regression.py
  COMMAND ${Python3_EXECUTABLE} tests/diagnostics.py
  COMMAND ${Python3_EXECUTABLE} tests/recover.py
  COMMAND ${Python3_EXECUTABLE} tests/warning_review.py
  COMMAND ${Python3_EXECUTABLE} tests/geometry_acceptance.py
  COMMAND ${Python3_EXECUTABLE} tests/helical.py
  COMMAND ${Python3_EXECUTABLE} tests/large_mesh.py
  COMMAND ${Python3_EXECUTABLE} tests/quick.py
  COMMAND ${Python3_EXECUTABLE} tests/quick_planes.py
  COMMAND ${Python3_EXECUTABLE} tests/industrial.py
  COMMAND ${Python3_EXECUTABLE} tests/rounded.py
  COMMAND ${Python3_EXECUTABLE} tests/integrity.py
  COMMAND ${Python3_EXECUTABLE} tests/review_export.py --fixture
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --save-as
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --export-conflicts
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --export-retry
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --quick
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --failed-queue
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --keep-surfaces
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --targets
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --markers
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --topology
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --validation
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --cancel
  COMMAND ${Python3_EXECUTABLE} tests/window_test.py --large-preview
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" DEPENDS release_exe)
