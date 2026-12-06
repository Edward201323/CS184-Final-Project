cmake_minimum_required(VERSION 3.16)
project(so101_simulator CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT APPLE)
  message(FATAL_ERROR "This build uses macOS's own OpenGL 4.1 headers; other systems need a GL loader such as GLAD.")
endif()

find_package(glfw3 3.3 REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(OpenGL REQUIRED)

get_filename_component(STREAMER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../streamer" ABSOLUTE)

add_executable(simulator
  src/main.cpp
  src/ik.cpp
  src/jointmap.cpp
  src/kinematics.cpp
  src/png.cpp
  src/process.cpp
  src/renderer.cpp
  src/shapes.cpp
  src/stl.cpp
  src/udp.cpp
  src/ui.cpp
  src/urdf.cpp
)
target_link_libraries(simulator PRIVATE glfw tinyxml2::tinyxml2 OpenGL::GL)
target_compile_options(simulator PRIVATE -Wall -Wextra)
target_compile_definitions(simulator PRIVATE
  GL_SILENCE_DEPRECATION
  GLFW_INCLUDE_NONE
  DEFAULT_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
  DEFAULT_JOINT_MAP="${CMAKE_CURRENT_SOURCE_DIR}/joint_map.txt"
  DEFAULT_FONT="${CMAKE_CURRENT_SOURCE_DIR}/assets/font.pgm"
  DEFAULT_STREAMER_DIR="${STREAMER_DIR}"
)

# The unit tests: everything that needs no window, checked without one.
#   cmake --build simulator/build --target simulator_tests && simulator/build/simulator_tests
add_executable(simulator_tests
  tests/unit_tests.cpp
  src/ik.cpp
  src/jointmap.cpp
  src/kinematics.cpp
  src/png.cpp
  src/process.cpp
  src/shapes.cpp
  src/stl.cpp
  src/udp.cpp
  src/urdf.cpp
)
target_include_directories(simulator_tests PRIVATE src)
target_link_libraries(simulator_tests PRIVATE tinyxml2::tinyxml2)
target_compile_options(simulator_tests PRIVATE -Wall -Wextra)
target_compile_definitions(simulator_tests PRIVATE
  TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
  TEST_JOINT_MAP="${CMAKE_CURRENT_SOURCE_DIR}/joint_map.txt"
)
