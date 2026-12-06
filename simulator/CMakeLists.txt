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

add_executable(simulator
  src/main.cpp
  src/kinematics.cpp
  src/png.cpp
  src/renderer.cpp
  src/shapes.cpp
  src/stl.cpp
  src/udp.cpp
  src/urdf.cpp
)
target_link_libraries(simulator PRIVATE glfw tinyxml2::tinyxml2 OpenGL::GL)
target_compile_options(simulator PRIVATE -Wall -Wextra)
target_compile_definitions(simulator PRIVATE
  GL_SILENCE_DEPRECATION
  GLFW_INCLUDE_NONE
  DEFAULT_URDF="${CMAKE_CURRENT_SOURCE_DIR}/model/so101_new_calib.urdf"
)
