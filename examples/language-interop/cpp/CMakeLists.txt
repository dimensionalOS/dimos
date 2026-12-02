cmake_minimum_required(VERSION 3.14)
project(robot_control)

set(CMAKE_CXX_STANDARD 17)

# Generated message headers, from dimos/messages/lcm
set(DIMOS_MESSAGES_CPP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../dimos/messages/cpp)

# Find LCM via pkg-config
find_package(PkgConfig REQUIRED)
pkg_check_modules(LCM REQUIRED lcm)

add_executable(robot_control main.cpp)

target_include_directories(robot_control PRIVATE
  ${DIMOS_MESSAGES_CPP_DIR}
  ${LCM_INCLUDE_DIRS}
)

target_link_libraries(robot_control PRIVATE ${LCM_LIBRARIES})
target_link_directories(robot_control PRIVATE ${LCM_LIBRARY_DIRS})
