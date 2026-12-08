cmake_minimum_required(VERSION 3.14)
project(m20_drdds_zenoh_bridge CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# lcm_msgs/: header-only C++ LCM messages copied from dimos-lcm 0a1c24710c; no liblcm link, Zenoh is the carrier.

add_executable(m20_drdds_zenoh_bridge main.cpp)

# drdds/dridl live under /usr/local (DeepRobotics SDK); zenoh-c (libzenohc.so +
# headers) is installed to /usr/local too.
target_include_directories(m20_drdds_zenoh_bridge PRIVATE
  /usr/local/include
  /usr/local/include/drdds
  /usr/local/include/dridl
  ${CMAKE_CURRENT_SOURCE_DIR}/lcm_msgs
)

target_link_directories(m20_drdds_zenoh_bridge PRIVATE
  /usr/local/lib
)

target_link_libraries(m20_drdds_zenoh_bridge
  drdds
  fastrtps
  fastcdr
  zenohc
  pthread
)
target_compile_options(m20_drdds_zenoh_bridge PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS m20_drdds_zenoh_bridge DESTINATION bin)
