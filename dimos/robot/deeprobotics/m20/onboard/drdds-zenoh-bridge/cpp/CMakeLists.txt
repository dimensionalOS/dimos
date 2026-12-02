cmake_minimum_required(VERSION 3.14)
project(m20_drdds_zenoh_bridge CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Generated C++ LCM message headers (sensor_msgs/, nav_msgs/, ...) from the checkout.
# These are header-only (inline encode()/getHash()); we do NOT link liblcm — the
# LCM library is only the udpm transport, and the carrier here is Zenoh instead.
set(DIMOS_MESSAGES_CPP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../../native/cpp/msgs)

add_executable(m20_drdds_zenoh_bridge main.cpp)

# drdds/dridl live under /usr/local (DeepRobotics SDK); zenoh-c (libzenohc.so +
# headers) is installed to /usr/local too.
target_include_directories(m20_drdds_zenoh_bridge PRIVATE
  /usr/local/include
  /usr/local/include/drdds
  /usr/local/include/dridl
  ${DIMOS_MESSAGES_CPP_DIR}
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
