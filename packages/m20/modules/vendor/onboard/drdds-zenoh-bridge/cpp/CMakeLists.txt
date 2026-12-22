cmake_minimum_required(VERSION 3.14)
project(m20_drdds_zenoh_bridge CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The C++ LCM messages are generated from packages/dimos-core/msgs by the lcm Python
# package's lcm-gen, and they need only its lcm_coretypes.h: no liblcm link,
# Zenoh is the carrier. Both come from the DimOS venv.
find_program(LCM_GEN lcm-gen)
execute_process(
  COMMAND python -c "import pathlib, lcm; print(pathlib.Path(lcm.__file__).parents[1] / 'include')"
  OUTPUT_VARIABLE LCM_INCLUDE_DIR
  OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE lcm_package_missing
)
if(NOT LCM_GEN OR lcm_package_missing)
  message(FATAL_ERROR "lcm-gen and the lcm Python package were not found: activate the DimOS venv first")
endif()

set(DIMOS_MESSAGES_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../../../../dimos-core/msgs)
set(LCM_MSGS_DIR ${CMAKE_CURRENT_BINARY_DIR}/lcm_msgs)
file(GLOB_RECURSE lcm_definitions CONFIGURE_DEPENDS ${DIMOS_MESSAGES_DIR}/*.lcm)
execute_process(
  COMMAND ${LCM_GEN} --cpp --cpp-hpath ${LCM_MSGS_DIR} ${lcm_definitions}
  OUTPUT_QUIET
  RESULT_VARIABLE lcm_gen_failed
)
if(lcm_gen_failed)
  message(FATAL_ERROR "lcm-gen could not generate the C++ messages from ${DIMOS_MESSAGES_DIR}")
endif()

add_executable(m20_drdds_zenoh_bridge main.cpp)

# drdds/dridl live under /usr/local (DeepRobotics SDK); zenoh-c (libzenohc.so +
# headers) is installed to /usr/local too.
target_include_directories(m20_drdds_zenoh_bridge PRIVATE
  /usr/local/include
  /usr/local/include/drdds
  /usr/local/include/dridl
  ${LCM_MSGS_DIR}
  ${LCM_INCLUDE_DIR}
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
  ${CMAKE_DL_LIBS}
)
# Hidden visibility keeps the inline SDK code compiled into the bridge (listener
# constructors, vtables) private to it. Exported, it would replace libdrdds.so's
# own copies, which lay those classes out differently in another drddslib release.
target_compile_options(m20_drdds_zenoh_bridge PRIVATE -Wall -Wextra -Wpedantic -fvisibility=hidden)

install(TARGETS m20_drdds_zenoh_bridge DESTINATION bin)
