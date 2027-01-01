cmake_minimum_required(VERSION 3.20)
project(sim2_mujoco LANGUAGES CXX)
find_package(Python REQUIRED COMPONENTS Interpreter)
foreach(pkg IN ITEMS mujoco nlohmann_json)
  execute_process(COMMAND "${Python_EXECUTABLE}" -c
    "import importlib.util; print(next(iter(importlib.util.find_spec('${pkg}').submodule_search_locations)))"
    OUTPUT_VARIABLE ${pkg}_dir OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
endforeach()

add_library(sim2_mujoco MODULE mujoco.cpp)
target_compile_features(sim2_mujoco PRIVATE cxx_std_17)
target_compile_options(sim2_mujoco PRIVATE -ffp-contract=off -Wall -Wextra)
target_include_directories(sim2_mujoco PRIVATE
  "${mujoco_dir}/include" "${nlohmann_json_dir}/include")
file(GLOB libmujoco "${mujoco_dir}/libmujoco.*.dylib" "${mujoco_dir}/libmujoco.so.*")
target_link_libraries(sim2_mujoco PRIVATE "${libmujoco}")
set_target_properties(sim2_mujoco PROPERTIES PREFIX "" BUILD_WITH_INSTALL_RPATH YES INSTALL_RPATH "$ORIGIN/../mujoco")
if(APPLE)
  # The wheel stores the library beside its headers, outside its framework path.
  set_target_properties(sim2_mujoco PROPERTIES INSTALL_RPATH "@loader_path/../mujoco")
  get_filename_component(libname "${libmujoco}" NAME)
  add_custom_command(TARGET sim2_mujoco POST_BUILD
    COMMAND install_name_tool -change "@rpath/mujoco.framework/Versions/A/${libname}"
            "@loader_path/../mujoco/${libname}" $<TARGET_FILE:sim2_mujoco>
    COMMAND codesign --force --sign - $<TARGET_FILE:sim2_mujoco>)
endif()
install(TARGETS sim2_mujoco LIBRARY DESTINATION dimos_sim2_mujoco)
