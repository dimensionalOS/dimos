# Copyright 2026 Dimensional Inc.
# SPDX-License-Identifier: Apache-2.0

add_executable(lifecycle_probe lifecycle_probe.cpp)
target_link_libraries(lifecycle_probe PRIVATE dimos_native)
target_compile_options(lifecycle_probe PRIVATE -Wall -Wextra -Werror)
install(TARGETS lifecycle_probe RUNTIME DESTINATION bin)
