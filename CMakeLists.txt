cmake_minimum_required(VERSION 3.20)
project(tubitak LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_executable(tubitak
  src/main.cpp
  src/instance.cpp
  src/solution.cpp
  src/packing.cpp
  src/routing.cpp
  src/hybrid.cpp
  src/io.cpp
)

target_include_directories(tubitak PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(MSVC)
  target_compile_options(tubitak PRIVATE /W4)
else()
  target_compile_options(tubitak PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Place the binary at build/tubitak(.exe) for a stable F5 path.
set_target_properties(tubitak PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
)
