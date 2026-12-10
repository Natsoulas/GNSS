cmake_minimum_required(VERSION 3.16)
project(homesim_gnss VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(homesim
  src/ca_code.cpp
  src/gps_time.cpp
  src/coords.cpp
  src/ephemeris.cpp
  src/atmosphere.cpp
  src/nav_message.cpp
  src/synthesizer.cpp
  src/trajectory.cpp
)
target_include_directories(homesim PUBLIC include)

add_executable(homesim-gen apps/homesim_gen.cpp)
target_link_libraries(homesim-gen PRIVATE homesim)

enable_testing()
add_executable(homesim-tests tests/test_main.cpp tests/test_core.cpp tests/test_trajectory.cpp)
target_link_libraries(homesim-tests PRIVATE homesim)
target_compile_definitions(homesim-tests PRIVATE HOMESIM_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
add_test(NAME homesim-tests COMMAND homesim-tests)
