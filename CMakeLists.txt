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
  src/sink.cpp
  src/pluto_sink.cpp
  src/commands.cpp
  src/scenario_file.cpp
  src/control_server.cpp
)
target_include_directories(homesim PUBLIC include)
find_package(Threads REQUIRED)
target_link_libraries(homesim PUBLIC Threads::Threads)

# Optional ADALM-Pluto support through libiio (e.g. `sudo apt install libiio-dev`).
option(HOMESIM_WITH_IIO "Build the ADALM-Pluto sink if libiio is found" ON)
if(HOMESIM_WITH_IIO)
  find_path(IIO_INCLUDE_DIR iio.h)
  find_library(IIO_LIBRARY iio)
  if(IIO_INCLUDE_DIR AND IIO_LIBRARY)
    message(STATUS "libiio found: ADALM-Pluto output enabled")
    target_compile_definitions(homesim PRIVATE HOMESIM_WITH_IIO)
    target_include_directories(homesim PRIVATE ${IIO_INCLUDE_DIR})
    target_link_libraries(homesim PRIVATE ${IIO_LIBRARY})
  else()
    message(STATUS "libiio not found: building without ADALM-Pluto output")
  endif()
endif()

add_executable(homesim-gen apps/homesim_gen.cpp)
target_link_libraries(homesim-gen PRIVATE homesim)

enable_testing()
add_executable(homesim-tests tests/test_main.cpp tests/test_core.cpp tests/test_trajectory.cpp tests/test_sink.cpp tests/test_control.cpp tests/test_impairments.cpp)
target_link_libraries(homesim-tests PRIVATE homesim)
target_compile_definitions(homesim-tests PRIVATE HOMESIM_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
add_test(NAME homesim-tests COMMAND homesim-tests)
