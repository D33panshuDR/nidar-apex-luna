cmake_minimum_required(VERSION 3.28)
project(rescueswarm_core VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

set(RS_SANITIZE "" CACHE STRING "Comma-separated sanitizers, e.g. address,undefined or thread")
option(RS_WERROR "Treat warnings as errors" ON)

find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(fmt CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(GTest CONFIG REQUIRED)
find_package(Protobuf CONFIG REQUIRED)
find_package(gRPC CONFIG REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(CLI11 CONFIG REQUIRED)
find_path(ASIO_INCLUDE_DIR asio.hpp REQUIRED)

add_library(rs_asio INTERFACE)
target_include_directories(rs_asio SYSTEM INTERFACE "${ASIO_INCLUDE_DIR}")
target_compile_definitions(rs_asio INTERFACE ASIO_STANDALONE ASIO_NO_DEPRECATED)
target_link_libraries(rs_asio INTERFACE Threads::Threads)

# Warning and sanitizer flags for our own targets only.
add_library(rs_warnings INTERFACE)
target_compile_options(rs_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor
                                             -Wold-style-cast -Woverloaded-virtual -Wimplicit-fallthrough -Wno-missing-field-initializers)
if(RS_WERROR)
  target_compile_options(rs_warnings INTERFACE -Werror)
endif()
if(RS_SANITIZE)
  add_compile_options(-fsanitize=${RS_SANITIZE} -fno-omit-frame-pointer)
  add_link_options(-fsanitize=${RS_SANITIZE})
endif()

enable_testing()
include(GoogleTest)

# rs_add_library(<name> SOURCES ... DEPS ...): one static library per module with include/ as public dir.
function(rs_add_library name)
  cmake_parse_arguments(ARG "" "" "SOURCES;DEPS" ${ARGN})
  add_library(${name} STATIC ${ARG_SOURCES})
  target_include_directories(${name} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
  target_link_libraries(${name} PUBLIC ${ARG_DEPS} PRIVATE rs_warnings)
endfunction()

# rs_add_test(<name> SOURCES ... DEPS ...)
function(rs_add_test name)
  cmake_parse_arguments(ARG "" "" "SOURCES;DEPS" ${ARGN})
  add_executable(${name} ${ARG_SOURCES})
  target_link_libraries(${name} PRIVATE ${ARG_DEPS} GTest::gtest GTest::gmock GTest::gtest_main rs_warnings)
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 30 PROPERTIES TIMEOUT 120)
endfunction()

add_subdirectory(third_party/mavlink)
add_subdirectory(proto)
# Modules in dependency order; a module is skipped until it has a CMakeLists.txt (incremental bring-up).
foreach(dir libs/common libs/mavlink libs/comms libs/lora libs/vehicle libs/fleet libs/safety libs/persistence
            libs/devtools libs/app libs/api apps/rs_core)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${dir}/CMakeLists.txt")
    add_subdirectory(${dir})
  endif()
endforeach()
