# tarang_core: UI-independent protocol, device driver and utilities.
add_library(tarang_core
  src/bytes.cpp
  src/protocol.cpp
  src/frame.cpp
  src/parameters.cpp
  src/radio.cpp
  src/serial_port.cpp
  src/device.cpp
  src/logger.cpp
  src/sim_transport.cpp
)
add_library(tarang::core ALIAS tarang_core)

target_include_directories(tarang_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(tarang_core PUBLIC cxx_std_17)
target_compile_options(tarang_core PRIVATE ${TARANG_WARNINGS})
set_target_properties(tarang_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

find_package(Threads REQUIRED)
target_link_libraries(tarang_core PUBLIC Threads::Threads)

option(TARANG_CORE_INSTALL "Install tarang_core headers, library and CMake package" ON)
if(TARANG_CORE_INSTALL)
  install(TARGETS tarang_core EXPORT tarangTargets ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
  install(DIRECTORY include/ DESTINATION include)
  install(EXPORT tarangTargets NAMESPACE tarang:: DESTINATION lib/cmake/tarang)
endif()
