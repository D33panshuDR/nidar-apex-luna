find_package(OpenSSL REQUIRED)
# tarang_core (third_party/tarang, vendored): the TarangConnect-LN driver. Its own warning set is not ours.
if(NOT TARGET tarang_core)
  set(TARANG_CORE_INSTALL OFF CACHE BOOL "" FORCE)
  add_subdirectory("${PROJECT_SOURCE_DIR}/../../third_party/tarang/core" "${CMAKE_BINARY_DIR}/third_party/tarang" SYSTEM)
  add_executable(tarang_cli "${PROJECT_SOURCE_DIR}/../../third_party/tarang/tools/tarang_cli.cpp")
  target_link_libraries(tarang_cli PRIVATE tarang::core)
  set_target_properties(tarang_cli PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/third_party/tarang")
endif()

rs_add_library(rs_lora
  SOURCES src/frames.cpp src/codec.cpp src/hub.cpp src/tarang_radio.cpp src/udp_sim_radio.cpp
  DEPS rs_comms rs_common rs_mavlink rs_asio tarang::core OpenSSL::Crypto)
rs_add_test(rs_lora_test
  SOURCES test/frames_test.cpp test/codec_test.cpp test/hub_test.cpp test/radio_test.cpp test/gateway_lora_test.cpp
  DEPS rs_lora)
target_compile_definitions(rs_lora_test PRIVATE RS_LORA_VECTORS="${PROJECT_SOURCE_DIR}/../../protocol/lora/vectors.json")
