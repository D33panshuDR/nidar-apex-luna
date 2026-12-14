rs_add_library(rs_common
  SOURCES src/error.cpp src/types.cpp src/scheduler.cpp src/logger.cpp src/geo.cpp src/events.cpp src/config.cpp src/text_file.cpp
  DEPS fmt::fmt spdlog::spdlog yaml-cpp::yaml-cpp nlohmann_json::nlohmann_json rs_asio)

rs_add_test(rs_common_test
  SOURCES test/error_test.cpp test/scheduler_test.cpp test/geo_test.cpp test/config_test.cpp test/events_test.cpp
  DEPS rs_common)
target_compile_definitions(rs_common_test PRIVATE RS_CONFIG_DIR="${CMAKE_SOURCE_DIR}/../../config")
