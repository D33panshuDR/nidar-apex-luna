rs_add_library(rs_app SOURCES src/commander.cpp src/mission_desk.cpp src/route_runner.cpp src/console.cpp src/preflight.cpp src/param_file.cpp src/sysid_change.cpp src/signal_map.cpp src/gcs_app.cpp DEPS rs_safety rs_persistence rs_comms rs_lora rs_asio yaml-cpp::yaml-cpp)
rs_add_test(rs_app_test SOURCES test/commander_test.cpp test/mission_desk_test.cpp test/route_runner_test.cpp test/gcs_app_test.cpp test/console_test.cpp test/preflight_test.cpp test/param_file_test.cpp test/sysid_change_test.cpp test/signal_map_test.cpp DEPS rs_app)
target_include_directories(rs_app_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../fleet/test ${CMAKE_CURRENT_SOURCE_DIR}/../comms/test
                                               ${CMAKE_CURRENT_SOURCE_DIR}/../vehicle/test)
