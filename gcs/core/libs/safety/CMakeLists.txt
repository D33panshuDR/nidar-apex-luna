rs_add_library(rs_safety SOURCES src/failsafe.cpp DEPS rs_fleet)
rs_add_test(rs_safety_test SOURCES test/failsafe_test.cpp DEPS rs_safety)
target_include_directories(rs_safety_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../fleet/test)
