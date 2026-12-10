rs_add_library(rs_fleet SOURCES src/fleet.cpp DEPS rs_vehicle)
rs_add_test(rs_fleet_test SOURCES test/fleet_test.cpp DEPS rs_fleet)
