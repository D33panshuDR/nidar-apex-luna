rs_add_library(rs_vehicle
  SOURCES src/telemetry.cpp src/command_service.cpp src/param_service.cpp src/fence_service.cpp src/gcs_heartbeat.cpp src/arducopter_vehicle.cpp
  DEPS rs_comms)
rs_add_test(rs_vehicle_test
  SOURCES test/command_service_test.cpp test/vehicle_test.cpp test/fence_service_test.cpp
  DEPS rs_vehicle)
