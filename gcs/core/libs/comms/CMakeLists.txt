rs_add_library(rs_comms
  SOURCES src/routing.cpp src/link_health.cpp src/codecs.cpp src/adapters.cpp src/gateway.cpp
  DEPS rs_common rs_mavlink rs_asio)
rs_add_test(rs_comms_test
  SOURCES test/routing_test.cpp test/link_health_test.cpp test/gateway_test.cpp test/adapters_test.cpp
  DEPS rs_comms)
