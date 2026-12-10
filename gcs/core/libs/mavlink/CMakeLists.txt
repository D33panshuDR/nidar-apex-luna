rs_add_library(rs_mavlink SOURCES src/util.cpp src/tlog.cpp DEPS rs_mavlink_headers fmt::fmt)
rs_add_test(rs_mavlink_test SOURCES test/util_test.cpp DEPS rs_mavlink)
