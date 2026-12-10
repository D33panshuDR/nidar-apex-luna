rs_add_library(rs_persistence SOURCES src/event_store.cpp DEPS rs_common SQLite::SQLite3)
rs_add_test(rs_persistence_test SOURCES test/event_store_test.cpp DEPS rs_persistence)
