rs_add_library(rs_api SOURCES src/server.cpp DEPS rs_app rs_proto gRPC::grpc++_reflection)
rs_add_test(rs_api_test SOURCES test/api_test.cpp DEPS rs_api)
# conda-forge abseil is built with NDEBUG; absl::Mutex's inline destructor calls a debug-only symbol
# when NDEBUG is unset. TUs that include gRPC headers must agree with the library build.
target_compile_definitions(rs_api PRIVATE NDEBUG)
target_compile_definitions(rs_api_test PRIVATE NDEBUG)
# The console tests reuse the fake UDP drone of the app tests.
target_include_directories(rs_api_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../app/test")
