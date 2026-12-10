add_executable(rs_core main.cpp)
target_link_libraries(rs_core PRIVATE rs_api CLI11::CLI11 rs_warnings)
target_compile_definitions(rs_core PRIVATE NDEBUG)  # includes gRPC headers via rs_api (see libs/api)
