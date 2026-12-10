# C++ code generation for proto/rs/v1/*.proto (protoc + grpc_cpp_plugin from the pixi env).
set(RS_PROTO_ROOT "${CMAKE_SOURCE_DIR}/../../protocol/proto")
set(RS_PROTO_FILES common vehicle fleet mission events dev targets routes console)
set(RS_PROTO_OUT "${CMAKE_CURRENT_BINARY_DIR}/gen")
file(MAKE_DIRECTORY "${RS_PROTO_OUT}")

get_target_property(RS_GRPC_PLUGIN gRPC::grpc_cpp_plugin LOCATION)
set(RS_PROTO_SRCS "")
foreach(name ${RS_PROTO_FILES})
  set(src "${RS_PROTO_ROOT}/rs/v1/${name}.proto")
  set(outs "${RS_PROTO_OUT}/rs/v1/${name}.pb.cc" "${RS_PROTO_OUT}/rs/v1/${name}.pb.h"
           "${RS_PROTO_OUT}/rs/v1/${name}.grpc.pb.cc" "${RS_PROTO_OUT}/rs/v1/${name}.grpc.pb.h")
  add_custom_command(
    OUTPUT ${outs}
    COMMAND protobuf::protoc "--proto_path=${RS_PROTO_ROOT}" "--cpp_out=${RS_PROTO_OUT}"
            "--grpc_out=${RS_PROTO_OUT}" "--plugin=protoc-gen-grpc=${RS_GRPC_PLUGIN}" "${src}"
    DEPENDS "${src}" protobuf::protoc gRPC::grpc_cpp_plugin
    VERBATIM)
  list(APPEND RS_PROTO_SRCS "${RS_PROTO_OUT}/rs/v1/${name}.pb.cc" "${RS_PROTO_OUT}/rs/v1/${name}.grpc.pb.cc")
endforeach()

add_library(rs_proto STATIC ${RS_PROTO_SRCS})
target_include_directories(rs_proto SYSTEM PUBLIC "${RS_PROTO_OUT}")
target_link_libraries(rs_proto PUBLIC protobuf::libprotobuf gRPC::grpc++)
target_compile_definitions(rs_proto PRIVATE NDEBUG)
