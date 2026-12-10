# Generates MAVLink 2 C headers for the rescueswarm dialect with pymavlink's mavgen at build time.
set(RS_MAVLINK_DEFS "${CMAKE_SOURCE_DIR}/../../protocol/mavlink/message_definitions")
set(RS_MAVLINK_OUT "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(GLOB RS_MAVLINK_XML "${RS_MAVLINK_DEFS}/*.xml")

add_custom_command(
  OUTPUT "${RS_MAVLINK_OUT}/rescueswarm/mavlink.h"
  COMMAND "${Python3_EXECUTABLE}" -m pymavlink.tools.mavgen --lang=C --wire-protocol=2.0
          "--output=${RS_MAVLINK_OUT}" "${RS_MAVLINK_DEFS}/rescueswarm.xml"
  DEPENDS ${RS_MAVLINK_XML}
  COMMENT "mavgen: rescueswarm dialect"
  VERBATIM)
# MAV_CMD name strings (mavgen's C output has the numbers only), for the console.
add_custom_command(
  OUTPUT "${RS_MAVLINK_OUT}/rs_mav_cmd_names.hpp"
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/../../tools/gen_mav_cmd_names.py"
          "${RS_MAVLINK_DEFS}/rescueswarm.xml" "${RS_MAVLINK_OUT}/rs_mav_cmd_names.hpp"
  DEPENDS ${RS_MAVLINK_XML} "${CMAKE_SOURCE_DIR}/../../tools/gen_mav_cmd_names.py"
  COMMENT "MAV_CMD name table"
  VERBATIM)
add_custom_target(rs_mavlink_gen DEPENDS "${RS_MAVLINK_OUT}/rescueswarm/mavlink.h" "${RS_MAVLINK_OUT}/rs_mav_cmd_names.hpp")

add_library(rs_mavlink_headers INTERFACE)
add_dependencies(rs_mavlink_headers rs_mavlink_gen)
# SYSTEM: generated code is not held to our warning flags.
target_include_directories(rs_mavlink_headers SYSTEM INTERFACE "${RS_MAVLINK_OUT}")
