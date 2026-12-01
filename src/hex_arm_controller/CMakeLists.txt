cmake_minimum_required(VERSION 3.16)
project(hex_arm_controller VERSION 0.1.0 LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
find_package(hex_arm_protocol REQUIRED)
find_program(CARGO_EXECUTABLE cargo REQUIRED)
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../hex-arm/Cargo.toml")
  message(FATAL_ERROR "Missing sibling SDK at src/hex-arm. Import hex_arm.repos at the workspace root.")
endif()
set(cargo_target_dir "${CMAKE_CURRENT_BINARY_DIR}/cargo")
set(controller_binary "${cargo_target_dir}/release/hex_arm_controller")

add_custom_target(${PROJECT_NAME}_cargo ALL
  COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${cargo_target_dir}
    HEX_ARM_PROTO_FILE=${hex_arm_protocol_PROTO_FILE}
    ${CARGO_EXECUTABLE} build --release --locked --bin hex_arm_controller
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  BYPRODUCTS ${controller_binary}
  USES_TERMINAL
  VERBATIM)

install(PROGRAMS ${controller_binary} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
# Compatibility export for existing clients; the source of truth is hex_arm_protocol.
install(FILES "${hex_arm_protocol_PROTO_FILE}" DESTINATION share/${PROJECT_NAME}/proto)

if(BUILD_TESTING)
  add_test(NAME ${PROJECT_NAME}_rust_tests
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${cargo_target_dir}
      HEX_ARM_PROTO_FILE=${hex_arm_protocol_PROTO_FILE}
      ${CARGO_EXECUTABLE} test --locked)
  set_tests_properties(${PROJECT_NAME}_rust_tests PROPERTIES
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" TIMEOUT 180)
endif()

ament_package()
