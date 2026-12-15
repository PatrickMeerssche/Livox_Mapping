cmake_minimum_required(VERSION 3.8)
project(livox_mapping)

find_package(ament_cmake REQUIRED)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(RUST_BIN_RELEASE "${REPO_ROOT}/target/release/Livox_Mapping")
set(RUST_BIN_ROOT "${REPO_ROOT}/Livox_Mapping")

# If the Rust binary was not prebuilt via ./Build.sh, invoke ./Build.sh automatically.
if(EXISTS "${RUST_BIN_RELEASE}")
  set(LIVOX_MAPPING_BIN "${RUST_BIN_RELEASE}")
elseif(EXISTS "${RUST_BIN_ROOT}")
  set(LIVOX_MAPPING_BIN "${RUST_BIN_ROOT}")
else()
  add_custom_command(
    OUTPUT "${RUST_BIN_RELEASE}"
    COMMAND bash "${REPO_ROOT}/Build.sh"
    WORKING_DIRECTORY "${REPO_ROOT}"
    COMMENT "Building Livox_Mapping Rust binary with ROS 2 (r2r) support"
  )
  add_custom_target(livox_mapping_rust_bin ALL DEPENDS "${RUST_BIN_RELEASE}")
  set(LIVOX_MAPPING_BIN "${RUST_BIN_RELEASE}")
endif()

install(
  PROGRAMS "${LIVOX_MAPPING_BIN}"
  DESTINATION "lib/${PROJECT_NAME}"
  RENAME "Livox_Mapping"
)

install(
  DIRECTORY launch rviz
  DESTINATION "share/${PROJECT_NAME}"
)

install(
  FILES "${REPO_ROOT}/config.yaml"
  DESTINATION "share/${PROJECT_NAME}"
)

install(
  DIRECTORY "${REPO_ROOT}/profiles"
  DESTINATION "share/${PROJECT_NAME}"
)

ament_package()
