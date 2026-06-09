cmake_minimum_required(VERSION 3.8)
project(at75_cannode_hw)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# 把 ARM SDK 放到：
# src/at75_cannode_hw/third_party/eyou_canopen_sdk/include/eu_canopen.h
# src/at75_cannode_hw/third_party/eyou_canopen_sdk/lib/libeu_canopen.so 等
set(EYOU_CANOPEN_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/eyou_canopen_sdk)
set(EYOU_CANOPEN_INCLUDE_DIR ${EYOU_CANOPEN_SDK_DIR}/include)
set(EYOU_CANOPEN_LIB_DIR ${EYOU_CANOPEN_SDK_DIR}/lib)
set(EYOU_CANOPEN_LIB ${EYOU_CANOPEN_LIB_DIR}/libeu_canopen.so)

if(NOT EXISTS ${EYOU_CANOPEN_LIB})
  message(FATAL_ERROR "Cannot find ${EYOU_CANOPEN_LIB}. Copy the ARM SDK into third_party/eyou_canopen_sdk first.")
endif()

add_library(
  at75_cannode_hw
  SHARED
  src/at75_canopen_system.cpp
)

target_include_directories(
  at75_cannode_hw
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${EYOU_CANOPEN_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  at75_cannode_hw
  rclcpp
  hardware_interface
  pluginlib
  rclcpp_lifecycle
)

target_link_libraries(
  at75_cannode_hw
  ${EYOU_CANOPEN_LIB}
  pthread
)

# 让 libat75_cannode_hw.so 在运行时能从同目录找到 SDK 的 .so
set_target_properties(at75_cannode_hw PROPERTIES
  BUILD_RPATH "${EYOU_CANOPEN_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN"
)

pluginlib_export_plugin_description_file(
  hardware_interface
  at75_cannode_hw.xml
)

install(
  TARGETS at75_cannode_hw
  EXPORT export_at75_cannode_hw
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

# 安装 SDK 动态库。注意：不要把 x86 和 aarch64 的库混在一起。
install(
  DIRECTORY ${EYOU_CANOPEN_LIB_DIR}/
  DESTINATION lib
  FILES_MATCHING PATTERN "*.so*"
)

install(
  FILES at75_cannode_hw.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(at75_cannode_hw)
ament_export_dependencies(
  rclcpp
  hardware_interface
  pluginlib
  rclcpp_lifecycle
)

ament_package()
