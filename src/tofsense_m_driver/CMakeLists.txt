cmake_minimum_required(VERSION 3.8)
project(tofsense_m_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TofsenseMPixel.msg"
  "msg/TofsenseMFrame.msg"
  DEPENDENCIES std_msgs
)

add_executable(tofsense_m_node
  src/protocol.cpp
  src/tofsense_m_node.cpp)

target_include_directories(tofsense_m_node PRIVATE
  include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp)

ament_target_dependencies(tofsense_m_node
  rclcpp
  std_msgs
  sensor_msgs)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME}
  rosidl_typesupport_cpp)
target_link_libraries(tofsense_m_node "${cpp_typesupport_target}")

install(TARGETS tofsense_m_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

install(FILES LICENSE README.md
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()

  add_executable(test_protocol
    test/test_protocol.cpp
    src/protocol.cpp)
  target_include_directories(test_protocol PRIVATE include)
  add_test(NAME protocol_parser COMMAND test_protocol)
endif()

ament_package()
