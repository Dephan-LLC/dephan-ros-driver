cmake_minimum_required(VERSION 3.18)
project(mech_lidar_driver)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(nlohmann_json 3.6.0 REQUIRED)
find_path(TINS_INCLUDE_DIR tins/tins.h REQUIRED)
find_library(TINS_LIBRARY NAMES tins REQUIRED)

add_library(${PROJECT_NAME}_core STATIC
  src/driver_cli.cpp
  src/driver_config.cpp
  src/driver_diagnostics.cpp
  src/driver_runtime.cpp
  src/full_scan_assembler.cpp
  src/http_client.cpp
  src/packet_handler_mech.cpp
  src/receiver_socket.cpp
  src/ros_driver.cpp
  src/safety_zone_markers.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_core PUBLIC include ${TINS_INCLUDE_DIR})
ament_target_dependencies(${PROJECT_NAME}_core PUBLIC
  diagnostic_msgs
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  visualization_msgs
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  ${TINS_LIBRARY}
  nlohmann_json::nlohmann_json
  Threads::Threads
)

add_executable(mech_driver src/dephan_node.cpp)
target_link_libraries(mech_driver PRIVATE ${PROJECT_NAME}_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name IN ITEMS
    driver_cli_test
    driver_config_test
    driver_diagnostics_test
    http_client_test
    packet_handler_mech_test
    receiver_socket_test
    safety_zone_markers_test
  )
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME}_core)
  endforeach()
endif()

install(TARGETS mech_driver DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY configs launch rviz DESTINATION share/${PROJECT_NAME})
install(FILES samples/room_corridor.pcap DESTINATION share/${PROJECT_NAME}/samples)

ament_package()
