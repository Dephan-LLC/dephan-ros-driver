cmake_minimum_required(VERSION 3.10)
project(mech_lidar_driver)

find_package(catkin REQUIRED COMPONENTS
  diagnostic_msgs
  geometry_msgs
  roscpp
  sensor_msgs
  std_msgs
  visualization_msgs
)
find_package(Threads REQUIRED)
find_package(nlohmann_json 3.6.0 REQUIRED)
find_path(TINS_INCLUDE_DIR tins/tins.h)
find_library(TINS_LIBRARY NAMES tins)
if(NOT TINS_INCLUDE_DIR OR NOT TINS_LIBRARY)
  message(FATAL_ERROR "libtins headers and library are required. Install libtins-dev.")
endif()

catkin_package()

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
target_include_directories(${PROJECT_NAME}_core PUBLIC
  include
  ${catkin_INCLUDE_DIRS}
  ${TINS_INCLUDE_DIR}
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  ${catkin_LIBRARIES}
  ${TINS_LIBRARY}
  nlohmann_json::nlohmann_json
  Threads::Threads
)
add_dependencies(${PROJECT_NAME}_core ${catkin_EXPORTED_TARGETS})

add_executable(mech_driver src/dephan_node.cpp)
target_link_libraries(mech_driver PRIVATE ${PROJECT_NAME}_core)

if(CATKIN_ENABLE_TESTING)
  foreach(test_name IN ITEMS
    driver_cli_test
    driver_config_test
    driver_diagnostics_test
    http_client_test
    packet_handler_mech_test
    receiver_socket_test
    safety_zone_markers_test
  )
    catkin_add_gtest(${test_name} test/${test_name}.cpp)
    if(TARGET ${test_name})
      target_link_libraries(${test_name} ${PROJECT_NAME}_core gtest_main)
    endif()
  endforeach()
endif()

install(TARGETS mech_driver RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY configs launch rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES samples/room_corridor.pcap DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/samples)
