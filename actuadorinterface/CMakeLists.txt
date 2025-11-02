cmake_minimum_required(VERSION 3.10)
project(actuadorinterface)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/bts7960_actuator.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC include)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} pigpio)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs
)

pluginlib_export_plugin_description_file(hardware_interface actuadorinterface.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)
install(FILES actuadorinterface.xml DESTINATION share/${PROJECT_NAME})

# Tests (opcional) - verifica carga del plugin
find_package(ament_cmake_gmock QUIET)
if(ament_cmake_gmock_FOUND)
  ament_add_gmock(test_load_bts7960 test/test_load_bts7960.cpp)
  if(TARGET test_load_bts7960)
    target_link_libraries(test_load_bts7960 ${PROJECT_NAME})
    ament_target_dependencies(test_load_bts7960 hardware_interface pluginlib)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

ament_package()
