cmake_minimum_required(VERSION 3.8)
project(lsrc_mov_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(lsrc_interfaces REQUIRED)

set(dependencies
  rclcpp rclcpp_action control_msgs trajectory_msgs geometry_msgs std_msgs std_srvs pluginlib urdf
  lsrc_interfaces
)

add_library(${PROJECT_NAME} SHARED
  src/robot_config.cpp
  src/gait.cpp
  src/foot_trajectory_generator.cpp
  src/gait_tuner.cpp
  src/kinematic_translator.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen yaml-cpp::yaml-cpp)
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${dependencies})

add_executable(foot_trajectory_generator src/foot_trajectory_generator_main.cpp)
target_link_libraries(foot_trajectory_generator ${PROJECT_NAME})
add_executable(kinematic_translator src/kinematic_translator_main.cpp)
target_link_libraries(kinematic_translator ${PROJECT_NAME})
add_executable(gait_tuner src/gait_tuner_main.cpp)
target_link_libraries(gait_tuner ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS foot_trajectory_generator kinematic_translator gait_tuner DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/create_robot_package DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch templates DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies} Eigen3 yaml-cpp)
ament_package()
