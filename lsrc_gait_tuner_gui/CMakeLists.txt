cmake_minimum_required(VERSION 3.8)
project(lsrc_gait_tuner_gui)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_executable(gait_tuner_gui src/gait_tuner_gui.cpp)
target_compile_features(gait_tuner_gui PUBLIC cxx_std_17)
target_link_libraries(gait_tuner_gui Qt5::Widgets)
ament_target_dependencies(gait_tuner_gui rclcpp rcl_interfaces std_msgs std_srvs)

install(TARGETS gait_tuner_gui DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
