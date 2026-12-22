cmake_minimum_required(VERSION 3.8)
project(pr0_sim)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)

# horloge simulée allégée (500 Hz -> 100 Hz) : voir src/horloge.cpp
add_executable(horloge src/horloge.cpp)
ament_target_dependencies(horloge rclcpp rosgraph_msgs)
install(TARGETS horloge DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch models urdf web worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/localisation scripts/pilote scripts/outil scripts/vision scripts/mission scripts/bilan scripts/console scripts/milieu scripts/obstacles
  DESTINATION lib/${PROJECT_NAME})

ament_package()
