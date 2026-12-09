cmake_minimum_required(VERSION 3.8)
project(auto_robot_modelling)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes worlds launch config scripts reference
        DESTINATION share/${PROJECT_NAME})
ament_package()
