cmake_minimum_required(VERSION 3.16)

project(lidar_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(PCL 1.14 REQUIRED COMPONENTS
    common
    filters
    segmentation
    search
    kdtree
    sample_consensus
)

add_library(lidar_pipeline
    src/pipeline.cpp
)

target_include_directories(lidar_pipeline PUBLIC
    include
    ${PCL_INCLUDE_DIRS}
)

target_link_libraries(lidar_pipeline
    ${PCL_LIBRARIES}
)

add_executable(lidar_node
    src/lidar_node.cpp
)

install(
    DIRECTORY launch rviz scripts
    DESTINATION share/${PROJECT_NAME}
)

ament_target_dependencies(lidar_node
    rclcpp
    sensor_msgs
    pcl_conversions
)

target_link_libraries(lidar_node
    lidar_pipeline
)

install(TARGETS
    lidar_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
