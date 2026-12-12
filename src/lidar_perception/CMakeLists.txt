cmake_minimum_required(VERSION 3.16)

project(lidar_perception)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Dependencias ROS 2

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

# Dependencias externas

find_package(Eigen3 REQUIRED)

find_package(PCL 1.14 REQUIRED COMPONENTS
    common
    filters
    segmentation
    search
    kdtree
    sample_consensus
)

# Localizacao do Patchwork++

set(
    PATCHWORK_ROOT
    "$ENV{HOME}/eracing/external/patchwork-plusplus"
    CACHE PATH
    "Patchwork++ source directory"
)

set(
    PATCHWORK_CORE_LIBRARY
    "${PATCHWORK_ROOT}/cpp/build/patchworkpp/libground_seg_cores.a"
)

set(
    PATCHWORK_COMMON_LIBRARY
    "${PATCHWORK_ROOT}/cpp/build/common/libground_seg_common.a"
)

# Verificar se as bibliotecas existem

if(NOT EXISTS "${PATCHWORK_CORE_LIBRARY}")
    message(FATAL_ERROR
        "Biblioteca Patchwork++ nao encontrada: "
        "${PATCHWORK_CORE_LIBRARY}"
    )
endif()

if(NOT EXISTS "${PATCHWORK_COMMON_LIBRARY}")
    message(FATAL_ERROR
        "Biblioteca common nao encontrada: "
        "${PATCHWORK_COMMON_LIBRARY}"
    )
endif()

# Pipeline original

add_library(lidar_pipeline STATIC
    src/pipeline.cpp
)

target_include_directories(lidar_pipeline PUBLIC
    include
    ${PCL_INCLUDE_DIRS}
)

target_link_libraries(lidar_pipeline PUBLIC
    ${PCL_LIBRARIES}
)

# Segmentacao Patchwork++

add_library(patchwork_ground STATIC
    src/patchwork_ground.cpp
)

target_include_directories(patchwork_ground PRIVATE
    ${PATCHWORK_ROOT}/cpp/patchworkpp/include
    ${PATCHWORK_ROOT}/cpp/common/include
)

target_link_libraries(patchwork_ground
    PUBLIC
        lidar_pipeline
    PRIVATE
        Eigen3::Eigen
        ${PATCHWORK_CORE_LIBRARY}
        ${PATCHWORK_COMMON_LIBRARY}
)

# No ROS 2

add_executable(lidar_node
    src/lidar_node.cpp
)

ament_target_dependencies(lidar_node
    rclcpp
    sensor_msgs
    pcl_conversions
)

target_link_libraries(lidar_node
    lidar_pipeline
    patchwork_ground
)

# Instalacao

install(
    DIRECTORY launch rviz scripts
    DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
    lidar_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
