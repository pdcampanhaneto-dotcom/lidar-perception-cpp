
cmake_minimum_required(VERSION 3.16)

project(tutorial_pcl LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PCL 1.14 REQUIRED COMPONENTS
    common
    io
    visualization
    filters
    segmentation
    search
    kdtree
    sample_consensus
)

foreach(target
    visualize_cloud
    roi_filter
    ground_removal
    cone_detection
    lidar_pipeline
)

    add_executable(${target} ${target}.cpp)

    target_include_directories(${target} PRIVATE
        ${PCL_INCLUDE_DIRS}
    )

    target_link_libraries(${target} PRIVATE
        ${PCL_LIBRARIES}
    )

endforeach()
