cmake_minimum_required(VERSION 3.16)

project(tutorial_pcl LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PCL 1.14 REQUIRED
    COMPONENTS common io visualization filters
)

add_executable(visualize_cloud visualize_cloud.cpp)

target_include_directories(visualize_cloud PRIVATE
    ${PCL_INCLUDE_DIRS}
)

target_link_libraries(visualize_cloud PRIVATE
    ${PCL_LIBRARIES}
)

add_executable(roi_filter roi_filter.cpp)

target_include_directories(roi_filter PRIVATE
    ${PCL_INCLUDE_DIRS}
)

target_link_libraries(roi_filter PRIVATE
    ${PCL_LIBRARIES}
)
