cmake_minimum_required(VERSION 3.16)

project(patchwork_experiment LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

find_package(PCL REQUIRED COMPONENTS
    common
    io
    filters
    visualization
    segmentation
    search
    kdtree
    sample_consensus
)

set(PATCHWORK_ROOT
    "$ENV{HOME}/eracing/external/patchwork-plusplus"
    CACHE PATH "Patchwork++ source directory"
)

set(PIPELINE_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/../../src/lidar_perception"
)

# Bibliotecas compartilhadas pelos experimentos

set(EXPERIMENT_LIBRARIES
    ${PCL_LIBRARIES}
    Eigen3::Eigen
    ${PATCHWORK_ROOT}/cpp/build/patchworkpp/libground_seg_cores.a
    ${PATCHWORK_ROOT}/cpp/build/common/libground_seg_common.a
)

set(EXPERIMENT_INCLUDES
    ${PCL_INCLUDE_DIRS}
    ${PATCHWORK_ROOT}/cpp/patchworkpp/include
    ${PATCHWORK_ROOT}/cpp/common/include
    ${PIPELINE_ROOT}/include
)

# Experimento original

add_executable(
    patchwork_test
    patchwork_test.cpp
)

target_include_directories(
    patchwork_test PRIVATE
    ${EXPERIMENT_INCLUDES}
)

target_link_libraries(
    patchwork_test PRIVATE
    ${EXPERIMENT_LIBRARIES}
)

# Comparador entre algoritmos

add_executable(
    compare_ground
    compare_ground.cpp
    ${PIPELINE_ROOT}/src/pipeline.cpp
)

target_include_directories(
    compare_ground PRIVATE
    ${EXPERIMENT_INCLUDES}
)

target_link_libraries(
    compare_ground PRIVATE
    ${EXPERIMENT_LIBRARIES}
)

# Benchmark automatizado

add_executable(
    benchmark_ground
    benchmark_ground.cpp
    ${PIPELINE_ROOT}/src/pipeline.cpp
)

target_include_directories(
    benchmark_ground PRIVATE
    ${EXPERIMENT_INCLUDES}
)

target_link_libraries(
    benchmark_ground PRIVATE
    ${EXPERIMENT_LIBRARIES}
)
# Benchmark temporal

add_executable(
    benchmark_temporal
    benchmark_temporal.cpp
    ${PIPELINE_ROOT}/src/pipeline.cpp
)

target_include_directories(
    benchmark_temporal PRIVATE
    ${EXPERIMENT_INCLUDES}
)

target_link_libraries(
    benchmark_temporal PRIVATE
    ${EXPERIMENT_LIBRARIES}
)
# Validacao visual dos candidatos

add_executable(
    validate_candidates
    validate_candidates.cpp
    ${PIPELINE_ROOT}/src/pipeline.cpp
)

target_include_directories(
    validate_candidates PRIVATE
    ${EXPERIMENT_INCLUDES}
)

target_link_libraries(
    validate_candidates PRIVATE
    ${EXPERIMENT_LIBRARIES}
)
