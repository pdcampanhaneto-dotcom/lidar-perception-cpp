#include <iostream>
#include <iomanip>
#include <chrono>
#include <string>
#include <vector>
#include <cmath>
#include <exception>

#include <Eigen/Dense>

#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/visualization/pcl_visualizer.h>

#include <patchwork/patchworkpp.h>

#include "lidar_perception/pipeline.hpp"

using Clock = std::chrono::steady_clock;


// Estrutura para armazenar os resultados
// de cada pipeline.

struct PipelineResult
{
    Cloud::Ptr obstacles;

    std::vector<pcl::PointIndices> clusters;

    std::vector<Cone> cones;

    double ground_ms = 0.0;
    double total_ms = 0.0;
};


// Calcular tempo em milissegundos.

double elapsedMs(
    Clock::time_point start,
    Clock::time_point end
)
{
    return std::chrono::duration<
        double, std::milli
    >(end - start).count();
}


// Converter PCL para Eigen.

Eigen::MatrixXf pclToEigen(
    const Cloud::ConstPtr& cloud
)
{
    Eigen::MatrixXf matrix(cloud->size(), 4);

    for (std::size_t i = 0; i < cloud->size(); i++)
    {
        matrix(i, 0) = cloud->points[i].x;
        matrix(i, 1) = cloud->points[i].y;
        matrix(i, 2) = cloud->points[i].z;
        matrix(i, 3) = 0.0f;
    }

    return matrix;
}


// Converter Eigen para PCL.

Cloud::Ptr eigenToPcl(
    const Eigen::MatrixX3f& matrix
)
{
    auto cloud = pcl::make_shared<Cloud>();

    cloud->reserve(matrix.rows());

    for (Eigen::Index i = 0; i < matrix.rows(); i++)
    {
        cloud->push_back(Point(
            matrix(i, 0),
            matrix(i, 1),
            matrix(i, 2)
        ));
    }

    return cloud;
}


// Pipeline MLESAC.

PipelineResult runMlesac(
    const Cloud::ConstPtr& cloud
)
{
    PipelineResult result;

    auto start = Clock::now();

    auto roi = filterROI(cloud);

    auto ground_start = Clock::now();

    result.obstacles = removeGround(roi);

    auto ground_end = Clock::now();

    result.ground_ms =
        elapsedMs(ground_start, ground_end);

    if (!result.obstacles)
    {
        result.total_ms =
            elapsedMs(start, Clock::now());

        return result;
    }

    result.clusters =
        extractClusters(result.obstacles);

    result.cones =
        detectCones(
            result.obstacles,
            result.clusters
        );

    result.total_ms =
        elapsedMs(start, Clock::now());

    return result;
}


// Pipeline Patchwork++.

PipelineResult runPatchwork(
    const Cloud::ConstPtr& cloud,
    patchwork::PatchWorkpp& estimator
)
{
    PipelineResult result;

    auto start = Clock::now();

    auto matrix = pclToEigen(cloud);

    auto ground_start = Clock::now();

    estimator.estimateGround(matrix);

    auto ground_end = Clock::now();

    result.ground_ms =
        elapsedMs(ground_start, ground_end);

    auto nonground =
        eigenToPcl(estimator.getNonground());

    result.obstacles = filterROI(nonground);

    result.clusters =
        extractClusters(result.obstacles);

    result.cones =
        detectCones(
            result.obstacles,
            result.clusters
        );

    result.total_ms =
        elapsedMs(start, Clock::now());

    return result;
}


// Imprimir resultados.

void printResult(
    const std::string& name,
    const PipelineResult& result
)
{
    std::cout << "\n=== " << name << " ===\n";

    if (!result.obstacles)
    {
        std::cout << "Falha na segmentacao\n";
        return;
    }

    std::cout
        << "Obstaculos no ROI: "
        << result.obstacles->size() << "\n"
        << "Clusters: "
        << result.clusters.size() << "\n"
        << "Cones candidatos: "
        << result.cones.size() << "\n"
        << "Tempo segmentacao: "
        << result.ground_ms << " ms\n"
        << "Tempo pipeline: "
        << result.total_ms << " ms\n";

    for (std::size_t i = 0;
         i < result.cones.size();
         i++)
    {
        const auto& cone = result.cones[i];

        std::cout
            << "Cone " << i + 1
            << " | X: " << cone.centroid.x
            << " | Y: " << cone.centroid.y
            << " | Z: " << cone.centroid.z
            << " | Altura: " << cone.height
            << " | Largura: " << cone.width
            << " | Profundidade: " << cone.depth
            << " | Pontos: " << cone.point_count
            << "\n";
    }
}


// Adicionar resultados a um viewport.

void addResultToViewer(
    pcl::visualization::PCLVisualizer& viewer,
    const Cloud::ConstPtr& roi,
    const PipelineResult& result,
    const std::string& name,
    int viewport
)
{
    pcl::visualization::
        PointCloudColorHandlerCustom<Point>
        roi_color(roi, 100, 100, 100);

    viewer.addPointCloud<Point>(
        roi,
        roi_color,
        name + "_roi",
        viewport
    );

    viewer.setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        1,
        name + "_roi",
        viewport
    );

    if (!result.obstacles)
    {
        viewer.addText(
            name + " - falha na segmentacao",
            10, 10,
            name + "_text",
            viewport
        );

        return;
    }

    pcl::visualization::
        PointCloudColorHandlerCustom<Point>
        obstacle_color(
            result.obstacles, 255, 60, 60
        );

    viewer.addPointCloud<Point>(
        result.obstacles,
        obstacle_color,
        name + "_obstacles",
        viewport
    );

    viewer.setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        3,
        name + "_obstacles",
        viewport
    );

    for (std::size_t i = 0;
         i < result.cones.size();
         i++)
    {
        viewer.addSphere(
            result.cones[i].centroid,
            0.06,
            0.0, 1.0, 0.0,
            name + "_cone_" + std::to_string(i),
            viewport
        );
    }

    viewer.addText(
        name + " | Cones: " +
        std::to_string(result.cones.size()),
        10, 10,
        name + "_text",
        viewport
    );
}


// Programa principal.

int main(int argc, char** argv)
{
    if (argc < 2 || argc > 3)
    {
        std::cerr
            << "Uso: ./compare_ground "
            << "arquivo.pcd [th_dist]\n";

        return 1;
    }

    double th_dist = 0.03;

    if (argc == 3)
    {
        try
        {
            th_dist = std::stod(argv[2]);
        }
        catch (const std::exception&)
        {
            std::cerr << "Limiar invalido\n";
            return 1;
        }
    }

    if (!std::isfinite(th_dist) || th_dist <= 0.0)
    {
        std::cerr << "Limiar invalido\n";
        return 1;
    }

    auto cloud = pcl::make_shared<Cloud>();

    if (pcl::io::loadPCDFile<Point>(
        argv[1], *cloud
    ) < 0)
    {
        std::cerr << "Erro ao carregar PCD\n";
        return 1;
    }

    std::vector<int> valid_indices;

    pcl::removeNaNFromPointCloud(
        *cloud, *cloud, valid_indices
    );

    if (cloud->empty())
    {
        std::cerr << "Nuvem vazia\n";
        return 1;
    }

    // Configurar Patchwork++.

    patchwork::Params params;

    params.verbose = false;
    params.enable_RNR = false;

    params.sensor_height = 0.716;
    params.min_range = 0.5;
    params.max_range = 20.0;
    params.th_dist = th_dist;

    patchwork::PatchWorkpp estimator(params);

    // Executar as duas pipelines.

    auto mlesac = runMlesac(cloud);

    auto patchwork = runPatchwork(
        cloud, estimator
    );

    auto roi = filterROI(cloud);

    std::cout << std::fixed
              << std::setprecision(4);

    std::cout
        << "\nPontos originais: "
        << cloud->size() << "\n"
        << "Pontos no ROI: "
        << roi->size() << "\n"
        << "Patchwork th_dist: "
        << th_dist << " m\n";

    printResult("MLESAC", mlesac);

    printResult("Patchwork++", patchwork);

    // Visualizacao lado a lado.

    pcl::visualization::PCLVisualizer viewer(
        "MLESAC vs Patchwork++"
    );

    int left = 0;
    int right = 0;

    viewer.createViewPort(
        0.0, 0.0, 0.5, 1.0, left
    );

    viewer.createViewPort(
        0.5, 0.0, 1.0, 1.0, right
    );

    viewer.setBackgroundColor(
        0.05, 0.05, 0.05, left
    );

    viewer.setBackgroundColor(
        0.05, 0.05, 0.05, right
    );

    addResultToViewer(
        viewer, roi, mlesac,
        "MLESAC", left
    );

    addResultToViewer(
        viewer, roi, patchwork,
        "Patchwork++", right
    );

    viewer.initCameraParameters();

    viewer.spin();

    return 0;
}
