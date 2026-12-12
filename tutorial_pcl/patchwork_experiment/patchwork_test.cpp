#include <cmath>
#include <exception>
#include <iostream>
#include <chrono>
#include <string>

#include <Eigen/Dense>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/visualization/pcl_visualizer.h>

#include <patchwork/patchworkpp.h>

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;


// PCL -> Eigen
Eigen::MatrixXf pclToEigen(
    const Cloud::ConstPtr& cloud
) {
    Eigen::MatrixXf matrix(cloud->size(), 4);

    for (std::size_t i = 0; i < cloud->size(); i++) {
        matrix(i, 0) = cloud->points[i].x;
        matrix(i, 1) = cloud->points[i].y;
        matrix(i, 2) = cloud->points[i].z;

        // Dataset sem intensidade.
        matrix(i, 3) = 0.0f;
    }

    return matrix;
}


// Eigen -> PCL
Cloud::Ptr eigenToPcl(
    const Eigen::MatrixX3f& matrix
) {
    Cloud::Ptr cloud(new Cloud);

    cloud->reserve(matrix.rows());

    for (Eigen::Index i = 0; i < matrix.rows(); i++) {
        cloud->push_back(Point(
            matrix(i, 0),
            matrix(i, 1),
            matrix(i, 2)
        ));
    }

    return cloud;
}


// Contagem dos pontos dentro do ROI atual
std::size_t countROI(
    const Cloud::ConstPtr& cloud
) {
    std::size_t count = 0;

    for (const auto& p : cloud->points) {
        if (
            p.x >= -1.5f &&
            p.x <=  1.5f &&
            p.y >=  1.2f &&
            p.y <=  7.0f
        ) {
            count++;
        }
    }

    return count;
}

int main(int argc, char** argv) {

    if (argc < 2 || argc > 3) {
        std::cerr
            << "Uso: ./patchwork_test arquivo.pcd [th_dist]\n";

        return 1;
    }

    double th_dist = 0.125;

    if (argc == 3) {
        try {
            th_dist = std::stod(argv[2]);
        } catch (const std::exception&) {
            std::cerr << "Limiar invalido\n";
            return 1;
        }
    }

    if (!std::isfinite(th_dist) || th_dist <= 0.0) {
        std::cerr << "Limiar deve ser positivo e finito\n";
        return 1;
    }

    // 1. Carregar a nuvem
    Cloud::Ptr cloud(new Cloud);

    if (pcl::io::loadPCDFile<Point>(
        argv[1], *cloud
    ) < 0) {
        std::cerr << "Erro ao carregar PCD\n";
        return 1;
    }

    std::vector<int> valid_indices;

    pcl::removeNaNFromPointCloud(
        *cloud, *cloud, valid_indices
    );

    if (cloud->empty()) {
        std::cerr << "Nuvem vazia\n";
        return 1;
    }

    // 2. Converter para Eigen
    Eigen::MatrixXf matrix = pclToEigen(cloud);

    // 3. Configurar Patchwork++
    patchwork::Params params;

    params.verbose = false;
    params.enable_RNR = false;

    params.sensor_height = 0.716;
    params.min_range = 0.5;
    params.max_range = 20.0;
    params.th_dist = th_dist;

    patchwork::PatchWorkpp estimator(params);

    // 4. Executar segmentacao
    auto start = std::chrono::steady_clock::now();

    estimator.estimateGround(matrix);

    auto end = std::chrono::steady_clock::now();

    double elapsed =
        std::chrono::duration<double, std::milli>(
            end - start
        ).count();

    // 5. Recuperar resultados
    Cloud::Ptr ground =
        eigenToPcl(estimator.getGround());

    Cloud::Ptr nonground =
        eigenToPcl(estimator.getNonground());

    // 6. Exibir metricas
    std::cout << "\n=== PATCHWORK++ ===\n";

    std::cout
	<< "Threshold distance: "
	<< params.th_dist << " m\n";

    std::cout
        << "Pontos originais: "
        << cloud->size() << "\n";

    std::cout
        << "Pontos do chao: "
        << ground->size() << "\n";

    std::cout
        << "Pontos nao-chao: "
        << nonground->size() << "\n";

    std::cout
        << "Total classificado: "
        << ground->size() + nonground->size()
        << "\n";

    std::cout
        << "Pontos originais no ROI: "
        << countROI(cloud) << "\n";

    std::cout
        << "Chao no ROI: "
        << countROI(ground) << "\n";

    std::cout
        << "Nao-chao no ROI: "
        << countROI(nonground) << "\n";

    std::cout
        << "Altura estimada: "
        << estimator.getHeight() << " m\n";

    std::cout
        << "Tempo de segmentacao: "
        << elapsed << " ms\n";

    // 7. Visualizar
    pcl::visualization::PCLVisualizer viewer(
        "Patchwork++ Ground Segmentation"
    );

    viewer.setBackgroundColor(0.05, 0.05, 0.05);

    pcl::visualization::PointCloudColorHandlerCustom<Point>
        ground_color(ground, 0, 200, 0);

    pcl::visualization::PointCloudColorHandlerCustom<Point>
        nonground_color(nonground, 255, 60, 60);

    viewer.addPointCloud<Point>(
        ground, ground_color, "ground"
    );

    viewer.addPointCloud<Point>(
        nonground, nonground_color, "nonground"
    );

    viewer.setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        2,
        "ground"
    );

    viewer.setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        3,
        "nonground"
    );

    viewer.addCoordinateSystem(1.0);
    viewer.initCameraParameters();

    viewer.spin();

    return 0;
}
