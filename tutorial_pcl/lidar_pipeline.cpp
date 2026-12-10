
#include <iostream>
#include <vector>
#include <chrono>
#include <cstdio>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>

#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/filter.h>

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>

#include <pcl/search/kdtree.h>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using Clock = std::chrono::steady_clock;

// Estrutura que representa um cone candidato
struct Cone
{
    Point centroid;

    float width;
    float depth;
    float height;

    std::size_t point_count;
};

// ETAPA 1: ROI

Cloud::Ptr filterROI(const Cloud::ConstPtr& input)
{
    auto output = pcl::make_shared<Cloud>();

    pcl::CropBox<Point> crop;

    crop.setInputCloud(input);

    crop.setMin(
        Eigen::Vector4f(-1.5f, 1.2f, -10.0f, 1.0f)
    );

    crop.setMax(
        Eigen::Vector4f(1.5f, 7.0f, 10.0f, 1.0f)
    );

    crop.filter(*output);

    return output;
}

// ETAPA 2: REMOCAO DO CHAO

Cloud::Ptr removeGround(const Cloud::ConstPtr& input)
{
    if (input->size() < 3)
    {
        return nullptr;
    }

    auto output = pcl::make_shared<Cloud>();

    auto inliers =
        pcl::make_shared<pcl::PointIndices>();

    pcl::ModelCoefficients coefficients;

    pcl::SACSegmentation<Point> seg;

    seg.setOptimizeCoefficients(true);

    seg.setModelType(
        pcl::SACMODEL_PERPENDICULAR_PLANE
    );

    seg.setMethodType(pcl::SAC_MLESAC);

    seg.setAxis(Eigen::Vector3f(0, 0, 1));

    seg.setEpsAngle(0.174533);
    seg.setMaxIterations(500);
    seg.setDistanceThreshold(0.03);

    seg.setInputCloud(input);

    seg.segment(*inliers, coefficients);

    if (inliers->indices.empty())
    {
        std::cerr << "Nenhum plano encontrado.\n";
        return nullptr;
    }

    pcl::ExtractIndices<Point> extract;

    extract.setInputCloud(input);
    extract.setIndices(inliers);
    extract.setNegative(true);

    extract.filter(*output);

    return output;
}

// ETAPA 3: CLUSTERING

std::vector<pcl::PointIndices>
extractClusters(const Cloud::ConstPtr& input)
{
    std::vector<pcl::PointIndices> clusters;

    if (input->empty())
    {
        return clusters;
    }

    auto tree =
        pcl::make_shared<pcl::search::KdTree<Point>>();

    tree->setInputCloud(input);

    pcl::EuclideanClusterExtraction<Point> ec;

    ec.setClusterTolerance(0.08);
    ec.setMinClusterSize(5);
    ec.setMaxClusterSize(5000);

    ec.setSearchMethod(tree);
    ec.setInputCloud(input);

    ec.extract(clusters);

    return clusters;
}

// ETAPA 4: CLASSIFICACAO GEOMETRICA

std::vector<Cone> detectCones(
    const Cloud::ConstPtr& input,
    const std::vector<pcl::PointIndices>& clusters
)
{
    std::vector<Cone> cones;

    for (const auto& indices : clusters)
    {
        Cloud cluster;

        for (int index : indices.indices)
        {
            cluster.push_back(input->points[index]);
        }

        Point min_point, max_point;

        pcl::getMinMax3D(
            cluster, min_point, max_point
        );

        Cone cone;

        cone.width =
            max_point.x - min_point.x;

        cone.depth =
            max_point.y - min_point.y;

        cone.height =
            max_point.z - min_point.z;

        cone.point_count = cluster.size();

        bool is_cone =
            cone.height >= 0.10f &&
            cone.height <= 0.60f &&
            cone.width <= 0.45f &&
            cone.depth <= 0.45f;

        if (!is_cone)
        {
            continue;
        }

        Eigen::Vector4f centroid;

        pcl::compute3DCentroid(cluster, centroid);

        cone.centroid.x = centroid[0];
        cone.centroid.y = centroid[1];
        cone.centroid.z = centroid[2];

        cones.push_back(cone);
    }

    return cones;
}

// PROGRAMA PRINCIPAL

int main(int argc, char* argv[])
{
    if (argc != 2)
    {
        std::cerr
            << "Uso: ./lidar_pipeline arquivo.pcd\n";

        return 1;
    }

    auto cloud = pcl::make_shared<Cloud>();

    if (pcl::io::loadPCDFile(argv[1], *cloud) < 0
        || cloud->empty())
    {
        std::cerr << "Erro ao carregar nuvem.\n";
        return 1;
    }

    auto start = Clock::now();

    // Remover pontos invalidos

    std::vector<int> valid_indices;

    cloud->is_dense = false;

    pcl::removeNaNFromPointCloud(
        *cloud, *cloud, valid_indices
    );

    // Executar pipeline

    auto roi = filterROI(cloud);

    auto obstacles = removeGround(roi);

    if (!obstacles)
    {
        std::cerr << "Falha na segmentacao.\n";
        return 1;
    }

    auto clusters = extractClusters(obstacles);

    auto cones = detectCones(obstacles, clusters);

    auto end = Clock::now();

    double elapsed_ms =
        std::chrono::duration<double, std::milli>(
            end - start
        ).count();

    // Exibir resultados

    std::cout << "\n=== LIDAR PIPELINE V0 ===\n\n";

    std::cout << "Pontos validos: "
              << cloud->size() << "\n";

    std::cout << "Pontos apos ROI: "
              << roi->size() << "\n";

    std::cout << "Pontos sem chao: "
              << obstacles->size() << "\n";

    std::cout << "Clusters: "
              << clusters.size() << "\n";

    std::cout << "Cones candidatos: "
              << cones.size() << "\n";

    std::cout << "Tempo de processamento: "
              << elapsed_ms << " ms\n";

    if (elapsed_ms > 0)
    {
        std::cout << "Frequencia teorica: "
                  << 1000.0 / elapsed_ms
                  << " Hz\n";
    }

    Cloud centroids;

    for (std::size_t i = 0; i < cones.size(); i++)
    {
        const auto& cone = cones[i];

        std::cout << "\nCone " << i
                  << " | X: " << cone.centroid.x
                  << " | Y: " << cone.centroid.y
                  << " | Z: " << cone.centroid.z
                  << " | Altura: " << cone.height
                  << " | Pontos: " << cone.point_count;

        centroids.push_back(cone.centroid);
    }

    std::cout << "\n";

    // Evitar resultados antigos em caso de zero cones

    if (centroids.empty())
    {
        std::remove("pipeline_centroids.pcd");
    }
    else
    {
        if (pcl::io::savePCDFileBinary(
                "pipeline_centroids.pcd",
                centroids) < 0)
        {
            return 1;
        }
    }

    return 0;
}
