
#include <iostream>
#include <cstdint>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>

#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <pcl/common/common.h>
#include <pcl/common/centroid.h>

int main(int argc, char* argv[])
{
    if (argc != 2)
    {
        std::cerr << "Uso: ./cone_detection arquivo.pcd\n";
        return 1;
    }

    using Point = pcl::PointXYZ;
    using Cloud = pcl::PointCloud<Point>;

    auto cloud = pcl::make_shared<Cloud>();

    if (pcl::io::loadPCDFile(argv[1], *cloud) < 0
        || cloud->empty())
    {
        std::cerr << "Erro ao carregar a nuvem.\n";
        return 1;
    }

    // 1. Criacao da KD-Tree

    auto tree =
        pcl::make_shared<pcl::search::KdTree<Point>>();

    tree->setInputCloud(cloud);

    // 2. Configuracao do clustering

    std::vector<pcl::PointIndices> clusters;

    pcl::EuclideanClusterExtraction<Point> ec;

    ec.setClusterTolerance(0.08);
    ec.setMinClusterSize(5);
    ec.setMaxClusterSize(5000);

    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);

    ec.extract(clusters);

    std::cout << "Clusters encontrados: "
              << clusters.size() << "\n\n";

    // Nuvem colorida para visualizacao

    pcl::PointCloud<pcl::PointXYZRGB> colored;

    Cloud centroids;

    int cone_count = 0;
    int cluster_id = 0;

    // 3. Analise individual dos clusters

    for (const auto& indices : clusters)
    {
        Cloud cluster;

        for (int index : indices.indices)
        {
            cluster.push_back(cloud->points[index]);
        }

        Point min_point, max_point;

        pcl::getMinMax3D(
            cluster, min_point, max_point
        );

        float width =
            max_point.x - min_point.x;

        float depth =
            max_point.y - min_point.y;

        float height =
            max_point.z - min_point.z;

        Eigen::Vector4f centroid;

        pcl::compute3DCentroid(cluster, centroid);

        // 4. Classificacao geometrica

        bool is_cone =
            height >= 0.10f &&
            height <= 0.60f &&
            width <= 0.45f &&
            depth <= 0.45f;

        std::cout << "Cluster " << cluster_id
                  << " | Pontos: " << cluster.size()
                  << " | L: " << width
                  << " | P: " << depth
                  << " | A: " << height;

        if (is_cone)
        {
            cone_count++;

            std::cout << " | CONE"
                      << " | Centro: ("
                      << centroid[0] << ", "
                      << centroid[1] << ", "
                      << centroid[2] << ")";

            Point center;

            center.x = centroid[0];
            center.y = centroid[1];
            center.z = centroid[2];

            centroids.push_back(center);
        }

        std::cout << "\n";

        // 5. Coloracao dos clusters

        for (const auto& point : cluster.points)
        {
            pcl::PointXYZRGB p;

            p.x = point.x;
            p.y = point.y;
            p.z = point.z;

            if (is_cone)
            {
                p.r = 50 + (cluster_id * 73) % 206;
                p.g = 50 + (cluster_id * 137) % 206;
                p.b = 50 + (cluster_id * 193) % 206;
            }
            else
            {
                p.r = 100;
                p.g = 100;
                p.b = 100;
            }

            colored.push_back(p);
        }

        cluster_id++;
    }

    std::cout << "\nCones candidatos: "
              << cone_count << std::endl;

    // 6. Salvar resultados

    if (!colored.empty())
    {
        if (pcl::io::savePCDFileBinary(
                "detected_cones.pcd", colored) < 0)
        {
            return 1;
        }
    }

    if (!centroids.empty())
    {
        if (pcl::io::savePCDFileBinary(
                "cone_centroids.pcd", centroids) < 0)
        {
            return 1;
        }
    }

    return 0;
}
