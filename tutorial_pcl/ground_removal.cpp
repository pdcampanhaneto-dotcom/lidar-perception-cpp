#include <iostream>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>

int main(int argc, char* argv[])
{
    if (argc != 2)
    {
        std::cerr << "Uso: ./ground_removal arquivo.pcd\n";
        return 1;
    }

    using Point = pcl::PointXYZ;
    using Cloud = pcl::PointCloud<Point>;

    auto cloud = pcl::make_shared<Cloud>();
    auto ground = pcl::make_shared<Cloud>();
    auto obstacles = pcl::make_shared<Cloud>();

    if (pcl::io::loadPCDFile(argv[1], *cloud) < 0
        || cloud->empty())
    {
        std::cerr << "Erro ao carregar a nuvem.\n";
        return 1;
    }

    auto inliers = pcl::make_shared<pcl::PointIndices>();

    auto coefficients =
        pcl::make_shared<pcl::ModelCoefficients>();

    // Configuracao da segmentacao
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

    seg.setInputCloud(cloud);

    // Estimacao do plano
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty())
    {
        std::cerr << "Nenhum plano encontrado.\n";
        return 1;
    }

    // Extracao dos pontos do plano
    pcl::ExtractIndices<Point> extract;

    extract.setInputCloud(cloud);
    extract.setIndices(inliers);

    extract.setNegative(false);
    extract.filter(*ground);

    // Extracao dos pontos fora do plano
    extract.setNegative(true);
    extract.filter(*obstacles);

    std::cout << "Pontos de entrada: "
              << cloud->size() << "\n";

    std::cout << "Pontos do chao: "
              << ground->size() << "\n";

    std::cout << "Pontos restantes: "
              << obstacles->size() << "\n";

    std::cout << "Coeficientes do plano: ";

    for (float value : coefficients->values)
    {
        std::cout << value << " ";
    }

    std::cout << std::endl;

    if (pcl::io::savePCDFileBinary(
            "ground.pcd", *ground) < 0)
    {
        return 1;
    }

    if (obstacles->empty())
    {
        std::cerr << "Nenhum obstaculo restante.\n";
        return 1;
    }

    if (pcl::io::savePCDFileBinary(
            "obstacles.pcd", *obstacles) < 0)
    {
        return 1;
    }

    return 0;
}
