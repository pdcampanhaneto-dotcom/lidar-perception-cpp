
#include <iostream>
#include <limits>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/crop_box.h>

int main(int argc, char* argv[])
{
    if (argc != 2)
    {
        std::cerr << "Uso: ./roi_filter arquivo.pcd\n";
        return 1;
    }

    using Point = pcl::PointXYZ;
    using Cloud = pcl::PointCloud<Point>;

    auto cloud = pcl::make_shared<Cloud>();
    auto filtered = pcl::make_shared<Cloud>();

    if (pcl::io::loadPCDFile(argv[1], *cloud) == -1)
    {
        std::cerr << "Erro ao carregar a nuvem.\n";
        return 1;
    }

    float limit = std::numeric_limits<float>::max();

    pcl::CropBox<Point> crop;

    crop.setInputCloud(cloud);

    crop.setMin(
        Eigen::Vector4f(-1.5f, 1.2f, -limit, 1.0f)
    );

    crop.setMax(
        Eigen::Vector4f(1.5f, 7.0f, limit, 1.0f)
    );

    crop.filter(*filtered);

    std::cout << "Pontos originais: "
              << cloud->size() << std::endl;

    std::cout << "Pontos apos ROI: "
              << filtered->size() << std::endl;

    std::cout << "Pontos removidos: "
              << cloud->size() - filtered->size()
              << std::endl;

    if (filtered->empty())
    {
        std::cerr << "ROI vazia.\n";
        return 1;
    }

    if (pcl::io::savePCDFileBinary(
            "roi_filtered.pcd", *filtered) < 0)
    {
        std::cerr << "Erro ao salvar a nuvem.\n";
        return 1;
    }

    return 0;
}
