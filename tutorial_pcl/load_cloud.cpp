#include <iostream>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>

int main(int argc, char* argv[])
{
    if (argc != 2)
    {
        std::cerr << "Uso: ./load_cloud arquivo.pcd\n";
        return 1;
    }

    pcl::PointCloud<pcl::PointXYZ> cloud;

    if (pcl::io::loadPCDFile(argv[1], cloud) == -1)
    {
        std::cerr << "Erro ao carregar a nuvem.\n";
        return 1;
    }

    std::cout << "Nuvem carregada com sucesso!\n";

    std::cout << "Quantidade de pontos: "
              << cloud.size() << std::endl;

    if (!cloud.empty())
    {
        const auto& point = cloud.points[0];

        std::cout << "Primeiro ponto: "
                  << point.x << ", "
                  << point.y << ", "
                  << point.z << std::endl;
    }

    return 0;
}
