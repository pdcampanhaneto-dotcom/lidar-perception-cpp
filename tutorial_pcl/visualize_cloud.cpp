
#include <iostream>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>

int main(int argc, char* argv[])
{
    if (argc != 2)
    {
        std::cerr << "Uso: ./visualize_cloud arquivo.pcd\n";
        return 1;
    }

    auto cloud = pcl::make_shared<
        pcl::PointCloud<pcl::PointXYZ>>();

    if (pcl::io::loadPCDFile(argv[1], *cloud) == -1)
    {
        std::cerr << "Erro ao carregar a nuvem.\n";
        return 1;
    }

    pcl::visualization::PCLVisualizer viewer("LiDAR E-Racing");

    viewer.setBackgroundColor(0, 0, 0);

    viewer.addPointCloud<pcl::PointXYZ>(cloud, "cloud");

    viewer.setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        2,
        "cloud"
    );

    viewer.addCoordinateSystem(1.0);

    viewer.initCameraParameters();

    viewer.spin();

    return 0;
}
