#include <iostream>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

int main()
{
	pcl::PointCloud<pcl::PointXYZ> cloud;

	pcl::PointXYZ p1;
	p1.x = 1.0f;
	p1.y = 2.0f;
	p1.z = 3.0f;

	cloud.push_back(p1);

	pcl::PointXYZ p2;
	p2.x = 4.0f;
	p2.y = 5.0f;
	p2.z = 6.0f;

	cloud.push_back(p2);

	std::cout << "Quantidade de pontos: "
		  << cloud.size() << std::endl;

	for (const auto& point : cloud.points)
	{
		std::cout << point.x << ", "
			 << point.y << ", "
			 << point.z << std::endl;
	}

	return 0;
}
