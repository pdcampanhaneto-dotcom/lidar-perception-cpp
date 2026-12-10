
#pragma once

#include <vector>
#include <cstddef>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/PointIndices.h>

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

struct Cone
{
    Point centroid;

    float width;
    float depth;
    float height;

    std::size_t point_count;
};

Cloud::Ptr filterROI(
    const Cloud::ConstPtr& input
);

Cloud::Ptr removeGround(
    const Cloud::ConstPtr& input
);

std::vector<pcl::PointIndices> extractClusters(
    const Cloud::ConstPtr& input
);

std::vector<Cone> detectCones(
    const Cloud::ConstPtr& input,
    const std::vector<pcl::PointIndices>& clusters
);
