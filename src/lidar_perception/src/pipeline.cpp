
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

#include "lidar_perception/pipeline.hpp"

using Clock = std::chrono::steady_clock;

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

