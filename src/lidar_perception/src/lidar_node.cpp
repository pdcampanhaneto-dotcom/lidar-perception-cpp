
#include <chrono>
#include <memory>
#include <functional>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/filter.h>

#include "lidar_perception/pipeline.hpp"

using PointCloud2 = sensor_msgs::msg::PointCloud2;

class LidarNode : public rclcpp::Node
{
public:

    LidarNode() : Node("lidar_perception_node")
    {
        subscription_ =
            this->create_subscription<PointCloud2>(
                "artificialLIDAR",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &LidarNode::cloudCallback,
                    this,
                    std::placeholders::_1
                )
            );

        cones_publisher_ =
            this->create_publisher<PointCloud2>(
                "detected_cones", 10
            );

        obstacles_publisher_ =
            this->create_publisher<PointCloud2>(
                "lidar_obstacles", 10
            );

        RCLCPP_INFO(
            this->get_logger(),
            "LiDAR Perception V0 iniciada."
        );
    }

private:

    void cloudCallback(
        const PointCloud2::ConstSharedPtr msg
    )
    {
        auto start =
            std::chrono::steady_clock::now();

        // 1. Converter ROS 2 para PCL

        auto cloud = pcl::make_shared<Cloud>();

        pcl::fromROSMsg(*msg, *cloud);

        // 2. Remover pontos invalidos

        std::vector<int> valid_indices;

        cloud->is_dense = false;

        pcl::removeNaNFromPointCloud(
            *cloud,
            *cloud,
            valid_indices
        );

        // 3. Executar a pipeline

        auto roi = filterROI(cloud);

        auto obstacles = removeGround(roi);

        if (!obstacles)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Falha na segmentacao do chao."
            );

            Cloud empty;

            publishCloud(
                empty, msg, cones_publisher_
            );

            publishCloud(
                empty, msg, obstacles_publisher_
            );

            return;
        }

        auto clusters = extractClusters(obstacles);

        auto cones = detectCones(
            obstacles,
            clusters
        );

        // 4. Extrair os centroides

        Cloud centroids;

        for (const auto& cone : cones)
        {
            centroids.push_back(cone.centroid);
        }

        // 5. Publicar resultados

        publishCloud(
            centroids,
            msg,
            cones_publisher_
        );

        publishCloud(
            *obstacles,
            msg,
            obstacles_publisher_
        );

        // 6. Medir tempo

        auto end =
            std::chrono::steady_clock::now();

        double elapsed_ms =
            std::chrono::duration<double, std::milli>(
                end - start
            ).count();

        RCLCPP_INFO(
            this->get_logger(),
            "Pontos: %zu | ROI: %zu | "
            "Obstaculos: %zu | Cones: %zu | "
            "Tempo: %.2f ms",
            cloud->size(),
            roi->size(),
            obstacles->size(),
            cones.size(),
            elapsed_ms
        );
    }

    void publishCloud(
        const Cloud& cloud,
        const PointCloud2::ConstSharedPtr& input,
        const rclcpp::Publisher<PointCloud2>::SharedPtr& publisher
    )
    {
        PointCloud2 output;

        pcl::toROSMsg(cloud, output);

        output.header = input->header;

        publisher->publish(output);
    }

    rclcpp::Subscription<PointCloud2>::SharedPtr
        subscription_;

    rclcpp::Publisher<PointCloud2>::SharedPtr
        cones_publisher_;

    rclcpp::Publisher<PointCloud2>::SharedPtr
        obstacles_publisher_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<LidarNode>()
    );

    rclcpp::shutdown();

    return 0;
}
