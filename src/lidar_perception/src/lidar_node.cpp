
#include <chrono>
#include <memory>
#include <functional>
#include <vector>
#include <string>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/filter.h>

#include "lidar_perception/pipeline.hpp"
#include "lidar_perception/patchwork_ground.hpp"

using PointCloud2 = sensor_msgs::msg::PointCloud2;


class LidarNode : public rclcpp::Node
{
public:

    LidarNode() : Node("lidar_perception_node")
    {
        // 1. Configurar o algoritmo de segmentacao.

        ground_method_ =
            this->declare_parameter<std::string>(
                "ground_method", "mlesac"
            );

        patchwork_roi_first_ =
            this->declare_parameter<bool>(
                "patchwork.roi_first", true
            );

        PatchworkConfig config;

        config.sensor_height =
            this->declare_parameter<double>(
                "patchwork.sensor_height", 0.716
            );

        config.th_dist =
            this->declare_parameter<double>(
                "patchwork.th_dist", 0.03
            );

        config.min_range =
            this->declare_parameter<double>(
                "patchwork.min_range", 0.5
            );

        config.max_range =
            this->declare_parameter<double>(
                "patchwork.max_range", 20.0
            );

        config.enable_rnr =
            this->declare_parameter<bool>(
                "patchwork.enable_rnr", false
            );

        // Validar o metodo escolhido.

        if (
            ground_method_ != "mlesac" &&
            ground_method_ != "patchwork"
        )
        {
            throw std::invalid_argument(
                "ground_method deve ser "
                "'mlesac' ou 'patchwork'."
            );
        }

        // Nossa nuvem possui apenas XYZ.

        if (config.enable_rnr)
        {
            throw std::invalid_argument(
                "RNR requer intensidade real. "
                "Mantenha patchwork.enable_rnr=false."
            );
        }

        // Criar uma instancia persistente.

        if (ground_method_ == "patchwork")
        {
            patchwork_ =
                std::make_unique<PatchworkGround>(
                    config
                );
        }

        // 2. Configurar a comunicacao ROS 2.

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

        // 3. Exibir a configuracao inicial.

        RCLCPP_INFO(
            this->get_logger(),
            "LiDAR Perception iniciada."
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Metodo de segmentacao: %s",
            ground_method_.c_str()
        );

        if (ground_method_ == "patchwork")
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Patchwork++ | ROI primeiro: %s | "
                "Sensor height: %.3f m | "
                "Threshold: %.3f m",
                patchwork_roi_first_ ? "sim" : "nao",
                config.sensor_height,
                config.th_dist
            );
        }
    }

private:

    void cloudCallback(
        const PointCloud2::ConstSharedPtr msg
    )
    {
        auto start =
            std::chrono::steady_clock::now();

        // 1. Converter ROS 2 para PCL.

        auto cloud = pcl::make_shared<Cloud>();

        pcl::fromROSMsg(*msg, *cloud);

        // 2. Remover pontos invalidos.

        std::vector<int> valid_indices;

        cloud->is_dense = false;

        pcl::removeNaNFromPointCloud(
            *cloud,
            *cloud,
            valid_indices
        );

        // 3. Calcular o ROI.

        auto roi = filterROI(cloud);

        // 4. Selecionar a segmentacao.

        Cloud::Ptr obstacles;

        auto ground_start =
            std::chrono::steady_clock::now();

        try
        {
            if (ground_method_ == "mlesac")
            {
                obstacles = removeGround(roi);
            }
            else if (patchwork_roi_first_)
            {
                obstacles =
                    patchwork_->removeGround(roi);
            }
            else
            {
                auto nonground =
                    patchwork_->removeGround(cloud);

                if (nonground)
                {
                    obstacles =
                        filterROI(nonground);
                }
            }
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Erro na segmentacao: %s",
                error.what()
            );

            obstacles.reset();
        }

        auto ground_end =
            std::chrono::steady_clock::now();

        // 5. Tratar falhas de segmentacao.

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

        // 6. Clusterizacao e classificacao.

        std::vector<Cone> cones;

        if (!obstacles->empty())
        {
            auto clusters =
                extractClusters(obstacles);

            cones = detectCones(
                obstacles,
                clusters
            );
        }

        // 7. Extrair os centroides.

        Cloud centroids;

        centroids.reserve(cones.size());

        for (const auto& cone : cones)
        {
            centroids.push_back(cone.centroid);
        }

        // 8. Publicar resultados.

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

        // 9. Medir desempenho.

        auto end =
            std::chrono::steady_clock::now();

        double ground_ms =
            std::chrono::duration<double, std::milli>(
                ground_end - ground_start
            ).count();

        double elapsed_ms =
            std::chrono::duration<double, std::milli>(
                end - start
            ).count();

        RCLCPP_INFO(
            this->get_logger(),
            "[%s] Pontos: %zu | ROI: %zu | "
            "Obstaculos: %zu | Cones: %zu | "
            "Ground: %.2f ms | Total: %.2f ms",
            ground_method_.c_str(),
            cloud->size(),
            roi->size(),
            obstacles->size(),
            cones.size(),
            ground_ms,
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

    // Configuracao da segmentacao.

    std::string ground_method_;

    bool patchwork_roi_first_;

    std::unique_ptr<PatchworkGround>
        patchwork_;

    // Comunicacao ROS 2.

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

    try
    {
        rclcpp::spin(
            std::make_shared<LidarNode>()
        );
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(
            rclcpp::get_logger("lidar_perception"),
            "%s",
            error.what()
        );

        rclcpp::shutdown();

        return 1;
    }

    rclcpp::shutdown();

    return 0;
}
