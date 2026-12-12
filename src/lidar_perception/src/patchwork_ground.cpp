#include "lidar_perception/patchwork_ground.hpp"

#include <Eigen/Dense>

#include <patchwork/patchworkpp.h>

#include <cmath>
#include <stdexcept>


PatchworkGround::PatchworkGround(
    const PatchworkConfig& config
)
{
    // Validar os parametros.

    if (
        !std::isfinite(config.sensor_height) ||
        !std::isfinite(config.th_dist) ||
        !std::isfinite(config.min_range) ||
        !std::isfinite(config.max_range) ||
        config.sensor_height <= 0.0 ||
        config.th_dist <= 0.0 ||
        config.min_range < 0.0 ||
        config.max_range <= config.min_range
    )
    {
        throw std::invalid_argument(
            "Parametros invalidos do Patchwork++."
        );
    }

    // Configurar o algoritmo.

    patchwork::Params params;

    params.verbose = false;

    params.sensor_height = config.sensor_height;

    params.th_dist = config.th_dist;

    params.min_range = config.min_range;

    params.max_range = config.max_range;

    params.enable_RNR = config.enable_rnr;

    // Criar uma instancia persistente.

    estimator_ =
        std::make_unique<patchwork::PatchWorkpp>(
            params
        );
}


PatchworkGround::~PatchworkGround() = default;


Cloud::Ptr PatchworkGround::removeGround(
    const Cloud::ConstPtr& input
)
{
    if (!input)
    {
        return nullptr;
    }

    auto obstacles = pcl::make_shared<Cloud>();

    if (input->empty())
    {
        return obstacles;
    }

    // 1. Converter PCL para Eigen.

    Eigen::MatrixXf points(
        input->size(),
        4
    );

    for (std::size_t i = 0;
         i < input->size();
         i++)
    {
        const auto& point = input->points[i];

        points(i, 0) = point.x;

        points(i, 1) = point.y;

        points(i, 2) = point.z;

        // Intensidade indisponivel.

        points(i, 3) = 0.0f;
    }

    // 2. Executar a segmentacao.

    estimator_->estimateGround(points);

    // 3. Recuperar os pontos nao pertencentes
    // ao solo.

    const auto nonground =
        estimator_->getNonground();

    // 4. Converter Eigen para PCL.

    obstacles->reserve(nonground.rows());

    for (Eigen::Index i = 0;
         i < nonground.rows();
         i++)
    {
        obstacles->push_back(
            Point(
                nonground(i, 0),
                nonground(i, 1),
                nonground(i, 2)
            )
        );
    }

    obstacles->is_dense = true;

    return obstacles;
}
