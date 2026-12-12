#pragma once

#include <memory>

#include "lidar_perception/pipeline.hpp"

namespace patchwork
{
    class PatchWorkpp;
}

struct PatchworkConfig
{
    double sensor_height = 0.716;

    double th_dist = 0.03;

    double min_range = 0.5;

    double max_range = 20.0;

    bool enable_rnr = false;
};

class PatchworkGround
{
public:

    explicit PatchworkGround(
        const PatchworkConfig& config
    );

    ~PatchworkGround();

    Cloud::Ptr removeGround(
        const Cloud::ConstPtr& input
    );

private:

    std::unique_ptr<patchwork::PatchWorkpp>
        estimator_;
};
