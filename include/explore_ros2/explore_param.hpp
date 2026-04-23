#ifndef EXPLORE_PARAM_HPP
#define EXPLORE_PARAM_HPP

#include <string>

namespace explore_ros2
{
    // 定义公共结构体
    struct ExploreParameters
    {
        double potential_scale;
        double gain_scale;
        double min_frontier_size;
        double orientation_scale;
        int progress_timeout;
        bool visualize;
    };
} // namespace explore_ros2

#endif // EXPLORE_PARAM_HPP
