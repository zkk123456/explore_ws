#pragma once

#include "nav2_costmap_2d/costmap_2d.hpp"

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"

namespace explore_ros2
{
    std::vector<unsigned int> nhood4(unsigned int idx,
                                     const nav2_costmap_2d::Costmap2D &costmap);

    std::vector<unsigned int> nhood8(unsigned int idx,
                                     const nav2_costmap_2d::Costmap2D &costmap);

    // 在costmap中查询离start最近的空闲（FREE_SPACE），占据(LETHAL_OBSTACLE)或未知cell,如果找到返回Ture和索引result
    bool nearestCell(unsigned int &result, unsigned int start, unsigned char val,
                     const nav2_costmap_2d::Costmap2D &costmap);

} // namespace explore_ros2