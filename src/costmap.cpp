#include "explore_ros2/costmap.hpp"
#include "rclcpp/rclcpp.hpp"

namespace explore_ros2
{
  //get代价地图的全局坐标系
  std::string Costmap::getGlobalFrame() {
    return global_frame_;
  }

  const nav2_costmap_2d::Costmap2D *Costmap::getCostmap() const
  {
    return &costmap_;
  }

  nav2_costmap_2d::Costmap2D *Costmap::getCostmap()
  {
    return &costmap_;
  }

  //将代价值转换为相应的代价类型，比如没有障碍物、有障碍物或致命障碍物等
  std::array<unsigned char, 256> init_translation_table()
  {
    std::array<unsigned char, 256> cost_translation_table;

    // lineary mapped from [0..100] to [0..255]
    for (size_t i = 0; i < 256; ++i)
    {
      cost_translation_table[i] =
          static_cast<unsigned char>(1 + (251 * (i - 1)) / 97);
    }
    // for(size_t i = 0; i < 101; ++i)
    // {
    //   if(i>65){cost_translation_table[i] = 254;}
    //   else if (i>20){cost_translation_table[i] = 255;}
    //   else if (i>-1){cost_translation_table[i] = 0;}
    // }
    // special values:
    cost_translation_table[0] = 0;                                // NO obstacle
    cost_translation_table[99] = 253;                             // INSCRIBED obstacle
    cost_translation_table[100] = 254;                            // LETHAL obstacle
    cost_translation_table[static_cast<unsigned char>(-1)] = 255; // UNKNOWN

    return cost_translation_table;
  }

  static const std::array<unsigned char, 256> cost_translation_table__ = init_translation_table();

  //将来自nav_msgs::msg::OccupancyGrid消息的地图数据转换并更新到代价地图中。
  void Costmap::updateFullMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    //全局坐标系的ID

    global_frame_ = msg->header.frame_id;

    unsigned int size_in_cells_x = msg->info.width;
    unsigned int size_in_cells_y = msg->info.height;
    double resolution = msg->info.resolution;
    double origin_x = msg->info.origin.position.x;
    double origin_y = msg->info.origin.position.y;

    costmap_.resizeMap(size_in_cells_x, size_in_cells_y, resolution, origin_x,
                       origin_y);

    auto *mutex = costmap_.getMutex();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*mutex);

    // 用数据填充地图
    unsigned char *costmap_data = costmap_.getCharMap();
    // 计算代价地图的总大小，即地图宽度乘以高度的单元格数
    size_t costmap_size = costmap_.getSizeInCellsX() * costmap_.getSizeInCellsY();

    for (size_t i = 0; i < costmap_size && i < msg->data.size(); ++i)
    {
      // 获取当前单元格的代价值
      unsigned char cell_cost = static_cast<unsigned char>(msg->data[i]);
      // 将当前单元格的代价值转换为实际的代价值，并将其存储在代价地图中
      costmap_data[i] = cost_translation_table__[cell_cost];
    }
  }

  // 更新部分地图
  void Costmap::updatePartialMap(const map_msgs::msg::OccupancyGridUpdate::SharedPtr msg)
  {
    global_frame_ = msg->header.frame_id;

    if (msg->x < 0 || msg->y < 0)
    {
      return;
    }

    size_t x0 = static_cast<size_t>(msg->x);
    size_t y0 = static_cast<size_t>(msg->y);
    // 计算地图更新的结束坐标
    size_t xn = msg->width + x0;
    size_t yn = msg->height + y0;

    // 获取代价地图对象 costmap_ 的互斥锁
    auto *mutex = costmap_.getMutex();
    // 锁定互斥锁
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*mutex);

    size_t costmap_xn = costmap_.getSizeInCellsX();
    size_t costmap_yn = costmap_.getSizeInCellsY();

    if (xn > costmap_xn || x0 > costmap_xn || yn > costmap_yn ||
        y0 > costmap_yn)
    {
      RCLCPP_WARN(rclcpp::get_logger("Costmap"), "received update doesn't fully fit into existing map, "
               "only part will be copied. received: [%lu, %lu], [%lu, %lu] "
               "map is: [0, %lu], [0, %lu]",
               x0, xn, y0, yn, costmap_xn, costmap_yn);
    }

    // update map with data
    unsigned char *costmap_data = costmap_.getCharMap();
    size_t i = 0;
    for (size_t y = y0; y < yn && y < costmap_yn; ++y)
    {
      for (size_t x = x0; x < xn && x < costmap_xn; ++x)
      {
        size_t idx = costmap_.getIndex(x, y);
        unsigned char cell_cost = static_cast<unsigned char>(msg->data[i]);
        costmap_data[idx] = cost_translation_table__[cell_cost];
        ++i;
      }
    }
  }


  

} // namespace explore_ros2
