#include "explore_ros2/costmap.hpp"
#include "rclcpp/rclcpp.hpp"

namespace explore_ros2
{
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

  std::array<unsigned char, 256> init_translation_table()
  {
    std::array<unsigned char, 256> cost_translation_table;

    // lineary mapped from [0..100] to [0..255]
    for (size_t i = 0; i < 256; ++i)
    {
      cost_translation_table[i] =
          static_cast<unsigned char>(1 + (251 * (i - 1)) / 97);
    }

    // special values:
    cost_translation_table[0] = 0;                                // NO obstacle
    cost_translation_table[99] = 253;                             // INSCRIBED obstacle
    cost_translation_table[100] = 254;                            // LETHAL obstacle
    cost_translation_table[static_cast<unsigned char>(-1)] = 255; // UNKNOWN

    return cost_translation_table;
  }

  static const std::array<unsigned char, 256> cost_translation_table__ = init_translation_table();

  void Costmap::updateFullMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
            // 确保消息有效
    if (!msg || msg->data.empty()) 
    {
      RCLCPP_WARN(rclcpp::get_logger("Costmap"), "Invalid map in updateFullMap");
      return;
    }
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
    //fill map with data
    unsigned char *costmap_data = costmap_.getCharMap();
    size_t costmap_size = costmap_.getSizeInCellsX() * costmap_.getSizeInCellsY();

    // 映射函数
    auto map_value_mapping = [](unsigned char cell_cost) {
      if (cell_cost > 65 && cell_cost <= 100) {
        return 100;  // 大于50的映射为100
      } else if (cell_cost >= 0 && cell_cost <= 50){
        return 0;    // 小于等于50的映射为0
      }else
      {
        return 255;
      }
    };

    int grid_size = 0;
    for (size_t i = 0; i < costmap_size && i < msg->data.size(); ++i)
    {
      //计算构建地图的面积
      unsigned char cell_cost = static_cast<unsigned char>(msg->data[i]);
      if(cell_cost != 255)
      {
        grid_size++;
      }
      //给costmap赋值
      // unsigned char cell_cost = static_cast<unsigned char>(msg->data[i]);
      // costmap_data[i] = cost_translation_table__[cell_cost];
      costmap_data[i] = cost_translation_table__[map_value_mapping(cell_cost)];
    }
    map_area_ = grid_size * resolution * resolution;
  }

  void Costmap::updatePartialMap(const map_msgs::msg::OccupancyGridUpdate::SharedPtr msg)
  {
    global_frame_ = msg->header.frame_id;

    if (msg->x < 0 || msg->y < 0)
    {
      return;
    }

    size_t x0 = static_cast<size_t>(msg->x);
    size_t y0 = static_cast<size_t>(msg->y);
    size_t xn = msg->width + x0;
    size_t yn = msg->height + y0;

    // lock as we are accessing raw underlying map
    auto *mutex = costmap_.getMutex();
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

  // 映射函数
  auto map_value_mapping = [](unsigned char cell_cost) {
    if (cell_cost > 62 && cell_cost <= 100) {
      return 100;  // 大于50的映射为100
    } else if (cell_cost >= 0 && cell_cost <= 30){
      return 0;    // 小于等于50的映射为0
    }else
    {
      return 255;
    }
  };

    size_t i = 0;
    for (size_t y = y0; y < yn && y < costmap_yn; ++y)
    {
      for (size_t x = x0; x < xn && x < costmap_xn; ++x)
      {
        // size_t idx = costmap_.getIndex(x, y);
        // unsigned char cell_cost = static_cast<unsigned char>(msg->data[i]);
        // costmap_data[idx] = cost_translation_table__[cell_cost];
        // ++i;
      size_t idx = costmap_.getIndex(x, y);
      unsigned char cell_cost = static_cast<unsigned char>(msg->data[i]);
      costmap_data[idx] = cost_translation_table__[map_value_mapping(cell_cost)];
      ++i;
      }
    }
    
  }


  

} // namespace explore_ros2
