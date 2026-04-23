
#include "rclcpp/rclcpp.hpp"
#include "explore_ros2/frontier_search.hpp"
#include "explore_ros2/utils.hpp"
#include "angles/angles.h"
#include "nav2_costmap_2d/cost_values.hpp"

namespace explore_ros2
{
    using nav2_costmap_2d::FREE_SPACE;
    using nav2_costmap_2d::LETHAL_OBSTACLE;
    using nav2_costmap_2d::NO_INFORMATION;

    FrontierSearch::FrontierSearch() {}

    FrontierSearch::FrontierSearch(nav2_costmap_2d::Costmap2D *costmap,
                                   double potential_scale, double gain_scale,
                                   double min_frontier_size)
        : costmap_(costmap), potential_scale_(potential_scale), gain_scale_(gain_scale), min_frontier_size_(min_frontier_size)
    {
    }

    std::vector<Frontier> FrontierSearch::searchFrom(geometry_msgs::msg::Point position)
    {
        std::vector<Frontier> frontier_list;
        // Sanity check that robot is inside costmap bounds before searching
        unsigned int mx, my;
        if (!costmap_->worldToMap(position.x, position.y, mx, my))
        {
            RCLCPP_ERROR(rclcpp::get_logger("frontier_search"), "Robot out of costmap bounds, cannot search for frontiers");
            return frontier_list;
        }
        // make sure map is consistent and locked for duration of search
        std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
        map_ = costmap_->getCharMap();
        size_x_ = costmap_->getSizeInCellsX();
        size_y_ = costmap_->getSizeInCellsY();
        // initialize flag arrays to keep track of visited and frontier cells
        std::vector<bool> frontier_flag(size_x_ * size_y_, false);
        std::vector<bool> visited_flag(size_x_ * size_y_, false);
        // initialize breadth first search
        std::queue<unsigned int> bfs;
        // find closest free cell to start search
        unsigned int free = 0;
        unsigned int pos = costmap_->getIndex(mx, my);
        // RCLCPP_INFO(rclcpp::get_logger("frontier_search"), "x:%f y:%f worldToMap (%u, %u) index is:  %u, free:%u", position.x, position.y, mx, my, pos, free);
        // 使用广度优先方法在代价地图中搜索离pos最近的空闲cell
        if (nearestCell(free, pos, FREE_SPACE, *costmap_))
        {
            bfs.push(free);
            RCLCPP_DEBUG(rclcpp::get_logger("frontier_search"), "start:%u, nearest free target:%u, distance:%u", pos, free, FREE_SPACE);
        }
        else
        {
            bfs.push(pos);
            RCLCPP_WARN(rclcpp::get_logger("frontier_search"), "Could not find nearby free cell to start search value:%u", FREE_SPACE);
        }
        visited_flag[bfs.front()] = true;

        while (!bfs.empty())
        {
            unsigned int idx = bfs.front();
            bfs.pop();
            // iterate over 4-connected neighbourhood,[上，下，左, 右]
            for (unsigned nbr : nhood4(idx, *costmap_))
            {
                // add to queue all free, unvisited cells, use descending search in case
                // initialized on non-free cell
                // RCLCPP_INFO(rclcpp::get_logger("frontier_search"), "idx_v:%u, map_v:%u, is_visited:%B", map_[idx], map_[nbr], visited_flag[nbr]);
                if (map_[nbr] <= map_[idx] && !visited_flag[nbr])
                {
                    // RCLCPP_INFO(rclcpp::get_logger("frontier_search"),"push queue, len:%d", bfs.size());
                    visited_flag[nbr] = true;
                    bfs.push(nbr);
                    // check if cell is new frontier cell (unvisited, NO_INFORMATION, free
                    // neighbour)
                }
                else if (isNewFrontierCell(nbr, frontier_flag))
                {
                    RCLCPP_DEBUG(rclcpp::get_logger("frontier_search"), "idx:%u neighbour:%u is a new frontier", idx, nbr);
                    frontier_flag[nbr] = true;
                    Frontier new_frontier = buildNewFrontier(nbr, pos, frontier_flag);
                    if (new_frontier.size * costmap_->getResolution() >=
                        min_frontier_size_)
                    {
                        frontier_list.push_back(new_frontier);
                        RCLCPP_DEBUG(rclcpp::get_logger("frontier_search"), "add a new frontier");
                    }
                }
            }
        }

        RCLCPP_INFO(rclcpp::get_logger("frontier_search"),"searchFrom frontier queue size:%d", frontier_list.size());
        if (frontier_list.empty()) {
            RCLCPP_WARN(rclcpp::get_logger("frontier_search"), "No frontiers found.");
            return frontier_list;
        }

        try {
            for (auto &frontier : frontier_list) {
                double center_distance = sqrt(pow((double(position.x) - double(frontier.centroid.x)), 2.0) +
                                            pow((double(position.y) - double(frontier.centroid.y)), 2.0));
                frontier.cost = (potential_scale_ * center_distance * costmap_->getResolution()) + frontierCost(frontier);

                RCLCPP_INFO(rclcpp::get_logger("frontier_search"),
                            "Frontier size: %d, cost: %f, center_distance: %f, centroid: (%f, %f)",
                            frontier.size, frontier.cost, center_distance, frontier.centroid.x, frontier.centroid.y);
            }

            std::sort(
                frontier_list.begin(), frontier_list.end(),
                [](const Frontier &f1, const Frontier &f2) { return f1.cost < f2.cost; });

        } catch (const std::exception &e) {
            RCLCPP_ERROR(rclcpp::get_logger("frontier_search"), "Exception: %s", e.what());
            return {};
        }
        return frontier_list;
    }

    Frontier FrontierSearch::buildNewFrontier(unsigned int initial_cell,
                                              unsigned int reference,
                                              std::vector<bool> &frontier_flag)
    {
        // initialize frontier structure
        Frontier output;
        output.centroid.x = 0;
        output.centroid.y = 0;
        output.size = 0;
        output.min_distance = std::numeric_limits<double>::infinity();

        // record initial contact point for frontier
        // 根据initial_cell索引计算出costmap中的坐标ix和iy
        unsigned int ix, iy;
        costmap_->indexToCells(initial_cell, ix, iy);
        // 从地图坐标系转换到世界坐标系
        costmap_->mapToWorld(ix, iy, output.initial.x, output.initial.y);

        // push initial gridcell onto queue
        std::queue<unsigned int> bfs;
        bfs.push(initial_cell);

        // cache reference position in world coords
        unsigned int rx, ry;
        double reference_x, reference_y;
        costmap_->indexToCells(reference, rx, ry);
        costmap_->mapToWorld(rx, ry, reference_x, reference_y);

        while (!bfs.empty())
        {
            unsigned int idx = bfs.front();
            bfs.pop();

            // try adding cells in 8-connected neighborhood to frontier
            for (unsigned int nbr : nhood8(idx, *costmap_))
            {
                // check if neighbour is a potential frontier cell
                if (isNewFrontierCell(nbr, frontier_flag))
                {
                    // mark cell as frontier
                    frontier_flag[nbr] = true;
                    unsigned int mx, my;
                    double wx, wy;
                    costmap_->indexToCells(nbr, mx, my);
                    costmap_->mapToWorld(mx, my, wx, wy);

                    geometry_msgs::msg::Point point;
                    point.x = wx;
                    point.y = wy;
                    output.points.push_back(point);

                    // update frontier size
                    output.size++;

                    // update centroid of frontier
                    output.centroid.x += wx;
                    output.centroid.y += wy;

                    // determine frontier's distance from robot, going by closest gridcell
                    // to robot
                    double distance = sqrt(pow((double(reference_x) - double(wx)), 2.0) +
                                           pow((double(reference_y) - double(wy)), 2.0));
                    if (distance < output.min_distance)
                    {
                        output.min_distance = distance;
                        output.middle.x = wx;
                        output.middle.y = wy;
                    }

                    // add to queue for breadth first search
                    bfs.push(nbr);
                }
            }
        }
        RCLCPP_DEBUG(rclcpp::get_logger("frontier_search"),"buildNewFrontier bfs queue size:%u", bfs.size());

        // average out frontier centroid
        if(output.size > 0)
        {
            output.centroid.x /= output.size;
            output.centroid.y /= output.size;
        } else {
            RCLCPP_WARN(rclcpp::get_logger("frontier_search"), "Frontier has zero size.");
        }
        
        return output;
    }

    bool FrontierSearch::isNewFrontierCell(unsigned int idx,
                                           const std::vector<bool> &frontier_flag)
    {
        // check that cell is unknown and not already marked as frontier
        if (map_[idx] != NO_INFORMATION || frontier_flag[idx])
        {
            // RCLCPP_INFO(rclcpp::get_logger("frontier_search"),"pos(%d) cost:%u flag:%s already frontier", 
            //     idx, map_[idx], frontier_flag[idx]?"true":"false");
            return false;
        }

        // frontier cells should have at least one cell in 4-connected neighbourhood
        // that is free
        for (unsigned int nbr : nhood4(idx, *costmap_))
        {
            if (map_[nbr] == FREE_SPACE)
            {
                // RCLCPP_INFO(rclcpp::get_logger("frontier_search"),"idx:%u nb:%u, vlue %d return true", idx, nbr, map_[nbr]);
                return true;
            }
            
        }

        return false;
    }

    double FrontierSearch::frontierCost(const Frontier &frontier)
    {
    
        //return (potential_scale_ * frontier.min_distance * costmap_->getResolution()) - (gain_scale_ * frontier.size * costmap_->getResolution());       
        // return (gain_scale_ * frontier.size * costmap_->getResolution()) - (potential_scale_ * frontier.min_distance * costmap_->getResolution());
        return - (gain_scale_ * frontier.size * costmap_->getResolution());       ;
    }

} // namespace explore_ros2