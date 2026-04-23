#pragma once
#include <chrono>
#include <mutex>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/transform_listener.h"
#include <tf2_ros/buffer.h>
#include <tf2/utils.h>
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/node_thread.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include <nav_msgs/msg/path.hpp>
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <lifecycle_msgs/msg/state.hpp> 
//边界多边形拟合
#include <opencv2/opencv.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include "explore_ros2/frontier_search.hpp"
#include "explore_ros2/costmap.hpp"
#include "explore_ros2/explore_param.hpp"
#include "beefast_interfaces/action/explore.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace explore_ros2
{
    using ExploreAction = beefast_interfaces::action::Explore;
    using GoalHandleExplore = rclcpp_action::ServerGoalHandle<ExploreAction>;
    class Explore : public nav2_util::LifecycleNode
    {
    public:
        using ClientT = nav2_msgs::action::NavigateToPose;
        using ActionClient = rclcpp_action::Client<ClientT>;
        using NavigationGoalHandle = rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>;
        Explore(explore_ros2::ExploreParameters explore_param);   
        
        //自定义探索新接口
        void CloseExplore();

        void RestartExplore();     

        bool MoveForward(double x_linear, double distance);

    protected: 
        /**
         * @brief Sets up required params and services. Loads map and its parameters from the file
         * @param state Lifecycle Node's state
         * @return Success or Failure
         */
        nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
        /**
         * @brief Start publishing the map using the latched topic
         * @param state Lifecycle Node's state
         * @return Success or Failure
         */
        nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
        /**
         * @brief Stops publishing the latched topic
         * @param state Lifecycle Node's state
         * @return Success or Failure
         */
        nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
        /**
         * @brief Resets the member variables
         * @param state Lifecycle Node's state
         * @return Success or Failure
         */
        nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
        /**
         * @brief Called when in Shutdown state
         * @param state Lifecycle Node's state
         * @return Success or Failure
         */
        nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

        rclcpp_action::GoalResponse handle_goal(
            const rclcpp_action::GoalUUID & uuid,std::shared_ptr<const ExploreAction::Goal> goal);

        rclcpp_action::CancelResponse handle_cancel(
            const std::shared_ptr<GoalHandleExplore> goal_handle);

        void handle_accepted(const std::shared_ptr<GoalHandleExplore> goal_handle);   

        void stop();

        //边界多边形拟合功能函数
        void ProcessImage(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
        //删除不连通的区域
        bool RemoveUnconnectedRoomParts(cv::Mat& room_map);

    private:   
        void mapReceived(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

        void mapUpdateReceived(const map_msgs::msg::OccupancyGridUpdate::SharedPtr msg);

        void makePlan();

        void visualizeFrontiers(const std::vector<Frontier> &frontiers);

        bool goalOnBlacklist(const geometry_msgs::msg::Point &goal);

        //自己定义的函数
        void goalResponseCallback(
            std::shared_ptr<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>> future);   

        void resultCallback(const rclcpp_action::ClientGoalHandle<ClientT>::WrappedResult & result);

        void publishPath(const geometry_msgs::msg::TransformStamped &transform);

        void PublishAction(const std::shared_ptr<GoalHandleExplore> goal_handle);

            // 获取当前位姿（线程安全）
        geometry_msgs::msg::TransformStamped getCurrentPose();

        rclcpp_action::Server<ExploreAction>::SharedPtr action_server_;
        // publishers and subscribers
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::ConstSharedPtr costmap_sub_;
        rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::ConstSharedPtr costmap_updates_sub_;

        // rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_publisher_;
        rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_publisher_;
        rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr twist_publisher_;

        // action client for nav2
        ActionClient::SharedPtr nav_to_pose_client_;
        std::shared_future<rclcpp_action::ClientGoalHandle<ClientT>::SharedPtr> future_goal_handle_;

        // tf
        std::mutex tf_mutex_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        // custom classes
        Costmap costmap_;
        FrontierSearch search_;
        // params
        double potential_scale_, orientation_scale_, gain_scale_, min_frontier_size_;
        bool visualize_;
        int timeout_;
        // places you should stop trying to explore
        std::vector<geometry_msgs::msg::Point> frontier_blacklist_;
        // remember prev goal
        geometry_msgs::msg::Point prev_goal_;
        double prev_distance_;
        rclcpp::Time last_progress_;

        std::chrono::time_point<std::chrono::steady_clock> start_time_;
        std::chrono::time_point<std::chrono::steady_clock>  end_time_;
        explore_ros2::ExploreParameters explore_param_;
        bool action_status_;
        std::mutex mutex_;  // protects sending of actions to nav2
        int explore_time_;
        std::chrono::milliseconds server_timeout_{20};
        NavigationGoalHandle::SharedPtr navigation_goal_handle_;
        bool goal_reached_;
        bool map_get_;
        rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr  tracked_pub_;
        rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr area_publisher_;
        rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr action_result_publisher_;
        nav_msgs::msg::Path tracked_path_;
        std_msgs::msg::String message_explore_;

        //边界多边形拟合
        rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr pub_image_;
        // 原始地图的cv::Mat格式
        cv::Mat srcMap_;
        // 是否是从基站位置建图
    };

} // namespace explore_ros2
