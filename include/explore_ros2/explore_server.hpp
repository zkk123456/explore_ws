/*
'''
@Time    : 2023/12/26  18:45
@Author  : ZHANG KAI KAI
@Contact : 1936230913@qq.com
@Version : 0.3
@Language: c++
@Desc    : 自主探索建图模块
  */
#ifndef EXPLORE_SERVER_HPP_
#define EXPLORE_SERVER_HPP_
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <chrono>  
#include <ctime>  
#include <iomanip>  
#include <sstream>  
#include <fstream>  
#include <algorithm>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "beefast_utils/server_node.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "cartographer/mapping/map_builder_interface.h"
#include "cartographer/mapping/pose_extrapolator.h"
#include "cartographer_ros_msgs/srv/finish_trajectory.hpp"
#include "cartographer_ros_msgs/srv/delete_trajectory.hpp"
#include "cartographer_ros_msgs/srv/start_trajectory.hpp"
#include "beefast_utils/node_thread.hpp"
#include "explore_ros2/explore.hpp"
#include <mutex>

using lifecycle_msgs::msg::Transition;
using lifecycle_msgs::msg::State;
using namespace std::placeholders;    
namespace explore_ros2
{   
    using ExploreClient = rclcpp_action::Client<ExploreAction>;
    class ExploreServer : public beefast_utils::ServerNode
    {
    public:
        /**
         * @brief 探索服务的构造函数
         *
         * @param[in] n ros句柄
         */
        ExploreServer(std::string name);

        /**
         * @brief 析构函数
         */
        ~ExploreServer();

        /**@brief 开始节点  先配置节点，再激活节点
         *  
         * @return bool 开始节点返回true，否则返回false
         */
        virtual bool Startup();

        //配置，激活，去激活，清理，关闭
        virtual bool Configure();

        /**  @brief 激活
         * 
         */
        virtual bool Activate();

        /**  @brief 去激活
         * 
         */
        virtual bool Deactivate();

        /**  @brief 清理
         * 
         */
        virtual bool Cleanup();

        /**  @brief 关闭
         * 
         */
        virtual bool Shutdown();

        virtual uint8_t GetNodeState();

        void InitParameters();       
          
        /**  @brief 开始探索建图：
         * 
         */
       void StartExploration();
   
        /**  @brief 暂停探索建图：
         * 
         */
       void PauseExploration();
   
        /**  @brief 恢复探索建图：
         * 
         */
       void ResumeExploration();
   
        /**  @brief 取消探索建图：
         * 
         */
       void CancelExploration();

       /* 探索完成后，才能关闭建图，探索节点
       */
      void ResetExploration(); 


       void goal_response_callback(rclcpp_action::ClientGoalHandle<ExploreAction>::SharedPtr future);

       void feedback_callback(rclcpp_action::ClientGoalHandle<ExploreAction>::SharedPtr,const std::shared_ptr<const ExploreAction::Feedback> feedback);

       void result_callback(const rclcpp_action::ClientGoalHandle<ExploreAction>::WrappedResult & result);

       void handleFinishTrajectoryResponse(rclcpp::Client<cartographer_ros_msgs::srv::FinishTrajectory>::SharedFuture future);
      
       void handleDeleteResponse(rclcpp::Client<cartographer_ros_msgs::srv::DeleteTrajectory>::SharedFuture future);

       void RebuildMapResponse(rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedFuture future);

       void DockCallback(const std_msgs::msg::Bool::SharedPtr msg);
      

    private:
      std::string slam_param_file_;

      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn ret = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
      std::shared_ptr<explore_ros2::Explore> explore_node_;

      rclcpp::Client<cartographer_ros_msgs::srv::FinishTrajectory>::SharedPtr finish_client_;
      rclcpp::Client<cartographer_ros_msgs::srv::DeleteTrajectory>::SharedPtr delete_trajectory_client_;
      rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedPtr rebuild_map_client_;

      std::string param_file_;
      uint8_t current_state_;
      explore_ros2::ExploreParameters explore_param_;
	    std::vector<std::shared_ptr<rclcpp_lifecycle::LifecycleNode>> nodes_;
      std::unique_ptr<nav2_util::NodeThread> rclcpp_thread_4;
      ExploreClient::SharedPtr explore_client_;
      rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr use_time_publisher_;

      rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr dock_subscriber_;

      std::mutex mutex_; // Mutex for thread safety

      bool first_map_;
      uint8_t  trajectory_id_;      
      bool at_dock_ = true;         
	};

} // namespace explore_ros2

#endif // EXPLORE_SERVER_HPP_
