#include "explore_ros2/explore_server.hpp"
#include <chrono>  // For std::chrono
#include <thread>  // For std::this_thread::sleep_for

namespace explore_ros2
{
    ExploreServer::ExploreServer(std::string name) : beefast_utils::ServerNode(name),trajectory_id_(0),first_map_(true),at_dock_(false)
    { 
      std::cout << "ExploreServer Constructor." << std::endl;     
      declare_parameter("explore_param.potential_scale", 1e-3);
      declare_parameter("explore_param.gain_scale", 1.0);
      declare_parameter("explore_param.min_frontier_size", 0.5);
      declare_parameter("explore_param.orientation_scale", 0.0);
      declare_parameter("explore_param.progress_timeout", 30);
      declare_parameter("explore_param.visualize", true); 
      //创建保存地图客户端
      current_state_ = State::PRIMARY_STATE_UNCONFIGURED;
    } 

    ExploreServer::~ExploreServer()
    { 
      std::cout << "ExploreServer destructor." << std::endl;
    }

    /**************************************Application 中管理的node同生共死******************/
     /**@brief 开始节点  先配置节点，再激活节点
         *  
         * @return bool 开始节点返回true，否则返回false
         */
    bool ExploreServer::Startup()
    {
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Startup...");
      bool task_staus = Configure();
      if(!task_staus)
        return false;
      task_staus = Activate();
      if(!task_staus)
        return false;
      current_state_ = State::PRIMARY_STATE_ACTIVE;
      return true;
    }


    void ExploreServer::goal_response_callback(rclcpp_action::ClientGoalHandle<ExploreAction>::SharedPtr future)
    {
      auto goal_handle = future.get();
      if (!goal_handle) 
      {
        RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Goal was rejected by server");
      } else {
        RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Goal accepted by server, waiting for result");
      }
    }
  
    void ExploreServer::feedback_callback(rclcpp_action::ClientGoalHandle<ExploreAction>::SharedPtr,const std::shared_ptr<const ExploreAction::Feedback> feedback)
    {
      // Publish float message
      auto float_msg = std::make_shared<std_msgs::msg::Float64>();
      float_msg->data = feedback->used_time;
      use_time_publisher_->publish(*float_msg);
    }

    void ExploreServer::result_callback(const rclcpp_action::ClientGoalHandle<ExploreAction>::WrappedResult & result)
    {
      switch (result.code) 
      {
        case rclcpp_action::ResultCode::SUCCEEDED:
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "readed the goal");
          break;
        case rclcpp_action::ResultCode::ABORTED:
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Goal was aborted");
          break;
        case rclcpp_action::ResultCode::CANCELED:
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Goal was canceled");
          break;
        default:
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Unknown result code");
          break;
      }           
    }

    void ExploreServer::StartExploration()
    {
      if(first_map_) 
      {
        //如果车在原点，且原点附近有三面墙，则直行0.6米，再开始探索
        if (at_dock_) 
        {
          RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "from dock and Move forward");
          auto current_state = GetNodeState();        
          while(explore_node_->get_current_state().id() != State::PRIMARY_STATE_ACTIVE) 
          {
             std::this_thread::sleep_for(std::chrono::milliseconds(2));
            RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Waiting for a node to activate");
          }         
          double x_linear=0.1;
          double distance=0.75;
          bool is_sucess = explore_node_->MoveForward(x_linear, distance);   
          if(is_sucess) //出基站,就将at_dock_设置为false
          {
            at_dock_ = false; 
          }
        }
        // send goal to explore
        auto is_action_server_ready = explore_client_->wait_for_action_server(std::chrono::seconds(5));
        if (!is_action_server_ready) 
        {
          RCLCPP_WARN(rclcpp::get_logger("ExploreServer"), "explore_action action server is not available.");
          return;
        }
        ExploreAction::Goal client_goal;
        client_goal.explore_cmd = "start";
        RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Sending start action.");
        auto send_goal_options = rclcpp_action::Client<ExploreAction>::SendGoalOptions();  
        send_goal_options.goal_response_callback = std::bind(&ExploreServer::goal_response_callback, this,std::placeholders:: _1);
        send_goal_options.feedback_callback = std::bind(&ExploreServer::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback = std::bind(&ExploreServer::result_callback, this, std::placeholders::_1);
        explore_client_->async_send_goal(client_goal, send_goal_options);
        first_map_ = false;
      } else {
       /*      
          4）重建地图；
        */
        rebuild_map_client_ = this->create_client<cartographer_ros_msgs::srv::StartTrajectory>("/start_trajectory");
        if (!rebuild_map_client_->wait_for_service(std::chrono::seconds(5)))
        {
                RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Service start_trajectory not available.");
                return;
        }
        RCLCPP_WARN(rclcpp::get_logger("ExploreServer"), "start new map.");
        auto init_pose = std::make_shared<cartographer_ros_msgs::srv::StartTrajectory::Request>();
        // Set configuration parameters
        init_pose->configuration_directory = "/opt/beefast/config/";
        init_pose->configuration_basename = "cartographer_config.lua";  // Ensure this is correct
        init_pose->use_initial_pose = false;
        // Set initial pose details
        init_pose->initial_pose.position.x = 2.09;
        init_pose->initial_pose.position.y = 0.045;
        init_pose->initial_pose.position.z = 0.0;
        init_pose->initial_pose.orientation.x = 0.0;
        init_pose->initial_pose.orientation.y = 0.0;
        init_pose->initial_pose.orientation.z = 0.0;
        init_pose->initial_pose.orientation.w = 1.0;
        // Set relative_to_trajectory_id
        init_pose->relative_to_trajectory_id = 0;
        auto init_pose_result = rebuild_map_client_->async_send_request(init_pose, 
                                  std::bind(&ExploreServer::RebuildMapResponse, this, std::placeholders::_1));
        //开启探索 
        explore_node_->RestartExplore();
      }

    }

    void ExploreServer::PauseExploration()
    {
      // send goal to explore
      ExploreAction::Goal client_goal;
      client_goal.explore_cmd = "pause";
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Sending pause action.");
      auto send_goal_options = rclcpp_action::Client<ExploreAction>::SendGoalOptions();  
      send_goal_options.goal_response_callback = std::bind(&ExploreServer::goal_response_callback, this,std::placeholders::_1);
      send_goal_options.feedback_callback = std::bind(&ExploreServer::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
      send_goal_options.result_callback = std::bind(&ExploreServer::result_callback, this, std::placeholders::_1);
      explore_client_->async_send_goal(client_goal, send_goal_options);
    }

    void ExploreServer::ResumeExploration()
    {
      // send goal to explore
      ExploreAction::Goal client_goal;
      client_goal.explore_cmd = "resume";
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Sending resume action.");
      auto send_goal_options = rclcpp_action::Client<ExploreAction>::SendGoalOptions();  
      send_goal_options.goal_response_callback = std::bind(&ExploreServer::goal_response_callback, this,std::placeholders::_1);
      send_goal_options.feedback_callback = std::bind(&ExploreServer::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
      send_goal_options.result_callback = std::bind(&ExploreServer::result_callback, this, std::placeholders::_1);
      explore_client_->async_send_goal(client_goal, send_goal_options);
    }

    void ExploreServer::CancelExploration()
    {
/*
      // send goal to explore
      ExploreAction::Goal client_goal;
      client_goal.explore_cmd = "cancel";
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Sending cancel action.");
      auto send_goal_options = rclcpp_action::Client<ExploreAction>::SendGoalOptions();  
      send_goal_options.goal_response_callback = std::bind(&ExploreServer::goal_response_callback, this,std::placeholders::_1);
      send_goal_options.feedback_callback = std::bind(&ExploreServer::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
      send_goal_options.result_callback = std::bind(&ExploreServer::result_callback, this, std::placeholders::_1);
      explore_client_->async_send_goal(client_goal, send_goal_options);
*/

        ResetExploration();  
        Deactivate();  
        Cleanup();  
        Shutdown();  
    }

      // Callback function to handle the response
  void ExploreServer::handleFinishTrajectoryResponse(rclcpp::Client<cartographer_ros_msgs::srv::FinishTrajectory>::SharedFuture future)
  {
        auto result = future.get();
        if (result->status.code == 0)
        {
            RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Finished trajectory successfully.");
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Failed to finish trajectory. Status code: %d, Message: %s", 
                         result->status.code, result->status.message.c_str());
        }
  }

  void ExploreServer::handleDeleteResponse(rclcpp::Client<cartographer_ros_msgs::srv::DeleteTrajectory>::SharedFuture future)
  {
    auto result = future.get();
    if (result->status.code == 0)
    {
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Deleted trajectory successfully.");
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Failed to delete trajectory. Status code: %d, Message: %s", 
                      result->status.code, result->status.message.c_str());
    }
  }

    void ExploreServer::RebuildMapResponse(rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedFuture future)
    {
      auto result = future.get();  // Get the response from the future
      if (result->status.code == 0)
      {      
              // Log a success message
        RCLCPP_INFO(rclcpp::get_logger("NavigationLifecycle"), "Rebuild map successfully.");

              // Store the trajectory_id in the member variable
        trajectory_id_ = result->trajectory_id;  // Correct access to trajectory_id

              // Print the trajectory_id
        RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Trajectory ID: %d", trajectory_id_);
      } else {
              // Log an error if the service call fails
        RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), 
                  "Failed to initialize pose. Status code: %d, Message: %s", 
                  result->status.code, result->status.message.c_str());
      }
    }

    void ExploreServer::ResetExploration()
    {
      //调用关闭建图节点的服务，先完成轨迹，然后删除轨迹
      finish_client_ = this->create_client<cartographer_ros_msgs::srv::FinishTrajectory>("/finish_trajectory");
      delete_trajectory_client_ = this->create_client<cartographer_ros_msgs::srv::DeleteTrajectory>("/delete_trajectory");  
      //1）完成轨迹0    
      if (!finish_client_->wait_for_service(std::chrono::seconds(5)))
      {
        RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Service 'finish_trajectory' not available.");
        return;
      }
      // Create a request
      auto finish_data = std::make_shared<cartographer_ros_msgs::srv::FinishTrajectory::Request>();
      finish_data->trajectory_id = trajectory_id_; // Set trajectory ID
      // Send the request asynchronously and provide a callback for the result
      auto result = finish_client_->async_send_request(finish_data, 
                    std::bind(&ExploreServer::handleFinishTrajectoryResponse, this, std::placeholders::_1));
      //2) 删除trajectory 0; 可放request_data到最后    
      if (!delete_trajectory_client_->wait_for_service(std::chrono::seconds(5)))
      {
        RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Service 'delete_trajectory' not available.");
        return;
      }
      auto delete_data = std::make_shared<cartographer_ros_msgs::srv::DeleteTrajectory::Request>();
      delete_data->trajectory_id = trajectory_id_;
      auto delete_result = delete_trajectory_client_->async_send_request(delete_data, 
              std::bind(&ExploreServer::handleDeleteResponse, this, std::placeholders::_1));      
      //失活探索建图  explore_node_
      //暂停探索建图
      explore_node_->CloseExplore();
    }

    void ExploreServer::InitParameters() 
    {
      double potential_scale;
      double gain_scale;
      double min_frontier_size;
      double orientation_scale;
      int timeout;
      bool visualize;
      get_parameter("explore_param.potential_scale", potential_scale);
      get_parameter("explore_param.gain_scale", gain_scale);
      get_parameter("explore_param.min_frontier_size", min_frontier_size);
      get_parameter("explore_param.orientation_scale", orientation_scale);
      get_parameter("explore_param.progress_timeout", timeout);
      get_parameter("explore_param.visualize", visualize);
      explore_param_.potential_scale = potential_scale;
      explore_param_.gain_scale = gain_scale;
      explore_param_.min_frontier_size = min_frontier_size;
      explore_param_.orientation_scale = orientation_scale;
      explore_param_.progress_timeout = timeout;
      explore_param_.visualize = visualize;
      RCLCPP_INFO(get_logger(), "potential_scale : %f", potential_scale);
      RCLCPP_INFO(get_logger(), "min_frontier_size : %f", min_frontier_size);
    } 

    void ExploreServer::DockCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
		  auto current_state = GetNodeState();          
      if (current_state != State::PRIMARY_STATE_ACTIVE) 
			  return ;
      at_dock_ = msg->data;
        // RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "Received /dock_inside: %s", at_dock_ ? "true" : "false");
    }

        //配置
    bool ExploreServer::Configure()
    {
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "configure...");
      InitParameters();

      //创建一个action的client，2个topic
      use_time_publisher_ = this->create_publisher<std_msgs::msg::Float64>("/explore_time", 10);
      // 创建订阅器，监听 /dock_inside 话题
      dock_subscriber_ = this->create_subscription<std_msgs::msg::Bool>("/dock_inside", 10,
            std::bind(&ExploreServer::DockCallback, this, std::placeholders::_1));
      
      explore_client_ = rclcpp_action::create_client<ExploreAction>(
        get_node_base_interface(),
        get_node_graph_interface(),
        get_node_logging_interface(),
        get_node_waitables_interface(),
        "/explore_action");

      //探索节点
      explore_node_ = std::make_shared<explore_ros2::Explore>(explore_param_);
      nodes_.push_back(explore_node_);
      rclcpp_thread_4 = std::make_unique<nav2_util::NodeThread>(explore_node_);

      for (auto& node : nodes_)
      {
        node->configure(ret);
        uint8_t state = node->get_current_state().id();
        if (!(state == State::PRIMARY_STATE_INACTIVE))
        {
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Failed to change configure state for node");
          return false;
        }
      }
      current_state_ = State::PRIMARY_STATE_INACTIVE;
      return true;      
    }

        /**  @brief 激活
         * 
         */
    bool ExploreServer::Activate()
    {
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "activate...");
      for (auto& node : nodes_)
      {
        node->activate(ret);
        uint8_t state = node->get_current_state().id();
        if (!(state == State::PRIMARY_STATE_ACTIVE))
        {
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Failed to change activate state for node.");
          return false;
        }
      }
      current_state_ = State::PRIMARY_STATE_ACTIVE;
      return true;
    }

        /**  @brief 去激活
         * 
         */
    bool ExploreServer::Deactivate()
    {
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "deactivate...");
      for (auto& node : nodes_)
      {
        node->deactivate(ret);
        uint8_t state = node->get_current_state().id();
        if (!(state == State::PRIMARY_STATE_INACTIVE))
        {
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Failed to change deactivate state for node.");
          return false;
        }
      }
      current_state_ = State::PRIMARY_STATE_INACTIVE;
      return true;   
    }

        /**  @brief 清理
         * 
         */
    bool ExploreServer::Cleanup()
    {
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "cleanup...");
      for (auto& node : nodes_)
      {
        node->cleanup(ret);
        uint8_t state = node->get_current_state().id();
        if (!(state == State::PRIMARY_STATE_UNCONFIGURED))
        {
          RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Failed to change cleanup state for node.");
          return false;
        }
      }
      current_state_ = State::PRIMARY_STATE_UNCONFIGURED;
      return true;    
    }

        /**  @brief 关闭
         * 
         */
    bool ExploreServer::Shutdown()
    {
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "shutdown...");

    // Ensure thread safety (if multi-threaded access)
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto& node : nodes_)
      {
          if (!node) {
              RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Null node in nodes_.");
              return false;
          }
          // Shutdown the node
          node->shutdown(ret);
          // Validate node's state after shutdown
          uint8_t state = node->get_current_state().id();
          if (state != State::PRIMARY_STATE_FINALIZED) {
              RCLCPP_ERROR(rclcpp::get_logger("ExploreServer"), "Failed to change shutdown state for node.");
              return false;
          }
      }
      RCLCPP_INFO(rclcpp::get_logger("ExploreServer"), "shutdown finish.");
      // Update current state
      current_state_ = State::PRIMARY_STATE_UNCONFIGURED;
      return true;
    }

    uint8_t ExploreServer::GetNodeState()
    {
      return current_state_;
    }            
}
