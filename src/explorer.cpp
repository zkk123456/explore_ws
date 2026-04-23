#include <functional>
#include <memory>
#include <string>
#include <random>
#include "nav2_costmap_2d/cost_values.hpp"
#include "explore_ros2/utils.hpp"
#include "explore_ros2/explore.hpp"

using std::placeholders::_1;

namespace explore_ros2
{
  using nav2_costmap_2d::FREE_SPACE;
  using nav2_costmap_2d::LETHAL_OBSTACLE;
  using nav2_costmap_2d::NO_INFORMATION;
  Explore::Explore(explore_ros2::ExploreParameters explore_param) : LifecycleNode("beefast_explore", "", rclcpp::NodeOptions()),explore_param_(explore_param),goal_reached_(true),map_get_(false)
  {
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "Creating beefast_explore");
    // read params   
    potential_scale_ = explore_param_.potential_scale;
    orientation_scale_ = explore_param_.orientation_scale ; 
    gain_scale_ = explore_param_.gain_scale;
    min_frontier_size_ = explore_param_.min_frontier_size;
    visualize_ = explore_param_.visualize;
    timeout_ = explore_param_.progress_timeout;
    action_status_ = true;
    explore_time_ = 0;//探索次数一开始为0，探索成功后加一，成功1次后表明建图成功   
    last_progress_ = this->now();
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "timeout_: %d", timeout_);
  }  
  
  // 实现 LifecycleNode 的生命周期回调函数
  nav2_util::CallbackReturn Explore::on_configure(const rclcpp_lifecycle::State & /*state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "Explore Configuring...");  
    // init transform server
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // init frontier_exploration
    search_ = FrontierSearch(costmap_.getCostmap(),
                              potential_scale_, gain_scale_,min_frontier_size_);
          // timed callback to make plan
    unsigned int planner_period = 10; // in secs
    //定时器
    timer_ = create_wall_timer(std::chrono::seconds(planner_period),
                                            std::bind(&Explore::makePlan, this));
    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/global_costmap/costmap", 10, std::bind(&Explore::mapReceived, this, _1));

    costmap_updates_sub_ = create_subscription<map_msgs::msg::OccupancyGridUpdate>(
        "/global_costmap/costmap_updates", 10, std::bind(&Explore::mapUpdateReceived, this, std::placeholders::_1));
    // map subscribers
    // ros2 has no waitForMessage yet
    // costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    //     "map", 10, std::bind(&Explore::mapReceived, this, _1));

    // costmap_updates_sub_ = create_subscription<map_msgs::msg::OccupancyGridUpdate>(
    //     "map_updates", 10, std::bind(&Explore::mapUpdateReceived, this, std::placeholders::_1));

    // visualization publisher
    marker_array_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("/frontiers", 1);

    twist_publisher_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 2);
    tracked_pub_ = create_publisher<nav_msgs::msg::Path>("/explore_path", 10);
    tracked_path_.header.frame_id = "map";
    area_publisher_ = create_publisher<std_msgs::msg::String>("/map_area", 10);
    action_result_publisher_ = create_publisher<std_msgs::msg::String>("/explore_status", 10);
    //发布建图边界多边形拟合的图片
    pub_image_ = create_publisher<sensor_msgs::msg::Image>("/contour_image",1);    
    // action client
    nav_to_pose_client_ = rclcpp_action::create_client<ClientT>(
        get_node_base_interface(),
        get_node_graph_interface(),
        get_node_logging_interface(),
        get_node_waitables_interface(),
        "/navigate_to_pose");
    //定义一个action server+
    action_server_ = rclcpp_action::create_server<ExploreAction>(
        get_node_base_interface(),
        get_node_clock_interface(),
        get_node_logging_interface(),
        get_node_waitables_interface(),
        "/explore_action",
        std::bind(&Explore::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&Explore::handle_cancel, this, std::placeholders::_1),
        std::bind(&Explore::handle_accepted, this, std::placeholders::_1)
        );
     return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn Explore::on_activate(const rclcpp_lifecycle::State & /*state*/)
  {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "Explore Activating...");
      marker_array_publisher_->on_activate();
      twist_publisher_->on_activate();
      pub_image_->on_activate();
      tracked_pub_->on_activate();
      area_publisher_->on_activate();
      action_result_publisher_->on_activate();
      start_time_  = std::chrono::steady_clock::now();
      return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn Explore::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
  {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "Explore Deactivating...");
      marker_array_publisher_->on_deactivate();
      twist_publisher_->on_deactivate();
      pub_image_->on_deactivate();
      tracked_pub_->on_deactivate();
      area_publisher_->on_deactivate();
      action_result_publisher_->on_deactivate();
      return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn Explore::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
  {
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "Explore Cleaning up...");
        costmap_updates_sub_.reset();
        marker_array_publisher_.reset();
        twist_publisher_.reset();
        pub_image_.reset();
        tracked_pub_.reset();
        area_publisher_.reset();
        action_result_publisher_.reset();
        nav_to_pose_client_.reset();
        return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn Explore::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
  {
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "Explore shutting...");
        return nav2_util::CallbackReturn::SUCCESS;
  }    

      // 获取当前位姿（线程安全）
  geometry_msgs::msg::TransformStamped Explore::getCurrentPose()
  {
        std::lock_guard<std::mutex> lock(tf_mutex_);        
        try {
            // 使用当前时间查询，而不是 TimePointZero
            return tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);            
        } catch (tf2::LookupException &ex) {
            RCLCPP_WARN(rclcpp::get_logger("Explore"), "Transform lookup failed: %s", ex.what());
            throw; // 重新抛出异常或返回默认值
        } catch (tf2::ConnectivityException &ex) {
            RCLCPP_WARN(rclcpp::get_logger("Explore"), "Transform connectivity issue: %s", ex.what());
            throw;
        } catch (tf2::ExtrapolationException &ex) {
            RCLCPP_WARN(rclcpp::get_logger("Explore"), "Transform extrapolation issue: %s", ex.what());
            throw;
        } catch (tf2::InvalidArgumentException &ex) {
            RCLCPP_WARN(rclcpp::get_logger("Explore"), "Invalid transform argument: %s", ex.what());
            throw;
        } catch (...) {
            RCLCPP_WARN(rclcpp::get_logger("Explore"), "Unknown TF exception");
            throw;
        }
  }


  rclcpp_action::GoalResponse Explore::handle_goal(
            const rclcpp_action::GoalUUID & uuid,std::shared_ptr<const ExploreAction::Goal> goal)
  {
    std::string action_cmd = goal->explore_cmd;
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "Received goal request: %s", action_cmd.c_str());
    if(action_cmd == "start")  {
      action_status_ = true;
      message_explore_.data = "running";
    } else if(action_cmd == "pause") {
      action_status_ = false;
      navigation_goal_handle_ = future_goal_handle_.get();
      if (navigation_goal_handle_) 
      { 
        auto future_cancel = nav_to_pose_client_->async_cancel_goal(navigation_goal_handle_);
      }
      message_explore_.data = "pause";
    } else if(action_cmd == "resume") {
      action_status_ = true;
      message_explore_.data = "resume";
    } else if(action_cmd == "cancel") {
      action_status_ = false;
      // Get the goal handle and save so that we can check on completion in the timer callback
      navigation_goal_handle_ = future_goal_handle_.get();
      if (navigation_goal_handle_) 
      {
        auto future_cancel = nav_to_pose_client_->async_cancel_goal(navigation_goal_handle_);
      }
      message_explore_.data = "cancel";
    }    
    action_result_publisher_->publish(message_explore_);
    // (void)uuid;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse Explore::handle_cancel(
            const std::shared_ptr<GoalHandleExplore> goal_handle)
  {
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "Received request to cancel goal");
    // (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void Explore::handle_accepted(const std::shared_ptr<GoalHandleExplore> goal_handle)
  {
    // using namespace std::placeholders;
    // // this needs to return quickly to avoid blocking the executor, so spin up a new thread
    std::thread{std::bind(&Explore::PublishAction, this, _1), goal_handle}.detach();
    // action_status_ = true;
  }

  void Explore::PublishAction(const std::shared_ptr<GoalHandleExplore> goal_handle)
  {
    auto feedback = std::make_shared<ExploreAction::Feedback>();
    auto result = std::make_shared<ExploreAction::Result>();
    auto & used_time = feedback->used_time;
    auto start_time = std::chrono::steady_clock::now(); // 使用 steady_clock
    auto end_time = start_time;
    while(true)
    {   
      std::this_thread::sleep_for(std::chrono::seconds(3));
      end_time = std::chrono::steady_clock::now(); // 使用 steady_clock
      auto duration_seconds = std::chrono::duration_cast<std::chrono::seconds>(end_time - start_time);
      used_time = duration_seconds.count();
      // Publish feedback
      goal_handle->publish_feedback(feedback);
      if(explore_time_ > 1)
      {
        result->explore_result = "success";
        goal_handle->succeed(result);
        return ;
      }      
    }
  }
  
  void Explore::mapReceived(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      return;
    }
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "Got new map");
// Step 1: 验证消息有效性
    if (!msg) {
        RCLCPP_WARN(rclcpp::get_logger("Explore"), "Received null map message");
        return;
    }
    
    if (msg->data.size() <= 0) {
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "map data size is zero");
        return;
    }

    if(!map_get_)
    {
      map_get_ = true;
    }
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "updateFullMap");
    costmap_.updateFullMap(msg);

    end_time_  = std::chrono::steady_clock::now();
    auto time_diff = std::chrono::duration_cast<std::chrono::seconds>(end_time_ - start_time_);
    double spend_time = time_diff.count();
    double build_map_speed = costmap_.map_area_  / spend_time;
    //RCLCPP_INFO(rclcpp::get_logger("Explore"), "costmap_.map_area_ : %f,spend_time : %f,build_map_speed : %f.",costmap_.map_area_ ,spend_time,build_map_speed);
    std_msgs::msg::String explore_area;
    std::stringstream ss;
    ss << "spend_time:" << spend_time << ", map_area:" << costmap_.map_area_;
    explore_area.data = ss.str();
    area_publisher_->publish(explore_area);

    // RCLCPP_INFO(rclcpp::get_logger("Explore"), "ProcessImage");
    // ProcessImage(msg);  
  }

  void Explore::mapUpdateReceived(const map_msgs::msg::OccupancyGridUpdate::SharedPtr msg)
  {
    if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      return;
    }
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "mapUpdateReceived");
    if (!msg) 
    {
        RCLCPP_WARN(rclcpp::get_logger("Explore"), "mapUpdateReceived,Received null map message");
        return;
    }
    
    if (msg->data.size() <= 0) {
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "mapUpdateReceived,map data size is zero");
        return;
    }
    costmap_.updatePartialMap(msg);
  }

  void Explore::publishPath(const geometry_msgs::msg::TransformStamped &transform)
  {
        tracked_path_.header.stamp = this->now();
        // Example: generate a simple path with some poses
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.frame_id = "map";
        pose_stamped.header.stamp = this->now();        
        // For demonstration purposes, we'll generate a simple square path
        // Set the position
        pose_stamped.pose.position.x = transform.transform.translation.x;
        pose_stamped.pose.position.y = transform.transform.translation.y;
        pose_stamped.pose.position.z = transform.transform.translation.z;
        // Set the orientation
        pose_stamped.pose.orientation = transform.transform.rotation;
        tracked_path_.poses.push_back(pose_stamped);
        tracked_pub_->publish(tracked_path_);
  }

  void Explore::CloseExplore()
  {
    // 清空数据
    frontier_blacklist_.clear();
  }

  void Explore::RestartExplore()
  { 
     timer_->reset();  // Reset the timer and restart the callback
     costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", 10, std::bind(&Explore::mapReceived, this, _1));
     last_progress_ = this->now();
     explore_time_ = 0;
     map_get_ = false;
  }

 bool Explore::MoveForward(double x_linear, double distance) 
{
        // 获取当前的位姿
        geometry_msgs::msg::TransformStamped transform = getCurrentPose();
        // 计算目标位置
        double start_x = transform.transform.translation.x;
        double start_y = transform.transform.translation.y;
        // 发布速度
        geometry_msgs::msg::Twist msg;
        msg.linear.x = x_linear; // 设置前进速度0.2
        msg.angular.z = 0.0; // 不旋转
        rclcpp::Rate rate(2); // 2 Hz
        double traveled_distance = 0.0;
        while (traveled_distance < distance) 
        {
            twist_publisher_->publish(msg);
            // 休眠0.5s
            rate.sleep();
            // 更新位姿
            transform = getCurrentPose();
            double current_x = transform.transform.translation.x;
            double current_y = transform.transform.translation.y;
            // 计算已行驶的距离
            traveled_distance = std::sqrt(std::pow(current_x - start_x, 2) + std::pow(current_y - start_y, 2));
            RCLCPP_WARN(rclcpp::get_logger("Explore"), "current distance:%f; pos: x-%f, y-%f", traveled_distance, current_x, current_y);
        }
        // 停止机器人
        msg.linear.x = 0.0;
        twist_publisher_->publish(msg);
        return true;
    }

  void Explore::makePlan()
  {
    if(!action_status_)
    {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "pause map");
      return ;
    }
    //判断是否获取地图，若获取了，继续下面；否则跳出函数
    if(!map_get_)
    {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "Waiting for map");
      return;
    }
    double time_diff = (this->now() - last_progress_).seconds();
    if (time_diff > timeout_)
    { //直接加入黑名单，会不会不合理
        frontier_blacklist_.push_back(prev_goal_);
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "Adding current goal to black list");
        goal_reached_ = true;    
        last_progress_ = this->now();
        makePlan();
    } else if(!goal_reached_) {
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "go to the goal.");
        return ;
    }    
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "diff_time: %f", time_diff);  
      
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "Making Plan");
    // 获取机器人在 map 坐标系下的位姿（位置和方向）
    geometry_msgs::msg::TransformStamped map_to_base_link;
    try
    {
      map_to_base_link = getCurrentPose();
      //同时发布当前位姿
      publishPath(map_to_base_link);
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "Got pose");
    } catch (tf2::TransformException &ex) {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "No pose");
      return ;
    }

    geometry_msgs::msg::Pose pose;
    pose.position.x = map_to_base_link.transform.translation.x;
    pose.position.y = map_to_base_link.transform.translation.y;
    // pose.position.z = map_to_base_link.transform.translation.z;
    pose.position.z = tf2::getYaw(map_to_base_link.transform.rotation);
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "current pose direction :%f", pose.position.z);

    auto frontiers = search_.searchFrom(pose.position);
    nav2_costmap_2d::Costmap2D *costmap2d = costmap_.getCostmap();
  
    // stop system when frontiers are empty
    if (frontiers.empty())
    {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "No frontiers found. Exploration will stop.");
      stop();
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "Exploration1 success!!!");
      explore_time_++;
      return;
    }

    // publish
    if (visualize_)
    {
      visualizeFrontiers(frontiers);
    }

    // try to find non blacklisted position to go to  试着找一个没有被列入黑名单的位置
    //范围内查找第一个不满足pred条件的元素的iterator
    auto frontier = std::find_if_not(frontiers.begin(), frontiers.end(),
                                     [this](const Frontier &f) {
                                       return goalOnBlacklist(f.centroid);
                                     });
    if (frontier == frontiers.end())
    {
      stop();
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "Exploration success!!!");
      explore_time_++;
      return;
    }
    geometry_msgs::msg::Point target_position = frontier->centroid;
    
    unsigned int map_goal_x,map_goal_y; //结束点map的坐标
    unsigned int free_cell = 0;
    costmap2d->worldToMap(target_position.x, target_position.y, map_goal_x, map_goal_y);
    unsigned char  goal_cost = costmap2d->getCost(map_goal_x,map_goal_y);
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "goal point,goal_cost :%d", goal_cost);
    //重新计算目标点
    if(goal_cost == LETHAL_OBSTACLE)
    {
      unsigned int goal_pos = costmap2d->getIndex(map_goal_x, map_goal_y);
      // 使用广度优先方法在代价地图中搜索离pos最近的空闲cell
      if (nearestCell(free_cell, goal_pos, FREE_SPACE, *costmap2d))
      {
        costmap2d->indexToCells(free_cell, map_goal_x,map_goal_y);
        double new_x,new_y;
        costmap2d->mapToWorld(map_goal_x,map_goal_y,new_x,new_y);
        target_position.x = new_x;
        target_position.y = new_y;
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "find free goal cell.");
      }
    }    
    std::lock_guard<std::mutex> lck(mutex_);
    // time out if we are not making any progress
    bool same_goal = prev_goal_ == target_position;
    prev_goal_ = target_position;
    if (!same_goal || prev_distance_ > frontier->min_distance)
    {
      // we have different goal or we made some progress  我们有不同的目标，或者我们取得了一些进步
      last_progress_ = this->now();
      prev_distance_ = frontier->min_distance;
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "we have different goal or we made some progress.");
    }

    // we don't need to do anything if we still pursuing the same goal
    if (same_goal)
    {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "we don't need to do anything if we still pursuing the same goal.");
      return;
    } 
    // send goal to nav2
    ClientT::Goal client_goal;
    client_goal.pose.pose.position = target_position;
    client_goal.pose.pose.orientation.w = 1.;
    client_goal.pose.header.frame_id = "map";
    client_goal.pose.header.stamp = this->now();
    auto send_goal_options = rclcpp_action::Client<ClientT>::SendGoalOptions();
    send_goal_options.goal_response_callback = std::bind(&Explore::goalResponseCallback, this, std::placeholders::_1);
    send_goal_options.result_callback = std::bind(&Explore::resultCallback, this, std::placeholders::_1);
    future_goal_handle_ = nav_to_pose_client_->async_send_goal(client_goal, send_goal_options);
    goal_reached_ = false;

    message_explore_.data = "running";
    action_result_publisher_->publish(message_explore_);
}

  void Explore::stop()
  {
     std::lock_guard<std::mutex> lock(mutex_);
     if (!nav_to_pose_client_) 
    {
        RCLCPP_ERROR(rclcpp::get_logger("Explore"), "Navigation client is null. Cannot cancel goal.");
        return;
    } else if (future_goal_handle_.valid()) {
        navigation_goal_handle_ = future_goal_handle_.get();
        if (navigation_goal_handle_) {
          try {
            nav_to_pose_client_->async_cancel_goal(navigation_goal_handle_);
            RCLCPP_INFO(rclcpp::get_logger("Explore"), "Canceling the target point.");
          } catch (const std::exception &e) {
              RCLCPP_ERROR(rclcpp::get_logger("Explore"), "Exception while canceling goal: %s", e.what());
          }
        } else {
            RCLCPP_WARN(rclcpp::get_logger("Explore"), "Navigation goal handle is null. Cannot cancel goal.");
        }
    } else {
        RCLCPP_WARN(rclcpp::get_logger("Explore"), "Future goal handle is not valid.");
        navigation_goal_handle_ = nullptr;
    }

    // 取消定时器和其他逻辑
    if (timer_) {
        timer_->cancel();
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "Timer canceled.");
    }
    if (costmap_sub_) {
        costmap_sub_.reset();
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "Costmap subscription reset.");
    }
    RCLCPP_INFO(rclcpp::get_logger("Explore"), "Exploration stopped.");
    message_explore_.data = "success";
    action_result_publisher_->publish(message_explore_);
  }

  void Explore::goalResponseCallback(
      std::shared_ptr<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>> future)
  {
    auto goal_handle = future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(rclcpp::get_logger("Explore"), "Goal was rejected by the server");
    } else {
      RCLCPP_INFO(rclcpp::get_logger("Explore"), "Goal accepted by the server, waiting for result");
    }
  }   
  void Explore::resultCallback(const rclcpp_action::ClientGoalHandle<ClientT>::WrappedResult & result)
  {
    switch (result.code) 
    {
      case rclcpp_action::ResultCode::SUCCEEDED:
      {
        // 已经完成的节点加入黑名单
        RCLCPP_INFO(rclcpp::get_logger("Explore"), "Goal succeeded");   
        frontier_blacklist_.push_back(prev_goal_); 
      }          
      break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(rclcpp::get_logger("Explore"), "Goal was aborted");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_ERROR(rclcpp::get_logger("Explore"), "Goal was canceled");
        break;
      default:
        RCLCPP_ERROR(rclcpp::get_logger("Explore"), "Unknown result code");
        return;
    }      
    goal_reached_ = true;    
    // 重新规划下一个目标
    makePlan();
  }

  bool Explore::goalOnBlacklist(const geometry_msgs::msg::Point &goal)
  {
    constexpr static size_t tolerace = 5;
    nav2_costmap_2d::Costmap2D *costmap2d = costmap_.getCostmap();

    // check if a goal is on the blacklist for goals that we're pursuing
    for (auto &frontier_goal : frontier_blacklist_)
    {
      double x_diff = fabs(goal.x - frontier_goal.x);
      double y_diff = fabs(goal.y - frontier_goal.y);

      if (x_diff < tolerace * costmap2d->getResolution() &&
          y_diff < tolerace * costmap2d->getResolution())
        return true;
    }
    return false;
  }

  bool Explore::RemoveUnconnectedRoomParts(cv::Mat& room_map)
  {
    // create new map with segments labeled by increasing labels from 1,2,3,...
    cv::Mat room_map_int(room_map.rows, room_map.cols, CV_32SC1);
    for (int v=0; v<room_map.rows; ++v){
        for (int u=0; u<room_map.cols; ++u){
            if (room_map.at<uchar>(v,u) == 255)
                room_map_int.at<int32_t>(v,u) = -100;
            else
                room_map_int.at<int32_t>(v,u) = 0;
        }
    }
    // 这个声明创建了一个 std::map，其键类型为 int，值类型也为 int。该 map 用于存储每个区域的面积和对应的标签。
    // 按值大小进行排序
    std::map<int, int> area_to_label_map;	// maps area=number of segment pixels (keys) to the respective label (value)
    int label = 1;
    // 遍历整张地图，找到自由区域进行洪水填充，值改为label的值,并记录面积
    for (int v=0; v<room_map_int.rows; ++v)
    {
        for (int u=0; u<room_map_int.cols; ++u)
        {
            if (room_map_int.at<int32_t>(v,u) == -100)
            {
                const int area = cv::floodFill(room_map_int, cv::Point(u,v), cv::Scalar(label), 0, 0, 0, 8 | cv::FLOODFILL_FIXED_RANGE);
                //键 (Key)：区域的面积，即该区域中像素的数量。值 (Value)：区域的标签，用于标识不同的区域。
                area_to_label_map[area] = label;
                ++label;
            }
        }
    }
    // abort if area_to_label_map.size() is empty
    if (area_to_label_map.size() == 0)
        return false;
    // remove all room pixels from room_map which are not accessible
    // rbegin() 是 std::map 的一个成员函数，返回一个指向 map 最后一个元素的反向迭代器。
    // 其中 .first 是区域的面积，.second 是区域的标签。
    const int label_of_biggest_room = area_to_label_map.rbegin()->second;
    // std::cout << "label_of_biggest_room=" << label_of_biggest_room << std::endl;
    for (int v=0; v<room_map.rows; ++v)
        for (int u=0; u<room_map.cols; ++u)
            if (room_map_int.at<int32_t>(v,u) != label_of_biggest_room)
                room_map.at<uchar>(v,u) = 0;            
    return true;
  }

  void Explore::ProcessImage(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
        // 验证消息
    if (!msg || msg->data.empty()) 
    {
        RCLCPP_WARN(get_logger(), "Invalid map in ProcessImage");
        return;
    }
    int width = msg->info.width;
    int height = msg->info.height;
    cv::Mat map_image(height, width, CV_8UC1);
    // 将地图数据转换为图像
    for (int y = 0; y < height; ++y) 
    {
        for (int x = 0; x < width; ++x) 
        {
            int index = y * width + x;
            int8_t occupancy_value = msg->data[index];
            if (occupancy_value == -1 || occupancy_value > 50) 
            {
                // 未知区域和障碍物区域
                map_image.at<uchar>(y, x) = 0; // 黑色
            } else {
                // 自由区域
                map_image.at<uchar>(y, x) = 255; // 白色
            } 
        }
    } 

    //去除噪声：先进行腐蚀操作，后进行膨胀操作
    srcMap_ = map_image.clone();
    cv::Mat temp_1;
    //增加 erode and dilate的次数
    cv::erode(map_image, temp_1, cv::Mat(), cv::Point(-1, -1), 4);
    cv::dilate(temp_1, map_image, cv::Mat(), cv::Point(-1, -1), 4);
    //删除不连通的区域
    RemoveUnconnectedRoomParts(map_image);  
    // 查找轮廓
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(map_image, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) 
    {
        RCLCPP_ERROR(rclcpp::get_logger("Explore"), "没有找到任何轮廓");
        return;
    }

    // 查找最大轮廓
    std::vector<cv::Point> largestContour = contours[0];
    double largestArea = cv::contourArea(largestContour);
    int max_index = 0;
    for (size_t i = 1; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area > largestArea) {
            largestContour = contours[i];
            largestArea = area;
            max_index = i;
        }
    }    
    // 计算轮廓的近似多边形
    std::vector<cv::Point> approx;
    // double epsilon = 0.01 * cv::arcLength(largestContour, true);
    double epsilon = 0.005 * cv::arcLength(largestContour, true);
    cv::approxPolyDP(largestContour, approx, epsilon, true);       
    // cv::Mat map_with_contours = cv::Mat::zeros(map_image.size(), CV_8UC3);   
    // cv::drawContours(map_with_contours, std::vector<std::vector<cv::Point>>{largestContour}, -1, cv::Scalar(0, 255, 0), 2); // Draw largest contour in green
    // cv::drawContours(map_with_contours, std::vector<std::vector<cv::Point>>{approx}, max_index, cv::Scalar(255, 255, 255), cv::FILLED);
    
    cv::Mat map_with_contours = cv::Mat::zeros(map_image.size(), CV_8UC3); // Create a color image
    cv::cvtColor(map_image, map_with_contours, cv::COLOR_GRAY2BGR);
    cv::drawContours(map_with_contours, std::vector<std::vector<cv::Point>>{largestContour}, -1, cv::Scalar(0, 255, 0), 2); // Draw largest contour in green
    cv::drawContours(map_with_contours, std::vector<std::vector<cv::Point>>{approx}, -1, cv::Scalar(255, 0, 0), 2); // Draw approximated polygon in red

    // Convert OpenCV image to ROS message
    sensor_msgs::msg::Image::SharedPtr ros_image = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", map_with_contours).toImageMsg();
    // Publish the image
    pub_image_->publish(*ros_image);
    return ;
  }

  void Explore::visualizeFrontiers(const std::vector<Frontier> &frontiers)
  {
    static size_t prev_marker_count = 0;

    visualization_msgs::msg::MarkerArray markers_msg;

    // recycle m object when adding to marker array
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "map";
    m.header.stamp = this->now();
    m.ns = "frontier";
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.color.a = 1.0;
    m.color.r = 0.0;
    m.color.g = 1.0;
    m.color.b = 0.0;

    std::random_device rd; 
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(
        0, 1); // uniform distribution between 0 and 1

    size_t id = 0;
    // add centroid of wavefronts to marker array
    for (auto &wavefront : frontiers)
    {
      m.color.r = dis(gen);
      m.color.g = dis(gen);
      m.color.b = dis(gen);
      for (auto &pt : wavefront.points)
      {
        m.id = id++;
        m.pose.position.x = pt.x;
        m.pose.position.y = pt.y;
        m.pose.position.z = 0.0;
        markers_msg.markers.push_back(m);        
      }
    }
    //发布质心数据
    for(auto &wavefront : frontiers)
    {
      m.id = id++;
      m.scale.x = 0.3;
      m.scale.y = 0.3;
      m.color.r = 1;
      m.color.g = 0;
      m.color.b = 0;
      m.pose.position.x = wavefront.centroid.x;
      m.pose.position.y = wavefront.centroid.y;
      m.pose.position.z = 0.0;
      markers_msg.markers.push_back(m);  
    }

    //发布中点信息数据
    for(auto &wavefront : frontiers)
    {
      m.id = id++;
      m.scale.x = 0.2;
      m.scale.y = 0.2;
      m.color.r = 0;
      m.color.g = 0;
      m.color.b = 1;
      m.pose.position.x = wavefront.middle.x;
      m.pose.position.y = wavefront.middle.y;
      m.pose.position.z = 0.0;
      markers_msg.markers.push_back(m);  
    }
    size_t curr_marker_count = markers_msg.markers.size();
    // delete prev. markers
    m.action = visualization_msgs::msg::Marker::DELETE;
    for (; id < prev_marker_count; ++id)
    {
      m.id = int(id);
      markers_msg.markers.push_back(m);
    }
    RCLCPP_DEBUG(rclcpp::get_logger("Explore"), "frontiers size:%d", frontiers.size());
    prev_marker_count = curr_marker_count;
    marker_array_publisher_->publish(markers_msg);
  }
 

} // namespace explore_ros2