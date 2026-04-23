#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "explore_ros2/explore_server.hpp"

void exploreCommandCallback(const std_msgs::msg::String::SharedPtr msg, std::shared_ptr<explore_ros2::ExploreServer> expore_node) 
{
    const std::string command = msg->data;
    
    if (command == "close") 
    {
        RCLCPP_INFO(rclcpp::get_logger("ExploreCommand"), "Received command: close");
        expore_node->ResetExploration();  // Call CloseExploration method
    } else if (command == "restart") {
        RCLCPP_INFO(rclcpp::get_logger("ExploreCommand"), "Received command: restart");
        expore_node->StartExploration();  // Call RestartExploration method
    } else if(command == "shutdown") {
        RCLCPP_INFO(rclcpp::get_logger("ExploreCommand"), "Received command: shutdown");
        
        expore_node->ResetExploration();  
        expore_node->Deactivate();  
        expore_node->Cleanup();  
        expore_node->Shutdown();        
    } else {
        RCLCPP_WARN(rclcpp::get_logger("ExploreCommand"), "Unknown command: %s", command.c_str());
    }
}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    const std::string parameters_filepath = "/opt/beefast/config/beefast.yaml";

    // Create the exploration service node
    auto expore_node = std::make_shared<explore_ros2::ExploreServer>("explore_ros2");

    // Load parameters
    auto synchronous_client = std::make_shared<rclcpp::SyncParametersClient>(expore_node);
    auto load_future = synchronous_client->load_parameters(parameters_filepath);

    // Configure and activate the node
    expore_node->Configure();
    std::this_thread::sleep_for(std::chrono::seconds(3));  // Ensure the node is fully set up
    expore_node->Activate();

    expore_node->StartExploration();


    // Log the successful parameter load
    RCLCPP_INFO(rclcpp::get_logger("LocationLifecycle"), "Controller server loaded the parameters successfully");

    // Subscribe to the /explore_cmd topic
    auto subscription = expore_node->create_subscription<std_msgs::msg::String>(
        "/explore_cmd", 
        10,  // QoS history depth
        [expore_node](const std_msgs::msg::String::SharedPtr msg) {
            exploreCommandCallback(msg, expore_node);
        });

    // Spin the node so it keeps listening to the topic
    rclcpp::spin(expore_node->get_node_base_interface());

    // Shutdown the ROS client
    rclcpp::shutdown();

    return 0;
}