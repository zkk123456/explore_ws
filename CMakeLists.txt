cmake_minimum_required(VERSION 3.5)
project(explore_ros2)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(beefast_utils REQUIRED)
find_package(beefast_interfaces REQUIRED)
find_package(cartographer_ros_msgs REQUIRED)

#build map 
find_package(rclcpp_lifecycle REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(Boost REQUIRED COMPONENTS system iostreams)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

#边界多边形拟合
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

set(dependencies
  rclcpp
  nav2_costmap_2d
  nav_msgs
  map_msgs
  beefast_interfaces
  geometry_msgs
  visualization_msgs
  nav2_util
  beefast_utils
  rclcpp_lifecycle 
  pcl_conversions
  cartographer_ros_msgs
  #边界多边形拟合
  sensor_msgs 
  cv_bridge
  tf2
  tf2_ros
)

# library
set(library_name ${PROJECT_NAME}_core)
add_library(${library_name} SHARED
  src/explore_server.cpp
  src/explorer.cpp
  src/utils.cpp
  src/costmap.cpp
  src/frontier_search.cpp
)
ament_target_dependencies(${library_name} ${dependencies})

target_link_libraries(${library_name} 
	${PCL_LIBRARIES} 
)

# exec
add_executable(explorer 
  src/main.cpp
)
ament_target_dependencies(explorer ${dependencies})
target_include_directories(explorer  SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(explorer
  ${library_name}

)



target_link_libraries(explorer
  ${library_name}
)

# 安装可执行文件
install(TARGETS explorer
  DESTINATION lib/${PROJECT_NAME})
# install the necessary files directory

# 安装库
install(TARGETS ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include/
)

ament_export_include_directories(include)
ament_export_libraries(${library_name})
ament_export_dependencies(${dependencies})
ament_package()
