cmake_minimum_required(VERSION 3.8)
project(irob_trajectory_maker)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -Wextra -Wpedantic -g")

find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(pluginlib REQUIRED)

# iRob packages
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(irob_msgs REQUIRED)

# Check for rViz package and will ignore the front panel if rViz not found
find_package(rviz_common)
if(rviz_common_FOUND)
	message("found rViz package, building the front panel plugin...")
	
	set(CMAKE_AUTOMOC ON)
	qt5_wrap_cpp(MOC_FILES
	  include/irob_trajectory_maker/irob_trajectory_maker_panel.hpp
	)

	add_library(trajectory_panel src/irob_trajectory_maker_panel.cpp ${MOC_FILES})
	target_include_directories(trajectory_panel PUBLIC
	  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	  $<INSTALL_INTERFACE:include>
	)
	ament_target_dependencies(trajectory_panel
	  pluginlib
	  rviz_common
	  irob_msgs
	)
	install(TARGETS trajectory_panel
			EXPORT export_irob_trajectory_maker
			ARCHIVE DESTINATION lib
			LIBRARY DESTINATION lib
			RUNTIME DESTINATION bin
	)
	install(DIRECTORY include/
			DESTINATION include
	)
	install(FILES rviz_common_plugins.xml
			DESTINATION share/${PROJECT_NAME}
	)

	ament_export_include_directories(include)
	ament_export_targets(export_irob_trajectory_maker)
	pluginlib_export_plugin_description_file(rviz_common rviz_common_plugins.xml)

endif()

set(iRob_dependencies
	rclcpp
	rclcpp_components
	geometry_msgs
	tf2
	tf2_ros
	tf2_geometry_msgs
	tf2_sensor_msgs
	nav_msgs
	visualization_msgs
	sensor_msgs
	irob_msgs
	std_msgs
)

add_executable(iRob_trajectory_maker
	src/irob_trajectory_maker.cpp
)

target_link_libraries(
	iRob_trajectory_maker
)

ament_target_dependencies(
	iRob_trajectory_maker
	${iRob_dependencies}
)

install(
 TARGETS iRob_trajectory_maker
 DESTINATION lib/${PROJECT_NAME}
)

# Install python scripts
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
 src/irob_trajectory_maker.py
 DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/icons"
  DESTINATION "share/${PROJECT_NAME}"
)



ament_package()
