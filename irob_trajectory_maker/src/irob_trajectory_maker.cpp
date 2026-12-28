// iRob trajectory maker 
// Coded by Tinlethax

#include <cmath>
#include <string>
#include <iostream>


// ROS2 RCLCPP
#include <rclcpp/rclcpp.hpp>

// tf2 library
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>

// Nav library
#include <nav_msgs/msg/path.hpp>

// Geometry library
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>

// iRob message
#include <irob_msgs/msg/irob_cmd_msg.hpp>

class irob_trajectory_maker : public rclcpp::Node{
    public :
    
    typedef struct{
        double  f64X;
        double  f64Y;
        double  f64Az;
    }tPoseHolonomic;
    
    // Path publisher for preview and control
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr   pubLinearReviewPath, pubSmoothPreviewPath, pubSmoothPath;
    
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr    subPosePoint;
    
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr    subPathPoint;
    
    nav_msgs::msg::Path     poseArray, linearPathMsg, smoothPathMsg;
    
    std::vector<tPoseHolonomic>     tInterpolatedPose, tSmoothedPose;
    
    std::atomic<uint32_t>    u32PoseNumber;
    
    uint32_t u32PathDensity, u32MAWindowSize;
    
    // Communication between this backend node and the RViz frontend
    rclcpp::Publisher<irob_msgs::msg::IrobCmdMsg>::SharedPtr    pubToPanel;
    rclcpp::Subscription<irob_msgs::msg::IrobCmdMsg>::SharedPtr subFromPanel;
    irob_msgs::msg::IrobCmdMsg                                  toPanelMsg;
    
    rclcpp::TimerBase::SharedPtr     timer_;
    
    uint32_t panelReportFsm;
    
    irob_trajectory_maker() : Node("iRob_trajectory_maker"){
        RCLCPP_INFO(
            this->get_logger(),
            "Robot Club Engineering KMITL : Starting iRob Trajectory Maker..."
        );      
        
        declare_parameter("map_frame_id", "map");
        
        declare_parameter("path_density", 40);// default 40 points/meter 
        get_parameter("path_density", u32PathDensity);
        declare_parameter("ma_window_size", 20);// default is 20 samples window size 
        get_parameter("ma_window_size", u32MAWindowSize);
        
        // RViz path preview publisher        
        pubLinearReviewPath = 
            create_publisher<nav_msgs::msg::Path>("interoplated_path", 10);      
        
        pubSmoothPreviewPath =
            create_publisher<nav_msgs::msg::Path>("smooth_path", 10);
        
        linearPathMsg.header.frame_id = "map";
        smoothPathMsg.header.frame_id = "map";
        
        // Smooth path publisher
        pubSmoothPath = 
            create_publisher<nav_msgs::msg::Path>("path", 10);
        

        // Subscribe to RViz 2D pose topic         
        subPosePoint = 
            create_subscription<geometry_msgs::msg::PoseStamped>(
                "/goal_pose",
                10,
                std::bind(
                    &irob_trajectory_maker::irob_poseCallback,
                    this,
                    std::placeholders::_1
                )
            );            
        
        // Subscribe to path planner waypoints 
        subPathPoint = 
            create_subscription<nav_msgs::msg::Path>(
                "poses",
                10,
                std::bind(
                    &irob_trajectory_maker::irob_pathCallback,
                    this,
                    std::placeholders::_1
                )
            );
        
        pubToPanel = create_publisher<irob_msgs::msg::IrobCmdMsg>("/irob_backend_to_panel", 10);
        subFromPanel = 
            create_subscription<irob_msgs::msg::IrobCmdMsg>(
                "/irob_panel_to_backend",
                10,
                std::bind(
                    &irob_trajectory_maker::irob_panelCallback,
                    this,
                    std::placeholders::_1
                )
            );
        
        panelReportFsm = 0;
        
        timer_ = 
            this->create_wall_timer(
                std::chrono::milliseconds(250),
                std::bind(
                    &irob_trajectory_maker::irob_panelTimer,
                    this
                )                
            );
        
    }
    
    void irob_poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr posePointMsg){
        RCLCPP_INFO(
            this->get_logger(),
            "Received A Sigle Pose Point"
        );
        
        u32PoseNumber++;
        
        // Push the pose point into internal buffer
        poseArray.poses.push_back(*posePointMsg);
        irob_generateInterpolatedPath();
    }
    
    void irob_pathCallback(const nav_msgs::msg::Path::SharedPtr pathPointMsg){
        if(pathPointMsg->poses.size() < 2){
            RCLCPP_ERROR(
                this->get_logger(),
                "Error : Received waypoint less than two points!"
            );
            return;
        }
        
        RCLCPP_INFO(
            this->get_logger(),
            "Received %ld waypoints",
            pathPointMsg->poses.size()
        );
        
        // Copy poses to internal buffer
        poseArray.poses = pathPointMsg->poses;
        
        
    }
    
    void irob_panelCallback(const irob_msgs::msg::IrobCmdMsg::SharedPtr panelMsg){
        std::string panelCommand, panelData;
        
        RCLCPP_DEBUG(
            this->get_logger(),
            "Received command from panel"
        );
        
        if(panelMsg->irobcmd.find(",") != std::string::npos){
            panelCommand = panelMsg->irobcmd.substr(0, panelMsg->irobcmd.find(","));
            panelData = panelMsg->irobcmd.substr(panelMsg->irobcmd.find(",")+1);
        }else{
            panelCommand = panelMsg->irobcmd;
        }
        
        // Parse command 
        if(panelCommand == "undo"){
            // Undo opeartion
            if(poseArray.poses.size() > 0){
                RCLCPP_INFO(
                    this->get_logger(),
                    "Undoing last pose point"
                );
                u32PoseNumber--;
                poseArray.poses.pop_back();
                irob_generateInterpolatedPath();//Update the path
            }
            
            
        }else if(panelCommand == "pub"){
            // Smooth path publish operation
            if(smoothPathMsg.poses.size() < 2)
                return; 
                
            RCLCPP_INFO(
                this->get_logger(),
                "Publishing smooth Path..."
            );
            
            pubSmoothPath->publish(smoothPathMsg);
            
        }else if(panelCommand == "clr"){
            // Clear all pose operation
            RCLCPP_INFO(
                this->get_logger(),
                "Clear current Path..."
            );
            linearPathMsg.poses.clear();
            smoothPathMsg.poses.clear();
            
        }else if(panelCommand == "save"){
            // Save pose operation
            
        }else if(panelCommand == "open"){
            // Open pose operation
            
        }else{
            RCLCPP_ERROR(
                this->get_logger(),
                "Unknown command!"
            );
        }
        
    }
    
    void irob_panelTimer(){
        switch(panelReportFsm){
            case 0:
            {
                toPanelMsg.irobcmd = "pose," + std::to_string(poseArray.poses.size());
                panelReportFsm = 1;
            }
            break;
            
            case 1:
            {
                toPanelMsg.irobcmd = "pnts," + std::to_string(poseArray.poses.size());
                panelReportFsm = 2;
            }
            break;
            
            case 2:
            {
                toPanelMsg.irobcmd = "ping,0000";
                panelReportFsm = 0;
            }
            break;
            
        }
        
        pubToPanel->publish(toPanelMsg);
        pubLinearReviewPath->publish(linearPathMsg);
        pubSmoothPreviewPath->publish(smoothPathMsg);
    }
    
    double irob_quatToYaw(geometry_msgs::msg::Quaternion quatMsg){
        tf2::Quaternion tfQuat;
        tf2::convert(quatMsg, tfQuat);
        return tf2::getYaw(tfQuat);
    }
    
    geometry_msgs::msg::Quaternion irob_yawToQuat(double yaw){
        tf2::Quaternion tfQuat;
        geometry_msgs::msg::Quaternion quatMsg;
        tfQuat.setRPY(0.0, 0.0, yaw);    
        tf2::convert(tfQuat, quatMsg);
        return quatMsg;    
    }
    
    double irob_eucledeanDistance(
        geometry_msgs::msg::Pose    poseBegin,
        geometry_msgs::msg::Pose    poseEnd
        ){
        
        return std::hypot(
            poseEnd.position.x - poseBegin.position.x,
            poseEnd.position.y - poseBegin.position.y
        );
    }
    
    void irob_pointInterpolator(
        geometry_msgs::msg::Pose    poseBegin,
        geometry_msgs::msg::Pose    poseEnd,
        uint32_t point_density,
        bool include_first_pose){
        
        tf2::Quaternion quatToRPY;
        
        double distance = irob_eucledeanDistance(poseBegin, poseEnd);
        
        uint32_t point_count = std::round(distance * point_density);
        
        if(point_count < 2){
            RCLCPP_ERROR(
                this->get_logger(),
                "Can't interpolate if less than two points !"
            );
        }
        
        double spacingX = (poseEnd.position.x - poseBegin.position.x) / point_count;
        double spacingY = (poseEnd.position.y - poseBegin.position.y) / point_count;
        
        double diffAx = irob_quatToYaw(poseEnd.orientation) -
                irob_quatToYaw(poseBegin.orientation);
                
        // Perform angle wrapping
        if(abs(diffAx) > 3.141593){
            if(diffAx < 0.0)
				diffAx += 6.283185;
			else
				diffAx -= 6.283185;
        } 
        
        double spacingAz = diffAx / point_count;
            
        double new_x = poseBegin.position.x;
        double new_y = poseBegin.position.y;
        double new_az = irob_quatToYaw(poseBegin.orientation);
        
        if(include_first_pose){
            tInterpolatedPose.push_back(
                {new_x, new_y, new_az}
            );
        }
        
        for(uint32_t i = 0; i < point_count - 1; i++){
            new_x += spacingX;
            new_y += spacingY;
            new_az += spacingAz; 
            
            // Perform angle un-wrapping
            if(new_az < 0.0){
                new_az += 6.283185;
            }else if(new_az > 6.283185){
                new_az -= 6.283185;
            }

            tInterpolatedPose.push_back(
                {new_x, new_y, new_az}
            );
        }
        
        new_x = poseEnd.position.x;
        new_y = poseEnd.position.y;
        new_az = irob_quatToYaw(poseEnd.orientation);
        
        tInterpolatedPose.push_back(
            {new_x, new_y, new_az}
        );
    }    
        
    void irob_pathSmoother(uint32_t ma_samples){
        uint32_t u32DataPts, u32NData, u32Npoints;
        int32_t n;
        u32DataPts = tInterpolatedPose.size();
        
        if((u32DataPts >> 1) < ma_samples){
            // scale ma_sample down on small data points
            ma_samples = u32DataPts >> 1;
        }
        
        tSmoothedPose.resize(u32DataPts);
        
        // Forward filter
        for(n = 0; n < u32DataPts; n++){
            // Dynamically widening and narrowing the sample window 
            if((n+ma_samples) > (u32DataPts - 1)){// n-4, n-3, n-2, n-1, n
                u32NData = u32DataPts - n;
            }else if(n < ma_samples){ // 0, 1, 2, 3, 4...
                u32NData = n + 1;
            } 
            
            for(u32Npoints = 0; u32Npoints < u32NData; u32Npoints++){
                    tSmoothedPose[n].f64X += tInterpolatedPose[n+u32Npoints].f64X;
                    tSmoothedPose[n].f64Y += tInterpolatedPose[n+u32Npoints].f64Y;
                }    

            tSmoothedPose[n].f64X = tSmoothedPose[n].f64X / ((double)u32NData);
            tSmoothedPose[n].f64Y = tSmoothedPose[n].f64Y / ((double)u32NData);
            tSmoothedPose[n].f64Az = tInterpolatedPose[n].f64Az; 
        }
        
        // Backward filter
        n = u32DataPts - 1;
        do{
            // Dynamically widening and narrowing the sample window 
            if((n+ma_samples) > (u32DataPts - 1)){// n-4, n-3, n-2, n-1, n
                u32NData = u32DataPts - n;
            }else if(n < ma_samples){ // 0, 1, 2, 3, 4...
                u32NData = n + 1;
            } 
            
            for(u32Npoints = 0; u32Npoints < u32NData; u32Npoints++){
                tSmoothedPose[n].f64X += tSmoothedPose[n-u32Npoints].f64X;
                tSmoothedPose[n].f64Y += tSmoothedPose[n-u32Npoints].f64Y;
            }    

            // u32NData + 1 because we have to count the data added during the forward filter
            tSmoothedPose[n].f64X = tSmoothedPose[n].f64X / ((double)u32NData + 1);
            tSmoothedPose[n].f64Y = tSmoothedPose[n].f64Y / ((double)u32NData + 1);
            //tSmoothedPose[n].f64Az = tInterpolatedPose[n].f64Az; 
            
            n--;
        }while(n>-1);

        
    }    
        
    void irob_generateInterpolatedPath(){
        geometry_msgs::msg::PoseStamped     tempPose;
        tempPose.header.frame_id = "map";
        tempPose.header.stamp = this->get_clock()->now();
        
        // Clear the internal buffer before re-run
        tInterpolatedPose.clear();
        linearPathMsg.poses.clear();
        smoothPathMsg.poses.clear();
        tSmoothedPose.clear();
        
        if(poseArray.poses.size() < 2){
            pubLinearReviewPath->publish(linearPathMsg);
            return;
        }
        // Interpolate poses
        for(size_t i = 0; i < (poseArray.poses.size() - 1); i++){
            irob_pointInterpolator(
                poseArray.poses[i].pose,
                poseArray.poses[i+1].pose,
                u32PathDensity,
                (i == 0) ? true : false // Include first pose only once
            );
        }
        // Copy pose to msg
        for(size_t j = 0; j < tInterpolatedPose.size(); j++){
            tempPose.pose.position.x = tInterpolatedPose[j].f64X;
            tempPose.pose.position.y = tInterpolatedPose[j].f64Y;
            tempPose.pose.orientation = 
                irob_yawToQuat(tInterpolatedPose[j].f64Az);
        
            linearPathMsg.poses.push_back(tempPose);
        }
        
        RCLCPP_INFO(
            this->get_logger(),
            "Interpolated Path has %ld points",
            linearPathMsg.poses.size()
        );
        
        //pubLinearReviewPath->publish(linearPathMsg);
        
        irob_generateSmoothPath();
        
    }
    
    void irob_generateSmoothPath(){
        geometry_msgs::msg::PoseStamped     tempPose;
        tempPose.header.frame_id = "map";
        tempPose.header.stamp = this->get_clock()->now();
        
        // Run the path smoother
        irob_pathSmoother(u32MAWindowSize);
        
        for(size_t j = 0; j < tSmoothedPose.size(); j++){
            tempPose.pose.position.x = tSmoothedPose[j].f64X;
            tempPose.pose.position.y = tSmoothedPose[j].f64Y;
            tempPose.pose.orientation = 
                irob_yawToQuat(tSmoothedPose[j].f64Az);
        
            smoothPathMsg.poses.push_back(tempPose);
        }
        
        RCLCPP_INFO(
            this->get_logger(),
            "Smothed Path has %ld points",
            smoothPathMsg.poses.size()
        );
        
        
    }    
        
};


int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    auto irobMaker {std::make_shared<irob_trajectory_maker>()};
    rclcpp::spin(irobMaker);
    rclcpp::shutdown();
}
