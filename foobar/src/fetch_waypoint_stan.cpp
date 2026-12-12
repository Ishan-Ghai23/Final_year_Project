#include <ros/ros.h>
#include <geometry_msgs/Twist.h> 
#include <ros/console.h>
#include <queue>
#include <vector>
#include "std_msgs/String.h"
#include <fstream>
#include <nav_msgs/Odometry.h>  // Include nav_msgs/Odometry for /odom topic
#include <tf/transform_datatypes.h>
#include <nav_msgs/Path.h>
#include <cmath>
#include <sensor_msgs/LaserScan.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <iostream>

class get_coord{// this is how we will store the data from the bot
    public: 
        double x;
        double y;
        double yaw;
        

        get_coord(double x = 0.0 , double y = 0.0,double yaw =0.0)
        {
            this->x=x;
            this->y=y;
            this->yaw=yaw;
        }

    void display_coord()
    {
        std::cout << "Current coordinates " << std::endl;
        std::cout << "X -> " << this->x << std::endl;
        std::cout << "Y -> " << this->y << std::endl;

    }
};
double last_x = 0.0;
double last_y = 0.0;
std::vector<get_coord> waypoints;
std::vector<get_coord> lidar_odom;
int count = 0;
bool shutdown_flag = false;
std::string flag_value = "";
bool is_recording = false;

void true_or_false_callback(const std_msgs::String::ConstPtr& msg) {
    flag_value = msg->data;
    std::cout << "Received flag: " << flag_value << std::endl;
    flag_value = msg->data;
    std::cout << "Received flag: " << flag_value << std::endl;

    if (flag_value == "h" || flag_value == "R") {
        is_recording = true;
        ROS_INFO("Recording waypoints...");
    } else if (flag_value == "F") {
        is_recording = false;
        ROS_INFO("Paused recording.");
    } else if (flag_value == "C") {
        is_recording = false;
        shutdown_flag = true;
        ROS_INFO("Stopping and saving waypoints.");
    }
}
double current_x;
double current_y;
double current_theta;
void odomcallback(const nav_msgs::Odometry::ConstPtr& msg)
{
   
    current_x = msg->pose.pose.position.x;
    current_y = msg->pose.pose.position.y;
    geometry_msgs::Quaternion q_msg = msg->pose.pose.orientation;
    tf2::Quaternion q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
    double roll,pitch,yaw;

    tf2::Matrix3x3 mat(q);
    mat.getRPY(roll, pitch, yaw);

    current_theta = yaw;
    if(current_x == 0.0  &&  current_y ==0)
    {
        return;
    }
    double diff_x =  current_x - last_x;
    double diff_y = current_y - last_y;
    double distance = std::sqrt(std::pow(diff_x,2) + std::pow(diff_y,2));
    if(distance > 0.5) {
        
        waypoints.emplace_back(current_x, current_y,current_theta);
        std::cout << "Waypoint added: (" << current_x << ", " << current_y << ", "<< current_theta << ")" << std::endl;
        last_x=current_x;
        last_y=current_y;
    }
   
}


int main(int argc,char **argv)
{
    ros::init(argc, argv, "fetch_waypoints");//node name

    ros::NodeHandle n;
    ros::Subscriber waypoint_sub =  n.subscribe("/odom",1000,odomcallback);
    ros::Subscriber sub = n.subscribe("/flag", 1000, true_or_false_callback);
    ros::Rate loop(10);
    while(ros::ok())
    {
        ros::spinOnce();
        if(shutdown_flag){
             ROS_INFO("Shutting down, writing to file...");
            
                // Get file name from user
                std::string filename;
                std::cout << "Enter the file name you want to save the data to: ";
                std::getline(std::cin, filename);
                std::cout << "Filename entered: " << filename << std::endl;
            
                // Attempt to open the file for writing
                std::ofstream outFile1(filename);
                if (!outFile1.is_open()) {
                    std::cout << "Error opening file!" << std::endl;
                    return 1;
                }
            
                // Log the number of poses to be saved
                ROS_INFO("Saving %lu poses to file...", waypoints.size());
                std::cout << "Waypoints: values being saved" << std::endl;

                for(int i =0; i < waypoints.size();i++)
                {
                    waypoints[i].display_coord();
                }
            
                // Write each pose to the file
                for (const auto& element : waypoints) {
                    outFile1 << "X: " << element.x << " Y: " << element.y << " Yaw: "<<element.yaw << std::endl;
                }
            
                std::cout << "Data written to file." << std::endl;
            
                // Close the file
                outFile1.close();
                ROS_INFO("File1 closed successfully.");
                // Get file name from user
               
            
                ros::shutdown();
                break;
        }

    }
    std::cout << "waypoints :--------------------------------------------------------" << std::endl;

    for(int i =0; i < waypoints.size();i++)
    {
       waypoints[i].display_coord();
    }

    return 0;

}