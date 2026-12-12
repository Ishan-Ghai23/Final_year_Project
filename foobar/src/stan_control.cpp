/*
Author: Ishan Ghai

This ROS node performs waypoint-based navigation using a Stanley controller.

It subscribes to odometry for robot position:
/odom -> Gazebo simulation
/state_estimate -> Real rover (Kalman filter output)

It publishes to:
/cmd_vel-> Real rover velocity commands
/key_input (optional) -> Gazebo keyboard/simulation control

It also publishes:
/waypoint -> Full path for RViz visualization

Functionality:
Loads waypoints (x, y, theta in global/odom frame) from a text file
Follows waypoints using Stanley path tracking control
Displays full planned path in RViz for debugging
Works in both Gazebo and real hardware by switching topics

Note: Only tuning parameter is gain_k, which controls steering aggressiveness
*/

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose.h>  
#include <nav_msgs/Path.h>
#include <ros/console.h>
#include <vector>
#include <Eigen/Dense>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h> // For converting to RPY
#include <geometry_msgs/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <fstream>
#include <nav_msgs/Path.h>
#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
class waypoint_data{// this is how we will store the data from the bot
    public: 
        double waypoint_x;
        double waypoint_y;
        double waypoint_theta;
       

        waypoint_data(double waypoint_x =0.0,double waypoint_y=0.0,double waypoint_theta=0.0)
        {
            this->waypoint_x=waypoint_x;
            this->waypoint_y=waypoint_y;
            this->waypoint_theta=waypoint_theta;
        }

    void display_coord()
    {
        std::cout << "Current coordinates " << std::endl;
        std::cout << "X -> " << this->waypoint_x << std::endl;
        std::cout << "Y -> " << this->waypoint_y << std::endl;
        std::cout << "Theta -> " << this->waypoint_theta << std::endl;


    }
   
};


std::vector<waypoint_data> waypoint_list;

void make_path(std::vector<waypoint_data> waypoint, ros::Publisher& robot_path){// creates the path the pot should follow 
    geometry_msgs::PoseStamped stamped_pose;
    nav_msgs::Path path_msg;

    path_msg.header.stamp = ros::Time::now();
    path_msg.header.frame_id = "odom";  // <--- Set to odom

    for (int i = 0; i < waypoint.size(); i++) {
        stamped_pose.header.stamp = ros::Time::now();
        stamped_pose.header.frame_id = "odom";  
        stamped_pose.pose.position.x = waypoint[i].waypoint_x;
        stamped_pose.pose.position.y = waypoint[i].waypoint_y;
        // stamped_pose.pose.orientation.x = 0.0;
        // stamped_pose.pose.orientation.y = 0.0;
        // stamped_pose.pose.orientation.z = 0.0;
        // stamped_pose.pose.orientation.w = 1.0;


        path_msg.poses.push_back(stamped_pose);
    }

    robot_path.publish(path_msg);
}

double current_x=0.0;
double current_y=0.0;
double current_theta=0.0;

void getodomcallback(const nav_msgs::Odometry::ConstPtr &msg)
{
            current_x = msg->pose.pose.position.x;
            current_y = msg->pose.pose.position.y;
            double current_yaw = tf::getYaw(msg->pose.pose.orientation);
            current_theta = current_yaw;
           

}

int main(int argc,char ** argv)
{
    ros::init(argc,argv,"stan");
    ros::NodeHandle nh;
    //Uncomment /odom Subscriber if you want to use this on Gazebo
    //ros::Subscriber robot_local_frame = nh.subscribe("/odom",10,getodomcallback);
    ros::Subscriber robot_local_frame = nh.subscribe("/state_estimate",10,getodomcallback); // For the real rover
    ros::Publisher robot_path = nh.advertise<nav_msgs::Path>("/waypoint",10);
    //ros::Publisher car_pub =nh.advertise<geometry_msgs::Twist>("/key_input",10);
    ros::Publisher car_pub =nh.advertise<geometry_msgs::Twist>("/cmd_vel",10); // For the real rover
  
     std::string filename;

    std::cout << "Enter the file name you want to get the data from => ";
    std::getline(std::cin, filename);

    std::ifstream readFile(filename);
    if (readFile.fail()) {
        std::cout << "Error opening file ...." << std::endl;
        return 1;
    } else {
        std::cout << "File opened successfully" << std::endl;
    }

    std::string line;
    int line_number = 0;


    while (std::getline(readFile, line)) {
        line_number++;
        std::stringstream ss(line);
        std::string temp;
        double x_val, y_val,theta;

        ss >> temp >> x_val >> temp >> y_val >> temp >> theta;

        if (ss.fail()) {
            std::cout << "Failed to parse line " << line_number << ": " << line << std::endl;
            continue;
        }

       waypoint_list.emplace_back(x_val,y_val,theta);

    }
      for (int i = 0; i < waypoint_list.size(); i++) {
        waypoint_list[i].display_coord();
       
    }

    readFile.close();
    

    ros::Rate loop(10);
    int current_waypoint_index = 0;
    ros::Time last_time = ros::Time::now();
    double cross_track = 0.0;
    double heading_error =0.0;
    double steering_angle = 0.0;
    //int slide_window = 5;
    double linear_vel = 0.4;
    double gain_k =2.5;
    double path_x =0.0;
    double path_y=0.0;
    double path_theta=0.0;
    double path_diff_x =0.0;
    double path_diff_y =0.0;
    double stanley_law = 0.0;
    double dx=0.0;
    double dy =0.0;
    double distance = 0.0;
    double angular_vel =0.0;
    double wheelbase = 0.3;
    int current_index = 0;


    
    while(ros::ok())
    {

        ros::spinOnce();
        ros::Time current_time = ros::Time::now();
        ros::Duration  delta_time = current_time - last_time;
        float dt =  delta_time.toSec();
        last_time = current_time;
        double threshold = 0.5;
        int best_index = current_index;
        double min_dist = std::numeric_limits<double>::max();
        make_path(waypoint_list,robot_path);
        for (int i = current_index; i < waypoint_list.size(); i++) {
                dx=current_x - waypoint_list[i].waypoint_x;
                dy=current_y - waypoint_list[i].waypoint_y;
                distance=std::sqrt(std::pow(dx,2) + std::pow(dy,2));
                if(distance<min_dist)
                {
                    min_dist=distance; 
                    best_index=i;
                }


        }
        
        path_x=waypoint_list[best_index].waypoint_x;
        path_y=waypoint_list[best_index].waypoint_y;
        path_theta=waypoint_list[best_index].waypoint_theta;
        path_diff_x = current_x - path_x;
        path_diff_y = current_y - path_y;
        cross_track = (path_diff_x * sin(path_theta) - path_diff_y * cos(path_theta)); // this calculates the perpinduclar distacne from the bot to the closest waypoit

        heading_error=path_theta - current_theta; //  calculate the difference between the path yaw and the bot current yaw 
        //this allows the bot to face the direction we want it to be 

        while (heading_error > M_PI)  heading_error -= 2 * M_PI;
        while (heading_error < -M_PI) heading_error += 2 * M_PI;

        
        // Stanley control 
        const double epsilon = 1e-5;
        stanley_law = heading_error + std::atan2(gain_k * cross_track, linear_vel+epsilon);//steering angle added epsilon to avoid dividing by zero 
        double stan_max=1.2; // avoid the bot from jumping jsut in case for saftey 
        if (stanley_law > stan_max)
            stanley_law = stan_max;
        else if (stanley_law < -stan_max)
            stanley_law = -stan_max;

        angular_vel = (linear_vel / wheelbase) * std::tan(stanley_law);// convert this inot a angualr velocity soo it can be used in twist
        if (min_dist < threshold) {  
            current_index = best_index + 1;
        } else {
            current_index = best_index;
        }

       
        ROS_INFO("Point 1 : %lf, Point 2 : %lf",path_x,path_y);
        ROS_INFO("Current Pos: (%.2f, %.2f), Target Pos: (%.2f, %.2f)", current_x, current_y, path_x, path_y);
        ROS_INFO("Angular Vel: %.2f rad/s",angular_vel);

        ROS_INFO("Index: %d, CT error: %.3f, Heading error: %.3f, Stanley angle: %.3f", best_index, cross_track, heading_error, stanley_law);
        ROS_WARN("Cross track error: %.2f | dx: %.2f dy: %.2f | theta: %.2f deg", cross_track, path_diff_x, path_diff_y, path_theta * 180.0 / M_PI);


        if (current_index >= waypoint_list.size()) {
            ROS_INFO("Reached end of path.");
            geometry_msgs::Twist msg;
            msg.linear.x=0.0;
            msg.angular.z = 0.0;
            car_pub.publish(msg); // stop the bot once its reaches the end 
            break;
        }

        
        geometry_msgs::Twist msg;
        msg.linear.x=linear_vel;
        msg.linear.y = std::max(-0.3, std::min(0.3, msg.linear.y));//prob wont chnage since we are using a wheel robot
        msg.angular.z = angular_vel;
        car_pub.publish(msg);
        

        loop.sleep();


    }



}