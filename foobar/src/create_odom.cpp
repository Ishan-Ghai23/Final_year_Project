/*
Encoder-based Odometry Node

Author: Ishan Ghai

This ROS node calculates the robot odometry using wheel encoder feedback and publishes the estimated pose as a nav_msgs/Odometry message.

Subscribed topics:
/left_encoder  -> Left wheel encoder counts
/right_encoder -> Right wheel encoder counts

Published topics:
/raw_odom -> Estimated robot odometry

Functionality:
Converts encoder counts into wheel travel distance
Uses differential drive kinematics to estimate position (x, y, theta)
Outputs velocity (v, w) and to the Kalman Filter (kf4)

In real hardware, both wheels do not behave identically even
when given the same command due to:
1. Motor manufacturing differences
2. Unequal friction and mechanical resistance
3. Slight differences in wheel diameter
4. Encoder and gearbox inconsistencies

As a result, one wheel (In this case the right wheel) may consistently
travel slightly farther than the other for the same number of encoder counts.
To correct this systematic bias, scaling factors are introduced:
K_LEFT  = correction factor for left wheel distance
K_RIGHT = correction factor for right wheel distance

These values are experimentally tuned so that:
    distance_left = distance_right (when robot moves straight)
This calibration improve the Straight line motion accuracy Odometry stability and helps with Long-term drift reduction

Without these correction factors, the robot would incorrectly estimate its heading and drift even during straight motion.
*/

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose.h>  
#include <ros/console.h>
#include <vector>
#include <Eigen/Dense>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include "std_msgs/String.h"
#include <std_msgs/Float32.h>
#include <std_msgs/Int32.h>
#include <sensor_msgs/Imu.h> 
#include <string>
#include <unordered_map>

volatile long pos_L = 0;
volatile long pos_R = 0;
double x = 0.0;
double y = 0.0;
double theta = 0.0;
const double COUNTS_PER_WHEEL_REV = 11.0 * 56.0;// Encoder resolution  gearbox ratio × encoder CPR
// Used to convert raw encoder ticks into wheel revolutions

const float wheel_circumference = 20.1;// Physical wheel circumference measured in cm
const float pi = 3.14159265359;
const float L = 34.0; // physically measured wheelbase
const double K_LEFT  =  1.0;  // correction for left wheel
const double K_RIGHT = 0.992; // correction for the right wheel

double prev_x = 0.0; // 
double prev_y = 0.0;

void left_encoder_callback(const std_msgs::Int32::ConstPtr& msg) {
    pos_L = msg->data;
}

void right_encoder_callback(const std_msgs::Int32::ConstPtr& msg) {
    pos_R = (msg->data);
}

long prev_pos_L = 0;
long prev_pos_R = 0;
long delta_pos_L = 0;
long delta_pos_R = 0;

int main(int argc, char **argv){
    ros::init(argc, argv, "create_odom");
    ros::NodeHandle nh;
    ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("/raw_odom", 10);
    ros::Subscriber left_encoder  = nh.subscribe("/left_encoder",  10, left_encoder_callback);
    ros::Subscriber right_encoder = nh.subscribe("/right_encoder", 10, right_encoder_callback);
    ros::Rate loop(30);
    ros::Time last_time = ros::Time::now();

    while(ros::ok()){
        ros::spinOnce();
        ros::Time current_time = ros::Time::now();
        ros::Duration delta_time = current_time - last_time;
        float dt = delta_time.toSec();
        last_time = current_time;

        delta_pos_L = pos_L - prev_pos_L;
        delta_pos_R = pos_R - prev_pos_R;

        //ROS_INFO("pos_L: %ld, pos_R: %ld", pos_L, pos_R);
        //ROS_INFO("delta_L: %ld, delta_R: %ld, dt: %f", delta_pos_L, delta_pos_R, dt);

        double NL = delta_pos_L / COUNTS_PER_WHEEL_REV;
        double NR = delta_pos_R / COUNTS_PER_WHEEL_REV;

        double distance_left  = NL * wheel_circumference * K_LEFT;
        double distance_right = NR * wheel_circumference * K_RIGHT; 

        double average_distance = (distance_left + distance_right) / 2.0;
        double delta_theta = (distance_right - distance_left) / L;
        double mid_theta = theta + delta_theta / 2.0; // Update the current Theta (Facing Direction)

        x += average_distance * cos(mid_theta);// Update the current X axis pose
        y += average_distance * sin(mid_theta);// Update the current Y axis pose

        double v = (average_distance / 100.0) / dt;
        double w = delta_theta / dt;

        ROS_INFO("avg_dist: %f, v: %f, w: %f", average_distance, v, w);

        theta += delta_theta;
        if(theta >  pi) theta -= (2 * pi);
        if(theta < -pi) theta += (2 * pi);

        prev_pos_L = pos_L;
        prev_pos_R = pos_R;
        prev_x = x;
        prev_y = y;

        nav_msgs::Odometry odom;
        odom.header.stamp    = current_time;
        odom.header.frame_id = "odom";
        odom.child_frame_id  = "base_link";

        odom.pose.pose.position.x = x / 100.0;
        odom.pose.pose.position.y = y / 100.0;
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation = tf::createQuaternionMsgFromYaw(theta);

        odom.twist.twist.linear.x  = v;
        odom.twist.twist.linear.y  = 0.0;
        odom.twist.twist.linear.z  = 0.0;
        odom.twist.twist.angular.x = 0.0;
        odom.twist.twist.angular.y = 0.0;
        odom.twist.twist.angular.z = w;

        odom_pub.publish(odom);
        loop.sleep();
    }
}