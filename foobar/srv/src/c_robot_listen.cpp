#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <ros/console.h>
#include <nav_msgs/Odometry.h>
#include <iostream>
#include <std_msgs/String.h> 
void messageCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("Received message: %s", msg->data.c_str());
}
int main(int argc,char ** argv){

    ros::init(argc,argv,"robot_listener");//node name set as robot_talker
     ros::NodeHandle n;
    ros::Subscriber robot_sub = n.subscribe("assign1", 1000, messageCallback);

    ros::Rate loop_rate(10);//ask about this tmr 


    while(ros::ok())
    {
        
    }



}