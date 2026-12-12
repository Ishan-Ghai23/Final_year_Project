#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <ros/console.h>
#include <nav_msgs/Odometry.h>
#include <queue>
#include <tuple>

std::queue<std::tuple<float,float,float>> pose_list;

turtlesim:: Pose current_pose;

int main(int argc,int ** argv){

    ros::init(argc,argv,"robot_talker");//node name set as robot_talker

    ros::Publisher robot_pub = n.advertise<std_msgs::String>("assign1",1000);

    ros::Rate loop_rate(10);//ask about this tmr 


    while(ros::ok())

    {
        

    }



}