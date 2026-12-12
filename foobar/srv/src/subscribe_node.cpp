#include "ros/ros.h"
#include "std_msgs/String.h"

void new_message(const std_msgs::String::ConstPtr &msg)
{
    ROS_INFO("The message has be recived it was %s ",msg->data.c_str());

}
int main(int argc,char **argv)
{
    ros::init(argc,argv,"SubscribeNode");
    
    //we want to create a ros node handle
    ros::NodeHandle nh;
    ros::Subscriber topic_sub =nh.subscribe("tutorial",100,new_message);
    //topic name,the amout of messages we read
    //the fucntion that we will call every time we see a new ,essage is comimg
    ros::spin();


    return 0;
}