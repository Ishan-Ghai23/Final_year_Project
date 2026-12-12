#include "ros/ros.h"
#include "std_msgs/String.h"


int main(int argc,char **argv)
{
    ros::init(argc,argv,"PublisherNode");
    
    //we want to create a ros node handle
    ros::NodeHandle nh;

    //create the publsisher

    ros::Publisher topic_pub = nh.advertise<std_msgs::String>("tutorial", 1000);

    // we define the queue size that mentions how many messages can we hold ebfore we throw them out
    ros::Rate loop_rate(1); // specifes how often we are going to publish our message

    //allows up to loop and publiuhs our messages 
    while(ros::ok)//will keep going as long as the node is active
    {
        std_msgs::String msg;
        msg.data = "Hello WOlrd";

        //take the publisher
        topic_pub.publish(msg);//publishes the message to the topic tutorial
        
        ros::spinOnce();
        //checks for any call backs 
        loop_rate.sleep();

    }
    return 0;
}