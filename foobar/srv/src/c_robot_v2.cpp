#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <turtlesim/Pose.h>  
#include <ros/console.h>
#include <queue>
#include <vector>
#include "std_msgs/String.h"
#include <fstream>

class saved_pose {
public:
    float x;
    float y;
    float theta;
    saved_pose(float x=0.0, float y=0.0, float theta=0.0) {
    this->x = x;     
    this->y = y;
    this->theta = theta;
}


    void print_pose_data()
    {
        std::cout << "X : " << x ;
        std::cout << "Y : " << y ;
        std::cout << " Theta : " << theta;
        std::cout << "\n";
    }
};
std::vector<saved_pose> pose_history;
saved_pose current_pose;
bool shutdown_flag = false;

int counter = 0;
std::string flag_value = "F";
void true_or_false_callback(const std_msgs::String::ConstPtr &msg)
{
    flag_value = msg->data;  // Correct way to assign string data
    ROS_INFO("Received flag: %s", flag_value.c_str());
}

void poseCallback(const turtlesim::Pose::ConstPtr& msg)
{
  
    if (flag_value == "R") 
    {
        current_pose = saved_pose(msg->x, msg->y, msg->theta);

        if (counter % 10 == 0)
        {
            pose_history.emplace_back(current_pose);
        }
        counter++;
    }
   else if(flag_value == "C"){
    
    ROS_INFO("Received 'C'. Setting shutdown flag...");
    shutdown_flag = true;

        

   }
   

    
}

int main(int argc, char **argv)
{
   
    ros::init(argc, argv, "turtlebot_controller");

    ros::NodeHandle n;

    ros::Subscriber sub = n.subscribe("/control_flag", 1000, true_or_false_callback);


    ros::Subscriber sub1 = n.subscribe("/turtle1/pose", 1000, poseCallback);
    

    ros::Rate loop_rate(10);  

    while (ros::ok())
    {
            ros::spinOnce();
            //current_pose.print_pose_data();
            if(shutdown_flag)
            {
                ROS_INFO("Shutting down................");
                
                std::string filename;
                std::cout << "Enter the file name you wnat to save the data too = >";
                std::getline(std::cin,filename);
                std::ofstream outFile; //allows us to write to the file 
                outFile.open(filename);
                if(outFile.fail())
                {
                    std::cout <<"Error openeing file ...." << std::endl;
                    return 1;
                }

                for (auto& element : pose_history) {
                    outFile << "X: " << element.x << " Y: " << element.y << " Theta: " << element.theta << std::endl;
                }
                outFile.close();

                ros::shutdown();


                break;
            }
            loop_rate.sleep();
    }
    
    std::cout << "Pose History:--------------------------------------------------------" << std::endl;

    for(int i =0; i < pose_history.size();i++)
    {
        pose_history[i].print_pose_data();
    }
    


    return 0;
} 