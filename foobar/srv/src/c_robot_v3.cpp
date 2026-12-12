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
std::vector<saved_pose> playback;
saved_pose current_pose;
bool shutdown_flag = false;

int counter = 0;
std::string flag_value = "F";



int main(int argc, char **argv)
{
   
    ros::init(argc, argv, "turtlebot_playback");

    ros::NodeHandle n;

 


    ros::Publisher topic_pub = n.advertise<geometry_msgs::Twist>("/turtle1/cmd_vel", 1000);
    

    ros::Rate loop_rate(10);  

    while (ros::ok())
    {
            ros::spinOnce();
            //current_pose.print_pose_data();
          
               
                std::string filename;
                std::cout << "Enter the file name you wnat to get the data from = >";
                std::getline(std::cin,filename);
                std::ifstream readFile; //This allows us to accessa dnread the contents of this 
                readFile.open(filename);//allows us to open a file 
                if(readFile.fail())
                {
                    std::cout <<"Error opening file ...." << std::endl;
                    return 1;//its a signal to the shell that something has gone wrong

                }
                else{
                    std::cout << "File opened successfully!" << std::endl;
                }

                std::string line;
               
                       
                int line_number = 0;
                while (std::getline(readFile, line)) {
                    line_number++;
                    std::cout << "Reading line " << line_number << ": " << line << std::endl;

                    std::stringstream ss(line);
                    float x, y, theta;
                    std::string label; // For "X:", "Y:", "Theta:" labels

                    ss >> label >> x >> label >> y >> label >> theta;

                    if (ss.fail()) {
                        std::cout << "Failed to parse line " << line_number << ": " << line << std::endl;
                        continue;
                    }

                    std::cout << "Parsed: x=" << x << ", y=" << y << ", theta=" << theta << std::endl;
                    playback.emplace_back(x, y, theta);
                }

                readFile.close();



    


                

                
                std::cout << "\nData read and stored in playback:\n";
                for ( auto pose : playback) {
                        pose.print_pose_data();
                }

            geometry_msgs::Twist twist_msg;
            for (const auto& pose : playback) {
                static float prev_theta = 0.0;
                
                twist_msg.linear.x = 1.0;  // Fixed forward speed
                twist_msg.angular.z = (pose.theta - prev_theta) * 2.0; // Faster rotation
                prev_theta = pose.theta;
            
                topic_pub.publish(twist_msg);  // Ensure message is published
                ros::Duration(0.1).sleep();    // Shorter delay for smoother movement
            }
            
            loop_rate.sleep();
    }
    
   


    return 0;
} 