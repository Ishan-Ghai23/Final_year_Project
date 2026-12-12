 /*
Pure Pursuit Path Tracking (Gazebo Only)
Author: Ishan Ghai

This ROS node performs waypoint-based navigation using the Pure Pursuit algorithm.

It subscribes to:
- /odom -> Robot position and orientation (Gazebo simulation)

It publishes to:
/key_input -> Velocity commands for the simulated robot
/waypoint  -> Full path visualization in RViz

Functionality:
Loads waypoints (x, y) in global/odom frame from a text file
Tracks path using Pure Pursuit control
Uses a dynamic lookahead distance for smoother tracking
Uses PID control for speed based on distance error
Designed only for Gazebo simulation (not real hardware)
*/
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include <vector>
#include <fstream>
#include <cmath>
class waypoint_data{// this is how we will store the data from the bot
    public: 
        float waypoint_x;
        float waypoint_y;
       

        waypoint_data(float waypoint_x =0.0,float waypoint_y=0.0)
        {
            // this->car_sub = nh.subscribe("/odom",10, getodomcallback);
            // this->car_path = nh.advertise<nav_msgs::Path>("/car_path",10);
            // Constructor to initialize waypoint coordinates
            this->waypoint_x=waypoint_x;
            this->waypoint_y=waypoint_y;
        }

    void display_coord()
    {
        // Print the waypoint coordinates to the console for debugging
        std::cout << "Current coordinates " << std::endl;
        std::cout << "X -> " << this->waypoint_x << std::endl;
        std::cout << "Y -> " << this->waypoint_y << std::endl;

    }
   
};

std::vector<waypoint_data> waypoint_list;

void make_path(std::vector<waypoint_data> waypoint, ros::Publisher& robot_path){
    // Create a nav_msgs::Path message to visualize the waypoints in RViz
    geometry_msgs::PoseStamped stamped_pose;
    nav_msgs::Path path_msg;

    path_msg.header.stamp = ros::Time::now();
    path_msg.header.frame_id = "odom";  // <--- Set to odom

    for (int i = 0; i < waypoint.size(); i++) {
        // Fill each PoseStamped in the path with waypoint coordinates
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

    robot_path.publish(path_msg);// Publish the full path to RViz
}

float current_x=0.0;
float current_y=0.0;
double global_yaw = 0.0;
std::vector<waypoint_data> current_pose;
void getodomcallback(const nav_msgs::Odometry::ConstPtr &msg)
{           
            // Update robot’s current global position from odometry
            current_x = msg->pose.pose.position.x;
            current_y = msg->pose.pose.position.y;
            double current_yaw = tf::getYaw(msg->pose.pose.orientation);
            global_yaw=current_yaw;
            current_pose.emplace_back(current_x,current_y);

}

int findtarget(const std::vector<waypoint_data>& waypoint_list,
               int& target_index,
               float &dx,
               float &dy,
               float& way_x,
               float& way_y,
               float& distance_error,
               float& angular_vel,
               float& inverse_radius,
               float &L,
               float global_yaw,
               float current_x,
               float current_y,
               float small_value,
               float large_value,
               float linear_vel,
               float inverse_threshold){
        // Loop through all waypoints to find a target point ahead of the robot
        for(int current_waypoint_index=0;current_waypoint_index < waypoint_list.size();current_waypoint_index++)
        {
            // Calculate the difference between the waypoint and robot position
            dx = waypoint_list[current_waypoint_index].waypoint_x - current_x;
            dy =  waypoint_list[current_waypoint_index].waypoint_y - current_y;
            // Transform waypoint coordinates into robot frame
            float x_local = cos(global_yaw) * dx + sin(global_yaw) * dy;
            float y_local = -sin(global_yaw) * dx + cos(global_yaw) * dy;
            // Euclidean distance to this waypoint
            distance_error = std::sqrt(std::pow(dx,2)+std::pow(dy,2));

             // Check if the waypoint is beyond the lookahead distance and in front of the robot
            if(distance_error > L && x_local >0.0)
            {
                way_x=waypoint_list[current_waypoint_index].waypoint_x;
                way_y=waypoint_list[current_waypoint_index].waypoint_y;
                target_index = current_waypoint_index;
                ROS_INFO("Waypoint x y , %f, %f",way_x,way_y);// for debugging
                 // Compute curvature (inverse radius) for Pure Pursuit
                inverse_radius = 2 * y_local / std::pow(L, 2);
                // Adjust lookahead dynamically based on curvature
                if(inverse_radius>inverse_threshold)
                {
                    L=small_value;
                }
                else{
                    L=large_value;
                }

                // Limit maximum curvature for safety
                if (std::abs(inverse_radius) > 10.0)
                {
                inverse_radius = 10.0 * (inverse_radius > 0 ? 1 : -1);
                }
                
                angular_vel = linear_vel * inverse_radius;
                return target_index;

            }
        }
        return -1;
    }



int main(int argc,char ** argv)
{
    ros::init(argc,argv,"pure_node3");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~"); 
    ros::Subscriber robot_local_frame = nh.subscribe("/odom",10,getodomcallback);
    ros::Publisher robot_path = nh.advertise<nav_msgs::Path>("/waypoint",10);
    ros::Publisher car_pub =nh.advertise<geometry_msgs::Twist>("/key_input",10);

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
        float x_val, y_val;

        ss >> temp >> x_val >> temp >> y_val;

        if (ss.fail()) {
            std::cout << "Failed to parse line " << line_number << ": " << line << std::endl;
            continue;
        }

       waypoint_list.emplace_back(x_val,y_val);

    }
      for (int i = 0; i < waypoint_list.size(); i++) {
        waypoint_list[i].display_coord();
       
    }

    readFile.close();
    
   
    float look_ahead = 0.5;
    ros::Rate loop(10);
    int current_waypoint_index = 0;
    ros::Time last_time = ros::Time::now();
    float last_distance_error = 0.0;
    float sum_error=0.0;
    float sum_error_angle=0.0;
    float error_cal=0.0;
    float linear_vel=0.0;
    float angular_vel = 0.0;
    float last_inverse =0.0;
    float delta_angular =0.0;
    float large_value = 0.5;
    float small_value =0.2;
    float L = large_value; // lookahead
    int target_index = -1;
    
    while(ros::ok())
    {

        ros::spinOnce();// Update robot pose from odometry
        ros::Time current_time = ros::Time::now();
        ros::Duration  delta_time = current_time - last_time;
        float dt =  delta_time.toSec();
        last_time = current_time;
        make_path(waypoint_list,robot_path);// Publish path for visualization
        int start_count = 0;
        float dx =0.0;//distance for x
        float dy = 0.0;//dustacne for y
        float way_x,way_y=0.0;
        float distance_error =0.0;
        float inverse_radius=0.0;
        float distance_threshold = 0.5;
        float delta = 0.0;
        float Kp = 0.3;
        float Ki = 0.0;
        float Kd = 0.07;
        float inverse_threshold = 0.3;
       
       int result = findtarget(waypoint_list ,target_index, dx,dy,way_x, way_y, distance_error,angular_vel, inverse_radius, L,
                        global_yaw, current_x, current_y,
                        small_value, large_value, linear_vel,
                        inverse_threshold);  // Find the next target waypoint
        if(result!=-1){
            //PID for the distacne 
                if (dt < 1e-4) dt = 1e-4;
                if (dt > 0.1) dt = 0.1;
                sum_error=sum_error+ distance_error*dt;
                delta = (distance_error - last_distance_error) / dt;
                last_distance_error=distance_error;
                // Compute linear velocity using PID
                linear_vel=Kp*distance_error + Ki*sum_error + Kd * delta;
                if(linear_vel > 2.0)
                {
                    linear_vel = 0.5;
                }
                // Limit angular velocity for safety
                if (angular_vel > 2.0)
                    angular_vel = 2.0;
                else if (angular_vel < -2.0)
                    angular_vel = -2.0;


                ROS_INFO("Linear vel =>  %f",linear_vel);
                ROS_INFO("Angular vel =>  %f",angular_vel);
                ROS_INFO("Distance error => %f",distance_error);
                ROS_INFO("Inverse radius => %f", inverse_radius);
                ROS_INFO("Lookahead => %f", L);
                    // Publish velocity command
                    geometry_msgs::Twist msg;
                    msg.linear.x=linear_vel;
                    msg.angular.z = angular_vel;
                    car_pub.publish(msg);
            
        }else{
            // End of path, stop robot
            std::cout << "End of waypoints " << std::endl;
            geometry_msgs::Twist msg;
            msg.linear.x=0.0;
            msg.angular.z = 0.0;
            car_pub.publish(msg);
            break;
        }
        

        loop.sleep();

    }

}