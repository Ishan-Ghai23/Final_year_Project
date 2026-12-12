/*
Author: Ishan Ghai

This ROS node performs waypoint-based navigation using a Stanley controller
with ultrasonic-based obstacle avoidance.

It subscribes to:
/state_estimate (robot pose from Kalman filter KF4)
/imu/data_raw (IMU data)
/ultra_front, /ultra_left, /ultra_right
/ultra_left_side, /ultra_right_side (ultrasonic sensors)

It publishes to:
/cmd_vel (velocity commands)
/waypoint (path visualization)

Functionality:
Loads waypoints (x, y, theta in global coordinates) from a text file
Follows waypoints using Stanley path tracking
Uses ultrasonic sensors to detect obstacles
Switches to obstacle avoidance when an obstacle is detected
*/

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Pose.h>
#include <ros/console.h>
#include <vector>
#include <Eigen/Dense>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <tf/tf.h>
#include "std_msgs/String.h"
#include <std_msgs/Float32.h>
#include <sensor_msgs/Imu.h>
#include <string>
#include <unordered_map>
#include <fstream>
#include <cmath>
#include <limits>

// --- IMU ---
double sensor_acc_x = 0.0;
double sensor_acc_y = 0.0;
double sensor_acc_z = 0.0;

void imucallback(const sensor_msgs::Imu::ConstPtr& msg) {
    sensor_acc_x = msg->linear_acceleration.x;
    sensor_acc_y = msg->linear_acceleration.y;
    sensor_acc_z = msg->angular_velocity.z;
}

void display_imu_data(double x, double y, double z) {
    std::cout << "IMU RAW DATA" << std::endl;
    std::cout << "Acc-x = " << x << std::endl;
    std::cout << "Acc-y = " << y << std::endl;
    std::cout << "Acc-z = " << z << std::endl;
}

// --- Ultrasonic ---
float ultra_value_front = 0.0;
float ultra_value_left = 0.0;
float ultra_value_right = 0.0;
float ultra_value_left_side = 0.0;
float ultra_value_right_side = 0.0;

void front_ultra_callback(const std_msgs::Float32::ConstPtr& msg) 
{ 
    ultra_value_front = msg->data; 
}
void left_ultra_callback(const std_msgs::Float32::ConstPtr& msg) 
{ 
    ultra_value_left = msg->data; 
}
void right_ultra_callback(const std_msgs::Float32::ConstPtr& msg) 
{ 
    ultra_value_right = msg->data; 
}
void left_side_ultra_callback(const std_msgs::Float32::ConstPtr& msg)
{ 
    ultra_value_left_side = msg->data; 
}
void right_side_ultra_callback(const std_msgs::Float32::ConstPtr& msg)
{ 
    ultra_value_right_side = msg->data; 
}

void display_ultra_data(float f, float l, float r, float ls, float rs) {
    std::cout << " Front sensor " << f << std::endl;
    std::cout << " Left sensor " << l << std::endl;
    std::cout << " Right sensor " << r << std::endl;
    std::cout << " Left Side sensor " << ls << std::endl;
    std::cout << " Right Side sensor " << rs << std::endl;
}

// --- Obstacle detection ---
std::unordered_map<std::string, bool> ultra_map;
bool stop_stan_controller = false;

void count_flag(const std::unordered_map<std::string, bool>& map) {
    int flag_count = 0;
    for (auto& i : map) {
        std::cout << i.first << " :: " << i.second << std::endl;
        if (i.second) flag_count++;
    }
    stop_stan_controller = (flag_count != 0);
}

void obstacle_check(float f, float l, float r, float ls, float rs) {
    // Mark each sensor as "true" if obstacle is within 25 cm
    ultra_map["UF"] = (f<=25.0);
    ultra_map["UL"] = (l<=25.0);
    ultra_map["UR"] = (r<=25.0);
    ultra_map["ULS"]= (ls<=25.0);
    ultra_map["URS"]= (rs<=25.0);
    count_flag(ultra_map);
}

// --- Motor command helper ----------------------------------------------------
void send_command(ros::Publisher& pub, double lin_x, double ang_z) {
    geometry_msgs::Twist msg;
    msg.linear.x  = lin_x;
    msg.angular.z = ang_z;
    pub.publish(msg);
}

// --- Side PD for Obstacle following -------------------------------------------
float prev_left_error  = 0.0;
float prev_right_error = 0.0;
float time_thres = 0.5;

void side_pid(const std::string& turn_flag, float ls, float rs, float dt, ros::Publisher& pub) {
    float kp = 12.0; // Propo gain
    float kd = 0.15; // gain
    float target_distance = 19.0; // what the distance should be
    float ang_vel = 0.0;

    if (turn_flag == "r") {
        std::cout << "Using the Left side sensor" << std::endl;
        float left_error = target_distance - ls;
        float left_D = (left_error - prev_left_error) / dt;
        ang_vel = (std::abs(left_error) < 0.5) ? 0.0 : kp * left_error + kd * left_D;
        send_command(pub, 0.4, ang_vel);
        prev_left_error = left_error;
    } else if (turn_flag == "l") {
        std::cout << "Using the Right side sensor" << std::endl;
        float right_error = target_distance - rs;
        float right_D = (right_error - prev_right_error) / dt;
        ang_vel = (std::abs(right_error) < 0.5) ? 0.0 : kp * right_error + kd * right_D;
        send_command(pub, 0.4, ang_vel);
        prev_right_error = right_error;
    }
}

// --- Waypoint class ---
class waypoint_data {
public:
    double waypoint_x;
    double waypoint_y;
    double waypoint_theta;

    waypoint_data(double x = 0.0, double y = 0.0, double theta = 0.0)
        : waypoint_x(x), waypoint_y(y), waypoint_theta(theta) {}

    void display_coord() {
        std::cout << "X -> " << waypoint_x << " Y -> " << waypoint_y << " Theta -> " << waypoint_theta << std::endl;
    }
};

std::vector<waypoint_data> waypoint_list;

void make_path(const std::vector<waypoint_data>& waypoints, ros::Publisher& pub) {
    nav_msgs::Path path_msg;
    path_msg.header.stamp    = ros::Time::now();
    path_msg.header.frame_id = "odom";

    for (const auto& wp : waypoints) {
        geometry_msgs::PoseStamped ps;
        ps.header.stamp = ros::Time::now();
        ps.header.frame_id = "odom";
        ps.pose.position.x = wp.waypoint_x;
        ps.pose.position.y = wp.waypoint_y;
        path_msg.poses.push_back(ps);
    }
    pub.publish(path_msg);
}

//odometry
double current_x     = 0.0;
double current_y     = 0.0;
double current_theta = 0.0;

void getodomcallback(const nav_msgs::Odometry::ConstPtr& msg) {
    current_x = msg->pose.pose.position.x;
    current_y = msg->pose.pose.position.y;
    current_theta = tf::getYaw(msg->pose.pose.orientation);
}

int main(int argc, char** argv) {
    // Set the Sensor flag as false
    ultra_map["UF"]  = false;
    ultra_map["UL"]  = false;
    ultra_map["UR"]  = false;
    ultra_map["ULS"] = false;
    ultra_map["URS"] = false;
    ros::init(argc, argv, "stanley_controller");
    ros::NodeHandle nh;
    // Publishers
    ros::Publisher car_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    ros::Publisher robot_path = nh.advertise<nav_msgs::Path>("/waypoint", 10);
    // Subscribers
    ros::Subscriber imu_sub = nh.subscribe("/imu/data_raw",10,imucallback);
    ros::Subscriber odom_sub = nh.subscribe("/state_estimate",10,getodomcallback);
    ros::Subscriber front_sensor = nh.subscribe("/ultra_front",10,front_ultra_callback);
    ros::Subscriber left_sensor = nh.subscribe("/ultra_left",10, left_ultra_callback);
    ros::Subscriber right_sensor = nh.subscribe("/ultra_right",10, right_ultra_callback);
    ros::Subscriber left_side_sensor = nh.subscribe("/ultra_left_side",10,left_side_ultra_callback);
    ros::Subscriber right_side_sensor= nh.subscribe("/ultra_right_side",10,right_side_ultra_callback);

    // Load waypoints
    std::string filename;
    std::cout << "Enter the file name you want to get the data from => ";
    std::getline(std::cin, filename);

    std::ifstream readFile(filename);
    if (readFile.fail()) {
        std::cout << "Error opening file" << std::endl;
        return 1;
    }
    std::cout << "File opened successfully" << std::endl;
    std::string line;
    int line_number = 0;
    while (std::getline(readFile, line)) {
        line_number++;
        std::stringstream ss(line);
        std::string temp;
        double x_val, y_val, theta;
        ss >> temp >> x_val >> temp >> y_val >> temp >> theta;
        if (ss.fail()) {
            std::cout << "Failed to parse line " << line_number << ": " << line << std::endl;
            continue;
        }
        waypoint_list.emplace_back(x_val, y_val, theta);
    }
    readFile.close();

    for (int i = 0; i < waypoint_list.size(); i++) {
        waypoint_list[i].display_coord();
    }
    // --- Stanley parameters ---
    double linear_vel = 0.8;
    double gain_k     = 1.5;
    double wheelbase  = 0.34;
    double threshold  = 0.5;
    // --- State variables ---
    double cross_track = 0.0;
    double heading_error = 0.0;
    double stanley_law = 0.0;
    double angular_vel = 0.0;
    double path_x = 0.0;
    double path_y  = 0.0;
    double path_theta = 0.0;
    double path_diff_x = 0.0;
    double path_diff_y = 0.0;
    double dx = 0.0, dy = 0.0, distance = 0.0;
    int current_index = 0;
    std::string turn_flag = "";
    ros::Rate loop(30);
    ros::Time last_time  = ros::Time::now();
    while (ros::ok()) {
        ros::spinOnce();
        ros::Time current_time = ros::Time::now();
        float dt =(current_time - last_time).toSec();
        last_time = current_time;
        display_imu_data(sensor_acc_x, sensor_acc_y, sensor_acc_z);
        display_ultra_data(ultra_value_front, ultra_value_left, ultra_value_right,ultra_value_left_side, ultra_value_right_side);
        obstacle_check(ultra_value_front, ultra_value_left, ultra_value_right,ultra_value_left_side, ultra_value_right_side);

        if (!stop_stan_controller) {
            // PATH FOLLOWING MODE
            std::cout << "Main controller online" << std::endl;
            ROS_INFO("State Estimate -> X: %.2f, Y: %.2f, Theta: %.2f deg",
                     current_x, current_y, current_theta * 180.0 / M_PI);
            // Find closest waypoint
            int best_index = current_index;
            double min_dist = std::numeric_limits<double>::max();
            make_path(waypoint_list, robot_path);

            for (int i = current_index; i < (int)waypoint_list.size(); i++) {
                dx = current_x - waypoint_list[i].waypoint_x;
                dy = current_y - waypoint_list[i].waypoint_y;
                distance = std::sqrt(dx*dx + dy*dy);
                if (distance < min_dist) {
                    min_dist  = distance;
                    best_index = i;
                }
            }
            // Stanley calculation
            path_x = waypoint_list[best_index].waypoint_x;
            path_y = waypoint_list[best_index].waypoint_y;
            path_theta  = waypoint_list[best_index].waypoint_theta;
            path_diff_x = current_x - path_x;
            path_diff_y = current_y - path_y;

            cross_track = path_diff_x * std::sin(path_theta) - path_diff_y * std::cos(path_theta); // Compute cross-track error: perpendicular distance from robot to path
            heading_error = path_theta - current_theta;// Compute heading error difference between path orientation and robot orientation
            // Used by Stanley controller to correct steering

            while (heading_error >  M_PI) heading_error -= 2 * M_PI;
            while (heading_error < -M_PI) heading_error += 2 * M_PI;

            const double epsilon = 1e-5;// Epsilon prevents division by zero when velocity is very small
            stanley_law = heading_error + std::atan2(gain_k * cross_track, linear_vel + epsilon);//steering angle added epsilon to avoid dividing by zero 
            // this steering law helps the robot to move to the correct waypoint and stay on the path
            double stan_max=1.2;// Limit steering angle (stan_max) to avoid extreme commands
            if (stanley_law > stan_max)
                stanley_law = stan_max;
            else if (stanley_law < -stan_max)
            stanley_law = -stan_max;/ Limit steering angle (stan_max) to avoid extreme commands
            angular_vel = (linear_vel / wheelbase) * std::tan(stanley_law);

            // Advance waypoint index
            if (min_dist < threshold){
                current_index = best_index + 1;
            }
            else{
                current_index = best_index;
            }

            ROS_INFO("Index: %d | CT: %.3f | HE: %.3f | Stanley: %.3f | AngVel: %.2f",best_index, cross_track, heading_error, stanley_law, angular_vel);
            ROS_WARN("CT: %.2f | dx: %.2f dy: %.2f | path_theta: %.2f deg",cross_track, path_diff_x, path_diff_y, path_theta * 180.0 / M_PI);

            // Check if path complete
            if (current_index >= (int)waypoint_list.size()) {
                ROS_INFO("Reached end of path. Stopping.");
                for (int i = 0; i < 10; i++) {
                    send_command(car_pub, 0.0, 0.0);
                    ros::Duration(0.1).sleep();
                    ros::spinOnce();
                }
                break;
            }
            // Publish drive command
            geometry_msgs::Twist msg;
            msg.linear.x  = linear_vel;
            msg.angular.z = angular_vel;
            car_pub.publish(msg);
        } else {
            // OBSTACLE AVOIDANCE MODE
            std::cout << "OBSTACLE DETECTED - Stanley paused" << std::endl;
            send_command(car_pub, 0.0, 0.0);
            if (ultra_map.at("URS")) {
                turn_flag = "l";
                std::cout << "PID right side active" << std::endl;
                side_pid(turn_flag, ultra_value_left_side, ultra_value_right_side, dt, car_pub);
            } else if (ultra_map.at("ULS")) {
                turn_flag = "r";
                std::cout << "PID left side active" << std::endl;
                side_pid(turn_flag, ultra_value_left_side, ultra_value_right_side, dt, car_pub);

            } else if (ultra_value_left > ultra_value_right) {
                // More space on left turn left 
                turn_flag = "l";
                std::cout << "Turning Left" << std::endl;
                send_command(car_pub, 0.0, 4.0);

            } else if (ultra_value_left < ultra_value_right) {
                // More space on right turn right 
                turn_flag = "r";
                std::cout << "Turning Right" << std::endl;
                send_command(car_pub, 0.0, -4.0);

            } else {
                send_command(car_pub, 0.0, 0.0);
            }
        }

        loop.sleep();
    }

    return 0;
}