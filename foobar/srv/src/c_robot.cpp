#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <ros/console.h>
#include <nav_msgs/Odometry.h>

int main(int argc, char **argv)
{
    // Initialize the ROS system
    ros::init(argc, argv, "turtlebot_controller");

    // Create a handle to this process' node
    ros::NodeHandle n;

    // Create a publisher to send velocity commands
    ros::Publisher cmd_vel_pub = n.advertise<geometry_msgs::Twist>("/turtle1/cmd_vel", 10);

    // Set a loop rate
    ros::Rate loop_rate(1); // 1 Hz

    // Create a Twist message to define robot movement
    geometry_msgs::Twist cmd;

    // Define the linear and angular velocities
    cmd.linear.x = 0.2;  // Move forward at 0.2 m/s
    cmd.angular.z = 0.5; // Rotate at 0.5 rad/s

    // Start moving the robot in a loop
    while (ros::ok())
    {
        // Publish the Twist message to the /cmd_vel topic
        cmd_vel_pub.publish(cmd);

        // Log the velocity to the console
        ROS_INFO("Linear: %.2f m/s, Angular: %.2f rad/s", cmd.linear.x, cmd.angular.z);
        
        // Sleep to maintain the loop rate
        loop_rate.sleep();
    }

    return 0;
}
