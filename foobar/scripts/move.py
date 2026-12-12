#!/usr/bin/env python
import rospy
from geometry_msgs.msg import Twist

def move_in_circle():
    # Initialize the ROS node
    rospy.init_node('turtle_circle', anonymous=True)
    
    # Create the publisher
    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
    
    # Set the rate at which to publish messages (10 Hz)
    rate = rospy.Rate(10)  
    
    # Set initial linear velocity and angular velocity
    lv = 2.0  
    w = 1.0  
    
    move_turtle = Twist()
    move_turtle.linear.x = lv
    move_turtle.angular.z = w

    while not rospy.is_shutdown():
        pub.publish(move_turtle)
        
        # Increase linear and angular velocities
        lv = lv + 0.2
        w = w + 0.1

        # Log the velocities
        rospy.loginfo("Moving in a circle: linear.x = %s, angular.z = %s", move_turtle.linear.x, move_turtle.angular.z)

        # Update the velocities in the message
        move_turtle.linear.x = lv
        move_turtle.angular.z = w

        rate.sleep()  

if __name__ == '__main__':
    try:
        move_in_circle()  # Call the function to start moving the turtle
    except rospy.ROSInterruptException:
        pass

