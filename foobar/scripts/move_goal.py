#!/usr/bin/env python
import rospy
from geometry_msgs.msg import Twist
import sys
from math import atan2, sqrt

def move_in_circle():
    # Initialize the ROS node
    rospy.init_node('turtle_circle', anonymous=True)
    
    # Create the publisher
    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
    
    # Set the rate at which to publish messages (10 Hz)
    rate = rospy.Rate(10)  
    
    x1 = 0.0
    y1 = 0.0
    x2 = float(sys.argv[1])
    y2 = float(sys.argv[2])

    
    d = sqrt((y2 - y1) ** 2 + (x2 - x1) ** 2)

    
    # Create the Twist message to send to the robot
    goal = Twist()
    
    while not rospy.is_shutdown():

        distance = sqrt((y2 - y1) ** 2 + (x2 - x1) ** 2)
        
        
        if distance < 0.1:
            break
        
        
        angle_to_goal = atan2(y2 - y1, x2 - x1)
        
        
        goal.linear.x = 0.5  
        goal.linear.y=y2
        goal.angular.z = angle_to_goal   
        
        # Publish the goal velocities
        pub.publish(goal)

        # Sleep to maintain the rate (10 Hz)
        rate.sleep()

if __name__ == '__main__':
    try:
        move_in_circle()  # Call the function to start moving the robot
    except rospy.ROSInterruptException:
        pass
