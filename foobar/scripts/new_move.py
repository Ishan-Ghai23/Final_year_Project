#!/usr/bin/env python
import rospy
from geometry_msgs.msg import Twist
import sys
def move_in_circle():
    # Initialize the ROS node
    rospy.init_node('turtle_circle', anonymous=True)
    
    # Create the publisher
    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
    
    # Set the rate at which to publish messages (10 Hz)
    rate = rospy.Rate(10)  
    
    # Set initial linear velocity and angular velocity
    lv = float(sys.argv[1])
    w = lv/float(sys.argv[2])
    
    move_turtle = Twist()
    move_turtle.linear.x = lv
    move_turtle.angular.z = w

    while not rospy.is_shutdown():
        pub.publish(move_turtle)


        rospy.loginfo("Moving in a circle: linear.x = %s, angular.z = %s", move_turtle.linear.x, move_turtle.angular.z)

        

        rate.sleep()  

if __name__ == '__main__':
    try:
        move_in_circle()  # Call the function to start moving the turtle
    except rospy.ROSInterruptException:
        pass

