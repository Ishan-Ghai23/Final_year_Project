#!/usr/bin/env python
import rospy
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
import random
import threading
current_pose = Pose()
pose_list=[]
choice = 0
def pose_callback(msg):
    global current_pose
    current_pose = msg

def move_in_circle():
    # Initialize the ROS node
    rospy.init_node('turtle_circle', anonymous=True)
    
    # Create the publisher to send velocity commands
    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
    
    
    rospy.Subscriber('/turtle1/pose', Pose, pose_callback)
    

    rate = rospy.Rate(10)  
    
    move_turtle = Twist()
    move_turtle.linear.x = 2 
    move_turtle.angular.z = 0
    while not rospy.is_shutdown():
       
           
                    
        if current_pose.x > 10.5 or current_pose.x < 1 or current_pose.y > 10.5 or current_pose.y < 1:
            move_turtle.angular.z = random.uniform(1.57,3.14) 
            move_turtle.angular.y = random.uniform(-2,2) # Turn more sharply at edges
        else:
            move_turtle.angular.z=0
            move_turtle.angular.y=0


        pub.publish(move_turtle)
       
       
    

    rate.sleep()

if __name__ == '__main__':
    try:
        move_in_circle()  
    except rospy.ROSInterruptException:
        pass