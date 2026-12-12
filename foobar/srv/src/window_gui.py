#!/usr/bin/env python
import rospy
from geometry_msgs.msg import Twist
import tkinter as tk
from tkinter import messagebox
from std_msgs.msg import String
import math as m
class RobotGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Control Interface")
         
        # ROS Initialization
        rospy.init_node('robot_gui_controller', anonymous=True)
        self.pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
        self.flag_pub = rospy.Publisher('/control_flag',String , queue_size=10)
        # Frames for layout
        self.canvas_frame = tk.Frame(root)
        self.canvas_frame.grid(row=0, column=0, padx=10, pady=10)
        self.angle=0
        self.control_frame = tk.Frame(root)
        self.control_frame.grid(row=0, column=1, padx=10, pady=10, sticky="n")

      
        self.canvas = tk.Canvas(self.canvas_frame, width=300, height=300, bg="white")
        self.canvas.pack()

      
        self.robot_marker = self.canvas.create_polygon(150, 140, 160, 160, 140, 160, fill='red')

        
        self.pause_button = tk.Button(self.control_frame, text="Pause", command=self.pause)
        self.pause_button.pack(pady=5)

        self.resume_button = tk.Button(self.control_frame, text="Resume", command=self.resume)
        self.resume_button.pack(pady=5)
        self.stop_button = tk.Button(self.control_frame, text="Stop", command=self.stop)
        self.stop_button.pack(pady=5)
       
        self.coord_label = tk.Label(self.control_frame, text="Coordinates: (x, y , theta)")
        self.coord_label.pack(pady=5)
        self.coord_label1 = tk.Label(self.control_frame, text="Controls:")
        self.coord_label1.pack(pady=5)
        self.coord_label2 = tk.Label(self.control_frame, text="[w]: Move Forewards")
        self.coord_label2.pack(pady=5)
        self.coord_label3 = tk.Label(self.control_frame, text="[s]: Move Backwards")
        self.coord_label3.pack(pady=5)
        self.coord_label4 = tk.Label(self.control_frame, text="[a]: Move Left")
        self.coord_label4.pack(pady=5)
        self.coord_label5 = tk.Label(self.control_frame, text="[d]: Move Right")
        self.coord_label5.pack(pady=5)
        self.coord_label6 = tk.Label(self.control_frame, text="[Left arrow Key]: Rotate left")
        self.coord_label6.pack(pady=5)
        self.coord_label7 = tk.Label(self.control_frame, text="[Right Arrow Key]: Rotate Right")
        self.coord_label7.pack(pady=5)
        self.coord_label8 = tk.Label(self.control_frame, text="[Space Bar]: Robot brakes")
        self.coord_label8.pack(pady=5)
        self.is_active = True

        
        self.root.bind("<w>", lambda event: self.move_up())
        self.root.bind("<s>", lambda event: self.move_down())
        self.root.bind("<a>", lambda event: self.move_left())
        self.root.bind("<d>", lambda event: self.move_right())
        self.root.bind("<Left>",lambda event : self.move_angle_left())
        self.root.bind("<Right>",lambda event : self.move_angle_right())
        self.root.bind("<space>", lambda event: self.stop_robot())

    def send_cmd_vel(self, linear_x=0.0, linear_y=0.0,angular_z=0.0):
        if self.is_active:
            twist = Twist()
            twist.linear.x = linear_x
            twist.linear.y = linear_y
            twist.angular.z = angular_z
            self.pub.publish(twist)

    def move_up(self):
        self.canvas.move(self.robot_marker, 0, -10)
        self.send_cmd_vel(linear_x=1.0)
        self.update_coordinates()

    def move_down(self):
        self.canvas.move(self.robot_marker, 0, 10)
        self.send_cmd_vel(linear_x=-1.0)
        self.update_coordinates()

    def move_left(self):
        self.canvas.move(self.robot_marker, -10, 0)
        self.send_cmd_vel(linear_y=1.0)
        self.update_coordinates()

    def move_right(self):
        self.canvas.move(self.robot_marker, 10, 0)
        self.send_cmd_vel(linear_y=-1.0)
        self.update_coordinates()

    def move_angle_left(self):
        self.angle -= 0.1
        self.send_cmd_vel(angular_z=1.0)
        self.update_coordinates()

    def move_angle_right(self):
        self.angle += 0.1
        self.send_cmd_vel(angular_z=-1.0)
        self.update_coordinates()


    def pause(self):
        self.is_active = False
        self.flag_pub.publish((String("F")))
        messagebox.showinfo("Paused", "The robot is paused")

    def resume(self):
        self.is_active = True
        self.flag_pub.publish((String("R")))
        messagebox.showinfo("Resumed", "The robot has resumed movement")
    
    def stop(self):
        self.flag_pub.publish((String("C")))
        messagebox.showinfo("End", "The robot-sim has ended ")
    def stop_robot(self):
        self.send_cmd_vel(linear_x=0.0,linear_y=0.0,angular_z=0.0)


    def update_coordinates(self):
        coords = self.canvas.coords(self.robot_marker)
        x = (coords[0] + coords[2] + coords[4]) // 3
        y = (coords[1] + coords[3] + coords[5]) // 3
        dx=coords[2]-coords[0]
        dy=coords[3]-coords[1]
        theta = self.angle=m.atan2(dx,dy)
        pi = 3.14159265359
        theta_dgrees= theta  * 180/pi
        print(f"dx: {dx}, dy: {dy}, theta: {theta}")
        self.coord_label.config(text=f"Coordinates: ({x}, {y},{theta_dgrees})")

if __name__ == "__main__":
    root = tk.Tk()
    app = RobotGUI(root)
    root.mainloop()
