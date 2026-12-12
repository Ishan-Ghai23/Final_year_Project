#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from nav_msgs.msg import Odometry
import tf
import tkinter as tk
from tkinter import messagebox
import math as m

class RobotGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Control Interface")

        rospy.init_node('robot_gui_controller', anonymous=True)
        self.pub = rospy.Publisher('/key_input', Twist, queue_size=10)
        self.flag_pub = rospy.Publisher('/flag', String, queue_size=10)

        # Subscribe to odometry
        rospy.Subscriber("/odom", Odometry, self.odom_callback)

        self.angle = 0.0  # radians
        self.position = [1000, 1000]  # initial canvas position
        self.prev_pos = None  # for trail

        # Created scrollable canvas
        self.canvas_frame = tk.Frame(root)
        self.canvas_frame.grid(row=0, column=0, padx=10, pady=10)

        self.canvas = tk.Canvas(
            self.canvas_frame, width=400, height=400, bg="white", scrollregion=(0, 0, 2000, 2000)
        )
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        x_scroll = tk.Scrollbar(self.canvas_frame, orient=tk.HORIZONTAL, command=self.canvas.xview)
        x_scroll.pack(side=tk.BOTTOM, fill=tk.X)
        y_scroll = tk.Scrollbar(self.canvas_frame, orient=tk.VERTICAL, command=self.canvas.yview)
        y_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        self.canvas.configure(xscrollcommand=x_scroll.set, yscrollcommand=y_scroll.set)

        # Move view to robot's initial position
        self.canvas.xview_moveto((self.position[0] - 200) / 2000)
        self.canvas.yview_moveto((self.position[1] - 200) / 2000)

        # Control panel 
        self.control_frame = tk.Frame(root)
        self.control_frame.grid(row=0, column=1, padx=10, pady=10, sticky="n")

        self.pause_button = tk.Button(self.control_frame, text="Pause", command=self.pause)
        self.pause_button.pack(pady=5)

        self.resume_button = tk.Button(self.control_frame, text="Resume", command=self.resume)
        self.resume_button.pack(pady=5)

        self.stop_button = tk.Button(self.control_frame, text="Stop", command=self.stop)
        self.stop_button.pack(pady=5)

        self.coord_label = tk.Label(self.control_frame, text="Coordinates: (x, y, θ)")
        self.coord_label.pack(pady=5)

        controls = [
            "[w]: Move Forward",
            "[s]: Move Backward",
            "[a]: Turn Left",
            "[d]: Turn Right",
            "[←]: Rotate Left",
            "[→]: Rotate Right",
            "[Space]: Brake"
        ]
        for ctrl in controls:
            tk.Label(self.control_frame, text=ctrl).pack(pady=2)

        # Key bindings
        self.root.bind("<w>", lambda e: self.move_forward())
        self.root.bind("<s>", lambda e: self.move_backward())
        self.root.bind("<a>", lambda e: self.turn_left())
        self.root.bind("<d>", lambda e: self.turn_right())
        self.root.bind("<Left>", lambda e: self.rotate_left())
        self.root.bind("<Right>", lambda e: self.rotate_right())
        self.root.bind("<space>", lambda e: self.stop_robot())

        # Draw initial robot
        self.draw_robot()

    # ---------------- ROS Commands ----------------
    def send_cmd_vel(self, linear_x=0.0, angular_z=0.0):
        """Always publish Twist, do not block controls."""
        twist = Twist()
        twist.linear.x = linear_x
        twist.angular.z = angular_z
        self.pub.publish(twist)

    def odom_callback(self, msg):
        # Update robot's position from odometry
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Scale to canvas (adjust as needed)
        x_canvas = x * 100 + 1000
        y_canvas = -y * 100 + 1000  # invert y for canvas

        # Draw trail if previous position exists
        if self.prev_pos:
            self.draw_trail(self.prev_pos[0], self.prev_pos[1], x_canvas, y_canvas)
        self.prev_pos = [x_canvas, y_canvas]

        self.position = [x_canvas, y_canvas]

        # Convert quaternion to yaw
        orientation_q = msg.pose.pose.orientation
        _, _, yaw = tf.transformations.euler_from_quaternion([
            orientation_q.x,
            orientation_q.y,
            orientation_q.z,
            orientation_q.w
        ])
        self.angle = yaw

        # Update GUI
        self.draw_robot()
        self.center_view_on_robot()
        self.update_coordinates()

    # ---------------- GUI Drawing ----------------
    def draw_robot(self):
        self.canvas.delete("robot")  # Clear previous robot

        x, y = self.position
        size = 20

        # Triangle pointing in direction of angle
        p1 = (x + size * m.cos(self.angle), y - size * m.sin(self.angle))
        p2 = (x + size * m.cos(self.angle + 2.5), y - size * m.sin(self.angle + 2.5))
        p3 = (x + size * m.cos(self.angle - 2.5), y - size * m.sin(self.angle - 2.5))

        self.canvas.create_polygon(p1, p2, p3, fill="red", tags="robot")

        # Direction line
        fx = x + (size + 10) * m.cos(self.angle)
        fy = y - (size + 10) * m.sin(self.angle)
        self.canvas.create_line(x, y, fx, fy, fill="black", width=2, tags="robot")

    def draw_trail(self, x1, y1, x2, y2):
        self.canvas.create_line(x1, y1, x2, y2, fill="blue")

    def center_view_on_robot(self):
        x, y = self.position
        canvas_width = int(self.canvas['width'])
        canvas_height = int(self.canvas['height'])
        self.canvas.xview_moveto((x - canvas_width / 2) / 2000)
        self.canvas.yview_moveto((y - canvas_height / 2) / 2000)

    def update_coordinates(self):
        x, y = self.position
        theta = round(m.degrees(self.angle), 2)
        # Convert back to meters for display
        self.coord_label.config(text=f"Coordinates: ({round((x-1000)/100,2)}, {round(-(y-1000)/100,2)}, {theta}°)")

    # ---------------- Movement Controls ----------------
    def move_forward(self):
        self.send_cmd_vel(linear_x=0.3)

    def move_backward(self):
        self.send_cmd_vel(linear_x=-0.8)

    def turn_left(self):
        self.send_cmd_vel(angular_z=0.6)

    def turn_right(self):
        self.send_cmd_vel(angular_z=-0.6)

    def rotate_left(self):
        self.send_cmd_vel(angular_z=1.0)

    def rotate_right(self):
        self.send_cmd_vel(angular_z=-1.0)

    def stop_robot(self):
        self.send_cmd_vel(0.0, 0.0)

    # ---------------- Control Buttons ----------------
    def pause(self):
        self.flag_pub.publish(String("F"))
        messagebox.showinfo("Paused", "The robot is paused")

    def resume(self):
        self.flag_pub.publish(String("R"))
        messagebox.showinfo("Resumed", "The robot has resumed movement")

    def stop(self):
        self.flag_pub.publish(String("C"))
        messagebox.showinfo("End", "The robot-sim has ended")


if __name__ == "__main__":
    root = tk.Tk()
    app = RobotGUI(root)
    root.mainloop()
