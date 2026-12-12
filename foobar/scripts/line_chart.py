#!/usr/bin/env python3

import rospy
from std_msgs.msg import Int32
import matplotlib.pyplot as plt
import matplotlib.animation as animation

x_vals = []
high_vals = []
low_vals = []
threshold_vals = []

frame = 0

latest = {'high': None, 'low': None, 'threshold': None}

def try_append():
    global frame
    if None not in latest.values():
        x_vals.append(frame)
        high_vals.append(latest['high'])
        low_vals.append(latest['low'])
        threshold_vals.append(latest['threshold'])
        frame += 1

        # Trim to last 100
        max_len = 100
        if len(x_vals) > max_len:
            x_vals.pop(0)
            high_vals.pop(0)
            low_vals.pop(0)
            threshold_vals.pop(0)

def high_callback(msg):
    latest['high'] = msg.data
    try_append()

def low_callback(msg):
    latest['low'] = msg.data
    try_append()

def threshold_callback(msg):
    latest['threshold'] = msg.data
    try_append()

def animate(i):
    plt.clf()
    if x_vals:
        plt.plot(x_vals, high_vals, color='green', label='High')
        plt.plot(x_vals, low_vals, color='red', label='Low')
        plt.plot(x_vals, threshold_vals, color='blue', linestyle='--', label='Threshold')

    plt.title('Live DLIO Line Chart')
    plt.xlabel('Frame')
    plt.ylabel('Count')
    plt.legend()
    plt.grid(True)
    plt.tight_layout()

def listener():
    rospy.init_node('line_chart_node', anonymous=True)
    rospy.Subscriber('/robot/dlio_odom/high_count', Int32, high_callback)
    rospy.Subscriber('/robot/dlio_odom/low_count', Int32, low_callback)
    rospy.Subscriber('/robot/dlio_odom/threshold', Int32, threshold_callback)

    fig = plt.figure()
    ani = animation.FuncAnimation(fig, animate, interval=200)
    plt.show()

    rospy.spin()

if __name__ == '__main__':
    listener()
