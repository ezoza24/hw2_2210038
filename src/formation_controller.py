#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math

# TARGETS: 21 robots (7 per digit) to form 0, 3, 8
TARGETS = [
    # Digit 0 (Robots 0-6)
    (-4.5, 3), (-3.5, 3), (-3, 2), (-3, 1), (-3.5, 0), (-4.5, 0), (-5, 1.5),
    # Digit 3 (Robots 7-13)
    (-1, 3), (0.5, 3), (1, 2.2), (0, 1.5), (1, 0.8), (0.5, 0), (-1, 0),
    # Digit 8 (Robots 14-20)
    (3, 3), (4, 3), (3, 1.5), (4, 1.5), (3, 0), (4, 0), (4.5, 2.2)
]

class FormationController:
    def __init__(self, robot_idx):
        self.idx = robot_idx
        self.pub = rospy.Publisher(f'/tb3_{robot_idx}/cmd_vel', Twist, queue_size=10)
        self.sub = rospy.Subscriber(f'/tb3_{robot_idx}/odom', Odometry, self.odom_callback)
        self.x = self.y = self.yaw = 0.0

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

    def move(self):
        tx, ty = TARGETS[self.idx]
        dist = math.sqrt((tx - self.x)**2 + (ty - self.y)**2)
        cmd = Twist()
        if dist > 0.1:
            angle_to = math.atan2(ty - self.y, tx - self.x)
            cmd.linear.x = min(0.2, 0.5 * dist)
            cmd.angular.z = 1.5 * math.atan2(math.sin(angle_to - self.yaw), math.cos(angle_to - self.yaw))
        self.pub.publish(cmd)

if __name__ == '__main__':
    rospy.init_node('id_formation_node')
    robots = [FormationController(i) for i in range(21)]
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        for r in robots: r.move()
        rate.sleep()
