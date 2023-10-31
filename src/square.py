#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

class Square():

    def __init__(self):

        self.twist_pub=rospy.Publisher("/husky_velocity_controller/cmd_vel", Twist, queue_size=10)
        self.twist_msg=Twist()
        rospy.Subscriber("/odometry/filtered", Odometry, self.odom_cb)

    def odom_cb(self,msg):

        self.position=msg.pose.pose.position
        self.output()

    def output(self):
        print(self.position.x)

if __name__=="__main__":

    rospy.init_node("square")
    rate=rospy.Rate(10)
    s=Square()

    while not rospy.is_shutdown():
        
        rate.sleep()

        