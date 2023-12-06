#!/usr/bin/env python3

import rospy
import tf
import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from math import pi,sqrt,atan2,degrees

WAYPOINTS=[[-6,0]]

class PID:

    def __init__(self,P=0.0,I=0.0,D=0.0,Derivator=0,Integrator=0,Integrator_max=10,Integrator_min=-10):

        self.Kp=P
        self.Ki=I
        self.Kd=D
        self.Derivator=Derivator
        self.Integrator=Integrator
        self.Integrator_max=Integrator_max
        self.Integrator_min=Integrator_min
        self.set_point=0.0
        self.error=0.0

    def update(self,current_value):

        self.error=self.set_point-current_value
        if self.error>pi:
            self.error=self.error-2*pi
        elif self.error<-pi:
            self.error=self.error+2*pi
        self.P_value=self.Kp*self.error
        self.D_value=self.Kd*(self.error-self.Derivator)
        self.Derivator=self.error
        self.Integrator=self.Integrator+self.error
        if self.Integrator>self.Integrator_max:
            self.Integrator=self.Integrator_max
        elif self.Integrator<self.Integrator_min:
            self.Integrator=self.Integrator_min
        self.I_value=self.Integrator*self.Ki
        PID=self.P_value+self.I_value+self.D_value
        return PID
    
    def setPoint(self,set_point):
        
        self.set_point=set_point
        self.Derivator=0
        self.Integrator=0

    def setPID(self,set_P=0.0,set_I=0.0,set_D=0.0):

        self.Kp=set_P
        self.Ki=set_I
        self.Kd=set_D

class Move():

    def __init__(self):

        self.x=0.0
        self.y=0.0
        self.theta=0.0
        self.pid_theta=PID(0,0,0)

        self.odom_sub=rospy.Subscriber("/odom",Odometry,self.odom_cb)
        self.twist_pub=rospy.Publisher("/cmd_vel",Twist,queue_size=10)
        self.vel=Twist()
        self.rate=rospy.Rate(10)

        for point in WAYPOINTS:
            self.move_to_point(point[0],point[1])
            rospy.sleep(1)
        self.stop()

    def move_to_point(self,x,y):

        diff_x=x-self.x
        diff_y=y-self.y
        direction_vector=np.array([diff_x,diff_y])
        direction_vector=direction_vector/sqrt(diff_x**2+diff_y**2)
        theta=atan2(diff_y,diff_x)
        #print(theta)

        self.pid_theta.setPID(8,0.06,0.15)
        self.pid_theta.setPoint(theta)

        while not rospy.is_shutdown():

            angular=self.pid_theta.update(self.theta)
            if abs(angular)>0.2:
                angular=angular/abs(angular)*0.2
            if abs(angular)<0.01:
                break
            
            self.vel.linear.x=0
            self.vel.angular.z=angular
            self.twist_pub.publish(self.vel)
            self.rate.sleep()

        self.stop()
        # self.pid_theta.setPoint(theta)
        # self.pid_theta.setPID(1,0.02,0.2)

        while not rospy.is_shutdown():

            diff_x=x-self.x
            diff_y=y-self.y
            yaw_actual=self.theta
            if yaw_actual<0:
                yaw_actual=-1*yaw_actual
            vector=np.array([diff_x,diff_y])
            linear=np.dot(vector,direction_vector)
            if abs(linear)>0.2:
                linear=linear/abs(linear)*0.2
            if abs(linear)<0.01 and abs(angular)<0.01:
                break
            if abs(yaw_actual-theta)>0.005:
                angular=-1*np.sign(yaw_actual-theta)*0.1
                print(yaw_actual,theta,abs(yaw_actual-theta))
            else:
                angular=0.0
            self.vel.linear.x=linear
            self.vel.angular.z=angular
            self.twist_pub.publish(self.vel)
            self.rate.sleep()

        self.stop()

    def stop(self):

        self.vel.linear.x=0.0
        self.vel.angular.z=0.0
        self.twist_pub.publish(self.vel)
        rospy.sleep(1)

    def odom_cb(self,msg):

        quat=[msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w]
        (roll,pitch,yaw)=tf.transformations.euler_from_quaternion(quat)
        self.theta=yaw
        self.x=msg.pose.pose.position.x
        self.y=msg.pose.pose.position.y
        

if __name__=="__main__":

    rospy.init_node("waypoint")

try:
    Move()
except rospy.ROSInterruptException:
    rospy.loginfo("Mission aborted")