#!/usr/bin/env python3

import rospy
from nrcg.msg import Tupla
from geometry_msgs.msg import Twist
import threading

class Control(threading.Thread):

    def __init__(self) -> None:
        
        self.w_depth=320
        self.h_depth=240

        self.max_ang_vel=0.5
        self.max_linear_vel=0.2

        self.f=0
        self.dc=0

        threading.Thread.__init__(self)
        self.pub_cmd=rospy.Publisher("/cmd_vel",Twist,queue_size=10)
        self.vel_msg=Twist()

        rospy.Subscriber("/control_value",Tupla,self.controller_cb)

    def controller_cb(self,data):
        
        self.f=data.flag
        self.dc=data.control

    def move(self,x,theta):

        self.vel_msg.linear.x=x
        self.vel_msg.angular.z=theta
        self.pub_cmd.publish(self.vel_msg)

    def depth_controller(self,delta):

        if delta>0:
            ang_vel=float(-self.max_ang_vel*delta*delta)/((self.w_depth/2)*(self.w_depth/2))

        else:
            ang_vel=float(self.max_ang_vel*delta*delta)/((self.w_depth/2)*(self.w_depth/2))

        lin_vel=float(self.max_linear_vel*(1-((delta*delta)/((self.w_depth/2)*(self.w_depth/2)))))

        return lin_vel,ang_vel
    
if __name__=="__main__":

    rospy.init_node("lower_control")

    c=Control()

    while not rospy.is_shutdown():

        try:

            if not c.f:
                
                (cmd_lin2,cmd_ang2)=c.depth_controller(c.dc)
                print(cmd_lin2,cmd_ang2)
                c.move(cmd_lin2,cmd_ang2)

            else:

                if c.dc==0:
                    c.move(0,-0.1)
                
                elif c.dc==1:
                    c.move(0.0,0)

                elif c.dc==2:
                    c.move(0,0.1)

                else:
                    c.move(0,0)

            # rospy.spin()

        except rospy.ROSInterruptException:
            print("Mission aborted")