#!/usr/bin/env python3
import rospy
import sys
import geometry_msgs.msg as gmsg
from nav_msgs.msg import Odometry
import threading

from tf.transformations import euler_from_quaternion, quaternion_from_euler
import math
import numpy as np

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation  ##
from itertools import count

import time

index = count()

np.set_printoptions(suppress=True)


pos = gmsg.Point()
pos.x = 0.0 # guarantees no instant end of path planning
pos.y = 0.0

kp_omega, kp_lin = 3.0, 1.0 
ki = 0.0
kd = 0.0
error_previous = 0.0
time_current = 0
time_previous = 0
Wmax = np.pi/2
Vmax = 2   #2
theta = 0.0


#Linear Controller Gain
c1, c2, c3 = 2, 0.01, 1.1

# square
#goal_x = [4.0, 4.0, 0.0, 0.0]
#goal_y = [0.0, 4.0, 4.0,0.0]

# circle
#goal_x = [3.0983866769659336, 2.9305075405299146, 2.445062440567896, 1.6946568861175848, 0.7606089627455443, -0.2558627438040414, -1.244607751942933, -2.098480198079744, -2.7249497534794376, -3.056128721137748, -3.0561287211377484, -2.724949753479438, -2.098480198079746, -1.2446077519429348, -0.25586274380404284, 0.760608962745543, 1.6946568861175832, 2.445062440567895, 2.9305075405299146, 3.0983866769659336]
#goal_y = [0.0, 1.0060445094017016, 1.9030684858207716, 2.5938654626511095, 3.003576868633654, 3.0878041156027156, 2.837419874428802, 2.279557162754906, 1.4746690615227378, 0.5099776856264929, -0.5099776856264921, -1.4746690615227374, -2.2795571627549047, -2.8374198744288015, -3.0878041156027156, -3.0035768686336546, -2.59386546265111, -1.9030684858207723, -1.0060445094017025, -7.58885865293427e-16]

# straight and dubins
#goal_x = [6.0, 6.099833416646828, 6.198669330795061, 6.295520206661339, 6.389418342308651, 6.479425538604203, 6.564642473395035, 6.644217687237691, 6.717356090899523, 6.783326909627483, 6.841470984807897, 6.891207360061435, 6.932039085967226, 6.963558185417193, 6.98544972998846, 6.997494986604054, 6.999573603041505, 6.991664810452469, 6.973847630878195, 6.946300087687415, 6.909297426825681, 6.863209366648873, 6.80849640381959, 6.74570521217672, 6.675463180551151, 6.5984721441039556, 6.515501371821463, 6.427379880233829, 6.334988150155904, 6.2392493292139815, 6.141120008059866, 6.0]

#goal_y = [0.0, -0.0049958347219741794, -0.019933422158758374, -0.04466351087439402, -0.0789390059971149, -0.12241743810962724, -0.17466438509032167, -0.2351578127155115, -0.3032932906528345, -0.3783900317293355, -0.45969769413186023, -0.5464038785744225, -0.6376422455233264, -0.7325011713754126, -0.8300328570997592, -0.9292627983322973, -1.029199522301289, -1.1288444942955251, -1.2272020946930875, -1.323289566863504, -1.4161468365471428, -1.5048461045998578, -1.5885011172553463, -1.6662760212798249, -1.737393715541246, -1.8011436155469343, -1.8568887533689478, -1.9040721420170617, -1.9422223406686585, -1.9709581651495909, -1.9899924966004456, -2.0]

#goal_x = [6.0, 6.6816387600233345, 6.997494986604054, 6.778073196887921, 6.0]
#goal_y = [0.0, -0.2683111311261791, -0.9292627983322971, -1.628173622722739, -2.0]

goal_x = [6.0]
goal_y = [0.0]

def animate(i):
    plt.cla()
    #plt.plot(x)
    plt.plot(pos.x, pos.y, label='waypoints')
    plt.legend()


def controller(x_goal, y_goal):
    global theta, pos, kp_omega, kp_lin
    
 
    theta_d = np.arctan2((y_goal - pos.y), (x_goal - pos.x))
    print("theta_d: ",theta_d)
    print("theta  : ",theta)
    #theta_e = theta_d - f'{theta:.3f}'
    theta_e = theta_d - theta 
    print("theta_e: ",theta_e)
    # theta_e = np.arctan2(np.sin(theta_e),np.cos(theta_e))
    omega = kp_omega * theta_e
    omega = np.clip(omega, -1*Wmax, Wmax)
    dt = time_current - time_previous
    print("dt: ", dt)

    d = math.sqrt(pow((x_goal-pos.x),2) + pow((y_goal-pos.y),2))
    v_lin = kp_lin * d
    print(theta_e)
    v_lin = v_lin*abs(math.cos(theta_e))
    v_lin = np.clip(v_lin, -1*Vmax, Vmax)
    #v_lin = 0.5

    #Linear Controller Equations
    #control_velocity = (vref) + ((c1*xe)/(math.sqrt( 1 + (pow(xe,2)) + (pow(ye,2)))))   # Controlled Linear Velocity
    #controlled_omega = omega_ref + 0.09 * theta_e + 0.0153 * integral_error + (((c2vref)(yemath.cos(theta_e/2) - xemath.sin(theta_e/2) ))/( math.sqrt( 1 + (pow(xe,2)) + (pow(ye,2)))) ) + c3*math.sin(theta_e/2) # Controlled Angular Velocity
    
    error_previous = theta_e

    
    return v_lin, omega

def callback_pose(data):
    global pos, theta, d_rob2goal
    # Gets current position and orientation (Quaternion)
    pos = data.pose.pose.position
    x_ori = data.pose.pose.orientation.x
    y_ori = data.pose.pose.orientation.y
    z_ori = data.pose.pose.orientation.z
    w_ori = data.pose.pose.orientation.w

    ori = euler_from_quaternion([x_ori, y_ori, z_ori, w_ori])
    theta = ori[2]

    #print (pos.x, pos.y, theta)

def show_plot():
    ani = FuncAnimation(plt.gcf(), animate, interval = 1000,cache_frame_data=False)
    plt.tight_layout()
    plt.show()
    

def run():
    time_current = time.time()
    print("time_current: ",time_current)
    global pos, goal_x, goal_y, theta
    x_goal = 0.0
    y_goal = 0.0
    break_loop = False
    ang_loop = False
    rospy.init_node('husky_nav', anonymous=True)
    twist = gmsg.Twist()
    #pub = rospy.Publisher('/husky_velocity_controller/cmd_vel', gmsg.Twist, queue_size=1)
    pub = rospy.Publisher('/cmd_vel', gmsg.Twist, queue_size=1)
    pos_sub = rospy.Subscriber('/odometry/filtered', Odometry, callback_pose)
    rate = rospy.Rate(20)
    while not rospy.is_shutdown():
        
        if break_loop == False:
            for r in range(len(goal_x)):
                if r == len(goal_x)-1:
                    break_loop = True
                x_goal = goal_x[r]
                y_goal = goal_y[r]
                print (r, x_goal, y_goal, "\n\n\n")
                while (round(math.sqrt(pow((x_goal-pos.x),2) + pow((y_goal-pos.y),2)), 2) >= 0.1):
                    #print ("here", x_goal, y_goal, round(math.sqrt(pow((x_goal-pos.x),2) + pow((y_goal-pos.y),2))))
                    v, w = controller(x_goal, y_goal)
                    twist.linear.x = v
                    twist.angular.z = w
                    pub.publish(twist)
                #rospy.sleep (0.1) ################
                print (r, round(math.sqrt(pow((x_goal-pos.x),2) + pow((y_goal-pos.y),2)), 2))
                rospy.sleep (0.1)
        rate.sleep()
        time_previous = time_current
        print("time_previous: ",time_previous)
if __name__ == '__main__':
    try:
        run()
        #show_plot()
    except rospy.ROSInterruptException:
        pass
