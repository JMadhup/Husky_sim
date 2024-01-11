#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import LaserScan
# from nrcg.msg import Line
import numpy as np
from math import atan2,degrees

class LineDetectionNode:

    def __init__(self) -> None:
        
        self.threshold_distance=0.5
        self.max_iterations=100
        self.min_inliers=10
        self.angle_threshold=15.0
        self.min_distance_between_lines=0.2
        rospy.Subscriber("/scan",LaserScan,self.laser_cb)
    
    def laser_cb(self,msg):

        ranges=np.array(msg.ranges)
        valid_ranges=np.isfinite(ranges)
        valid_indices=[]
        for i,j in enumerate(valid_ranges):
            if j:
                valid_indices.append(i)
        
        lines=self.ransac_line_detection(ranges,valid_indices)
        self.visualize_lines(lines)

    def ransac_line_detection(self,scan_ranges,valid_indices):

        best_line=(0,0)
        best_inliers=[]
        
        for _ in range(self.max_iterations):

            sample_indices=np.random.choice(valid_indices,size=2,replace=False)
            p1=scan_ranges[valid_indices[0]]
            p2=scan_ranges[valid_indices[1]]

            slope=(p2-p1)/(sample_indices[1]-sample_indices[0])
            intercept=p1-slope*sample_indices[0]

            distances=np.abs(scan_ranges-(slope*np.arange(len(scan_ranges))+intercept))

            inliers=np.where(distances<self.threshold_distance)[0]

            
        
if __name__=="__main__":

    rospy.init_node("laser_detect_node")
    try:
        l=LineDetectionNode()
        rospy.spin()
    
    except rospy.ROSInterruptException:
        pass
