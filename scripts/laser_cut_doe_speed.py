import rospy
import ezdxf 
import tf 
import math 
import numpy as np
import copy

from geometry_msgs.msg import Pose, PoseStamped
from fc_msgs.srv import ExecuteCartesianTrajectory, SetPose, SetIO
from ezdxf.math import BoundingBox2d, Vec2
import comet_rpc as rpc
import time
from le_classmate_ros.Welder import Welder
from le_classmate_ros.srv import LaserArm, LaserEmit, Weld
from std_srvs.srv import Trigger


CONFIG = {
    "START_XYZ": (0.55, 0.00, 0.2985),
    "FIXED_POWER": 1,
    "FIXED_QUAT": (-0.722, 0, -0.6916, 0),
    "LENGTH_OF_CUT": 0.0254,
    "DIRECTION_OF_CUT": (1, 0),  # Along X axis
    "NUM_STEPS": 4,
    "STEP_OFFSET": 0.01,  # Offset in perpendicular direction for each step
    "USE_LASER": True,
    "START_SPEED_FACTOR": 1,
    "SPEED_FACTOR_STEP": 0.0,
    "SERVER_IP": '192.168.2.151'
}

START_POINT = PoseStamped()
START_POINT.position.x, START_POINT.position.y, START_POINT.position.z = CONFIG["START_XYZ"]
START_POINT.pose.orientation.x, START_POINT.pose.orientation.y, START_POINT.pose.orientation.z, START_POINT.pose.orientation.w = CONFIG["FIXED_QUAT"]

# def init_setup():   

if __name__ == '__main__':

    # 1. SETUP INITIALIZATION
    rospy.init_node('dxf_trajectory')

    rospy.wait_for_service('/real/fc_set_pose')
    rospy.wait_for_service('/real/fc_execute_cartesian_trajectory_async')
    rospy.wait_for_service('/set_override')
    if CONFIG["USE_LASER"]:
        rospy.wait_for_service('/laser_emit_start')
        rospy.wait_for_service('/laser_emit_stop')
        rospy.wait_for_service('/laser_arm')
        rospy.wait_for_service('/laser_disarm')

    set_pose = rospy.ServiceProxy('/real/fc_set_pose', SetPose)
    execTraj = rospy.ServiceProxy('/real/fc_execute_cartesian_trajectory_async', ExecuteCartesianTrajectory)
    set_override = rospy.ServiceProxy('/set_override', Trigger)
    if CONFIG["USE_LASER"]:
        LaserOn = rospy.ServiceProxy('/laser_emit_start', LaserEmit)
        LaserOff = rospy.ServiceProxy('/laser_emit_stop', LaserEmit)
        Laser_Arm = rospy.ServiceProxy('/laser_arm', LaserArm)
        Laser_Disarm = rospy.ServiceProxy('/laser_disarm', LaserArm) 

    server = CONFIG["SERVER_IP"]

    set_override()
    
    print("===================================")
    print("CONFIG: \n", CONFIG)
    
    print("\n1. INITIALIZATION COMPLETE")
    print("===================================")
                
    # 2. APPROACH START POINT
    set_pose(START_POINT.pose, '/base_link', CONFIG["START_SPEED_FACTOR"], CONFIG["START_SPEED_FACTOR"], 'PTP')
    is_z_correct = 'n'
    new_z = CONFIG["START_Z"]
    while is_z_correct.lower() != 'y':
        is_z_correct = input(f"Is Z height {new_z}m correct for starting the cut? (y/n): ")
        while is_z_correct.lower() != 'y' and is_z_correct.lower() != 'n':
            is_z_correct = input("Please enter 'y' or 'n': ")
            
        if is_z_correct.lower() == 'n':
            new_z = float(input("Enter the correct Z height in meters (e.g., 0.300): "))
            START_POINT.pose.position.z = new_z
            set_pose(START_POINT.pose, '/base_link', CONFIG["START_SPEED_FACTOR"], CONFIG["START_SPEED_FACTOR"], 'PTP')

    start_point = copy.deepcopy(START_POINT)
    
    print("\n2. START POINT APPROACHED")
    print("===================================")
    
    # 3. START STEPS
    try:
        cut_dir_perp = (-CONFIG["DIRECTION_OF_CUT"][1], CONFIG["DIRECTION_OF_CUT"][0]) # Perpendicular direction for step offsets
        for step in range(CONFIG["NUM_STEPS"]):
            speed_factor = CONFIG["START_SPEED_FACTOR"] + step * CONFIG["SPEED_FACTOR_STEP"]
            if speed_factor > 1.0:
                break
            print(f"Setting speed factor to {speed_factor} for step {step+1}")
            set_pose(start_point.pose, '/base_link', speed_factor, speed_factor, 'PTP') # Move to start point
            if CONFIG["USE_LASER"]:
                Laser_Arm(True, CONFIG["FIXED_POWER"]) # Re-arm the laser with new power
                time.sleep(2)
                LaserOn(True) # Start laser emission
            end_point = PoseStamped()
            end_point.pose.position.x = start_point.pose.position.x + CONFIG["DIRECTION_OF_CUT"][0]*CONFIG["LENGTH_OF_CUT"]
            end_point.pose.position.y = start_point.pose.position.y + CONFIG["DIRECTION_OF_CUT"][1]*CONFIG["LENGTH_OF_CUT"]
            end_point.pose.position.z = start_point.pose.position.z
            end_point.pose.orientation.x, end_point.pose.orientation.y, end_point.pose.orientation.z, end_point.pose.orientation.w = CONFIG["FIXED_QUAT"]
            set_pose(end_point.pose, '/base_link', speed_factor, speed_factor, 'LIN')
            if CONFIG["USE_LASER"]:
                LaserOff(True) # Stop laser emission
                Laser_Disarm(True, CONFIG["FIXED_POWER"]) # Disarm the laser
                time.sleep(1) # Pause at end point

            start_point = copy.deepcopy(start_point)
            start_point.pose.position.x += cut_dir_perp[0]*CONFIG["STEP_OFFSET"]
            start_point.pose.position.y += cut_dir_perp[1]*CONFIG["STEP_OFFSET"]
            
            time.sleep(1) # Pause at start point
    except Exception as e:
        print(f"Error during cutting: {e}")
        if CONFIG["USE_LASER"]:
            Laser_Disarm(True, CONFIG["FIXED_POWER"])

    end_point = copy.deepcopy(START_POINT)
    end_point.pose.position.z += 0.005  # Move up 5mm
    set_pose(end_point.pose, '/base_link', CONFIG["START_SPEED_FACTOR"], CONFIG["START_SPEED_FACTOR"], 'PTP')

    print("\n3. CUTTING COMPLETE")
    print("===================================")