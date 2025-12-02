#!/usr/bin/env python

import sys
import rospy
import moveit_commander
import math
from tf.transformations import quaternion_from_euler,euler_from_quaternion

def m2mm(position):
    for i in range(len(position)):
        position[i] = position[i] / 1000
    
    # print("Position : ",position)
    return position

def now_position(move_group):
    pos_x = round(move_group.get_current_pose().pose.position.x *-1000, 3)
    pos_y = round(move_group.get_current_pose().pose.position.y *-1000, 3)
    pos_z = round(move_group.get_current_pose().pose.position.z *1000, 3)
    
    ori_x = move_group.get_current_pose().pose.orientation.x
    ori_y = move_group.get_current_pose().pose.orientation.y
    ori_z = move_group.get_current_pose().pose.orientation.z
    ori_w = move_group.get_current_pose().pose.orientation.w
    
    e = euler_from_quaternion((ori_x, ori_y, ori_z, ori_w))
    
    roll = round(math.degrees(e[0]), 3)
    pitch = round(math.degrees(e[1]), 3)
    yaw = round(math.degrees(e[2]), 3)
    
    print(f"Position\nx : {pos_x} y : {pos_y} z : {pos_z}")
    print(f"Revolute\nroll : {roll} pitch : {pitch} yaw : {yaw}")

def main():
    # moveit_commanderの初期化
    moveit_commander.roscpp_initialize(sys.argv)
    
    rospy.init_node("motion_ik")
    
    # MoveGroupCommanderのインスタンス化
    move_group = moveit_commander.MoveGroupCommander("lolihand_ik")
    
    now_position(move_group)
    print(move_group.get_current_joint_values())
    
    move_group.stop()
    

if __name__ == "__main__":
    main()
