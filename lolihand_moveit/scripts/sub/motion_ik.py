#!/usr/bin/env python3

import sys
import rospy
import moveit_commander
import math
from tf.transformations import quaternion_from_euler,euler_from_quaternion
from geometry_msgs.msg import Pose
from moveit_commander import RobotState

position = [200,200,-100] #x,y,z　         ※unit : mm

#===============================================================================================================================================================

def m2mm(position):
    for i in range(len(position)):
        position[i] = position[i] *0.001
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
    
    print(f"Sim Position\nx : {pos_x}\ny : {pos_y}\nz : {pos_z}")
    # print(f"Orientation\nx : {ori_x} y : {ori_y} z : {ori_z} w : {ori_w}")
    print(f"Revolute\nroll : {roll} pitch : {pitch} yaw : {yaw}\n")

#================================================================================================================================================================

def main():
    # # moveit_commanderの初期化
    # moveit_commander.roscpp_initialize(sys.argv)
    
    rospy.init_node("motion_ik",anonymous = True)
    
    # MoveGroupCommanderのインスタンス化
    move_group = moveit_commander.MoveGroupCommander("lolihand_ik")
    move_group.set_planning_time(20.0)
    # move_group.set_planner_id("RRT")
    print(move_group.get_end_effector_link())
    
    robot = moveit_commander.RobotCommander()
    
    now_position(move_group)
    
    # 現在のロボットの状態を取得
    current_state = robot.get_current_state()
    
    # print(current_state)

    # 現在の状態をスタート状態として設定
    move_group.set_start_state(current_state)   
    # move_group.set_start_state_to_current_state() 

    arm_length = math.sqrt(position[0]**2 + position[1]**2 + position[2]**2)
    
    if(arm_length <= 359.15):
        print("arm_length : ",arm_length,"\n")
    # ゴール位置の指定
        pose_goal = Pose()
        mm_position = m2mm(position)
        
        pose_goal.position.x =  mm_position[0] * -1
        pose_goal.position.y =  mm_position[1] * -1
        pose_goal.position.z =  mm_position[2]
        pose_goal.orientation.x = 0.0
        pose_goal.orientation.y = 0.0
        pose_goal.orientation.z = 0.0
        pose_goal.orientation.w = 1.0
        
        print(f"Set Position\nx : {pose_goal.position.x*-1000}\ny : {pose_goal.position.y*-1000}\nz : {pose_goal.position.z*1000}")
        
        # joint_goal = move_group.get_current_joint_values()
        # joint_goal[0] = -90 * math.pi / 180
        # joint_goal[1] = 0
        # joint_goal[2] = 0
        # joint_goal[3] = 0
        # # 関節角度によるモーションプランニングと動作の実行
        # move_group.go(joint_goal)
        
        # move_group.set_pose_target(pose_goal)
        move_group.set_joint_value_target(pose_goal,True)
        
        plan = move_group.plan()
        move_group.execute(plan[1],wait=True)
        
    else:
        print(f"ERROR!! Position {position} can't calculate!!")
    
    now_position(move_group)
    print(move_group.get_current_joint_values())
    
    move_group.clear_path_constraints()
    move_group.stop()

if __name__ == "__main__":
    main()
