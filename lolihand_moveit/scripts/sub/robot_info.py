#!/usr/bin/env python
import sys
import moveit_commander
import rospy

def main():
    # moveit_commanderの初期化
    moveit_commander.roscpp_initialize(sys.argv)

    # ノードの初期化
    rospy.init_node('robot_info')

    # RobotCommanderのインスタンス化
    robot = moveit_commander.RobotCommander()

    # MoveGroupCommanderのインスタンス化
    move_group = moveit_commander.MoveGroupCommander("lolihand_ik")

    # ロボットのプランニングフレーム名の取得
    planning_frame = move_group.get_planning_frame()
    print(f"planning_frame:{planning_frame}")
    # エンドエフェクタリンク名の取得
    end_effector_link = move_group.get_end_effector_link()
    print(f"end_effector_link:{end_effector_link}")

    # ロボット内のグループ名のリストの取得
    group_names = robot.get_group_names()
    print(f"group_names:{group_names}")

    # ロボットの現在の状態の取得
    current_state = robot.get_current_state()
    print("\ncurrent_state:\n",current_state)
    
    print("\ncurrent_state type:",type(current_state))

    # ノード終了まで待機
    rospy.spin()

if __name__ == "__main__":
    main()
