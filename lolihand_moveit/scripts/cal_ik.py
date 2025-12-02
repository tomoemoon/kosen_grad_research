#!/usr/bin/env python3
import sys
import rospy
import moveit_commander
import math
from tf.transformations import quaternion_from_euler,euler_from_quaternion
from geometry_msgs.msg import Pose
from lolihand_moveit.msg import ik_result,ik_set_param
from concurrent.futures import ThreadPoolExecutor

DEBUG_IK = 0
DEBUG_FRAG = 0
DEBUG_SND = 0
DEBUG_RCV = 0

ROSPY_RATE = 30

# ================================================================================================================================================================

# 通信周り
class communication():
    def __init__(self):
        # GUIで設定した変数用
        self.ik_set_param = ik_set_param()
        self.ik_set_param.coordinate = [0,0,0]
        self.ik_set_param.angle = [0,0,0,0]
        self.ik_set_param.mode = False
        
        self.pre_coordinate = [0,0,0]
        
        self.r = rospy.Rate(ROSPY_RATE)
        
        self.pub_ik_result = rospy.Publisher("ik_result", ik_result, queue_size=10)
    
    # Subscriberの設定
    def subscriber(self):
        rospy.Subscriber('ik_set_param', ik_set_param, self.listening_ik_set_param)
        rospy.spin()
    
    # ik_set_paramの取得
    def listening_ik_set_param(self, data):
        self.ik_set_param.coordinate = []
        self.ik_set_param.angle = []
        self.ik_set_param.mode = False
        
        for index, value in enumerate(data.coordinate):
            self.ik_set_param.coordinate.append(value)
        
        for index, value in enumerate(data.angle):
            self.ik_set_param.angle.append(value)
        
        self.ik_set_param.mode = data.mode
        
        if(DEBUG_RCV):
            print(f"Recieve Data:\n {self.ik_set_param.coordinate}\n {self.ik_set_param.angle}\n {self.ik_set_param.mode}")
        
        # 角度によるモーションプランニング
        if(self.ik_set_param.mode):
            ik.move_angle()
            
            #設定角度の初期化
            self.ik_set_param.angle = []
            for i in range(4):
                self.ik_set_param.angle.append(0)
        
        # 逆運動学によるモーションプランニング
        elif(self.pre_coordinate != self.ik_set_param.coordinate):
            ik.calculate_ik()
            
            # 直前データの読み込み
            self.pre_coordinate = []
            for index, value in enumerate(self.ik_set_param.coordinate):
                self.pre_coordinate.append(value)
    
    # ik_resultの送信
    def publish_ik_result(self):
        while True:
            if(not rospy.is_shutdown()):
                self.pub_ik_result.publish(ik.ik_result)
                
                if (DEBUG_SND):
                    print(f"Send Data :\n State {ik.ik_result.state}\n Coordinate {ik.ik_result.ik_coordinate}\n Angle {ik.ik_result.ik_angle}")
                
                self.r.sleep()

# ================================================================================================================================================================

class ik():
    def __init__(self):
        # Rvizから取得した変数用
        self.ik_result = ik_result()
        self.ik_result.state = False
        self.ik_result.ik_angle = [0,0,0,0]
        self.ik_result.ik_coordinate = [0,0,0]
        
        self.mm_set_coordinate = [0,0,0]
        
        self.moveit_set()
    
    # moveit commanderの初期設定
    def moveit_set(self):
        rospy.init_node("calculate_ik",anonymous = True)
        
        # moveit_commanderの初期化
        moveit_commander.roscpp_initialize(sys.argv)
        self.move_group = moveit_commander.MoveGroupCommander("lolihand_ik")
        self.move_group.set_planning_time(15.0) 
        
        self.set_now_position()
        
        self.now_position_get()
    
    # 現在のロボットの状態を取得→設定
    def set_now_position(self):
        robot = moveit_commander.RobotCommander()
        current_state = robot.get_current_state()
        self.move_group.set_start_state(current_state)   
    
    # 現在座標・関節角度の取得
    def now_position_get(self):
        self.ik_result.ik_coordinate = []
        self.ik_result.ik_angle = []
        
        pos_x = round(self.move_group.get_current_pose().pose.position.x *-1000, 3)
        pos_y = round(self.move_group.get_current_pose().pose.position.y *-1000, 3)
        pos_z = round(self.move_group.get_current_pose().pose.position.z *1000, 3)
        
        ori_x = self.move_group.get_current_pose().pose.orientation.x
        ori_y = self.move_group.get_current_pose().pose.orientation.y
        ori_z = self.move_group.get_current_pose().pose.orientation.z
        ori_w = self.move_group.get_current_pose().pose.orientation.w
        
        e = euler_from_quaternion((ori_x, ori_y, ori_z, ori_w))
        
        roll = round(math.degrees(e[0]), 3)
        pitch = round(math.degrees(e[1]), 3)
        yaw = round(math.degrees(e[2]), 3)
        
        self.ik_result.ik_coordinate = [pos_x, pos_y, pos_z]
        now_angle = self.move_group.get_current_joint_values()
        
        for i in range(4):
            self.ik_result.ik_angle.append(round(now_angle[i],3))
        
        print(f"Sim Position\n x : {self.ik_result.ik_coordinate[0]}\n y : {self.ik_result.ik_coordinate[1]}\n z : {self.ik_result.ik_coordinate[2]}")
        # print(f"Orientation\nx : {ori_x} y : {ori_y} z : {ori_z} w : {ori_w}")
        print(f"Revolute\n roll : {roll}\n pitch : {pitch}\n yaw : {yaw}")
        print("Joint angle\n",self.ik_result.ik_angle,"\n")
    
    # m→mm変換
    def m2mm(self):
        for i in range(len(communication.ik_set_param.coordinate)):
            self.mm_set_coordinate[i] = communication.ik_set_param.coordinate[i] *0.001
    
    # フラッグ起動
    def ik_ON(self):
        self.ik_result.state = True
        
        if(DEBUG_FRAG):
            print("== IK & motion planning Processing ... == \n")
    
    # フラッグ停止
    def ik_OFF(self):
        self.ik_result.state = False
        
        if(DEBUG_FRAG):
            print("== IK & motion planning END == \n")
    
    # ikの計算
    def calculate_ik(self):
        print("== Calculate IK ==")
        
        # ゴール位置の指定
        pose_goal = Pose()
        self.m2mm()
        
        pose_goal.position.x =  self.mm_set_coordinate[0] * -1
        pose_goal.position.y =  self.mm_set_coordinate[1] * -1
        pose_goal.position.z =  self.mm_set_coordinate[2]
        pose_goal.orientation.x = 0.0
        pose_goal.orientation.y = 0.0
        pose_goal.orientation.z = 0.0
        pose_goal.orientation.w = 1.0
        
        if(DEBUG_IK):
            print(f"Set Position\nx : {pose_goal.position.x*-1000}\ny : {pose_goal.position.y*-1000}\nz : {pose_goal.position.z*1000}")
        
        self.move_group.set_joint_value_target(pose_goal,True)
        
        self.set_now_position()
        
        # ikの計算・モーションプランニング
        self.ik_ON()
        plan = self.move_group.plan()
        self.move_group.execute(plan[1],wait=True)
        
        self.now_position_get()
        
        # 後処理
        self.ik_OFF()
        self.move_group.clear_path_constraints()
        self.move_group.stop()

    # 角度司令の反映
    def move_angle(self):
        self.ik_ON()
        print("== MOVE Angle ==")
        
        #目標角度
        joint_goal = self.move_group.get_current_joint_values()
        for i in range(4):
            joint_goal[i] = communication.ik_set_param.angle[i]    
        
        self.set_now_position()
        
        # 関節角度によるモーションプランニングと動作の実行
        
        self.move_group.go(joint_goal, wait=True)
        self.now_position_get()
        
        self.ik_OFF()
        self.move_group.clear_path_constraints()
        self.move_group.stop()

# ================================================================================================================================================================

if __name__ == "__main__":
    ik = ik()
    communication = communication()
    
    executor = ThreadPoolExecutor(max_workers = 2)
    
    executor.submit(communication.subscriber)
    executor.submit(communication.publish_ik_result)