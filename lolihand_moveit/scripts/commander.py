#!/usr/bin/env python3
import sys
import rospy
import tkinter as tk
from lolihand_moveit.msg import ik_set_param, ik_result, robot_set_param, robot_state
from concurrent.futures import ThreadPoolExecutor
import datetime
from math import pi, sqrt, sin, cos, atan

DEBUG_RCV = 0   # topicの購読
DEBUG_KEY = 0   # キーボード入力
DEBUG_CAL = 0   # 計算
DEBUG_SND = 0   # topicの送信

# parameter
ROSPY_RATE = 10
COORDINATE_RATE = 10
VELOCITY_RATE = 100

CDN_FONT_SIZE = 60
ANG_FONT_SIZE = 40
WORD_FONT_SIZE = 40

# =========================================================================================================================================================

# 通信周り
class communication():
    def __init__(self):
        rospy.init_node("Commander_GUI", anonymous = True)
        
        self.pub_ik_set = rospy.Publisher("ik_set_param", ik_set_param, queue_size=10)
        self.pub_robot_set_param = rospy.Publisher("robot_set_param", robot_set_param, queue_size=10)
        
        self.r_ik = rospy.Rate(ROSPY_RATE)
        self.r_rb = rospy.Rate(ROSPY_RATE)
        
        self.ik_set_param = ik_set_param()
        self.ik_result = ik_result()
        self.robot_set_param = robot_set_param()
        self.robot_state = robot_state()
        
        self.ik_set_param.coordinate = [0, 0, 0]
        self.ik_set_param.angle = [0, 0, 0, 0]
        self.ik_set_param.mode = True 
        
        self.robot_set_param.position = [0, 500, 500, 1000, 500]
        self.robot_set_param.time = [500, 500, 500, 500, 500]
        
        self.ik_result.ik_coordinate = [0, 0, 0]
        self.ik_result.ik_angle = [0, 0, 0, 0]
        
        self.robot_state.position = [0, 0, 0, 0, 0]
        
        self.pre_set_position = [0, 500, 500, 1000, 500]
    
    # ik_set_paramの送信
    def ik_set_param_send(self):
        while True:
            if(not rospy.is_shutdown()):
                if(not self.ik_result.state):
                    if(self.ik_set_param.mode):
                        self.pub_ik_set.publish(self.ik_set_param)
                        self.force_angle()
                        
                        if (DEBUG_SND):
                            now_time = now_time_get()
                            print(now_time)
                            print(f"send IK Set Param :\n Coordinate {self.ik_set_param.coordinate}\n Angle {self.ik_set_param.angle}\n MODE {self.ik_set_param.mode}\n")
                    
                    elif(self.coordinate_check(self.ik_set_param.coordinate[0], self.ik_set_param.coordinate[1], self.ik_set_param.coordinate[2])):
                        self.pub_ik_set.publish(self.ik_set_param)
                        
                        if (DEBUG_SND):
                            now_time = now_time_get()
                            print(now_time)
                            print(f"send IK Set Param :\n Coordinate {self.ik_set_param.coordinate}\n Angle {self.ik_set_param.angle}\n MODE {self.ik_set_param.mode}\n")
                    
                    
                else:
                    self.ik_set_param.mode = False
                    gui.mode_canvas.itemconfig(gui.mode_circle, fill="green")
                    
                self.r_ik.sleep()
    
    # robot_set_paramの送信
    def robot_state_send(self):
        if(not rospy.is_shutdown()):
            self.position_check()
            self.vel2time()
            
            if(any(value != 0 for value in self.robot_set_param.time) and (not self.ik_set_param.mode)):
                self.pub_robot_set_param.publish(self.robot_set_param)
                
                if (DEBUG_SND):
                    now_time = now_time_get()
                    print(now_time)
                    print(f"send Robot State :\n Position {self.robot_set_param.position}\n Time {self.robot_set_param.time}\n")
                
                self.robot_set_param.time = [0, 0, 0, 0, 0]
            
            # 直前データ読み込み
            if (self.pre_set_position != self.robot_set_param.position):
                self.pre_set_position = []
                for index, value in enumerate(self.robot_set_param.position):
                    self.pre_set_position.append(value)
    
    # 角度強制移動時の送信
    def force_angle(self):
        self.ang2pos(self.ik_set_param.angle)
        self.position_check()
        self.vel2time()
        
        self.pub_robot_set_param.publish(self.robot_set_param)
        
        if (DEBUG_SND):
            now_time = now_time_get()
            print(now_time)
            print(f"send Robot State :\n Position {self.robot_set_param.position}\n Time {self.robot_set_param.time}\n")
        
        self.robot_set_param.time = [0, 0, 0, 0, 0]
        
        if (self.pre_set_position != self.robot_set_param.position):
            self.pre_set_position = []
            for index, value in enumerate(self.robot_set_param.position):
                self.pre_set_position.append(value)
    
    # Subscriberの設定
    def subscriber(self):
        rospy.Subscriber("ik_result", ik_result, self.recieve_ik_result)
        rospy.Subscriber("robot_state", robot_state, self.recieve_robot_state)
        rospy.spin()
    
    # ik_resultの取得
    def recieve_ik_result(self, data):
        self.ik_result.state = False
        self.ik_result.ik_coordinate = []
        self.ik_result.ik_angle = []
        
        for index, value in enumerate(data.ik_coordinate):
            self.ik_result.ik_coordinate.append(round(value,2))
        
        for index, value in enumerate(data.ik_angle):
            self.ik_result.ik_angle.append(value)
        
        self.ik_result.state = data.state
        
        if(self.ik_result.state):
            gui.rviz_state_canvas.itemconfig(gui.rviz_state_circle, fill="red")
        else:
            gui.rviz_state_canvas.itemconfig(gui.rviz_state_circle, fill="green")
        
        if(self.ik_result.ik_angle != []):
            self.ang2pos(self.ik_result.ik_angle)
            
            gui.ik_coordinate_x_label.config(text = "x : " + str(self.ik_result.ik_coordinate[0]))
            gui.ik_coordinate_y_label.config(text = "y : " + str(self.ik_result.ik_coordinate[1]))
            gui.ik_coordinate_z_label.config(text = "z : " + str(self.ik_result.ik_coordinate[2]))
        
        if(DEBUG_RCV):
            print(f"Recieve IK Result :\n {self.ik_result.ik_coordinate}\n {self.ik_result.ik_angle}\n {self.ik_result.state}")
        
        self.robot_state_send()
    
    # robot_stateの取得
    def recieve_robot_state(self, data):
        self.robot_state.position = []
        
        for index, value in enumerate(data.position):
            self.robot_state.position.append(value)
        
        gui.robot_angle_1_label.config(text = "P1 : " + str(self.robot_state.position[0]))
        gui.robot_angle_2_label.config(text = "P2 : " + str(self.robot_state.position[1]))
        gui.robot_angle_3_label.config(text = "P3 : " + str(self.robot_state.position[2]))
        gui.robot_angle_4_label.config(text = "P4 : " + str(self.robot_state.position[3]))
        gui.robot_angle_5_label.config(text = "P5 : " + str(self.robot_state.position[4]))
        
        if(DEBUG_RCV):
            print(f"Recieve Robot State :\n {self.robot_state.position}\n")
    
    # positionの値チェック
    def position_check(self):
        if self.robot_set_param.position[0] > 900:
            self.robot_set_param.position[0] = 900
            
        if self.robot_set_param.position[0] < 0:
            self.robot_set_param.position[0] = 0
            
        if self.robot_set_param.position[1] > 560:
            self.robot_set_param.position[1] = 560
            
        if self.robot_set_param.position[1] < 60:
            self.robot_set_param.position[1] = 60
            
        if self.robot_set_param.position[2] > 885:
            self.robot_set_param.position[2] = 885
            
        if self.robot_set_param.position[2] < 125:
            self.robot_set_param.position[2] = 125
            
        if self.robot_set_param.position[3] > 1000:
            self.robot_set_param.position[3] = 1000
            
        if self.robot_set_param.position[3] < 540:
            self.robot_set_param.position[3] = 540
            
        if self.robot_set_param.position[4] > 880:
            self.robot_set_param.position[4] = 880
            
        if self.robot_set_param.position[4] < 130:
            self.robot_set_param.position[4] = 130

    # 座標判定
    def coordinate_check(self, x, y, z):
        arm = round(sqrt(x**2 + y**2 + z**2), 2)
        
        if(DEBUG_CAL):
            print("Arm Length : ",arm)
        
        return (arm <= 359.14)and(arm >= 138.71)
    
    # 速度→移動時間
    def vel2time(self):
        self.robot_set_param.time = []
        for index,vel in enumerate(gui.set_velocity):
            if (vel > 0):
                cal_time = int(abs(self.robot_set_param.position[index] - self.pre_set_position[index]) *1000 / vel)
                self.robot_set_param.time.append(cal_time)

    # Rviz角度→サーボモータ角度
    def ang2pos(self, angle):
        self.robot_set_param.position = []
        
        pos1 = int(750/pi * angle[0] + 375)
        pos2 = int(-750/pi * angle[1] + 500)
        pos3 = int(760/pi  * angle[2] + 505)
        pos4 = int(-750/pi * angle[3] + 1000)
        pos5 = int(750/pi * self.cal_deg5(angle[0], angle[1], angle[2]) + 505)
        
        self.robot_set_param.position.append(pos1)
        self.robot_set_param.position.append(pos2)
        self.robot_set_param.position.append(pos3)
        self.robot_set_param.position.append(pos4)
        self.robot_set_param.position.append(pos5)
        
        if(DEBUG_CAL):
            print(f"Angle to Position\n {angle}\n {self.robot_set_param.position}\n")

    # サーボモータ角度→Rviz角度
    def pos2ang(self):
        self.ik_result.ik_angle = []
        
        ang1 = pi/750 * (self.robot_set_param.position[0] - 375)
        ang2 = -pi/750 * (self.robot_set_param.position[1] - 500)
        ang3 = pi/760  * (self.ik_result.ik_angle[2] - 505)
        ang4 = -pi/750 * (self.ik_result.ik_angle[3] - 1000)
        ang5 = pi/750  * (self.ik_result.ik_angle[4] - 505)
        
        self.ik_result.ik_angle.append(ang1)
        self.ik_result.ik_angle.append(ang2)
        self.ik_result.ik_angle.append(ang3)
        self.ik_result.ik_angle.append(ang4)
        self.ik_result.ik_angle.append(ang5)
        
        if(DEBUG_CAL):
            print(f"Position to Angle\n {self.robot_set_param.position}\n {self.ik_result.ik_angle}\n")
    
    # 手先の回転角の導出
    def cal_deg5(self, theta1, theta2, theta3):
        theta1d = theta1 + pi/2
        theta2d = -theta2 + pi/2
        x = -sin(theta2d)*cos(theta3)
        y = cos(theta1d)*sin(theta3) + sin(theta1d)*cos(theta2d)*cos(theta3)
        z = sin(theta1d)*sin(theta3) - cos(theta1d)*cos(theta2d)*cos(theta3)
        
        if(x == 0 and y == 0):
            if(z >= 0):
                face_angle = pi/2
            elif(z < 0):
                face_angle = -pi/2
        else:
            face_angle =atan(z / sqrt(x**2 + y**2))
        
        deg5 = gui.hand_angle - face_angle
        
        return deg5

# =========================================================================================================================================================

class gui():
    def __init__(self):
        # GUI表示で使う変数
        self.set_coordinate = [0, 0, 0]
        self.hand_angle = 0
        self.set_velocity = [500, 500, 500, 500, 500]
        
        # tkinter起動
        self.root = tk.Tk()
        
        self.set_coordinate_label = tk.Label(self.root, text="設定座標", font=("Arial", WORD_FONT_SIZE))
        self.set_coordinate_x_label = tk.Label(self.root, text="x : 0", font=("Arial", CDN_FONT_SIZE))
        self.set_coordinate_y_label = tk.Label(self.root, text="y : 0", font=("Arial", CDN_FONT_SIZE))
        self.set_coordinate_z_label = tk.Label(self.root, text="z : 0", font=("Arial", CDN_FONT_SIZE))
        
        self.ik_coordinate_label = tk.Label(self.root, text="Rviz 座標", font=("Arial", WORD_FONT_SIZE))
        self.ik_coordinate_x_label = tk.Label(self.root, text="x : 0", font=("Arial", CDN_FONT_SIZE))
        self.ik_coordinate_y_label = tk.Label(self.root, text="y : 0", font=("Arial", CDN_FONT_SIZE))
        self.ik_coordinate_z_label = tk.Label(self.root, text="z : 0", font=("Arial", CDN_FONT_SIZE))
        
        self.velocity_label = tk.Label(self.root, text="関節速度", font=("Arial", WORD_FONT_SIZE))
        self.velocity_1_label = tk.Label(self.root, text="v1 : 500", font=("Arial", ANG_FONT_SIZE))
        self.velocity_2_label = tk.Label(self.root, text="v2 : 500", font=("Arial", ANG_FONT_SIZE))
        self.velocity_3_label = tk.Label(self.root, text="v3 : 500", font=("Arial", ANG_FONT_SIZE))
        self.velocity_4_label = tk.Label(self.root, text="v4 : 500", font=("Arial", ANG_FONT_SIZE))
        self.velocity_5_label = tk.Label(self.root, text="v5 : 500", font=("Arial", ANG_FONT_SIZE))
        
        self.robot_angle_label = tk.Label(self.root, text="ロボット 関節角度", font=("Arial", WORD_FONT_SIZE))
        self.robot_angle_1_label = tk.Label(self.root, text="P1 : 1000", font=("Arial", ANG_FONT_SIZE))
        self.robot_angle_2_label = tk.Label(self.root, text="P2 : 1000", font=("Arial", ANG_FONT_SIZE))
        self.robot_angle_3_label = tk.Label(self.root, text="P3 : 1000", font=("Arial", ANG_FONT_SIZE))
        self.robot_angle_4_label = tk.Label(self.root, text="P4 : 1000", font=("Arial", ANG_FONT_SIZE))
        self.robot_angle_5_label = tk.Label(self.root, text="P5 : 1000", font=("Arial", ANG_FONT_SIZE))
        
        self.rviz_state_label = tk.Label(self.root, text="Rviz State", font=("Arial", 30))
        self.mode_label = tk.Label(self.root, text="MODE", font=("Arial", 30))
        
        self.rviz_state_canvas = tk.Canvas(self.root, width=100, height=100)
        self.mode_canvas = tk.Canvas(self.root, width=100, height=100)
        
        self.rviz_state_circle = self.rviz_state_canvas.create_oval(5, 5, 95, 95, fill="green")
        self.mode_circle = self.mode_canvas.create_oval(5, 5, 95, 95, fill="red")
        
        self.tkinter_setup()
    
    # tkinter初期設定
    def tkinter_setup(self):
        self.root.title("Commander GUI")
        self.root.geometry("1400x650+100+100")
        
        self.set_coordinate_label.place(x = 0, y = 0)
        self.set_coordinate_x_label.place(x = 20, y = 60)
        self.set_coordinate_y_label.place(x = 345, y = 60)
        self.set_coordinate_z_label.place(x = 670, y = 60)
        
        self.ik_coordinate_label.place(x = 0, y = 170)
        self.ik_coordinate_x_label.place(x = 20, y = 230)
        self.ik_coordinate_y_label.place(x = 420, y = 230)
        self.ik_coordinate_z_label.place(x = 820, y = 230)
        
        self.velocity_label.place(x = 0, y = 340)
        self.velocity_1_label.place(x = 0, y = 410)
        self.velocity_2_label.place(x = 275, y = 410)
        self.velocity_3_label.place(x = 550, y = 410)
        self.velocity_4_label.place(x = 825, y = 410)
        self.velocity_5_label.place(x = 1100, y = 410)
        
        self.robot_angle_label.place(x = 0, y = 490)
        self.robot_angle_1_label.place(x = 0, y = 560)
        self.robot_angle_2_label.place(x = 275, y = 560)
        self.robot_angle_3_label.place(x = 550, y = 560)
        self.robot_angle_4_label.place(x = 825, y = 560)
        self.robot_angle_5_label.place(x = 1100, y = 560)
        
        self.rviz_state_label.place(x = 950, y = 0)
        self.mode_label.place(x = 1200, y = 0)
        
        self.rviz_state_canvas.place(x = 990, y = 60)
        self.mode_canvas.place(x = 1215, y = 60)
        
        if(not communication.coordinate_check(self.set_coordinate[0],self.set_coordinate[1],self.set_coordinate[2])):
            self.set_coordinate_x_label.config(fg = "red")
            self.set_coordinate_y_label.config(fg = "red")
            self.set_coordinate_z_label.config(fg = "red")
        else:
            self.set_coordinate_x_label.config(fg = "black")
            self.set_coordinate_y_label.config(fg = "black")
            self.set_coordinate_z_label.config(fg = "black")
    
    def enter_key(self,event):
        communication.ik_set_param.coordinate = []
        for i in range(3):
            communication.ik_set_param.coordinate.append(self.set_coordinate[i])
    
    # キー入力
    def on_press(self, key):
        try:
            if (DEBUG_KEY):
                print(key.keysym)
            
            if key.char == 'q':
                for i in range(5):
                    self.set_velocity[i] = self.set_velocity[i] + VELOCITY_RATE
            elif key.char == 'a':
                for i in range(5):
                    self.set_velocity[i] = self.set_velocity[i] - VELOCITY_RATE
            
            if key.char == 'w':
                self.set_coordinate[0] = self.set_coordinate[0] + COORDINATE_RATE
            elif key.char == 's':
                self.set_coordinate[0] = self.set_coordinate[0] - COORDINATE_RATE
                
            if key.char == 'e':
                self.set_coordinate[1] = self.set_coordinate[1] + COORDINATE_RATE
            elif key.char == 'd':
                self.set_coordinate[1] = self.set_coordinate[1] - COORDINATE_RATE
                
            if key.char == 'r':
                self.set_coordinate[2] = self.set_coordinate[2] + COORDINATE_RATE
            elif key.char == 'f':
                self.set_coordinate[2] = self.set_coordinate[2] - COORDINATE_RATE
                
            if key.char == 't':
                self.set_velocity[0] = self.set_velocity[0] + VELOCITY_RATE
            elif key.char == 'g':
                self.set_velocity[0] = self.set_velocity[0] - VELOCITY_RATE
                
            if key.char == 'y':
                self.set_velocity[1] = self.set_velocity[1] + VELOCITY_RATE
            elif key.char == 'h':
                self.set_velocity[1] = self.set_velocity[1] - VELOCITY_RATE
            
            if key.char == 'u':
                self.set_velocity[2] = self.set_velocity[2] + VELOCITY_RATE
            elif key.char == 'j':
                self.set_velocity[2] = self.set_velocity[2] - VELOCITY_RATE
            
            if key.char == 'i':
                self.set_velocity[3] = self.set_velocity[3] + VELOCITY_RATE
            elif key.char == 'k':
                self.set_velocity[3] = self.set_velocity[3] - VELOCITY_RATE
            
            if key.char == 'o':
                self.set_velocity[4] = self.set_velocity[4] + VELOCITY_RATE
            elif key.char == 'l':
                self.set_velocity[4] = self.set_velocity[4] - VELOCITY_RATE
            
            if key.char == '2':
                communication.ik_set_param.angle = [-pi/2, 0, 0, 0]
                communication.ik_set_param.mode = True
                self.mode_canvas.itemconfig(self.mode_circle, fill="red")
            
            if key.char == '6':
                communication.ik_set_param.angle = [-pi/2, pi/2, 0, 0]
                communication.ik_set_param.mode = True
                self.mode_canvas.itemconfig(self.mode_circle, fill="red")
            
            if key.char == '8':
                communication.ik_set_param.angle = [pi/2, 0, 0, 0]
                communication.ik_set_param.mode = True
                self.mode_canvas.itemconfig(self.mode_circle, fill="red")
            
            if key.char == '3':
                communication.ik_set_param.angle = [-pi/4, pi/4, 0, 0]
                communication.ik_set_param.mode = True
                self.mode_canvas.itemconfig(self.mode_circle, fill="red")
            
            if key.char == '9':
                communication.ik_set_param.angle = [pi/4, pi/4, 0, 0]
                communication.ik_set_param.mode = True
                self.mode_canvas.itemconfig(self.mode_circle, fill="red")
            
            if key.char == '0':
                communication.ik_set_param.angle = [0, 0, 0, 0]
                communication.ik_set_param.mode = True
                self.mode_canvas.itemconfig(self.mode_circle, fill="red")
            
            for i in range(5):
                if(self.set_velocity[i] < 0):
                    self.set_velocity[i] = 0
            
            if(not communication.coordinate_check(self.set_coordinate[0],self.set_coordinate[1],self.set_coordinate[2])):
                self.set_coordinate_x_label.config(fg = "red")
                self.set_coordinate_y_label.config(fg = "red")
                self.set_coordinate_z_label.config(fg = "red")
            else:
                self.set_coordinate_x_label.config(fg = "black")
                self.set_coordinate_y_label.config(fg = "black")
                self.set_coordinate_z_label.config(fg = "black")
            
            self.set_coordinate_x_label.config(text = "x : " + str(self.set_coordinate[0]))
            self.set_coordinate_y_label.config(text = "y : " + str(self.set_coordinate[1]))
            self.set_coordinate_z_label.config(text = "z : " + str(self.set_coordinate[2]))
            
            self.velocity_1_label.config(text = "v1 : " + str(self.set_velocity[0]))
            self.velocity_2_label.config(text = "v2 : " + str(self.set_velocity[1]))
            self.velocity_3_label.config(text = "v3 : " + str(self.set_velocity[2]))
            self.velocity_4_label.config(text = "v4 : " + str(self.set_velocity[3]))
            self.velocity_5_label.config(text = "v5 : " + str(self.set_velocity[4]))
            
        except:
            pass

# ===========================================================================================================================================================

# 現在時間の取得
def now_time_get():
    now_time = datetime.datetime.now()
    now_time = now_time.strftime('%Y/%m/%d %H:%M:%S')
    return now_time

# ===========================================================================================================================================================

if __name__ == "__main__":
    communication = communication()
    gui = gui()
    
    executor = ThreadPoolExecutor(max_workers=3)
    
    executor.submit(communication.subscriber)
    executor.submit(communication.ik_set_param_send)
    executor.submit(communication.robot_state_send)
    
    gui.root.bind("<Return>", gui.enter_key)
    gui.root.bind("<KeyPress>", gui.on_press) # キー入力時の関数
    gui.root.mainloop()