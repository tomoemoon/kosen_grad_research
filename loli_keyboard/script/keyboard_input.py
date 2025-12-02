#!/usr/bin/env python3
import sys
import rospy
import tkinter as tk
from loli_keyboard.msg import robot_position
import concurrent.futures
import datetime

DEBUG = 1   
#0 -> NORMAL_MODE  1 -> DEBUG_MODE

# parameter
ROSPY_RATE = 10
DEGREE_RATE = 10

# =========================================================================================================================================================

class teleop():
    
    # 初期設定
    def __init__(self):
        rospy.init_node("keyboard_input", anonymous = True)
        self.pub = rospy.Publisher("RobotPosition", robot_position, queue_size=10)
        self.data = robot_position()
        self.r = rospy.Rate(ROSPY_RATE)
        
        self.data.id = []
        self.data.velocity = []
        self.data.coordinate = []
        
        self.data.degree = [0, 500, 500, 1000, 500]
        
        for i in range(5):
            self.data.id.append(i+1) 
            self.data.velocity.append(2000) 
        for i in range(6):
            self.data.coordinate.append(0.0)
            
        if(DEBUG):
            print("System : List Setup")
            print("id :",self.data.id)
            print("degree :",self.data.degree)
            print("velocity :",self.data.velocity)
            print("coordinate :",self.data.coordinate)
            print("\n")
            
    # topicの送信
    def keyboard_topic_send(self):
        while True:
            if not rospy.is_shutdown():
                self.degree_check()
                self.pub.publish(self.data)
                
                if (DEBUG):
                    now_time = now_time_get()
                    print(now_time)
                    print("send data :",self.data.degree,self.data.velocity)
                
                self.data.id = []
                self.data.velocity = []
                
                for i in range(5):
                    self.data.id.append(i+1) 
                    self.data.velocity.append(2000) 
                
                self.r.sleep()
    
    # degreeの値チェック
    def degree_check(self):
        if self.data.degree[0] > 900:
            self.data.degree[0] = 900
            
        if self.data.degree[0] < 0:
            self.data.degree[0] = 0
            
        if self.data.degree[1] > 560:
            self.data.degree[1] = 560
            
        if self.data.degree[1] < 60:
            self.data.degree[1] = 60
            
        if self.data.degree[2] > 885:
            self.data.degree[2] = 885
            
        if self.data.degree[2] < 125:
            self.data.degree[2] = 125
            
        if self.data.degree[3] > 1000:
            self.data.degree[3] = 1000
            
        if self.data.degree[3] < 540:
            self.data.degree[3] = 540
            
        if self.data.degree[4] > 880:
            self.data.degree[4] = 880
            
        if self.data.degree[4] < 130:
            self.data.degree[4] = 130
        
    # キー入力
    def on_press(self,key):
        try:
            if (DEBUG):
                print(key.keysym)
            
            if key.char == 'w':
                self.data.degree[0] = round(self.data.degree[0] + DEGREE_RATE ,3)
            elif key.char == 's':
                self.data.degree[0] = round(self.data.degree[0] - DEGREE_RATE ,3)
                
            if key.char == 'e':
                self.data.degree[1] = round(self.data.degree[1] + DEGREE_RATE ,3)
            elif key.char == 'd':
                self.data.degree[1] = round(self.data.degree[1] - DEGREE_RATE ,3)
                
            if key.char == 'r':
                self.data.degree[2] = round(self.data.degree[2] + DEGREE_RATE ,3)
            elif key.char == 'f':
                self.data.degree[2] = round(self.data.degree[2] - DEGREE_RATE ,3)
                
            if key.char == 't':
                self.data.degree[3] = round(self.data.degree[3] + DEGREE_RATE ,3)
            elif key.char == 'g':
                self.data.degree[3] = round(self.data.degree[3] - DEGREE_RATE ,3)
                
            if key.char == 'y':
                self.data.degree[4] = round(self.data.degree[4] + DEGREE_RATE ,3)
            elif key.char == 'h':
                self.data.degree[4] = round(self.data.degree[4] - DEGREE_RATE ,3)
            
            if key.char == '0'or key.char == '5':
                print("System : key input END ")
                root.destroy()
                root.quit()
                
                topic_send_thread.shutdown(wait=False)
                sys.exit(0)
            
            if key.char == 'l':
                self.data.degree = [0, 500, 500, 1000, 500]
                self.data.velocity = [500, 500, 500, 500, 500]
            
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
    teleop = teleop()
    
    topic_send_thread = concurrent.futures.ThreadPoolExecutor()
    topic_send_thread.submit(teleop.keyboard_topic_send)
    
    root = tk.Tk()
    root.bind("<KeyPress>", teleop.on_press)
    root.mainloop()