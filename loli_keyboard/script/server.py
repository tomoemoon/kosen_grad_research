#!/usr/bin/env python
import rospy
from loli_keyboard.msg import robot_position
import socket
import datetime
import time
import threading
import json
from functools import partial

HOST = '0.0.0.0'
PORT = 8000
BUFFER_SIZE = 1024
WAIT_TIME = 0.1

SEND_BUFFER = 25

DEBUG = 0
DEBUG_MSG = 0
DEBUG_ROS = 0
# 0 : OFF  1 : ON

# ===========================================================================================================================================================
class server():
    def __init__(self):
        self.svr_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    
    # サーバー作成
    def Server_establish(self):
        self.svr_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.svr_socket.bind((HOST, PORT))
        self.svr_socket.listen(1)
        print(f"System: Server waiting... {HOST}:{PORT} ")

    # クライアント接続
    def Client_connect(self):
        clt_socket, clt_address = self.svr_socket.accept()
        print(f"\nSystem: Connected from {clt_address}")
        return clt_socket, clt_address
    
    # 現在時間取得
    def now_time_get(self):
        self.now_time = datetime.datetime.now()
        self.now_time = self.now_time.strftime('%Y/%m/%d %H:%M:%S')

    # メッセージ受信
    def message_recieve(self, clt_socket, clt_address):
        buffer = ""
        while True:
            try:
                data = clt_socket.recv(BUFFER_SIZE)
                # 改行コードの消去
                if not(data == b""):
                    buffer += data.decode()
                    if '\n' in buffer:
                        rcv_msg, buffer = buffer.split('\n', 1)
                        #受け取ったメッセージを表示
                        self.now_time_get()
                        rcv_msg = self.now_time + "\nClient " + str(clt_address[1]) + " : " + rcv_msg
                        # print(rcv_msg)
                        time.sleep(0.01)
            
            except ConnectionResetError:
                print("System: Connection Reset ERROR!! ")
                print("System: Client CLOSE ")
                print("System: Server CLOSE ")
                clt_socket.close()
                self.svr_socket.close()
                break

    # メッセージ送信
    def message_send(self, clt_socket, snd_msg):
        clt_socket.sendall(snd_msg.encode())
        if(DEBUG_MSG):
            self.now_time_get()
            snd_msg = self.now_time + "\nServer: " + snd_msg
            print(snd_msg)
    
    def message_send_mute(self, clt_socket, snd_msg):
        clt_socket.sendall(snd_msg.encode())

# ＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝

class robot_pos():
    # 初期設定
    def __init__(self):
        rospy.init_node('server', anonymous=True)
        self.id = []
        self.degree = [0, 500, 500, 1000, 500]
        self.velocity = []
        self.coordinate = []
        self.time = []
        
        self.pre_degree = [0, 500, 500, 1000, 500]
        self.pre_time = []
        
        self.send_pre_data = []
    
    # データ取得
    def get(self, data, clt_socket):
        # 初期化
        self.id = []
        self.degree = []
        self.velocity = []
        self.coordinate = []
        
        for index, value in enumerate(data.id):
            self.id.append(value)
        
        for index, value in enumerate(data.degree):
            self.degree.append(value)
        
        for index, value in enumerate(data.velocity):
            self.velocity.append(value)
        
        self.vel2time()
        
        if (self.pre_degree != self.degree):
            # 直前データ読み込み
            self.pre_degree = []
            for index, value in enumerate(self.degree):
                self.pre_degree.append(value)
    
        if(DEBUG):
            server.now_time_get()
            print(server.now_time)
            print(f"recieve data:\n id {self.id}\n degree {self.degree}\n velocity {self.velocity}\n time {self.time}\n")
            
        self.send(clt_socket)
    
    #速度→動作時間変換
    def vel2time(self):
        self.time = []
        for index,vel in enumerate(self.velocity):
            if (vel > 0):
                cal_time = abs(self.degree[index] - self.pre_degree[index]) *1000 / vel
                self.time.append(cal_time)
        
        if (0):
            if(self.pre_time != self.time):
                print(f"calculate data:\n time {self.time}\n")
            self.pre_time = self.time
        
    # 受信処理
    def recieve(self, clt_socket):
        rospy.Subscriber('RobotPosition', robot_position, partial(self.get, clt_socket = clt_socket))
        rospy.spin()
    
    # 送信処理
    def send(self, clt_socket):
        send_data = []
        if(self.id != [] and self.degree != [] and self.time != []):
            send_data.append(self.id)
            send_data.append(self.degree)
            send_data.append(self.time)
            
            if ((self.send_pre_data != send_data) and any(num != 0 for num in self.time)):
                json_send_data = json.dumps(send_data)
                
                if(1):
                    server.now_time_get()
                    print(server.now_time)
                    print(f"send data:\n {json_send_data}")
                    
                server.message_send_mute(clt_socket, "RBPOS\n")
                clt_socket.sendall(json_send_data.encode('utf-8'))
                server.message_send_mute(clt_socket, "\n")
                
                self.send_pre_data = []
                self.send_pre_data = send_data
                


# ＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝

# 現在時間の取得

def monitor_sys():
    while True:
        clt_socket, clt_address = server.Client_connect()
        
        # ロボット角度取得->
        thread_rb_position = threading.Thread(target = robot_pos.recieve, args = (clt_socket,))
        thread_rb_position.start()
        
        # # ロボット角度送信
        # thread_rb_position = threading.Thread(target = robot_pos.send, args = (clt_socket,))
        # thread_rb_position.start()
                
        # 受信メッセージ表示
        thread_message = threading.Thread(target = server.message_recieve, args = (clt_socket, clt_address) )
        thread_message.start()

        server.message_send_mute(clt_socket, "MESSAGE\n")
        server.message_send(clt_socket, "Hello from PC\n")

def main():
    if (DEBUG_ROS != 1):
        server.Server_establish()
    monitor_sys()
    
# ＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝＝

if __name__ == "__main__":
    server = server()
    robot_pos = robot_pos()
    main()