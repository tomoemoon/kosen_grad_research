#!/usr/bin/env python3
import rospy
import socket
import datetime
import time
import json
from lolihand_moveit.msg import robot_set_param, robot_state
import threading
from functools import partial

HOST = '0.0.0.0'
PORT = 8000
BUFFER_SIZE = 1024
WAIT_TIME = 0.1

SEND_BUFFER = 25

DEBUG_COM = 0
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
                        
                        # print("\n",rcv_mode)
                        
                        rcv_json = json.loads(rcv_msg)
                        json_position = rcv_json.get("position", [])
                        json_message = rcv_json.get("message", "No")
                        
                        if(json_position != []):
                            communication.robot_state.position = []
                            # JSON配列を取得
                            communication.robot_state.position = json_position
                            
                            if(DEBUG_MSG):
                                print("Recieve JSON Position : ", communication.robot_state.position)
                            
                            communication.send_robot_state()
                        
                        if(json_message != "No"):
                            #受け取ったメッセージを表示
                            self.now_time_get()
                            msg = self.now_time + "\nClient " + str(clt_address[1]) + " : " + str(json_message[0]) + "\n"
                            
                            print(msg)
            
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
    
    # メッセージ送信
    def message_send_mute(self, clt_socket, snd_msg):
        clt_socket.sendall(snd_msg.encode())

# ===========================================================================================================================================================

class communication():
    # 初期設定
    def __init__(self):
        rospy.init_node('server', anonymous=True)
        
        self.robot_set_param = robot_set_param()
        self.robot_state = robot_state()
        
        self.pub_robot_state = rospy.Publisher("robot_state", robot_state, queue_size=10)
        
        self.robot_set_param.position = [0, 500, 500, 1000, 500]
        self.robot_set_param.time = [500, 500, 500, 500, 500]
        
        self.robot_state.position = [0, 0, 0, 0, 0]
        self.send_pre_data = []
    
    # データ取得
    def get(self, data, clt_socket):
        self.robot_set_param.position = []
        self.robot_set_param.time = []
        
        for index, value in enumerate(data.position):
            self.robot_set_param.position.append(value)
        
        for index, value in enumerate(data.time):
            self.robot_set_param.time.append(value)
    
        if(1):
            server.now_time_get()
            print(server.now_time)
            print(f"Recieve Data:\n position {self.robot_set_param.position}\n time {self.robot_set_param.time}\n")
        
        self.send_json(clt_socket)
    
    # 受信処理
    def recieve(self, clt_socket):
        rospy.Subscriber('robot_set_param', robot_set_param, partial(self.get, clt_socket = clt_socket))
        rospy.spin()
    
    # 送信処理
    def send_json(self, clt_socket):
        send_data = []
        send_id = [1, 2, 3, 4, 5]
        if(self.robot_set_param.position != [] and self.robot_set_param.time != []):
            send_data.append(send_id)
            send_data.append(self.robot_set_param.position)
            send_data.append(self.robot_set_param.time)
            
            if (self.send_pre_data != send_data):
                json_send_data = json.dumps(send_data)
                
                if(1):
                    server.now_time_get()
                    print(server.now_time)
                    print(f"Send Data:\n {json_send_data}")
                    
                server.message_send_mute(clt_socket, "RBPOS\n")
                clt_socket.sendall(json_send_data.encode('utf-8'))
                server.message_send_mute(clt_socket, "\n")
                
                self.send_pre_data = []
                self.send_pre_data = send_data
    
    def send_robot_state(self):
        self.pub_robot_state.publish(self.robot_state)
        
        if (DEBUG_COM):
            now_time = now_time_get()
            print(now_time)
            print(f"Send Robot State :\n Position {self.robot_state.position}\n")

# ===========================================================================================================================================================

# 現在時間の取得
def now_time_get():
    now_time = datetime.datetime.now()
    now_time = now_time.strftime('%Y/%m/%d %H:%M:%S')
    return now_time

# ===========================================================================================================================================================

if __name__ == "__main__":
    server = server()
    communication = communication()
    
    if (DEBUG_ROS != 1):
        server.Server_establish()
    
    while True:
        clt_socket, clt_address = server.Client_connect()
        
        # ロボット角度取得->送信
        recieve_robot_set_param_thread = threading.Thread(target = communication.recieve, args = (clt_socket,))
        recieve_robot_set_param_thread.start()
        
        # 受信メッセージ表示
        thread_message = threading.Thread(target = server.message_recieve, args = (clt_socket, clt_address) )
        thread_message.start()

        server.message_send_mute(clt_socket, "MESSAGE\n")
        server.message_send(clt_socket, "Hello from PC\n")